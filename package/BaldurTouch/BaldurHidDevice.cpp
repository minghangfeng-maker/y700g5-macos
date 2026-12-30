// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR runtime-adopted IOHIDDevice implementation (zero IOHIDFamily link symbols).
// Adopts live prelinked com.apple.iokit.IOHIDFamily IOHIDDevice metaclass & vtable
// (extracted at build time from the pinned 26C5035r IPSW kernelcache).
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/libkern.h>
#include <mach/kmod.h>
#include <ptrauth.h>
#include <stdint.h>
#include <string.h>

#include "BaldurHidDevice.h"
#include "BaldurHidSlots.h"

extern kmod_info_t g_kernel_kmod_info;

namespace {

constexpr uint16_t kMetaClassBaseDiversity = 0xcda1;

struct BaldurHidObj {
    uint8_t familyStorage[BALDUR_HID_INSTANCE_SIZE];
    BaldurHidConfig cfg;
};
static_assert(offsetof(BaldurHidObj, cfg) == BALDUR_HID_INSTANCE_SIZE,
              "Family storage must match 26C5035r IOHIDDevice instance size");

constexpr uint32_t kHidStateUninit = 0u;
constexpr uint32_t kHidStateInit   = 1u;
constexpr uint32_t kHidStateReady  = 2u;
constexpr uint32_t kHidStateFailed = 3u;

const OSMetaClass *gHidMeta = nullptr;
const volatile uint64_t *gLiveHidVtable = nullptr;
uintptr_t gHidC2Addr = 0;
uint64_t gAdoptedHidVtable[BALDUR_HID_SLOT_COUNT];
uint32_t gHidState = kHidStateUninit;

bool canonicalKernelVa(uintptr_t addr)
{
    return (addr >> 48) == 0xffffull && (addr & 1u) == 0;
}

template <typename Fn>
Fn hidSlot(unsigned slot)
{
    const volatile uint64_t *entryPtr = &gLiveHidVtable[slot];
    const uint16_t div = baldur_hid_slot_diversity[slot];
    void *resigned = ptrauth_auth_and_resign(
        (void *)(uintptr_t)entryPtr[0],
        ptrauth_key_function_pointer,
        ptrauth_blend_discriminator((void *)(uintptr_t)entryPtr, div),
        ptrauth_key_function_pointer,
        0);
    return reinterpret_cast<Fn>(resigned);
}

void installHidOverride(unsigned slot, void *fn)
{
    const uint16_t div = baldur_hid_slot_diversity[slot];
    void *raw = ptrauth_strip(fn, ptrauth_key_function_pointer);
    void *signedPtr = ptrauth_sign_unauthenticated(
        raw,
        ptrauth_key_function_pointer,
        ptrauth_blend_discriminator((void *)&gAdoptedHidVtable[slot], div));
    gAdoptedHidVtable[slot] = (uint64_t)(uintptr_t)signedPtr;
}

const OSMetaClass *hid_getMetaClass(const void *)
{
    return gHidMeta;
}

OSString *hid_newTransportString(const void *self)
{
    const auto *obj = static_cast<const BaldurHidObj *>(self);
    return OSString::withCString(obj->cfg.transport ? obj->cfg.transport : "SPI");
}

OSString *hid_newManufacturerString(const void *self)
{
    const auto *obj = static_cast<const BaldurHidObj *>(self);
    return OSString::withCString(obj->cfg.manufacturer ? obj->cfg.manufacturer : "Baldur");
}

OSString *hid_newProductString(const void *self)
{
    const auto *obj = static_cast<const BaldurHidObj *>(self);
    return OSString::withCString(obj->cfg.product ? obj->cfg.product : "Baldur HID");
}

OSNumber *hid_newVendorIDNumber(const void *self)
{
    const auto *obj = static_cast<const BaldurHidObj *>(self);
    return OSNumber::withNumber(obj->cfg.vendorId, 32);
}

OSNumber *hid_newProductIDNumber(const void *self)
{
    const auto *obj = static_cast<const BaldurHidObj *>(self);
    return OSNumber::withNumber(obj->cfg.productId, 32);
}

OSNumber *hid_newLocationIDNumber(const void *self)
{
    const auto *obj = static_cast<const BaldurHidObj *>(self);
    return OSNumber::withNumber(obj->cfg.locationId, 32);
}

OSNumber *hid_newPrimaryUsagePageNumber(const void *self)
{
    const auto *obj = static_cast<const BaldurHidObj *>(self);
    return OSNumber::withNumber(obj->cfg.primaryUsagePage, 32);
}

OSNumber *hid_newPrimaryUsageNumber(const void *self)
{
    const auto *obj = static_cast<const BaldurHidObj *>(self);
    return OSNumber::withNumber(obj->cfg.primaryUsage, 32);
}

OSNumber *hid_newCountryCodeNumber(const void *self)
{
    const auto *obj = static_cast<const BaldurHidObj *>(self);
    if (obj->cfg.hasCountryCode) {
        return OSNumber::withNumber(obj->cfg.countryCode, 32);
    }
    typedef OSNumber *(*NewCountryCodeFn)(const void *);
    return hidSlot<NewCountryCodeFn>(BALDUR_HID_SLOT_NEW_COUNTRY_CODE)(self);
}

IOReturn hid_getReport(void *self, IOMemoryDescriptor *report, uint32_t reportType, IOOptionBits options)
{
    auto *obj = static_cast<BaldurHidObj *>(self);
    if (obj->cfg.getReportCallback) {
        return obj->cfg.getReportCallback(obj->cfg.callbackCtx, report, reportType, options);
    }
    typedef IOReturn (*GetReportFn)(void *, IOMemoryDescriptor *, uint32_t, IOOptionBits);
    return hidSlot<GetReportFn>(BALDUR_HID_SLOT_GET_REPORT)(self, report, reportType, options);
}

IOReturn hid_setReport(void *self, IOMemoryDescriptor *report, uint32_t reportType, IOOptionBits options)
{
    auto *obj = static_cast<BaldurHidObj *>(self);
    if (obj->cfg.setReportCallback) {
        return obj->cfg.setReportCallback(obj->cfg.callbackCtx, report, reportType, options);
    }
    typedef IOReturn (*SetReportFn)(void *, IOMemoryDescriptor *, uint32_t, IOOptionBits);
    return hidSlot<SetReportFn>(BALDUR_HID_SLOT_SET_REPORT)(self, report, reportType, options);
}

IOReturn hid_newReportDescriptor(const void *self, IOMemoryDescriptor **descriptor)
{
    if (!descriptor) {
        return kIOReturnBadArgument;
    }
    const auto *obj = static_cast<const BaldurHidObj *>(self);
    if (!obj->cfg.reportDescriptor || !obj->cfg.reportDescriptorLen) {
        *descriptor = nullptr;
        return kIOReturnNotReady;
    }
    *descriptor = IOBufferMemoryDescriptor::withBytes(
        obj->cfg.reportDescriptor, obj->cfg.reportDescriptorLen, kIODirectionNone);
    return *descriptor ? kIOReturnSuccess : kIOReturnNoMemory;
}

class AdoptedHidMetaClass final : public OSMetaClass {
public:
    static void *operator new(size_t, void *p) noexcept { return p; }
    AdoptedHidMetaClass(const char *name, const OSMetaClass *superClass, unsigned int size)
        : OSMetaClass(name, superClass, size) {}
    OSObject *alloc() const override { return nullptr; }
};

alignas(AdoptedHidMetaClass) unsigned char gHidMetaStorage[sizeof(AdoptedHidMetaClass)];

const OSMetaClass *findMetaClass(const char *name)
{
    const OSSymbol *sym = OSSymbol::withCString(name);
    if (!sym) {
        return nullptr;
    }
    const OSMetaClass *meta = OSMetaClass::getMetaClassWithName(sym);
    sym->release();
    return meta;
}

bool setStr(OSDictionary *d, const char *k, const char *v)
{
    OSString *s = OSString::withCString(v);
    if (!s) {
        return false;
    }
    bool ok = d->setObject(k, s);
    s->release();
    return ok;
}

bool setU32(OSDictionary *d, const char *k, uint32_t v)
{
    OSNumber *n = OSNumber::withNumber(v, 32);
    if (!n) {
        return false;
    }
    bool ok = d->setObject(k, n);
    n->release();
    return ok;
}

}  // namespace

extern "C" bool baldur_hid_ensure_ready(void)
{
    if (__atomic_load_n(&gHidState, __ATOMIC_ACQUIRE) == kHidStateReady) {
        return true;
    }

    bool claimed = false;
    for (unsigned attempt = 0; attempt < 2u && !claimed; ++attempt) {
        uint32_t expected = kHidStateUninit;
        if (__atomic_compare_exchange_n(&gHidState, &expected, kHidStateInit, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            claimed = true;
            break;
        }
        if (expected == kHidStateReady) {
            return true;
        }
        // Another thread is initializing; wait up to 5 s without holding any spinlock.
        uint32_t st = expected;
        for (unsigned i = 0; i < 500u && st == kHidStateInit; ++i) {
            IOSleep(10);
            st = __atomic_load_n(&gHidState, __ATOMIC_ACQUIRE);
        }
        if (st == kHidStateReady) {
            return true;
        }
        if (st != kHidStateUninit) {
            return false;
        }
        // Initializer failed and reset state to kHidStateUninit; retry CAS once.
    }
    if (!claimed) {
        return __atomic_load_n(&gHidState, __ATOMIC_ACQUIRE) == kHidStateReady;
    }

    bool ok = false;
    bool permanentFail = false;
    do {
        const OSMetaClass *baseMeta = findMetaClass("IOHIDDevice");
        if (!baseMeta) {
            (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
            baseMeta = findMetaClass("IOHIDDevice");
        }
        if (!baseMeta) {
            printf("BALDUR HidDevice: IOHIDDevice metaclass missing\n");
            break;
        }
        const unsigned int instSize = baseMeta->getClassSize();
        if (instSize != BALDUR_HID_INSTANCE_SIZE) {
            printf("BALDUR HidDevice: instance size mismatch got=0x%x want=0x%x\n",
                   instSize, (unsigned)BALDUR_HID_INSTANCE_SIZE);
            break;
        }
        const uintptr_t slide = (uintptr_t)baseMeta - BALDUR_HID_METACLASS_VA;
        if ((slide & 0x3fffull) != 0) {
            printf("BALDUR HidDevice: unaligned slide %llx\n", (unsigned long long)slide);
            break;
        }

        const uintptr_t liveVtableAddr = BALDUR_HID_VTABLE_VA + slide;
        const uintptr_t c2Addr = BALDUR_HID_C2_VA + slide;
        if (!canonicalKernelVa(liveVtableAddr) || (liveVtableAddr & 7u) != 0 ||
            !canonicalKernelVa(c2Addr) || (c2Addr & 3u) != 0) {
            printf("BALDUR HidDevice: invalid vtable=%p or c2=%p\n",
                   (void *)liveVtableAddr, (void *)c2Addr);
            break;
        }

        const volatile uint64_t *liveVtable = (const volatile uint64_t *)liveVtableAddr;
        bool slotsValid = true;
        for (unsigned s = 0; s < BALDUR_HID_SLOT_COUNT; ++s) {
            const uintptr_t target = (uintptr_t)ptrauth_strip((void *)(uintptr_t)liveVtable[s],
                                                              ptrauth_key_function_pointer);
            if (!canonicalKernelVa(target) || (target & 3u) != 0) {
                printf("BALDUR HidDevice: live vtable slot %u invalid (%p)\n", s, (void *)target);
                slotsValid = false;
                break;
            }
        }
        if (!slotsValid) {
            break;
        }

        gLiveHidVtable = liveVtable;
        gHidC2Addr = c2Addr;
        for (unsigned s = 0; s < BALDUR_HID_SLOT_COUNT; ++s) {
            const uint16_t div = baldur_hid_slot_diversity[s];
            void *resigned = ptrauth_auth_and_resign(
                (void *)(uintptr_t)liveVtable[s],
                ptrauth_key_function_pointer,
                ptrauth_blend_discriminator((void *)(uintptr_t)&liveVtable[s], div),
                ptrauth_key_function_pointer,
                ptrauth_blend_discriminator((void *)&gAdoptedHidVtable[s], div));
            gAdoptedHidVtable[s] = (uint64_t)(uintptr_t)resigned;
        }

        installHidOverride(BALDUR_HID_SLOT_GET_METACLASS,  (void *)&hid_getMetaClass);
        installHidOverride(BALDUR_HID_SLOT_NEW_TRANSPORT,  (void *)&hid_newTransportString);
        installHidOverride(BALDUR_HID_SLOT_NEW_MANUF,      (void *)&hid_newManufacturerString);
        installHidOverride(BALDUR_HID_SLOT_NEW_PRODUCT,    (void *)&hid_newProductString);
        installHidOverride(BALDUR_HID_SLOT_NEW_VID,        (void *)&hid_newVendorIDNumber);
        installHidOverride(BALDUR_HID_SLOT_NEW_PID,        (void *)&hid_newProductIDNumber);
        installHidOverride(BALDUR_HID_SLOT_NEW_LOCATION,   (void *)&hid_newLocationIDNumber);
        installHidOverride(BALDUR_HID_SLOT_NEW_USAGE_PAGE,   (void *)&hid_newPrimaryUsagePageNumber);
        installHidOverride(BALDUR_HID_SLOT_NEW_USAGE,        (void *)&hid_newPrimaryUsageNumber);
        installHidOverride(BALDUR_HID_SLOT_NEW_COUNTRY_CODE, (void *)&hid_newCountryCodeNumber);
        installHidOverride(BALDUR_HID_SLOT_NEW_DESC,         (void *)&hid_newReportDescriptor);
        installHidOverride(BALDUR_HID_SLOT_GET_REPORT,       (void *)&hid_getReport);
        installHidOverride(BALDUR_HID_SLOT_SET_REPORT,       (void *)&hid_setReport);

        if (!gHidMeta) {
            void *modHandle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
            if (!modHandle) {
                printf("BALDUR HidDevice: preModLoad failed\n");
                break;
            }
            AdoptedHidMetaClass *meta = new (gHidMetaStorage) AdoptedHidMetaClass(
                "BaldurHidDevice", baseMeta, (unsigned int)sizeof(BaldurHidObj));
            const OSReturn postRc = OSMetaClass::postModLoad(modHandle);
            if (postRc != kOSReturnSuccess) {
                printf("BALDUR HidDevice: postModLoad failed %x\n", postRc);
                permanentFail = true;
                break;
            }
            gHidMeta = meta;
        }

        ok = true;
        printf("BALDUR HidDevice: adopted IOHIDDevice (%u slots, size=0x%x, slide=%llx)\n",
               (unsigned)BALDUR_HID_SLOT_COUNT, instSize, (unsigned long long)slide);
    } while (false);

    if (ok) {
        __atomic_store_n(&gHidState, kHidStateReady, __ATOMIC_RELEASE);
        return true;
    }
    __atomic_store_n(&gHidState, permanentFail ? kHidStateFailed : kHidStateUninit, __ATOMIC_RELEASE);
    return false;
}

extern "C" bool baldur_hid_register_event_driver_match(uint32_t vendorId, uint32_t productId, bool digitizer)
{
    if (!gIOCatalogue) {
        return false;
    }
    OSDictionary *d = OSDictionary::withCapacity(8);
    OSArray *arr = OSArray::withCapacity(1);
    if (!d || !arr) {
        OSSafeReleaseNULL(d);
        OSSafeReleaseNULL(arr);
        return false;
    }
    bool ok = setStr(d, "CFBundleIdentifier", "com.apple.iokit.IOHIDFamily") &&
              setStr(d, "IOClass", "IOHIDEventDriver") &&
              setStr(d, "IOProviderClass", "IOHIDInterface") &&
              setU32(d, "VendorID", vendorId) &&
              setU32(d, "ProductID", productId) &&
              setU32(d, "IOProbeScore", 3000u);
    if (ok && digitizer) {
        ok = d->setObject("DigitizerCollectionDispatch", kOSBooleanTrue) &&
             d->setObject("DisplayIntegrated", kOSBooleanTrue) &&
             d->setObject("Built-In", kOSBooleanTrue);
    }
    if (ok) {
        arr->setObject(d);
        ok = gIOCatalogue->addDrivers(arr, true);
    }
    d->release();
    arr->release();
    printf("BALDUR HidDevice: IOCatalogue IOHIDEventDriver match vid=%u pid=%u dig=%u -> %s\n",
           vendorId, productId, digitizer ? 1u : 0u, ok ? "OK" : "FAILED");
    return ok;
}

static bool hidEventDriverPublished(void *target, void *, IOService *service, IONotifier *)
{
    IOService *owner = static_cast<IOService *>(target);
    if (!owner || !service) {
        return true;
    }
    bool match = false;
    for (IOService *p = service->getProvider(); p; p = p->getProvider()) {
        if (p == owner) {
            match = true;
            break;
        }
    }
    if (!match) {
        return true;
    }
    const char *uuidStr = "none";
    if (OSString *uuid = OSDynamicCast(OSString, owner->getProperty("displayUUID"))) {
        service->setProperty("displayUUID", uuid);
        service->setProperty("kUSBContainerID", uuid);
        uuidStr = uuid->getCStringNoCopy();
    }
    if (owner->getProperty("Built-In") == kOSBooleanTrue) {
        service->setProperty("Built-In", kOSBooleanTrue);
    }
    if (owner->getProperty("DisplayIntegrated") == kOSBooleanTrue) {
        service->setProperty("DisplayIntegrated", kOSBooleanTrue);
    }
    const OSObject *dispInt = service->getProperty("DisplayIntegrated");
    const OSObject *builtIn = service->getProperty("Built-In");
    const OSDictionary *dig = OSDynamicCast(OSDictionary, service->getProperty("Digitizer"));
    const OSObject *cd = dig ? dig->getObject("collectionDispatch") : nullptr;
    printf("BALDUR HidDevice: event service %s displayUUID=%s DisplayIntegrated=%d Built-In=%d collectionDispatch=%d\n",
           service->getMetaClass()->getClassName(),
           uuidStr ? uuidStr : "none",
           dispInt == kOSBooleanTrue ? 1 : 0,
           builtIn == kOSBooleanTrue ? 1 : 0,
           cd == kOSBooleanTrue ? 1 : 0);
    return true;
}

extern "C" IOService *baldur_hid_create_device(IOService *provider, const BaldurHidConfig *cfg)
{
    if (!provider || !cfg || !baldur_hid_ensure_ready()) {
        return nullptr;
    }
    if (!cfg->skipEventDriverMatch) {
        if (!baldur_hid_register_event_driver_match(cfg->vendorId, cfg->productId, cfg->digitizer)) {
            printf("BALDUR HidDevice: warning: addDrivers failed for vid=0x%04x pid=0x%04x\n",
                   cfg->vendorId, cfg->productId);
        }
    }

    void *mem = OSObject::operator new(sizeof(BaldurHidObj));
    if (!mem) {
        return nullptr;
    }
    memset(mem, 0, sizeof(BaldurHidObj));

    auto *obj = static_cast<BaldurHidObj *>(mem);
    obj->cfg = *cfg;

    typedef void (*C2Fn)(void *, const OSMetaClass *);
    C2Fn c2 = reinterpret_cast<C2Fn>(
        ptrauth_sign_unauthenticated((void *)gHidC2Addr, ptrauth_key_function_pointer, 0));
    c2(mem, gHidMeta);

    void *signedVptr = ptrauth_sign_unauthenticated(
        (void *)gAdoptedHidVtable,
        ptrauth_key_cxx_vtable_pointer,
        ptrauth_blend_discriminator(mem, kMetaClassBaseDiversity));
    memcpy(mem, &signedVptr, sizeof(signedVptr));

    IOService *svc = reinterpret_cast<IOService *>(mem);
    if (!svc->init()) {
        printf("BALDUR HidDevice: init failed for %s\n", cfg->product ? cfg->product : "HID");
        svc->release();
        return nullptr;
    }
    svc->setProperty("HIDDefaultBehavior", kOSBooleanTrue);
    if (cfg->hasCountryCode) {
        svc->setProperty("CountryCode", static_cast<unsigned long long>(cfg->countryCode), 32);
    }
    if (cfg->builtIn || cfg->digitizer) {
        svc->setProperty("Built-In", kOSBooleanTrue);
    }
    if (cfg->digitizer) {
        svc->setProperty("DisplayIntegrated", kOSBooleanTrue);
        svc->setProperty("DigitizerCollectionDispatch", kOSBooleanTrue);
    }
    if (cfg->displayUuid && cfg->displayUuid[0]) {
        svc->setProperty("displayUUID", cfg->displayUuid);
        svc->setProperty("kUSBContainerID", cfg->displayUuid);
    }
    if (!svc->attach(provider) || !svc->start(provider)) {
        printf("BALDUR HidDevice: attach/start failed for %s\n",
               cfg->product ? cfg->product : "HID");
        svc->detach(provider);
        svc->release();
        return nullptr;
    }
    if (cfg->digitizer) {
        OSDictionary *match = IOService::serviceMatching("IOHIDEventService");
        if (match) {
            (void)IOService::addMatchingNotification(
                gIOFirstPublishNotification, match, hidEventDriverPublished, svc, nullptr);
            match->release();
        }
    }
    svc->registerService();
    return svc; /* retained */
}

extern "C" IOReturn baldur_hid_handle_report(IOService *dev, IOMemoryDescriptor *report,
                                             uint32_t reportType, IOOptionBits options)
{
    if (!dev || !report || __atomic_load_n(&gHidState, __ATOMIC_ACQUIRE) != kHidStateReady) {
        return kIOReturnNotReady;
    }
    typedef IOReturn (*HandleReportFn)(void *, IOMemoryDescriptor *, uint32_t, IOOptionBits);
    return hidSlot<HandleReportFn>(BALDUR_HID_SLOT_HANDLE_REPORT)(dev, report, reportType, options);
}
