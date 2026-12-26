// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR macOS 27.3 en0 (IOEthernetController) for IOTimeSyncFamily / clocksyncd / WindowServer.
//
// Why macOS needs en0 before Wi-Fi: IOTimeSyncFamily derives the TimeSync clock ID
// from the MAC address of an IOEthernetInterface (or IO80211Interface); without one,
// clocksyncd never publishes a TimeSync clock and WindowServer (QuartzCore) waits
// indefinitely on clocksyncd instead of presenting frames.
//
// Adopted at runtime against the live prelinked IONetworkingFamily IOEthernetController
// vtable and metaclass (same arm64e PAC pattern proven in GopDisplayStart.cpp), so this
// archive carries zero IONetworkingFamily link symbols and zero external SDK headers.

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/libkern.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <ptrauth.h>
#include <stdint.h>
#include <string.h>

#include "BaldurEthernetSlots.h"

extern kmod_info_t g_kernel_kmod_info;

namespace {

constexpr uint16_t kMetaClassBaseDiversity = 0xcda1; /* "_ZTV15OSMetaClassBase" */

/* Verified 26C5035r IOEthernetController vtable slots & PAC diversities. */
constexpr unsigned kSlotGetMetaClass      = 7;   /* 0xfffc */
constexpr unsigned kSlotStart             = 190; /* 0x3c68 */
constexpr unsigned kSlotStop              = 191; /* 0xb085 */
constexpr unsigned kSlotOutputPacket      = 273; /* 0x9848 */
constexpr unsigned kSlotGetFeatures       = 274; /* 0xe6e8 */
constexpr unsigned kSlotFreePacket        = 303; /* 0xa2d8 */
constexpr unsigned kSlotSetLinkStatus     = 310; /* 0x6eee */
constexpr unsigned kSlotEnable            = 316; /* 0x6f6f */
constexpr unsigned kSlotDisable           = 317; /* 0x1804 */
constexpr unsigned kSlotAttachInterface   = 318; /* 0x5f28 */
constexpr unsigned kSlotDetachInterface   = 319; /* 0xac19 */
constexpr unsigned kSlotGetHwAddress      = 362; /* 0xe6df (pure virtual in family) */
constexpr unsigned kSlotSetMulticastMode  = 364; /* 0xc8ed */
constexpr unsigned kSlotSetMulticastList  = 365; /* 0xc02e */
constexpr unsigned kSlotSetPromiscMode    = 366; /* 0x7a53 */

constexpr uint32_t kIONetworkFeatureNoBSDWait = 0x00000001u;
constexpr uint32_t kIONetworkLinkValid        = 0x00000001u;
constexpr uint32_t kIONetworkLinkActive       = 0x00000002u;
constexpr uint32_t kIOReturnOutputSuccess     = 0x00000000u;

struct BaldurEthObj {
    uint8_t familyStorage[BALDUR_ETH_INSTANCE_SIZE];
    IOService *iface;
    uint8_t mac[6];
    uint8_t pad[2];
};

static_assert(offsetof(BaldurEthObj, iface) == BALDUR_ETH_INSTANCE_SIZE,
              "Family storage must match 26C5035r IOEthernetController instance size");

class BaldurEthernetMetaClass final : public OSMetaClass {
public:
    static void *operator new(size_t, void *p) noexcept { return p; }
    BaldurEthernetMetaClass(const char *name, const OSMetaClass *superClass, unsigned int size)
        : OSMetaClass(name, superClass, size) {}
    OSObject *alloc() const override { return nullptr; }
};

alignas(BaldurEthernetMetaClass) unsigned char gEthMetaStorage[sizeof(BaldurEthernetMetaClass)];
const OSMetaClass *gEthMeta;
const volatile uint64_t *gLiveFamilyVtable;
uint64_t gAdoptedVtable[BALDUR_ETH_SLOT_COUNT];
BaldurEthObj *gActiveController;

bool canonicalKernelVa(uintptr_t addr)
{
    return (addr >> 48) == 0xffffull && (addr & 1u) == 0;
}

template <typename Fn>
Fn familySlot(unsigned slot)
{
    const volatile uint64_t *entryPtr = &gLiveFamilyVtable[slot];
    uintptr_t signedEntry = (uintptr_t)entryPtr[0];
    uint16_t div = baldur_eth_slot_diversity[slot];
    void *resigned = ptrauth_auth_and_resign(
        (void *)signedEntry,
        ptrauth_key_function_pointer,
        ptrauth_blend_discriminator((void *)(uintptr_t)entryPtr, div),
        ptrauth_key_function_pointer,
        0);
    return reinterpret_cast<Fn>(resigned);
}

void installOverride(unsigned slot, void *fn)
{
    uint16_t div = baldur_eth_slot_diversity[slot];
    void *raw = ptrauth_strip(fn, ptrauth_key_function_pointer);
    void *signedPtr = ptrauth_sign_unauthenticated(
        raw,
        ptrauth_key_function_pointer,
        ptrauth_blend_discriminator((void *)&gAdoptedVtable[slot], div));
    gAdoptedVtable[slot] = (uint64_t)(uintptr_t)signedPtr;
}

void deriveBoardMac(uint8_t out[6])
{
    uint64_t seed = 0x0055463332334254ull; /* "TB323FU\0" fallback */
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    if (chosen) {
        OSData *id = OSDynamicCast(OSData, chosen->getProperty("unique-chip-id"));
        if (id && id->getLength() >= sizeof(seed)) {
            uint64_t chip = 0;
            memcpy(&chip, id->getBytesNoCopy(), sizeof(chip));
            if (chip != 0) {
                seed = chip;
            }
        }
        chosen->release();
    }
    uint64_t h = 0xcbf29ce484222325ull;
    for (unsigned i = 0; i < 8; ++i) {
        h = (h ^ ((seed >> (8 * i)) & 0xffu)) * 0x100000001b3ull;
    }
    for (unsigned i = 0; i < 6; ++i) {
        out[i] = (uint8_t)(h >> (8 * i));
    }
    out[0] = (uint8_t)((out[0] & 0xfeu) | 0x02u); /* locally administered, unicast */
}

const OSMetaClass *eth_getMetaClass(const void *)
{
    return gEthMeta;
}

uint32_t eth_getFeatures(const void *)
{
    return kIONetworkFeatureNoBSDWait;
}

IOReturn eth_getHardwareAddress(void *self, void *out)
{
    if (!self || !out) {
        return kIOReturnBadArgument;
    }
    BaldurEthObj *obj = reinterpret_cast<BaldurEthObj *>(self);
    memcpy(out, obj->mac, sizeof(obj->mac));
    return kIOReturnSuccess;
}

IOReturn eth_enable(void *self, void *)
{
    typedef bool (*SetLinkFn)(void *, uint32_t, const void *, uint64_t, void *);
    SetLinkFn setLink = familySlot<SetLinkFn>(kSlotSetLinkStatus);
    setLink(self, kIONetworkLinkValid | kIONetworkLinkActive, nullptr, 1000000000ULL, nullptr);
    return kIOReturnSuccess;
}

IOReturn eth_disable(void *self, void *)
{
    typedef bool (*SetLinkFn)(void *, uint32_t, const void *, uint64_t, void *);
    SetLinkFn setLink = familySlot<SetLinkFn>(kSlotSetLinkStatus);
    setLink(self, kIONetworkLinkValid, nullptr, 0ULL, nullptr);
    return kIOReturnSuccess;
}

uint32_t eth_outputPacket(void *self, void *mbuf, void *)
{
    if (mbuf) {
        typedef void (*FreePktFn)(void *, void *, uint32_t);
        FreePktFn freePkt = familySlot<FreePktFn>(kSlotFreePacket);
        freePkt(self, mbuf, 0);
    }
    return kIOReturnOutputSuccess;
}

IOReturn eth_setMulticastMode(void *, bool) { return kIOReturnSuccess; }
IOReturn eth_setMulticastList(void *, void *, uint32_t) { return kIOReturnSuccess; }
IOReturn eth_setPromiscuousMode(void *, bool) { return kIOReturnSuccess; }

bool eth_start(void *self, IOService *provider)
{
    BaldurEthObj *obj = reinterpret_cast<BaldurEthObj *>(self);
    IOService *svc = reinterpret_cast<IOService *>(self);
    deriveBoardMac(obj->mac);
    printf("BALDUR Ethernet: start MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
           obj->mac[0], obj->mac[1], obj->mac[2], obj->mac[3], obj->mac[4], obj->mac[5]);

    typedef bool (*BaseStartFn)(void *, IOService *);
    BaseStartFn baseStart = familySlot<BaseStartFn>(kSlotStart);
    if (!baseStart(self, provider)) {
        printf("BALDUR Ethernet: base IONetworkController::start failed\n");
        return false;
    }

    svc->setProperty("IOBuiltin", true);

    typedef bool (*AttachIfFn)(void *, IOService **, bool);
    AttachIfFn attachIf = familySlot<AttachIfFn>(kSlotAttachInterface);
    IOService *iface = nullptr;
    if (!attachIf(self, &iface, true) || !iface) {
        printf("BALDUR Ethernet: attachInterface failed (iface=%p)\n", (void *)iface);
        return false;
    }
    obj->iface = iface;
    printf("BALDUR Ethernet: en0 interface attached & registered (%p)\n", (void *)iface);
    return true;
}

void eth_stop(void *self, IOService *provider)
{
    BaldurEthObj *obj = reinterpret_cast<BaldurEthObj *>(self);
    if (obj->iface) {
        typedef void (*DetachIfFn)(void *, IOService *, bool);
        DetachIfFn detachIf = familySlot<DetachIfFn>(kSlotDetachInterface);
        detachIf(self, obj->iface, true);
        obj->iface->release();
        obj->iface = nullptr;
    }
    typedef void (*BaseStopFn)(void *, IOService *);
    BaseStopFn baseStop = familySlot<BaseStopFn>(kSlotStop);
    baseStop(self, provider);
}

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

void ethernetWorker(void *, wait_result_t)
{
    const OSMetaClass *ioEthMeta = findMetaClass("IOEthernetController");
    if (!ioEthMeta) {
        OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IONetworkingFamily");
        printf("BALDUR Ethernet: IONetworkingFamily load=%x\n", loaded);
        ioEthMeta = findMetaClass("IOEthernetController");
    } else {
        printf("BALDUR Ethernet: IOEthernetController already prelinked\n");
    }
    if (!ioEthMeta) {
        printf("BALDUR Ethernet: IOEthernetController metaclass missing\n");
        thread_terminate(current_thread());
        return;
    }

    unsigned int instSize = ioEthMeta->getClassSize();
    printf("BALDUR Ethernet: meta=%p size=0x%x expected=0x%x\n",
           (const void *)ioEthMeta, instSize, (unsigned)BALDUR_ETH_INSTANCE_SIZE);
    if (instSize != BALDUR_ETH_INSTANCE_SIZE) {
        printf("BALDUR Ethernet: instance size mismatch, aborting\n");
        thread_terminate(current_thread());
        return;
    }

    uintptr_t metaAddr = (uintptr_t)ioEthMeta;
    uintptr_t slide = metaAddr - BALDUR_ETH_METACLASS_VA;
    if ((slide & 0x3fffull) != 0) {
        printf("BALDUR Ethernet: unaligned slide %llx, aborting\n", (unsigned long long)slide);
        thread_terminate(current_thread());
        return;
    }

    uintptr_t liveVtableAddr = BALDUR_ETH_VTABLE_VA + slide;
    uintptr_t c2Addr = BALDUR_ETH_C2_VA + slide;
    if (!canonicalKernelVa(liveVtableAddr) || (liveVtableAddr & 7u) != 0 ||
        !canonicalKernelVa(c2Addr) || (c2Addr & 3u) != 0) {
        printf("BALDUR Ethernet: invalid vtable=%p or c2=%p\n",
               (void *)liveVtableAddr, (void *)c2Addr);
        thread_terminate(current_thread());
        return;
    }

    uint32_t c2Prologue = 0;
    memcpy(&c2Prologue, (const void *)c2Addr, sizeof(c2Prologue));
    if (c2Prologue != 0xd503245fu) {
        printf("BALDUR Ethernet: C2 prologue %08x != bti c at %p\n",
               c2Prologue, (void *)c2Addr);
        thread_terminate(current_thread());
        return;
    }

    const volatile uint64_t *liveVtable = (const volatile uint64_t *)liveVtableAddr;
    for (unsigned s = 0; s < BALDUR_ETH_SLOT_COUNT; ++s) {
        uintptr_t target = (uintptr_t)ptrauth_strip((void *)(uintptr_t)liveVtable[s],
                                                      ptrauth_key_function_pointer);
        if (!canonicalKernelVa(target) || (target & 3u) != 0) {
            printf("BALDUR Ethernet: live vtable slot %u invalid (%p)\n", s, (void *)target);
            thread_terminate(current_thread());
            return;
        }
    }
    gLiveFamilyVtable = liveVtable;

    /* Register runtime OSMetaClass inheriting directly from IOEthernetController::gMetaClass. */
    void *modHandle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    BaldurEthernetMetaClass *metaObj = new (gEthMetaStorage) BaldurEthernetMetaClass(
        "BaldurEthernet", ioEthMeta, (unsigned int)sizeof(BaldurEthObj));
    OSReturn postStatus = OSMetaClass::postModLoad(modHandle);
    gEthMeta = metaObj;
    printf("BALDUR Ethernet: metaclass=%p postModLoad=%x slide=%llx\n",
           (const void *)gEthMeta, postStatus, (unsigned long long)slide);

    /* Copy & re-sign all 400 family slots to gAdoptedVtable. */
    for (unsigned s = 0; s < BALDUR_ETH_SLOT_COUNT; ++s) {
        uint16_t div = baldur_eth_slot_diversity[s];
        void *resigned = ptrauth_auth_and_resign(
            (void *)(uintptr_t)liveVtable[s],
            ptrauth_key_function_pointer,
            ptrauth_blend_discriminator((void *)(uintptr_t)&liveVtable[s], div),
            ptrauth_key_function_pointer,
            ptrauth_blend_discriminator((void *)&gAdoptedVtable[s], div));
        gAdoptedVtable[s] = (uint64_t)(uintptr_t)resigned;
    }

    installOverride(kSlotGetMetaClass,     (void *)&eth_getMetaClass);
    installOverride(kSlotStart,            (void *)&eth_start);
    installOverride(kSlotStop,             (void *)&eth_stop);
    installOverride(kSlotOutputPacket,     (void *)&eth_outputPacket);
    installOverride(kSlotGetFeatures,      (void *)&eth_getFeatures);
    installOverride(kSlotEnable,           (void *)&eth_enable);
    installOverride(kSlotDisable,          (void *)&eth_disable);
    installOverride(kSlotGetHwAddress,     (void *)&eth_getHardwareAddress);
    installOverride(kSlotSetMulticastMode, (void *)&eth_setMulticastMode);
    installOverride(kSlotSetMulticastList, (void *)&eth_setMulticastList);
    installOverride(kSlotSetPromiscMode,   (void *)&eth_setPromiscuousMode);

    BaldurEthObj *obj = (BaldurEthObj *)OSObject::operator new(sizeof(BaldurEthObj));
    if (!obj) {
        printf("BALDUR Ethernet: allocation failed\n");
        thread_terminate(current_thread());
        return;
    }
    memset(obj, 0, sizeof(BaldurEthObj));

    typedef void (*C2Fn)(void *, const OSMetaClass *);
    C2Fn c2 = reinterpret_cast<C2Fn>(
        ptrauth_sign_unauthenticated((void *)c2Addr, ptrauth_key_function_pointer, 0));
    c2(obj, gEthMeta);

    void *signedVptr = ptrauth_sign_unauthenticated(
        (void *)gAdoptedVtable,
        ptrauth_key_cxx_vtable_pointer,
        ptrauth_blend_discriminator((void *)obj, kMetaClassBaseDiversity));
    memcpy(obj, &signedVptr, sizeof(signedVptr));

    IOService *resources = IOService::getResourceService();
    for (unsigned tries = 0; !resources && tries < 50; ++tries) {
        IOSleep(100);
        resources = IOService::getResourceService();
    }
    if (!resources) {
        printf("BALDUR Ethernet: IOResources unavailable\n");
        thread_terminate(current_thread());
        return;
    }

    IOService *svc = reinterpret_cast<IOService *>(obj);
    if (!svc->init()) {
        printf("BALDUR Ethernet: init failed\n");
        thread_terminate(current_thread());
        return;
    }
    svc->setName("BaldurEthernet");
    if (!svc->attach(resources)) {
        printf("BALDUR Ethernet: attach(IOResources) failed\n");
        thread_terminate(current_thread());
        return;
    }
    if (!svc->start(resources)) {
        printf("BALDUR Ethernet: start failed\n");
        svc->detach(resources);
        thread_terminate(current_thread());
        return;
    }
    svc->registerService();
    gActiveController = obj;
    printf("BALDUR Ethernet: registered en0 controller (%p)\n", (void *)obj);
    thread_terminate(current_thread());
}

}  // namespace

extern "C" void baldur_ethernet_probe(void)
{
    uint32_t enabled = 1;
    if (PE_parse_boot_argn("en0", &enabled, sizeof(enabled)) && enabled == 0) {
        printf("BALDUR Ethernet: disabled by en0=0\n");
        return;
    }
    uint32_t wifiMode = 0;
    if (PE_parse_boot_argn("baldur-wifi", &wifiMode, sizeof(wifiMode)) && wifiMode == 1u) {
        printf("BALDUR Ethernet: yielding en0 to BaldurWifi (baldur-wifi=1)\n");
        return;
    }
    thread_t thread = nullptr;
    if (kernel_thread_start(ethernetWorker, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
        printf("BALDUR Ethernet: worker started\n");
    } else {
        printf("BALDUR Ethernet: worker spawn failed\n");
    }
}
