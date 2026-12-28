// SPDX-License-Identifier: BSD-2-Clause-Patent
// Minimal AppleSMC / AppleSMCClient endpoint for Lenovo TB323FU (baldur, macOS 27.3).
//
// Ported from upstream onepluspad-2pro-macos/drivers/soc/power/AppleSMCBridge.cpp
// and SmcChargeLimit.h. On macOS 27.3, PerfPowerServices enumerates SMC keys via
// libSMC (client type 0, selector 2, 0x50/0xa8-byte SMCKeyData, cmd 8 GET_KEY_FROM_INDEX)
// and spins at 100% CPU forever when AppleSMC is absent. Publishing AppleSMC and
// answering cmd 8 with 0xb8 (kSmcResultKeyIndexOutOfBounds) terminates enumeration
// immediately and drops PerfPowerServices idle CPU from 100% to 0%.
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <kern/task.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSObject.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
void baldur_apple_smc_static_init(void) __asm__("__GLOBAL__sub_I_BaldurAppleSmc.cpp");
void baldur_apple_smc_probe(void);
}

namespace {
constexpr uint32_t kSmcKeyDataBytes = 0x50;
constexpr uint32_t kSmcKeyDataV2Bytes = 0xa8;
constexpr uint32_t kSmcLibClientType = 0;
constexpr uint32_t kSmcPowerdClientType = 1;
constexpr uint8_t kSmcCmdGetKeyFromIndex = 8;
constexpr uint8_t kSmcResultNotFound = 0x84;
constexpr uint8_t kSmcResultKeyIndexOutOfBounds = 0xb8;

struct SmcKeyData {
    uint32_t key;
    uint8_t vers[6];
    uint8_t reserved0[2];
    uint8_t pLimit[16];
    uint32_t dataSize;
    uint32_t dataType;
    uint8_t dataAttributes;
    uint8_t reserved1[3];
    uint8_t result;
    uint8_t status;
    uint8_t data8;
    uint8_t reserved2;
    uint32_t data32;
    uint8_t bytes[32];
};

static_assert(sizeof(SmcKeyData) == kSmcKeyDataBytes, "SmcKeyData size");
static_assert(offsetof(SmcKeyData, result) == 0x28 && offsetof(SmcKeyData, data8) == 0x2a &&
              offsetof(SmcKeyData, bytes) == 0x30, "SmcKeyData layout");

bool holdsEntitlement(task_t task, const char *name) {
    OSObject *value = IOUserClient::copyClientEntitlement(task, name);
    const bool held = (value == kOSBooleanTrue);
    OSSafeReleaseNULL(value);
    return held;
}
}  // namespace

class AppleSMC : public IOService {
    OSDeclareDefaultStructors(AppleSMC)
    IOReturn openClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                        IOUserClient **handler);
public:
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                           IOUserClient **handler) override;
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, IOUserClient **handler) override;
};
OSDefineMetaClassAndStructors(AppleSMC, IOService)

class AppleSMCClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleSMCClient)
    AppleSMC *fOwner = nullptr;
public:
    bool start(IOService *provider) override;
    IOReturn clientClose() override;
    void free() override;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
                            OSObject *target, void *reference) override;
};
OSDefineMetaClassAndStructors(AppleSMCClient, IOUserClient)

IOReturn AppleSMC::openClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                              IOUserClient **handler) {
    if (!handler) return kIOReturnBadArgument;
    *handler = nullptr;
    if (type != kSmcLibClientType && type != kSmcPowerdClientType) {
        return kIOReturnUnsupported;
    }
    const bool platform = owningTask && task_get_platform_binary(owningTask) != 0;
    const bool smc = platform && holdsEntitlement(owningTask, "com.apple.private.applesmc.user-access");
    const bool soc = platform && holdsEntitlement(owningTask, "com.apple.private.iokit.soc-limit");
    if (!platform || !smc || !soc) {
        return kIOReturnNotPrivileged;
    }
    AppleSMCClient *client = OSTypeAlloc(AppleSMCClient);
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(owningTask, securityID, type, properties) || !client->attach(this)) {
        client->release();
        return kIOReturnError;
    }
    if (!client->start(this)) {
        client->detach(this);
        client->release();
        return kIOReturnError;
    }
    *handler = client;
    return kIOReturnSuccess;
}

IOReturn AppleSMC::newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                                 IOUserClient **handler) {
    return openClient(owningTask, securityID, type, properties, handler);
}

IOReturn AppleSMC::newUserClient(task_t owningTask, void *securityID, UInt32 type, IOUserClient **handler) {
    return openClient(owningTask, securityID, type, nullptr, handler);
}

bool AppleSMCClient::start(IOService *provider) {
    fOwner = OSDynamicCast(AppleSMC, provider);
    return fOwner && IOUserClient::start(provider);
}

IOReturn AppleSMCClient::clientClose() {
    __atomic_store_n(&fOwner, nullptr, __ATOMIC_RELEASE);
    if (!isInactive()) terminate();
    return kIOReturnSuccess;
}

void AppleSMCClient::free() {
    __atomic_store_n(&fOwner, nullptr, __ATOMIC_RELEASE);
    IOUserClient::free();
}

IOReturn AppleSMCClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *,
                                        OSObject *, void *) {
    if (!args || isInactive() || !__atomic_load_n(&fOwner, __ATOMIC_ACQUIRE)) {
        return kIOReturnBadArgument;
    }
    if (args->scalarInputCount || args->scalarOutputCount ||
        args->structureInputDescriptor || args->structureOutputDescriptor) {
        return kIOReturnBadArgument;
    }
    if (selector == 0 || selector == 1) {
        return (args->structureInputSize || args->structureOutputSize) ? kIOReturnBadArgument : kIOReturnSuccess;
    }
    if (selector != 2) {
        return kIOReturnUnsupported;
    }
    const uint32_t sz = args->structureInputSize;
    if (!args->structureInput || !args->structureOutput ||
        sz != args->structureOutputSize || (sz != kSmcKeyDataBytes && sz != kSmcKeyDataV2Bytes)) {
        return kIOReturnBadArgument;
    }
    SmcKeyData in = {};
    SmcKeyData out = {};
    memcpy(&in, args->structureInput, sizeof(in));
    out.data8 = in.data8;
    if (in.data8 == kSmcCmdGetKeyFromIndex) {
        out.result = kSmcResultKeyIndexOutOfBounds;
    } else {
        out.key = in.key;
        out.dataSize = in.dataSize;
        out.result = kSmcResultNotFound;
    }
    memset(args->structureOutput, 0, sz);
    memcpy(args->structureOutput, &out, sizeof(out));
    args->structureOutputSize = sz;
    return kIOReturnSuccess;
}

extern "C" void baldur_apple_smc_probe(void) {
    static volatile uint32_t gStarted = 0;
    if (__atomic_load_n(&gStarted, __ATOMIC_ACQUIRE)) return;

    unsigned enabled = 1u;
    (void)PE_parse_boot_argn("baldur-smc", &enabled, sizeof(enabled));
    if (enabled == 0u) return;

    OSDictionary *match = IOService::serviceMatching("AppleSMC");
    IOService *existing = match ? IOService::copyMatchingService(match) : nullptr;
    OSSafeReleaseNULL(match);
    if (existing) {
        existing->release();
        return;
    }

    const OSSymbol *smcSym = OSSymbol::withCString("AppleSMC");
    const OSSymbol *cliSym = OSSymbol::withCString("AppleSMCClient");
    const bool dupMeta = (smcSym && OSMetaClass::getMetaClassWithName(smcSym) != nullptr) ||
                         (cliSym && OSMetaClass::getMetaClassWithName(cliSym) != nullptr);
    OSSafeReleaseNULL(smcSym);
    OSSafeReleaseNULL(cliSym);
    if (dupMeta) {
        printf("BALDUR AppleSMC: metaclass already present, skipping\n");
        return;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        printf("BALDUR AppleSMC: preModLoad failed\n");
        return;
    }
    baldur_apple_smc_static_init();
    if (OSMetaClass::postModLoad(handle) != 0) {
        printf("BALDUR AppleSMC: postModLoad failed\n");
        return;
    }

    IOService *owner = IOService::getResourceService();
    if (!owner) owner = IOService::getPlatform();
    AppleSMC *smc = OSTypeAlloc(AppleSMC);
    if (!smc || !owner || !smc->init() || !smc->attach(owner)) {
        printf("BALDUR AppleSMC: attach failed\n");
        OSSafeReleaseNULL(smc);
        return;
    }
    __atomic_store_n(&gStarted, 1u, __ATOMIC_RELEASE);
    smc->registerService();
    smc->release();
    printf("BALDUR AppleSMC: registered minimal AppleSMC endpoint\n");
}
