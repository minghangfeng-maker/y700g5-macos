// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) read-only SysCfg service (AppleDiagnosticDataAccessReadOnly).
// Completes macOS 27.3 MobileGestalt's 5s wait in sandboxed WebContent/Safari processes
// without exposing any flash device or user client. Default ON (disable via baldur-syscfg=0).
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
void baldur_syscfg_static_init(void) __asm__("__GLOBAL__sub_I_BaldurSysCfg.cpp");
void baldur_syscfg_probe(void);
}

class AppleDiagnosticDataAccessReadOnly : public IOService {
    OSDeclareDefaultStructors(AppleDiagnosticDataAccessReadOnly)
};

OSDefineMetaClassAndStructors(AppleDiagnosticDataAccessReadOnly, IOService)

extern "C" void baldur_syscfg_probe(void) {
    static volatile uint32_t gDone = 0;
    if (__atomic_exchange_n(&gDone, 1u, __ATOMIC_ACQ_REL)) return;

    uint32_t enabled = 1u;
    (void)PE_parse_boot_argn("baldur-syscfg", &enabled, sizeof(enabled));
    if (enabled == 0u) return;

    if (const OSSymbol *clsSym = OSSymbol::withCStringNoCopy("AppleDiagnosticDataAccessReadOnly")) {
        const bool alreadyExists = (OSMetaClass::getMetaClassWithName(clsSym) != nullptr);
        clsSym->release();
        if (alreadyExists) {
            printf("BALDUR SysCfg: AppleDiagnosticDataAccessReadOnly already registered; skipping\n");
            return;
        }
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        printf("BALDUR SysCfg: preModLoad failed\n");
        return;
    }
    baldur_syscfg_static_init();
    if (OSMetaClass::postModLoad(handle) != 0) {
        printf("BALDUR SysCfg: postModLoad failed\n");
        return;
    }

    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    IOService *provider = OSDynamicCast(IOService, chosen);
    if (provider == nullptr) {
        provider = IOService::getPlatform();
    }
    if (provider == nullptr) {
        OSSafeReleaseNULL(chosen);
        return;
    }

    OSData *data = nullptr;
    bool placeholder = false;
    if (chosen != nullptr) {
        OSObject *source = chosen->copyProperty("syscfg-v2-data");
        data = OSDynamicCast(OSData, source);
        if (data != nullptr) data->retain();
        OSSafeReleaseNULL(source);
    }
    if (data == nullptr) {
        uint8_t ff[24];
        memset(ff, 0xff, sizeof(ff));
        data = OSData::withBytes(ff, sizeof(ff));
        placeholder = true;
    }

    AppleDiagnosticDataAccessReadOnly *service = OSTypeAlloc(AppleDiagnosticDataAccessReadOnly);
    if (data == nullptr || service == nullptr || !service->init() ||
        !service->setProperty("AppleDiagnosticDataSysCfg", data)) {
        OSSafeReleaseNULL(service);
        OSSafeReleaseNULL(data);
        OSSafeReleaseNULL(chosen);
        return;
    }
    if (!service->attach(provider) || !service->start(provider)) {
        service->detach(provider);
        service->release();
        OSSafeReleaseNULL(data);
        OSSafeReleaseNULL(chosen);
        return;
    }
    service->registerService();
    printf("BALDUR SysCfg: AppleDiagnosticDataAccessReadOnly published on %s (%u B %s)\n",
           provider->getName(), data->getLength(),
           placeholder ? "0xff placeholder" : "chosen/syscfg-v2-data");
    service->release();
    data->release();
    OSSafeReleaseNULL(chosen);
}
