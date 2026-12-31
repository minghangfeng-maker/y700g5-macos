// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) macOS 27.3 OS services bootstrap:
//   - AppleKeyStore (per-UID software keybag + SecureToken, aks=1)
//   - FairPlayIdentity (deterministic serial/MLB + FairPlayIOKit fallback + IODTNVRAM MLB/ROM)
//   - SoftwareAES (IOAESAccelerator on Oryon ARMv8.2 Crypto Extensions)
//   - Synthetic en0 Ethernet (for IOTimeSyncFamily / clocksyncd / WindowServer)
//   - NativeSoftGpu (Stage 2 CPU Metal accelerator for WindowServer bring-up)
//   - GopDisplay (macOS 27.3 IOMobileFramebufferLegacy 1904x3040 scanout)
#include <IOKit/IOLib.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSString.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <string.h>

#include "BaldurAddonFw.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" void baldur_aks_meta_init(void) __asm__("__GLOBAL__sub_I_BaldurKeyStore.cpp");
extern "C" void baldur_video_vt_meta_init(void) __asm__("__GLOBAL__sub_I_BaldurVideoVTParavirt.cpp");
extern "C" void baldur_aes_meta_init(void) __asm__("__GLOBAL__sub_I_NativeAES.cpp");
extern "C" void baldur_soft_gpu_meta_init(void) __asm__("__GLOBAL__sub_I_NativeSoftGpu.cpp") __attribute__((weak_import));
extern "C" IOService *native_keyevents_allocate(void);
extern "C" IOService *native_aes_allocate(void);
extern "C" IOService *native_soft_gpu_allocate(void) __attribute__((weak_import));
extern "C" void baldur_fp_publish_platform_properties(void);
extern "C" void baldur_ethernet_probe(void) __attribute__((weak_import));
extern "C" void baldur_syscfg_probe(void);
extern "C" void minimal_appleacm_probe(void);
extern "C" void baldur_bluetooth_probe(void);
extern "C" void baldur_backlight_probe(void);
extern "C" void baldur_apple_smc_probe(void);
extern "C" void baldur_platform_power_probe(void);
extern "C" void baldur_boot_switch_probe(void);
extern "C" void baldur_sdam_probe(void);
extern "C" void baldur_cpufreq_probe(void);
extern "C" void baldur_buttons_probe(void);
extern "C" void baldur_sleep_start(void);
extern "C" void baldur_buttons_diag(int32_t *outStage, uint32_t *outPolls,
                                    uint32_t *outReports, uint32_t *outMask);
extern "C" void baldur_backlight_diag(int32_t *outStage, uint32_t *outLevel,
                                      uint32_t *outWrites, uint32_t *outErrs);
extern "C" void wuji_battery_start(void);
extern "C" void baldur_pmic_sysctls_init(void);
extern "C" void wuji_extdisp_windowserver_exit(void);
extern "C" void baldur_on_extdisp_gone(void) __attribute__((weak_import));
extern "C" void wuji_audio_publish(void);
extern "C" void wuji_audio_start(void);
extern "C" void baldur_video_probe(void);
extern "C" int baldur_video_vt_attach(void);
extern "C" bool baldur_video_diag(int32_t *outStage, int32_t *outErr, uint32_t *outEfuse, uint32_t *outInit);
extern "C" volatile int32_t wuji_soccp_stats[16];
extern "C" volatile int32_t native_battery_stats[16];
extern "C" volatile int32_t native_adsp_stats[16];
extern "C" volatile int32_t native_audio_stats[16];
extern "C" volatile int32_t native_audio_service[8];
extern "C" void native_baldur_gop_display_start(void) __attribute__((weak_import));
extern "C" void native_baldur_a840_start(void) __attribute__((weak_import));
extern "C" void native_baldur_touch_start(void) __attribute__((weak_import));
extern "C" void native_baldur_usbhost_start(void) __attribute__((weak_import));
extern "C" void native_baldur_wifi_start(void) __attribute__((weak_import));
extern "C" void baldur_wifi_diag(uint32_t *outPhase, const char **outStep, int *outErr,
                                 uint32_t *outBss, uint32_t *outState) __attribute__((weak_import));
extern "C" int baldur_a840_ready(void) __attribute__((weak_import));
extern "C" int baldur_a840_accel_ready(void) __attribute__((weak_import));
extern "C" uint32_t baldur_a840_chip_id(void) __attribute__((weak_import));
extern "C" uint32_t baldur_a840_issued(void) __attribute__((weak_import));
extern "C" uint32_t baldur_a840_retired(void) __attribute__((weak_import));
extern "C" uint32_t baldur_a840_prop_reads(void) __attribute__((weak_import));
extern "C" void baldur_touch_diag(const char **outStep, uint32_t *outErr,
                                  uint32_t *outTrim, uint64_t *outPackets,
                                  uint64_t *outReports) __attribute__((weak_import));
extern "C" void baldur_usbhost_diag(const char **outStep, uint32_t *outErr,
                                    uint32_t *outPort, uint32_t *outPorts,
                                    uint32_t *outPortsc0) __attribute__((weak_import));
extern "C" void baldur_gop_diag(uint32_t *outRot, uint64_t *outFrames,
                                uint64_t *outTransfers,
                                uint64_t *outRejected) __attribute__((weak_import));
extern "C" volatile uint32_t native_aes_kat_status;
extern "C" volatile uint32_t native_aes_registered;
extern "C" volatile uint32_t native_aes_interface_status;
extern "C" volatile uint32_t baldur_soft_gpu_prop_reads;
extern "C" volatile int native_gpu_addon_stage;
extern "C" volatile int native_gpu_addon_status;
extern "C" volatile int native_gpu_bundle_protected;
extern "C" volatile int native_gpu_bundle_protect_error;
extern "C" int baldur_usb_cdc_ready(void);
extern "C" const char *baldur_usb_cdc_error(void);
extern "C" void baldur_usb_cdc_diag(unsigned int *out_ev, unsigned int *out_a,
                                    unsigned int *out_b) __attribute__((weak_import));
extern "C" int baldur_usb_cdc_pc_connected(void) __attribute__((weak_import));

namespace {
uint32_t gServicesStarted = 0;
uint32_t gSoftGpuRegistered = 0;
uint32_t gSoftGpuAttempts = 0;
OSReturn gSoftGpuLastLoad = kOSReturnSuccess;
uint32_t gSoftGpuLastSize = 0;
const char *gSoftGpuLastStep = "uninit";
const OSMetaClass *gAesParent = nullptr;
const OSMetaClass *gAccelParent = nullptr;

bool startSoftGpu(IOService *resources, unsigned maxAttempts)
{
    /* Skip NativeSoftGpu when hardware Adreno 840v2 Metal (baldur-a840 >= 2) is
     * active, unless baldur-soft-gpu=2 explicitly forces the CPU Metal path. */
    unsigned softGpuOn = 1;
    PE_parse_boot_argn("baldur-soft-gpu", &softGpuOn, sizeof(softGpuOn));
    unsigned a840Level = 0;
    PE_parse_boot_argn("baldur-a840", &a840Level, sizeof(a840Level));
    if (!softGpuOn || !baldur_soft_gpu_meta_init || !native_soft_gpu_allocate || !resources) {
        gSoftGpuLastStep = !softGpuOn ? "disabled" : "missing-hooks";
        return false;
    }
    if (a840Level >= 2 && softGpuOn != 2) {
        gSoftGpuLastStep = "a840-active";
        return false;
    }
    if (__atomic_load_n(&gSoftGpuRegistered, __ATOMIC_ACQUIRE)) {
        return true;
    }
    const OSSymbol *accName = OSSymbol::withCString("IOAccelerator");
    const OSMetaClass *accMeta = accName ? OSMetaClass::getMetaClassWithName(accName) : nullptr;
    OSReturn gfxLoad = kOSReturnSuccess;
    if (maxAttempts == 0) {
        maxAttempts = 1;
    }
    for (unsigned attempt = 0; !accMeta && attempt < maxAttempts; ++attempt) {
        gSoftGpuAttempts++;
        gfxLoad = OSKextLoadKextWithIdentifier("com.apple.iokit.IOGraphicsFamily");
        accMeta = accName ? OSMetaClass::getMetaClassWithName(accName) : nullptr;
        if (!accMeta && attempt + 1 < maxAttempts) {
            IOSleep(500);
        }
    }
    if (accName) {
        accName->release();
    }
    gSoftGpuLastLoad = gfxLoad;
    gSoftGpuLastSize = accMeta ? accMeta->getClassSize() : 0u;
    printf("BALDUR Services: IOAccelerator load=%x meta=%p size=0x%x (tries=%u)\n",
           gfxLoad, accMeta, gSoftGpuLastSize, gSoftGpuAttempts);
    if (!accMeta) {
        gSoftGpuLastStep = "no-ioaccel";
        return false;
    }
    gAccelParent = accMeta;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        gSoftGpuLastStep = "preModLoad";
        printf("BALDUR Services: NativeSoftGpu preModLoad failed\n");
        return false;
    }
    baldur_soft_gpu_meta_init();
    OSReturn postRc = OSMetaClass::postModLoad(handle);
    if (postRc != kOSReturnSuccess) {
        gSoftGpuLastStep = "postModLoad";
        printf("BALDUR Services: NativeSoftGpu postModLoad failed %x\n", postRc);
        return false;
    }
    IOService *gpu = native_soft_gpu_allocate();
    if (!gpu) {
        gSoftGpuLastStep = "alloc";
        printf("BALDUR Services: NativeSoftGpu alloc failed\n");
        return false;
    }
    if (!gpu->init()) {
        gSoftGpuLastStep = "init";
        printf("BALDUR Services: NativeSoftGpu init failed\n");
        gpu->release();
        return false;
    }
    gpu->setProperty("IOClass", "NativeSoftAccelerator");
    gpu->setProperty("IOProviderClass", "IOResources");
    gpu->setProperty("IOMatchCategory", "NativeSoftAccelerator");
    gpu->setProperty("MetalPluginName", "NativeSoftMetal");
    gpu->setProperty("MetalPluginClassName", "NativeSoftMetalDevice");
    const char *step = !gpu->attach(resources) ? "attach" :
                       !gpu->start(resources) ? "start" : nullptr;
    printf("BALDUR Services: NativeSoftGpu %s\n", step ? step : "started");
    if (step) {
        gSoftGpuLastStep = step;
        gpu->release();
        return false;
    }
    gSoftGpuLastStep = "started";
    __atomic_store_n(&gSoftGpuRegistered, 1u, __ATOMIC_RELEASE);
    return true;
}

void gopDisplayStartThread(void *)
{
    /* Wait briefly for bsd_init / root mount / IOKit matching before probing IOSurfaceRoot. */
    IOSleep(3000);
    OSDictionary *matching = IOService::serviceMatching("IOResources");
    IOService *resources = matching ? IOService::waitForMatchingService(matching, 5000000000ULL) : nullptr;
    if (matching) {
        matching->release();
    }
    if (resources && !__atomic_load_n(&gSoftGpuRegistered, __ATOMIC_ACQUIRE)) {
        (void)startSoftGpu(resources, 6);
    }
    if (native_baldur_gop_display_start) {
        native_baldur_gop_display_start();
    }
    /* Retry SoftGpu after GopDisplay (which waits for IOSurfaceRoot and loads
     * IOGraphicsFamily via IODisplayConnect) so IOAccelerator is guaranteed live. */
    if (resources && !__atomic_load_n(&gSoftGpuRegistered, __ATOMIC_ACQUIRE)) {
        (void)startSoftGpu(resources, 40);
    }
    if (resources) {
        resources->release();
    }
    IOExitThread();
}

void m45DiagThread(void *)
{
    const unsigned waits[3] = {20000u, 25000u, 30000u};
    for (unsigned i = 0; i < 3u; ++i) {
        IOSleep(waits[i]);
        const char *tStep = "na";
        uint32_t tErr = 0, tTrim = 0;
        uint64_t tPkt = 0, tRpt = 0;
        if (baldur_touch_diag) {
            baldur_touch_diag(&tStep, &tErr, &tTrim, &tPkt, &tRpt);
        }
        const char *uStep = "na";
        uint32_t uErr = 0, uPort = 0, uPorts = 0, uSc = 0;
        if (baldur_usbhost_diag) {
            baldur_usbhost_diag(&uStep, &uErr, &uPort, &uPorts, &uSc);
        }
        uint32_t gRot = 0;
        uint64_t gFrm = 0, gXfr = 0, gRej = 0;
        if (baldur_gop_diag) {
            baldur_gop_diag(&gRot, &gFrm, &gXfr, &gRej);
        }
        const char *cErr = baldur_usb_cdc_error();
        unsigned int cEv = 0, cA = 0, cB = 0;
        if (baldur_usb_cdc_diag) {
            baldur_usb_cdc_diag(&cEv, &cA, &cB);
        }
        const int cReady = baldur_usb_cdc_ready();
        const int cPc = (cReady && baldur_usb_cdc_pc_connected) ? baldur_usb_cdc_pc_connected() : 0;
        uint32_t wPhase = 0, wBss = 0, wState = 0;
        const char *wStep = "off";
        int wErr = 0;
        if (baldur_wifi_diag) {
            baldur_wifi_diag(&wPhase, &wStep, &wErr, &wBss, &wState);
        }
        int32_t blStg = 0;
        uint32_t blLvl = 0, blWr = 0, blErr = 0;
        baldur_backlight_diag(&blStg, &blLvl, &blWr, &blErr);
        int32_t btnStg = 0;
        uint32_t btnPolls = 0, btnRpts = 0, btnMask = 0;
        baldur_buttons_diag(&btnStg, &btnPolls, &btnRpts, &btnMask);
        int32_t vpuStg = 0, vpuErr = 0;
        uint32_t vpuEfuse = 0, vpuInit = 0;
        const bool vpuActive = baldur_video_diag(&vpuStg, &vpuErr, &vpuEfuse, &vpuInit);
        printf("BALDUR M45-DIAG#%u: cdc=%d(%s,pc=%d,tr=%u:%x/%x) touch=%s(e=%x,id=%08x,p=%llu/%llu) "
               "usbhost=%s(e=%x,p=%u/%u,sc=%08x) wifi=p%u(%s,e=%d,bss=%u,st=%u) bl=s%d(l=%u,w=%u/%u) "
               "btn=s%d(p=%u,r=%u,m=%x) bat=s%d/soc%d(%d%%,%dmV,%dmA,c=%d) aud=ad%d/au%d/sv%d(a=%x,p=%x) gop=rot%u(f=%llu,t=%llu,rej=%llu)\n",
               i + 1u, cReady, cErr ? cErr : "ok", cPc, cEv, cA, cB,
               tStep ? tStep : "?", tErr, tTrim,
               (unsigned long long)tPkt, (unsigned long long)tRpt,
               uStep ? uStep : "?", uErr, uPort, uPorts, uSc,
               wPhase, wStep ? wStep : "?", wErr, wBss, wState,
               blStg, blLvl, blWr, blErr,
               btnStg, btnPolls, btnRpts, btnMask,
               (int)native_battery_stats[0], (int)wuji_soccp_stats[0],
               (int)native_battery_stats[1], (int)native_battery_stats[2],
               (int)native_battery_stats[3], (int)native_battery_stats[6],
               (int)native_adsp_stats[0], (int)native_audio_stats[0],
               (int)native_audio_service[0], (unsigned)native_audio_stats[6],
               (unsigned)native_audio_stats[7],
               gRot, (unsigned long long)gFrm, (unsigned long long)gXfr,
               (unsigned long long)gRej);
        if (vpuActive) {
            printf("BALDUR VPU-DIAG#%u: stage=%d err=%d efuse=%#x init=%u\n",
                   i + 1u, vpuStg, vpuErr, vpuEfuse, vpuInit);
        }
    }
    IOExitThread();
}
}

extern "C" const OSMetaClass *native_baldur_aes_parent(void)
{
    if (!gAesParent) {
        panic("BALDUR Services: IOAESAccelerator parent not resolved before NativeAES metaclass init");
    }
    return gAesParent;
}

extern "C" const OSMetaClass *native_baldur_accel_parent(void)
{
    if (!gAccelParent) {
        panic("BALDUR Services: IOAccelerator parent not resolved before NativeSoftGpu metaclass init");
    }
    return gAccelParent;
}

extern "C" void native_baldur_services_start(void)
{
    if (__atomic_exchange_n(&gServicesStarted, 1u, __ATOMIC_ACQ_REL)) {
        return;
    }

    /* Pre-cache A840v2 firmware blobs from NGPUADD2 synchronously before launchd
     * invokes native_gpu_addon_release() and frees /chosen/memory-map/GpuAddon. */
    (void)baldur_addon_fw_precache_a840();

    /* Publish deterministic root serial-number / mlb-serial-number for apsd/akd/App Store. */
    baldur_fp_publish_platform_properties();

    /* 1. Load IOCryptoAcceleratorFamily so IOAESAccelerator metaclass is live. */
    OSReturn aesLoad = OSKextLoadKextWithIdentifier("com.apple.iokit.IOCryptoAcceleratorFamily");
    const OSSymbol *aesName = OSSymbol::withCString("IOAESAccelerator");
    const OSMetaClass *aesMeta = aesName ? OSMetaClass::getMetaClassWithName(aesName) : nullptr;
    if (aesName) {
        aesName->release();
    }
    uint32_t aesSize = aesMeta ? aesMeta->getClassSize() : 0u;
    printf("BALDUR Services: IOAESAccelerator load=%x meta=%p size=0x%x\n",
           aesLoad, aesMeta, aesSize);
    bool aesParentOk = (aesMeta != nullptr && aesSize == 0x120u);
    if (aesParentOk) {
        gAesParent = aesMeta;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        printf("BALDUR Services: preModLoad failed\n");
        return;
    }
    baldur_aks_meta_init();
    baldur_video_vt_meta_init();
    if (aesParentOk) {
        baldur_aes_meta_init();
    }
    OSReturn status = OSMetaClass::postModLoad(handle);
    if (status != kOSReturnSuccess) {
        printf("BALDUR Services: postModLoad failed %x\n", status);
        return;
    }

    OSDictionary *matching = IOService::serviceMatching("IOResources");
    IOService *resources = matching ? IOService::waitForMatchingService(matching, 5000000000ULL) : nullptr;
    if (matching) {
        matching->release();
    }
    if (!resources) {
        printf("BALDUR Services: IOResources unavailable\n");
        return;
    }

    if (IOService *aks = native_keyevents_allocate()) {
        const char *step = nullptr;
        if (!aks->init()) {
            step = "init";
        } else if (!aks->attach(resources)) {
            step = "attach";
        } else if (!aks->start(resources)) {
            step = "start";
            aks->detach(resources);
        }
        if (step) {
            aks->release();
        }
        printf("BALDUR Services: AppleKeyStore %s\n", step ? step : "started");
    }

    baldur_syscfg_probe();
    minimal_appleacm_probe();

    if (aesParentOk) {
        if (IOService *aes = native_aes_allocate()) {
            const char *step = !aes->init() ? "init" : !aes->attach(resources) ? "attach" :
                               !aes->start(resources) ? "start" : nullptr;
            printf("BALDUR Services: SoftwareAES %s kat=%u reg=%u iface=%u\n",
                   step ? step : "started",
                   native_aes_kat_status, native_aes_registered, native_aes_interface_status);
        }
    }

    const char *usbErr = baldur_usb_cdc_error();
    printf("BALDUR Services: usb_cdc ready=%d err=%s\n",
           baldur_usb_cdc_ready(), usbErr ? usbErr : "ok");

    (void)startSoftGpu(resources, 1);

    if (native_baldur_a840_start) {
        native_baldur_a840_start();
    }

    if (native_baldur_touch_start) {
        native_baldur_touch_start();
    }

    if (native_baldur_usbhost_start) {
        native_baldur_usbhost_start();
    }

    if (native_baldur_wifi_start) {
        native_baldur_wifi_start();
    }

    if (baldur_ethernet_probe) {
        baldur_ethernet_probe();
    }

    baldur_bluetooth_probe();
    baldur_platform_power_probe();
    baldur_apple_smc_probe();
    baldur_boot_switch_probe();
    baldur_sdam_probe();
    baldur_cpufreq_probe();
    baldur_backlight_probe();
    baldur_buttons_probe();
    baldur_sleep_start();
    wuji_battery_start();
    baldur_pmic_sysctls_init();
    wuji_audio_publish();
    wuji_audio_start();
    baldur_video_probe();
    (void)baldur_video_vt_attach();

    if (native_baldur_gop_display_start) {
        IOThread thr = IOCreateThread(gopDisplayStartThread, nullptr);
        printf("BALDUR Services: GopDisplay async thread=%p\n", (void *)thr);
    }

    (void)IOCreateThread(m45DiagThread, nullptr);
}

/* ---- macOS 27.3 OS profile symbol contract ---------------------------------
 * native_exit_trace: exit() trace hook (macos-droidvm-k27-parity), defined
 * strongly here so arm64e ld64 -fixup_chains binds it statically with zero
 * chained-fixup imports.
 * (native_gpu_addon_stage is defined in bsd/kern/kern_exec.c when
 *  CONFIG_XNU_OWNER_DATA_MOUNT=y via zzy-native-gpu-addon-mount.patch;
 *  native_gpu_addon_release is static in kern_exec.c.)
 */
extern "C" void native_exit_trace(int pid, const char *name, int status)
{
    if (!name) {
        return;
    }
    const bool isGui = (strcmp(name, "WindowServer") == 0 || strcmp(name, "loginwindow") == 0);
    const bool isSpam = (strcmp(name, "xpcproxy") == 0 || strcmp(name, "bluetoothd") == 0);
    if (isSpam) {
        static uint32_t spamExits = 0;
        if (__atomic_fetch_add(&spamExits, 1u, __ATOMIC_RELAXED) >= 6u) {
            return;
        }
    }
    if (status != 0 || isGui || strcmp(name, "launchd") == 0) {
        printf("BALDUR EXIT: pid=%d proc=%s status=0x%x\n", pid, name, (unsigned)status);
    }
    if (strcmp(name, "WindowServer") == 0) {
        wuji_extdisp_windowserver_exit();
        if (baldur_on_extdisp_gone) {
            baldur_on_extdisp_gone();
        }
    }
    if (isGui) {
        const char *uerr = baldur_usb_cdc_error();
        const char *tStep = "na";
        uint32_t tErr = 0, tTrim = 0;
        uint64_t tPkt = 0, tRpt = 0;
        if (baldur_touch_diag) {
            baldur_touch_diag(&tStep, &tErr, &tTrim, &tPkt, &tRpt);
        }
        const char *hStep = "na";
        uint32_t hErr = 0, hPort = 0, hPorts = 0, hSc = 0;
        if (baldur_usbhost_diag) {
            baldur_usbhost_diag(&hStep, &hErr, &hPort, &hPorts, &hSc);
        }
        uint32_t gRot = 0;
        uint64_t gFrm = 0, gXfr = 0, gRej = 0;
        if (baldur_gop_diag) {
            baldur_gop_diag(&gRot, &gFrm, &gXfr, &gRej);
        }
        printf("BALDUR M45: touch=%s(e=%x,id=%08x,p=%llu/%llu) usbhost=%s(e=%x,p=%u/%u,sc=%08x) gop=rot%u(f=%llu,t=%llu,rej=%llu)\n",
               tStep ? tStep : "?", tErr, tTrim,
               (unsigned long long)tPkt, (unsigned long long)tRpt,
               hStep ? hStep : "?", hErr, hPort, hPorts, hSc,
               gRot, (unsigned long long)gFrm, (unsigned long long)gXfr,
               (unsigned long long)gRej);
        if (baldur_a840_ready) {
            printf("BALDUR DIAG: softgpu=%u(try=%u,rc=%x,sz=%x,step=%s) reads=%u "
                   "a840=%d/%d(id=%x,f=%u/%u,r=%u) addon=%d/%d prot=%d/%d usb=%d(%s)\n",
                   (unsigned)__atomic_load_n(&gSoftGpuRegistered, __ATOMIC_ACQUIRE),
                   (unsigned)gSoftGpuAttempts,
                   (unsigned)gSoftGpuLastLoad,
                   (unsigned)gSoftGpuLastSize,
                   gSoftGpuLastStep ? gSoftGpuLastStep : "?",
                   (unsigned)__atomic_load_n(&baldur_soft_gpu_prop_reads, __ATOMIC_RELAXED),
                   baldur_a840_ready(),
                   baldur_a840_accel_ready ? baldur_a840_accel_ready() : 0,
                   (unsigned)(baldur_a840_chip_id ? baldur_a840_chip_id() : 0u),
                   (unsigned)(baldur_a840_issued ? baldur_a840_issued() : 0u),
                   (unsigned)(baldur_a840_retired ? baldur_a840_retired() : 0u),
                   (unsigned)(baldur_a840_prop_reads ? baldur_a840_prop_reads() : 0u),
                   native_gpu_addon_stage,
                   native_gpu_addon_status,
                   native_gpu_bundle_protected,
                   native_gpu_bundle_protect_error,
                   baldur_usb_cdc_ready(),
                   uerr ? uerr : "ok");
        } else {
            printf("BALDUR DIAG: softgpu=%u(try=%u,rc=%x,sz=%x,step=%s) reads=%u addon=%d/%d prot=%d/%d usb=%d(%s)\n",
                   (unsigned)__atomic_load_n(&gSoftGpuRegistered, __ATOMIC_ACQUIRE),
                   (unsigned)gSoftGpuAttempts,
                   (unsigned)gSoftGpuLastLoad,
                   (unsigned)gSoftGpuLastSize,
                   gSoftGpuLastStep ? gSoftGpuLastStep : "?",
                   (unsigned)__atomic_load_n(&baldur_soft_gpu_prop_reads, __ATOMIC_RELAXED),
                   native_gpu_addon_stage,
                   native_gpu_addon_status,
                   native_gpu_bundle_protected,
                   native_gpu_bundle_protect_error,
                   baldur_usb_cdc_ready(),
                   uerr ? uerr : "ok");
        }
    }
}
