// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) Adreno 840v2 TurnipMetal startup coordinator.
// Runs hardware bring-up on a dedicated kernel thread, waits for IOSurfaceRoot,
// resolves com.apple.iokit.IOSurface KPIs, starts TurnipMetal's GpuDevice,
// attaches GIC SPI 300 (INTID 332), publishes NativeAdrenoGpu ONLY after all
// resources are ready, and registers deferred AGXAccelerator.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <string.h>

#include "BaldurA840Regs.h"
#include "BaldurIosurfaceResolver.h"
#include "BaldurTurnipGpu.h"
#include "core/GpuUserClient.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" void baldur_turnip_accel_meta_init(void) __asm__("__GLOBAL__sub_I_BaldurTurnipAccel.cpp");
extern "C" IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                                      uint32_t *readback, uint64_t *router) __attribute__((weak_import));
extern "C" IOReturn armcpu_spi_mask(uint32_t intid, bool masked) __attribute__((weak_import));

class BaldurTurnipGpuService : public IOService {
    OSDeclareDefaultStructors(BaldurTurnipGpuService)
public:
    bool start(IOService *provider) override;
    void publish();
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                           OSDictionary *properties, IOUserClient **handler) override;
};
OSDefineMetaClassAndStructors(BaldurTurnipGpuService, IOService)

bool BaldurTurnipGpuService::start(IOService *provider)
{
    if (!IOService::start(provider)) {
        return false;
    }
    setName("NativeAdrenoGpu");
    const uint32_t vendorLe = 0x5143u; /* Qualcomm PCI vendor ID */
    const uint32_t chipLe = baldur_a840_chip_id();
    if (OSData *d = OSData::withBytes(&vendorLe, sizeof(vendorLe))) {
        setProperty("vendor-id", d);
        d->release();
    }
    if (OSData *d = OSData::withBytes(&chipLe, sizeof(chipLe))) {
        setProperty("device-id", d);
        d->release();
    }
    if (OSData *d = OSData::withBytes("sgx", sizeof("sgx"))) {
        setProperty("device_type", d);
        d->release();
    }
    /* Do NOT registerService() yet; caller invokes publish() once GpuDevice + IRQ are ready. */
    return true;
}

void BaldurTurnipGpuService::publish()
{
    registerService();
    printf("BALDUR TurnipGpu: published NativeAdrenoGpu (chip_id=%#x, TurnipMetal ABI v%u)\n",
           baldur_a840_chip_id(), static_cast<unsigned>(GpuAbiVersion));
}

IOReturn BaldurTurnipGpuService::newUserClient(task_t owningTask, void *securityID, UInt32 type,
                                               OSDictionary *properties, IOUserClient **handler)
{
    return GpuNewUserClient(this, owningTask, securityID, type, properties, handler);
}

namespace {

uint32_t gStarted = 0;
uint32_t gAccelRegistered = 0;
uint32_t gIrqAttached = 0;
BaldurTurnipGpuService *gPublishedGpu = nullptr;
const OSMetaClass *gTurnipAccelParent = nullptr;

bool debugLogsEnabled(void)
{
    uint32_t dbg = 0u;
    return PE_parse_boot_argn("baldur-turnip-debug", &dbg, sizeof(dbg)) != 0 && dbg != 0u;
}

bool turnipIrqMask(bool masked)
{
    if (!armcpu_spi_mask || !__atomic_load_n(&gIrqAttached, __ATOMIC_ACQUIRE)) {
        return false;
    }
    const IOReturn rc = armcpu_spi_mask(A840_GIC_GPU_INTID, masked);
    if (rc != kIOReturnSuccess) {
        printf("BALDUR TurnipGpu: GIC SPI 300 mask(%u) failed rc=%#x\n",
               masked ? 1u : 0u, static_cast<unsigned>(rc));
        return false;
    }
    return true;
}

void turnipIrqHandler(void *)
{
    if (baldur_turnip_hw_irq() != 0) {
        (void)turnipIrqMask(true);
        baldur_turnip_hw_irq_set_polling(true);
    }
}

void turnipIrqEnable(void)
{
    if (!armcpu_spi_attach) {
        printf("BALDUR TurnipGpu: armcpu_spi_attach unavailable; running in polled fence mode\n");
        baldur_turnip_hw_irq_set_polling(true);
        return;
    }
    if (__atomic_exchange_n(&gIrqAttached, 1u, __ATOMIC_ACQ_REL)) {
        if (turnipIrqMask(false)) {
            baldur_turnip_hw_irq_set_polling(false);
        } else {
            baldur_turnip_hw_irq_set_polling(true);
        }
        return;
    }
    uint32_t readback = 0;
    uint64_t router = 0;
    const IOReturn rc = armcpu_spi_attach(A840_GIC_GPU_INTID, false, turnipIrqHandler, nullptr, &readback, &router);
    printf("BALDUR TurnipGpu: GIC SPI 300 (INTID %u, level) attach rc=%#x rb=%#x router=%#llx\n",
           A840_GIC_GPU_INTID, static_cast<unsigned>(rc), readback, static_cast<unsigned long long>(router));
    if (rc != kIOReturnSuccess) {
        __atomic_store_n(&gIrqAttached, 0u, __ATOMIC_RELEASE);
        baldur_turnip_hw_irq_set_polling(true);
    } else {
        baldur_turnip_hw_irq_set_polling(false);
    }
}

bool waitForIosurfaceRoot(void)
{
    for (unsigned attempt = 0; attempt < 60u; ++attempt) {
        (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IOSurface");
        OSDictionary *match = IOService::nameMatching("IOSurfaceRoot");
        IOService *root = match ? IOService::copyMatchingService(match) : nullptr;
        if (match) {
            match->release();
        }
        if (root) {
            root->release();
            if (BaldurIosurfaceResolve() != nullptr) {
                return true;
            }
        }
        IOSleep(250);
    }
    return BaldurIosurfaceResolve() != nullptr;
}

bool publishAndStartGpuDevice(void)
{
    IOService *root = IOService::getServiceRoot();
    BaldurTurnipGpuService *gpu = OSTypeAlloc(BaldurTurnipGpuService);
    if (!gpu || !root || !gpu->init() || !gpu->attach(root)) {
        if (gpu) {
            gpu->release();
        }
        printf("BALDUR TurnipGpu: failed to attach NativeAdrenoGpu service\n");
        return false;
    }
    if (!gpu->start(root)) {
        gpu->detach(root);
        gpu->release();
        printf("BALDUR TurnipGpu: NativeAdrenoGpu start failed\n");
        return false;
    }
    const IOReturn rc = baldur_turnip_publish_and_start(gpu);
    if (rc != kIOReturnSuccess) {
        /* Reverse-order teardown: clear global device/service refs before stopping & releasing gpu. */
        baldur_turnip_unpublish_and_stop();
        gpu->stop(root);
        gpu->detach(root);
        gpu->release();
        printf("BALDUR TurnipGpu: GpuStart failed (%#x); torn down cleanly\n", static_cast<unsigned>(rc));
        return false;
    }
    baldur_turnip_hw_irq_attach(turnipIrqEnable, turnipIrqMask);
    __atomic_store_n(&gPublishedGpu, gpu, __ATOMIC_RELEASE);
    gpu->publish();
    return true;
}

bool registerAccelerator(void)
{
    if (__atomic_load_n(&gAccelRegistered, __ATOMIC_ACQUIRE)) {
        return true;
    }
    IOService *published = __atomic_load_n(&gPublishedGpu, __ATOMIC_ACQUIRE);
    if (!published) {
        printf("BALDUR TurnipGpu: NativeAdrenoGpu unavailable; skipping AGXAccelerator\n");
        return false;
    }

    const OSSymbol *accName = OSSymbol::withCString("IOAccelerator");
    const OSMetaClass *accMeta = accName ? OSMetaClass::getMetaClassWithName(accName) : nullptr;
    OSReturn gfxLoad = kOSReturnSuccess;
    for (unsigned attempt = 0; !accMeta && attempt < 60u; ++attempt) {
        gfxLoad = OSKextLoadKextWithIdentifier("com.apple.iokit.IOGraphicsFamily");
        accMeta = accName ? OSMetaClass::getMetaClassWithName(accName) : nullptr;
        if (!accMeta && attempt + 1u < 60u) {
            IOSleep(250);
        }
    }
    if (accName) {
        accName->release();
    }
    const uint32_t parentSize = accMeta ? accMeta->getClassSize() : 0u;
    const uint32_t ownSize = baldur_turnip_accel_instance_size();
    if (debugLogsEnabled()) {
        printf("BALDUR TurnipGpu: IOAccelerator load=%x meta=%p size=0x%x (own=0x%x)\n",
               gfxLoad, static_cast<const void *>(accMeta), parentSize, ownSize);
    } else {
        printf("BALDUR TurnipGpu: IOAccelerator load=%x present=%u size=0x%x (own=0x%x)\n",
               gfxLoad, accMeta ? 1u : 0u, parentSize, ownSize);
    }
    if (!accMeta || parentSize > ownSize) {
        printf("BALDUR TurnipGpu: IOAccelerator parent unavailable or oversized\n");
        return false;
    }

    gTurnipAccelParent = accMeta;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        printf("BALDUR TurnipGpu: AGXAccelerator preModLoad failed\n");
        return false;
    }
    baldur_turnip_accel_meta_init();
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    if (postRc != kOSReturnSuccess) {
        printf("BALDUR TurnipGpu: AGXAccelerator postModLoad failed %x\n", postRc);
        return false;
    }

    IOService *accel = baldur_turnip_accel_allocate();
    if (!accel) {
        printf("BALDUR TurnipGpu: AGXAccelerator alloc failed\n");
        return false;
    }
    if (!accel->init()) {
        printf("BALDUR TurnipGpu: AGXAccelerator init failed\n");
        accel->release();
        return false;
    }
    if (!accel->attach(published)) {
        printf("BALDUR TurnipGpu: AGXAccelerator attach failed\n");
        accel->release();
        return false;
    }
    if (!accel->start(published)) {
        printf("BALDUR TurnipGpu: AGXAccelerator start failed\n");
        accel->detach(published);
        accel->release();
        return false;
    }
    __atomic_store_n(&gAccelRegistered, 1u, __ATOMIC_RELEASE);
    return true;
}

void turnipStartThread(void *arg)
{
    const unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    uint32_t delaySec = 3u;
    if (!PE_parse_boot_argn("baldur-turnip-delay", &delaySec, sizeof(delaySec))) {
        (void)PE_parse_boot_argn("baldur-a840-delay", &delaySec, sizeof(delaySec));
    }
    if (delaySec > 60u) {
        delaySec = 60u;
    }
    if (delaySec > 0u) {
        IOSleep(delaySec * 1000u);
    }

    if (!waitForIosurfaceRoot()) {
        printf("BALDUR TurnipGpu: com.apple.iokit.IOSurface unavailable; aborting GPU start\n");
        IOExitThread();
        return;
    }

    const int ready = baldur_turnip_hw_bringup();
    if (ready) {
        if (publishAndStartGpuDevice()) {
            if (mode >= 2u) {
                (void)registerAccelerator();
            }
        }
    } else {
        printf("BALDUR TurnipGpu: Adreno 840v2 hardware bring-up did not reach ready\n");
    }
    IOExitThread();
}

} // namespace

extern "C" IOService *baldur_turnip_published_service(void)
{
    return __atomic_load_n(&gPublishedGpu, __ATOMIC_ACQUIRE);
}

extern "C" const OSMetaClass *native_baldur_turnip_accel_parent(void)
{
    if (!gTurnipAccelParent) {
        panic("BALDUR TurnipGpu: IOAccelerator parent not resolved before AGXAccelerator metaclass init");
    }
    return gTurnipAccelParent;
}

extern "C" int baldur_a840_accel_ready(void)
{
    return __atomic_load_n(&gAccelRegistered, __ATOMIC_ACQUIRE) ? 1 : 0;
}

extern "C" void native_baldur_turnip_start(void)
{
    unsigned mode = 0;
    if (PE_parse_boot_argn("baldur-turnip-gpu", &mode, sizeof(mode))) {
        /* Explicit baldur-turnip-gpu=0 overrides legacy baldur-a840 / baldur-gpu-hw flags. */
        if (!mode) {
            return;
        }
    } else {
        unsigned hw = 0;
        if (PE_parse_boot_argn("baldur-gpu-hw", &hw, sizeof(hw)) && hw) {
            mode = (hw >= 2u) ? hw : 2u;
        } else {
            (void)PE_parse_boot_argn("baldur-a840", &mode, sizeof(mode));
        }
    }
    if (!mode) {
        return;
    }
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL)) {
        return;
    }
    IOThread thr = IOCreateThread(turnipStartThread, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)));
    if (!thr) {
        __atomic_store_n(&gStarted, 0u, __ATOMIC_RELEASE);
        printf("BALDUR TurnipGpu: failed to create async bring-up thread (mode=%u)\n", mode);
        return;
    }
    if (debugLogsEnabled()) {
        printf("BALDUR TurnipGpu: async bring-up mode=%u thread=%p\n", mode, static_cast<void *>(thr));
    } else {
        printf("BALDUR TurnipGpu: async bring-up started (mode=%u)\n", mode);
    }
}

extern "C" void native_baldur_a840_start(void)
{
    native_baldur_turnip_start();
}
