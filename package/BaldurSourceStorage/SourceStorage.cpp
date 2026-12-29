// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adapted from UniXNU/UniXNU-sheng@1108068537d5396edb2c63b2f8c6f5b97b0a4bbc,
// package/SourceStorage.cpp. This slice starts only authenticated, read-only UFS.
// See BaldurSourceStorage/README.md for the separate ABI and integration gates.
#include <IOKit/IOService.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOStorageProtocolCharacteristics.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSString.h>
#include <libkern/OSKextLib.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

extern kmod_info_t g_kernel_kmod_info;
extern "C" void source_storage_base_init(void) __asm__("__GLOBAL__sub_I_IOBlockStorageDevice.cpp");
extern "C" void source_storage_ufs_init(void) __asm__("__GLOBAL__sub_I_NativeUfs.cpp");
extern "C" void source_storage_ram_init(void) __asm__("__GLOBAL__sub_I_NativeRamBlock.cpp");
extern "C" IOService *native_ufs_source_create(void);
extern "C" bool native_source_root_policies_load(void);
extern "C" volatile uint32_t native_ufs_root_step;
extern "C" const char *volatile native_ufs_root_failure;

// Weak fallback when CONFIG_XNU_BOOT_PROGRESS=n (NativeUfs calls boot_progress_poll
// strongly under NATIVE_UFS_SOURCE_API=1 to avoid weak PAC import overhead).
extern "C" __attribute__((weak)) void boot_progress_poll(void) {}

namespace {
const OSMetaClass *storageParent;
IOService *storageDriver;
uint32_t attempted;

void markRamDiskInternalVirtual(IOService *disk)
{
    // Match NativeUfs.cpp / IOStorageProtocolCharacteristics.h: Virtual Interface + Internal
    // so Disk Arbitration and System Settings -> Storage classify the Data RAM disk as internal.
    // NativeRamBlock::start() publishes Device Characteristics (Solid State) before registerService().
    OSDictionary *protocol = OSDictionary::withCapacity(2);
    OSString *location = OSString::withCString(kIOPropertyInternalKey);
    OSString *interconnect = OSString::withCString(kIOPropertyPhysicalInterconnectTypeVirtual);
    const bool published = protocol && location && interconnect &&
        protocol->setObject(kIOPropertyPhysicalInterconnectLocationKey, location) &&
        protocol->setObject(kIOPropertyPhysicalInterconnectTypeKey, interconnect) &&
        disk->setProperty(kIOPropertyProtocolCharacteristicsKey, protocol);
    OSSafeReleaseNULL(interconnect);
    OSSafeReleaseNULL(location);
    OSSafeReleaseNULL(protocol);
    if (!published) {
        printf("BALDUR SourceStorage: warning: failed to publish RAM disk protocol characteristics\n");
    }
}
}

// Synchronous boot-progress checkpoints for the UFS takeover path.
//
// Source: BALDUR device source storage (this file). Reason: the device photo
// IMG20261120171040 reached "source-storage-start begin" with no "done", no
// panic and ERR=0, so execution is inside this function but the 0032 markers
// cannot show which call blocks. Each step writes a text line into the live
// capture ring (the console tap on printf) and immediately refreshes the
// on-screen scroll log. The refresh is synchronous because a halted path may
#define BALDUR_SS_STEP(label)                                    \
    do {                                                          \
        printf("BALDUR SourceStorage: " label "\n");             \
    } while (0)

// The generated public base implementation registers below the original class.
// Keep the C++ class name for compiler-authored arm64e PAC discriminators.
extern "C" const OSMetaClass *native_source_storage_parent(void)
{
    if (!storageParent) panic("BALDUR SourceStorage: base registered before original family");
    return storageParent;
}

// The device's conditional strong bsd_init hook calls this after vfsinit,
// before root discovery. The boot argument remains an explicit runtime gate.
extern "C" void native_source_storage_start(void)
{
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("native-source-storage", &enabled, sizeof(enabled)) || enabled != 1) return;
    if (__atomic_exchange_n(&attempted, 1, __ATOMIC_ACQ_REL)) return;

    BALDUR_SS_STEP("gate-passed");

    BALDUR_SS_STEP("kext-ioStorage-begin");
    OSReturn status = OSKextLoadKextWithIdentifier("com.apple.iokit.IOStorageFamily");
    if (status != kOSReturnSuccess)
        panic("BALDUR SourceStorage: IOStorageFamily load failed %x", status);
    BALDUR_SS_STEP("kext-ioStorage-done");

    BALDUR_SS_STEP("base-class-lookup-begin");
    const OSSymbol *name = OSSymbol::withCString("IOBlockStorageDevice");
    storageParent = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
    if (name) name->release();
    // A runtime size check supplements the separate binary dispatch/PAC audit.
    if (!storageParent || storageParent->getClassSize() != sizeof(IOBlockStorageDevice))
        panic("BALDUR SourceStorage: base size %u differs from source %lu",
              storageParent ? storageParent->getClassSize() : 0, sizeof(IOBlockStorageDevice));
    BALDUR_SS_STEP("base-class-lookup-done");

    BALDUR_SS_STEP("root-policy-begin");
    if (!native_source_root_policies_load())
        panic("BALDUR SourceStorage: root policy handoff authentication failed");
    BALDUR_SS_STEP("root-policy-done");

    BALDUR_SS_STEP("kext-apfs-begin");
    status = OSKextLoadKextWithIdentifier("com.apple.filesystems.apfs");
    if (status != kOSReturnSuccess)
        panic("BALDUR SourceStorage: APFS load failed %x", status);
    BALDUR_SS_STEP("kext-apfs-done");

    BALDUR_SS_STEP("premodload-begin");
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) panic("BALDUR SourceStorage: cannot begin class registration");
    BALDUR_SS_STEP("premodload-done");

    BALDUR_SS_STEP("class-reg-base-begin");
    source_storage_base_init();
    BALDUR_SS_STEP("class-reg-base-done");
    BALDUR_SS_STEP("class-reg-ufs-begin");
    source_storage_ufs_init();
    BALDUR_SS_STEP("class-reg-ufs-done");
    BALDUR_SS_STEP("class-reg-ram-begin");
    source_storage_ram_init();
    BALDUR_SS_STEP("class-reg-ram-done");
    BALDUR_SS_STEP("postmodload-begin");
    status = OSMetaClass::postModLoad(handle);
    if (status != kOSReturnSuccess)
        panic("BALDUR SourceStorage: class registration failed %x", status);
    BALDUR_SS_STEP("postmodload-done");

    BALDUR_SS_STEP("wait-platform-begin");
    OSDictionary *matching = IOService::serviceMatching("IOPlatformExpertDevice");
    IOService *provider = matching ? IOService::waitForMatchingService(matching, 5000000000ULL) : nullptr;
    // Unlike waitForService, waitForMatchingService does not consume matching.
    if (matching) matching->release();
    if (!provider) panic("BALDUR SourceStorage: platform root unavailable");
    BALDUR_SS_STEP("wait-platform-done");

    BALDUR_SS_STEP("ufs-create-begin");
    storageDriver = native_ufs_source_create();
    if (!storageDriver) panic("BALDUR SourceStorage: cannot allocate UFS service");
    BALDUR_SS_STEP("ufs-create-done");

    // Expand the former short-circuit ternary into equivalent ordered steps so
    // each UFS lifecycle call has its own pre-call marker. init -> attach ->
    // start short-circuit behavior and the recorded `step` value are unchanged.
    const char *step;
    BALDUR_SS_STEP("ufs-init-begin");
    if (!storageDriver->init()) {
        step = "init";
    } else {
        BALDUR_SS_STEP("ufs-init-done");
        BALDUR_SS_STEP("ufs-attach-begin");
        if (!storageDriver->attach(provider)) {
            step = "attach";
        } else {
            BALDUR_SS_STEP("ufs-attach-done");
            BALDUR_SS_STEP("ufs-start-begin");
            step = storageDriver->start(provider) ? nullptr : "start";
            if (!step) BALDUR_SS_STEP("ufs-start-done");
        }
    }
    // Failure after hardware acquisition must keep the driver's DMA allocation
    // alive. NativeUfs owns transactional queue/SMMU recovery, so never detach
    // or free it here after a partial start.
    if (step)
        panic("BALDUR SourceStorage: UFS %s failed (root step %u: %s)", step, native_ufs_root_step,
              native_ufs_root_failure ? native_ufs_root_failure : "no reason recorded");

    // Start the Data seed RAM disk after UFS (whose store window persists
    // changed Data pages when data-persist=2 is active).
    IORegistryEntry *dtMap = IORegistryEntry::fromPath("/chosen/memory-map", gIODTPlane);
    const bool hasSeed = dtMap && (dtMap->getProperty("PackedRAMDisk") || dtMap->getProperty("RAMDisk"));
    OSSafeReleaseNULL(dtMap);
    if (hasSeed) {
        BALDUR_SS_STEP("ramdisk-start-begin");
        IOService *disk = OSDynamicCast(IOService, OSMetaClass::allocClassWithName("NativeRamBlock"));
        if (!disk) panic("BALDUR SourceStorage: cannot allocate NativeRamBlock");
        const char *rstep = nullptr;
        if (!disk->init()) {
            rstep = "init";
        } else if (!disk->attach(provider)) {
            rstep = "attach";
        } else {
            // Publish Internal + Virtual Interface before start() calls registerService()
            // (NativeRamBlock::start() adds Solid State Device Characteristics) so IOMedia,
            // APFS, Disk Arbitration, and System Settings -> Storage classify the Data disk
            // as an internal SSD.
            markRamDiskInternalVirtual(disk);
            if (!disk->start(provider)) {
                rstep = "start";
            }
        }
        if (rstep) panic("BALDUR SourceStorage: NativeRamBlock %s failed", rstep);
        BALDUR_SS_STEP("ramdisk-start-done");
    }

    provider->release();
    BALDUR_SS_STEP("started");
}
