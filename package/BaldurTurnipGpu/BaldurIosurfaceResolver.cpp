// SPDX-License-Identifier: BSD-2-Clause-Patent
// Runtime symbol resolver for com.apple.iokit.IOSurface in macOS 27.3 fileset kernelcache.
//
// Because libBaldurTurnipGpu.a links statically into com.apple.kernel rather than as a
// separate kext with OSBundleLibraries["com.apple.iokit.IOSurface"], it cannot emit direct
// undefined symbol references to IOSurface.kext.
//
// We NEVER walk __LINKEDIT after boot because XNU calls ml_static_mfree() on boot KC
// __LINKEDIT when symbols are not retained. Instead we use the verified 4-metaclass slide
// path, cross-validated against the live primary kernelcache:
//   1. Resolve 4 independent IOSurface OSMetaClass anchors (retryable if not yet loaded).
//   2. Confirm all 4 agree on a single page-aligned slide matching PE_get_kc_slide(KCKindPrimary).
//   3. Safely inspect PE_get_kc_header(KCKindPrimary) via ml_nofault_copy() to locate
//      LC_FILESET_ENTRY("com.apple.iokit.IOSurface"), verify its exact 16-byte LC_UUID,
//      and extract its live __TEXT_EXEC bounds (handling relocated headers without double-sliding).
//   4. Verify every resolved entry lies inside __TEXT_EXEC and begins with `bti c` (0xd503245f)
//      read through ml_nofault_copy() before PAC-signing with ptrauth_sign_unauthenticated.
#include "BaldurIosurfaceResolver.h"

#include <IOKit/IOLib.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#ifdef __has_include
#if __has_include(<ptrauth.h>)
#include <ptrauth.h>
#endif
#endif
#include <string.h>

namespace {

constexpr uint32_t kMhMagic64 = 0xfeedfacfu;
constexpr uint32_t kMhFileset = 12u;
constexpr uint32_t kLcSegment64 = 0x19u;
constexpr uint32_t kLcUuid = 0x1bu;
constexpr uint32_t kLcFilesetEntry = 0x80000035u;
constexpr uint32_t kArm64BtiC = 0xd503245fu;

/* Verified macOS 27.3 26C5035r com.apple.iokit.IOSurface fileset image metadata. */
constexpr uint8_t kIosurfaceUuid26C5035r[16] = {
    0x1au, 0xb7u, 0xa9u, 0x0eu, 0xa4u, 0xecu, 0x3au, 0xb7u,
    0xafu, 0x81u, 0x3eu, 0x02u, 0xa8u, 0xcau, 0x38u, 0x0fu,
};
constexpr uintptr_t kIosurfaceVmaddr26C5035r = 0xfffffff007b36a30ull;
constexpr uintptr_t kIosurfaceTextExecVm26C5035r = 0xfffffff00aed4f40ull;
constexpr uint64_t kIosurfaceTextExecSize26C5035r = 0x36034ull;

struct KcMachHeader64 {
    uint32_t magic;
    int32_t cputype;
    int32_t cpusubtype;
    uint32_t filetype;
    uint32_t ncmds;
    uint32_t sizeofcmds;
    uint32_t flags;
    uint32_t reserved;
};
struct KcLoadCommand {
    uint32_t cmd;
    uint32_t cmdsize;
};
struct KcSegment64 {
    uint32_t cmd;
    uint32_t cmdsize;
    char segname[16];
    uint64_t vmaddr;
    uint64_t vmsize;
    uint64_t fileoff;
    uint64_t filesize;
    int32_t maxprot;
    int32_t initprot;
    uint32_t nsects;
    uint32_t flags;
};
struct KcUuidCmd {
    uint32_t cmd;
    uint32_t cmdsize;
    uint8_t uuid[16];
};
struct KcFilesetEntry {
    uint32_t cmd;
    uint32_t cmdsize;
    uint64_t vmaddr;
    uint64_t fileoff;
    uint32_t entry_id_offset;
    uint32_t reserved;
};

static_assert(sizeof(KcMachHeader64) == 32);
static_assert(sizeof(KcLoadCommand) == 8);
static_assert(sizeof(KcSegment64) == 72);
static_assert(sizeof(KcUuidCmd) == 24);
static_assert(sizeof(KcFilesetEntry) == 32);

enum : unsigned {
    SymLookupSurface = 0,
    SymCopyPortName,
    SymGetMemoryDescriptor,
    SymGetAllocOffset,
    SymGetAllocSize,
    SymDeviceCacheForAccelerator,
    SymCacheSetControlFunc,
    SymCacheSetCurrent,
    SymCacheProcessorDataUpdated,
    SymEventSignalCompleted,
    SymCoreCount,
    SymGetPixelFormat = SymCoreCount,
    SymGetPlaneCount,
    SymGetPlaneWidth,
    SymGetPlaneHeight,
    SymGetPlaneOffset,
    SymGetPlaneBytesPerRow,
    SymGetCompressionTypeOfPlane,
    SymDeviceLockSurface,
    SymDeviceUnlockSurface,
    SymCount
};

static_assert(SymCoreCount == 10u);
static_assert(SymCount == 19u);

constexpr const char *kSymbolNames[SymCount] = {
    "IOSurfaceRoot::lookupSurface",
    "IOSurfaceRoot::copyPortNameForSurfaceInTask",
    "IOSurface::getMemoryDescriptor",
    "IOSurface::getAllocOffset",
    "IOSurface::getAllocSize",
    "IOSurface::deviceCacheForAccelerator",
    "IOSurfaceDeviceCache::setControlFunc",
    "IOSurfaceDeviceCache::setCurrent",
    "IOSurfaceDeviceCache::processorDataUpdated",
    "IOSurfaceSharedEvent::signalCompleted",
    "IOSurface::getPixelFormat",
    "IOSurface::getPlaneCount",
    "IOSurface::getPlaneWidth",
    "IOSurface::getPlaneHeight",
    "IOSurface::getPlaneOffset",
    "IOSurface::getPlaneBytesPerRow",
    "IOSurface::getCompressionTypeOfPlane",
    "IOSurface::deviceLockSurface",
    "IOSurface::deviceUnlockSurface",
};

constexpr uintptr_t kMetaFixtures26C5035r[4] = {
    0xfffffff00cc75990ull, /* IOSurfaceRoot::gMetaClass */
    0xfffffff00cc75818ull, /* IOSurface::gMetaClass */
    0xfffffff00cc75890ull, /* IOSurfaceDeviceCache::gMetaClass */
    0xfffffff00cc757a0ull, /* IOSurfaceSharedEvent::gMetaClass */
};
constexpr const char *kMetaNames[4] = {
    "IOSurfaceRoot",
    "IOSurface",
    "IOSurfaceDeviceCache",
    "IOSurfaceSharedEvent",
};
constexpr uintptr_t kSymbolFixtures26C5035r[SymCount] = {
    0xfffffff00aef3e80ull,
    0xfffffff00aef40b4ull,
    0xfffffff00aee2648ull,
    0xfffffff00aee27bcull,
    0xfffffff00aedf3d8ull,
    0xfffffff00aedff28ull,
    0xfffffff00aeee280ull,
    0xfffffff00aeee298ull,
    0xfffffff00aeee2ccull,
    0xfffffff00aed67c8ull,
    0xfffffff00aee2744ull,
    0xfffffff00aee27b0ull,
    0xfffffff00aee2a74ull,
    0xfffffff00aee2b40ull,
    0xfffffff00aee28dcull,
    0xfffffff00aee2da4ull,
    0xfffffff00aee991cull,
    0xfffffff00aee5b9cull,
    0xfffffff00aee5bfcull,
};

enum : unsigned {
    SymEventRetainFromTask = 0,
    SymEventGetCompletedValue,
    SymEventListener,
    SymEventNotifyListener,
    SymSharedEventCount
};

static_assert(SymSharedEventCount == 4u);

constexpr const char *kSharedEventNames[SymSharedEventCount] = {
    "IOSurfaceSharedEvent::retainFromTask",
    "IOSurfaceSharedEvent::getCompletedValue",
    "IOSurfaceSharedEventListener::listener",
    "IOSurfaceSharedEvent::notifyListener",
};
constexpr uintptr_t kSharedEventFixtures26C5035r[SymSharedEventCount] = {
    0xfffffff00aed74a8ull,
    0xfffffff00aed7584ull,
    0xfffffff00aed5354ull,
    0xfffffff00aed7d2cull,
};

bool isCanonicalKernelVa(uintptr_t addr)
{
    return (addr >> 48) == 0xffffull && (addr & 1u) == 0;
}

bool safeReadBytes(uintptr_t src, void *dst, size_t len)
{
    if (!isCanonicalKernelVa(src) || !dst || len == 0 || src > UINTPTR_MAX - len) {
        return false;
    }
    return ml_nofault_copy(static_cast<vm_offset_t>(src),
                           reinterpret_cast<vm_offset_t>(dst),
                           static_cast<vm_size_t>(len)) == static_cast<vm_size_t>(len);
}

bool debugLogsEnabled(void)
{
    uint32_t dbg = 0u;
    return PE_parse_boot_argn("baldur-turnip-debug", &dbg, sizeof(dbg)) != 0 && dbg != 0u;
}

bool textEntryLooksLive(uintptr_t addr, uintptr_t textStart, uint64_t textSize)
{
    if (!isCanonicalKernelVa(addr) || (addr & 3u) != 0) {
        return false;
    }
    if (textSize < 4u || addr < textStart || (addr - textStart) > textSize - 4u) {
        return false;
    }
    uint32_t word = 0;
    if (!safeReadBytes(addr, &word, sizeof(word))) {
        return false;
    }
    return word == kArm64BtiC;
}

template <typename Fn>
Fn signKernelFn(uintptr_t addr)
{
#ifdef __has_feature
#if __has_feature(ptrauth_calls)
    /* On arm64e with -fptrauth-function-pointer-type-discrimination,
     * reinterpret_cast<Fn>(void *) expects an IA/disc=0 signed pointer
     * (Clang emits autiza + pacia(type_disc)). Passing the type
     * discriminator here causes autiza to fail with a kernel IA PAC panic. */
    return reinterpret_cast<Fn>(
        ptrauth_sign_unauthenticated(reinterpret_cast<void *>(addr),
                                     ptrauth_key_function_pointer, 0));
#else
    return reinterpret_cast<Fn>(addr);
#endif
#else
    return reinterpret_cast<Fn>(addr);
#endif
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

/* Validates the live com.apple.iokit.IOSurface image in the primary fileset KC:
 *   - Uses official PE_get_kc_header(KCKindPrimary) and PE_get_kc_slide(KCKindPrimary).
 *   - Never touches __LINKEDIT.
 *   - Verifies exact 16-byte LC_UUID and extracts live __TEXT_EXEC bounds. */
bool verifyPrimaryKcIosurface(uintptr_t expectedSlide, uintptr_t *outTextStart, uint64_t *outTextSize)
{
    const uintptr_t kcSlide = static_cast<uintptr_t>(PE_get_kc_slide(KCKindPrimary));
    if (kcSlide != expectedSlide) {
        printf("BALDUR TurnipGpu: IOSurface meta slide mismatch against PE_get_kc_slide\n");
        return false;
    }
    const void *kcRaw = PE_get_kc_header(KCKindPrimary);
    const uintptr_t kcBase = reinterpret_cast<uintptr_t>(kcRaw);
    if (!kcRaw || !isCanonicalKernelVa(kcBase)) {
        printf("BALDUR TurnipGpu: primary KC header unavailable\n");
        return false;
    }

    KcMachHeader64 kcHdr{};
    if (!safeReadBytes(kcBase, &kcHdr, sizeof(kcHdr)) ||
        kcHdr.magic != kMhMagic64 || kcHdr.filetype != kMhFileset ||
        kcHdr.ncmds == 0 || kcHdr.ncmds > 4096 || kcHdr.sizeofcmds > (4u << 20)) {
        printf("BALDUR TurnipGpu: invalid primary KC Mach-O header\n");
        return false;
    }

    uintptr_t surfaceHdrAddr = 0;
    bool headersRelocated = true;
    bool foundEntry = false;
    size_t off = sizeof(KcMachHeader64);
    const size_t cmdEnd = sizeof(KcMachHeader64) + static_cast<size_t>(kcHdr.sizeofcmds);
    for (uint32_t i = 0; i < kcHdr.ncmds && off + sizeof(KcLoadCommand) <= cmdEnd; ++i) {
        KcLoadCommand lc{};
        if (!safeReadBytes(kcBase + off, &lc, sizeof(lc))) {
            return false;
        }
        if (lc.cmdsize < sizeof(KcLoadCommand) || off + lc.cmdsize > cmdEnd) {
            break;
        }
        if (lc.cmd == kLcFilesetEntry && lc.cmdsize >= sizeof(KcFilesetEntry)) {
            KcFilesetEntry fe{};
            if (!safeReadBytes(kcBase + off, &fe, sizeof(fe))) {
                return false;
            }
            if (fe.entry_id_offset >= sizeof(KcFilesetEntry) && fe.entry_id_offset < lc.cmdsize) {
                char idBuf[64] = {};
                const size_t avail = lc.cmdsize - fe.entry_id_offset;
                const size_t copyLen = avail < sizeof(idBuf) - 1u ? avail : sizeof(idBuf) - 1u;
                if (safeReadBytes(kcBase + off + fe.entry_id_offset, idBuf, copyLen)) {
                    idBuf[copyLen] = '\0';
                    if (strcmp(idBuf, "com.apple.iokit.IOSurface") == 0) {
                        /* Live XNU relocates LC_FILESET_ENTRY::vmaddr; check both forms without double-sliding. */
                        const uintptr_t feVm = static_cast<uintptr_t>(fe.vmaddr);
                        if (feVm == kIosurfaceVmaddr26C5035r + kcSlide) {
                            surfaceHdrAddr = feVm;
                            headersRelocated = true;
                            foundEntry = true;
                        } else if (kcSlide != 0 && feVm == kIosurfaceVmaddr26C5035r) {
                            surfaceHdrAddr = feVm + kcSlide;
                            headersRelocated = false;
                            foundEntry = true;
                        } else {
                            printf("BALDUR TurnipGpu: IOSurface fileset entry vmaddr mismatch\n");
                            return false;
                        }
                        break;
                    }
                }
            }
        }
        off += lc.cmdsize;
    }
    if (!foundEntry || !isCanonicalKernelVa(surfaceHdrAddr)) {
        printf("BALDUR TurnipGpu: com.apple.iokit.IOSurface fileset entry not found\n");
        return false;
    }

    KcMachHeader64 sHdr{};
    if (!safeReadBytes(surfaceHdrAddr, &sHdr, sizeof(sHdr)) ||
        sHdr.magic != kMhMagic64 || sHdr.ncmds == 0 || sHdr.ncmds > 256 || sHdr.sizeofcmds > (1u << 20)) {
        printf("BALDUR TurnipGpu: invalid IOSurface sub-image header\n");
        return false;
    }

    bool uuidOk = false;
    bool haveTextExec = false;
    uintptr_t textStart = 0;
    uint64_t textSize = 0;
    size_t sOff = sizeof(KcMachHeader64);
    const size_t sEnd = sizeof(KcMachHeader64) + static_cast<size_t>(sHdr.sizeofcmds);
    for (uint32_t i = 0; i < sHdr.ncmds && sOff + sizeof(KcLoadCommand) <= sEnd; ++i) {
        KcLoadCommand lc{};
        if (!safeReadBytes(surfaceHdrAddr + sOff, &lc, sizeof(lc))) {
            return false;
        }
        if (lc.cmdsize < sizeof(KcLoadCommand) || sOff + lc.cmdsize > sEnd) {
            break;
        }
        if (lc.cmd == kLcUuid && lc.cmdsize == sizeof(KcUuidCmd)) {
            KcUuidCmd u{};
            if (!safeReadBytes(surfaceHdrAddr + sOff, &u, sizeof(u))) {
                return false;
            }
            if (memcmp(u.uuid, kIosurfaceUuid26C5035r, sizeof(kIosurfaceUuid26C5035r)) == 0) {
                uuidOk = true;
            } else {
                printf("BALDUR TurnipGpu: IOSurface LC_UUID mismatch (unsupported kernelcache build)\n");
                return false;
            }
        } else if (lc.cmd == kLcSegment64 && lc.cmdsize >= sizeof(KcSegment64)) {
            KcSegment64 seg{};
            if (!safeReadBytes(surfaceHdrAddr + sOff, &seg, sizeof(seg))) {
                return false;
            }
            if (strncmp(seg.segname, "__TEXT_EXEC", 16) == 0) {
                const uintptr_t liveVm = headersRelocated
                    ? static_cast<uintptr_t>(seg.vmaddr)
                    : (static_cast<uintptr_t>(seg.vmaddr) + kcSlide);
                if (liveVm != kIosurfaceTextExecVm26C5035r + kcSlide ||
                    seg.vmsize != kIosurfaceTextExecSize26C5035r) {
                    printf("BALDUR TurnipGpu: IOSurface __TEXT_EXEC bounds mismatch\n");
                    return false;
                }
                textStart = liveVm;
                textSize = seg.vmsize;
                haveTextExec = true;
            }
        }
        sOff += lc.cmdsize;
    }
    if (!uuidOk || !haveTextExec) {
        printf("BALDUR TurnipGpu: IOSurface image missing verified UUID or __TEXT_EXEC\n");
        return false;
    }

    *outTextStart = textStart;
    *outTextSize = textSize;
    return true;
}

enum ResolveStatus {
    ResolveOk = 0,
    ResolveRetryable = 1,
    ResolvePermanentFail = 2,
};

ResolveStatus resolveFromVerifiedMetaclasses(uintptr_t outAddrs[SymCount],
                                             uintptr_t outSharedAddrs[SymSharedEventCount],
                                             uintptr_t *outTextStart, uint64_t *outTextSize)
{
    uintptr_t slide = 0;
    for (unsigned i = 0; i < 4u; ++i) {
        const OSMetaClass *meta = findMetaClass(kMetaNames[i]);
        if (!meta) {
            /* Transient: IOSurface.kext may not have finished registering all metaclasses yet. */
            return ResolveRetryable;
        }
        const uintptr_t live = reinterpret_cast<uintptr_t>(meta);
        if (!isCanonicalKernelVa(live)) {
            return ResolvePermanentFail;
        }
        const uintptr_t s = live - kMetaFixtures26C5035r[i];
        /* Validate against 4 KiB page alignment here; exact KC slide match checked below. */
        if ((s & 0xfffull) != 0) {
            printf("BALDUR TurnipGpu: IOSurface metaclass %s slide not 4 KiB aligned\n", kMetaNames[i]);
            return ResolvePermanentFail;
        }
        if (i == 0) {
            slide = s;
        } else if (s != slide) {
            printf("BALDUR TurnipGpu: IOSurface metaclass %s slide disagreed with %s\n",
                   kMetaNames[i], kMetaNames[0]);
            return ResolvePermanentFail;
        }
    }

    if (!verifyPrimaryKcIosurface(slide, outTextStart, outTextSize)) {
        return ResolvePermanentFail;
    }

    for (unsigned k = 0; k < SymCount; ++k) {
        outAddrs[k] = kSymbolFixtures26C5035r[k] + slide;
    }
    for (unsigned k = 0; k < SymSharedEventCount; ++k) {
        outSharedAddrs[k] = kSharedEventFixtures26C5035r[k] + slide;
    }
    return ResolveOk;
}

BaldurIosurfaceApi gApi{};
uint32_t gState = 0; /* 0 = unresolved, 1 = resolving, 2 = ready, 3 = permanent failure */

} // namespace

const BaldurIosurfaceApi *BaldurIosurfaceResolve(void)
{
    uint32_t st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (st == 2u) {
        return &gApi;
    }
    if (st == 3u) {
        return nullptr;
    }
    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while ((st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE)) == 1u) {
            IOSleep(5);
        }
        return st == 2u ? &gApi : nullptr;
    }

    (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IOSurface");

    uintptr_t addrs[SymCount] = {};
    uintptr_t sharedAddrs[SymSharedEventCount] = {};
    uintptr_t textStart = 0;
    uint64_t textSize = 0;
    const ResolveStatus rstat = resolveFromVerifiedMetaclasses(addrs, sharedAddrs, &textStart, &textSize);
    if (rstat == ResolveRetryable) {
        /* Allow caller to retry once IOSurface.kext finishes loading its metaclasses. */
        __atomic_store_n(&gState, 0u, __ATOMIC_RELEASE);
        return nullptr;
    }
    bool coreOk = (rstat == ResolveOk);
    if (coreOk) {
        for (unsigned k = 0; k < SymCoreCount; ++k) {
            if (!textEntryLooksLive(addrs[k], textStart, textSize)) {
                printf("BALDUR TurnipGpu: IOSurface core symbol %s failed __TEXT_EXEC/bti c validation\n",
                       kSymbolNames[k]);
                coreOk = false;
                break;
            }
        }
    }
    if (coreOk) {
        for (unsigned k = 0; k < SymSharedEventCount; ++k) {
            if (!textEntryLooksLive(sharedAddrs[k], textStart, textSize)) {
                printf("BALDUR TurnipGpu: IOSurface shared-event symbol %s failed __TEXT_EXEC/bti c validation\n",
                       kSharedEventNames[k]);
                coreOk = false;
                break;
            }
        }
    }
    if (!coreOk) {
        printf("BALDUR TurnipGpu: permanently failed to validate core com.apple.iokit.IOSurface KPIs\n");
        __atomic_store_n(&gState, 3u, __ATOMIC_RELEASE);
        return nullptr;
    }

    gApi.lookupSurface = signKernelFn<decltype(gApi.lookupSurface)>(addrs[SymLookupSurface]);
    gApi.copyPortNameForSurfaceInTask = signKernelFn<decltype(gApi.copyPortNameForSurfaceInTask)>(addrs[SymCopyPortName]);
    gApi.getMemoryDescriptor = signKernelFn<decltype(gApi.getMemoryDescriptor)>(addrs[SymGetMemoryDescriptor]);
    gApi.getAllocOffset = signKernelFn<decltype(gApi.getAllocOffset)>(addrs[SymGetAllocOffset]);
    gApi.getAllocSize = signKernelFn<decltype(gApi.getAllocSize)>(addrs[SymGetAllocSize]);
    gApi.deviceCacheForAccelerator = signKernelFn<decltype(gApi.deviceCacheForAccelerator)>(addrs[SymDeviceCacheForAccelerator]);
    gApi.cacheSetControlFunc = signKernelFn<decltype(gApi.cacheSetControlFunc)>(addrs[SymCacheSetControlFunc]);
    gApi.cacheSetCurrent = signKernelFn<decltype(gApi.cacheSetCurrent)>(addrs[SymCacheSetCurrent]);
    gApi.cacheProcessorDataUpdated = signKernelFn<decltype(gApi.cacheProcessorDataUpdated)>(addrs[SymCacheProcessorDataUpdated]);
    gApi.eventSignalCompleted = signKernelFn<decltype(gApi.eventSignalCompleted)>(addrs[SymEventSignalCompleted]);
    gApi.eventRetainFromTask = signKernelFn<decltype(gApi.eventRetainFromTask)>(sharedAddrs[SymEventRetainFromTask]);
    gApi.eventGetCompletedValue = signKernelFn<decltype(gApi.eventGetCompletedValue)>(sharedAddrs[SymEventGetCompletedValue]);
    gApi.eventListener = signKernelFn<decltype(gApi.eventListener)>(sharedAddrs[SymEventListener]);
    gApi.eventNotifyListener = signKernelFn<decltype(gApi.eventNotifyListener)>(sharedAddrs[SymEventNotifyListener]);

    bool videoOk = true;
    for (unsigned k = SymCoreCount; k < SymCount; ++k) {
        if (!textEntryLooksLive(addrs[k], textStart, textSize)) {
            printf("BALDUR TurnipGpu: IOSurface video symbol %s failed __TEXT_EXEC/bti c validation (core unaffected)\n",
                   kSymbolNames[k]);
            videoOk = false;
            break;
        }
    }
    if (videoOk) {
        gApi.getPixelFormat = signKernelFn<decltype(gApi.getPixelFormat)>(addrs[SymGetPixelFormat]);
        gApi.getPlaneCount = signKernelFn<decltype(gApi.getPlaneCount)>(addrs[SymGetPlaneCount]);
        gApi.getPlaneWidth = signKernelFn<decltype(gApi.getPlaneWidth)>(addrs[SymGetPlaneWidth]);
        gApi.getPlaneHeight = signKernelFn<decltype(gApi.getPlaneHeight)>(addrs[SymGetPlaneHeight]);
        gApi.getPlaneOffset = signKernelFn<decltype(gApi.getPlaneOffset)>(addrs[SymGetPlaneOffset]);
        gApi.getPlaneBytesPerRow = signKernelFn<decltype(gApi.getPlaneBytesPerRow)>(addrs[SymGetPlaneBytesPerRow]);
        gApi.getCompressionTypeOfPlane = signKernelFn<decltype(gApi.getCompressionTypeOfPlane)>(addrs[SymGetCompressionTypeOfPlane]);
        gApi.deviceLockSurface = signKernelFn<decltype(gApi.deviceLockSurface)>(addrs[SymDeviceLockSurface]);
        gApi.deviceUnlockSurface = signKernelFn<decltype(gApi.deviceUnlockSurface)>(addrs[SymDeviceUnlockSurface]);
        gApi.videoReady = true;
    } else {
        gApi.getPixelFormat = nullptr;
        gApi.getPlaneCount = nullptr;
        gApi.getPlaneWidth = nullptr;
        gApi.getPlaneHeight = nullptr;
        gApi.getPlaneOffset = nullptr;
        gApi.getPlaneBytesPerRow = nullptr;
        gApi.getCompressionTypeOfPlane = nullptr;
        gApi.deviceLockSurface = nullptr;
        gApi.deviceUnlockSurface = nullptr;
        gApi.videoReady = false;
    }

    const unsigned resolvedCount = (videoOk ? unsigned(SymCount) : unsigned(SymCoreCount)) + unsigned(SymSharedEventCount);
    const unsigned totalCount = unsigned(SymCount) + unsigned(SymSharedEventCount);
    if (debugLogsEnabled()) {
        printf("BALDUR TurnipGpu: resolved %u/%u com.apple.iokit.IOSurface KPIs via verified-meta-kc "
               "(videoReady=%u lookup=%#llx cache=%#llx)\n",
               resolvedCount,
               totalCount,
               unsigned(videoOk),
               static_cast<unsigned long long>(addrs[SymLookupSurface]),
               static_cast<unsigned long long>(addrs[SymDeviceCacheForAccelerator]));
    } else {
        printf("BALDUR TurnipGpu: resolved %u/%u com.apple.iokit.IOSurface KPIs via verified-meta-kc (videoReady=%u)\n",
               resolvedCount,
               totalCount,
               unsigned(videoOk));
    }
    __atomic_store_n(&gState, 2u, __ATOMIC_RELEASE);
    return &gApi;
}
