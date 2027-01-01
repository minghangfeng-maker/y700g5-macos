// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR DPU v13.0 zero-copy scanout presenter (ported from UniXNU/wuji WujiDpuPresent.cpp).
//
// Frames offered by NativeLegacyDisplay (via native_legacy_gpu_offer) are presented
// directly by the SM8850P DPU pipes when baldur-dpu>=2, scanout initialized cleanly,
// and the offered IOSurface matches the native physical panel geometry (1904x3040 BGRX8888,
// i.e., baldur-rotate=0 with macOS native Display Rotation handling landscape on the GPU).
// Any non-matching frame (baldur-rotate=90, half-float, failed map, or fault) seamlessly
// restores the boot framebuffer and falls back to NativeLegacyDisplay's CPU copy path.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOReturn.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include "BaldurDpu.h"
#include "GopDisplayLayout.h"

SYSCTL_DECL(_kern);

extern "C" {
void native_legacy_gpu_complete(void *display, int status);
uint32_t baldur_a840_issued(void);
int baldur_a840_wait(uint64_t fence, uint64_t timeout_ns);
boolean_t preemption_enabled(void);
bool baldur_internal_display_is_on(void);
/* Optional per-surface GPU write wait overridden strongly by libBaldurTurnipGpu.a.
 * Returns -1 when absent (BaldurA840), 0 when GPU writes to memory are done, else errno. */
__attribute__((weak)) int baldur_gpu_wait_memory(IOMemoryDescriptor *memory, uint64_t timeout_ns) {
    (void)memory;
    (void)timeout_ns;
    return -1;
}
}

namespace {
constexpr uint32_t kBgrx8888 = 1;            // NativeGOPWire.h NGP_BGRX8888
constexpr uint32_t kFourccLinearBgra = 0x42475241u; // 'BGRA' (linear 32-bpp BGRA8)
constexpr uint32_t kFourccUbwcBga = 0x26424741u;    // '&BGA' (planar linear 32-bpp BGRA8 when IOMFBMaxCompressedSizeInBytes=0)
constexpr unsigned kSlots = 6;               // <= BaldurDpu.c SC_DESKTOP_SLOTS (7)
constexpr unsigned kMaxPages = 8192;         // one 32 MiB slot of 4 KiB pages
constexpr unsigned kCursorMaxPages = 256;    // 512x512x4 = 1 MiB cursor buffer
constexpr uint64_t kFenceNs = 50000000ull;   // 50 ms GPU fence wait before flip
constexpr uint32_t kLatchMs = 50;
constexpr uint64_t kPrepareNs = 4000000ull;  // restore panel if CPU prepare is not followed by offer
constexpr unsigned kSurveyDelayMs = 4000;    // let A840 / Wi-Fi / BT / Audio settle first

struct Frame {
    void *display;
    IOMemoryDescriptor *memory;
    uint64_t stride;
    uint32_t width, height, format, fence;
    struct baldur_dpu_frame_meta meta;
};

struct Slot {
    IOMemoryDescriptor *memory;
    uint64_t length, used;
    uint32_t iova, npages;
};

// [0] offers taken, [1] flipped & latched, [2] fallback to CPU copy,
// [3] fence waits, [4] fence total us, [5] fence max us, [6] fence timeouts,
// [7] surfaces mapped, [8] surfaces evicted, [9] panel restores after CPU prepare.
struct State {
    IOLock *lock;
    IOLock *cursorLock;
    bool on, pending, presenting;
    bool ubwcEnabled, cursorEnabled;
    Frame frame;
    uint64_t prepareSeq, offeredSeq, restoredSeq, prepareAt;
    uint64_t *pages;
    uint64_t *cursorPages;
    Slot slots[kSlots];
    Slot cursorSlot;
    int shown, previous;
    uint32_t mode, panelW, panelH;
    uint64_t clock;
    uint64_t stats[10];
    uint64_t rej[6];      // [0] !on, [1] !powered, [2] !meta, [3] !ctx, [4] fmt/geom, [5] pending
    uint64_t skipNotFull; // kickOnce skipped offer due to !nativeFull or gpuBypass
    uint32_t skipSampleReady; // 0=empty, 1=writing, 2=published
    uint32_t skipSrc[4];
    uint32_t skipDst[4];
    uint32_t skipSurfW, skipSurfH, skipDispW, skipDispH, skipFourcc, skipPlanes, skipBypass;
};

State g;
struct sysctl_oid gDpuOid;
bool gDpuSysctlReg;
void worker(void *, wait_result_t);

static void dpuActivate(uint32_t mode, bool explicitSysctl) {
    PE_Video video = {};
    if (PE_current_console(&video) || !video.v_baseAddr || video.v_depth != 32) {
        printf("BALDUR DPU: no 32-bit boot console\n");
        return;
    }
    const uint64_t fb = video.v_baseAddr;
    const uint64_t bytes = (uint64_t)video.v_rowBytes * video.v_height;
    baldur_dpu_probe(fb);
    uint32_t rot = 0u;
    PE_parse_boot_argn("baldur-rotate", &rot, sizeof(rot));
    if (mode >= 2u && rot != 0u && !explicitSysctl) {
        printf("BALDUR DPU: scanout skipped on boot (baldur-rotate=%u != 0; use baldur-rotate=0 for zero-copy)\n",
               rot);
        return;
    }
    if (mode >= 2u && !__atomic_load_n(&g.on, __ATOMIC_ACQUIRE)) {
        uint32_t ubwcArg = 0u, curArg = 0u;
        PE_parse_boot_argn("baldur-dpu-ubwc", &ubwcArg, sizeof(ubwcArg));
        PE_parse_boot_argn("baldur-dpu-cursor", &curArg, sizeof(curArg));
        /* Strictly fail-closed until hardware-verified (P1-7 / P1-8). */
        if (ubwcArg != 0u) {
            printf("BALDUR DPU: baldur-dpu-ubwc=%u refused (ENOTSUP: unverified DPU v13 UBWC switch)\n", ubwcArg);
        }
        if (curArg != 0u) {
            printf("BALDUR DPU: baldur-dpu-cursor=%u refused (ENOTSUP: requires atomic multi-layer commit queue)\n", curArg);
        }
        g.ubwcEnabled = false;
        g.cursorEnabled = false;
        g.shown = g.previous = -1;
        g.mode = mode;
        g.panelW = (uint32_t)video.v_width;
        g.panelH = (uint32_t)video.v_height;
        if (!g.lock) g.lock = IOLockAlloc();
        if (!g.cursorLock) g.cursorLock = IOLockAlloc();
        if (!g.pages) g.pages = static_cast<uint64_t *>(IOMallocZeroData(kMaxPages * sizeof(uint64_t)));
        if (!g.cursorPages) g.cursorPages = static_cast<uint64_t *>(IOMallocZeroData(kCursorMaxPages * sizeof(uint64_t)));
        thread_t thread = nullptr;
        if (g.lock && g.cursorLock && g.pages && g.cursorPages &&
            baldur_dpu_scanout_init(fb, bytes, g.panelW, g.panelH) == 0 &&
            kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) {
            thread_deallocate(thread);
            __atomic_store_n(&g.on, true, __ATOMIC_RELEASE);
            printf("BALDUR DPU: zero-copy scanout ACTIVE (%ux%u mode=%u ubwc=%u cursor=%u/%u)\n",
                   g.panelW, g.panelH, g.mode, g.ubwcEnabled ? 1u : 0u,
                   g.cursorEnabled ? 1u : 0u, baldur_dpu_cursor_capable() ? 1u : 0u);
        }
    }
}

static int dpuSysctlHandler(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) {
        if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
        char cmd[8] = {};
        if (!req->newlen || req->newlen >= sizeof(cmd)) return EINVAL;
        int err = SYSCTL_IN(req, cmd, req->newlen);
        if (err) return err;
        uint32_t want = (uint32_t)(cmd[0] - '0');
        if (want < 1u || want > 3u) return EINVAL;
        g.mode = want;
        dpuActivate(want, true);
        return 0;
    }
    uint64_t c[8] = {};
    baldur_dpu_counts(c);
    uint64_t ubwcFlips = 0, curSets = 0, curHides = 0;
    bool curCap = false;
    baldur_dpu_ext_counts(&ubwcFlips, &curSets, &curHides, &curCap);
    uint64_t vbIrqs = 0;
    uint32_t vbArmed = 0, vbStray = 0, vbStorm = 0;
    int32_t vbRc = 0;
    uint32_t vbHwInit = 0, vbHwPost = 0, vbIntf = 0;
    baldur_dpu_vblank_stats(&vbIrqs, &vbArmed, &vbStray, &vbStorm);
    baldur_dpu_vblank_diag(&vbRc, &vbHwInit, &vbHwPost, &vbIntf);
    const uint32_t vbWaitFb = baldur_dpu_vblank_wait_fallback();
    char buf[1024];
    int n = snprintf(buf, sizeof(buf),
             "mode=%u on=%d pwr=%u ready=%d on_panel=%d panel=%ux%u flips=%llu latched=%llu "
             "mean_us=%llu max_us=%llu to=%llu faults=%llu offers=%llu done=%llu fb=%llu surf=%llu/%llu "
             "rej=%llu/%llu/%llu/%llu/%llu/%llu nf=%llu "
             "ubwc=%u(flips=%llu) cursor=%u/%u(set=%llu,hide=%llu) vb=%llu(a=%u,s=%u,st=%u,wf=%u,rc=%d,hw=%x->%x,i=%u)",
             g.mode, __atomic_load_n(&g.on, __ATOMIC_ACQUIRE) ? 1 : 0,
             baldur_internal_display_is_on() ? 1u : 0u,
             baldur_dpu_ready() ? 1 : 0, baldur_dpu_on_panel() ? 1 : 0,
             g.panelW, g.panelH,
             (unsigned long long)c[0], (unsigned long long)c[1],
             (unsigned long long)(c[1] ? c[2] / c[1] : 0), (unsigned long long)c[3],
             (unsigned long long)c[4], (unsigned long long)c[5],
             (unsigned long long)g.stats[0], (unsigned long long)g.stats[1],
             (unsigned long long)g.stats[2], (unsigned long long)g.stats[7],
             (unsigned long long)g.stats[8],
             (unsigned long long)__atomic_load_n(&g.rej[0], __ATOMIC_RELAXED),
             (unsigned long long)__atomic_load_n(&g.rej[1], __ATOMIC_RELAXED),
             (unsigned long long)__atomic_load_n(&g.rej[2], __ATOMIC_RELAXED),
             (unsigned long long)__atomic_load_n(&g.rej[3], __ATOMIC_RELAXED),
             (unsigned long long)__atomic_load_n(&g.rej[4], __ATOMIC_RELAXED),
             (unsigned long long)__atomic_load_n(&g.rej[5], __ATOMIC_RELAXED),
             (unsigned long long)__atomic_load_n(&g.skipNotFull, __ATOMIC_RELAXED),
             g.ubwcEnabled ? 1u : 0u, (unsigned long long)ubwcFlips,
             g.cursorEnabled ? 1u : 0u, curCap ? 1u : 0u,
             (unsigned long long)curSets, (unsigned long long)curHides,
             (unsigned long long)vbIrqs, vbArmed, vbStray, vbStorm, vbWaitFb,
             vbRc, vbHwInit, vbHwPost, vbIntf);
    size_t outLen = (n < 0) ? 0u : ((size_t)n >= sizeof(buf) ? sizeof(buf) - 1u : (size_t)n);
    if (__atomic_load_n(&g.skipSampleReady, __ATOMIC_ACQUIRE) == 2u && outLen + 1u < sizeof(buf)) {
        const int extra = snprintf(buf + outLen, sizeof(buf) - outLen,
            " nf0=(s=%u,%u+%ux%u d=%u,%u+%ux%u sf=%ux%u p=%ux%u f=%08x/%u bp=%u)",
            g.skipSrc[0], g.skipSrc[1], g.skipSrc[2], g.skipSrc[3],
            g.skipDst[0], g.skipDst[1], g.skipDst[2], g.skipDst[3],
            g.skipSurfW, g.skipSurfH, g.skipDispW, g.skipDispH,
            g.skipFourcc, g.skipPlanes, g.skipBypass);
        if (extra > 0) {
            outLen += ((size_t)extra >= sizeof(buf) - outLen) ? (sizeof(buf) - 1u - outLen) : (size_t)extra;
        }
    }
    return SYSCTL_OUT(req, buf, outLen + 1u);
}

bool releaseSlot(Slot &s) {
    if (!s.memory) return true;
    if (!baldur_dpu_unmap(s.iova, s.npages)) {
        /* Keep memory descriptor pinned & retained if SMMU TLB invalidation failed. */
        return false;
    }
    s.memory->complete();
    s.memory->release();
    s = {};
    g.stats[8]++;
    return true;
}

void releaseCursorSlotLocked() {
    if (!g.cursorSlot.memory) return;
    if (!baldur_dpu_cursor_unmap(g.cursorSlot.npages)) return;
    g.cursorSlot.memory->complete();
    g.cursorSlot.memory->release();
    g.cursorSlot = {};
}

void releaseCursorSlot() {
    if (!g.cursorLock) return;
    IOLockLock(g.cursorLock);
    releaseCursorSlotLocked();
    IOLockUnlock(g.cursorLock);
}

int slotFor(IOMemoryDescriptor *memory) {
    const uint64_t length = memory->getLength();
    ++g.clock;
    for (unsigned k = 0; k < kSlots; ++k) {
        if (g.slots[k].memory == memory && g.slots[k].length == length) {
            g.slots[k].used = g.clock;
            return (int)k;
        }
    }
    int pick = -1;
    for (unsigned k = 0; k < kSlots; ++k) {
        if ((int)k == g.shown || (int)k == g.previous) continue;
        if (pick < 0 || !g.slots[k].memory ||
            (g.slots[pick].memory && g.slots[k].used < g.slots[pick].used)) {
            pick = (int)k;
        }
    }
    if (pick < 0 || length > (uint64_t)kMaxPages * 4096u || length < 4096u) return -1;
    if (!releaseSlot(g.slots[pick])) return -1;
    if (memory->prepare() != kIOReturnSuccess) return -1;
    uint32_t count = 0;
    bool ok = true;
    for (IOByteCount offset = 0; offset < length && ok;) {
        IOByteCount seg = 0;
        const addr64_t pa = memory->getPhysicalSegment(offset, &seg, kIOMemoryMapperNone);
        if (!pa || (pa & 0xfff) || !seg) {
            ok = false;
            break;
        }
        for (IOByteCount at = 0; at < seg && offset + at < length; at += 4096) {
            if (count >= kMaxPages) {
                ok = false;
                break;
            }
            g.pages[count++] = pa + at;
        }
        offset += seg;
    }
    const uint32_t iova = ok ? baldur_dpu_map(g.pages, count) : 0;
    if (!iova) {
        memory->complete();
        return -1;
    }
    memory->retain();
    g.slots[pick] = {memory, length, g.clock, iova, count};
    g.stats[7]++;
    if (g.stats[7] <= 8) {
        printf("BALDUR DPU: surface #%llu: %llu bytes, %u pages at iova %#x\n",
               (unsigned long long)g.stats[7], (unsigned long long)length, count, iova);
    }
    return pick;
}

void toPanel() {
    if (baldur_dpu_on_panel()) return;
    if (!baldur_dpu_panel()) return;
    const bool latched = baldur_dpu_wait(0, kLatchMs);
    g.previous = latched ? -1 : g.shown;
    g.shown = -1;
}

void releaseAll() {
    /* Only release mapped IOSurface pages once hardware is confirmed back on GOP. */
    if (!baldur_dpu_confirm_panel()) return;
    releaseCursorSlot();
    for (unsigned k = 0; k < kSlots; ++k) (void)releaseSlot(g.slots[k]);
    g.previous = g.shown = -1;
}

void fallback(const Frame &f) {
    toPanel();
    g.stats[2]++;
    native_legacy_gpu_complete(f.display, kIOReturnUnsupported);
}

bool linearFrameFits(uint32_t format, uint32_t width, uint32_t height, uint64_t stride,
                     uint64_t memLen, const struct baldur_dpu_frame_meta &meta) {
    const uint64_t rowBytes = (uint64_t)width * 4u;
    const bool supportedFourcc =
        (meta.fourcc == kFourccLinearBgra && meta.planes == 0u) ||
        (meta.fourcc == kFourccUbwcBga && meta.planes <= 1u);
    return meta.valid &&
           meta.base_offset != UINT64_MAX &&
           meta.alloc_bytes == memLen &&
           supportedFourcc &&
           format == kBgrx8888 &&
           width == g.panelW && height == g.panelH &&
           stride >= rowBytes && stride < 0x10000u && (stride & 3u) == 0u &&
           (meta.base_offset & 3ull) == 0ull &&
           baldur_gop_plane_span(meta.base_offset, stride, height, memLen, nullptr, nullptr);
}

void present(const Frame &f) {
    if (!baldur_dpu_ready() && g.stats[7] != g.stats[8]) releaseAll();
    const uint64_t memLen = f.memory->getLength();
    /* Use ONLY the immutable per-frame metadata captured at offer time (zero raw-pointer cache). */
    const bool linearFits = linearFrameFits(f.format, f.width, f.height, f.stride, memLen, f.meta);
    const int slot = (linearFits && baldur_dpu_ready()) ? slotFor(f.memory) : -1;
    if (slot < 0) {
        fallback(f);
        return;
    }
    if (g.mode != 3u) {
        const uint64_t t0 = mach_absolute_time();
        int rc = baldur_gpu_wait_memory(f.memory, kFenceNs);
        const bool usedSurfaceSync = (rc != -1);
        if (!usedSurfaceSync && f.fence) {
            rc = baldur_a840_wait(f.fence, kFenceNs);
        }
        if (usedSurfaceSync || f.fence) {
            uint64_t ns = 0;
            absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
            g.stats[3]++;
            g.stats[4] += ns / 1000u;
            if (ns / 1000u > g.stats[5]) g.stats[5] = ns / 1000u;
            if (rc) {
                g.stats[6]++;
                fallback(f);
                return;
            }
        }
    }
    const uint32_t baseIova = g.slots[slot].iova;
    uint32_t scanIova = 0u;
    bool shown = false;
    if (baldur_gop_plane_iova(baseIova, f.meta.base_offset, memLen, &scanIova)) {
        shown = baldur_dpu_show(scanIova, (uint32_t)f.stride);
    }
    if (!shown) {
        fallback(f);
        return;
    }
    const bool latched = baldur_dpu_wait(scanIova, kLatchMs);
    if (!latched) {
        /* Preserve the late-latching slot against LRU eviction until GOP restore confirms. */
        g.previous = slot;
        if (!baldur_dpu_ready()) releaseAll();
        fallback(f);
        return;
    }
    g.previous = -1;
    g.shown = slot;
    g.stats[1]++;
    native_legacy_gpu_complete(f.display, 0);
    if (g.stats[1] <= 3 || (g.stats[1] & 511) == 0) {
        uint64_t c[8];
        baldur_dpu_counts(c);
        printf("BALDUR DPU: flips=%llu latched=%llu mean=%lluus max=%lluus to=%llu faults=%llu "
               "fb=%llu fence=%llu(mean=%lluus,to=%llu) surf=%llu/%llu panel=%llu\n",
               (unsigned long long)c[0], (unsigned long long)c[1],
               (unsigned long long)(c[1] ? c[2] / c[1] : 0), (unsigned long long)c[3],
               (unsigned long long)c[4], (unsigned long long)c[5],
               (unsigned long long)g.stats[2], (unsigned long long)g.stats[3],
               (unsigned long long)(g.stats[3] ? g.stats[4] / g.stats[3] : 0),
               (unsigned long long)g.stats[6], (unsigned long long)g.stats[7],
               (unsigned long long)g.stats[8], (unsigned long long)g.stats[9]);
    }
}

void worker(void *, wait_result_t) {
    IOLockLock(g.lock);
    for (;;) {
        if (!baldur_internal_display_is_on()) {
            Frame dropped = {};
            bool hadPending = false;
            if (g.pending) {
                dropped = g.frame;
                g.pending = false;
                hadPending = true;
            }
            IOLockUnlock(g.lock);
            if (g.cursorLock) {
                IOLockLock(g.cursorLock);
                (void)baldur_dpu_cursor_hide();
                IOLockUnlock(g.cursorLock);
            }
            if (!baldur_dpu_on_panel()) {
                toPanel();
            }
            if (hadPending) {
                native_legacy_gpu_complete(dropped.display, kIOReturnUnsupported);
                if (dropped.memory) dropped.memory->release();
            }
            IOLockLock(g.lock);
            if (!baldur_internal_display_is_on()) {
                IOLockSleep(g.lock, &g.frame, THREAD_UNINT);
            }
            continue;
        }
        if (g.pending) {
            const Frame f = g.frame;
            g.pending = false;
            g.presenting = true;
            IOLockUnlock(g.lock);
            present(f);
            f.memory->release();
            IOLockLock(g.lock);
            g.presenting = false;
            continue;
        }
        if (g.prepareSeq != g.offeredSeq && g.prepareSeq != g.restoredSeq) {
            const uint64_t seq = g.prepareSeq;
            uint64_t due = 0;
            nanoseconds_to_absolutetime(kPrepareNs, &due);
            due += g.prepareAt;
            if (mach_absolute_time() >= due) {
                g.restoredSeq = seq;
                IOLockUnlock(g.lock);
                if (!baldur_dpu_on_panel()) {
                    toPanel();
                    g.stats[9]++;
                }
                IOLockLock(g.lock);
                continue;
            }
            IOLockSleepDeadline(g.lock, &g.frame, due, THREAD_UNINT);
            continue;
        }
        IOLockSleep(g.lock, &g.frame, THREAD_UNINT);
    }
}

void startThread(void *, wait_result_t) {
    IOSleep(kSurveyDelayMs);
    const uint32_t mode = baldur_dpu_mode();
    g.mode = mode;
    if (!gDpuSysctlReg) {
        gDpuOid.oid_parent = &sysctl__kern_children;
        gDpuOid.oid_number = OID_AUTO;
        gDpuOid.oid_kind = CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2;
        gDpuOid.oid_name = "baldur_dpu";
        gDpuOid.oid_handler = dpuSysctlHandler;
        gDpuOid.oid_fmt = "A";
        gDpuOid.oid_descr = "";
        gDpuOid.oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&gDpuOid);
        gDpuSysctlReg = true;
    }
    if (mode >= 1u) {
        dpuActivate(mode, false);
    }
    thread_terminate(current_thread());
}
}  // namespace

extern "C" void baldur_dpu_start(void) {
    static uint32_t started = 0;
    if (__atomic_exchange_n(&started, 1u, __ATOMIC_ACQ_REL)) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(startThread, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    }
}

extern "C" void baldur_dpu_note_prepare(void) {
    if (!__atomic_load_n(&g.on, __ATOMIC_ACQUIRE) ||
        !baldur_internal_display_is_on() ||
        ml_at_interrupt_context() || !ml_get_interrupts_enabled() || !preemption_enabled()) {
        return;
    }
    IOLockLock(g.lock);
    g.prepareSeq++;
    g.prepareAt = mach_absolute_time();
    IOLockWakeup(g.lock, &g.frame, true);
    IOLockUnlock(g.lock);
}

extern "C" void baldur_dpu_power(bool on) {
    baldur_dpu_vblank_suspend(!on);
    if (g.lock && !ml_at_interrupt_context() && ml_get_interrupts_enabled() && preemption_enabled()) {
        IOLockLock(g.lock);
        if (__atomic_load_n(&g.on, __ATOMIC_ACQUIRE)) {
            IOLockWakeup(g.lock, &g.frame, true);
        }
        IOLockUnlock(g.lock);
    } else {
        if (__atomic_load_n(&g.on, __ATOMIC_ACQUIRE)) {
            thread_wakeup(&g.frame);
        }
    }
}

extern "C" void baldur_dpu_note_skip_notfull(const uint32_t srcRect[4], const uint32_t dstRect[4],
                                             uint64_t surfW, uint64_t surfH,
                                             uint32_t width, uint32_t height,
                                             uint32_t format, uint32_t planes,
                                             bool gpuBypass) {
    __atomic_fetch_add(&g.skipNotFull, 1u, __ATOMIC_RELAXED);
    uint32_t expected = 0u;
    if (srcRect && dstRect &&
        __atomic_compare_exchange_n(&g.skipSampleReady, &expected, 1u, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
        for (unsigned i = 0; i < 4u; ++i) {
            g.skipSrc[i] = srcRect[i];
            g.skipDst[i] = dstRect[i];
        }
        g.skipSurfW = static_cast<uint32_t>(surfW > UINT32_MAX ? UINT32_MAX : surfW);
        g.skipSurfH = static_cast<uint32_t>(surfH > UINT32_MAX ? UINT32_MAX : surfH);
        g.skipDispW = width;
        g.skipDispH = height;
        g.skipFourcc = format;
        g.skipPlanes = planes;
        g.skipBypass = gpuBypass ? 1u : 0u;
        __atomic_store_n(&g.skipSampleReady, 2u, __ATOMIC_RELEASE);
        printf("BALDUR DPU: skip notfull src=%u,%u+%ux%u dst=%u,%u+%ux%u surf=%llux%llu panel=%ux%u fmt=%08x pl=%u bypass=%u\n",
               srcRect[0], srcRect[1], srcRect[2], srcRect[3],
               dstRect[0], dstRect[1], dstRect[2], dstRect[3],
               (unsigned long long)surfW, (unsigned long long)surfH,
               width, height, format, planes, gpuBypass ? 1u : 0u);
    }
}

extern "C" bool baldur_dpu_offer(void *display, IOMemoryDescriptor *memory, uint64_t stride,
                                 uint32_t width, uint32_t height, uint32_t format,
                                 const struct baldur_dpu_frame_meta *meta) {
    if (!__atomic_load_n(&g.on, __ATOMIC_ACQUIRE)) {
        __atomic_fetch_add(&g.rej[0], 1u, __ATOMIC_RELAXED);
        return false;
    }
    if (!baldur_internal_display_is_on()) {
        __atomic_fetch_add(&g.rej[1], 1u, __ATOMIC_RELAXED);
        return false;
    }
    if (!display || !memory || !meta || !meta->valid || meta->base_offset == UINT64_MAX) {
        __atomic_fetch_add(&g.rej[2], 1u, __ATOMIC_RELAXED);
        return false;
    }
    if (ml_at_interrupt_context() || !ml_get_interrupts_enabled() || !preemption_enabled()) {
        __atomic_fetch_add(&g.rej[3], 1u, __ATOMIC_RELAXED);
        return false;
    }
    const uint64_t memLen = memory->getLength();
    if ((!linearFrameFits(format, width, height, stride, memLen, *meta) || !baldur_dpu_ready()) &&
        baldur_dpu_on_panel()) {
        __atomic_fetch_add(&g.rej[4], 1u, __ATOMIC_RELAXED);
        static uint32_t rejectLogged = 0;
        if (!__atomic_exchange_n(&rejectLogged, 1u, __ATOMIC_RELAXED)) {
            printf("BALDUR DPU: offer fallback (got %ux%u fmt=%u fourcc=%08x pl=%u stride=%llu off=%llu len=%llu, want %ux%u BGRA ready=%d)\n",
                   width, height, format, meta->fourcc, meta->planes, (unsigned long long)stride,
                   (unsigned long long)meta->base_offset, (unsigned long long)memLen,
                   g.panelW, g.panelH, baldur_dpu_ready() ? 1 : 0);
        }
        IOLockLock(g.lock);
        g.offeredSeq = g.prepareSeq;
        IOLockUnlock(g.lock);
        return false;
    }
    IOLockLock(g.lock);
    const bool taken = !g.pending;
    if (taken) {
        memory->retain();
        const uint32_t fence = baldur_a840_issued();
        g.frame = {display, memory, stride, width, height, format, fence, *meta};
        g.pending = true;
        g.offeredSeq = g.prepareSeq;
        g.stats[0]++;
        IOLockWakeup(g.lock, &g.frame, true);
    } else {
        __atomic_fetch_add(&g.rej[5], 1u, __ATOMIC_RELAXED);
    }
    IOLockUnlock(g.lock);
    return taken;
}

extern "C" bool baldur_dpu_cursor_offer(IOMemoryDescriptor *memory, uint32_t stride,
                                        uint32_t surf_w, uint32_t surf_h,
                                        int32_t panel_x, int32_t panel_y,
                                        uint32_t w, uint32_t h) {
    if (!__atomic_load_n(&g.on, __ATOMIC_ACQUIRE) ||
        !baldur_internal_display_is_on() ||
        !g.cursorEnabled || !baldur_dpu_cursor_capable() ||
        !memory || !g.cursorLock || !g.cursorPages ||
        ml_at_interrupt_context() || !ml_get_interrupts_enabled() || !preemption_enabled()) {
        return false;
    }
    const uint64_t length = memory->getLength();
    if (length < 4096u || length > (uint64_t)kCursorMaxPages * 4096u ||
        surf_w == 0u || surf_h == 0u || surf_w > 512u || surf_h > 512u ||
        stride < surf_w * 4u || (stride & 3u) != 0u || stride >= 0x10000u ||
        (uint64_t)stride * (uint64_t)surf_h > length) {
        return false;
    }
    IOLockLock(g.cursorLock);
    uint32_t iova = g.cursorSlot.iova;
    if (g.cursorSlot.memory != memory || g.cursorSlot.length != length) {
        releaseCursorSlotLocked();
        if (g.cursorSlot.memory != nullptr) {
            IOLockUnlock(g.cursorLock);
            return false;
        }
        if (memory->prepare() != kIOReturnSuccess) {
            IOLockUnlock(g.cursorLock);
            return false;
        }
        uint32_t count = 0u;
        bool ok = true;
        for (IOByteCount offset = 0; offset < length && ok;) {
            IOByteCount seg = 0;
            const addr64_t pa = memory->getPhysicalSegment(offset, &seg, kIOMemoryMapperNone);
            if (!pa || (pa & 0xfffu) || !seg) {
                ok = false;
                break;
            }
            for (IOByteCount at = 0; at < seg && offset + at < length; at += 4096u) {
                if (count >= kCursorMaxPages) {
                    ok = false;
                    break;
                }
                g.cursorPages[count++] = pa + at;
            }
            offset += seg;
        }
        iova = ok ? baldur_dpu_cursor_map(g.cursorPages, count, length) : 0u;
        if (!iova) {
            memory->complete();
            IOLockUnlock(g.cursorLock);
            return false;
        }
        memory->retain();
        g.cursorSlot = {memory, length, 0, iova, count};
    }
    const bool setOk = baldur_dpu_cursor_set(iova, stride, surf_w, surf_h, panel_x, panel_y, w, h);
    IOLockUnlock(g.cursorLock);
    return setOk;
}

extern "C" void baldur_dpu_cursor_clear(void) {
    if (!g.cursorLock || !__atomic_load_n(&g.on, __ATOMIC_ACQUIRE) ||
        ml_at_interrupt_context() || !ml_get_interrupts_enabled() || !preemption_enabled()) {
        return;
    }
    IOLockLock(g.cursorLock);
    (void)baldur_dpu_cursor_hide();
    releaseCursorSlotLocked();
    IOLockUnlock(g.cursorLock);
}

extern "C" bool baldur_dpu_scanout_on(void) {
    return __atomic_load_n(&g.on, __ATOMIC_ACQUIRE);
}
