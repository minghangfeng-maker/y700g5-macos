// SPDX-License-Identifier: BSD-2-Clause-Patent
// macOS: the second display, a monitor (WujiDp.cpp) or none but in memory. A second subclass of the original IOMobileFramebufferLegacy beside
// NativeLegacyDisplay (GopFramebuffer), which stays as it is: the two share the original family and no line of code or state of ours. This one's
// frames go into ordinary memory (compose()). Without a monitor that is all, and they are reported done at 60 Hz; with one the picture then goes
// to its scanout, and is reported done once that has taken it, by its own frames.
//
// Boot-arg wuji-dp defaults to 3 (second display registered and WujiDp.cpp automatically lights plugged monitors);
// pass wuji-dp=2 to register unplugged/manual-only, or wuji-dp=0 to disable the external display driver completely.
// kern.wuji_extdisp (root): 1 plugs a 1920 x 1080 display in, 2 a 2560 x 1440 one, 40 a 3840 x 2160 and 50 a 5120 x 2880 one (112.5 MiB while it
// is in), 0 takes it out; read: state and counters. A change is made
// on the display's own workloop; the writer waits for it, 2 s at most, and what it asked for goes on without it. All but 0 are EAGAIN until
// makeMonitor's thread is through, so that nothing slow is left for a write. When WindowServer exits with the display plugged in or on its
// way in (wuji_extdisp_windowserver_exit, patches/xnu-12377/macos-0092) it is taken out and stays out for the rest of the boot, so that a
// display WindowServer cannot take does not send it into a loop. A monitor is plugged in and out the same way, by WujiDp.cpp's thread
// (wuji_extdisp_plug, wuji_extdisp_unplug), one display at a time.
//
// Another mode of the monitor (setDigitalOutMode) is no unplug: WindowServer applies the mode it has saved right after every plug, and a plug in answer to
// that never comes to an end (2026-12-23). QuartzCore takes the new size from the mode itself and draws in it at once, so all that macOS can read is
// the new mode's before the call returns; the link follows later, on WujiDp.cpp's thread. An error is no answer either: QuartzCore then
// has no mode at all until the next plug.
//
// gLock: gExt, gCtl, gStat, gMonitor and gRepaint. Taken inside the workloop's gate, so nobody waits for the gate with it held.
//
// How a frame gets here (26C5035r, work/t114d/host/family-order.py): swap_begin gives a request its ID in the gate; swap_submit then asks
// validateSwap() on the submitter's thread, outside the gate, and in a gated action of its own, which can fail for reasons of the family's,
// links the request into its queue and calls kickSwapQueue(). So a request that was passed may never come, and what is in the queue may
// be taken out without a word: track() goes by the queue, and by a request's address and ID together.
//
// What macOS wants of an external display on this path (colorimetry 0, no ICC, external, the sRGB default, a piece smaller than the screen)
// is OPPO-Pad-Mini-macOS-Release's finding (board/opd2515, BSD-2-Clause-Patent).
#include "OriginalExtFramebufferABI.h"
#include "NativeLegacyRequest.h"
#include "NativeHalfCodes.h"
#include "GopDisplayLayout.h"
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/pwr_mgt/IOPMpowerState.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <pexpert/pexpert.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <vm/vm_kern_xnu.h>
#include "WujiLog.h"
#include "WujiSleep.h"
#include "WujiExtDisplayCore.h"
#include "WujiDp.h"

static_assert(kRequestSwapID != 0 && kLegacyLastSwapID != 0, "not in legacy-display-26C5035r.json");
static_assert(kLegacyHeight == kLegacyWidth + 4 && kLegacyWidth % 8 == 0, "the size is not one word");
SYSCTL_DECL(_kern);
extern kmod_info_t g_kernel_kmod_info;
extern "C" {
void wuji_extdisp_static_init(void) __asm__("__GLOBAL__sub_I_BaldurExtDisplay.cpp");
void wuji_extdisp_start(void);                   // LegacyDisplayProbe.cpp, once, after the built-in display
void wuji_extdisp_windowserver_exit(void);       // the kernel, for every exit of a process of that name
void baldur_ext_power_transition(bool on);
void baldur_ext_plugged_notify(void);
void baldur_on_extdisp_gone(void);
uint64_t mach_continuous_time(void);
kern_return_t thread_terminate(thread_t);
void flush_dcache64(addr64_t addr, unsigned count, int phys);
// The original family and IOSurface, bound by the build (legacy-display-26C5035r.json).
IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *);
uint64_t native_legacy_surface_width(OSObject *), native_legacy_surface_height(OSObject *);
uint64_t native_legacy_surface_stride(OSObject *), native_legacy_surface_allocation(OSObject *);
uint64_t native_legacy_surface_base_offset(OSObject *);
uint32_t native_legacy_surface_format(OSObject *), native_legacy_surface_planes(OSObject *);
void native_legacy_vsync_notify(void *display, uint64_t timestamp, uint64_t continuousTime, uint64_t interval);
bool native_legacy_set_refresh_properties(void *display);
void native_legacy_swap_info_dispatch(void *display, void *blob);
IOReturn native_legacy_relbufinfo_notify_dispatch(void *display, uint32_t swapID, uint64_t time1, uint64_t time2);
void native_legacy_hotplug_notify(void *display, uint64_t state);
OSObject *native_legacy_ioav_timing(const void *data, uint32_t standardType, uint32_t timingStandard);
void native_legacy_ioav_timing_colors(OSObject *timing, OSArray *colors);
OSObject *native_legacy_ioav_color(uint32_t standardType, uint32_t depth, uint32_t encoding, uint32_t range, uint32_t eotf,
    uint32_t colorimetry, bool, const OSDictionary *, const OSDictionary *, const OSDictionary *, const OSSet *);
// BaldurA840Core.c / BaldurTurnipGpu GPU fence & per-surface sync API.
#ifndef WUJI_NO_GPU
int baldur_a840_ready(void);
uint32_t baldur_a840_issued(void);
int baldur_a840_wait(uint64_t fence, uint64_t timeout_ns);
__attribute__((weak)) int baldur_gpu_wait_memory(IOMemoryDescriptor *memory, uint64_t timeout_ns) {
    (void)memory;
    (void)timeout_ns;
    return -1;
}
#endif
}
IOReturn extSendAsyncResult(io_user_reference_t *reference, IOReturn result, io_user_reference_t *args, UInt32 count, IOOptionBits options)
    __asm("__ZN12IOUserClient28sendAsyncResult64WithOptionsEPyiS0_jj");

class WujiExtDisplay;
// Slot 296, getDisplayArea(), under the name the header has for this class's override.
#define LABEL(prefix, name) __asm__(#prefix name)
#define SLOT296(prefix, name) LABEL(prefix, "_ZN" name "16opaque296_166493Ev")
extern "C" IOReturn extDisplayArea(WujiExtDisplay *, float *area) SLOT296(__USER_LABEL_PREFIX__, "14WujiExtDisplay");
namespace {
enum : uint32_t {
    kWaitMs = 2000,             // the writer of kern.wuji_extdisp
    kGpuPollUs = 1000, kGpuWaitUs = 250000,
    kColorID = 100, kTimingID = 2000,            // the built-in display's timing is 1000
    kLogged = 4,                // of each kind of bad frame, a plug
    kRetireTries = 60,          // refreshes; then only a new frame tries again, or the family's 5 s limit clears its queue. After an unplug: the next write
};
const char kUuid[] = "57554A49-4558-5444-8053-500000000001";   // IOMFBUUID; without one QuartzCore makes one up at every plug. A monitor: its own
struct Monitor {                                 // EXT_REAL: what is known of it
    struct ext_mode mode[WUJI_EXT_MODES];
    uint32_t modes, now, edidBytes;
    uint8_t edid[256];
};

IOLock *gLock;
WujiExtDisplay *gExt;
ext_ctl gCtl;
Monitor gMonitor;                                // of the EXT_REAL asked for last; plug() takes it over
bool gRepaint;                                   // the monitor's scanout is a new one
bool gUnplugModeSwitch;                          // next unplug is a DP mode renegotiation, not physical disconnect
volatile uint32_t gExtPlugged;                   // lock-free mirror of (gCtl.now == EXT_REAL && gCtl.want == EXT_REAL)
volatile uint32_t gExtModeSwitching;             // lock-free flag: DP mode-switch renegotiation in progress
volatile uint64_t gExtModeSwitchDeadline;        // mach_absolute_time() upper bound for mode-switch hold
constexpr uint32_t kModeSwitchTimeoutMs = 10000u;
void syncExtPluggedLocked() {
    const bool in = (gCtl.now == EXT_REAL && gCtl.want == EXT_REAL);
    __atomic_store_n(&gExtPlugged, in ? 1u : 0u, __ATOMIC_RELEASE);
}
void clearModeSwitchLocked() {
    gUnplugModeSwitch = false;
    __atomic_store_n(&gExtModeSwitching, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gExtModeSwitchDeadline, 0u, __ATOMIC_RELEASE);
}
// Of one connection, the one that is or the last one. A frame received ends as one of copied, same, dropped and cut (it still waited at the
// unplug or at a change of the mode); lost: those that did not, known once the queue is empty. missed: never received, begun before the plug or that
// change, or sent after the unplug. overrun: how often there were more frames in the queue than are kept track of. Only cut and missed may be other
// than 0 when all is well. inRow: refused since one was received. size: the display's, plugged in or not, for whoever asks outside the gate;
// all of it is the same mode's, and `sets` is another number after every change.
struct Size { uint32_t width, height, pitch, sets; uint64_t ns; };
struct Stat { Size size; uint32_t mode, connection, received, copied, same, dropped, cut, missed, refused, inRow, overrun, lost, buffers, gateUs, gateOver; uint64_t digest; } gStat;
template <typename F> void stat(F change) { IOLockLock(gLock); change(gStat); IOLockUnlock(gLock); }
Stat statNow() { Stat now; stat([&now](Stat &s) { now = s; }); return now; }
void count(uint32_t Stat::*field) { stat([field](Stat &s) { ++(s.*field); }); }

bool putNumber(OSDictionary *d, const char *key, uint64_t value) {
    OSNumber *n = OSNumber::withNumber(value, 32);
    const bool ok = n && d->setObject(key, n);
    OSSafeReleaseNULL(n);
    return ok;
}
bool putString(OSDictionary *d, const char *key, const char *value) {
    OSString *s = OSString::withCString(value);
    const bool ok = s && d->setObject(key, s);
    OSSafeReleaseNULL(s);
    return ok;
}
bool putPoint(OSDictionary *d, const char *key, uint32_t x, uint32_t y) {
    OSDictionary *p = OSDictionary::withCapacity(2);
    const bool ok = p && putNumber(p, "X", x) && putNumber(p, "Y", y) && d->setObject(key, p);
    OSSafeReleaseNULL(p);
    return ok;
}
// Marked as the external display, and read back: what does not carry the mark is not started.
bool isExternal(IORegistryEntry *e) { return e->getProperty("external") == kOSBooleanTrue && e->getProperty("IOMFBSupportsICC") == kOSBooleanFalse; }
bool markExternal(IORegistryEntry *e) {
    return e->setProperty("external", kOSBooleanTrue) && e->setProperty("IOMFBSupportsICC", kOSBooleanFalse) && isExternal(e);
}
}  // namespace

// No member has an initializer: IOKit objects are allocated zeroed (NativeLegacyDisplay's validatedAt says why).
class WujiExtDisplay : public IOMobileFramebufferLegacy {
    OSDeclareDefaultStructors(WujiExtDisplay)
    typedef const OriginalLegacySwapRequest *Request;
    IOTimerEventSource *timer;
    IOInterruptEventSource *doorbell;            // rung under gLock: gCtl has something to do
    IOService *monitor;                          // an IODisplay with the EDID, where CoreDisplay looks for one; there once gCtl.ready, if at all
    bool powered, ending;
    // The workloop's, from here on.
    uint32_t mode;                               // EXT_*; 0: unplugged, no memory is held, and the timer runs only for what is left (drain). gStat has it for validateSwap()
    uint32_t connection, before;                 // counts the plugs; the last swap ID given out before this one or its mode, or when frames went out of sight
    uint64_t period, next;                       // of the refresh; next: the coming one, while the timer is set
    Monitor real;                                // EXT_REAL's
    uint32_t frame;                              // of the monitor's scanout, the last one seen
    bool owed;                                   // that frame has begun, but what was shown last was not on it yet
    bool repaint;                                // the picture on show is not the monitor's yet
    bool armed;
    bool crowded;                                // more frames in the queue than there are records
    vm_offset_t buffers[2];                      // the picture on show, and the one being made
    vm_size_t bufferBytes;
    unsigned front;
    bool shown;                                  // buffers[front] holds a picture, of the mode that is
    bool met;                                    // the log has the first frame of this mode with something in it
    uint8_t *half;
    struct Taken {                               // a request in the family's queue
        Request r;
        uint32_t id, connection;                 // the plug it was begun after; 0: an earlier one, or it was out of sight: never read
        uint32_t fence;                          // what the GPU had been given when it came, if anything: `drawn`
        bool drawn, seen;                        // seen: copied or dropped, its owner hears of it at the next refresh
        uint64_t since;
    } accepted[8];                               // the first eight, in the queue's order
    bool waiting;                                // the next frame, for the GPU
    bool ticking;                                // the frame on show is being finished; the next one is looked at after that
    uint32_t published;                          // the EXT_* the properties describe, plugged in or not
    uint32_t late, failures, drains, colorRemap, asked; // failures: of retire(), in a row; drains: tries since the unplug
    uint64_t retiredAt, retiredAtContinuous;
    struct SwapInfo { uint32_t swapID, pad; uint64_t words[5]; } swapInfo[6];
    unsigned swapInfoRead, swapInfoWrite;

    const struct ext_mode *shape(uint32_t state) const { return state == EXT_REAL ? &real.mode[real.now] : ext_mode(state); }
    static uint32_t swapID(Request r) { uint32_t id; memcpy(&id, reinterpret_cast<const uint8_t *>(r) + kRequestSwapID, sizeof id); return id; }
    Taken *taken(Request r) {
        for (Taken &a : accepted) if (r && a.r == r && a.id == swapID(r)) return &a;
        return nullptr;
    }
    // Every request in the queue gets its record here, and what is no longer in it loses its own. A new one is seen first in the kickSwapQueue()
    // of its own submission, before swap_submit returns: its owner has not been able to give the GPU anything later, so the fence is not
    // too late a one. The family has no limit on how many wait (a request is allocated at every swap_begin), and it puts some at the head. Of one
    // that was beyond the eighth neither fence nor whether it was shown is known: no frame begun by then is read, but for the eight.
    void track() {
        Taken old[8];
        memcpy(old, accepted, sizeof old);
        unsigned n = 0;
        Request r = pendingSwapRequest();
        for (; r && n < 8; r = queuedAfter(r)) {
            const Taken *t = nullptr;
            for (const Taken &a : old) if (a.r == r && a.id == swapID(r)) t = &a;
            Taken &a = accepted[n++];
            if (t) { a = *t; continue; }
            a = { r, swapID(r), ours(r) ? connection : 0, 0, false, false, mach_absolute_time() };
#ifndef WUJI_NO_GPU
            if (baldur_a840_ready()) {
                a.fence = baldur_a840_issued();
                a.drawn = a.fence != 0;
            }
#endif
            if (a.connection) stat([](Stat &s) { ++s.received; s.inRow = 0; });
        }
        while (n < 8) accepted[n++] = {};
        if (r) {
            const uint32_t was = before;
            before = lastSwapID();
            if (before != was || !crowded) count(&Stat::overrun);   // they may all have been begun before the plug
        }
        crowded = r;
    }
    uint32_t lastSwapID() const { uint32_t id; memcpy(&id, reinterpret_cast<const uint8_t *>(this) + kLegacyLastSwapID, sizeof id); return id; }
    // Begun since this display was plugged in or got its mode, and of its size (what compose() relies on): it may have been checked before that. The size
    // alone does not tell: a request gets it when it is submitted, not when it is begun.
    bool ours(Request r) const {
        uint32_t dims[2];
        memcpy(dims, reinterpret_cast<const uint8_t *>(r) + kRequestDims, sizeof dims);
        return static_cast<int32_t>(swapID(r) - before) > 0 && dims[0] == shape(mode)->w && dims[1] == shape(mode)->h;
    }
    bool showing() { const Taken *t = taken(pendingSwapRequest()); return t && t->seen && failures <= kRetireTries; }
    bool left() const {                          // of the display before: in the family's queue, or being finished by it
        const void *current;
        memcpy(&current, reinterpret_cast<const uint8_t *>(this) + kLegacyCurrentSwap, sizeof current);
        return current || pendingSwapRequest();
    }
    static uint64_t ticks(uint64_t ns) { uint64_t t = 0; nanoseconds_to_absolutetime(ns, &t); return t; }
    bool vsyncWanted() const {
        const void *client;
        memcpy(&client, reinterpret_cast<const uint8_t *>(this) + kLegacyVsyncClients, sizeof client);
        return client;
    }
    void arm() {
        if (!mode || !timer) return;
        if (!showing() && !waiting && !repaint && !vsyncWanted()) { armed = false; return; }
        const uint64_t now = mach_absolute_time();
        if (!armed && next <= now) {
            struct wuji_dpout_tick t;
            next = now + (scanout(&t) ? ticks(t.next_ns) : period);
        }
        const uint64_t poll = now + ticks(kGpuPollUs * 1000ull);
        armed = true;
        timer->wakeAtTime((waiting || owed) && poll < next ? poll : next);
    }
    bool scanout(struct wuji_dpout_tick *t) const { return mode == EXT_REAL && wuji_dpout_tick(t); }
    void refresh() {
        armed = false;
        if (!mode) { drain(); return; }
        const uint64_t now = mach_absolute_time(), continuous = mach_continuous_time();
        struct wuji_dpout_tick t;
        const bool live = scanout(&t), begun = live ? t.frame != frame : now >= next;
        if (live) {                              // the monitor's own frames, whenever the timer comes
            frame = t.frame;
            next = now + ticks(t.next_ns);
        } else if (begun) {                      // also for a monitor whose scanout is away for a while
            next += period;
            if (next <= now) next = now + period;
        }
        if (begun || owed) {
            owed = live && !t.free;
            if (!owed && showing()) {
                ticking = true;
                retire(pendingSwapRequest());
                ticking = false;
            }
            if (begun && vsyncWanted()) native_legacy_vsync_notify(this, now, continuous, period);
        }
        if (repaint && !live) repaint = false;   // the next scanout asks again
        if (repaint && t.free) show();
        armed = true;                            // next is good
        present();
        arm();
        gateHeld(now);
    }
    // How long one call kept the workloop's gate: the longest, and how many took more than a refresh.
    void gateHeld(uint64_t from) {
        const uint64_t t = mach_absolute_time() - from;
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(t, &ns);
        stat([&](Stat &s) {
            if (ns / 1000 > s.gateUs) s.gateUs = static_cast<uint32_t>(ns / 1000);
            s.gateOver += t > period;
        });
    }
    // The head of the family's queue is finished: the family releases it and tells whoever waits. This may come back to kickSwapQueue.
    // False: the family is at another frame. The request and its record stay as they are.
    bool retire(Request r) {
        if (!activateOnlyPendingSwap(r)) {
            if (!failures++) WUJI_LOG("wuji dp: a frame cannot be finished yet, the family is at another\n");
            return false;
        }
        failures = 0;
        retiredAt = mach_absolute_time();
        retiredAtContinuous = mach_continuous_time();
        native_legacy_parent_complete_current_swap(this);
        return true;
    }
    // Unplugged: what is still in the queue ends at once, unseen, and no notice of this display's frames is left for the next one's. What the
    // family does not let go of yet is tried again at every refresh for a second, then at every write; until then plug() says no.
    void drain() {
        if (ending) return;
        ending = true;
        while (Request r = pendingSwapRequest()) {
            const Taken *t = taken(r);
            const bool seen = t && t->seen, received = t && t->connection;
            if (!retire(r)) break;
            if (!seen) count(received ? &Stat::cut : &Stat::missed);
        }
        tellSwapInfo();
        ending = false;
        if (!timer) return;                      // the display is not there yet, nothing is left
        const bool some = left();
        stat([some](Stat &s) {
            gCtl.left = some;
            if (!some) s.lost = s.received - s.copied - s.same - s.dropped - s.cut;
        });
        if (!some) return;
        if (++drains <= kRetireTries) timer->wakeAtTime(mach_absolute_time() + period);
        else if (drains == kRetireTries + 1) WUJI_LOG("wuji dp: NOT all frames of the last display could be finished, no other one can be plugged in\n");
    }
    void present() {
        track();
        waiting = false;
        struct wuji_dpout_tick scan;
        if (failures > kRetireTries) return;
        Taken *t = taken(pendingSwapRequest());
        if (!t || t->seen) return;
        if (!t->connection) {
            t->seen = true;
            count(&Stat::missed);
            return;
        }
        if (scanout(&scan) && !scan.free) { waiting = true; return; }   // both of its pages are in use
        bool good = true;
#ifndef WUJI_NO_GPU
        int error = 0;
        {
            OSObject *surf = nullptr;
            memcpy(&surf, reinterpret_cast<const uint8_t *>(t->r) + kRequestSurfaces, sizeof surf);
            IOMemoryDescriptor *mem = surf ? native_legacy_surface_descriptor(surf) : nullptr;
            error = mem ? baldur_gpu_wait_memory(mem, 0) : -1;
        }
        if (error == -1) {
            error = t->drawn ? baldur_a840_wait(t->fence, 0) : 0;
        }
        if (error) {
            if (error == ETIMEDOUT && mach_absolute_time() - t->since < ticks(kGpuWaitUs * 1000ull)) { waiting = true; return; }
            good = false;                        // never what the GPU may still be writing
            if (late++ < kLogged) WUJI_LOG("wuji dp: frame dropped, the GPU %s %u\n", error == ETIMEDOUT ? "has not finished" : "does not know", t->fence);
        }
#endif
        t->seen = true;                          // shown or not: it must not hold up those after it
        if (!good || !compose(t->r)) count(&Stat::dropped);
    }
    // The picture on show to the monitor. No page free: again at the next refresh. No scanout, or one of the mode before: the next one asks for it (gRepaint).
    void show() { repaint = wuji_dpout_show(reinterpret_cast<const uint32_t *>(buffers[front]), shape(mode)->w, shape(mode)->h) == EBUSY; }
    // The frame's way to where it is shown.
    // shortcut: the surface is mapped for every frame and read by the CPU, good for 1440p at 60 Hz; a larger or faster display needs the
    // GPU or the display controller to fetch it.
    bool compose(Request r) {
        const uint8_t *q = reinterpret_cast<const uint8_t *>(r);
        const struct ext_mode *m = shape(mode);
        ext_frame f = {};
        f.width = m->w;
        f.height = m->h;
        OSObject *surface;
        memcpy(&surface, q + kRequestSurfaces, sizeof surface);
        IOMemoryMap *map = nullptr;
        if (surface) {
            /* Accept linear 'BGRA' (planes==0), planar linear '&BGA' (planes<=1), and 'RGhA'. */
            if (!isBgra(surface) && !isHalf(surface)) return false;
            uint32_t from[4], to[4];
            memcpy(from, q + kRequestRect0, sizeof from);
            memcpy(to, q + kRequestRect1, sizeof to);
            f.sx = from[0]; f.sy = from[1]; f.w = from[2]; f.h = from[3]; f.dx = to[0]; f.dy = to[1];
            f.stride = native_legacy_surface_stride(surface);
            if (isHalf(surface) && !(f.half = halfTable())) return false;
            IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
            const uint64_t baseOffset = native_legacy_surface_base_offset(surface);
            if (baseOffset == UINT64_MAX) return false;
            map = memory ? memory->map(kIOMapAnywhere | kIOMapReadOnly | kIOMapCopybackCache) : nullptr;
            const uint64_t mapLen = map ? static_cast<uint64_t>(map->getLength()) : 0ull;
            const uint64_t bpp = f.half ? 8ull : 4ull;
            const uint64_t right = static_cast<uint64_t>(f.sx) + f.w;
            const uint64_t bottom = static_cast<uint64_t>(f.sy) + f.h;
            if (!map || !map->getVirtualAddress() || mapLen < native_legacy_surface_allocation(surface) ||
                mapLen > UINT32_MAX || baseOffset >= mapLen ||
                right > UINT32_MAX || bottom > UINT32_MAX || f.stride < right * bpp ||
                (f.h && !baldur_gop_plane_span(baseOffset, f.stride, static_cast<uint32_t>(bottom), mapLen, nullptr, nullptr))) {
                OSSafeReleaseNULL(map);
                return false;
            }
            f.src = reinterpret_cast<const uint8_t *>(map->getVirtualAddress()) + baseOffset;
            // Lines of the frame before, in a surface the GPU wrote (NativeLegacyDisplay's copy does the same).
            flush_dcache64(static_cast<addr64_t>(map->getVirtualAddress() + baseOffset),
                           static_cast<unsigned>(mapLen - baseOffset), false);
        }
        uint64_t digest = 0;                     // not of a monitor's: nobody compares it, and every frame would pay for it
        if (ext_compose(&f, reinterpret_cast<uint32_t *>(buffers[!front]), shown ? reinterpret_cast<uint32_t *>(buffers[front]) : nullptr, mode == EXT_REAL ? nullptr : &digest)) {
            front = !front;
            shown = true;
            if (f.w && !met) WUJI_LOG("wuji dp: the first picture: %u x %u at %u,%u of %u x %u (fmt %x pl %u stride %llu)\n",
                                      f.w, f.h, f.dx, f.dy, f.width, f.height,
                                      surface ? native_legacy_surface_format(surface) : 0u,
                                      surface ? native_legacy_surface_planes(surface) : 0u,
                                      (unsigned long long)f.stride);
            met = met || f.w;
            if (mode == EXT_REAL) show();
            stat([&](Stat &s) { s.digest = digest; ++s.copied; });
        } else {
            count(&Stat::same);
        }
        OSSafeReleaseNULL(map);
        return true;
    }
    static bool isHalf(OSObject *surface) { return native_legacy_surface_format(surface) == 0x52476841 && !native_legacy_surface_planes(surface); }
    static bool isBgra(OSObject *surface) {
        /* Accept linear 'BGRA' (planes==0) and Apple's planar linear '&BGA' (0x26424741, planes<=1):
         * TurnipMetal/NativeMetal write plain linear BGRA8 rows (IOMFBMaxCompressedSizeInBytes=0),
         * with plane 0 baseOffset/stride resolved via native_legacy_surface_{base_offset,stride}(). */
        const uint32_t format = native_legacy_surface_format(surface), planes = native_legacy_surface_planes(surface);
        return (format == 0x42475241u && planes == 0u) || (format == 0x26424741u && planes <= 1u);
    }
    const uint8_t *halfTable() {
        if (half || !(half = static_cast<uint8_t *>(IOMallocData(32768)))) return half;
        for (unsigned bits = 0, code = 0; bits < 32768; ++bits) {
            while (code < 255 && bits >= native_half::kLinear[code]) ++code;
            half[bits] = bits > 0x7c00 ? 0 : static_cast<uint8_t>(code);
        }
        return half;
    }
    // Of the monitor's largest mode, whichever it begins with: a change of the mode then needs no memory and cannot fail for want of it.
    bool memoryUp(uint32_t to) {
        vm_size_t pixels = 0;
        for (uint32_t k = 0; k < (to == EXT_REAL ? real.modes : 1); ++k) {
            const struct ext_mode *m = to == EXT_REAL ? &real.mode[k] : ext_mode(to);
            if (static_cast<vm_size_t>(m->w) * m->h > pixels) pixels = static_cast<vm_size_t>(m->w) * m->h;
        }
        bufferBytes = round_page(pixels * 4);
        for (vm_offset_t &b : buffers) {
            if (kmem_alloc(kernel_map, &b, bufferBytes, static_cast<kma_flags_t>(KMA_DATA_SHARED | KMA_ZERO), VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
                b = 0;
                return false;
            }
            count(&Stat::buffers);
        }
        return true;
    }
    void memoryDown() {
        for (vm_offset_t &b : buffers) {
            if (!b) continue;
            kmem_free(kernel_map, b, bufferBytes);
            b = 0;
            stat([](Stat &s) { --s.buffers; });
        }
        if (half) IOFreeData(half, 32768);
        half = nullptr;
        shown = repaint = owed = false;
        front = 0;
    }

    // The family reads the size itself, too, and whoever submits a frame does it outside the gate: both words with one store.
    void size(const struct ext_mode *m) {
        stat([&](Stat &s) {
            s.size = { m->w, m->h, m->w * 254u / (m->cmw * 100u), s.size.sets + 1, ext_period_ns(m) };
            __atomic_store_n(reinterpret_cast<uint64_t *>(reinterpret_cast<uint8_t *>(this) + kLegacyWidth), static_cast<uint64_t>(m->h) << 32 | m->w, __ATOMIC_RELEASE);
        });
    }
    int plug(uint32_t to) {
        if (left()) return EBUSY;                // drain() has just tried
        if (to == EXT_REAL) {
            if (published == EXT_REAL) published = EXT_1080P;   // the monitor before is gone, and what is known of it now
            IOLockLock(gLock);
            real = gMonitor;
            IOLockUnlock(gLock);
        }
        const struct ext_mode *m = shape(to);
        if (!memoryUp(to)) { memoryDown(); return ENOMEM; }
        size(m);
        __atomic_store_n(&asked, 0, __ATOMIC_RELEASE);
        mode = to;
        if (!publishMode(to) || !tellMode(real.now)) {   // as it was before
            mode = published;
            size(shape(mode));
            if (!publishMode(mode) || !tellMode(real.now)) WUJI_LOG("wuji dp: nor can the properties of before be set\n");
            mode = EXT_OFF;
            memoryDown();
            return EIO;
        }
        published = to;
        period = ticks(ext_period_ns(m));
        next = 0;
        armed = crowded = met = false;
        late = failures = 0;
        before = lastSwapID();
        if (!++connection) ++connection;
        stat([this](Stat &s) { s = { .size = s.size, .mode = mode, .connection = connection, .buffers = 2 }; });   // here only: the queue is empty, and nothing was taken before
        native_legacy_set_refresh_properties(this);
        if (to == EXT_REAL) {
            /* Publish plugged state & wake PM coordinator BEFORE macOS hotplug notification
             * so external power callbacks observe plugged==true immediately. */
            __atomic_store_n(&gExtPlugged, 1u, __ATOMIC_RELEASE);
            baldur_ext_plugged_notify();
        }
        native_legacy_hotplug_notify(this, 1);
        arm();
        WUJI_LOG("wuji dp: %u x %u plugged in\n", m->w, m->h);
        return 0;
    }
    // Another mode of the monitor that is plugged in, all of it but the link. What macOS has begun by now is of the mode before: it is never read, and ends
    // in its turn, a refresh each, as every frame does.
    void turn(uint32_t to) {
        real.now = to;
        const struct ext_mode *m = shape(mode);
        size(m);
        period = ticks(ext_period_ns(m));
        before = lastSwapID();
        shown = repaint = met = false;
        failures = 0;                            // what the family could not finish has its tries again
        for (Taken &a : accepted) if (a.r && !a.seen) { a.seen = true; count(a.connection ? &Stat::cut : &Stat::missed); }
        stat([](Stat &s) { s.inRow = 0; });
        native_legacy_set_refresh_properties(this);
        arm();
        WUJI_LOG("wuji dp: %u x %u from here on\n", m->w, m->h);
    }
    IOReturn setMode(uint32_t colorID, uint32_t timingID) {
        const uint32_t first = kTimingID + (mode ? mode : EXT_1080P);
        if (colorID != kColorID || timingID < first || timingID >= first + (mode == EXT_REAL ? real.modes : 1)) return kIOReturnBadArgument;
        const uint32_t was = real.now, to = mode == EXT_REAL ? timingID - first : was;
        if (!tellMode(to)) { (void)tellMode(was); return kIOReturnNoMemory; }   // before anything is another
        if (to != was) {
            turn(to);
            wuji_dpout_mode(to);
        }
        if (mode) __atomic_store_n(&asked, timingID, __ATOMIC_RELEASE);
        return kIOReturnSuccess;
    }
    bool tellMode(uint32_t k) {                  // k: which one of a monitor's
        const struct ext_mode *m = mode == EXT_REAL ? &real.mode[k] : shape(mode);
        return setProperty("DisplayWidth", m->w, 32) && setProperty("DisplayHeight", m->h, 32) &&
               setProperty("DPTimingModeId", kTimingID + (mode ? mode : EXT_1080P) + (mode == EXT_REAL ? k : 0), 32);
    }
    void unplug(bool isModeSwitch = false) {
        drains = 0;
        if (!mode) { drain(); return; }
        mode = EXT_OFF;
        __atomic_store_n(&asked, 0, __ATOMIC_RELEASE);
        stat([](Stat &s) { s.mode = EXT_OFF; }); // nothing is taken any more
        timer->cancelTimeout();
        armed = false;
        drain();
        native_legacy_hotplug_notify(this, 0);
        memoryDown();
        const Stat s = statNow();
        WUJI_LOG("wuji dp: unplugged (%s) after %u frames: %u copied, %u the same, %u dropped, %u cut off, %u lost; %u missed, %u refused, %u overruns; at most %u us at a time, %u times over a refresh\n",
                 isModeSwitch ? "mode-switch" : "gone",
                 s.received, s.copied, s.same, s.dropped, s.cut, s.lost, s.missed, s.refused, s.overrun, s.gateUs, s.gateOver);
        __atomic_store_n(&gExtPlugged, 0u, __ATOMIC_RELEASE);
        baldur_ext_plugged_notify();
        if (!isModeSwitch) {
            baldur_on_extdisp_gone();
        }
    }
    void serve() {
        uint32_t to;
        if (!mode) drain();                      // so that a 0 finds out whether something is still left, and a 1 or 2 has another try
        IOLockLock(gLock);
        if (gRepaint) { gRepaint = false; repaint = shown && mode == EXT_REAL; }
        while (gExt == this && ext_next(&gCtl, &to)) {
            const bool modeSwitch = (!to && gUnplugModeSwitch && gCtl.why == EXT_OPEN);
            gUnplugModeSwitch = false;
            IOLockUnlock(gLock);
            int error = 0;
            if (to) error = plug(to); else unplug(modeSwitch);
            if (error) WUJI_LOG("wuji dp: %u not plugged in: error %d\n", to, error);
            IOLockLock(gLock);
            ext_did(&gCtl, to, error);
            syncExtPluggedLocked();
            bool replugFailedFromModeSwitch = false;
            if (to != EXT_OFF) {
                /* Re-plug finished (success already set gExtPlugged=1 above so there is zero gap;
                 * failure drops modeSwitch and triggers L5 failsafe immediately). */
                const bool wasModeSwitching =
                    (__atomic_load_n(&gExtModeSwitching, __ATOMIC_ACQUIRE) != 0u);
                clearModeSwitchLocked();
                if (error != 0 && wasModeSwitching) {
                    replugFailedFromModeSwitch = true;
                }
            } else if (!modeSwitch) {
                clearModeSwitchLocked();
            }
            IOLockUnlock(gLock);
            baldur_ext_plugged_notify();
            if (replugFailedFromModeSwitch) {
                baldur_on_extdisp_gone();
            }
            IOLockLock(gLock);
        }
        IOLockWakeup(gLock, &gCtl, false);
        IOLockUnlock(gLock);
        if (repaint) arm();
    }
    static void timerFired(OSObject *me, IOTimerEventSource *) { static_cast<WujiExtDisplay *>(me)->refresh(); }
    static void doorbellRung(OSObject *me, IOInterruptEventSource *, int) { static_cast<WujiExtDisplay *>(me)->serve(); }

    // What CoreDisplay reads of the monitor, and read back: half of it would be another display.
    static bool identify(IOService *monitor, const uint8_t *raw, uint32_t bytes) {
        const uint32_t maker = raw[8] << 8 | raw[9], model = raw[10] | raw[11] << 8;
        OSData *edid = OSData::withBytes(raw, bytes);
        const bool set = edid && monitor->setProperty("IODisplayEDID", edid) && monitor->setProperty("DisplayVendorID", maker, 32) &&
                         monitor->setProperty("DisplayProductID", model, 32);
        OSSafeReleaseNULL(edid);
        const OSData *has = OSDynamicCast(OSData, monitor->getProperty("IODisplayEDID"));
        const OSNumber *vendor = OSDynamicCast(OSNumber, monitor->getProperty("DisplayVendorID")), *product = OSDynamicCast(OSNumber, monitor->getProperty("DisplayProductID"));
        return set && has && has->isEqualTo(raw, bytes) && vendor && vendor->unsigned32BitValue() == maker && product && product->unsigned32BitValue() == model;
    }
    static OSObject *timingOf(const struct ext_mode *m) {
        uint32_t timingData[20] = {};
        timingData[1] = ext_htotal(m); timingData[2] = m->w; timingData[3] = m->hsync; timingData[4] = m->hback; timingData[5] = m->hfront;
        timingData[7] = 1;
        timingData[9] = ext_vtotal(m); timingData[10] = m->h; timingData[11] = m->vsync; timingData[12] = m->vback; timingData[13] = m->vfront;
        timingData[14] = ext_hz_16_16(m);
        timingData[17] = m->clock;
        return native_legacy_ioav_timing(timingData, 2, 4);
    }
    // The display as macOS reads it: the properties of NativeLegacyDisplay::publishDisplayAttributes, for an external display.
    bool publishMode(uint32_t to) {
        const bool isReal = to == EXT_REAL;
        const struct ext_mode *m = shape(to), *native = isReal ? &real.mode[real.modes - 1] : m;   // the last one is what the monitor prefers
        uint8_t made[128];
        if (!isReal) ext_edid(m, made);
        const uint8_t *edid = isReal ? real.edid : made;
        const uint32_t maker = edid[8] << 8 | edid[9];
        const char makerName[4] = { static_cast<char>('@' + (maker >> 10 & 31)), static_cast<char>('@' + (maker >> 5 & 31)), static_cast<char>('@' + (maker & 31)), 0 };
        char uuid[sizeof kUuid];
        memcpy(uuid, kUuid, sizeof uuid);
        if (isReal) snprintf(uuid + 28, 9, "%04X%04X", maker, m->product);
        OSObject *color = native_legacy_ioav_color(2, 8, 0, 0, 0, 0, false, nullptr, nullptr, nullptr, nullptr);
        OSDictionary *attributes = OSDictionary::withCapacity(16), *product = OSDictionary::withCapacity(4), *chromaticity = OSDictionary::withCapacity(3);
        OSDictionary *white = OSDictionary::withCapacity(3), *transport = OSDictionary::withCapacity(2), *source = OSDictionary::withCapacity(7);
        OSDictionary *scaling = OSDictionary::withCapacity(2), *layers = OSDictionary::withCapacity(1);
        OSArray *colors = OSArray::withCapacity(1), *timings = OSArray::withCapacity(2);
        bool ok = false;
        if (color && attributes && product && chromaticity && white && transport && source && scaling && layers && colors && timings) {
            auto ident = [](OSObject *element, uint64_t id, uint32_t score) {   // IOAVElement: its ID at 16, its score at 24
                memcpy(reinterpret_cast<uint8_t *>(element) + 16, &id, sizeof id);
                memcpy(reinterpret_cast<uint8_t *>(element) + 24, &score, sizeof score);
            };
            ident(color, kColorID, kColorID);
            ok = colors->setObject(color);
            for (uint32_t k = 0; ok && k < (isReal ? real.modes : 1); ++k) {   // the one it runs at scores highest: macOS takes it unless it knows better
                OSObject *timing = timingOf(isReal ? &real.mode[k] : m);
                ok = timing;
                if (ok) ident(timing, kTimingID + to + k, !isReal || k == real.now ? 3000 : 2000);
                ok = ok && timings->setObject(timing);
                if (ok) native_legacy_ioav_timing_colors(timing, colors);
                OSSafeReleaseNULL(timing);
            }
            ok = ok && putString(product, "ManufacturerID", makerName) && putNumber(product, "LegacyManufacturerID", maker) && putNumber(product, "ProductID", m->product) && putNumber(product, "SerialNumber", 0) &&
                 putString(product, "ProductName", m->name) &&
                 putPoint(chromaticity, "Red", 41943, 21627) && putPoint(chromaticity, "Green", 19661, 39322) && putPoint(chromaticity, "Blue", 9830, 3932) &&
                 putNumber(white, "X", 20493) && putNumber(white, "Y", 21561) && putNumber(white, "Gamma", 144179) &&
                 attributes->setObject("SupportsPQEOTF", kOSBooleanFalse) && attributes->setObject("ProductAttributes", product) &&
                 attributes->setObject("Chromaticity", chromaticity) && attributes->setObject("DefaultColorSpaceIsSRGB", kOSBooleanTrue) &&
                 attributes->setObject("DefaultWhitePoint", white) && attributes->setObject("SupportsStandby", kOSBooleanTrue) &&
                 putNumber(attributes, "ContinuousFrequencySupport", 3) && putNumber(attributes, "NativeFormatHorizontalPixels", native->w) &&
                 putNumber(attributes, "NativeFormatVerticalPixels", native->h) && putNumber(attributes, "PreciseAspectRatio", (static_cast<uint64_t>(native->w) << 16) / native->h) &&
                 putNumber(attributes, "MaxHorizontalImageSize", m->cmw) && putNumber(attributes, "MaxVerticalImageSize", m->cmh) &&
                 putString(transport, "Upstream", "DP") && putString(transport, "Downstream", "DP") &&
                 putNumber(source, "MaxSrcBufferWidth", 16384) && putNumber(source, "MaxSrcBufferHeight", 16384) && putNumber(source, "MaxSrcRectWidth", 8192) &&
                 putNumber(source, "MaxSrcRectTotal", 0) && putNumber(source, "IOMFBMaxCompressedSizeInBytes", 0) &&
                 putNumber(source, "IOMFBCompressionSupport", 0) && putNumber(source, "IOMFBAsyncRGBCompressionSupport", 0) &&
                 putNumber(scaling, "RGBLayer_MinScaleFraction", 1) && putNumber(scaling, "RGBLayer_MaxScale", 1) && putNumber(layers, "MaxNumLayers", 1) &&
                 setProperty("DisplayAttributes", attributes) && setProperty("Transport", transport) && setProperty("ColorElements", colors) &&
                 setProperty("TimingElements", timings) && setProperty("IOMFBMaxSrcPixels", source) && setProperty("IOMFBScalingLimits", scaling) &&
                 setProperty("IOMFBNumLayers", layers) && setProperty("IOMFBUUID", uuid);
            ok = ok && (!monitor || identify(monitor, edid, isReal ? real.edidBytes : sizeof made));
        }
        OSSafeReleaseNULL(color); OSSafeReleaseNULL(attributes); OSSafeReleaseNULL(product); OSSafeReleaseNULL(chromaticity);
        OSSafeReleaseNULL(white); OSSafeReleaseNULL(transport); OSSafeReleaseNULL(source); OSSafeReleaseNULL(scaling); OSSafeReleaseNULL(layers);
        OSSafeReleaseNULL(colors); OSSafeReleaseNULL(timings);
        return ok;
    }

public:
    void ring() { doorbell->interruptOccurred(nullptr, nullptr, 0); }   // under gLock
    // On a thread of its own, once, right after the start (IOGraphicsFamily may have to be loaded first). The IODisplay then stays, whatever is
    // plugged in: a mode only changes its properties, as OPPO's external display and the built-in one keep theirs. It is handed over
    // under gLock, and only to a display that is still there.
    static void makeMonitor(void *me, wait_result_t) {
        WujiExtDisplay *d = static_cast<WujiExtDisplay *>(me);
        const OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IOGraphicsFamily");
        // IODisplay itself is abstract, there is never one made of it. AppleDisplay adds nothing before its start(), which is not called here.
        OSObject *object = loaded == kOSReturnSuccess || loaded == kOSKextReturnStartStopError ? OSMetaClass::allocClassWithName("AppleDisplay") : nullptr;
        IOService *display = OSDynamicCast(IOService, object);
        const char *failed = !display ? "class" : !display->init() ? "init" : nullptr;
        if (!failed) {
            uint8_t edid[128];
            ext_edid(ext_mode(EXT_1080P), edid);
            display->setName("WujiExtMonitor");
            failed = !identify(display, edid, sizeof edid) ? "EDID" : !display->attach(d) ? "attach" : nullptr;
        }
        const bool made = !failed;
        IOLockLock(gLock);
        const bool here = gExt == d;
        if (here && made) d->monitor = display;
        gCtl.ready = 1;
        IOLockUnlock(gLock);
        if (made && !here) display->detach(d);
        if (!made || !here) OSSafeReleaseNULL(object);
        if (made) WUJI_LOG("wuji dp: ready for kern.wuji_extdisp\n");
        else WUJI_LOG("wuji dp: ready for kern.wuji_extdisp, but no IODisplay (%x, %s), the display goes without\n", loaded, failed);
        d->release();
        thread_terminate(current_thread());
    }

    IOService *probe(IOService *provider, SInt32 *score) override {
        return provider && isExternal(provider) && isExternal(this) ? native_legacy_parent_probe(this, provider, score) : nullptr;
    }
    bool startHardware() override {
        const struct ext_mode *m = ext_mode(EXT_1080P);
        size(m);
        if (!installDefaultSurface(m->w, m->h) || !publishMode(EXT_1080P)) return false;
        published = EXT_1080P;
        setProperty("SupportRelbufInfoCb", 1ULL, 32);
        native_legacy_hotplug_notify(this, 0);
        return true;
    }
    bool start(IOService *provider) override {
        size(ext_mode(EXT_1080P));               // the family may ask before startHardware()
        if (!native_legacy_parent_start(this, provider)) return false;
        // The original user clients wait for the powered word, as NativeLegacyDisplay::announcePoweredByFirmware explains.
        OriginalLegacyStateRequest on = { 1, 0, 0, 1, 1, {} };
        native_legacy_parent_apply_state_request(this, &on, false);
        colorRemap = 0;                          // normal colours, as the built-in display says: WindowServer copies no mirrored picture to a display with another value
        static IOPMPowerState states[2] = {};
        states[0].version = states[1].version = 1;
        states[1].capabilityFlags = kIOPMDeviceUsable;
        PMinit();
        powered = initialized;
        if (powered) {
            provider->joinPMtree(this);
            powered = registerPowerDriver(this, states, 2) == kIOReturnSuccess && changePowerStateToPriv(1) == kIOReturnSuccess;
            if (!powered) PMstop();
        }
        IOWorkLoop *loop = getWorkLoop();
        timer = IOTimerEventSource::timerEventSource(this, &WujiExtDisplay::timerFired);
        if (timer && (!loop || loop->addEventSource(timer) != kIOReturnSuccess)) OSSafeReleaseNULL(timer);
        doorbell = IOInterruptEventSource::interruptEventSource(this, &WujiExtDisplay::doorbellRung);
        if (doorbell && (!loop || loop->addEventSource(doorbell) != kIOReturnSuccess)) OSSafeReleaseNULL(doorbell);
        if (powered && timer && doorbell) { doorbell->enable(); return true; }
        WUJI_LOG("wuji dp: power %u, timer %u, doorbell %u\n", powered, timer != nullptr, doorbell != nullptr);
        stop(provider);
        return false;
    }
    void stop(IOService *provider) override {
        if (gLock) {
            IOLockLock(gLock);
            if (gExt == this) {
                gExt = nullptr;                  // nobody rings any more
                ext_gone(&gCtl);
                syncExtPluggedLocked();
                IOLockWakeup(gLock, &gCtl, false);
            }
            IOLockUnlock(gLock);
        }
        if (IOWorkLoop *loop = getWorkLoop()) {
            loop->runAction([](OSObject *me, void *, void *, void *, void *) -> IOReturn { static_cast<WujiExtDisplay *>(me)->unplug(); return kIOReturnSuccess; }, this);
            bool some = gLock;                   // what is left has its second, as after any unplug
            for (unsigned ms = 0; some && ms < 1200; ms += 20) {
                IOLockLock(gLock);
                some = gCtl.left;
                IOLockUnlock(gLock);
                if (some) IOSleep(20);
            }
            if (timer) loop->removeEventSource(timer);
            if (doorbell) loop->removeEventSource(doorbell);
        }
        OSSafeReleaseNULL(timer);
        OSSafeReleaseNULL(doorbell);
        if (monitor) monitor->detach(this);
        OSSafeReleaseNULL(monitor);
        if (powered) PMstop();
        powered = false;
        native_legacy_parent_stop(this, provider);
    }
    // As it is in the original; the build has no other name for this slot and newUserClient's, which NativeLegacyDisplay overrides.
    void free() override { native_legacy_parent_free(this); }
    IOReturn setPowerState(unsigned long ordinal, IOService *device) override {
        if (ordinal > 1) return kIOReturnUnsupported;
        const IOReturn rc = native_legacy_parent_set_power_state(this, ordinal, device);
        if (rc == kIOReturnSuccess) {
            baldur_ext_power_transition(ordinal != 0);
        }
        return rc;
    }
    void registerService(IOOptionBits options = 0) override {
        native_legacy_set_refresh_properties(this);
        IOService::registerService(options);
    }
    IOReturn newUserClient(task_t task, void *security, UInt32 type, IOUserClient **client) override {
        return native_legacy_parent_new_user_client(this, task, security, type, client);
    }
    bool isMainDisplay() override { return false; }
    // One fixed rate: the interval in 32.32 seconds and in mach time, shortest and longest.
    bool getRefreshAttributes(uint64_t *words, bool fixed) override {
        if (!native_legacy_parent_refresh_attributes(this, words, fixed) || !words) return false;
        const uint64_t ns = statNow().size.ns;
        words[0] = words[2] = (ns << 32) / 1000000000ull;
        words[1] = words[3] = ticks(ns);
        return true;
    }
    IOReturn getDotPitch(uint32_t *pitch) override {
        if (!pitch) return kIOReturnBadArgument;
        *pitch = statNow().size.pitch;
        return kIOReturnSuccess;
    }
    void getDisplayDimensions(uint32_t *width, uint32_t *height) override {
        const Size now = statNow().size;
        if (width) *width = now.width;
        if (height) *height = now.height;
    }
    void opaque296() override;                   // extDisplayArea()

    void kickSwapQueue() override {
        if (!mode) { drain(); return; }          // it was checked before the unplug
        if (ticking) return;
        const uint64_t from = mach_absolute_time();
        if (failures > kRetireTries) failures = kRetireTries;   // one more try
        present();
        arm();
        gateHeld(from);
    }
    // On the submitter's thread, outside the gate, and no promise that the request gets any further: nothing is kept of it.
    bool validateSwap(Request r) override {
        const Stat now = statNow();
        if (!now.mode) { count(&Stat::missed); return false; }   // WindowServer has not heard of the unplug yet
        const uint32_t width = now.size.width, height = now.size.height;
        const uint8_t *q = reinterpret_cast<const uint8_t *>(r);
        auto word = [q](unsigned at) { uint32_t v; memcpy(&v, q + at, sizeof v); return v; };
        uint32_t from[4] = {}, to[4] = {};
        OSObject *surfaces[4] = {}, *surface = nullptr;
        bool ok = false;
        if (r) {
            memcpy(surfaces, q + kRequestSurfaces, sizeof surfaces);
            surface = surfaces[0];
            memcpy(from, q + kRequestRect0, sizeof from);
            memcpy(to, q + kRequestRect1, sizeof to);
            ok = !surfaces[1] && !surfaces[2] && !surfaces[3] && word(kRequestDims) == width && word(kRequestDims + 4) == height &&
                 !word(kRequestOptions) && !word(kRequestOptions + 4) && !word(kRequestOptions + 8);
        }
        const uint32_t masks[3] = { r ? word(kRequestMasks) : 0, r ? word(kRequestMasks + 4) : 0, r ? word(kRequestMasks + 8) : 0 };
        if (ok && !surface) {
            ok = native_legacy_blank_state(masks[0], masks[1], masks[2]);
        } else if (ok) {
            // One picture, unscaled, wherever it lies on the screen: a mirrored picture of another shape leaves the sides free.
            ok = native_legacy_single_layer_state(masks[0], masks[1], masks[2]) && surface->metaCast("IOSurface") && (isBgra(surface) || isHalf(surface)) &&
                 from[2] && from[3] && from[2] == to[2] && from[3] == to[3] && static_cast<uint64_t>(to[0]) + to[2] <= width && static_cast<uint64_t>(to[1]) + to[3] <= height;
            const uint64_t right = static_cast<uint64_t>(from[0]) + from[2], bottom = static_cast<uint64_t>(from[1]) + from[3];
            IOMemoryDescriptor *memory = ok ? native_legacy_surface_descriptor(surface) : nullptr;
            const uint64_t stride = ok ? native_legacy_surface_stride(surface) : 0;
            const uint64_t baseOffset = ok ? native_legacy_surface_base_offset(surface) : UINT64_MAX;
            const uint64_t memLen = (ok && memory && memory->metaCast("IOMemoryDescriptor")) ? static_cast<uint64_t>(memory->getLength()) : 0ull;
            const uint64_t bpp = ok ? (isHalf(surface) ? 8ull : 4ull) : 4ull;
            ok = ok && memLen > 0ull && memLen <= UINT32_MAX &&
                 baseOffset != UINT64_MAX && baseOffset < memLen &&
                 right <= UINT32_MAX && bottom <= UINT32_MAX &&
                 right <= native_legacy_surface_width(surface) && bottom <= native_legacy_surface_height(surface) &&
                 stride >= right * bpp &&
                 native_legacy_surface_bounds(static_cast<uint32_t>(right), static_cast<uint32_t>(bottom), stride, native_legacy_surface_allocation(surface), memLen) &&
                 baldur_gop_plane_span(baseOffset, stride, static_cast<uint32_t>(bottom), memLen, nullptr, nullptr);
        }
        if (ok) return true;
        bool say = false;                        // another display may have been plugged in meanwhile, or this one's mode be another: no fault of its
        stat([&](Stat &s) {
            if (s.connection != now.connection || s.size.sets != now.size.sets) { ++s.missed; return; }
            say = ++s.refused <= kLogged;
            ++s.inRow;
        });
        if (say)
            WUJI_LOG("wuji dp: swap refused: %u,%u %u x %u to %u,%u %u x %u of %u x %u, masks %x %x %x, format %x pl %u\n", from[0], from[1], from[2], from[3], to[0], to[1],
                     to[2], to[3], width, height, masks[0], masks[1], masks[2],
                     surface && surface->metaCast("IOSurface") ? native_legacy_surface_format(surface) : 0,
                     surface && surface->metaCast("IOSurface") ? native_legacy_surface_planes(surface) : 0);
        return false;
    }
    // macOS only asks here whether a timing generator runs, and it asks at more than one place (the log of its 5 s limit, a display without
    // clients). Nothing is cancelled by it: the family empties its queue at slot 471 (clear_up_swap_queue_gated), and track() sees that.
    bool are_timings_enabled() const override { return false; }

    // The notices held back so far go to those who asked for them; none is left (read == write).
    void tellSwapInfo() {
        for (; swapInfoRead != swapInfoWrite; swapInfoRead = (swapInfoRead + 1) % 6) native_legacy_swap_info_dispatch(this, &swapInfo[swapInfoRead]);
    }
    // From here on the family's hooks as NativeLegacyDisplay has them; its comments say what each is for.
    IOReturn collectCompletionReports(uint32_t swapID, void *, uint32_t *, uint32_t) override {
        static_assert(sizeof(SwapInfo) == 48, "IOMobileFramebufferLegacy::SwapInfoBlob");
        const uint8_t *self = reinterpret_cast<const uint8_t *>(this), *swap;
        memcpy(&swap, self + kLegacyCurrentSwap, sizeof swap);
        uint32_t dropped = 0, second;
        if (swap) memcpy(&dropped, swap + kRequestDropReasons, sizeof dropped);
        if (!swap || dropped) return kIOReturnUnsupported;
        if (swapID) (void)native_legacy_relbufinfo_notify_dispatch(this, swapID, retiredAt, retiredAt);
        uint16_t held;
        memcpy(&held, self + kLegacySwapInfoHeld, sizeof held);
        if (!held) tellSwapInfo();
        SwapInfo &info = swapInfo[swapInfoWrite];
        info = {};
        info.swapID = swapID;
        info.words[0] = retiredAtContinuous;
        memcpy(&info.words[2], swap + kRequestSwapInfoA, 8);
        memcpy(&second, swap + kRequestSwapInfoB, 4);
        info.words[3] = second;
        if (held) {
            swapInfoWrite = (swapInfoWrite + 1) % 6;
            if (swapInfoWrite == swapInfoRead) swapInfoRead = (swapInfoRead + 1) % 6;
        } else {
            native_legacy_swap_info_dispatch(this, &info);
        }
        return kIOReturnSuccess;
    }
    IOReturn doSwapInfoNotify(void *request, const void *blob) override {
        uint8_t *r = static_cast<uint8_t *>(request);
        const SwapInfo *info = static_cast<const SwapInfo *>(blob);
        uint32_t mask;
        uint64_t last;
        memcpy(&mask, r + kNotifyMask, sizeof mask);
        memcpy(&last, r + kNotifyLastTime, sizeof last);
        io_user_reference_t args[12] = { mask, info->swapID };
        unsigned n = 2;
        for (unsigned w = 0; w < 5; ++w) {
            if (!(mask >> w & 1)) continue;
            const uint64_t value = w != 1 ? info->words[w] : last && info->words[0] >= last ? info->words[0] - last : 0;
            if (n + (mask >> 31 ? 2 : 1) > 12) break;
            if (mask >> 31) { args[n++] = static_cast<uint32_t>(value); args[n++] = value >> 32; }
            else args[n++] = value;
        }
        if (info->words[0]) memcpy(r + kNotifyLastTime, &info->words[0], 8);
        return extSendAsyncResult(reinterpret_cast<io_user_reference_t *>(r + kNotifyAsyncReference), kIOReturnSuccess, args, n, kIOUserNotifyOptionCanDrop);
    }
    IOReturn setNotifyTagMaskGated(uint32_t type, void *request, uint32_t mask) override {
        if (type != 3) return kIOReturnBadArgument;
        memcpy(static_cast<uint8_t *>(request) + kNotifyMask, &mask, sizeof mask);
        return kIOReturnSuccess;
    }
    bool finfoSupportIOSharedQueue() override { return false; }
    IOReturn supportedFrameInfo(uint32_t index, uint32_t *n, char *key, uint32_t *mask) override {
        static const char kKeys[3][24] = { "Presentation_time", "Presentation_delta", "Requested_presentation" };
        if (!n || !key || !mask) return kIOReturnBadArgument;
        *n = 3;
        *mask = 0;
        bzero(key, 64);
        if (index >= 3) return kIOReturnBadArgument;
        memcpy(key, kKeys[index], sizeof kKeys[index]);
        return kIOReturnSuccess;
    }
    IOReturn setFrameInfoNotificationState(void *request, bool enable) override {
        if (enable || !request) return kIOReturnSuccess;
        bzero(static_cast<uint8_t *>(request) + kNotifyMask, 4);
        bzero(static_cast<uint8_t *>(request) + kNotifyLastTime, 8);
        return kIOReturnSuccess;
    }
    IOReturn factoryPortal(void *, task_t) override { return kIOReturnUnsupported; }
    IOReturn executeFactoryConfigurations() override { return kIOReturnUnsupported; }
    IOReturn notifyCrcReady(uint32_t) override { return kIOReturnSuccess; }
    IOReturn setDigitalOutMode(uint32_t colorID, uint32_t timingID) override {   // on the client's thread, outside the gate
        return getWorkLoop()->runAction([](OSObject *me, void *color, void *timing, void *, void *) -> IOReturn {
            return static_cast<WujiExtDisplay *>(me)->setMode(*static_cast<uint32_t *>(color), *static_cast<uint32_t *>(timing));
        }, this, &colorID, &timingID);
    }
    // Block 0x41: the mode macOS has set, as the built-in display answers it (NativeLegacyDisplay.cpp). Without it QuartzCore goes back to its
    // default mode at every power-on.
    IOReturn getBlock(void *, uint32_t block, uint32_t offset, const uint64_t *, uint32_t, void *out, uint32_t bytes) override {
        const uint32_t timing = __atomic_load_n(&asked, __ATOMIC_ACQUIRE);
        if (block != 0x41 || !timing) return kIOReturnUnsupported;
        const uint32_t words[11] = { 0, kColorID, timing };
        if (offset || !out || bytes < sizeof words) return kIOReturnBadArgument;
        memcpy(out, words, sizeof words);
        return kIOReturnSuccess;
    }
    IOReturn setDisplayDevice(uint32_t) override { return kIOReturnSuccess; }
    uint64_t protectionBits() override { return 0; }                             // no protected surfaces; the family's 7 offers them
    IOReturn setGammaTable(void *) override { return kIOReturnSuccess; }
    IOReturn setColorRemapMode(uint32_t remap) override { colorRemap = remap; return kIOReturnSuccess; }
    IOReturn getColorRemapMode(uint32_t *remap) override {
        if (!remap) return kIOReturnBadArgument;
        *remap = colorRemap;
        return kIOReturnSuccess;
    }
    IOReturn swapSetColorMatrix(void *, uint32_t, uint32_t) override { return kIOReturnSuccess; }
    // Owned slot 479 override: tracks external display power transitions via applyStateRequest
    // in addition to IOService::setPowerState (adopted via baldur_ext_owned_slots).
    int applyStateRequest(OriginalLegacyStateRequest *request, bool poweredState) override {
        const int rc = native_legacy_parent_apply_state_request(this, request, poweredState);
        if (rc == 0 && request && !request->skipPowered) {
            baldur_ext_power_transition(request->powered != 0);
        }
        return rc;
    }
    // Unowned legacy slots: concrete guards so IOMobileFramebufferLegacy stays pure virtual;
    // native_baldur_ext_adopt() replaces every unowned slot with the live family entry at boot.
    void completeCurrentSwap() override { native_legacy_parent_complete_current_swap(this); }
    void create_default_fb_surface() override { native_legacy_parent_create_default_surface(this); }
    void clear_up_swap_queue_gated() override { native_legacy_parent_clear_swap_queue(this); }
#define BALDUR_EXT_LEAF(n) __attribute__((noreturn)) void opaque##n() override { panic("BALDUR ExtDisplay: unowned slot %u", (unsigned)(n)); }
    BALDUR_EXT_LEAVES(BALDUR_EXT_LEAF)
#undef BALDUR_EXT_LEAF
};
// Dynamic metaclass binding to the live prelinked IOMobileFramebufferLegacy (no static family symbols linked).
WujiExtDisplay::MetaClass WujiExtDisplay::gMetaClass;
const OSMetaClass * const WujiExtDisplay::metaClass = &WujiExtDisplay::gMetaClass;
const OSMetaClass * const WujiExtDisplay::superClass = &IOService::gMetaClass;
WujiExtDisplay::WujiExtDisplay(const OSMetaClass *meta) : IOMobileFramebufferLegacy(meta) {}
WujiExtDisplay::~WujiExtDisplay() {}
const OSMetaClass *WujiExtDisplay::getMetaClass() const { return &gMetaClass; }
extern "C" const OSMetaClass *native_baldur_legacy_parent(void);
WujiExtDisplay::MetaClass::MetaClass()
    : OSMetaClass("WujiExtDisplay", native_baldur_legacy_parent(), sizeof(WujiExtDisplay)) {}
OSDefineBasicStructors(WujiExtDisplay, IOMobileFramebufferLegacy)
OSDefineOperatorMethods(WujiExtDisplay)
// The original asks getDotPitch() and then reads the size: once more, if the mode has become another one in between.
IOReturn extDisplayArea(WujiExtDisplay *me, float *area) {
    for (;;) {
        const uint32_t sets = statNow().size.sets;
        const IOReturn error = native_legacy_parent_display_area(me, area);
        if (statNow().size.sets == sets) return error;
    }
}

namespace {
int extAsk(uint32_t to, const struct wuji_ext_monitor *monitor = nullptr, bool modeSwitch = false) {
    uint64_t deadline;
    clock_interval_to_deadline(kWaitMs, NSEC_PER_MSEC, &deadline);
    uint32_t ticket = 0;
    IOLockLock(gLock);
    int error = to && wuji_sleep_holds() ? EBUSY : !gExt ? ENXIO : to == EXT_REAL && gCtl.now == EXT_REAL ? EBUSY : ext_ask(&gCtl, to, &ticket);
    bool notifyPm = false;
    if (!error) {
        if (!to) {
            /* Real unplug overrides any pending mode-switch hint.
             * For mode-switch, arm gExtModeSwitching BEFORE syncExtPluggedLocked() clears gExtPlugged
             * so (gExtPlugged || gExtModeSwitching) never glitches to 0 during renegotiation. */
            if (!modeSwitch) {
                clearModeSwitchLocked();
            } else {
                uint64_t msDeadline = 0;
                clock_interval_to_deadline(kModeSwitchTimeoutMs, NSEC_PER_MSEC, &msDeadline);
                __atomic_store_n(&gExtModeSwitchDeadline, msDeadline, __ATOMIC_RELEASE);
                __atomic_store_n(&gExtModeSwitching, 1u, __ATOMIC_RELEASE);
                gUnplugModeSwitch = true;
            }
            syncExtPluggedLocked();
            notifyPm = true;
        } else {
            gUnplugModeSwitch = false;
        }
        if (monitor) {
            gMonitor.modes = monitor->modes;
            gMonitor.now = monitor->now;
            gMonitor.edidBytes = monitor->edid_bytes;
            memcpy(gMonitor.mode, monitor->mode, monitor->modes * sizeof *monitor->mode);
            memcpy(gMonitor.edid, monitor->edid, monitor->edid_bytes);
        }
        gExt->ring();
        for (bool late = false; (error = ext_result(&gCtl, to, ticket)) == EINPROGRESS; ) {
            if (late) { ext_leave(&gCtl, to); error = ETIMEDOUT; break; }
            late = IOLockSleepDeadline(gLock, &gCtl, deadline, THREAD_UNINT) == THREAD_TIMED_OUT;
        }
        if (error && !to && modeSwitch) {
            /* Mode-switch unplug failed/timed out: do not leave mode-switch eligibility latched. */
            clearModeSwitchLocked();
            syncExtPluggedLocked();
            notifyPm = true;
        }
    }
    IOLockUnlock(gLock);
    if (notifyPm) baldur_ext_plugged_notify();
    if (error) WUJI_LOG("wuji dp: %u: error %d\n", to, error);
    return error;
}

int extSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    static const char kFormat[] = "state=%s connection=%u received=%u copied=%u same=%u dropped=%u cut=%u missed=%u refused=%u overrun=%u lost=%u digest=%016llx buffers=%u gate_us=%u gate_over=%u lock=%s";
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;   // the kernel itself keeps others from writing only
    char text[384];
    if (req->newptr) {
        if (!req->newlen || req->newlen > 3) return EINVAL;   // a digit or two, with or without a NUL
        bzero(text, 4);
        const int error = SYSCTL_IN(req, text, req->newlen);
        if (error) return error;
        static const struct { char says[3]; uint32_t to; } asks[] = {{"0", EXT_OFF}, {"1", EXT_1080P}, {"2", EXT_1440P}, {"40", EXT_4K}, {"50", EXT_5K}};
        for (const auto &a : asks) if (!strcmp(text, a.says)) return extAsk(a.to);
        return EINVAL;
    }
    IOLockLock(gLock);
    const char *state = ext_state(&gCtl);
    const uint32_t why = gCtl.why;
    const Stat s = gStat;
    IOLockUnlock(gLock);
    snprintf(text, sizeof text, kFormat, state, s.connection, s.received, s.copied, s.same, s.dropped, s.cut, s.missed, s.refused, s.overrun, s.lost,
             static_cast<unsigned long long>(s.digest), s.buffers, s.gateUs, s.gateOver, why ? "WindowServer exited" : "none");
    return SYSCTL_OUT(req, text, strlen(text) + 1);
}
struct sysctl_oid gOid;
}  // namespace

void wuji_extdisp_windowserver_exit(void) {
    if (!gLock) return;                          // no wuji-dp; set long before the first process
    IOLockLock(gLock);
    const bool locked = gExt && ext_lock_out(&gCtl, EXT_WINDOWSERVER);
    const bool wasSwitching = (__atomic_load_n(&gExtModeSwitching, __ATOMIC_ACQUIRE) != 0u);
    clearModeSwitchLocked();
    syncExtPluggedLocked();
    if (locked) gExt->ring();
    IOLockUnlock(gLock);
    baldur_ext_plugged_notify();
    if (wasSwitching) baldur_on_extdisp_gone();
    if (locked) WUJI_LOG("wuji dp: WindowServer exited with the display plugged in: out, until the next boot\n");
}

int wuji_extdisp_plug(const struct wuji_ext_monitor *m) {
    if (!m->modes || m->modes > WUJI_EXT_MODES || m->now >= m->modes || (m->edid_bytes != 128 && m->edid_bytes != 256)) return EINVAL;
    return extAsk(EXT_REAL, m, false);
}
int wuji_extdisp_unplug(void) {
    IOLockLock(gLock);
    const bool ours = gCtl.now == EXT_REAL || gCtl.want == EXT_REAL || gCtl.plugging == EXT_REAL;
    const bool wasSwitching = !ours && (__atomic_load_n(&gExtModeSwitching, __ATOMIC_ACQUIRE) != 0u);
    if (!ours) {
        clearModeSwitchLocked();
        syncExtPluggedLocked();
    }
    IOLockUnlock(gLock);
    if (ours) return extAsk(EXT_OFF, nullptr, false);
    if (wasSwitching) {
        baldur_ext_plugged_notify();
        baldur_on_extdisp_gone();
    }
    return 0;
}
int wuji_extdisp_unplug_mode_switch(void) {
    IOLockLock(gLock);
    const bool ours = gCtl.now == EXT_REAL || gCtl.want == EXT_REAL || gCtl.plugging == EXT_REAL;
    IOLockUnlock(gLock);
    return ours ? extAsk(EXT_OFF, nullptr, true) : 0;
}
void wuji_extdisp_clear_mode_switch(void) {
    if (gLock) {
        IOLockLock(gLock);
        clearModeSwitchLocked();
        IOLockUnlock(gLock);
    } else {
        __atomic_store_n(&gExtModeSwitching, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gExtModeSwitchDeadline, 0u, __ATOMIC_RELEASE);
    }
}
void wuji_extdisp_abort_mode_switch(void) {
    wuji_extdisp_clear_mode_switch();
    baldur_ext_plugged_notify();
    baldur_on_extdisp_gone();
}
bool wuji_extdisp_mode_switching(void) {
    if (__atomic_load_n(&gExtModeSwitching, __ATOMIC_ACQUIRE) == 0u) return false;
    const uint64_t deadline = __atomic_load_n(&gExtModeSwitchDeadline, __ATOMIC_ACQUIRE);
    if (deadline != 0u && mach_absolute_time() >= deadline) {
        __atomic_store_n(&gExtModeSwitching, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gExtModeSwitchDeadline, 0u, __ATOMIC_RELEASE);
        return false;
    }
    return true;
}
bool wuji_extdisp_plugged(void) {
    return __atomic_load_n(&gExtPlugged, __ATOMIC_ACQUIRE) != 0u;
}
uint32_t wuji_extdisp_refused(void) { return statNow().inRow; }
void wuji_extdisp_repaint(void) {
    IOLockLock(gLock);
    gRepaint = true;
    if (gExt) gExt->ring();
    IOLockUnlock(gLock);
}

void wuji_extdisp_start(void) {
    uint32_t on = 3;
    PE_parse_boot_argn("wuji-dp", &on, sizeof on);
    if (gLock || (on != 2 && on != 3)) return;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (handle) wuji_extdisp_static_init();
    if (!handle || OSMetaClass::postModLoad(handle)) { WUJI_LOG("wuji dp: the class did not register\n"); return; }
    WujiExtDisplay *display = OSTypeAlloc(WujiExtDisplay);
    if (display) native_baldur_ext_adopt(display);
    IOService *nub = OSTypeAlloc(IOService), *parent = IOService::getResourceService();
    IORegistryEntry *tree = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
    OSData *type = OSData::withBytes("display-subsystem", sizeof "display-subsystem");
    IOLock *lock = IOLockAlloc();
    SInt32 score = 0;
    // Each step only after the one before; what failed is taken back below, the built-in display knows nothing of it.
    bool nubAttached = false, nubStarted = false, inTree = false, attached = false, started = false;
    const char *step = "memory";
    if (display && nub && parent && tree && type && lock && display->init() && nub->init()) {
        nub->setName("WujiExtFramebuffer");
        step = "identity";
        if (markExternal(nub) && markExternal(display) && nub->setProperty("device_type", type)) {
            step = "nub";
            nubAttached = nub->attach(parent);
            nubStarted = nubAttached && nub->start(parent);
            if (nubStarted) nub->setName("wuji-ext-display", gIODTPlane);
            inTree = nubStarted && nub->attachToParent(tree, gIODTPlane);
            if (inTree) step = "display";
            attached = inTree && display->probe(nub, &score) == display && display->attach(nub);
            gLock = lock;                        // the family asks for the size as it starts
            started = attached && display->start(nub);
        }
    }
    if (started) {
        gExt = display;                          // for good, as is the nub
        WUJI_LOG("wuji dp: second display is there, unplugged\n");
        thread_t thread;
        display->retain();
        if (kernel_thread_start(WujiExtDisplay::makeMonitor, display, &thread) == KERN_SUCCESS) {
            thread_deallocate(thread);
        } else {
            WUJI_LOG("wuji dp: no thread, the display goes without an IODisplay\n");
            gCtl.ready = 1;
            display->release();
        }
        gOid.oid_parent = &sysctl__kern_children;
        gOid.oid_number = OID_AUTO;
        gOid.oid_kind = CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2;
        gOid.oid_name = "wuji_extdisp";
        gOid.oid_handler = extSysctl;
        gOid.oid_fmt = "A";
        gOid.oid_descr = "";
        gOid.oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&gOid);
        wuji_dpout_start(on == 3);
    } else {
        WUJI_LOG("wuji dp: NO second display: %s\n", step);
        if (attached) display->detach(nub);
        if (inTree) nub->detachFromParent(tree, gIODTPlane);
        if (nubStarted) nub->stop(parent);
        if (nubAttached) nub->detach(parent);
        OSSafeReleaseNULL(display);
        OSSafeReleaseNULL(nub);
        gLock = nullptr;                         // as the machine starts nobody else has it yet
        if (lock) IOLockFree(lock);
    }
    OSSafeReleaseNULL(tree);
    OSSafeReleaseNULL(type);
}

// The machine's sleep (WujiSleep.cpp): a second display is plugged in, on its way in or out, or its last frames are not finished yet.
extern "C" bool wuji_ext_busy(void) {
    if (!gLock) return false;
    IOLockLock(gLock);
    const bool busy = gExt && (gCtl.now || gCtl.want || gCtl.plugging || gCtl.left || gCtl.writer != EXT_FREE);
    IOLockUnlock(gLock);
    return busy;
}
