// SPDX-License-Identifier: BSD-2-Clause-Patent
// macOS: the external display's output. WujiDpHw.h has the registers, WujiExtDisplay.cpp the display macOS sees, WujiPmicGlink.cpp the plug;
// here is who does what when.
//
// Boot-arg wuji-dp=2 makes kern.wuji_dpout (root) and nothing else: no thread, no mapping, no register before the first write. wuji-dp=3 is the same with
// a 6 written to it as it is made. With wuji-dp-low=1 as well the two pictures lie in memory of their own (kLow), or level 3 does not pass.
//   1   look at the AUX switch's pin                          2   two lanes: PHY up, the PLL locks at four rates, everything back
//   3   the two pictures' memory: whose it is, a few pages written and read back
//   4   reserve: once the computer's cable is out and a monitor is in, up to the controller's own test pattern for 5 s
//   5   reserve: the same, then colour bars from both pages, then macOS' desktop; again at every plug
//   24  reserve: once the cable is out, 2 with four lanes (it resets what USB 3 has in the PHY)
//   46  reserve: 3840 x 2160 at 60 Hz in two halves, one picture that stands still for 30 s, no desktop; then the pictures of 4 and 5 through one pipe
//   47  reserve: 46 with the stream compressed to 8 bits a pixel and with error correction, for a monitor that takes both; what both ends say of it after 5 and 30 s
//   56  reserve: the same with the most the monitor has beyond that, 5120 x 2880 at 60 Hz or 3840 x 2160 at 100, and the MDP clock raised for it meanwhile
//   30  read what the display controller's own clock runs at
//   31  raise it for 2 s to what 5120 x 2880 at 60 Hz takes, as 56 does, and back: without a monitor
//   32  with wuji-dp-low=1: 3, then the GPU writes a few words of both pages and copies one to the other, 4K and 5K, every pixel compared: without a monitor
//   33  after a 32: such copies at the pace of 4K at 60 and at 100 Hz, 5K at 60 and 4K at 160, 10 s each, and how long they took. It judges nothing
//   6   automatic, until 0: whatever is plugged in lights up at once with macOS' desktop, whatever is pulled goes
//   0   end what is under way, the normal way back
//   70 to 77   the desktop's modes in more than one pipe, as far as the picture memory goes: only 56 insists on wuji-dp-low=1. 1 of it: up to 4K at 60 Hz in two
//       halves; 2: what 56 is for; 4: 4K at more than 100 Hz, in four pipes and compressed, and the monitor begins with the most it can show; 70: none.
//       wuji-dp-big=0 to 7 is a 70 to 77 from the beginning; without it wuji-dp-low=1 has all of them, and else there are none
// 1 to 3, 30 and 31 answer when they are through. 4 needs 1 and 2, 5, 46, 47 and 56 need 3 too, and 46 and 47 an MDP clock that is fast enough as it is. A reading tells the state, the levels passed and the first
// error of what failed last.
//
// A reservation arms a reset (BR_GUARD_DPOUT) before it touches anything, and keeps it until the computer is back on the serial port: the cable is
// out meanwhile and nobody could help. If nobody comes, it ends before the hardware was touched, and the reset is taken back. If something did
// not stop, or 46, 47 or 56 has left a register other than it was (sealed), the reset is left to come: a minute from when the serial port has been open again for
// 3 s, else when the reservation's own time is over; or at the end of a level's own minute.
//
// Automatic has no reservation, and nobody who would take a reset back. Before the first light of a boot it goes through 1, 2 and 3 (and 24 with a plug of
// four lanes) by itself; if one does not pass, nothing is lit and it is off. A reset is armed only while the hardware is switched on or off, a minute at
// most each time, not while a picture is on, a monitor is awaited or USB has the port (shield). What did not stop is left alone, without a reset: the
// built-in screen goes on, and the external one is gone until the next boot. While nothing is plugged in the machine may sleep.
//
// A monitor begins with the mode it prefers. Another one that macOS wants is lit without an unplug: the display macOS sees has it already, and
// WindowServer answers every plug with the mode it has saved, so an unplug for that would never come to an end. If the other mode does not hold, or macOS does
// not come to rest between the two, there is one unplug: the display comes back with the mode that works as its only one. With 71 to 73 it has all the modes
// that the monitor and we can do (Out::every), and comes back without those that did not hold; first with the one that held before.
//
// What takes four pipes (Out::dense) is tried once each, and three of them for one plug: then it is as if there were no such modes. It counts as lit when the
// monitor says that it is in step and its decoder has no complaint (decodes). One that has held for 10 s has four tries like any other. It has no sound.
//
// What 56 is for, and that, takes a faster MDP clock, which the built-in display runs from too: wuji_mdp_clock() is asked before the stream begins, and told once it
// has ended (clocked, letClock).
//
// USB may use the same port at the same time, as host of what else is on a dock. Only while the PHY and the AUX switch are turned over is the port
// ours alone (wuji_port0_take).
//
// The monitor's sound is WujiDpAudio.c's, and the DSP's. Its registers are switched here, on a picture that is on (sound), and its permission to use the
// link's clock is given and taken here. Before that clock stops, the DSP has said that it is through with it, or it does not stop (hush).
//
// One thread owns the hardware (gOut.out). `flip` is for the few registers of the running scanout the display's workloop uses: they are only there
// while `scanning`. `lock` is for everything asked and told. Neither is held while the other is taken, nor while anything is waited for.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include "WujiLog.h"
#include "WujiIdle.h"
#include "BootResetCore.h"
#include "WujiAudio.h"
#include "WujiDp.h"
#include "WujiDpAudio.h"
#include "WujiDpHw.h"
#include "WujiExtDisplayCore.h"
#include "WujiMdpClock.h"
#include "WujiPmicGlink.h"
#include "WujiUsb.h"
#include "BaldurFsa4480.h"

SYSCTL_DECL(_kern);
extern "C" {
vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, uint32_t);
int boot_reset_guard(unsigned, uint32_t);                             // BootReset.c
uint32_t boot_reset_guard_left(unsigned);
uint32_t boot_log_ask(void);                                          // BaldurPmicGlue.cpp
int boot_log_landed(uint32_t);
boolean_t pmap_valid_page(ppnum_t);                                   // also memory adopted from below the span
uint64_t arm_vm_dp_low(uint64_t *);
bool wuji_dpu_ready(void);
bool baldur_dpu_is_active_iova(uint32_t);
int wuji_mdp_clock(enum wuji_mdp_user, uint32_t);
int wuji_gpu_blocks(const uint64_t [2], uint64_t, const char **);
int wuji_gpu_words(const uint64_t *, const uint32_t *, uint32_t);
int wuji_gpu_copy(uint32_t, uint32_t, uint32_t *);
void qsort(void *, size_t, size_t, int (*)(const void *, const void *));
void baldur_on_extdisp_gone(void) __attribute__((weak_import));
extern volatile uint32_t wuji_sleep_hold;
}

namespace {
using namespace wuji_dp;
enum : uint32_t {
    kPlugS = 300, kLevelsS = 60, kDeskS = 600, kBackS = 120,       // of a reservation: until the plug, for the levels, the desktop, the computer's return
    kSealedS = 60,                                                 // for the log to get out, then the reset
    kPortMs = 500,
    kSteadyMs = 300,                                               // a plug counts once it has been the same for so long
    kDropMs = 1500 + kSteadyMs,                                    // HPD away and steady again within that: macOS keeps its display
    kPatternMs = 5000, kBarsMs = 3000,
    kStillMs = 30000, kLookMs = 5000, kStillS = 120,               // of the picture in two halves; until 47's first look at it; and in place of the desktop's time, for it and what follows
    kWatchMs = 100, kStuckMs = 200, kLinkMs = 1000,
    kBig = 70,                                                     // of kern.wuji_dpout: this and Out::big
    kTries = 4, kTriesNew = 2,                                     // at the mode that has held, and at one that has not
    kLater = 3, kLaterMs = 3000,                                   // everything has failed: from the beginning again, so often, after so long, each mode once
    kHeldMs = 10000,                                               // a mode that was on for so long, with a picture, has held
    kDense = 3, kDenseMs = 600000, kShorts = 10,                   // of those in four pipes: tries for one plug; once on for so long its breaks count anew; looks in a row with an underrun
    kInRow = 30,                                                   // frames refused with none taken in between: macOS does not draw for the mode it has
    kSettleMs = 300,                                               // macOS wants another mode, and then maybe the first one again: the last word counts
    kChanges = 24, kChangesMs = 60000,                             // more of those in so long are nobody's hand
    kPlugs = 12,                                                   // macOS' display in and out, for one plug of the cable
    kIdleMs = 500, kSwitchS = 60, kAskMs = 5000, kAskMostMs = 60000,   // automatic: how often it looks; the reset; between two tries at PAN_EN
    kClockMs = 5000,                                               // for the built-in display to let the MDP clock be raised
    kAgains = 2, kAgainMs = 60000,                                 // it was not in time: the mode is tried again after that, so often for a plug. The survey after a boot is over by then
    kBusyAskMs = 1000, kBusyMs = 15000,                            // while the ports are being read: a few seconds
    kHushMs = 1000, kDeafMs = 5000,                                // the DSP does not let go of the link: into the log; only a restart may help
};
// TB323FU splash memory, 0xfc800000 to 0xff300000 (43 MiB): built-in 1904x3040x4 takes 0x1614800 -> reserve 0x1620000,
// leaving 0x14e0000 (~20.9 MiB) for default external scanout (sufficient for 1080p60 / fits-checked 24bpp modes on 2 lanes;
// 4K60 requires a larger reserved scanout buffer via wuji-dp-low=1 + wuji-dp-big + 4-lane or 2-lane DSC).
enum : uint32_t {kSplash = 0xfc800000, kHead = 0x1620000, kTail = kSplash + kHead, kTailBytes = 0xff300000 - kTail};
// wuji-dp-low=1: what the kernel keeps back for the pictures instead, a block for each, and nobody has a mapping of it but us.
enum : uint32_t {kLowBytes = 5120 * 2880 * 4};
const uint32_t kLow[2] = {0xe0000000, 0xe3840000};
enum : uint32_t {kWidest = 5120};               // of a line that is painted here
enum : uint32_t {L1 = 1, L2a = 2, L2b = 4, L3 = 8, L4 = 16, L5 = 32, L46 = 64, L56 = 128, L47 = 256};
// The picture in two halves: 64 pixels wider than one of them, which begins at its left edge, the other one 64 further on. So the red stripe is only seen at
// the far left of the monitor and the blue one at the far right, unless the halves are changed over, and all of it fits where the two pages are.
enum : uint32_t {kStillAside = 64};

const struct {uint32_t at, bytes;} kWindow[Wins] = {{0x00139000, 0x1000}, {0x00150000, 0x1000}, {0x00127000, 0x1000}, {0x01fd5000, 0x1000}, {0x09ba2000, 0x10000},
                                                    {0x088e8000, 0x4000}, {0x09ad2000, 0x4000}, {0x09800000, 0x190000}};
/* TB323FU AUX/SBU switch is FSA4480 @ 0x43 on TLMM GPIO 52/53 (BaldurFsa4480.c); never touch GPIO 66. */

// What the display controller was short of data for, and is counted with: the start, a picture that stands still (the bars, 46, 47, 56), the desktop.
enum Phase : uint8_t {Start, Still, Desktop};
struct Told {                                    // for the reader
    const char *state, *error;
    uint32_t detail[3], passed;
    uint32_t aux;                                // the pin's control word, its low ten bits
    uint8_t pins, lanes, negotiatedLanes, reversed;
    char maker[4], name[16];
    uint16_t product;
    uint32_t modes, pll, wrong;                  // pll: rates locked, two lanes in bits 0-3, four in 4-7
    uint32_t width, height, mhz, bytes, khz, streamLanes, tps, swing, pre;
    uint8_t slices, step, dsc, fec, tried;       // slices: 0, or it is compressed; then the monitor's 0x205, 0x20f and 0x280 as of the last look; tried: dense modes, since the plug
    uint32_t underruns, relights, plugs;       // underruns: the desktop's
    struct {uint32_t pages, wrong, unrestored;} picture[2];   // kLow: pages written, words that were not what had been written, or what had been there before
    uint32_t runs;                               // of level 3 with it, in this boot
    uint32_t mdp;                                // kHz: read by 30, and by 46 and 47 before it reserves, at each plug and after the 30 s; 0: not since the command, or it does not tell
    bool sounds;
    uint32_t sound[6];                           // read back: the engine, its status, the rate, the packets, the levels, the display controller's source
};
struct Flag {                                    // changed under the lock, read without it too
    bool is;
    operator bool() const { return __atomic_load_n(&is, __ATOMIC_ACQUIRE); }
    void operator=(bool to) { __atomic_store_n(&is, to, __ATOMIC_RELEASE); }
    Flag &operator=(const Flag &) = delete;
};
struct Block {uint32_t at, bytes; vm_offset_t to;};   // for pictures: the display controller's address, and ours
struct Dpout {
    IOLock *lock, *flip;
    // Under lock.
    bool threaded, answered;
    bool parked;                                 // a reservation is through but for the computer's return
    bool resting;                                // automatic, and nothing is plugged in that is to be lit
    Flag working, cancel, quiet, busy, sealed;
    uint32_t ask;
    uint64_t requestSeq, completedSeq;           // monotonic command generations for targeted cancel wait
    uint32_t want;                               // the mode macOS' display has, of those it has been told of
    uint64_t wanted, changed[kChanges];          // when it got it, and the ones before
    uint32_t changes;
    bool asked, restless;                        // the thread has not seen that yet; there were too many of them
    int result;
    Told told;
    // Under flip.
    bool scanning, flying, drawn;                // drawn: macOS has given this scanout a picture
    bool misfit;                                 // the last picture was of another size than the scanout; read without it
    unsigned page;                               // on show, or on its way
    uint64_t flown;
    uint32_t copyUs;                             // the longest copy of a picture to its page; read without it
    // The thread's.
    vm_offset_t window[Wins];
    uint32_t big, most;                          // Out's of every session; big: changed under the lock, while the thread rests; most: since the plug
    bool raised;                                 // the MDP clock is, or may be, held for us
    bool low, clean, allow4Lane;                 // the pictures are in kLow; nothing of it is in a cache any more; 4-lane opt-in
    Block block[2];                              // a page's each; in the tail, which has one mapping, the second one begins behind the present mode's first page
    Out out;
    uint32_t marks;
    bool reserved, always;                       // what this run is: a reservation has a time to end
    bool late;                                   // a log line has not come to the disk in time
    const char *doing;                           // for the log
    struct wuji_dp_link link;                    // active connection (may clamp lanes to 2 unless allow4Lane)
    uint8_t negotiatedLanes;                     // raw Type-C negotiated lane count prior to clamp
    uint64_t lost;                               // when it was first seen to be another; 0: it is not
    bool linked, turned;                         // turned: the AUX switch's pin is ours
    struct wuji_dp_link squeezed;                // with hpd: of this plug the monitor has been told to wait for a compressed stream, and not yet that it is over: plain()
    uint32_t underruns;                          // of this light, but for its start
    Phase phase;
    uint32_t early[Desktop];                     // underruns of Start and of Still since boot
    DpTimingMode mode[WUJI_EXT_MODES];
    struct ext_mode shown[WUJI_EXT_MODES];
    unsigned modes;
    struct ext_mode missed;                      // for want of the MDP clock, and only for now; `again`: when it is tried once more, or 0; the tries of this plug
    bool missedDense;
    uint64_t again;
    unsigned agains;
    uint32_t row[kWidest];
};
Dpout *gOut;                                     // set once, before the sysctl is there

uint64_t nowMs() {
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000;
}
template <typename F> void told(F change) { IOLockLock(gOut->lock); change(gOut->told); IOLockUnlock(gOut->lock); }
void state(const char *s) { told([s](Told &t) { t.state = s; }); }
// Waits, unless somebody wants something of the thread.
void rest(uint32_t ms) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
    IOLockLock(gOut->lock);
    if (!gOut->cancel && !gOut->quiet) (void)IOLockSleepDeadline(gOut->lock, &gOut->ask, deadline, THREAD_UNINT);
    IOLockUnlock(gOut->lock);
}
bool sameLink(const struct wuji_dp_link &a, const struct wuji_dp_link &b) {   // the interrupts count as generations too
    return a.hpd && b.hpd && a.pins == b.pins && a.orientation == b.orientation && a.generation - a.interrupts == b.generation - b.interrupts;
}
bool here() {                                    // the monitor begun with is still the one
    struct wuji_dp_link now;
    return !gOut->linked || (!wuji_dp_link(&now) && sameLink(now, gOut->link));
}
// It is not, and macOS is to know: at once when the cable is out or another way round; when only HPD went, a dock may have it back in a moment.
bool gone() {
    struct wuji_dp_link now;
    if (wuji_dp_link(&now) || now.connection != gOut->link.connection || now.pins != gOut->link.pins || now.orientation != gOut->link.orientation) return true;
    if (!gOut->lost) gOut->lost = nowMs();
    return nowMs() - gOut->lost >= kDropMs;
}
bool landed() {                                  // everything logged so far is on the disk
    const uint32_t ask = boot_log_ask();
    for (unsigned ms = 0; ms < 1200 && !boot_log_landed(ask); ms += 20) IOSleep(20);
    const bool there = boot_log_landed(ask);
    if (!there) gOut->late = true;
    return there;
}
uint32_t passed() {
    IOLockLock(gOut->lock);
    const uint32_t p = gOut->told.passed;
    IOLockUnlock(gOut->lock);
    return p;
}
// Automatic: a reset while the hardware is switched. A reservation and a level have their own.
int shield(bool on) {
    if (!gOut->always) return 0;
    const int error = boot_reset_guard(BR_GUARD_DPOUT, on ? kSwitchS : 0);
    if (error && !on) WUJI_LOG("wuji dp: out: the reset CANNOT be taken back: %d\n", error);
    return error;
}
}  // namespace

namespace wuji_dp {
void drained();
void clean(vm_offset_t at, uint32_t bytes);
#ifdef __arm64__
void drained() { __asm__ volatile("dsb sy" ::: "memory"); }
void clean(vm_offset_t at, uint32_t bytes) {     // out of every cache, whoever put it there; drained() waits for it
    uint64_t type;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(type));
    for (vm_offset_t a = at; a < at + bytes; a += 4u << (type >> 16 & 15)) __asm__ volatile("dc civac, %0" : : "r"(a) : "memory");
}
__attribute__((noinline)) uint32_t rd(Win w, uint32_t off) {   // plain loads and stores of a register: the hypervisor takes no other
    uint32_t v;
    __asm__ volatile("ldr %w0, [%1]\n\tdsb ld" : "=r"(v) : "r"(gOut->window[w] + off) : "memory");
    return v;
}
__attribute__((noinline)) void wr(Win w, uint32_t off, uint32_t v) {
    __asm__ volatile("" : "+r"(v));
    __asm__ volatile("dsb st\n\tstr %w0, [%1]\n\tdsb sy" : : "r"(v), "r"(gOut->window[w] + off) : "memory");
}
#endif
void pause(uint32_t us) { if (us >= 1000) IOSleep((us + 999) / 1000); else IODelay(us); }
bool stay(void) { return !gOut->cancel && !gOut->quiet && here(); }
bool mark(Mark m) {
    static const char *const next[Marks] = {"the PHY at 0x88e8000", "the DP controller at 0x9ad2000", "the link clock's source to the PLL", "INTF_0 at 0x998e000",
                                             "the link's sound at 0x9ad3200", "a faster MDP clock, with the built-in display on"};
    if (gOut->marks >> m & 1) return true;
    WUJI_LOG("wuji dp: out: next: %s, the first time in this run\n", next[m]);
    if (!landed()) return false;
    gOut->marks |= 1u << m;
    return stay();
}
void untrained(const Out &o, const char *stage) {
    const uint8_t *s = o.status + 2;             // DPCD 0x202 to 0x207
    WUJI_LOG("wuji dp: out: training, try %u: %u lanes at %u Mbit/s: no %s: status %02x %02x %02x %02x %02x %02x, swing %u, pre-emphasis %u, AUX %x\n", o.tries, o.lanes,
             kDpPllRates[o.rate].linkKhz / 100, stage, s[0], s[1], s[2], s[3], s[4], s[5], o.swing, o.pre, o.auxError);
}
}  // namespace wuji_dp

namespace {
// ---- the display's power ----
// Under our lock: the sleep sets its word first and asks wuji_dpout_busy() then, so one of the two sees the other.
bool machineSleeps() { return __atomic_load_n(&wuji_sleep_hold, __ATOMIC_SEQ_CST) != 0; }
// From here to letGo() the standby waits for us.
bool take() {
    IOLockLock(gOut->lock);
    const bool may = !gOut->quiet && !gOut->cancel && !gOut->sealed && !machineSleeps();
    if (may) gOut->busy = true;
    IOLockUnlock(gOut->lock);
    if (may && wuji_display_on()) return true;
    if (may) {
        IOLockLock(gOut->lock);
        gOut->busy = false;
        IOLockWakeup(gOut->lock, &gOut->busy, false);
        IOLockUnlock(gOut->lock);
    }
    return false;
}
void letGo(bool seal = false) {
    IOLockLock(gOut->lock);
    gOut->sealed = gOut->sealed || gOut->out.stuck || seal;
    gOut->busy = bool(gOut->sealed);             // for good: neither the screen nor the machine goes to sleep
    IOLockWakeup(gOut->lock, &gOut->busy, false);
    IOLockUnlock(gOut->lock);
}
int windows() {
    for (unsigned w = 0; w < Wins; ++w)
        if (!gOut->window[w] && !(gOut->window[w] = ml_io_map_unmappable(kWindow[w].at, kWindow[w].bytes, 7 /* VM_WIMG_IO */))) return ENOMEM;
    return 0;
}
void fresh() { bzero(&gOut->out, sizeof gOut->out); }

// ---- the pictures ----
// Aligned stores of 8 bytes: stage 2 may make this memory Device (WujiCarve.h). Three bytes a pixel: blue, green, red.
void paintRow(volatile uint64_t *to, const uint32_t *from, uint32_t width, uint32_t bytes) {
    if (bytes == 4) {
        for (uint32_t x = 0; x < width; x += 2) *to++ = from[x] | static_cast<uint64_t>(from[x + 1]) << 32;
        return;
    }
    for (uint32_t x = 0; x < width; x += 8, to += 3) {
        uint64_t p[8];
        for (unsigned i = 0; i < 8; ++i) p[i] = from[x + i] & 0xffffff;
        to[0] = p[0] | p[1] << 24 | p[2] << 48;
        to[1] = p[2] >> 16 | p[3] << 8 | p[4] << 32 | p[5] << 56;
        to[2] = p[5] >> 8 | p[6] << 16 | p[7] << 40;
    }
}
uint32_t room() { return gOut->low ? 2 * kLowBytes : kTailBytes; }   // for both pages
uint32_t pageAt(unsigned page) { return gOut->block[page].at; }
volatile uint64_t *pageRow(unsigned page, uint32_t y) {
    const Out &o = gOut->out;
    return reinterpret_cast<volatile uint64_t *>(gOut->block[page].to + static_cast<vm_offset_t>(y) * o.mode.hdisplay * o.bytes);
}
enum Picture {Black, Bars, BarsBack};            // eight bars over a grey ramp in a white frame; the other way round on the second page
void paint(unsigned page, Picture what) {
    static const uint32_t bars[8] = {0xffffffff, 0xffffff00, 0xff00ffff, 0xff00ff00, 0xffff00ff, 0xffff0000, 0xff0000ff, 0xff000000};
    const uint32_t w = gOut->out.mode.hdisplay, h = gOut->out.mode.vdisplay;
    uint32_t *row = gOut->row;
    if (w > kWidest) return;                     // light() has refused it
    for (uint32_t y = 0; y < h; ++y) {
        const bool top = y < h * 3 / 4;
        if (!y || y == 8 || y == h * 3 / 4 || y == h - 8) for (uint32_t x = 0; x < w; ++x) {
            const uint32_t from = what == BarsBack ? w - 1 - x : x, grey = from * 255 / (w - 1);
            row[x] = what == Black ? 0xff000000 : x < 8 || y < 8 || x >= w - 8 || y >= h - 8 ? 0xffffffff : top ? bars[from * 8 / w] : 0xff000000 | grey * 0x10101;
        }
        paintRow(pageRow(page, y), row, w, gOut->out.bytes);
    }
    drained();
}
void paintStill(uint32_t w, uint32_t h) {        // 8 bars, white lines above and below, a stripe at each side
    static const uint32_t bars[8] = {0xffffffff, 0xffffff00, 0xff00ffff, 0xff00ff00, 0xffff00ff, 0xff808080, 0xff404040, 0xff000000};
    uint32_t *row = gOut->row;
    for (uint32_t y = 0; y < h; ++y) {
        if (!y || y == 8 || y == h - 8) for (uint32_t x = 0; x < w; ++x)
            row[x] = x < kStillAside ? 0xffff0000 : x >= w - kStillAside ? 0xff0000ff : y < 8 || y >= h - 8 ? 0xffffffff : bars[(x - kStillAside) * 8 / (w - 2 * kStillAside)];
        paintRow(reinterpret_cast<volatile uint64_t *>(gOut->block[0].to + static_cast<vm_offset_t>(y) * w * 4), row, w, 4);
    }
    drained();
}
// Level 3 in kLow. All six pages are kept, then written, before one is read again: two addresses that come out at one place show, whichever they are.
int blocks() {
    for (Block &b : gOut->block) if (!b.to && !(b.to = ml_io_map_unmappable(b.at, b.bytes, 6 /* VM_WIMG_WCOMB */))) return ENOMEM;
    if (!gOut->clean) {                          // the firmware has used it through its caches: what they still hold would come over a picture later
        for (const Block &b : gOut->block) clean(b.to, b.bytes);
        drained();
        gOut->clean = true;
    }
    static constexpr uint32_t words = 512, page[] = {0, kLowBytes / 2, kLowBytes - words * 8}, pages = sizeof page / sizeof *page;
    uint64_t *const kept = static_cast<uint64_t *>(IOMallocData(2 * pages * words * 8));
    if (!kept) return ENOMEM;
    decltype(Told::picture) is = {{pages, 0, 0}, {pages, 0, 0}};
    auto each = [kept, &is](auto what) {
        for (uint32_t i = 0; i < 2 * pages * words; ++i) {
            const Block &b = gOut->block[i / (pages * words)];
            const uint32_t off = page[i / words % pages] + i % words * 8;
            what(*reinterpret_cast<volatile uint64_t *>(b.to + off), kept[i], (b.at + off) * 0x9e3779b97f4a7c15ull, is[i / (pages * words)]);
        }
        drained();
    };
    each([](volatile uint64_t &m, uint64_t &was, uint64_t, auto &) { was = m; });
    each([](volatile uint64_t &m, uint64_t, uint64_t mark, auto &) { m = mark; });
    each([](volatile uint64_t &m, uint64_t, uint64_t mark, auto &t) { t.wrong += m != mark; });
    each([](volatile uint64_t &m, uint64_t was, uint64_t, auto &) { m = was; });
    each([](volatile uint64_t &m, uint64_t was, uint64_t, auto &t) { t.unrestored += m != was; });
    IOFreeData(kept, 2 * pages * words * 8);
    told([&is](Told &t) { memcpy(t.picture, is, sizeof is); });
    if (!is[0].wrong && !is[1].wrong && !is[0].unrestored && !is[1].unrestored) return 0;
    WUJI_LOG("wuji dp: out: picture memory: %u and %u words of three pages each read back wrong, %u and %u are not as they were\n", is[0].wrong, is[1].wrong, is[0].unrestored, is[1].unrestored);
    return EIO;
}
// Level 3. Whether the memory behind the built-in display's picture is nobody's, as the device tree says, or kLow, as the kernel does, then a few pages of it
// written.
int memory() {
    PE_Video video = {};
    if (PE_current_console(&video)) return ENXIO;
    uint64_t given = 0;
    if (gOut->low && (arm_vm_dp_low(&given) != kLow[0] || given != room())) {
        WUJI_LOG("wuji dp: out: picture memory: the kernel has kept none back, and with wuji-dp-low=1 no other is taken\n");
        return ENODEV;
    }
    const uint64_t at = video.v_baseAddr, bytes = static_cast<uint64_t>(video.v_rowBytes) * video.v_height;
    unsigned managed = 0;
    for (unsigned i = 0; i <= gOut->low; ++i) for (uint64_t a = gOut->block[i].at, end = a + gOut->block[i].bytes; a < end; a += PAGE_SIZE) managed += pmap_valid_page(static_cast<ppnum_t>(a >> PAGE_SHIFT)) != 0;
    const bool tables = wuji_dpu_ready();
    uint32_t outside = 0;                        // VIG_0 and 1, both rectangles, what they are told to fetch and what they do
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        outside = 0;
        for (unsigned i = 0; i < 8; ++i) {
            const uint32_t fetched = rd(Mdss, Out::Vig0 + (i & 1) * 0x9000 + 0x1000 + (i >> 1 & 1) * 0x2000 + (i >> 2 ? 0x64 : 0x4c));
            const bool inDpuIova = tables && baldur_dpu_is_active_iova(fetched);
            outside += fetched && !inDpuIova && (fetched < kSplash || fetched >= kTail);
        }
        if (!outside || !tables) break;
        IOSleep(20);                             // allow one frame boundary if a desktop flip was mid-transition
    }
    WUJI_LOG("wuji dp: out: picture memory %#x, %u bytes%s the built-in display's (%#llx, %#llx bytes): %u pages xnu's, %u fetches elsewhere, SMMU %s\n", gOut->block[0].at, gOut->block[0].bytes,
             gOut->low ? ", and as many at 0xe3840000, apart from" : ", behind", static_cast<unsigned long long>(at), static_cast<unsigned long long>(bytes), managed, outside, tables ? "with our tables" : "as the boot loader left it");
    if (at != kSplash || bytes > kHead || managed || outside) return EPERM;
    if (!landed()) return EIO;
    if (gOut->low) return blocks();
    vm_offset_t &tail = gOut->block[0].to;
    if (!tail && !(tail = ml_io_map_unmappable(kTail, kTailBytes, 6 /* VM_WIMG_WCOMB */))) return ENOMEM;
    const uint32_t words = 512;
    uint64_t *kept = static_cast<uint64_t *>(IOMallocData(words * 8));
    if (!kept) return ENOMEM;
    unsigned wrong = 0;
    for (uint32_t off = 0; off < kTailBytes; off += kTailBytes / 2 - 4096 / 2) {
        volatile uint64_t *p = reinterpret_cast<volatile uint64_t *>(tail + off);
        for (uint32_t i = 0; i < words; ++i) kept[i] = p[i];
        for (uint32_t i = 0; i < words; ++i) p[i] = (kTail + off + i) * 0x9e3779b97f4a7c15ull;
        drained();
        for (uint32_t i = 0; i < words; ++i) wrong += p[i] != (kTail + off + i) * 0x9e3779b97f4a7c15ull;
        for (uint32_t i = 0; i < words; ++i) p[i] = kept[i];
        drained();
        for (uint32_t i = 0; i < words; ++i) wrong += p[i] != kept[i];
    }
    IOFreeData(kept, words * 8);
    if (wrong) WUJI_LOG("wuji dp: out: picture memory: %u words of three pages read back wrong\n", wrong);
    return wrong ? EIO : 0;
}

// ---- the scanout, for the display's workloop ----
bool flippedLocked() {
    if (gOut->flying && gOut->out.flipped()) gOut->flying = false;
    return !gOut->flying;
}
// Whoever fills the page that is not on show, pageAt(!gOut->page), without wuji_dpout_show() (the GPU, one day) ends here too: once it is all written, not before.
void showLocked(unsigned page) {
    gOut->out.flip(pageAt(page));
    gOut->page = page;
    gOut->flying = true;
    gOut->flown = nowMs();
}
void scan(bool on) {
    IOLockLock(gOut->flip);
    gOut->scanning = on;
    gOut->drawn = false;
    __atomic_store_n(&gOut->misfit, false, __ATOMIC_RELAXED);
    IOLockUnlock(gOut->flip);
}
uint32_t aux(uint32_t *level = nullptr) {        // TB323FU FSA4480 SBU/AUX switch @ i2c5 0x43
    const uint32_t is = baldur_fsa4480_status();
    if (level) *level = (is >> 8) & 0xffu;
    told([is](Told &t) { t.aux = is; });
    return is;
}

// ---- the sound ----
// Every round while the picture is on: the controller's half goes on when it is asked for, then the DSP may; and the other way round, also for another
// source. What fails here is the sound's only. false: something could not be taken back.
bool sound() {
    Out &o = gOut->out;
    const bool select = wuji_dpaudio_select(), asked = wuji_dpaudio_asked() && (!o.sounds || o.selects == select);
    if (asked && !o.sounds) {
        o.why = nullptr;
        const bool on = shield(true) ? o.fail("no reset can be armed") : o.soundOn(select);
        uint32_t is[6] = {};
        if (on) {                                // under the reset too: nobody has read the status here before
            is[0] = rd(Dp, kDpOffLink + kLinkAudioCfg);
            is[1] = rd(Dp, kDpOffLink + kLinkAudioStatus);
            is[2] = rd(Dp, kDpOffLink + kLinkAudioAcr);
            is[3] = rd(Dp, kDpOffLink + kLinkAudioSdp);
            is[4] = rd(Dp, kDpOffLink + kLinkMainlinkLevels);
            is[5] = select ? rd(Mdss, kMdssAudioSelect) : ~0u;
        }
        (void)shield(false);
        if (on) {
            WUJI_LOG("wuji dp: out: sound on: %u lanes at %u Mbit/s: engine %x status %x rate %x packets %x levels %x source %x\n", o.lanes, kDpPllRates[o.rate].linkKhz / 100,
                     is[0], is[1], is[2], is[3], is[4], is[5]);
            told([&](Told &t) { t.sounds = true; memcpy(t.sound, is, sizeof t.sound); });
        } else {
            if (stay()) {                        // else gone or dark meanwhile: no verdict
                WUJI_LOG("wuji dp: out: no sound: %s (%x %x %x)\n", o.why, o.detail[0], o.detail[1], o.detail[2]);
                wuji_dpaudio_failed();
            }
            if (!o.stuck) o.why = nullptr;       // the picture has no error
        }
    }
    if (asked && o.sounds) {
        wuji_dpaudio_grant();
    } else if (o.sounds) {
        wuji_dpaudio_revoke();
        if (wuji_dpaudio_released()) {
            (void)shield(true);
            o.soundOff();
            (void)shield(false);
            told([](Told &t) { t.sounds = false; });
            WUJI_LOG("wuji dp: out: sound off\n");
        }
    }
    return !o.stuck;
}
// Where the way down waits for others, without a lock and with no reset armed. offers: the session's, when macOS keeps its display for what comes next; once the
// monitor is gone nothing does, so it goes now, and is 0. The sound device does not wait for that.
void tell(unsigned *offers, bool &absent) {
    if (!offers || !*offers || (!gOut->cancel && here())) return;
    if (!absent) wuji_dpaudio_absent();
    absent = true;
    if (gOut->cancel || gone()) { (void)wuji_extdisp_unplug(); *offers = 0; }
}
// How long to wait before the next look at the monitor, while macOS has its display: not beyond the moment in which it is to know. Never 0, which would ask
// for the port without a sleep.
uint32_t untilNext() {
    if (!gOut->lost) return kWatchMs;
    const uint64_t now = nowMs(), over = gOut->lost + kDropMs;
    return now >= over ? 1 : over - now < kWatchMs ? static_cast<uint32_t>(over - now) : kWatchMs;
}
// The way down begins here. The DSP's port reads registers behind this link's clock, and nothing can restart the DSP: however long it takes, the clock stays
// until the DSP has let go. Meanwhile we are `busy`, so the built-in screen stays on, and the desktop with it. No lock is held, and automatic has no reset
// armed.
void hush(unsigned *offers) {
    Out &o = gOut->out;
    if (!o.sounds) return;
    wuji_dpaudio_revoke();
    unsigned said = 0;
    bool absent = false;
    for (const uint64_t from = nowMs(); !wuji_dpaudio_released(); IOSleep(5)) {
        const uint64_t ms = nowMs() - from;
        if (!said && ms >= kHushMs) {
            WUJI_LOG("wuji dp: out: the DSP has not let go of the link after %u ms: its clock stays on\n", kHushMs);
            ++said;
        } else if (said == 1 && ms >= kDeafMs) {
            state("STUCK: the sound does not end, the link stays on: restart the tablet");
            ++said;
        }
        tell(offers, absent);
    }
    if (said) WUJI_LOG("wuji dp: out: the DSP has let go of the link\n");
    (void)shield(true);
    o.soundOff();
    told([](Told &t) { t.sounds = false; });
}

// ---- the levels ----
// The MDP clock is only the built-in display's again. It comes down later, once wuji_dpout_busy() is over.
void letClock() {
    if (gOut->raised) (void)wuji_mdp_clock(MdpExternal, 0);
    gOut->raised = false;
}
// Reading an underrun clears it, so it is counted here before anything else is made of it.
void count(bool under) {
    if (!under) return;
    const Phase p = gOut->phase;
    if (p != Start && ++gOut->underruns <= 3) WUJI_LOG("wuji dp: out: underrun %u\n", gOut->underruns);
    if (p == Desktop) told([](Told &t) { ++t.underruns; });
    else __atomic_fetch_add(&gOut->early[p], 1, __ATOMIC_RELAXED);   // the lock is not taken more often than before
}
bool underrun() {
    const bool under = gOut->out.underrun();
    count(under);
    return under;
}
// 47 tells the monitor that the stream comes compressed and corrected, and it goes on waiting for that until it hears otherwise: what comes next would stay
// black. Told once that stream has stopped, and else before the next one of the same plug. Not through Out::aux(), which does nothing any more once the output is
// to go off: so the plug is looked at before each word. false: it has not said yes to it, which is remembered. Three times four words at most, of 50 ms: 0.6 s.
bool plain() {
    if (!gOut->squeezed.hpd || !gOut->turned) return true;
    Out &o = gOut->out;
    uint8_t no = 0, is[2] = {0xff, 0xff};
    const auto word = [&o](bool read, uint32_t at, uint8_t *byte) {
        struct wuji_dp_link now;
        if (wuji_dp_link(&now) || now.connection != gOut->squeezed.connection) gOut->squeezed.hpd = false;   // that plug is out, and this is no word for another monitor
        return gOut->squeezed.hpd && now.hpd && o.controller && !o.auxOnce(true, read, false, at, byte, 1);
    };
    for (unsigned i = 0; i < 3 && gOut->squeezed.hpd; ++i, pause(2000)) {
        (void)word(false, 0x00160, &no);         // one that takes neither has never waited: what counts is what it has then
        (void)word(false, 0x00120, &no);
        if (word(true, 0x00160, is) && word(true, 0x00120, is + 1) && !(is[0] & 1) && !is[1]) gOut->squeezed.hpd = false;
    }
    if (!gOut->squeezed.hpd) return true;
    WUJI_LOG("wuji dp: out: the monitor still waits for a compressed stream (%02x %02x): it is told again before the next one\n", is[0], is[1]);
    return o.fail("the monitor still waits for a compressed stream", is[0], is[1]);
}
// The hardware back as it was. false: not all of it is. strict: then that seals too, before anybody hears that the screen may go off.
bool down(unsigned *offers = nullptr, bool strict = false) {
    Out &o = gOut->out;
    hush(offers);
    (void)shield(true);                          // without one it goes off all the same
    if (o.twin && o.pipe && !o.stuck && o.readable()) (void)underrun();   // since the last look. With one pipe nothing more is read than ever
    o.quietOff();
    if (!o.stuck) letClock();
    const bool heard = o.stuck || plain();
    if ((o.stages || gOut->turned) && !o.stuck) {
        if (wuji_port0_take(0)) {                // USB has it, for however long
            (void)shield(false);
            bool absent = false, said = false;
            const uint64_t from = nowMs();
            do {
                tell(offers, absent);
                if (!said && nowMs() - from >= kPortMs) {
                    WUJI_LOG("wuji dp: out: the PHY goes back once USB is through with the port\n");
                    said = true;
                }
            } while (wuji_port0_take(offers && *offers ? untilNext() : kWatchMs));
        }
        (void)shield(true);
        o.phyOff();
        if (gOut->turned) { (void)baldur_fsa4480_set_sbu(false, false); (void)aux(); }
        gOut->turned = false;
        wuji_port0_give();
    }
    if (o.stuck) WUJI_LOG("wuji dp: out: NOT ALL STOPPED, nothing is touched any more in this boot: %s (%x %x %x), INTF_0 has %ssaid that it runs\n", o.why, o.detail[0], o.detail[1], o.detail[2],
                          o.statusBit ? "" : "never ");
    if (o.wrong) WUJI_LOG("wuji dp: out: %u registers are not as they were, the first: window %u + %#x is %08x, was %08x%s\n", o.wrong, o.wrongAt >> 24, o.wrongAt & 0xffffff, o.wrongIs, o.wrongWas,
                          strict ? ": sealed, nothing is touched any more in this boot" : "");
    told([&](Told &t) { t.wrong += o.wrong; });
    letGo(strict && o.wrong);
    (void)shield(false);
    return !o.stuck && !o.wrong && heard;
}
void failed(const char *level) {
    const Out &o = gOut->out;
    const char *why = o.why ? o.why : "not all as it was";
    WUJI_LOG("wuji dp: out: level %s: FAILED: %s (%x %x %x)\n", level, why, o.detail[0], o.detail[1], o.detail[2]);
    told([&](Told &t) { t.error = why; memcpy(t.detail, o.detail, sizeof t.detail); });
}
// The port, then the display's power, then the reset. What is in the way, or nothing.
const char *enter() {
    static const char dark[] = "dark, as the built-in screen";
    if (gOut->quiet) return dark;                // without the port: this is asked ten times a second, all night
    for (const uint64_t until = nowMs() + kPortMs; wuji_port0_take(kWatchMs); ) if (!stay() || nowMs() >= until) return "USB is switching the port over";
    const bool on = take();
    if (on && !shield(true)) return nullptr;
    if (on) letGo();
    wuji_port0_give();
    return on ? "no reset can be armed" : dark;
}
// With the port: four lanes reset the PHY's part that USB 3 shares.
bool phy(bool four, bool reversed) {
    if (four && !gOut->allow4Lane) {
        return gOut->out.fail("4-lane DP refused until USB3 SS quiesce (set wuji-dp-4lane=1 to opt in)");
    }
    if (four) wuji_usb_pipe_utmi();
    return gOut->out.phyOn(four, reversed);
}
int lanes(bool four, bool reversed) {
    fresh();
    if (const int error = windows()) return error;
    if (enter()) return EAGAIN;
    Out &o = gOut->out;
    const uint8_t n = four ? 4 : 2;
    bool good = phy(four, reversed);
    wuji_port0_give();
    good = good && o.controllerOn() && o.begin();
    for (int rate = 0; good && rate < 4; ++rate) {
        if (rate) o.pllOff();
        good = o.pllOn(rate, n) && o.linkClocksOn();
        if (good) {
            WUJI_LOG("wuji dp: out: %u lanes at %u Mbit/s: PLL locked, link clock runs from it\n", n, kDpPllRates[rate].linkKhz / 100);
            told([=](Told &t) { t.pll |= 1u << rate << (four ? 4 : 0); });
            o.undo(2);
            o.linkClocks = false;
            good = !o.stuck;
        }
    }
    const char *level = four ? "2b" : "2a";
    const uint32_t bit = four ? L2b : L2a;
    const bool dark = !good && gOut->quiet, undone = down();
    if (dark && undone) return EAGAIN;           // the screen went off: no verdict
    good = good && undone;
    told([=](Told &t) { t.passed = good ? t.passed | bit : t.passed & ~bit; });
    if (!good) failed(level);
    else WUJI_LOG("wuji dp: out: level %s: good, all registers as they were\n", level);
    return good ? 0 : EIO;
}
int side() {
    WUJI_LOG("wuji dp: out: next: FSA4480 SBU/AUX switch on i2c5 (0x43)\n");
    if (!landed()) return EIO;
    uint8_t id = 0, en = 0, sel = 0;
    const int rc = baldur_fsa4480_probe(&id, &en, &sel);
    (void)aux();
    const bool good = (rc == 0);
    WUJI_LOG("wuji dp: out: level 1: %s: FSA4480 rc=%d id=%02x en=%02x sel=%02x\n",
             good ? "good" : "FAILED", rc, id, en, sel);
    told([=](Told &t) { t.passed = good ? t.passed | L1 : t.passed & ~L1; });
    return good ? 0 : EIO;
}
int picture() {
    if (gOut->low) told([](Told &t) { t.passed &= ~L3; bzero(t.picture, sizeof t.picture); ++t.runs; });
    fresh();
    if (const int error = windows()) return error;
    if (!take()) return EAGAIN;
    const int error = gOut->out.displayOn() ? memory() : EAGAIN;
    letGo();
    told([error](Told &t) { if (error) t.passed &= ~L3; else t.passed |= L3; });
    if (error) WUJI_LOG("wuji dp: out: level 3: FAILED: error %d\n", error);
    else WUJI_LOG("wuji dp: out: level 3: good\n");
    return error;
}
// 30. The display controller's own clock. Nothing is written.
int mdp() {
    fresh();
    if (const int error = windows()) return error;
    WUJI_LOG("wuji dp: out: next: the display's clock controller at 0x9ba2000, and its PLL\n");
    if (!landed()) return EIO;
    if (!take()) return EAGAIN;
    Out::MdpClock c = {};
    const bool good = gOut->out.mdpClock(c);
    letGo();
    WUJI_LOG("wuji dp: out: MDP clock: %u kHz: command %x, configuration %x, PLL mode %x, operation %x, L %u, alpha %x, outputs %x\n", c.khz, c.cmd, c.cfg, c.mode, c.opmode, c.l,
             c.alpha, c.user);
    told([&](Told &t) { t.mdp = good ? c.khz : 0; });
    if (!good) failed("30");
    return good ? 0 : EIO;
}

// ---- a monitor ----
enum End {Failed, Lost, Refused, Gone, Dropped, Cancelled, Dark, Mode, Restless, TakenOut, TimeUp, Shown};
End whyNot() { return gOut->cancel ? Cancelled : gOut->quiet ? Dark : here() ? Failed : gone() ? Gone : Dropped; }
// The rest of a reservation is the computer's, to come back.
bool timeUp() { return gOut->reserved && boot_reset_guard_left(BR_GUARD_DPOUT) < kBackS; }

// Holds a picture for so long and looks after the link meanwhile.
bool hold(uint32_t ms) {
    for (const uint64_t until = nowMs() + ms; nowMs() < until; ) {
        rest(500);
        if (!stay() || !gOut->out.linkGood()) return false;
    }
    return true;
}
void readMonitor() {
    Out &o = gOut->out;
    const uint8_t bw = kDpPllRates[o.fastest()].bwCode, n = o.mostLanes();
    gOut->modes = o.big ? o.every(gOut->mode, WUJI_EXT_MODES, bw, n, room()) : o.modes(gOut->mode, bw, n, room());
    for (unsigned i = 0; i < gOut->modes; ++i) {
        const DpTimingMode &m = gOut->mode[i];
        struct ext_mode &e = gOut->shown[i];
        e.w = m.hdisplay; e.hfront = m.hfp; e.hsync = m.hsync; e.hback = m.hbp;
        e.h = m.vdisplay; e.vfront = m.vfp; e.vsync = m.vsync; e.vback = m.vbp;
        e.clock = m.pclkKhz * 1000;
        e.cmw = o.edidRaw[21] ? o.edidRaw[21] : 60;    // a projector says 0
        e.cmh = o.edidRaw[22] ? o.edidRaw[22] : 34;
        e.product = o.edid.productCode;
        strlcpy(e.name, o.edid.name[0] ? o.edid.name : "Display", sizeof e.name);
    }
    WUJI_LOG("wuji dp: out: monitor %s %04x '%s', DPCD %x.%x, %u lanes of %u at most %u Mbit/s, %u modes of %u usable\n", o.edid.mfg, o.edid.productCode, o.edid.name, o.dpcd.rev >> 4, o.dpcd.rev & 15,
             o.mostLanes(), o.dpcd.maxLanes, kDpPllRates[o.fastest()].linkKhz / 100, gOut->modes, o.edid.modeCount);
    for (uint32_t i = 0; i < o.edid.modeCount; ++i) {   // for whoever works out what comes next, with nothing in it that tells whose monitor it is
        const DpTimingMode &m = o.edid.modes[i];
        if (m.hdisplay >= 3840 && m.vrefreshMhz >= 59000)
            WUJI_LOG("wuji dp: out: it has %ux%u@%u.%03u, in all %ux%u, front/sync/back %u/%u/%u and %u/%u/%u, %u kHz, from block %u\n", m.hdisplay, m.vdisplay, m.vrefreshMhz / 1000,
                     m.vrefreshMhz % 1000, Out::htotal(m), Out::vtotal(m), m.hfp, m.hsync, m.hbp, m.vfp, m.vsync, m.vbp, m.pclkKhz, m.block);
    }
    for (unsigned i = 0; i < o.edid.strangers; ++i) WUJI_LOG("wuji dp: out: block %u, type %02x: not known here%s\n", o.edid.stranger[i] >> 8, o.edid.stranger[i] & 0xff, (o.edid.stranger[i] & 0xff) == 0xff ? ", not read" : "");
    if (o.big & 4) {
        char raw[33];
        for (unsigned i = 0; i < 16; ++i) scnprintf(raw + 2 * i, 3, "%02x", o.takes[i]);
        WUJI_LOG("wuji dp: out: compression, DPCD 60: %s, correction, 90: %02x%02x\n", raw, o.corrects[0], o.corrects[1]);
    }
    WUJI_LOG("wuji dp: out: MST %02x (ff: not read), downstream port %02x, count %02x, screens %02x\n", o.mstCap, o.dpcdRaw[5], o.dpcdRaw[7], o.status[0]);
    told([&](Told &t) {
        memcpy(t.maker, o.edid.mfg, sizeof t.maker);
        memcpy(t.name, o.edid.name, sizeof t.name);
        t.product = o.edid.productCode;
        t.modes = gOut->modes;
    });
}
bool same(const struct ext_mode &a, const struct ext_mode &b) {   // the timing and the size, of the same product
    return !memcmp(&a, &b, offsetof(struct ext_mode, sync)) && a.product == b.product;
}
unsigned find(const struct ext_mode &m, const struct ext_mode *list = gOut->shown, unsigned n = gOut->modes) {   // the monitor's as it was read last; n: not there
    unsigned i = 0;
    while (i < n && !same(list[i], m)) ++i;
    return i;
}
__attribute__((minsize)) bool isDense(const struct ext_mode &m) {
    const unsigned at = find(m);
    return at < gOut->modes && Out::dense(gOut->mode[at]);
}
// What macOS has been told of, all of it, by the numbers it has for them. A number that is none is the last one.
struct Offer {
    struct ext_mode mode[WUJI_EXT_MODES];
    const struct ext_mode &operator[](unsigned want) const { return mode[want < WUJI_EXT_MODES ? want : WUJI_EXT_MODES - 1]; }
    bool is(const struct ext_mode *list, unsigned n) const {
        for (unsigned i = 0; i < n; ++i) if (!same(list[i], (*this)[i])) return false;
        return true;
    }
    void set(const struct ext_mode *list, unsigned n) { for (unsigned i = 0; n && i < WUJI_EXT_MODES; ++i) mode[i] = list[i < n ? i : n - 1]; }
};
// Another of the monitor's modes than those `given` up: the one that was good before, else the best one. w 0: it has none.
struct ext_mode other(const struct ext_mode &good, const struct ext_mode *given, unsigned gave) {
    unsigned best = gOut->modes;
    for (unsigned i = 0; i < gOut->modes; ++i) {
        if (find(gOut->shown[i], given, gave) < gave) continue;
        if (same(gOut->shown[i], good)) return good;
        if (best == gOut->modes || gOut->out.score(gOut->mode[i]) > gOut->out.score(gOut->mode[best])) best = i;
    }
    if (best == gOut->modes) return {};
    return gOut->shown[best];
}
struct ext_mode other(const struct ext_mode &m) {   // without Out::big, where there are two at most: the one that is not that; w 0: it has none
    for (unsigned i = 0; i < gOut->modes; ++i) if (!same(gOut->shown[i], m)) return gOut->shown[i];
    return {};
}
// The PHY and the AUX switch turned to the monitor, with the port.
bool lead() {
    const struct wuji_dp_link &l = gOut->link;
    if (!phy(l.lanes == 4, l.orientation)) return false;
    gOut->turned = true;
    const int rc = baldur_fsa4480_set_sbu(true, l.orientation != 0);
    const uint32_t is = aux();
    return (rc == 0) || gOut->out.fail("FSA4480 SBU switch failed", (uint32_t)rc, is);
}
// One mixer or two halves take an MDP clock that is fast enough: 337000 kHz as it is, for more it is raised, and held until letClock(). A single mixer
// that fits in 337000 (1440p at 75 Hz asks 319462) keeps the boot loader's rate and is not read here; 1440p above that or 1080p at 144 Hz is checked and
// raised as two halves are. false: until the next plug the monitor does not have such a mode, or only not now, if the built-in display does not get
// through with the clock; or it is gone or dark (stay).
bool clocked(const DpTimingMode &m) {
    Out &o = gOut->out;
    const uint32_t need = Out::mdpKhz(m);
    const bool two = Out::halved(m);
    if (need <= 337000) (void)wuji_mdp_clock(MdpExternal, 337000);   // what a mode before this one had: it goes while nothing runs from it
    if (need <= 337000 && !two) return true;
    const uint64_t until = nowMs() + kClockMs;
    uint32_t khz = 0;
    int error = 0;
    for (unsigned tries = 0; ; rest(kWatchMs)) {
        if (need > 337000 && !(error = mark(MarkClock) ? 0 : EIO)) {
            gOut->raised = true;                 // also when it says no: then what was asked for before still holds
            error = wuji_mdp_clock(MdpExternal, need);
        }
        Out::MdpClock c = {};
        if (!stay()) return false;
        khz = error ? Out::mdpClockNow().khz : o.mdpClock(c) ? c.khz : 0;
        if (!stay()) return false;
        if (error == EAGAIN ? nowMs() >= until : error || khz || ++tries == 3) break;   // no khz: the built-in display's rate may have changed in between
    }
    told([khz](Told &t) { t.mdp = khz; });
    if (!error && khz >= need) return true;
    if (error) WUJI_LOG("wuji dp: out: the MDP clock is not raised: %d\n", error);
    WUJI_LOG("wuji dp: out: without %ux%u at %u.%03u Hz: it takes an MDP clock of %u kHz, and that runs at %u%s%s\n", m.hdisplay, m.vdisplay, m.vrefreshMhz / 1000, m.vrefreshMhz % 1000, need, khz,
             o.why ? ": " : "", o.why ? o.why : "");
    letClock();
    o.why = nullptr;
    o.most = error == EAGAIN && Out::dense(m) ? 337000 : need - 1;   // nor what takes less of a faster one, each after as long again
    if (error != EAGAIN) gOut->most = o.most;
    else if (gOut->agains++ < kAgains) gOut->again = nowMs() + kAgainMs;
    return false;
}
// 31: that alone, with nothing plugged in.
int mdpUp() {
    fresh();
    if (const int error = windows()) return error;
    if (!take()) return EAGAIN;
    Out &o = gOut->out;
    DpTimingMode m = {};
    m.hdisplay = 5120; m.vdisplay = 2880; m.pclkKhz = 936000; m.vrefreshMhz = 60000;
    const bool dark = !o.displayOn() || !stay(), up = !dark && clocked(m);
    if (up) IOSleep(2000);
    const uint32_t khz = up ? Out::mdpClockNow().khz : 0;
    letClock();
    letGo();
    if (dark) return EAGAIN;
    if (khz < Out::twinKhz(m)) {
        o.fail("the MDP clock does not go up", khz, Out::twinKhz(m));
        failed("31");
        return EIO;
    }
    WUJI_LOG("wuji dp: out: MDP clock: %u kHz after 2 s\n", khz);
    return 0;
}
// What the monitor says of a compressed stream, for the reader too.
void verdict() {
    Out &o = gOut->out;
    uint8_t is[2] = {0xff, 0xff};                // not read
    (void)o.dpcdRead(0x0020f, is, 1);
    (void)o.dpcdRead(0x00280, is + 1, 1);
    told([&](Told &t) { t.step = o.status[5]; t.dsc = is[0]; t.fec = is[1]; });
}
// Whether it shows it: nobody else would tell. In step within 4 s, and nothing wrong with its decoder (0x20f) from then on for half a second.
bool decodes() {
    Out &o = gOut->out;
    for (unsigned i = 0; i < 8; ++i) {
        const bool step = o.status[5] & 1;
        if (step) (void)o.dpcdWrite(0x0020f, 0x07);
        rest(500);
        if (!stay() || !o.linkGood()) return false;
        verdict();
        if (step && (o.status[5] & 1) && gOut->told.dsc != 0xff && !(gOut->told.dsc & 7 & ~(o.stale[0] == 0xff ? 0 : o.stale[0]))) return true;   // 0xff: not read
    }
    return o.fail("the monitor does not show the compressed stream", o.status[5], gOut->told.dsc, gOut->told.fec);
}
// From nothing to the test pattern (4) and on to the display controller's picture (5), in the mode `lit`; if the monitor does not have it now, in `good`,
// else in the one it prefers, and lit is that. `first`: with the levels' pictures and their verdicts. Gives the port back.
bool light(uint32_t level, struct ext_mode &lit, const struct ext_mode &good, bool first) {
    Out &o = gOut->out;
    gOut->doing = first ? "4" : "5, again";
    state("lighting up");
    const bool led = lead();
    wuji_port0_give();
    if (!led || !o.controllerOn() || !o.identify() || !plain()) return false;
    unsigned index;
    for (;;) {
        readMonitor();
        if (!gOut->modes) return o.fail("no mode for it", o.edid.modeCount);
        index = find(lit);
        if (index == gOut->modes) index = find(good);
        if (index == gOut->modes) --index;
        const struct ext_mode wanted = gOut->shown[index];
        if (clocked(gOut->mode[index])) break;
        if (!stay()) return false;
        gOut->missed = wanted;
        gOut->missedDense = Out::dense(gOut->mode[index]);
    }
    lit = gOut->shown[index];
    const DpTimingMode &m = gOut->mode[index];
    const bool two = Out::halved(m), dense = Out::dense(m);
    const int slowest = dense ? Out::denseRate(m, kDpPllRates[o.fastest()].bwCode) : pickMinRateIdxForMode(m.pclkKhz, o.fastest(), o.mostLanes());
    if (dense) gOut->squeezed = gOut->link;      // from here on it may have heard so
    if (!o.train(slowest, dense ? slowest : o.fastest(), o.mostLanes(), dense)) return false;
    // A link that came down in training carries less.
    if (!o.usable(m, kDpPllRates[o.rate].bwCode, o.lanes, room())) return o.fail("the link is too slow for the mode", static_cast<uint32_t>(o.rate) << 8 | o.lanes, m.pclkKhz);
    if (!(dense ? o.stream(m, 4, 4, Out::slicesOf(m)) : two ? o.stream(m, 2, 2) : o.stream(m))) return false;
    WUJI_LOG("wuji dp: out: %ux%u at %u.%03u Hz over %u lanes at %u Mbit/s, TPS%u, swing %u, pre-emphasis %u, try %u%s\n", m.hdisplay, m.vdisplay, m.vrefreshMhz / 1000, m.vrefreshMhz % 1000, o.lanes,
             kDpPllRates[o.rate].linkKhz / 100, o.tps, o.swing, o.pre, o.tries, dense ? ", in four pipes and compressed" : two ? ", in two halves" : "");
    told([&](Told &t) {
        t.width = m.hdisplay; t.height = m.vdisplay; t.mhz = m.vrefreshMhz;
        t.khz = kDpPllRates[o.rate].linkKhz; t.streamLanes = o.lanes; t.tps = o.tps; t.swing = o.swing; t.pre = o.pre; t.slices = o.slices;
        t.bytes = t.step = 0; t.dsc = t.fec = 0xff;   // of the one before
    });
    if (first && !two) {                         // two halves have no test pattern: 4 is not passed with them
        state("level 4: test pattern");
        if (!hold(kPatternMs)) return false;
        WUJI_LOG("wuji dp: out: level 4: good: the controller's test pattern was on for %u s, the link held\n", kPatternMs / 1000);
        told([](Told &t) { t.passed |= L4; });
    }
    if (level == 4) return true;

    if (first) gOut->doing = "5";
    if (first && !landed()) return o.fail("log");
    if (m.hdisplay > kWidest) return o.fail("wider than a line of ours", m.hdisplay);
    o.bytes = Out::pixelBytes(m, room());
    const uint32_t size = (static_cast<uint32_t>(m.hdisplay) * m.vdisplay * o.bytes + 4095) & ~4095u;
    if (!gOut->low) gOut->block[1] = {kTail + size, kTailBytes - size, gOut->block[0].to + size};
    if (size > gOut->block[1].bytes) return o.fail("no room for the picture");
    paint(0, first ? Bars : Black);
    paint(1, first ? BarsBack : Black);
    gOut->page = 0;
    gOut->flying = false;
    gOut->underruns = 0;
    gOut->phase = Start;
    const bool on = o.pipeOn(pageAt(0), o.bytes, 0, two ? m.hdisplay / o.pipes() : 0);
    // What pipeOff() has flushed behind the last frame stays there, for want of another one, until this start: that much is as it should be.
    if (o.unflushed && o.unflushed != Out::FlushAll && o.unflushed != Out::FlushTwin && o.unflushed != Out::FlushDsc && o.unflushed != Out::FlushQuad) WUJI_LOG("wuji dp: out: CTL_1 had something else to take before this start: flush %#x\n", o.unflushed);
    if (!on || (dense && !decodes())) return false;
    told([&](Told &t) { t.bytes = o.bytes; });
    (void)underrun();
    gOut->phase = first ? Still : Desktop;
    if (!first) return true;
    state("level 5: colour bars");
    for (unsigned page = 1; page < 3; ++page) {  // 3 s of the first page, 3 s of the second one, then the first in black
        const uint32_t from = rd(Mdss, Out::Intf0 + Out::IntfFrame);
        if (!hold(kBarsMs)) return false;
        const uint32_t frames = rd(Mdss, Out::Intf0 + Out::IntfFrame) - from;
        if (underrun()) return o.fail("underrun", page);
        if (frames < kBarsMs * 50 / 1000) return o.fail("too few frames", frames);
        if (page == 2) paint(0, Black);
        showLocked(page & 1);                    // nobody else is there yet
        for (unsigned ms = 0; ms < kStuckMs && !flippedLocked(); ++ms) IOSleep(1);
        if (gOut->flying) return o.fail("the flip is not taken", page);
    }
    gOut->phase = Desktop;
    WUJI_LOG("wuji dp: out: level 5: good: bars from both pages, %u bytes a pixel, no underrun\n", o.bytes);
    told([](Told &t) { t.passed |= L5; });
    return true;
}
// 47: what both ends say of the compressed stream, in two lines, and at the end of them the part that is to be looked at; nullptr: none of them says that anything is
// wrong. What is not read is said to be so, and never taken for a fault that is known; what was so before the picture, or is no count, is neither a
// fault nor a proof. errors: the blocks that could not be corrected, as the look before had them, ~0 if it had none.
const char *look(const char *when, uint32_t (&errors)[4]) {
    Out &o = gOut->out;
    uint8_t link[4] = {}, dsc = 0, fec = 0;
    char said[4][40] = {};
    const auto ask = [&](unsigned i, uint32_t at, uint8_t *to, uint32_t n) {
        const bool good = !o.dpcdRead(at, to, n, 2);
        for (uint32_t k = 0; k < n; ++k) scnprintf(said[i] + 3 * k, 4, " %02x", to[k]);
        if (!good) strlcpy(said[i], " not read", sizeof said[i]);
        return good;
    };
    const bool linked = ask(0, 0x00202, link, 4), decodes = ask(1, 0x0020f, &dsc, 1), corrects = ask(2, 0x00280, &fec, 1);
    const bool counts = o.corrects[0] & 2, all = o.corrects[1] & 1;   // of blocks that are not corrected; one for all lanes, asked for as the picture came, or one after the other
    bool unread = false, none = false, more = false;
    for (unsigned i = 0; counts && i < (all ? 1 : 4); ++i) {
        uint8_t n[2] = {};
        const bool read = (all || !o.dpcdWrite(0x00120, static_cast<uint8_t>(0x03 | i << 4))) && !o.dpcdRead(0x00281, n, 2), good = read && (n[1] & 0x80);
        const uint32_t is = good ? (n[1] & 0x7fu) << 8 | n[0] : ~0u;
        unread = unread || !read;
        none = none || (read && !good);
        more = more || is == 0x7fff || (good && errors[i] != ~0u && is != errors[i]);   // also when it has come to its end or has begun anew
        errors[i] = is;
        if (good) scnprintf(said[3] + strlen(said[3]), sizeof said[3] - strlen(said[3]), " %u", is);
        else strlcat(said[3], read ? " invalid" : " not read", sizeof said[3]);
    }
    const bool runs = o.readable() && o.linkRuns(), known = o.stale[1] != 0xff && (o.stale[0] != 0xff || !(dsc & 7));   // what was there before the picture
    if (runs) (void)underrun();
    const bool wasDsc = dsc & o.stale[0] & 7, wasFec = fec & o.stale[1] & 3;
    dsc &= ~o.stale[0];
    const char *const part = !runs ? "compressed: a clock has stopped"
        : !linked || !decodes || !corrects ? "compressed: AUX does not answer"
        : !dpEqOk(link, o.lanes) ? "compressed: the link is not up"
        : !known ? "compressed: 20f or 280 was not read before the picture"
        : !(fec & 1) || (fec & ~o.stale[1] & 2) ? "compressed: the monitor sees no error correction"
        : !(link[3] & 1) ? dsc & 4 ? "compressed: not in step, blocks of another length" : "compressed: not in step"
        : dsc & 7 ? "compressed: in step, and its decoder is not content"
        : unread ? "compressed: the errors that are not corrected are not read (120, 281)"
        : more ? "compressed: in step, and errors that are not corrected" : nullptr;
    WUJI_LOG("wuji dp: out: 47 %s: 202:%s, 20f:%s, 280:%s (before: %02x %02x), not corrected:%s\n", when, said[0], said[1], said[2], o.stale[0], o.stale[1], counts ? said[3] : " no count");
    if (!runs) WUJI_LOG("wuji dp: out: 47 %s: no register is read: %s\n", when, part);
    else WUJI_LOG("wuji dp: out: 47 %s: frame %u, %u underruns, the pipes fetch at %#x and %#x, encoder +0 %08x, link +0 %08x, +40 %x: %s%s%s%s\n", when, rd(Mdss, Out::Intf0 + Out::IntfFrame),
             gOut->underruns, rd(Mdss, Out::Rec0 + Out::Fetched), rd(Mdss, Out::Rec0 + Out::NextPipe + Out::Fetched), rd(Mdss, Out::Dsc + 0x100), rd(Dp, kDpOffLink + kLinkMainlinkCtrl),
             rd(Dp, kDpOffLink + kLinkMainlinkReady), part ? part : wasDsc || wasFec || none ? "nothing is wrong, the picture is for the eye; no proof:" : "all good; if it does not look so: the compressors",
             !part && wasDsc ? " 20f (so before the picture)" : "", !part && wasFec ? " 280 (so before the picture)" : "", !part && none ? " 281 (no valid count)" : "");
    return part;
}
// 46, 47 and 56, as light(): from nothing to the picture in two halves, and that for a while.
bool halves(uint32_t what) {
    Out &o = gOut->out;
    const bool top = what == 56, dsc = what == 47;
    gOut->doing = top ? "56" : dsc ? "47" : "46";
    state(top ? "more than 4K60 in two halves: lighting up" : dsc ? "4K compressed in two halves: lighting up" : "4K in two halves: lighting up");
    const bool led = lead();
    wuji_port0_give();
    if (!led || !o.controllerOn() || !o.identify(true, dsc) || !plain()) return false;
    readMonitor();
    const uint8_t bw = kDpPllRates[o.fastest()].bwCode, n = o.mostLanes();
    const DpTimingMode *m = top ? o.top(bw, n, room()) : o.uhd(bw, n, dsc);
    if (!m) return o.fail(top ? "nothing beyond 4K at 60 Hz that the link carries" : dsc ? "no 3840 x 2160 at 60 Hz that there are numbers for" : "no 3840 x 2160 at 60 Hz that the link carries", static_cast<uint32_t>(o.fastest()) << 8 | o.mostLanes(), o.edid.modeCount);
    if (dsc && (n < 4 || !dpDscSink(o.takes, o.corrects[0]))) {
        uint32_t has[3];
        memcpy(has, o.takes, sizeof has);
        return o.fail("the monitor does not take it compressed", has[0], has[1], has[2]);
    }
    if (top && !clocked(*m)) return o.fail("the MDP clock for it is not to be had", Out::twinKhz(*m));
    Out::MdpClock c = {};
    const bool tells = o.mdpClock(c);
    told([&](Told &t) { t.mdp = tells ? c.khz : 0; });
    if (!tells) return false;
    if (c.khz < Out::twinKhz(*m)) return o.fail("the MDP clock is too slow for 4K", c.khz, Out::twinKhz(*m));
    const uint32_t wide = m->hdisplay / 2 + kStillAside;
    if (static_cast<uint64_t>(wide) * 4 * m->vdisplay > gOut->block[0].bytes) return o.fail("no room for the picture");
    if (dsc) gOut->squeezed = gOut->link;        // from here on it may have heard so
    if (!(dsc ? o.train(kDscRate, kDscRate, n, true) : o.train(pickMinRateIdxForMode(m->pclkKhz, o.fastest(), n), o.fastest(), n))) return false;
    if (!dpModeFitsLink(m->pclkKhz, kDpPllRates[o.rate].bwCode, o.lanes, 24)) return o.fail("the link is too slow for the mode", static_cast<uint32_t>(o.rate) << 8 | o.lanes, m->pclkKhz);
    WUJI_LOG("wuji dp: out: next: %ux%u at %u.%03u Hz, %u kHz, in two halves over %u lanes at %u Mbit/s, TPS%u, swing %u, pre-emphasis %u, try %u; the MDP clock is %u kHz\n", m->hdisplay,
             m->vdisplay, m->vrefreshMhz / 1000, m->vrefreshMhz % 1000, m->pclkKhz, o.lanes, kDpPllRates[o.rate].linkKhz / 100, o.tps, o.swing, o.pre, o.tries, c.khz);
    if (!landed()) return o.fail("log");
    if (!(dsc ? o.stream(*m, 2, 4, 4) : o.stream(*m, 2, 2))) return false;
    told([&](Told &t) {
        t.width = m->hdisplay; t.height = m->vdisplay; t.mhz = m->vrefreshMhz; t.bytes = 4; t.slices = 0;
        t.khz = kDpPllRates[o.rate].linkKhz; t.streamLanes = o.lanes; t.tps = o.tps; t.swing = o.swing; t.pre = o.pre;
    });
    paintStill(wide, m->vdisplay);
    gOut->underruns = 0;
    gOut->phase = Start;
    uint32_t errors[4] = {~0u, ~0u, ~0u, ~0u};
    const bool on = o.pipeOn(pageAt(0), 4, wide, kStillAside);
    if (dsc && !on && (gOut->marks >> MarkIntf & 1)) (void)look("without a picture", errors);
    if (dsc && on && (o.corrects[0] & 2) && (o.corrects[1] & 1) && o.dpcdWrite(0x00120, 0x43)) o.corrects[1] = 0;   // not taken: each lane by itself, asked for at each look
    if (!on || !o.readable()) return false;
    (void)underrun();
    gOut->phase = Still;
    state(top ? "more than 4K60 in two halves: a picture that stands still" : dsc ? "4K compressed in two halves: a picture that stands still" : "4K in two halves: a picture that stands still");
    const uint32_t from = rd(Mdss, Out::Intf0 + Out::IntfFrame);
    const uint64_t began = nowMs();
    const char *part = nullptr;                  // the first look's goes before the last one's
    bool held = hold(dsc ? kLookMs : kStillMs);
    if (dsc && held) {
        part = look("after 5 s", errors);
        held = hold(kStillMs - kLookMs);
    }
    if (const char *const last = dsc ? look(held ? "after 30 s" : "as it ends", errors) : nullptr; !part) part = last;
    if (!held || !o.readable()) return false;
    const uint32_t frames = rd(Mdss, Out::Intf0 + Out::IntfFrame) - from, ms = static_cast<uint32_t>(nowMs() - began);
    const uint32_t left = rd(Mdss, Out::Rec0 + Out::Fetched), right = rd(Mdss, Out::Rec0 + Out::NextPipe + Out::Fetched), khz = Out::mdpClockNow().khz;
    WUJI_LOG("wuji dp: out: %u frames in %u ms, the pipes fetch at %#x and %#x, the monitor says %02x of the stream (1: in step), INTF_0 says %u (1: it runs), the MDP clock is %u kHz\n", frames, ms,
             left, right, o.status[5], o.statusBit, khz);
    told([khz](Told &t) { t.mdp = khz; });
    if (khz < Out::twinKhz(*m)) return o.fail(top ? "the MDP clock has not stayed fast enough" : "the MDP clock has not stayed fast enough for 4K", khz, Out::twinKhz(*m));   // first: what else is wrong comes of it
    if (part) return o.fail(part);
    (void)underrun();
    if (gOut->underruns) return o.fail("underrun", frames);
    if (left != pageAt(0) || right != pageAt(0)) return o.fail("a pipe does not fetch the picture", left, right);
    const uint32_t want = static_cast<uint32_t>(static_cast<uint64_t>(ms) * m->vrefreshMhz / 1000000);
    if (frames + 2 + want / 500 < want || frames > want + 2 + want / 500) return o.fail("not as many frames as the mode has", frames, want);
    if (!(o.status[5] & 1)) return o.fail("the monitor is not in step with the stream", o.status[5]);
    WUJI_LOG("wuji dp: out: %s in two halves: good: %u s, no underrun\n", top ? "more than 4K60" : dsc ? "4K compressed" : "4K", ms / 1000);
    return true;
}
// The desktop is on. Everything that can end it. want: the mode that is on, of the `offers` macOS has been told of. drew: it has drawn for it.
End watch(unsigned want, unsigned offers, bool &drew) {
    Out &o = gOut->out;
    uint32_t heard = gOut->link.interrupts, frame = rd(Mdss, Out::Intf0 + Out::IntfFrame), refused = 0;
    uint64_t moved = nowMs(), asked = moved;
    unsigned bad = 0, refusing = 0, shorts = 0;
    for (;;) {
        rest(kWatchMs);
        if (!stay()) return whyNot();
        if (!wuji_extdisp_plugged()) return TakenOut;
        if (timeUp()) return TimeUp;
        bool misfit = __atomic_load_n(&gOut->misfit, __ATOMIC_RELAXED);   // first: macOS asks, and then it draws
        IOLockLock(gOut->lock);
        if (gOut->asked && gOut->want == want) {       // there and back again: it is the last word, and what was to be tried before it is not any more
            gOut->asked = misfit = false;
            gOut->again = 0;
            __atomic_store_n(&gOut->misfit, false, __ATOMIC_RELAXED);
        }
        const bool other = gOut->asked, settled = nowMs() - gOut->wanted >= kSettleMs, restless = gOut->restless;
        IOLockUnlock(gOut->lock);
        // A desktop that rests sends nothing, and nothing is refused then. For the only mode there is no other way to tell macOS: it has its time.
        const uint32_t before = refused;
        refused = wuji_extdisp_refused();
        if (refused < kInRow) refusing = 0;
        else if (refused != before || !drew) ++refusing;
        if (offers > 1 && restless) return Restless;
        if (refusing > (offers > 1 ? 0 : kHeldMs / kWatchMs)) {
            o.why = nullptr;
            o.fail(offers > 1 ? "macOS does not draw for the mode it wants" : "macOS does not draw for the only mode it has", refused);
            return Refused;
        }
        if (other ? settled : gOut->again && nowMs() >= gOut->again) return Mode;
        if (misfit && !other) { o.why = nullptr; o.fail("macOS has another mode than the one that is on"); return Failed; }

        IOLockLock(gOut->flip);
        const uint64_t now = nowMs();            // with the lock: a flip made while it was waited for is not older than this
        const uint32_t f = rd(Mdss, Out::Intf0 + Out::IntfFrame), flush = rd(Mdss, Out::Ctl1 + Out::Flush);
        const bool flipped = flippedLocked(), under = o.underrun();
        const uint32_t age = flipped ? 0 : static_cast<uint32_t>(now - gOut->flown);
        const bool pending = age > kStuckMs;
        drew = drew || (gOut->drawn && flipped);
        IOLockUnlock(gOut->flip);
        count(under);
        if (f != frame) { frame = f; moved = now; }
        if (pending || now - moved > kStuckMs) { o.why = nullptr; o.fail(pending ? "a flip is not taken" : "no frames", f, flush, age); return Failed; }
        if (!sound()) return Failed;
        shorts = under ? shorts + 1 : 0;
        if (o.slices && shorts == kShorts) { o.why = nullptr; o.fail("the display controller is always short of data", shorts); return Failed; }

        struct wuji_dp_link l;
        if (wuji_dp_link(&l) || (l.interrupts == heard && now - asked < kLinkMs)) continue;   // unplugged: the next round says so
        heard = l.interrupts;
        asked = now;
        o.why = nullptr;
        if (o.linkGood()) bad = 0;
        else if (++bad == 2) return Lost;
        if (o.slices) verdict();
    }
}
int plug(const struct ext_mode *list, unsigned modes, unsigned want) {
    const struct wuji_ext_monitor m = {list, modes, want, gOut->out.edidRaw, gOut->out.edidLen};
    IOLockLock(gOut->lock);
    gOut->want = want;                           // macOS may want another one before we are back here
    IOLockUnlock(gOut->lock);
    int error = EAGAIN;                          // EBUSY: maybe only the last frames of the display before
    for (unsigned i = 0; (error == EAGAIN || error == EBUSY) && i < 20 && stay(); ++i) if ((error = wuji_extdisp_plug(&m)) == EAGAIN || error == EBUSY) rest(250);
    if (error == ETIMEDOUT) (void)wuji_extdisp_unplug();   // it would come later, to nobody
    return error;
}
// A plug as it has been for a while, or none.
bool plugIn(struct wuji_dp_link *seen, uint64_t *since) {
    struct wuji_dp_link l;
    if (wuji_dp_link(&l) || !l.hpd) { *since = 0; return false; }
    if (!*since || !sameLink(l, *seen)) { *seen = l; *since = nowMs(); return false; }
    *seen = l;
    return nowMs() - *since >= kSteadyMs;
}
// HPD went and the cable is in. Nothing is on, and the machine may go dark meanwhile. true: it is back, and what is there now is what we have begun with.
bool returns() {
    struct wuji_dp_link seen = {};
    uint64_t since = 0;
    wuji_dpaudio_absent();
    state("HPD went away: back in a moment?");
    for (; !gOut->cancel && !timeUp() && !gone(); IOSleep(untilNext())) if (plugIn(&seen, &since)) {
        WUJI_LOG("wuji dp: out: HPD went away and is back: macOS has kept its display\n");
        gOut->link = seen;
        gOut->lost = 0;
        return true;
    }
    return false;
}
// One monitor, from its plug to its unplug, with everything in between: the screen off and on, another mode, a link that has to be trained
// again, HPD away for a moment. While it is only the output that comes and goes, macOS keeps the display. first: with the levels' pictures.
// The modes are kept as timings, not by their place: the monitor is read anew for every light, and may tell of others then.
//   written by                            is
// offer, offers    a plug, an unplug      what macOS has been told of. 0: it has no display
// gOut->want       a plug, macOS          the one of them that macOS has: nothing else says so
// aim              every round            offer[gOut->want], as long as macOS has a display; without one, what is to be tried next. w 0: what the monitor prefers
// lit              light(), every round   what the monitor had of aim this once. macOS keeps its display only if it is aim
// good             a picture, a refusal   the mode to go back to: the last one that held, or the first with a picture; after a refusal the other one; dense only if it held
// list             a mode given up        what macOS is told of: Both; Alone: lit, for now; Settled: lit, until the next plug of the cable, not while
//                                         there is more after a dense one. With Out::big Both is all but the given ones, and Alone is not needed
// theirs           a request, a held one  macOS has asked for aim and would again
// failures         every failure          of aim, not of gOut->missed; since macOS asked, a mode held or was given up
// given, gave      a mode given up        those, since macOS asked or everything began anew; with Out::big what macOS asks for does not bring them back
// rounds           a wait                 everything has failed so often since a mode held
// spent            a dense mode given up  so many since one of them held; kDense: there are none any more
// plugs            a plug                 of macOS' display, for one of the cable
// drops            HPD away               so often before there was a picture, since the last one
// gOut->again      no MDP clock in time   when gOut->missed, which was wanted, is lit instead of aim, unless macOS asks before, also for what is on
int session(uint32_t level, bool first) {
    Offer offer = {};
    struct ext_mode aim = {}, good = {}, tried = {};
    enum {Both, Alone, Settled} list = Both;
    struct ext_mode given[WUJI_EXT_MODES] = {};
    unsigned offers = 0, plugs = 0, failures = 0, rounds = 0, drops = 0, gave = 0, spent = 0;
    bool theirs = false;
    bool pendingModeSwitchRecovery = false;
    int error = 0;
    gOut->modes = 0;
    gOut->most = 0;
    gOut->again = gOut->agains = 0;
    gOut->lost = 0;
    IOLockLock(gOut->lock);
    bzero(gOut->changed, sizeof gOut->changed);
    gOut->restless = gOut->asked = false;
    IOLockUnlock(gOut->lock);
    WUJI_LOG("wuji dp: out: plug: pins %c, %u active lanes (negotiated %u), %s\n", gOut->link.pins + 'A' - 1, gOut->link.lanes, gOut->negotiatedLanes ? gOut->negotiatedLanes : gOut->link.lanes, gOut->link.orientation ? "reversed" : "normal");
    told([](Told &t) { ++t.plugs; t.pins = gOut->link.pins; t.lanes = gOut->link.lanes; t.negotiatedLanes = gOut->negotiatedLanes ? gOut->negotiatedLanes : gOut->link.lanes; t.reversed = gOut->link.orientation; t.tried = 0; });
    if (gOut->link.pins < 3) {                   // A and B: other lanes, which nothing here knows
        WUJI_LOG("wuji dp: out: pins A and B are not supported\n");
        return ENOTSUP;
    }
    if ((error = windows())) return error;
    for (;;) {
        if (gOut->cancel || gOut->sealed || timeUp()) break;
        if (!here() && (!offers || !returns())) break;
        fresh();
        if (level > 4) gOut->out.big = static_cast<uint8_t>(spent < kDense ? gOut->big : gOut->big & 3);
        gOut->out.most = gOut->most;
        if (spent >= kDense && gOut->missedDense) gOut->again = 0;
        if (const char *why = enter()) {
            state(why);
            IOSleep(kWatchMs);
            continue;
        }
        if (!stay() || timeUp()) {               // while the port was waited for: another plug, and it is not ours to turn to this one any more; or it is over
            wuji_port0_give();
            letGo();
            (void)shield(false);
            continue;
        }
        IOLockLock(gOut->lock);                  // macOS may have asked in the dark, too, or until its display was out
        unsigned want = gOut->want;
        const bool asked = gOut->asked && list != Settled;
        gOut->asked = false;
        IOLockUnlock(gOut->lock);
        if (offers || asked) aim = offer[want];
        if (asked) {
            list = Both;
            theirs = true;
            if (!gOut->big) gave = 0;
            failures = 0;
        }
        End end = Shown;
        bool out = false, drew = false;          // out: for the rest of the boot, or of this plug
        const bool extra = !asked && gOut->again && nowMs() >= gOut->again;
        struct ext_mode lit = extra ? gOut->missed : aim;
        if (extra || asked) gOut->again = 0;
        const bool up = light(level, lit, good, first);
        const bool dense = isDense(lit) && gOut->out.rate;   // and it came as far as training
        if (dense && !same(lit, tried)) { tried = lit; told([](Told &t) { ++t.tried; }); }
        if (extra && !up && !dense && !gOut->again && gOut->agains++ < kAgains) gOut->again = nowMs() + kAgainMs;
        const uint64_t from = nowMs();
        (void)shield(false);                     // from here on others are waited for
        if (!up) {
            end = whyNot();
        } else if (level > 4) {
            struct ext_mode shown[WUJI_EXT_MODES];
            unsigned modes = 0, now = 0;
            for (unsigned i = 0; i < gOut->modes; ++i) {
                const bool on = same(gOut->shown[i], lit);
                if (!on && (list != Both || (gOut->big && find(gOut->shown[i], given, gave) < gave))) continue;
                if (on) now = modes;
                shown[modes++] = gOut->shown[i];
            }
            const bool news = modes != offers || !offer.is(shown, modes);
            bool late = false;                   // macOS has asked before its display was out
            if (offers && (!same(lit, aim) || (news && plugs < kPlugs))) {
                WUJI_LOG("wuji dp: out: the monitor has other modes than before\n");
                const int msErr = wuji_extdisp_unplug_mode_switch();
                if (msErr != 0) {
                    WUJI_LOG("wuji dp: out: mode-switch unplug failed (%d), falling back to unplug\n", msErr);
                    (void)wuji_extdisp_unplug();
                }
                offers = 0;
                pendingModeSwitchRecovery = (msErr == 0);
                IOLockLock(gOut->lock);
                late = gOut->asked;
                IOLockUnlock(gOut->lock);
            }
            scan(true);
            if (offers) {
                wuji_extdisp_repaint();
            } else if (late) {
                end = Mode;
            } else if ((error = plugs++ < kPlugs ? plug(shown, modes, want = now) : ELOOP)) {
                gOut->out.fail("macOS does not take the display", static_cast<uint32_t>(error));
                out = error == EPERM || error == ELOOP;
                if (pendingModeSwitchRecovery) {
                    pendingModeSwitchRecovery = false;
                    wuji_extdisp_abort_mode_switch();
                }
                end = whyNot();
            } else {
                offers = modes;
                pendingModeSwitchRecovery = false;
                offer.set(shown, modes);
                if (list != Both) WUJI_LOG("wuji dp: out: %u x %u is the only mode from here on\n", lit.w, lit.h);
                first = false;
                gOut->doing = "5, later";
            }
            if (offers) told([](Told &t) { t.state = "desktop"; if (gOut->always) t.error = nullptr; });   // what it took to get here is in the log
            if (offers) {
                const uint8_t *id = gOut->out.edidRaw + 8;   // the maker and the product; what follows is the serial number, which stays here
                wuji_dpaudio_present(gOut->out.edid.name, static_cast<uint32_t>(id[0]) << 24 | id[1] << 16 | id[3] << 8 | id[2], gOut->out.edid.basicAudio && !gOut->out.slices);
                end = watch(want, offers, drew);
            }
        }
        const bool held = drew && nowMs() - from > kHeldMs;
        if (held || (drew && !good.w && !dense)) good = lit;
        if (held) {
            if (!dense || nowMs() - from > kDenseMs) failures = 0;
            if (dense) spent = 0;
            rounds = 0;
            theirs = false;
        }
        IOLockLock(gOut->lock);
        if ((end == Failed || end == Lost) && offers > 1 && gOut->restless) end = Restless;
        const bool stale = offers && gOut->asked;   // macOS wants something else by now: what became of aim does not matter to that
        IOLockUnlock(gOut->lock);
        const bool bad = end == Failed || end == Lost || end == Refused, only = offers == 1;
        const bool over = bad && !stale && ((extra && !dense ? 0 : ++failures) >= (!offers && rounds ? 1 : same(lit, good) ? kTries : dense ? 1 : kTriesNew) || out || end == Refused);
        // No picture any more, macOS told if it is to know, then the display controller stopped and everything under it.
        scan(false);
        if (drew) drops = 0;
        const bool dropped = offers && end == Dropped && (drew || ++drops < kTries);
        if (offers && end != Dark && end != Mode && (!bad || over)) {
            wuji_dpaudio_absent();
            if (!dropped) { (void)wuji_extdisp_unplug(); offers = 0; }
        }
        const bool undone = down(&offers, gOut->out.twin || gOut->out.after == 2);   // one pipe on top of what is left of two halves may hang the whole display controller
        if (bad || !undone) failed(gOut->doing);
        if (bad && dense) rest(1000);            // its tries are short: a link that is away for a moment is not to cost all of them
        error = bad || !undone ? EIO : 0;
        if (gOut->sealed) break;
        if (end == Mode) WUJI_LOG("wuji dp: out: %s\n", stale || !gOut->again ? "macOS wants another mode" : "another try with a faster MDP clock");
        if (end == Dark || end == Mode || dropped || (bad && stale)) continue;
        if (end == Restless) {
            WUJI_LOG("wuji dp: out: macOS does not come to rest between the modes\n");
            list = Settled;
            gOut->again = 0;
            theirs = false;
            gave = failures = 0;
            if (good.w) aim = good;
            continue;
        }
        if (bad && !over) {
            if (offers) told([](Told &t) { ++t.relights; });
            rest(500);
            continue;
        }
        if (bad && !out) {
            const bool again = gave && (!gOut->big || gave == WUJI_EXT_MODES);
            if (gave < WUJI_EXT_MODES && find(lit, given, gave) == gave) given[gave++] = lit;
            spent += dense;
            const struct ext_mode next = gOut->big ? other(good, given, gave) : other(lit);
            const bool refused = end == Refused, last = again || !next.w;
            if (gOut->big) WUJI_LOG("wuji dp: out: %u x %u is given up\n", lit.w, lit.h);
            if (refused && (last || !dense)) list = Settled;   // else there is more to try, and macOS may like that
            if (refused) gOut->again = 0;
            else if (theirs && !gOut->big) list = Alone;   // macOS would ask for it again
            theirs = false;
            failures = 0;
            if (!last || (refused && !only)) {   // the last one that is refused has its time, alone
                aim = last ? lit : next;
                if (refused && !isDense(aim)) good = aim;
                else if (refused && same(good, lit)) good = {};   // it is not to be a dense one that has not held
                continue;
            }
            if (!refused && rounds < kLater) {
                if (pendingModeSwitchRecovery && !offers) {
                    pendingModeSwitchRecovery = false;
                    wuji_extdisp_abort_mode_switch();
                }
                ++rounds;
                WUJI_LOG("wuji dp: out: from the beginning again in %u s, %u of %u\n", kLaterMs / 1000, rounds, kLater);
                state("failed: another try in a moment");
                gave = 0;
                spent = kDense;
                if (list == Alone) list = Both;  // it was not the one mode's fault
                aim = good;
                for (const uint64_t until = nowMs() + kLaterMs; nowMs() < until && stay() && !timeUp(); ) rest(kWatchMs);
                if (!gOut->cancel && here() && !timeUp()) continue;
            }
        }
        if (end == TakenOut) WUJI_LOG("wuji dp: out: the display was taken out from above: off\n");
        if (end == TimeUp) WUJI_LOG("wuji dp: out: the reservation's time is up: off\n");
        break;
    }
    wuji_dpaudio_absent();
    if (offers) {
        (void)wuji_extdisp_unplug();     // from the dark
    } else if (pendingModeSwitchRecovery) {
        // Mode-switch unplug did not re-plug before teardown: clear mode-switch and fire L5 failsafe.
        pendingModeSwitchRecovery = false;
        wuji_extdisp_abort_mode_switch();
    }
    return error;
}

// 46, 47 or 56, one monitor: the picture in two halves, all of it down again, and then, also when that has failed, one pipe with the pictures and the verdicts of 4 and
// 5: as long as every register is as it was, and it is still the same plug. Only both of them are a pass.
int still(uint32_t what) {
    if (gOut->link.pins < 3) return ENOTSUP;
    if (const int error = windows()) return error;
    int result = 0;
    gOut->lost = 0;
    told([](Told &t) { ++t.plugs; t.pins = gOut->link.pins; t.lanes = gOut->link.lanes; t.negotiatedLanes = gOut->negotiatedLanes ? gOut->negotiatedLanes : gOut->link.lanes; t.reversed = gOut->link.orientation; });
    bool stood = false;                          // the two halves, and all as it was after them
    for (unsigned turn = 0; turn < 2; ) {
        if (gOut->cancel || gOut->sealed || timeUp() || !here()) break;
        fresh();
        gOut->out.after = turn != 0;
        if (what == 56 && !turn) gOut->out.big = 2;
        if (const char *why = enter()) {
            state(why);
            IOSleep(kWatchMs);
            continue;
        }
        struct ext_mode lit = {};
        const struct ext_mode none = {};
        bool good = turn ? light(5, lit, none, true) : halves(what);
        End end = good ? Shown : whyNot();
        const bool undone = down(nullptr, true);
        if (good && !turn && what == 47 && gOut->underruns) { good = gOut->out.fail("underrun"); end = Failed; }   // in its last moment
        if (end == Failed || !undone) { failed(gOut->doing); result = EIO; }
        if (gOut->sealed) break;                 // one pipe on top of that may hang the whole display controller
        if (end == Dark) continue;               // again, once the screen is on
        if (!turn++) stood = good && undone;
        else if (stood && good) told([what](Told &t) { t.passed |= what == 56 ? L56 : what == 47 ? L47 : L46; });
    }
    return result;
}

// ---- reservations ----
// The computer's cable is in and has us configured, as long as the port is the serial one at all (3) and not host of something. The controller hears nothing
// when the cable goes, and [5] says "configured, open" until the next one: so what the port tells of its plug counts too, and a monitor in it.
bool computer() {
    struct wuji_dp_link l;
    return wuji_usb_stats[0] == 3 && (wuji_usb_stats[5] & 1) && !wuji_port0_empty() && wuji_dp_link(&l);
}
uint32_t opened() { return wuji_usb_stats[5] >> 2; }   // how often the serial port was, in this boot
// It is back, with the serial port open, and opened since it was opened `before` times: the bits alone may be of the time before.
bool returned(uint32_t before) { return computer() && (wuji_usb_stats[5] & 2) && opened() != before; }
void answer(int result) {
    IOLockLock(gOut->lock);
    gOut->result = result;
    gOut->answered = true;
    IOLockWakeup(gOut->lock, &gOut->result, false);
    IOLockUnlock(gOut->lock);
}
int level(uint32_t what, bool reversed = false);
void unpassed(Told &t) { t.passed &= ~(L4 | L5 | L46 | L47 | L56); }
bool stills(uint32_t what) { return what == 46 || what == 47 || what == 56; }
int reserve(uint32_t what) {
    int error = 0;
    if (what == 56 && !gOut->low) return ENOTSUP;
    if (stills(what)) {                          // before anybody goes for a cable
        if ((error = level(30))) return error;
        IOLockLock(gOut->lock);
        const uint32_t khz = gOut->told.mdp;
        IOLockUnlock(gOut->lock);
        if (what != 56 && khz < Out::kTwinKhz) {
            gOut->out.fail("the MDP clock is too slow for 4K", khz, Out::kTwinKhz);
            failed(what == 47 ? "47" : "46");
            return ENODEV;
        }
    }
    for (const uint64_t until = nowMs() + kBusyMs; !gOut->cancel && (error = wuji_dp_command(1)) == EBUSY && nowMs() < until; ) IOSleep(kWatchMs);   // a round of the ports
    if (gOut->cancel) return ECANCELED;
    if (error && error != EALREADY) return error;
    if ((error = boot_reset_guard(BR_GUARD_DPOUT, kPlugS + kLevelsS + (what == 24 ? 0 : stills(what) ? kStillS : kDeskS) + kBackS))) return error;
    gOut->reserved = true;
    WUJI_LOG("wuji dp: out: reserved up to level %u: %u s to take the computer's cable out%s; a reset is armed\n", what, kPlugS, what == 24 ? "" : " and plug the monitor in");
    state(what == 24 ? "waiting for the cable to be taken out" : "waiting for the monitor");
    answer(0);

    const uint64_t deadline = nowMs() + kPlugS * 1000;
    uint64_t since = 0, away = 0, back = 0;
    uint32_t before = opened();                  // while the computer was there
    struct wuji_dp_link seen = {}, done = {};
    bool touched = false, over = false;
    error = 0;
    while (!over && !gOut->cancel && !gOut->sealed) {
        IOSleep(kWatchMs);
        const uint64_t now = nowMs();
        if (!computer()) { if (!away) away = now; } else { away = 0; if (!touched) before = opened(); }
        const bool out = away && now - away >= kSteadyMs;
        if (returned(before)) { if (!back) back = now; } else back = 0;
        if (touched && back && now - back >= 3000) break;
        if (!touched && now > deadline) { WUJI_LOG("wuji dp: out: nobody came: the reservation is over, nothing was touched\n"); break; }
        if (timeUp()) break;
        if (!out) continue;
        if (what == 24) {
            if (now - away < 2000) continue;
            touched = true;
            gOut->linked = false;
            gOut->marks = 0;
            state("level 2b: four lanes");
            error = landed() ? lanes(true, false) : EIO;
            over = error != EAGAIN;              // after the dark
            continue;
        }
        if (!plugIn(&seen, &since) || (done.hpd && sameLink(seen, done))) continue;
        touched = true;
        if (stills(what)) told(unpassed);        // each plug stands for itself, whatever comes of it
        struct wuji_dp_link active = seen;
        gOut->negotiatedLanes = seen.lanes;
        if (active.lanes > 2 && !gOut->allow4Lane) {
            WUJI_LOG("wuji dp: out: clamping %u-lane plug to safe 2-lane DP (set wuji-dp-4lane=1 for 4-lane)\n", active.lanes);
            active.lanes = 2;
        }
        gOut->link = active;
        done = seen;
        gOut->linked = true;
        gOut->marks = 0;
        if (active.pins >= 3 && active.lanes == 4 && !(passed() & L2b)) {
            state("level 2b: four lanes");
            error = landed() ? lanes(true, active.orientation) : EIO;
            if (error == EAGAIN) done.hpd = false;   // the same plug again after the dark
            if (error) continue;
        }
        error = stills(what) ? still(what) : session(what, true);
        done = gOut->link;
        done.lanes = gOut->negotiatedLanes;
        gOut->linked = false;
        since = 0;
        WUJI_LOG("wuji dp: out: the monitor's turn is over: result %d\n", error);
        state("waiting for the next plug, or the computer's cable");
    }
    gOut->linked = false;
    if (touched) {                               // the reset stays until somebody can see how it went
        WUJI_LOG("wuji dp: out: done, result %d: waiting briefly for cancel/serial return\n", error);
        state("waiting for the computer's cable");
        IOLockLock(gOut->lock);
        gOut->parked = true;
        IOLockWakeup(gOut->lock, &gOut->result, false);
        IOLockUnlock(gOut->lock);
        const uint64_t parkUntil = nowMs() + 15000ULL;
        for (back = 0; !gOut->cancel && !gOut->quiet && nowMs() < parkUntil; IOSleep(kWatchMs)) {
            if (!returned(before)) back = 0;
            else if (!back) back = nowMs();
            else if (nowMs() - back >= 3000) break;
        }
    }
    if (gOut->sealed) {
        const int late = boot_reset_guard(BR_GUARD_DPOUT, kSealedS);
        WUJI_LOG("wuji dp: out: sealed: the reset comes in %u s (%d)\n", kSealedS, late);
        return error;
    }
    const int late = boot_reset_guard(BR_GUARD_DPOUT, 0);
    WUJI_LOG("wuji dp: out: the reservation is over, result %d, the reset %s\n", error, late ? "CANNOT be taken back" : "is taken back");
    return error;
}
// 1, 2, 3, 30, 31, and 24 without a reservation, for automatic. The machine may stop, and the serial port with it.
int level(uint32_t what, bool reversed) {
    if (boot_reset_guard_left(BR_GUARD_DPOUT)) return EBUSY;
    int error = boot_reset_guard(BR_GUARD_DPOUT, 60);
    if (error) return error;
    state(what == 1 ? "level 1" : what == 2 ? "level 2a" : what == 3 ? "level 3" : what == 30 || what == 31 ? "the MDP clock" : "level 2b: four lanes");
    error = what == 1 ? side() : what == 3 ? picture() : what == 30 ? mdp() : what == 31 ? mdpUp() : lanes(what == 24, reversed);
    if (gOut->sealed) return error;              // the reset is left to come; an automatic one has none any more (down)
    const int over = boot_reset_guard(BR_GUARD_DPOUT, 0);
    return over ? over : error;
}

// ---- automatic ----
void rests() {
    IOLockLock(gOut->lock);
    gOut->resting = true;
    gOut->told.state = "waiting for a monitor";
    IOLockUnlock(gOut->lock);
}
bool rouse() {                                   // from here on the machine does not sleep, or it is about to
    IOLockLock(gOut->lock);
    const bool may = !machineSleeps();
    if (may) gOut->resting = false;
    IOLockUnlock(gOut->lock);
    return may;
}
// The levels a light needs and this boot has not passed yet. 0, EAGAIN: no verdict, later; else the one that failed is told.
int checks(const struct wuji_dp_link &l) {
    if (l.lanes == 4 && !gOut->allow4Lane) {
        WUJI_LOG("wuji dp: out: automatic: 4-lane DP refused by default until USB3 SS quiesce (pass wuji-dp-4lane=1 to opt in)\n");
        told([](Told &t) { t.error = "4-lane DP requires wuji-dp-4lane=1"; t.detail[0] = 24; t.detail[1] = ENOTSUP; t.detail[2] = 0; });
        return ENOTSUP;
    }
    static const struct {uint32_t what, bit;} need[] = {{1, L1}, {2, L2a}, {3, L3}, {24, L2b}};
    for (const auto &n : need) {
        if ((passed() & n.bit) || (n.what == 24 && l.lanes != 4)) continue;
        gOut->late = false;
        const int error = !landed() ? EAGAIN : level(n.what, l.orientation);
        if (!error) continue;
        if (!gOut->sealed && (gOut->late || error == EAGAIN || error == EBUSY || error == BR_GUARD_NOBODY)) return EAGAIN;
        WUJI_LOG("wuji dp: out: automatic: level %u does not pass (%d): no monitor is lit, until a 6 is written again\n", n.what, error);
        told([=](Told &t) { if (!t.error) { t.error = "a level does not pass"; t.detail[0] = n.what; t.detail[1] = static_cast<uint32_t>(error); t.detail[2] = 0; } });
        return error;
    }
    return 0;
}
int always() {
    struct wuji_dp_link seen = {}, done = {};
    uint64_t since = 0, ask = 0;
    uint32_t wait = kAskMs;
    int error = 0;
    gOut->always = true;
    rests();
    WUJI_LOG("wuji dp: out: automatic: a monitor lights up when it is plugged in\n");
    answer(0);
    while (!error && !gOut->cancel && !gOut->sealed) {
        if (since) IOSleep(kWatchMs);
        else wuji_nap(32, kIdleMs, 4 * kIdleMs);
        if (gOut->cancel) break;
        if (nowMs() >= ask) {                    // the battery's channel comes late in a boot, and may go and come back
            const int off = wuji_dp_command(1);
            wait = !off || off == EALREADY || off == ENXIO || off == EBUSY ? kAskMs : wait * 2 < kAskMostMs ? wait * 2 : kAskMostMs;   // the others say so in the log
            ask = nowMs() + (off == EBUSY ? kBusyAskMs : wait);
        }
        if (!plugIn(&seen, &since) || (done.hpd && sameLink(seen, done)) || gOut->quiet || !wuji_display_on() || !rouse()) continue;
        struct wuji_dp_link active = seen;
        gOut->negotiatedLanes = seen.lanes;
        if (active.lanes > 2 && !gOut->allow4Lane) {
            WUJI_LOG("wuji dp: out: automatic: clamping %u-lane plug to safe 2-lane DP (set wuji-dp-4lane=1 for 4-lane)\n", active.lanes);
            active.lanes = 2;
        }
        if (active.pins >= 3) error = checks(active);   // whether the monitor stays meanwhile does not matter to them
        if (!error) {
            gOut->link = active;
            done = seen;
            gOut->linked = true;
            const int result = session(5, false);
            done = gOut->link;
            done.lanes = gOut->negotiatedLanes;
            WUJI_LOG("wuji dp: out: the monitor's turn is over: result %d\n", result);
            gOut->linked = false;
            since = 0;
        } else if (error == EAGAIN) {
            IOSleep(1000);
            error = 0;
        }
        rests();
    }
    return error;
}

// ---- 32 and 33: the GPU copies the first page to the second ----
// It may write both of them until it says that it is through. If it does not, nothing is put back, nothing given up and nobody waited for, and `held` keeps
// every command but 0 away until the next boot; the built-in screen goes off and on as ever.
struct {
    bool passed, held;                           // 32 has, in this boot; held: under the lock, as the text
    uint32_t seed;
    size_t at;
    char said[1000];                             // a line for each size, or pace
} gCopy;
int stop(int error, const char *why, uint32_t a = 0, uint32_t b = 0) { gOut->out.fail(why, static_cast<uint32_t>(error), a, b); return error; }
int through(int error) {
    drained();
    if (error == ETIMEDOUT) told([](Told &) { gCopy.held = true; });
    return !error ? 0 : stop(error, gCopy.held ? "the GPU is not through with the picture memory: no output in this boot any more" : error == EIO ? "the GPU has reported a fault" : "the GPU did not take the commands");
}
// Three words of each page. All of them are kept, then written, before one is read again, as in blocks().
int probe() {
    uint64_t at[6];
    uint32_t was[6], mark[6], wrong = 0, left = 0;
    auto word = [&at](unsigned i) -> volatile uint32_t & { return reinterpret_cast<volatile uint32_t *>(gOut->block[i / 3].to)[at[i] % kLowBytes / 4]; };
    for (unsigned i = 0; i < 6; ++i) {
        at[i] = i / 3 * static_cast<uint64_t>(kLowBytes) + (i % 3 == 2 ? kLowBytes - 4 : i % 3 * (kLowBytes / 2));
        was[i] = word(i);
        mark[i] = was[i] ^ (i + 1) * 0x9e3779b1u;
    }
    const int error = through(wuji_gpu_words(at, mark, 6));
    if (gCopy.held) return error;
    for (unsigned i = 0; i < 6; ++i) wrong += word(i) != mark[i];
    for (unsigned i = 0; i < 6; ++i) word(i) = was[i];
    drained();
    for (unsigned i = 0; i < 6; ++i) left += word(i) != was[i];
    return error ? error : wrong || left ? stop(EIO, "not every word came from the GPU, or went back", wrong, left) : 0;
}
// The first BYTES of the first page and all of the second. Before a copy: a pattern in which no two pixels are the same, another one each time, and its
// opposite in the second page. After it: the pattern in both, and the opposite still there behind it. false: called off.
bool pages(bool write, uint32_t bytes, uint32_t &wrong, uint32_t &first) {
    for (unsigned page = 0; page < 2; ++page) for (uint32_t i = 0; i < (page ? kLowBytes : bytes) / 8; ++i) {
        if (!(i & 0x3ffff) && !stay()) return false;   // every 2 MiB
        volatile uint64_t &m = reinterpret_cast<volatile uint64_t *>(gOut->block[page].to)[i];
        const uint64_t is = (i * 2 * 0x9e3779b1u ^ gCopy.seed) | static_cast<uint64_t>((i * 2 + 1) * 0x9e3779b1u ^ gCopy.seed) << 32;
        const uint64_t want = page && (write || i >= bytes / 8) ? ~is : is;
        if (write) m = want;
        else if (m != want && !wrong++) first = gOut->block[page].at + i * 8;
    }
    drained();
    return true;
}
uint64_t nowUs() { uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000; }
int less(const void *a, const void *b) { return static_cast<int>(*static_cast<const uint32_t *>(a) - *static_cast<const uint32_t *>(b)); }
// HZ turns a second for 10 s, or one. A turn whose time is over before the one before it is done is left out, not made up for.
int round(uint32_t w, uint32_t h, uint32_t hz) {
    const uint32_t turns = hz ? hz * 10 : 1;
    uint32_t done = 0, missed = 0, wrong = 0, first = 0;
    uint32_t *const us = static_cast<uint32_t *>(IOMallocData(3 * turns * sizeof(uint32_t)));   // on the GPU; from the submission until it is through; from the turn
    if (!us) return stop(ENOMEM, "no memory for the times");
    int error = 0;
    gCopy.seed += 0x6b43a9b5;
    bool go = pages(true, w * h * 4, wrong, first);
    const uint64_t begun = nowUs();
    for (uint32_t n = 0; go && !error && n < turns; ++n) {
        const uint64_t due = begun + (hz ? (n + 1) * 1000000ull / hz : 0), now = nowUs();
        if (done && now > due) { ++missed; continue; }
        uint64_t deadline;
        clock_interval_to_deadline(static_cast<uint32_t>(due > now ? due - now : 0), NSEC_PER_USEC, &deadline);
        clock_delay_until(deadline);
        if (!(go = stay())) break;
        const uint64_t from = nowUs();
        if ((error = through(wuji_gpu_copy(w, h, us + done)))) break;
        if (!us[done]) error = stop(EIO, "the GPU has not said how long it took", n);
        us[turns + done] = static_cast<uint32_t>(nowUs() - from);
        us[2 * turns + done++] = static_cast<uint32_t>(nowUs() - due);
    }
    if (!error && (!go || !pages(false, w * h * 4, wrong, first))) error = stop(EAGAIN, "called off, or the screen is dark");
    if (!error && wrong) error = stop(EIO, "the second page is not the first one", wrong, first);
    if (!error) {
        for (unsigned i = 0; i < 3; ++i) qsort(us + i * turns, done, sizeof *us, less);
        auto of = [=](unsigned i, uint32_t percent) { return us[i * turns + (done * percent + 99) / 100 - 1]; };
        char *const line = gCopy.said + gCopy.at;
        told([&](Told &) { gCopy.at += static_cast<size_t>(scnprintf(line, sizeof gCopy.said - gCopy.at, "copy=%ux%u@%u from_ms=%u turns=%u missed=%u done=%u gpu_us=%u/%u/%u fence_us=%u/%u/%u turn_us=%u\n",
            w, h, hz, static_cast<uint32_t>(begun / 1000), turns, missed, done, of(0, 50), of(0, 95), of(0, 100), of(1, 50), of(1, 95), of(1, 100), of(2, 95))); });
        WUJI_LOG("wuji dp: out: %s", line);
    }
    IOFreeData(us, 3 * turns * sizeof(uint32_t));
    return error;
}
int copies(uint32_t what) {
    static const uint32_t todo[2][4][3] = {{{3840, 2160, 0}, {5120, 2880, 0}}, {{3840, 2160, 60}, {3840, 2160, 100}, {5120, 2880, 60}, {3840, 2160, 160}}};
    static const uint64_t at[2] = {kLow[0], kLow[1]};
    const char *why = nullptr;
    const bool may = what == 32 || gCopy.passed;
    fresh();
    int error = !gOut->low ? stop(ENOTSUP, "only with wuji-dp-low=1 and the GPU's driver") : !may ? stop(EPERM, "32 comes first") : level(3);
    if (!error) told([&error](Told &t) { for (const auto &p : t.picture) if (p.pages != 3 || p.wrong || p.unrestored) error = EIO; });
    if (error) stop(error, "level 3");
    state("the GPU copies");
    if (!error) WUJI_LOG("wuji dp: out: next: the GPU writes the picture memory\n");
    if (!error && !landed()) error = stop(EIO, "the log is not on the disk");
    if (!error && (error = wuji_gpu_blocks(at, kLowBytes, &why))) stop(error, why);
    if (!error && !stay()) error = stop(EAGAIN, "called off, or the screen is dark");
    if (!error && what == 32) error = probe();
    for (const auto &t : todo[what == 33]) if (!error && t[0]) error = round(t[0], t[1], t[2]);
    if (what == 32) gCopy.passed = !error;
    if (error) failed(what == 32 ? "32" : "33");
    else WUJI_LOG("wuji dp: out: level %u: good\n", what);
    return error;
}

int run(uint32_t what) {
    gOut->linked = gOut->reserved = gOut->always = false;
    gOut->marks = 0;
    told([](Told &t) { t.error = nullptr; t.mdp = 0; gCopy.at = 0; });
    if (stills(what)) told(unpassed);
    return what == 6 ? always() : what == 32 || what == 33 ? copies(what) : what < 4 || what == 30 || what == 31 ? level(what) : reserve(what);
}
void outThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "wuji dp out");
    for (;;) {
        IOLockLock(gOut->lock);
        while (!gOut->ask) (void)IOLockSleep(gOut->lock, &gOut->ask, THREAD_UNINT);
        const uint32_t what = gOut->ask;
        const uint64_t seq = gOut->requestSeq;
        gOut->ask = 0;
        IOLockUnlock(gOut->lock);
        const int error = run(what);
        IOLockLock(gOut->lock);
        if (!gOut->answered) { gOut->result = error; gOut->answered = true; }
        gOut->completedSeq = seq;
        gOut->working = false;
        gOut->cancel = false;
        gOut->parked = false;
        gOut->resting = false;
        gOut->told.state = gOut->sealed ? "sealed" : "off";
        IOLockWakeup(gOut->lock, &gOut->result, false);
        IOLockUnlock(gOut->lock);
    }
}

int command(uint32_t what) {
    const bool sets = what >= kBig && what <= kBig + 7;
    const uint32_t need = what == 4 ? L1 | L2a : what == 5 || stills(what) ? L1 | L2a | L3 : what == 24 ? L2a : 0;
    if (what > 6 && what != 24 && (what < 30 || what > 33) && !stills(what) && !sets) return EINVAL;
    if (what == 24 && !gOut->allow4Lane) return ENOTSUP;
    uint64_t deadline;
    clock_interval_to_deadline(what ? 60000 : 15000, NSEC_PER_MSEC, &deadline);
    IOLockLock(gOut->lock);
    int error = 0;
    if (!what) {
        if (gOut->working) {
            const uint64_t targetSeq = gOut->requestSeq;
            gOut->cancel = true;
            IOLockWakeup(gOut->lock, &gOut->ask, false);
            while (!error && gOut->completedSeq < targetSeq)
                if (IOLockSleepDeadline(gOut->lock, &gOut->result, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) error = ETIMEDOUT;
        }
    } else if (gOut->sealed || gCopy.held) {
        error = EIO;
    } else if (gOut->working || machineSleeps()) {
        error = EBUSY;
    } else if ((gOut->told.passed & need) != need) {
        error = EPERM;
    } else if (sets) {
        gOut->big = what - kBig;
    } else {
        const uint64_t mySeq = ++gOut->requestSeq;
        gOut->working = true;
        gOut->answered = false;
        gOut->cancel = false;
        gOut->ask = what;
        if (!gOut->threaded) {
            gOut->threaded = true;
            IOLockUnlock(gOut->lock);
            thread_t t;
            const bool good = kernel_thread_start(outThread, nullptr, &t) == KERN_SUCCESS;
            if (good) thread_deallocate(t);
            IOLockLock(gOut->lock);
            if (!good) {
                gOut->threaded = false;
                gOut->working = false;
                gOut->ask = 0;
                gOut->completedSeq = mySeq;
                gOut->result = ENOMEM;
                gOut->answered = true;
                error = ENOMEM;
                IOLockWakeup(gOut->lock, &gOut->result, false);
            }
        }
        if (!error) {
            IOLockWakeup(gOut->lock, &gOut->ask, false);
            while (!error && !gOut->answered)
                if (IOLockSleepDeadline(gOut->lock, &gOut->result, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) error = ETIMEDOUT;
            if (!error) error = gOut->result;
        }
    }
    IOLockUnlock(gOut->lock);
    return error;
}
size_t text(char *to, size_t room) {
    IOLockLock(gOut->lock);
    const Told t = gOut->told;
    const uint32_t big = gOut->big;
    const int copied = static_cast<int>(gCopy.at);   // whole lines: more only go behind them
    IOLockUnlock(gOut->lock);
    size_t at = 0;
    const uint32_t p = t.passed;
    auto add = [&](const char *format, auto... values) { at += static_cast<size_t>(scnprintf(to + at, room - at, format, values...)); };
    add("state=%s passed=%s%s%s%s%s%s%s%s%s guard=%u\n", t.state ? t.state : "off", p & L1 ? "1 " : "", p & L2a ? "2a " : "", p & L2b ? "2b " : "", p & L3 ? "3 " : "", p & L4 ? "4 " : "", p & L5 ? "5 " : "", p & L46 ? "46 " : "", p & L47 ? "47 " : "", p & L56 ? "56 " : "",
        boot_reset_guard_left(BR_GUARD_DPOUT));
    if (t.error) add("error=%s (%x %x %x)\n", t.error, t.detail[0], t.detail[1], t.detail[2]);
    if (gOut->sealed) add("sealed=%s\n", gOut->out.stuck ? "something did not stop" : "not every register is as it was");
    add("pll two=%x four=%x aux=%x not_restored=%u\n", t.pll & 15, t.pll >> 4, t.aux, t.wrong);
    if (t.mdp) add("mdp_khz=%u\n", t.mdp);
    if (big) add("big=%u", big);
    if (big & 4) add(" tried=%u", t.tried);
    if (big) add("%s", "\n");
    if (t.plugs) add("plug=%u pins=%c lanes=%u(neg=%u) %s\nmonitor=%s %04x '%s' modes=%u\n", t.plugs, t.pins + 'A' - 1, t.lanes, t.negotiatedLanes ? t.negotiatedLanes : t.lanes, t.reversed ? "reversed" : "normal", t.maker, t.product, t.name, t.modes);
    if (t.khz) add("stream=%ux%u@%u.%03u lanes=%u mbps=%u tps=%u swing=%u pre=%u bytes=%u underruns=%u relights=%u copy_us=%u underruns_start=%u underruns_still=%u", t.width, t.height, t.mhz / 1000, t.mhz % 1000, t.streamLanes, t.khz / 100, t.tps, t.swing,
                   t.pre, t.bytes, t.underruns, t.relights, __atomic_load_n(&gOut->copyUs, __ATOMIC_RELAXED), __atomic_load_n(&gOut->early[Start], __ATOMIC_RELAXED),
                   __atomic_load_n(&gOut->early[Still], __ATOMIC_RELAXED));
    if (t.khz && t.slices) add(" slices=%u in_step=%u decoder=%02x corrects=%02x", t.slices, t.step & 1, t.dsc, t.fec);
    if (t.khz) add("%s", "\n");
    if (t.sounds) add("sound engine=%x status=%x rate=%x packets=%x levels=%x source=%x\n", t.sound[0], t.sound[1], t.sound[2], t.sound[3], t.sound[4], t.sound[5]);
    for (unsigned i = 0; t.runs && i < 2; ++i)
        add("picture=%#x bytes=%u pages=%u wrong=%u unrestored=%u run=%u\n", kLow[i], uint32_t(kLowBytes), t.picture[i].pages, t.picture[i].wrong, t.picture[i].unrestored, t.runs);
    add("%.*s", copied, gCopy.said);
    return at + 1;
}
int handler(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    char line[2048];
    if (!req->newptr) return SYSCTL_OUT(req, line, text(line, sizeof line));
    if (!req->newlen || req->newlen > 3) return EINVAL;
    bzero(line, 4);
    const int error = SYSCTL_IN(req, line, req->newlen);
    if (error) return error;
    uint32_t value = 0;
    unsigned digits = 0;
    for (; line[digits] >= '0' && line[digits] <= '9'; ++digits) value = value * 10 + static_cast<uint32_t>(line[digits] - '0');
    return !digits || line[digits] ? EINVAL : command(value);
}
struct sysctl_oid gDpoutOid;
}  // namespace

// ---- for the others ----
extern "C" int wuji_dpout_quiesce(uint32_t ms) {
    if (!gOut) return 0;
    uint64_t deadline;
    clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
    IOLockLock(gOut->lock);
    gOut->quiet = true;
    IOLockWakeup(gOut->lock, &gOut->ask, false);
    while (gOut->busy) if (IOLockSleepDeadline(gOut->lock, &gOut->busy, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) break;
    const bool stopped = !gOut->busy;
    gOut->quiet = stopped;
    IOLockUnlock(gOut->lock);
    return stopped ? 0 : ETIMEDOUT;
}
extern "C" void wuji_dpout_resume(void) {
    if (!gOut) return;
    IOLockLock(gOut->lock);
    gOut->quiet = false;
    IOLockUnlock(gOut->lock);
}
extern "C" bool wuji_dpout_busy(void) {
    if (!gOut) return false;
    IOLockLock(gOut->lock);
    const bool busy = (gOut->working && !gOut->resting) || gOut->busy;
    IOLockUnlock(gOut->lock);
    return busy;
}

extern "C" bool wuji_dpout_tick(struct wuji_dpout_tick *t) {
    if (!gOut) return false;
    IOLockLock(gOut->flip);
    const bool on = gOut->scanning;
    if (on) {
        const Out &o = gOut->out;
        t->free = flippedLocked();
        t->frame = rd(Mdss, Out::Intf0 + Out::IntfFrame);
        const uint32_t lines = Out::vtotal(o.mode), line = rd(Mdss, Out::Intf0 + Out::IntfLine);
        t->next_ns = (line < lines ? lines - line : lines) * o.lineNs + 150000;
    }
    IOLockUnlock(gOut->flip);
    return on;
}
extern "C" int wuji_dpout_show(const uint32_t *picture, uint32_t w, uint32_t h) {
    if (!gOut) return ENXIO;
    IOLockLock(gOut->flip);
    const DpTimingMode &m = gOut->out.mode;
    const bool misfit = gOut->scanning && (w != m.hdisplay || h != m.vdisplay);
    const int error = !gOut->scanning || misfit ? ENXIO : flippedLocked() ? 0 : EBUSY;
    __atomic_store_n(&gOut->misfit, misfit, __ATOMIC_RELAXED);
    if (!error) {
        const unsigned page = !gOut->page;
        const uint64_t from = mach_absolute_time();
        for (uint32_t y = 0; y < h; ++y) paintRow(pageRow(page, y), picture + static_cast<size_t>(y) * w, w, gOut->out.bytes);
        drained();
        uint64_t ns;
        absolutetime_to_nanoseconds(mach_absolute_time() - from, &ns);
        if (ns / 1000 > gOut->copyUs) __atomic_store_n(&gOut->copyUs, static_cast<uint32_t>(ns / 1000), __ATOMIC_RELAXED);
        showLocked(page);
        gOut->drawn = true;
    }
    IOLockUnlock(gOut->flip);
    return error;
}
extern "C" void wuji_dpout_mode(uint32_t index) {
    if (!gOut) return;
    IOLockLock(gOut->lock);
    gOut->want = index;
    gOut->wanted = nowMs();
    uint64_t &before = gOut->changed[gOut->changes++ % kChanges];   // the change so many before this one
    if (before && gOut->wanted - before <= kChangesMs) gOut->restless = true;
    before = gOut->wanted;
    gOut->asked = true;
    IOLockUnlock(gOut->lock);
}

extern "C" void wuji_dpout_start(bool automatic) {
    if (gOut) return;
    Dpout *d = static_cast<Dpout *>(IOMallocZero(sizeof(Dpout)));
    if (!d) return;
    d->lock = IOLockAlloc();
    d->flip = IOLockAlloc();
    if (!d->lock || !d->flip) {                  // without it, as without the boot-arg
        if (d->lock) IOLockFree(d->lock);
        if (d->flip) IOLockFree(d->flip);
        IOFree(d, sizeof(Dpout));
        return;
    }
    uint32_t low = 0;
    d->low = PE_parse_boot_argn("wuji-dp-low", &low, sizeof low) && low == 1;
    uint32_t fourOk = 0;
    d->allow4Lane = PE_parse_boot_argn("wuji-dp-4lane", &fourOk, sizeof fourOk) && fourOk == 1;
    uint32_t big = 0;
    d->big = !PE_parse_boot_argn("wuji-dp-big", &big, sizeof big) ? d->low ? 7 : 0 : big <= 7 ? big : 0;
    if (d->low) for (unsigned i = 0; i < 2; ++i) d->block[i] = {kLow[i], kLowBytes, 0};
    else d->block[0] = {kTail, kTailBytes, 0};
    __atomic_store_n(&gOut, d, __ATOMIC_RELEASE);   // the standby's worker may be asking already
    gDpoutOid.oid_parent = &sysctl__kern_children;
    gDpoutOid.oid_number = OID_AUTO;
    gDpoutOid.oid_kind = CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2;
    gDpoutOid.oid_name = "wuji_dpout";
    gDpoutOid.oid_handler = handler;
    gDpoutOid.oid_fmt = "A";
    gDpoutOid.oid_descr = "";
    gDpoutOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gDpoutOid);
    if (automatic) (void)command(6);
}
