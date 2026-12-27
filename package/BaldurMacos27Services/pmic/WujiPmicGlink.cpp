// SPDX-License-Identifier: BSD-2-Clause-Patent
// The other two owners on the SOCCP's PMIC GLINK channel (WujiSoccp.cpp; WujiBattery.cpp opened it for owner 0x800a): UCSI (0x800b), what is
// plugged into the two USB-C ports, and altmode (0x800c), the display's plug. macOS builds only. Until a sysctl asks nothing is sent, not
// even an ACK, and nothing is made known: what comes by itself is counted.
//   kern.wuji_typec=1  one read of the UCSI buffer as the firmware left it. Its old MESSAGE_IN belongs to no known port: no port state.
//   kern.wuji_typec=2  the shortest way to the two ports: the necessary notifications, GET_CAPABILITY, GET_CONNECTOR_STATUS of each, and the
//                      ACKs; then, reported apart, what the capabilities allow besides (more notifications, the partners' PDOs). It ends
//                      where something fails.
//   kern.wuji_typec=3  PPM_RESET first, and then that in full, as Android does at every boot: the firmware may feed a device in a port only after it. One
//                      reset each time it is written, and none by itself. Only with nothing in the ports but a computer's cable or a plain charger (barred).
//   kern.wuji_dp=1     PAN_EN; from the moment it is in the FIFO every notice is acknowledged with its own port, on this connection and,
//                      once this command has succeeded, on later ones.
//   kern.wuji_dp=2, 3, 4  the census (WujiPmicGlinkCore.h), reads only: what is always there; the display's clocks; the USB controller's version.
// typec=2, 3 and dp=1 have a battery reading of a new cycle before and after, for the log: without the one before nothing is sent; what the one
// after says is held against nobody, for a plug that comes or goes meanwhile takes the power along.
//
// Threads: the SOCCP's (state, receive, sent, lost), the timer's, the battery's work loop (wuji_pmic_power) and the sysctl callers. One mutex,
// never held over a wait or a register read; WujiSoccp.cpp takes its own inside it and calls back without it. The battery does not see
// these messages and has its own send queue (ShengAdsp.h), so nothing here can hold it up.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <sys/errno.h>
#include "WujiLog.h"
#include "BootResetCore.h"
#include "WujiPmicGlink.h"
#include "WujiSleep.h"
#include "WujiPmicGlinkCore.h"

extern "C" {
vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, uint32_t);   // WujiAudioI2c.c: ml_io_map's cannot be given back
void ml_io_unmap(vm_offset_t, vm_size_t);
int boot_reset_guard(unsigned, uint32_t);                             // BootReset.c
uint32_t boot_reset_guard_left(unsigned);
uint32_t boot_log_ask(void) __attribute__((weak_import));             // BootLog.c
int boot_log_landed(uint32_t) __attribute__((weak_import));
bool wuji_dpout_busy(void) __attribute__((weak_import));              // WujiDp.cpp
extern volatile uint32_t wuji_usb_stats[8] __attribute__((weak_import));   // WujiUsb.cpp; [0] 4: host
}

namespace {
using namespace pmic;
// A UCSI round, from the moment it was asked for; an answer to PAN_EN, from the moment it was in the FIFO.
constexpr uint32_t kRoundMs = 10000, kPollMs = 20, kPowerMs = 12000;
constexpr uint32_t kSendMs = 2000;   // for PAN_EN and an ACK to reach the FIFO
constexpr unsigned kAcks = 16;
enum Kind : uint32_t {KindUcsi = 1, KindEnable = 2, KindAck = 3};   // of a ticket, its low two bits
struct Ack {uint64_t until; uint8_t port;};
struct Counts {uint32_t queued, sent, dropped, answers, notices, odd, last[3];};   // odd: not in this owner's form, or not asked for; type, opcode and length of the last
struct Acks {uint32_t owed, sent, late, overflow, down, queued;};   // owed is the sum of the others and of Pmic::ackCount
struct Pmic {
    IOLock *lock;
    thread_call_t timer;
    ShengAdspChannel *channel;
    bool up, busy;                // busy: a command of a sysctl
    uint32_t connection, ticket;
    Counts ucsi, dp;
    // UCSI, whose answers do not say what they answer: one request at a time. In the send queue, then in the FIFO; what has reached the FIFO
    // is due until its answer or the next connection comes, however long that takes.
    uint32_t asked, opcode, due;  // the ticket in the queue, its opcode; the opcode that is due
    Ucsi round;
    bool trial;                   // kern.wuji_typec=2 is at work: a notice without a port is of its commands
    uint32_t rounds, good;
    uint64_t roundUntil, pollAt;
    struct wuji_typec port[kPorts];
    bool known[kPorts];
    Ucsi look;                    // the last buffer read
    Ucsi told;                    // the last full round, if it was good (ucsiStart)
    uint32_t toldOn;              // its connection
    uint32_t news[6], newsCount;  // the CCIs that told of a port since a full round was last logged
    // DisplayPort
    uint32_t enabling;            // PAN_EN's ticket in the send queue
    bool wanted;                  // again on the next connection
    bool listening;               // this connection's PAN_EN is in the FIFO
    bool waiting, answered, acknowledged;   // for its answer; the answers to ACKs look the same, so only one before the first ACK is its own
    bool suspect;                 // an ACK or a message was lost on this connection: the firmware may have stopped telling
    uint32_t enables, unclear, unsaid;
    uint64_t enableAt, enableUntil, saidAt;
    unsigned said;
    Acks acks;
    Ack ack[kAcks];               // refused by the full send queue
    unsigned ackHead, ackCount;
    Pan last[4];
    bool seen[4], linked;
    uint32_t heard;               // the number (Counts::notices) of the last one of port 0, what the link is of
    struct wuji_dp_link link;
    // battery readings
    struct wuji_power power;
    uint32_t asks;
    Census census;
};
Pmic g;

uint64_t inMs(uint32_t ms) {uint64_t at; clock_interval_to_deadline(ms, kMillisecondScale, &at); return at;}
uint32_t msSince(uint64_t t) {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time() - t, &ns); return (uint32_t)(ns / 1000000);}
bool ready() {return __atomic_load_n(&g.timer, __ATOMIC_ACQUIRE) != nullptr;}   // set last, and the lock before it

// ---- with the lock held ----
void arm() {
    uint64_t at = g.waiting ? g.enableUntil : ~0ull;
    if (g.ackCount && g.ack[g.ackHead].until < at) at = g.ack[g.ackHead].until;
    if (at != ~0ull) thread_call_enter_delayed(g.timer, at);
}
// Its ticket, 0: refused.
uint32_t send(unsigned lane, Kind kind, const uint8_t *data, uint32_t length, uint64_t until) {
    const uint32_t t = ++g.ticket << 2 | kind;
    if (!g.up || !g.channel || sheng_adsp_send_on(g.channel, lane, data, length, until, t)) return 0;
    (lane == SHENG_ADSP_UCSI ? g.ucsi : g.dp).queued++;
    return t;
}
void odd(Counts &n, const uint8_t *m, uint32_t length) {n.odd++; n.last[0] = get32(m + 4); n.last[1] = get32(m + 8); n.last[2] = length;}
// ports: as ucsiPorts
void forget(unsigned ports) {
    for (unsigned i = 0; i < kPorts; ++i) if (g.known[i] && (ports >> i & 1)) {g.known[i] = false; g.port[i].generation++;}
}
void changed(unsigned ports) {forget(ports); g.round.changed |= (uint8_t)ports;}   // what is known, and what a round is about to make known
void unlink() {
    if (!g.linked) return;
    g.linked = false;
    g.link = {g.link.generation + 1, g.link.interrupts, 0, 0, 0, 0, false, g.link.connection + 1};
}
// PAN_EN not again by itself on a later connection, nor on this one while it is still in the queue. In the FIFO at this very moment: `sent` is
// about to say so.
void withdraw() {
    g.wanted = false;
    if (!g.enabling || !sheng_adsp_cancel(g.channel, SHENG_ADSP_DP, g.enabling)) return;
    g.enabling = 0;
    g.dp.dropped++;
    IOLockWakeup(g.lock, &g.enabling, false);
}
void distrust() {g.suspect = true; bzero(g.seen, sizeof g.seen); withdraw(); unlink();}

void request(const uint8_t *out, uint32_t length) {   // what the round wants next
    if (length) {
        g.opcode = get32(out + 8);
        if (!(g.asked = send(SHENG_ADSP_UCSI, KindUcsi, out, length, g.roundUntil))) ucsiEnd(g.round, g.up ? WhyUnsent : WhyDown);
    }
    if (g.round.poll) g.pollAt = inMs(kPollMs);
    IOLockWakeup(g.lock, &g.round, false);
}
void stopRound(Why why) {
    ucsiEnd(g.round, why);
    // Not in the FIFO: it never will be. In it at this very moment: `sent` is about to say so.
    if (g.asked && sheng_adsp_cancel(g.channel, SHENG_ADSP_UCSI, g.asked)) {g.asked = 0; g.ucsi.dropped++;}
    IOLockWakeup(g.lock, &g.round, false);
}
bool acknowledge(uint8_t port, uint64_t until) {
    uint8_t out[kPanBytes];
    if (!send(SHENG_ADSP_DP, KindAck, out, panCommand(out, kPanAck, port), until)) return false;
    g.acks.queued++;
    return true;
}
void retryAcks() {
    while (g.ackCount) {
        const Ack &a = g.ack[g.ackHead];
        if (mach_absolute_time() >= a.until) {g.acks.late++; distrust();}
        else if (!acknowledge(a.port, a.until)) return;
        g.ackHead = (g.ackHead + 1) % kAcks;
        g.ackCount--;
    }
}
void enable(uint64_t until) {
    uint8_t out[kPanBytes];
    g.enabling = send(SHENG_ADSP_DP, KindEnable, out, panCommand(out, kPanEnable, 0), until);
}
void display(const Pan &p) {
    if (p.port != 0) return;
    if (!panDisplay(p) || g.suspect) {unlink(); return;}
    const uint8_t pins = p.state & 0x3f;
    struct wuji_dp_link l = {g.link.generation, g.link.interrupts, p.orientation, pins, panLanes(pins), p.mux, (p.state & 0x40) != 0, g.link.connection};
    if (p.state & 0x80) {l.interrupts++; l.generation++;}
    if (!g.linked || l.orientation != g.link.orientation || l.pins != g.link.pins || l.hpd != g.link.hpd) l.generation++;   // both, with an interrupt
    g.link = l;
    g.linked = true;
}

void tick(thread_call_param_t, thread_call_param_t) {
    IOLockLock(g.lock);
    const bool silent = g.waiting && mach_absolute_time() >= g.enableUntil;
    if (silent) g.waiting = false;
    const uint32_t notices = g.dp.notices, unclear = g.unclear;
    retryAcks();
    arm();
    IOLockUnlock(g.lock);
    if (silent) WUJI_LOG("wuji dp: no answer to PAN_EN confirmed in %u ms (%u notices, %u answers that may be an ACK's); not sent again, still "
                         "listening\n", kRoundMs, notices, unclear);
}

// ---- the commands ----
bool begin(bool channel, int &error) {
    IOLockLock(g.lock);
    error = channel && (!g.up || !g.channel) ? ENXIO : g.busy || wuji_sleep_holds() ? EBUSY : 0;
    if (!error) g.busy = true;
    IOLockUnlock(g.lock);
    return !error;
}
int end(int error) {
    IOLockLock(g.lock);
    g.busy = false;
    IOLockUnlock(g.lock);
    return error;
}
}  // namespace
extern "C" uint32_t wuji_pmic_ask(void) {
    if (!ready()) return 0;
    IOLockLock(g.lock);
    const uint32_t number = ++g.asks;
    IOLockUnlock(g.lock);
    wuji_battery_cycle(number);
    return number;
}
constexpr uint32_t kPowerNeeds = 0xf;   // voltage, current, online, status
extern "C" int wuji_pmic_answered(uint32_t number) {
    if (!number || !ready()) return 0;
    IOLockLock(g.lock);
    // All that the low-battery guard goes by; the status is for the reader.
    const bool in = g.up && g.power.connection == g.connection && g.power.asked >= number, whole = (g.power.valid & 0x7) == 0x7 && g.power.cell;
    IOLockUnlock(g.lock);
    return !in ? 0 : whole ? 1 : -1;
}
extern "C" bool wuji_pmic_idle(void) {
    if (!ready()) return true;
    IOLockLock(g.lock);
    const bool idle = !g.busy && !g.asked && !g.due && !g.waiting && !g.ackCount && !g.enabling && !g.acks.queued;
    IOLockUnlock(g.lock);
    return idle;
}
namespace {
// A battery reading of a cycle that began after this call, on this connection. The work loop does it; this thread waits.
bool freshPower(uint32_t connection, struct wuji_power *out) {
    const uint64_t until = inMs(kPowerMs);
    const uint32_t number = wuji_pmic_ask();
    IOLockLock(g.lock);
    while (g.power.asked < number && g.up && g.connection == connection && mach_absolute_time() < until)
        IOLockSleepDeadline(g.lock, &g.power, until, THREAD_UNINT);
    *out = g.power;
    if (g.power.asked < number || !g.up || g.connection != connection) out->valid = 0;
    IOLockUnlock(g.lock);
    return (out->valid & kPowerNeeds) == kPowerNeeds;
}
void logPower(const char *what, const char *when, const struct wuji_power &p) {
    WUJI_LOG("wuji %s: %s: cycle %u valid %02x: %d mV %d mA online %d status %d usb type %d %d mV %d mA\n", what, when, p.cycle, p.valid,
             p.mv, p.ma, p.online, p.status, p.usb_type, p.usb_mv, p.usb_ma);
}
const char *partnerName(unsigned p) {
    return p == 1 ? "DFP" : p == 2 ? "UFP" : p == 3 ? "cable" : p == 4 ? "cable+UFP" : p == 5 ? "debug" : p == 6 ? "audio" : "none";
}
int portText(char *text, size_t room, unsigned i) {
    struct wuji_typec p = {};
    if (wuji_typec_state(i, &p)) return scnprintf(text, room, "port%u valid 0", i);
    if (!p.connected) return scnprintf(text, room, "port%u valid 1 gen %u empty", i, p.generation);
    return scnprintf(text, room, "port%u valid 1 gen %u partner %s role %s usb %u power %s pd %u mode %u status %08x rdo %08x", i, p.generation,
                     partnerName(p.partner), !p.role_known ? "unknown" : p.host ? "host" : "device", p.usb, p.power_source ? "source" : "sink",
                     p.pd, p.mode, p.status, p.rdo);
}
const char *whyText(Why why) {
    static const char *const words[WhyCount] = {"none", "good", "timeout", "channel down", "not sent", "firmware error",
        "command error", "not supported", "cancelled", "reset by itself", "wrong data length", "no connectors",
        "an old completion stays", "completion makes no sense", "a message was lost", "a change is still to be told of"};
    return words[why];
}
int refused(const char *why) {if (why) WUJI_LOG("wuji typec: no reset: %s\n", why); return EBUSY;}
bool displayOut() {return &wuji_dpout_busy && wuji_dpout_busy();}   // it takes the display's lock: asked before ours is held
// With the lock held: why the policy manager may not be reset now; nullptr: it may. A reset might break a PD contract, a display's link or a device's, and
// Android's log shows only a computer's cable that outlives it. power: the reading right before.
const char *barred(bool display, uint32_t connection, const struct wuji_power *power) {
    if (g.asked || g.due) return "an answer is due";
    if (!g.up || g.connection != connection) return "another connection";
    if (power && (!(power->valid >> 5 & 1) || power->usb_mv > 6000)) return "more than 6 V come in, or nobody knows";
    if (display) return "the display's output is at work";
    if (g.linked) return "a display is plugged";
    if (wuji_usb_stats && wuji_usb_stats[0] == 4) return "USB is host";
    for (unsigned i = 0; i < kPorts; ++i) {
        const struct wuji_typec &p = g.port[i];
        const bool behind = !g.suspect && g.seen[i] && g.last[i].mux;   // altmode tells of a plug before UCSI does
        const char *const why = !g.known[i] ? "a port is not known" : !p.connected ? behind ? "a plug that UCSI does not know of yet" : nullptr :
            p.partner != 1 ? "a device, a dock or a display" : p.power_source ? "the tablet feeds a port" : p.pd ? "USB PD" : p.rdo ? "a PD request" :
            p.status >> 22 & 1 ? "an alternate mode" : nullptr;
        if (why) return why;
    }
    return nullptr;
}
// One round from start to end; the caller's thread does the waiting, for the answers and between two looks. WhyRunning: not begun, an answer
// is still due, or the reset is barred. reset: the reading before it.
Ucsi runRound(bool full, uint32_t connection, const struct wuji_power *reset = nullptr) {
    uint8_t out[kHeader];
    const bool display = reset && displayOut();
    IOLockLock(g.lock);
    const char *const bar = reset ? barred(display, connection, reset) : nullptr;
    if (bar || g.asked || g.due) {IOLockUnlock(g.lock); refused(bar); return Ucsi{};}
    if (reset) {forget(3); g.trial = true;}   // until here they are as they were
    g.rounds++;
    g.roundUntil = inMs(kRoundMs);
    const uint32_t length = ucsiStart(g.round, full, full && !reset && g.told.why == WhyGood && g.toldOn == connection ? &g.told : nullptr, out, reset != nullptr);
    if (full) g.told.why = WhyRunning;   // whoever finds out meanwhile that the PPM has forgotten what it was told says so here
    if (g.connection != connection) ucsiEnd(g.round, WhyDown); else request(out, length);
    while (ucsiRunning(g.round) || g.asked) {
        const uint64_t now = mach_absolute_time();
        if (!ucsiRunning(g.round)) IOLockSleep(g.lock, &g.round, THREAD_UNINT);   // stopRound: `sent` is on its way
        else if (now >= g.roundUntil) stopRound(WhyTimeout);
        else if (g.round.poll && now >= g.pollAt) {g.round.poll = false; request(out, header(out, kOwnerUcsi, kRead));}
        else IOLockSleepDeadline(g.lock, &g.round, g.round.poll && g.pollAt < g.roundUntil ? g.pollAt : g.roundUntil, THREAD_UNINT);
    }
    // It was answered, and then something happened to the link before this thread ran.
    if (!full && g.round.why == WhyGood && (g.suspect || !g.up || g.connection != connection)) g.round.why = g.suspect ? WhyLost : WhyDown;
    const Ucsi u = g.round;
    if (u.looked) g.look = u;
    if (u.why == WhyGood) g.good++;
    uint32_t news[6], newsCount = 0;
    if (full) {
        const bool forgotten = g.told.why != WhyRunning;
        g.told = u; g.toldOn = connection;
        if (forgotten || (!u.brief && u.more != WhyGood)) g.told.why = WhyRunning;
        memcpy(news, g.news, sizeof news); newsCount = g.newsCount;
        memset(g.news, 0, sizeof g.news); g.newsCount = 0;
    }
    IOLockUnlock(g.lock);
    WUJI_LOG("wuji typec: %s %s at step %u: version %04x length %u cci %08x returned %u connectors %u features %x message %08x %08x %08x %08x\n",
             u.brief ? "short round" : u.reset == ResetFound ? "reset round (already reset)" : reset ? "reset round" : full ? "round" : "buffer", whyText(u.why), u.step, u.version, u.bytes ? u.bytes + 16 : 0, u.cci, u.returned, u.ports, u.has,
             u.message[0], u.message[1], u.message[2], u.message[3]);
    if (full) WUJI_LOG("wuji typec: status %08x %08x read %u %u; told of a port %u times: %08x %08x %08x %08x %08x %08x\n", u.at[0].status, u.at[1].status,
                       u.at[0].read, u.at[1].read, newsCount, news[0], news[1], news[2], news[3], news[4], news[5]);
    if (full && u.why == WhyGood && u.more != WhyRunning) WUJI_LOG("wuji typec: besides (more notifications, PDOs; the ports do not depend on it): %s\n", whyText(u.more));
    for (unsigned i = 0; full && i < kPorts; ++i)
        if (u.at[i].pdos) WUJI_LOG("wuji typec: port%u partner's PDOs %08x %08x %08x %08x\n", i, u.at[i].pdo[0], u.at[i].pdo[1],
                                   u.at[i].pdo[2], u.at[i].pdo[3]);
    return u;
}
// The round's ports become known, those that have not changed since they were read. How many are.
unsigned publish() {
    const Ucsi &u = g.round;
    unsigned n = 0;
    for (unsigned i = 0; u.why == WhyGood && i < kPorts; ++i) {
        if (!u.at[i].read || (u.changed >> i & 1)) continue;
        const uint32_t s = u.at[i].status;
        struct wuji_typec &p = g.port[i];
        p = {p.generation + 1, s, u.at[i].rdo, (s >> 19 & 1) != 0, 0, 0, false, false, false, false, false};
        if (p.connected) {
            p.partner = (uint8_t)(s >> 29);
            p.mode = s >> 16 & 7;
            p.pd = p.mode == 3;
            p.power_source = s >> 20 & 1;
            p.host = p.partner == 2 || p.partner == 4;
            p.role_known = p.host || p.partner == 1;
            p.usb = s >> 21 & 1;
        }
        g.known[i] = true;
        ++n;
    }
    return n;
}
int typecRound(bool reset) {
    const bool display = reset && displayOut();
    IOLockLock(g.lock);
    const uint32_t connection = g.connection;
    const char *const bar = reset ? barred(display, connection, nullptr) : nullptr;
    if (bar || g.asked || g.due) {IOLockUnlock(g.lock); return refused(bar);}   // runRound would refuse; the ports known so far stay
    if (!reset) {forget(3); g.trial = true;}
    IOLockUnlock(g.lock);
    struct wuji_power before, after;
    if (!freshPower(connection, &before)) {WUJI_LOG("wuji typec: no new battery reading: nothing sent\n"); return ETIMEDOUT;}
    logPower("typec", reset ? "before the reset" : "before (the ports: unknown)", before);
    const Ucsi u = runRound(true, connection, reset ? &before : nullptr);
    if (u.why == WhyRunning) return EBUSY;
    freshPower(connection, &after);
    logPower("typec", "after", after);
    IOLockLock(g.lock);
    const bool here = g.up && g.connection == connection;
    const unsigned known = here ? publish() : 0, moved = g.round.changed;
    g.trial = false;   // with the lock publish() was called with
    IOLockUnlock(g.lock);
    for (unsigned i = 0; i < kPorts; ++i) {
        char text[160];
        portText(text, sizeof text, i);
        WUJI_LOG("wuji typec: %s%s\n", text, moved >> i & 1 ? " (changed meanwhile)" : "");
    }
    return u.why == WhyTimeout ? ETIMEDOUT : u.why == WhyChange ? EBUSY : u.why != WhyGood ? EIO : known == kPorts ? 0 : EAGAIN;
}
int listen() {
    IOLockLock(g.lock);
    const uint32_t connection = g.connection;
    const int error = g.listening || g.wanted ? EALREADY : g.suspect ? EIO : 0;
    IOLockUnlock(g.lock);
    if (error) return error;
    struct wuji_power before, after;
    if (!freshPower(connection, &before)) {WUJI_LOG("wuji dp: no new battery reading: nothing sent\n"); return ETIMEDOUT;}
    logPower("dp", "before", before);
    IOLockLock(g.lock);
    const uint64_t until = inMs(kSendMs);
    if (g.connection == connection && !g.suspect) enable(until);
    while (g.enabling) {
        if (mach_absolute_time() < until) {IOLockSleepDeadline(g.lock, &g.enabling, until, THREAD_UNINT); continue;}
        withdraw();
        if (g.enabling) IOLockSleep(g.lock, &g.enabling, THREAD_UNINT);
    }
    const bool sent = g.listening && g.connection == connection;
    IOLockUnlock(g.lock);
    if (!sent) {WUJI_LOG("wuji dp: PAN_EN did not get out: given up, not listening\n"); return EAGAIN;}
    WUJI_LOG("wuji dp: PAN_EN sent, listening\n");
    IOSleep(3000);   // for the firmware to do whatever it does with it
    freshPower(connection, &after);
    logPower("dp", "after", after);
    IOLockLock(g.lock);
    const bool here = g.up && g.connection == connection;
    const bool good = here && !g.suspect;
    g.wanted = good;
    IOLockUnlock(g.lock);
    if (good) return 0;
    WUJI_LOG("wuji dp: %s: nothing is made known of the display, and not again by itself\n",
             here ? "listening, but a message or an ACK was lost" : "the channel went away since PAN_EN");
    return EIO;
}

// ---- the census ----
uint32_t gTaken, gReading;   // atomics. A reader says that it reads, then looks whether anybody stops; the other way round there.
const char *partText(unsigned part) {return part == PartUp ? "upstream" : part == PartDisplay ? "display" : "usb";}
const char *regionText(unsigned region) {
    static const char *const words[Regions] = {"gpio 30", "gpio 60", "TCSR reference clock", "GCC USB3 PHY domain", "GCC USB30", "GCC display AHB",
        "DISPCC MDSS domain", "DISPCC branches", "DWC3 id and version"};
    return words[region];
}
const char *clockText(unsigned r) {
    return r == DispAhb ? "disp_ahb" : r == UsbCore ? "core" : r == UsbIface ? "iface" : r == UsbAggr ? "aggr" : r == UsbUtmi ? "utmi" : "sleep";
}
const char *blockText(Block b) {
    static const char *const words[Blocks] = {"not asked for", "complete", "THE GUARD HAS RUN OUT, waiting for the reset",
        "stopped: the log line did not reach the disk", "stopped: not mapped",
        "stopped: not known to stay powered", "skipped: domain off", "skipped: the domain's two words disagree",
        "skipped: domain on, but not held on", "skipped: clock not running", "skipped: held in reset", "skipped: not DWC_usb31"};
    return words[b];
}
int partLine(char *text, size_t room, const Census &c, unsigned part) {
    const Block b = c.part[part];
    if (b <= BlockGuard) return scnprintf(text, room, "census %s: %s", partText(part), blockText(b));
    return scnprintf(text, room, "census %s: %s%s%s, before %s", partText(part), blockText(b), b == BlockClock ? " " : "",
                     b == BlockClock ? clockText(c.clock[part]) : "", regionText(c.region[part]));
}
struct Pages {uint32_t at[3]; vm_offset_t va[3]; unsigned count; bool usb;};
bool censusSay(void *, unsigned region) {
    WUJI_LOG("wuji dp: census: next %s at %#x\n", regionText(region), kRegAt[kRegion[region][1]]);
    if (!&boot_log_ask || !&boot_log_landed) return false;
    const uint32_t ask = boot_log_ask();
    for (unsigned ms = 0; ms < 1200 && !boot_log_landed(ask); ms += 20) IOSleep(20);
    return boot_log_landed(ask);
}
bool censusMap(void *context, uint32_t page) {
    Pages &p = *static_cast<Pages *>(context);
    if (p.usb) return true;   // WujiUsb.cpp's windows, or no permit
    for (unsigned i = 0; i < p.count; ++i) if (p.at[i] == page) return true;
    if (p.count == 3) ml_io_unmap(p.va[--p.count], 0x1000);   // PartUp: a page for each region
    const vm_offset_t va = ml_io_map_unmappable(page, 0x1000, 7 /* VM_WIMG_IO */);
    if (!va) return false;
    p.at[p.count] = page;
    p.va[p.count++] = va;
    return true;
}
bool censusEnter(void *, Part part) {
    __atomic_store_n(&gReading, 1u, __ATOMIC_SEQ_CST);
    if (!__atomic_load_n(&gTaken, __ATOMIC_SEQ_CST) && (part != PartDisplay || wuji_display_on()) && (part != PartUsb || wuji_usb_hold(true))) return true;
    __atomic_store_n(&gReading, 0u, __ATOMIC_SEQ_CST);
    return false;
}
uint32_t censusLoad(void *context, uint32_t at) {
    const Pages &p = *static_cast<Pages *>(context);
    if (p.usb) return wuji_usb_read(at);
    unsigned i = 0;
    while (p.at[i] != (at & ~0xfffu)) ++i;   // mapped before
    const uint32_t value = *reinterpret_cast<volatile uint32_t *>(p.va[i] + (at & 0xfff));
    __asm__ volatile("dsb sy" ::: "memory");
    return value;
}
void censusLeave(void *, Part part) {
    if (part == PartUsb) (void)wuji_usb_hold(false);
    __atomic_store_n(&gReading, 0u, __ATOMIC_SEQ_CST);
}
int runCensus(Part part) {
    if (boot_reset_guard_left(BR_GUARD_DISPLAY)) return EBUSY;   // someone else's
    if (const int error = boot_reset_guard(BR_GUARD_DISPLAY, 60)) return error;
    IOLockLock(g.lock);
    Census c = g.census;
    IOLockUnlock(g.lock);
    Pages pages = {{}, {}, 0, part == PartUsb};
    const CensusAccess access = {censusSay, censusMap, censusEnter, censusLoad, censusLeave, &pages};
    const Block b = census(c, part, access);
    while (pages.count) ml_io_unmap(pages.va[--pages.count], 0x1000);
    const int over = boot_reset_guard(BR_GUARD_DISPLAY, 0);
    if (over) c.part[part] = BlockGuard;
    IOLockLock(g.lock);
    g.census = c;
    IOLockUnlock(g.lock);
    const uint32_t *v = c.value;
    char line[160];
    partLine(line, sizeof line, c, part);
    WUJI_LOG("wuji dp: %s (read %08x)\n", line, c.got);
    if (part == PartUp) {
        const Block phy = c.got >> PhyCfg & 1 ? domain(v[PhyGdsc], v[PhyCfg]) : BlockMap;
        WUJI_LOG("wuji dp: gpio30 %08x io %x gpio60 %08x io %x; ref %08x; PHY domain %08x %08x (%s); disp ahb %08x\n", v[Gpio30], v[Gpio30Io],
                 v[Gpio60], v[Gpio60Io], v[UsbRef], v[PhyGdsc], v[PhyCfg], phy == BlockNone ? "on" : phy == BlockDomain ? "OFF" :
                 phy == BlockConflict ? "ITS TWO WORDS DISAGREE" : "not read", v[DispAhb]);
    }
    if (part == PartUp || part == PartUsb)
        WUJI_LOG("wuji dp: usb30: core %08x iface %08x aggr %08x utmi %08x sleep %08x bcr %08x domain %08x %08x aux %08x %08x pipe %08x rcg %08x; "
                 "id %08x version %08x\n", v[UsbCore], v[UsbIface], v[UsbAggr], v[UsbUtmi], v[UsbSleep], v[UsbBcr], v[UsbGdsc], v[UsbCfg],
                 v[UsbAux], v[UsbAuxCom], v[UsbPipe], v[UsbAuxRcg], v[Dwc3Id], v[Dwc3Version]);
    if (part == PartDisplay)
        WUJI_LOG("wuji dp: dispcc: gcc ahb %08x; MDSS domain %08x %08x mdp %08x rcg %08x %08x link %08x %08x pixel0 %08x aux %08x ahb %08x\n",
                 v[DispAhb], v[MdssGdsc], v[MdssCfg], v[MdpClk], v[MdpRcg], v[MdpSource], v[LinkClk], v[LinkIntf], v[PixelClk], v[DpAux], v[DispccAhb]);
    return over ? over : b == BlockLog ? EIO : b == BlockMap ? ENOMEM : b == BlockPermit ? EAGAIN : 0;
}
}  // namespace

// ---- for whoever stops clocks ----
extern "C" int wuji_clocks_take(uint32_t ms) {
    const uint64_t until = inMs(ms);
    __atomic_add_fetch(&gTaken, 1u, __ATOMIC_SEQ_CST);
    while (__atomic_load_n(&gReading, __ATOMIC_SEQ_CST)) {
        if (mach_absolute_time() >= until) {wuji_clocks_give(); return ETIMEDOUT;}
        IOSleep(1);
    }
    return 0;
}
extern "C" void wuji_clocks_give(void) {__atomic_sub_fetch(&gTaken, 1u, __ATOMIC_SEQ_CST);}

// ---- for whoever switches the middle port over ----
static uint32_t gPort0;
extern "C" int wuji_port0_take(uint32_t ms) {
    const uint64_t until = inMs(ms);
    while (__atomic_exchange_n(&gPort0, 1u, __ATOMIC_ACQUIRE)) {
        if (mach_absolute_time() >= until) return ETIMEDOUT;
        IOSleep(10);
    }
    return 0;
}
extern "C" void wuji_port0_give(void) {__atomic_store_n(&gPort0, 0u, __ATOMIC_RELEASE);}

// ---- from WujiBattery.cpp ----
extern "C" void wuji_pmic_start(void) {
    if (g.lock || !(g.lock = IOLockAlloc())) return;
    __atomic_store_n(&g.timer, thread_call_allocate(tick, nullptr), __ATOMIC_RELEASE);
}
extern "C" void wuji_pmic_channel(ShengAdspChannel *channel) {
    if (!ready()) return;
    IOLockLock(g.lock);
    g.channel = channel;
    IOLockUnlock(g.lock);
}
extern "C" void wuji_pmic_state(int up) {
    if (!ready()) return;
    IOLockLock(g.lock);
    g.up = up != 0;
    if (!up) {
        // Everything of this connection. What is in the send queues comes back through `sent` right after this.
        stopRound(WhyDown);
        g.due = 0;
        forget(3);
        g.listening = g.waiting = g.answered = g.acknowledged = false;
        retryAcks();   // nothing gets out any more; those that were too late before the channel went still count as that
        g.acks.down += g.ackCount;
        g.ackCount = 0;
        unlink();
        bzero(g.seen, sizeof g.seen);
        g.heard = 0;
    } else {
        g.connection++;
        g.suspect = false;
        if (g.wanted) enable(inMs(kSendMs));   // the SOCCP has forgotten us
    }
    IOLockWakeup(g.lock, &g.power, false);
    IOLockUnlock(g.lock);
}
extern "C" void wuji_pmic_lost(void *) {
    if (!ready()) return;
    IOLockLock(g.lock);
    // It may have been the answer, or the news of a port, or of the display. What is due stays due: nobody can tell whether it was that.
    stopRound(WhyLost);
    g.told.why = WhyLost;
    changed(3);
    distrust();
    IOLockUnlock(g.lock);
}
extern "C" void wuji_pmic_sent(void *, uint32_t ticket, int result) {
    if (!ready()) return;
    bool gone = false;
    IOLockLock(g.lock);
    const uint32_t kind = ticket & 3;
    Counts &n = kind == KindUcsi ? g.ucsi : g.dp;
    if (result) n.dropped++; else n.sent++;
    if (kind == KindUcsi && ticket == g.asked) {
        g.asked = 0;
        if (!result) {g.due = g.opcode; IOLockWakeup(g.lock, &g.round, false);}
        else stopRound(result == SHENG_ADSP_LATE ? WhyTimeout : WhyDown);
    } else if (kind == KindEnable && ticket == g.enabling) {
        g.enabling = 0;
        if (!result) {
            g.listening = g.waiting = true;
            g.enables++;
            g.enableAt = mach_absolute_time();
            g.enableUntil = inMs(kRoundMs);
        } else if (result == SHENG_ADSP_LATE) {gone = g.wanted; g.wanted = false;}
        IOLockWakeup(g.lock, &g.enabling, false);
    } else if (kind == KindAck) {
        g.acks.queued--;
        if (!result) {g.acks.sent++; g.acknowledged = true;}
        else if (result == SHENG_ADSP_LATE) {g.acks.late++; distrust();}
        else g.acks.down++;
    }
    retryAcks();   // there is room in the queue now
    arm();
    IOLockUnlock(g.lock);
    if (gone) WUJI_LOG("wuji dp: PAN_EN did not get out on this connection: given up, no longer listening\n");
}
extern "C" bool wuji_pmic_receive(const uint8_t *m, uint32_t length) {
    if (!ready() || length < kHeader) return false;
    const uint32_t owner = get32(m), type = get32(m + 4), opcode = get32(m + 8);
    if (owner != kOwnerUcsi && owner != kOwnerDp) return false;
    Pan p = {};
    bool news = false;
    uint32_t answer = ~0u, unsaid = 0, number = 0;
    IOLockLock(g.lock);
    if (owner == kOwnerUcsi && opcode == kNotify) {
        g.ucsi.notices++;
        const bool good = length == 24 && type == kNotice;
        if (!good) odd(g.ucsi, m, length);
        const uint32_t cci = good ? get32(m + kHeader) : 0;
        // The policy manager also tells that a command of ours is done; without that, and without a port that is ours, it may be either.
        if (cci & kCciReset) g.told.why = WhyReset;
        if (cciPorts(cci)) {
            if (g.newsCount < 6) g.news[g.newsCount] = cci;
            g.newsCount++;
            changed(cciPorts(cci));
        }
        else if (!g.trial || !(cci & kCciFlags)) changed(3);
    } else if (owner == kOwnerUcsi) {
        uint8_t out[kLargest];
        const bool fits = g.due && ucsiFits(g.round, g.due, m, length);
        // First what it says of the ports, whatever becomes of the round; one that is not to be trusted may have said anything.
        if (!fits || (opcode == kRead && get32(m + length - 4))) changed(3);
        else if (opcode == kRead) changed(cciPorts(get32(m + kHeader + 4)));
        if (!fits) odd(g.ucsi, m, length);   // and what is due stays due
        else {
            g.ucsi.answers++;
            g.due = 0;
            if (ucsiRunning(g.round) && mach_absolute_time() >= g.roundUntil) stopRound(WhyTimeout);
            else request(out, ucsiAnswer(g.round, m, length, out));
        }
    } else if ((opcode & 0xff) == kDpNotice) {
        number = ++g.dp.notices;
        const bool good = panParse(m, length, p);
        if (!good) odd(g.dp, m, length);
        if (g.listening && !good) {unlink(); changed(3); bzero(g.seen, sizeof g.seen);}   // it may have been about the display, or a plug that is out
        else if (g.listening) {
            if (!p.mux) changed(ucsiPorts(p.port + 1u));   // nothing is connected there
            if (!p.port) g.heard = g.dp.notices;
            const uint64_t until = inMs(kSendMs);
            g.acks.owed++;
            // In order: behind those that wait already.
            if (g.ackCount || !acknowledge(p.port, until)) {
                if (g.ackCount < kAcks) g.ack[(g.ackHead + g.ackCount++) % kAcks] = {until, p.port};
                else {g.acks.overflow++; distrust();}
            }
            // Eight changes in ten seconds: this thread also gives the receive buffers back.
            if (!g.seen[p.port] || memcmp(&g.last[p.port], &p, sizeof p)) {
                if (!g.said || msSince(g.saidAt) >= 10000) {g.saidAt = mach_absolute_time(); g.said = 0;}
                news = g.said < 8;
                if (news) {g.said++; unsaid = g.unsaid; g.unsaid = 0;} else g.unsaid++;
            }
            g.seen[p.port] = true;
            g.last[p.port] = p;
            display(p);
        }
    } else if (opcode != kDpCommand || type != kRequest || !g.listening) odd(g.dp, m, length);
    else {
        g.dp.answers++;
        // What it looks like is known from nowhere: one without a whole word after the header, or a late one, is seen, but confirms nothing.
        if (g.waiting && !g.acknowledged && length >= kHeader + 4 && mach_absolute_time() < g.enableUntil) {
            g.waiting = false; g.answered = true; answer = msSince(g.enableAt);
        } else if (!g.answered) g.unclear++;
    }
    arm();
    IOLockUnlock(g.lock);
    if (news) WUJI_LOG("wuji dp: notice #%u svid %04x port %u orientation %u mux %u pins %u hpd %u irq %u (%u before it not shown)\n", number, p.svid,
                       p.port, p.orientation, p.mux, p.state & 0x3f, p.state >> 6 & 1, p.state >> 7, unsaid);
    if (answer != ~0u) WUJI_LOG("wuji dp: PAN_EN answered after %u ms (%u bytes)\n", answer, length);
    return true;
}
extern "C" uint32_t wuji_pmic_connection(void) {
    if (!ready()) return 0;
    IOLockLock(g.lock);
    const uint32_t connection = g.connection;
    IOLockUnlock(g.lock);
    return connection;
}
extern "C" void wuji_pmic_power(const struct wuji_power *power) {
    if (!ready()) return;
    IOLockLock(g.lock);
    g.power = *power;
    IOLockWakeup(g.lock, &g.power, false);
    IOLockUnlock(g.lock);
}

// ---- for the USB and display drivers ----
extern "C" int wuji_typec_state(unsigned port, struct wuji_typec *out) {
    if (port >= kPorts || !out) return EINVAL;
    if (!ready()) return ENODATA;
    IOLockLock(g.lock);
    const bool known = g.known[port];
    if (known) *out = g.port[port];
    IOLockUnlock(g.lock);
    return known ? 0 : ENODATA;
}
extern "C" int wuji_dp_link(struct wuji_dp_link *out) {
    if (!out) return EINVAL;
    if (!ready()) return ENODATA;
    IOLockLock(g.lock);
    const bool linked = g.linked;
    if (linked) *out = g.link;
    IOLockUnlock(g.lock);
    return linked ? 0 : ENODATA;
}
extern "C" bool wuji_port0_empty(void) {
    if (!ready()) return false;
    IOLockLock(g.lock);
    const bool empty = g.listening && !g.suspect && g.seen[0] && !g.last[0].mux;
    IOLockUnlock(g.lock);
    return empty;
}

// ---- sysctl ----
extern "C" int wuji_typec_command(int value) {
    if (value < 1 || value > 3) return EINVAL;
    int error = ENXIO;
    if (!ready() || !begin(true, error)) return value == 3 && error == EBUSY ? refused("another command, or the machine's sleep") : error;
    if (value != 1) {
        error = typecRound(value == 3);
        IOLockLock(g.lock);
        g.trial = false;
        IOLockUnlock(g.lock);
        return end(error);
    }
    IOLockLock(g.lock);
    const uint32_t connection = g.connection;
    IOLockUnlock(g.lock);
    const Why why = runRound(false, connection).why;
    return end(why == WhyGood ? 0 : why == WhyRunning ? EBUSY : why == WhyTimeout ? ETIMEDOUT : EIO);
}
extern "C" int wuji_dp_command(int value) {
    if (value < 1 || value > 4) return EINVAL;
    int error = ENXIO;
    if (!ready()) return error;
    if (value == 1) {   // asked every few seconds: with nothing to do it neither waits for a round of the ports nor is in the way of one, or of a sleep
        IOLockLock(g.lock);
        const bool already = g.up && (g.listening || g.wanted);
        IOLockUnlock(g.lock);
        if (already) return EALREADY;
    }
    if (!begin(value == 1, error)) return error;   // the census needs no channel
    return end(value == 1 ? listen() : runCensus(value == 2 ? PartUp : value == 3 ? PartDisplay : PartUsb));
}
extern "C" size_t wuji_typec_text(char *text, size_t room) {
    if (!ready()) return (size_t)scnprintf(text, room, "off\n") + 1;
    size_t at = 0;
    for (unsigned i = 0; i < kPorts; ++i) {
        at += (size_t)portText(text + at, room - at, i);
        at += (size_t)scnprintf(text + at, room - at, "\n");
    }
    IOLockLock(g.lock);
    const Ucsi u = g.look, r = g.round;
    const Counts n = g.ucsi;
    const uint32_t rounds = g.rounds, good = g.good, connection = g.connection, due = g.due;
    const bool up = g.up;
    IOLockUnlock(g.lock);
    at += (size_t)scnprintf(text + at, room - at, "buffer version %04x length %u cci %08x message %08x %08x %08x %08x\n", u.version,
                            u.bytes ? u.bytes + 16 : 0, u.cci, u.message[0], u.message[1], u.message[2], u.message[3]);
    at += (size_t)scnprintf(text + at, room - at, "channel %u connection %u rounds %u good %u last %s besides %s due %x\nqueued %u sent %u "
                            "dropped %u answers %u notices %u odd %u (%x %x %u)\n", up, connection, rounds, good,
                            ucsiRunning(r) ? "running" : whyText(r.why), whyText(r.more), due, n.queued, n.sent, n.dropped, n.answers, n.notices, n.odd,
                            n.last[0], n.last[1], n.last[2]);
    return at + 1;
}
extern "C" size_t wuji_dp_text(char *text, size_t room) {
    if (!ready()) return (size_t)scnprintf(text, room, "off\n") + 1;
    size_t at = 0;
    struct wuji_dp_link l = {};
    if (wuji_dp_link(&l)) at = (size_t)scnprintf(text, room, "link valid 0\n");
    else at = (size_t)scnprintf(text, room, "link valid 1 gen %u pins %c lanes %u orientation %u mux %u hpd %u irqs %u\n", l.generation,
                                'A' + l.pins - 1, l.lanes, l.orientation, l.mux, l.hpd, l.interrupts);
    IOLockLock(g.lock);
    const Counts n = g.dp;
    const Acks a = g.acks;
    const bool listening = g.listening, answered = g.answered, suspect = g.suspect;
    const uint32_t enables = g.enables, unclear = g.unclear, waiting = a.queued + g.ackCount, heard = g.heard;
    const Census c = g.census;
    IOLockUnlock(g.lock);
    at += (size_t)scnprintf(text + at, room - at, "listening %u answered %u unclear %u enables %u suspect %u heard #%u\nqueued %u sent %u dropped %u "
                            "answers %u notices %u odd %u (%x %x %u)\nacks owed %u sent %u late %u overflow %u down %u waiting %u\n", listening, answered,
                            unclear, enables, suspect, heard, n.queued, n.sent, n.dropped, n.answers, n.notices, n.odd, n.last[0], n.last[1],
                            n.last[2], a.owed, a.sent, a.late, a.overflow, a.down, waiting);
    for (unsigned i = 0; i < Parts; ++i) {
        at += (size_t)partLine(text + at, room - at, c, i);
        at += (size_t)scnprintf(text + at, room - at, "\n");
    }
    return at + 1;
}
