// SPDX-License-Identifier: BSD-2-Clause-Patent
// The SOCCP of wuji (Lenovo Y700 TB324ZC, SM8850 "canoe"): the always-on processor that runs Qualcomm's battery charger firmware
// (Android's DT: remoteproc-soccp@a3380000, qcom,canoe-soccp-pas; pmic-glink on channel "PMIC_RTR_SOCCP_APPS" with
// qcom,battery-charger, ucsi-glink and altmode-glink). The boot loaders start it and Android only attaches to it; so does this file: it
// never loads or resets the SOCCP and needs no TrustZone, AOSS or RPMh step. Boot argument wuji-battery=1 surveys what the boot stages
// left (SMEM partition and items, the SOCCP's SMP2P state, the GLINK indices) and writes nothing; wuji-battery=2 attaches and brings up
// GLINK so the battery service (WujiBattery.cpp) can talk to the battery manager. wuji-battery=3 is 2, but when the SOCCP does not show
// slave-kernel ready once our SMP2P item exists, it loads and starts it first (WujiSoccpStart.c, Linux's Kaanapali SoCCP PAS start).
//
// Taken over:
//   - UniXNU-sheng's package/AdspProbe.cpp (sheng's audio DSP, SM8550): the windows, SMEM allocation under the TCSR mutex, the survey,
//     SMP2P and GLINK servicing, the IPCC interrupt, the thread and its client API (ShengAdsp.h, unchanged: sheng_adsp_channel and
//     sheng_adsp_send, so the battery client is sheng's). Left out: the DSP start (firmware, PAS, QMP load_state, RPMh votes, handover).
//   - UniXNU-data-a-live's wsl/pandora_adsp.c (PANDORA, the same SoC), its SOCCP link as verified on hardware there (0231, spk1, bat3,
//     bat4): pid 19, SMP2P 617 in / 616 out, IPCC client 13, crash item 656, the ping (soccp_ping), the GLINK indices of the boot
//     loaders' session (gl_start attached: the bat1 lesson) and opening the channel ourselves when the SOCCP does not (bm_step).
//
// Devicetree facts (Android's wuji.dts; every one equal to what pandora_adsp.c hard-codes): smem_region@81d00000 + 0x200000 with hwlocks
// <&tcsr_mutex 3> (syscon@1f40000, stride 0x1000); qcom,smp2p-soccp qcom,smem = <617 616>, remote-pid 19, interrupts and mboxes
// <&ipcc 13 2>; the soccp glink-edge remote-pid 19, mboxes <&ipcc 13 0>; qcom,ipcc@1106000 with SPI 246 (0xf6), level; the SOCCP's
// smem-states put "ping" at master-kernel bit 8 and its "pong" interrupt at slave-kernel bit 9. The GLINK items 478 (descriptor), 479
// (our FIFO) and 480 (the SOCCP's FIFO) are every glink_smem edge's. Neither SMEM nor IPCC is in the RAM wuji.dts gives the kernel
// (only 0x8c0000000 up), so both are mapped as device memory.
//
// Design (sheng's): one kernel thread owns every step and all protocol state. The IPCC interrupt handler only acknowledges, records
// which doorbell rang and wakes the thread; clients register channels and queue sends from any thread, and their callbacks run on this
// thread. Differences, each for a reason given where it is: the doorbells are polled (as pandora before its 0232) when the interrupt
// cannot be attached, turns out silent (timedOut) or boot argument wuji-soccp-irq=0 asks for it; the thread wakes once a second while a
// channel waits to be opened or a send waits, and once a minute otherwise, and then services the link whatever rang.
//
// Not done: the SOCCP's power vote. Android's pas driver also has "wakeup" (master-kernel bit 10, acked on slave-kernel bit 10) and
// "sleep" (bit 9) states; pandora read the battery without them, so they are left alone until a device shows answers stalling.
#include <IOKit/IOLib.h>
#include "WujiLog.h"
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <sys/errno.h>
#include <pexpert/pexpert.h>
extern "C" {
#include "QcomGlink.h"
#include "QcomScm.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
#include "ShengAdsp.h"
}

extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
// [0] stage (see Stage; negative: the step that failed), [1] last error, [2] IPCC passes that took a doorbell, [3] the SOCCP's
// slave-kernel bits (-1 no item), [4] items (bit 0 SMP2P in 617, 1 out 616, 2 GLINK 478, 3 479, 4 480, 8 our partition, 9 global
// partition), [5] the GLINK descriptor the boot stages left: our FIFO's tail | head << 16, [6] the SOCCP's FIFO's tail | head << 16,
// [7] ping: 1 pong, 0 no pong, -1 not sent; | milliseconds << 8, [8] ms from GLINK start to the version agreed, [9] GLINK messages in,
// [10] out, [11] channels up (bit per client) | version agreed << 14 | link broken << 15, [12] channel opens nobody serves, [13] channels
// we opened because the SOCCP did not, [14] doorbells: 1 interrupt, 0 polled, negative: the attach error, [15] doorbells seen: SMP2P |
// GLINK << 16
extern "C" {volatile int32_t wuji_soccp_stats[16]; char wuji_soccp_text[96];}
extern "C" int wuji_soccp_pas_start(void);  // WujiSoccpStart.c
extern "C" void wuji_soccp_pas_stop(void);
extern "C" void wuji_audio_ipcc_doorbell(uint32_t id);  // WujiAudio.cpp

namespace {
enum Stage {StMapped = 1, StSurveyed = 2, StDoorbells = 3, StSmp2p = 4, StPing = 5, StGlink = 6, StChannel = 7, StStart = 8};
// pandora_adsp.c AD_SMEM_PA, AD_SMEM_SIZE, AD_MUTEX_PA, AD_IPCC_PA; wuji's DT agrees (header).
constexpr uint64_t kSmem = 0x81d00000, kSmemSize = 0x200000, kMutex = 0x1f40000 + 3 * 0x1000, kIpcc = 0x1106000;
// pandora_adsp.c SO_PID, SO_ITEM_P2P_IN/OUT, SO_ITEM_CRASH (kaanapali_soccp_resource crash_reason_smem), the edge's IPCC client.
constexpr uint32_t kRemotePid = 19, kItemIn = 617, kItemOut = 616, kItemCrash = 656, kClient = 13;
constexpr uint32_t kItemGlinkDesc = 478, kItemGlinkTx = 479, kItemGlinkRx = 480, kGlinkFifo = 0x4000;
constexpr uint32_t kSpiIpcc = 246;  // wuji DT qcom,ipcc@1106000 interrupts <0 0xf6 4>; pandora's PandoraIpcc.cpp INTID 278
constexpr uint32_t kFatal = 1u << 0, kReady = 1u << 1;
constexpr uint32_t kPing = 1u << 8, kPong = 1u << 9;  // DT smem-states "ping" <&soccp_smp2p_out 8>, interrupt "pong" <&soccp_smp2p_in 9>
constexpr uint32_t kEvSmp2p = 1, kEvGlink = 2, kEvSend = 16;
constexpr unsigned kClients = 4, kQueue = 8;
// pandora's bm.open_by: the SOCCP gets 5 s after GLINK starts to open a channel before we open it.
constexpr uint32_t kOpenByMs = 5000;
// Polled doorbells, as pandora's thread before its interrupt (0232): every millisecond for 30 s after the attach, then every 20 ms.
constexpr uint32_t kFastPollMs = 1, kSlowPollMs = 20, kFastForMs = 30000;

struct Window {IOMemoryMap *map; volatile uint8_t *va;};
bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | cache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
uint32_t rd(const Window &w, uint64_t at) {return *reinterpret_cast<volatile uint32_t *>(w.va + at);}
void wr(const Window &w, uint64_t at, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(w.va + at) = value; __asm__ volatile("dsb sy" ::: "memory");}
void fail(int step, int error) {wuji_soccp_stats[1] = error; wuji_soccp_stats[0] = -step; WUJI_LOG("wuji soccp: step %d failed: %d\n", step, error);}
void stage(int value) {wuji_soccp_stats[0] = value;}
void note(const char *prefix, const char *text) {
    size_t at = 0;
    for (; prefix[at] && at < sizeof wuji_soccp_text - 1; ++at) wuji_soccp_text[at] = prefix[at];
    for (size_t i = 0; text[i] && at < sizeof wuji_soccp_text - 1; ++i) wuji_soccp_text[at++] = text[i];
    wuji_soccp_text[at] = 0;
}
uint64_t msSince(uint64_t t0) {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns); return ns / 1000000;}

Window gSmemW, gMutex, gIpcc;
QcomSmem gSmem;
QcomSmemPartition gPart;
QcomSmp2p gP2p;
int gMasterEntry = -1;
// 5.4 KB: on the heap, not in the kernel's native __DATA (it is full: apfs-105 overlapped a retained segment).
QcomGlink *gGlinkHeap;
#define gGlink (*gGlinkHeap)
bool gGlinkStarted, gAgreedNoted;
uint64_t gGlinkAt, gAttachAt;
unsigned gMode;
int gOpenNow;
volatile uint32_t gPending;

// ---- clients ----
struct Message {uint32_t length, ticket; uint64_t until; uint8_t data[SHENG_ADSP_MAX_MESSAGE];};
struct Lane {Message *queue; uint32_t head, count;};  // kQueue slots
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
constexpr bool kShared = true;    // with WujiPmicGlink.cpp
constexpr unsigned kLanes = SHENG_ADSP_LANES;
#else
constexpr bool kShared = false;
constexpr unsigned kLanes = 1;    // the battery's
#endif
}  // namespace
struct ShengAdspChannel {
    char name[QCOM_GLINK_NAME];
    uint32_t intent_size, intent_count;
    int initiator;
    ShengAdspClient client;
    void *context;
    uint8_t *storage;
    QcomGlinkChannel *glink;
    Lane lane[kLanes];
};
namespace {
ShengAdspChannel gClients[kClients];
uint32_t gClientCount;
IOLock *gClientLock;

void wake(uint32_t bits) {
    __atomic_fetch_or(&gPending, bits, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gPending);
}

// ---- doorbells: acknowledge, record, wake (the interrupt handler, or the thread's poll) ----
void ipccIrq(void *) {
    uint32_t bits = 0;
    for (unsigned n = 0; n < 32; ++n) {
        const uint32_t id = rd(gIpcc, QCOM_IPCC_RECV_ID);
        if (id == QCOM_IPCC_NONE) break;
        wr(gIpcc, QCOM_IPCC_RECV_CLEAR, id);
        // sheng's QCOM_IPCC_CLIENT_LPASS (3) is the ADSP; the SOCCP is client 13 with the same signals (pandora's ed_soccp).
        if (id == qcom_ipcc_id(kClient, QCOM_IPCC_SIGNAL_SMP2P)) bits |= kEvSmp2p;
        else if (id == qcom_ipcc_id(kClient, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvGlink;
        else if ((id >> 16) == QCOM_IPCC_CLIENT_LPASS) wuji_audio_ipcc_doorbell(id);
    }
    if (!bits) return;
    wuji_soccp_stats[2] = wuji_soccp_stats[2] + 1;
    wuji_soccp_stats[15] = wuji_soccp_stats[15] + ((bits & kEvSmp2p) ? 1 : 0) + ((bits & kEvGlink) ? 1 << 16 : 0);
    wake(bits);
}

// Waits for an event up to ms milliseconds; returns the event bits (0: the deadline passed).
uint32_t waitEvents(uint32_t ms) {
    uint32_t bits = __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
    if (bits) return bits;
    assert_wait_timeout((event_t)&gPending, THREAD_UNINT, ms, kMillisecondScale);
    bits = __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
    if (bits) {clear_wait(current_thread(), THREAD_AWAKENED); return bits;}
    thread_block(THREAD_CONTINUE_NULL);
    return __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
}

void ring(uint32_t client, uint32_t signal) {wr(gIpcc, QCOM_IPCC_SEND, qcom_ipcc_id(client, signal));}
void kickGlink(void *) {ring(kClient, QCOM_IPCC_SIGNAL_GLINK_QMP);}
void kickSmp2p() {ring(kClient, QCOM_IPCC_SIGNAL_SMP2P);}

// ---- SMEM helpers (allocation under the TCSR hardware mutex) ----
bool lockSmem() {
    // The mutex is held only for the few writes of one allocation by whichever processor has it; it is tried a bounded number of times.
    for (unsigned i = 0; i < 1000; ++i) {
        wr(gMutex, 0, 1);
        if (rd(gMutex, 0) == 1) return true;
        IODelay(10);
    }
    return false;
}
void unlockSmem() {wr(gMutex, 0, 0);}
int allocItem(uint16_t item, uint32_t size) {
    if (!lockSmem()) return -16;
    const int rc = qcom_smem_alloc(&gSmem, &gPart, item, size);
    unlockSmem();
    return rc == QcomSmemExists ? 0 : rc;
}
volatile uint8_t *item(uint16_t id, uint32_t *size) {
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_find(&gSmem, &gPart, id, &at, &bytes)) return nullptr;
    if (size) *size = bytes;
    return gSmemW.va + at;
}

// After a crash (Opd2515Rproc.cpp dumpCrashReason): 80 ms for the firmware to finish its text, the edge's own partition when the global
// one has no item, and a line even when there is nothing. The survey (crashed false) only looks.
void readCrashReason(bool crashed = true) {
    QcomSmemPartition global;
    uint32_t at = 0, size = 0;
    if (crashed) IOSleep(80);
    if ((qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
         qcom_smem_find(&gSmem, &global, kItemCrash, &at, &size) || !size) &&
        (!crashed || qcom_smem_find(&gSmem, &gPart, kItemCrash, &at, &size)))
        size = 0;
    char text[128];
    size_t n = 0;
    for (; n < sizeof text - 1 && n < size; ++n) {const char c = (char)gSmemW.va[at + n]; if (!c) break; text[n] = c >= 32 && c < 127 ? c : '.';}
    text[n] = 0;
    if (n) {note("crash: ", text); WUJI_LOG("wuji soccp: crash reason \"%s\"\n", text);}
    else if (crashed) WUJI_LOG("wuji soccp: crashed without a reason\n");
}

// ---- the survey (wuji-battery=1 and the first step of 2): reads only ----
// sheng's survey without the AOSS and RSC words; with the GLINK descriptor the boot stages left (pandora logged it before gl_start).
void survey() {
    int32_t bits = 0;
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, kRemotePid, &gPart)) {
        bits |= 1 << 8;
        const uint16_t ids[5] = {kItemIn, kItemOut, kItemGlinkDesc, kItemGlinkTx, kItemGlinkRx};
        for (unsigned i = 0; i < 5; ++i) if (item(ids[i], nullptr)) bits |= 1 << i;
    }
    QcomSmemPartition global;
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global)) bits |= 1 << 9;
    wuji_soccp_stats[4] = bits;
    wuji_soccp_stats[3] = -1;
    if (volatile uint8_t *in = item(kItemIn, nullptr)) {
        QcomSmp2p view = {};
        view.in = reinterpret_cast<volatile uint32_t *>(in);
        view.local_pid = 0; view.remote_pid = kRemotePid;
        const int check = qcom_smp2p_check_in(view.in, 0, kRemotePid);
        const int index = check ? -1 : qcom_smp2p_find_in(&view, "slave-kernel");
        if (index >= 0) wuji_soccp_stats[3] = (int32_t)qcom_smp2p_in_value(&view, index);
        // apfs-90 logged sk -1 with item 617 present: the header words tell a SOCCP that never wrote its item (magic 0) from one with
        // other pids or no "slave-kernel" entry yet (its first entry name follows the 5 header words: magic, version, pids, counts,
        // flags; QcomSmp2p.c W_ENTRY).
        WUJI_LOG("soccp: smp2p in %08x %08x %08x %08x flags %08x check %d entry %d %.16s\n", view.in[0], view.in[1], view.in[2],
              view.in[3], view.in[4], check, index, check ? "" : (const char *)(view.in + 5));
    }
    uint32_t dsize = 0;
    volatile uint8_t *desc = item(kItemGlinkDesc, &dsize);
    if (desc && dsize >= 16) {
        const volatile uint32_t *d = reinterpret_cast<const volatile uint32_t *>(desc);
        wuji_soccp_stats[5] = (int32_t)((d[0] & 0xffff) | (d[1] & 0xffff) << 16);
        wuji_soccp_stats[6] = (int32_t)((d[2] & 0xffff) | (d[3] & 0xffff) << 16);
    }
    readCrashReason(false);
    WUJI_LOG("soccp: survey items %#x sk %#x ours %#x theirs %#x\n", (unsigned)bits,
          (unsigned)wuji_soccp_stats[3], (unsigned)wuji_soccp_stats[5], (unsigned)wuji_soccp_stats[6]);
}

// ---- events ----
uint32_t gSlave;
bool gStartedByUs;  // WujiSoccpStart.c reset the SOCCP: GLINK starts as for any remote we start (qcom_glink_init's zero indices)
void serviceSmp2p() {
    if (!gP2p.out) return;  // survey only: our item was never made
    if (!gP2p.in) {
        if (volatile uint8_t *in = item(kItemIn, nullptr)) gP2p.in = reinterpret_cast<volatile uint32_t *>(in);
        else return;
    }
    uint32_t value = 0, changed = 0;
    if (qcom_smp2p_service(&gP2p, "slave-kernel", &value, &changed)) kickSmp2p();
    gSlave = value;
    wuji_soccp_stats[3] = (int32_t)value;
    if (changed) WUJI_LOG("wuji soccp: slave-kernel %#x (changed %#x)\n", value, changed);
    if ((changed & value & kFatal)) readCrashReason();
    // No handover: the SOCCP was never ours to start, so there are no proxy votes to drop.
}

void applyClients();
void pumpSends();
void forceOpens();
void tellLosses();
unsigned clients();
void serviceGlink() {
    if (!gGlinkStarted) return;
    if (!gGlink.rx.data) {
        uint32_t size = 0;
        if (volatile uint8_t *rx = item(kItemGlinkRx, &size)) qcom_glink_set_rx(&gGlink, rx, size);
    }
    qcom_glink_poll(&gGlink);
    tellLosses();
    forceOpens();
    pumpSends();
    uint32_t up = 0;
    for (unsigned i = 0, n = clients(); i < n; ++i) if (gClients[i].glink && gClients[i].glink->up) up |= 1u << i;
    wuji_soccp_stats[9] = (int32_t)gGlink.rx_messages;
    wuji_soccp_stats[10] = (int32_t)gGlink.tx_messages;
    wuji_soccp_stats[11] = (int32_t)(up | (uint32_t)gGlink.version_agreed << 14 | (uint32_t)gGlink.broken << 15);
    wuji_soccp_stats[12] = (int32_t)gGlink.unknown_opens;
    if (gGlink.unknown_opens && strncmp(wuji_soccp_text, "crash: ", 7)) note("open: ", gGlink.unknown_names);
    if (gGlink.version_agreed && !gAgreedNoted) {
        gAgreedNoted = true;
        wuji_soccp_stats[8] = (int32_t)msSince(gGlinkAt);
        WUJI_LOG("wuji soccp: GLINK version agreed after %d ms\n", wuji_soccp_stats[8]);
    }
    if (up && wuji_soccp_stats[0] >= StGlink) stage(StChannel);
}
void service(uint32_t bits) {
    if (bits & (kEvSmp2p | kEvGlink)) serviceSmp2p();
    if (bits & (kEvGlink | kEvSend)) {applyClients(); serviceGlink();}
}
bool gIrq;
// A wait that ran out with the interrupt on: a doorbell latched in RECV_ID that no interrupt took means the line is attached but never
// delivered (wuji has not used the IPCC interrupt yet; under Gunyah it is a virtual line), and the thread polls from then on. A real
// interrupt racing this look can also trip it; polling still works, it only costs wake-ups. Returns what the look found.
uint32_t timedOut() {
    if (!gIrq) return 0;
    const int32_t seen = wuji_soccp_stats[2];
    ipccIrq(nullptr);
    if (wuji_soccp_stats[2] != seen) {
        gIrq = false;
        wuji_soccp_stats[14] = -2;
        WUJI_LOG("soccp: doorbell without irq: polling\n");
    }
    return __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
}
// Runs events until done() holds or ms pass; returns done(). sheng waited for the deadline itself; here at most 20 ms at a time (the
// interrupt may be silent, timedOut), or 1 ms when polled.
template <typename F> bool waitUntil(uint32_t ms, F done) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!done()) {
        if (mach_absolute_time() >= deadline) return done();
        if (!gIrq) ipccIrq(nullptr);
        uint32_t bits = waitEvents(gIrq ? 20 : kFastPollMs);
        if (!bits) bits = timedOut() | kEvSmp2p | kEvGlink;
        service(bits);
    }
    return true;
}

// ---- client glue (SOCCP thread side) ----
unsigned clients() {return __atomic_load_n(&gClientCount, __ATOMIC_ACQUIRE);}
bool any(const Lane &q) {
    IOLockLock(gClientLock);
    const bool some = q.count != 0;
    IOLockUnlock(gClientLock);
    return some;
}
// The next message: out, or given up. One lock from the look at the queue to the FIFO: what sheng_adsp_cancel has taken back is not
// written, and what it no longer finds is. false: nothing there, or no room for it yet.
bool next(ShengAdspChannel &c, Lane &q, bool down) {
    IOLockLock(gClientLock);
    if (!q.count) {IOLockUnlock(gClientLock); return false;}
    const Message &m = q.queue[q.head];
    const uint32_t ticket = m.ticket;
    const int result = m.until && mach_absolute_time() >= m.until ? SHENG_ADSP_LATE : down ? SHENG_ADSP_DOWN : SHENG_ADSP_SENT;
    const bool gone = result || qcom_glink_send(&gGlink, c.glink, m.data, m.length) == QcomGlinkOk;
    if (gone) {q.head = (q.head + 1) % kQueue; q.count--;}
    IOLockUnlock(gClientLock);
    if (gone && ticket && c.client.sent) c.client.sent(c.context, ticket, result);
    return gone;
}
// What was asked for over one connection does not go out over the next: this thread, which alone sends, empties the queues at every change,
// so a message in a queue is one of the connection there is. The clients ask again when they hear that it is up.
void empty(ShengAdspChannel &c) {
    for (Lane &q : c.lane) while (next(c, q, true)) {}
}
uint32_t gLossesTold;
void clientState(void *context, QcomGlinkChannel *, int up) {
    ShengAdspChannel *c = static_cast<ShengAdspChannel *>(context);
    WUJI_LOG("wuji soccp: channel %s %s\n", c->name, up ? "up" : "down");
    if (kShared && up) empty(*c);
    if (kShared && !up && gGlink.dropped != gLossesTold && c->client.lost) c->client.lost(c->context);   // tellLosses would come too late
    if (c->client.state) c->client.state(c->context, up);
    if (kShared && !up) empty(*c);
}
// The library throws a message away that does not fit where it says it goes, and stops for good when the FIFO makes no sense: whoever waits
// for an answer, or keeps what he was told, has to know. A stopped link is a channel that has gone.
void tellLosses() {
    static bool broken;
    uint32_t &dropped = gLossesTold;
    if (!kShared || broken || (!gGlink.broken && gGlink.dropped == dropped)) return;
    broken = gGlink.broken;
    dropped = gGlink.dropped;
    if (broken) WUJI_LOG("wuji soccp: GLINK HAS STOPPED on a message that makes no sense: %u messages thrown away\n", dropped);
    else if (!(dropped & (dropped - 1))) WUJI_LOG("wuji soccp: GLINK: %u messages thrown away\n", dropped);   // the 1st, 2nd, 4th, 8th
    for (unsigned i = 0, n = clients(); i < n; ++i) {
        ShengAdspChannel &c = gClients[i];
        if (!c.glink || !c.glink->up) continue;
        if (broken) clientState(&c, c.glink, 0);
        else if (c.client.lost) c.client.lost(c.context);
    }
}
void clientReceive(void *context, QcomGlinkChannel *, const uint8_t *data, uint32_t length) {
    ShengAdspChannel *c = static_cast<ShengAdspChannel *>(context);
    if (c->client.receive) c->client.receive(c->context, data, length);
}
void applyClients() {
    if (!gGlinkStarted) return;
    const QcomGlinkClient glue = {clientState, clientReceive};
    IOLockLock(gClientLock);
    for (unsigned i = 0; i < gClientCount; ++i) {
        ShengAdspChannel &c = gClients[i];
        // wuji-soccp-open=1: we open every channel at once (pandora_battery_open).
        if (!c.glink) c.glink = qcom_glink_channel(&gGlink, c.name, c.intent_size, c.intent_count, c.storage, &glue, &c, c.initiator || gOpenNow);
    }
    IOLockUnlock(gClientLock);
}
// pandora's bm_step: the SOCCP opened its channels to the boot loaders and may not open them again for us. kOpenByMs after GLINK started,
// with the version agreed, a channel the SOCCP has not opened is opened by us (the library's own fields for an initiator).
void forceOpens() {
    if (!gGlink.version_agreed || msSince(gGlinkAt) < kOpenByMs) return;
    for (unsigned i = 0, n = clients(); i < n; ++i) {
        QcomGlinkChannel *g = gClients[i].glink;
        if (!g || g->initiator || g->remote_open || g->up) continue;
        g->initiator = 1;
        g->open_sent = 0;
        wuji_soccp_stats[13] = wuji_soccp_stats[13] + 1;
        WUJI_LOG("wuji soccp: the SOCCP did not open %s: opening it\n", g->name);
    }
}
void pumpSends() {
    for (unsigned i = 0, n = clients(); i < n; ++i) {
        ShengAdspChannel &c = gClients[i];
        if (!c.glink || !c.glink->up) continue;
        for (Lane &q : c.lane) while (next(c, q, false)) {}
    }
}

// ---- the attach ----
// sheng's attachIrqs for the SOCCP's two doorbells. Unlike sheng, a failed attach is not fatal: the thread polls RECV_ID as pandora did
// before its interrupt (0232). The doorbells are enabled either way: RECV_ID reports only enabled ones.
void attachIrqs() {
    int rc = -1;
    unsigned useIrq = 1;
    PE_parse_boot_argn("wuji-soccp-irq", &useIrq, sizeof useIrq);
    if (useIrq && armcpu_spi_attach) {
        for (unsigned tries = 0;; ++tries) {  // the GIC driver may not have started yet (as sheng's ButtonProbe found)
            rc = armcpu_spi_attach(32 + kSpiIpcc, false, ipccIrq, nullptr, nullptr, nullptr);
            if (rc != kIOReturnNotReady || tries == 240) break;
            IOSleep(250);
        }
    }
    const uint32_t enable[4] = {
        qcom_ipcc_id(kClient, QCOM_IPCC_SIGNAL_SMP2P),
        qcom_ipcc_id(kClient, QCOM_IPCC_SIGNAL_GLINK_QMP),
        qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P),
        qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP),
    };
    for (uint32_t id : enable) wr(gIpcc, QCOM_IPCC_RECV_ENABLE, id);
    gIrq = rc == 0;
    wuji_soccp_stats[14] = gIrq ? 1 : rc == -1 ? 0 : rc;  // -1: not tried
    WUJI_LOG("wuji soccp: doorbells %s (attach %#x)\n", gIrq ? "by interrupt" : "polled", (unsigned)rc);
}

// pandora's p2p_setup: our SMP2P item 616 with "master-kernel" (an item the boot stages left is made fresh, as
// qcom_smp2p_alloc_outbound_item), then the doorbell.
bool startSmp2p() {
    int rc = allocItem(kItemOut, QCOM_SMP2P_ITEM_BYTES);
    uint32_t size = 0;
    volatile uint8_t *out = rc ? nullptr : item(kItemOut, &size);
    if (!out || size < QCOM_SMP2P_ITEM_BYTES) {fail(StSmp2p, rc ? rc : -5); return false;}
    qcom_smp2p_init_out(&gP2p, reinterpret_cast<volatile uint32_t *>(out), 0, kRemotePid);
    gMasterEntry = qcom_smp2p_add_entry(&gP2p, "master-kernel");
    kickSmp2p();
    stage(StSmp2p);
    serviceSmp2p();
    // qcom_pas_attach: a running SOCCP shows ready and no fatal.
    WUJI_LOG("wuji soccp: slave-kernel %#x at attach (%s)\n", gSlave, (gSlave & kFatal) ? "FATAL" : (gSlave & kReady) ? "ready" : "not ready");
    return true;
}

// pandora's soccp_ping (Android's adsp_attach -> ping_subsystem): the ping bit of master-kernel (the whole entry written, mask ~0), up to
// 1.5 s for the pong bit of slave-kernel to change, the ping bit cleared. Android panics without a pong; here it is recorded.
void ping() {
    const uint32_t before = gSlave;
    const uint64_t t = mach_absolute_time();
    if (qcom_smp2p_update(&gP2p, gMasterEntry, ~0u, kPing)) kickSmp2p();
    const bool pong = waitUntil(1500, [before] {return ((gSlave ^ before) & kPong) != 0;});
    if (qcom_smp2p_update(&gP2p, gMasterEntry, kPing, 0)) kickSmp2p();
    const uint64_t ms = msSince(t);
    wuji_soccp_stats[7] = (pong ? 1 : 0) | (int32_t)((ms > 0xffffff ? 0xffffff : ms) << 8);
    WUJI_LOG("soccp: ping %s %llu ms sk %#x -> %#x\n", pong ? "pong" : "NO pong", ms, before, gSlave);
    stage(StPing);
}

// sheng's startGlink with pandora's gl_start(attached): qcom_glink_init zeroes our FIFO's head and the SOCCP's FIFO's tail, which holds for
// a remote we start. The SOCCP keeps the indices of the boot loaders' session (pandora bat1: its read index of our FIFO was 8, so a head of
// 0 left no room and VERSION never went out). Our head goes on from the SOCCP's read index (what the boot loaders wrote and it did not read
// is dropped); our read index of its FIFO stays where the boot loaders left it (what it sent them is read now), or skips to its head when
// it cannot be a FIFO position.
bool startGlink() {
    uint32_t dsize = 0, was[4] = {0, 0, 0, 0};
    volatile uint8_t *old = item(kItemGlinkDesc, &dsize);
    if (old && dsize >= 16)
        for (unsigned i = 0; i < 4; ++i) was[i] = reinterpret_cast<const volatile uint32_t *>(old)[i];
    int rc = allocItem(kItemGlinkDesc, 32);
    if (!rc) rc = allocItem(kItemGlinkTx, kGlinkFifo);
    uint32_t size = 0;
    volatile uint8_t *desc = item(kItemGlinkDesc, &dsize), *txf = item(kItemGlinkTx, &size);
    if (rc || !desc || !txf || dsize < 32) {fail(StGlink, rc ? rc : -2); return false;}
    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    // Descriptor words: our FIFO's tail and head, then the SOCCP's FIFO's tail and head.
    const QcomGlinkFifo tx = {&d[1], &d[0], txf, size}, rx = {&d[3], &d[2], nullptr, 0};
    if (!gGlinkHeap && !(gGlinkHeap = static_cast<QcomGlink *>(IOMallocZero(sizeof(QcomGlink))))) {fail(StGlink, -12); return false;}
    qcom_glink_init(&gGlink, tx, rx, kickGlink, nullptr);
    if (old && !gStartedByUs) {
        const bool keep = was[2] < kGlinkFifo && !(was[2] & 7u);
        d[1] = d[0];
        d[2] = keep ? was[2] : d[3];
        __asm__ volatile("dsb sy" ::: "memory");
        WUJI_LOG("soccp: GLINK resumed (%s): ours %u/%u theirs %u/%u\n",
              keep ? "our read index kept" : "their FIFO skipped", d[0], d[1], d[2], d[3]);
    }
    gGlinkAt = mach_absolute_time();
    gGlinkStarted = true;
    stage(StGlink);
    applyClients();
    serviceGlink();
    return true;
}

// wuji-battery=3: qcom_pas_start (WujiSoccpStart.c) with our item 616 already made, then qcom_q6v5_wait_for_start: up to 5 s for
// slave-kernel ready, a fatal bit failing at once; without either, PAS shutdown of both images (qcom_pas_start's unwind). The SOCCP
// is left alone when it shows ready, and when it has written its SMP2P item and GLINK VERSION (a running SOCCP whose ready bit we
// cannot see): a PAS start over a running charger controller is not something to try blind (wuji-soccp-force-start=1 does).
bool start() {
    uint32_t dsize = 0, force = 0;
    PE_parse_boot_argn("wuji-soccp-force-start", &force, sizeof force);
    volatile uint8_t *desc = item(kItemGlinkDesc, &dsize);
    const bool talking = desc && dsize >= 16 && reinterpret_cast<const volatile uint32_t *>(desc)[3] != 0;
    if (talking && !force) {
        WUJI_LOG("soccp: not ready but GLINK has their VERSION: not started (wuji-soccp-force-start=1 starts it)\n");
        return true;
    }
    const int rc = wuji_soccp_pas_start();
    if (rc) {fail(StStart, rc); return false;}
    gStartedByUs = true;
    const uint64_t t = mach_absolute_time();
    const bool came = waitUntil(5000, [] {return (gSlave & (kReady | kFatal)) != 0;});
    WUJI_LOG("soccp: started, slave-kernel %#x after %llu ms\n", gSlave, msSince(t));
    if (!came || (gSlave & kFatal)) {
        readCrashReason();
        wuji_soccp_pas_stop();
        fail(StStart, came ? -14 : -60);
        return false;
    }
    stage(StStart);
    return true;
}

void soccpThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "soccp");
    if (!mapWindow(gSmemW, kSmem, kSmemSize) || !mapWindow(gMutex, kMutex, 0x1000) || !mapWindow(gIpcc, kIpcc, 0x1000)) {
        fail(StMapped, -12);
        return;
    }
    gSmem = {gSmemW.va, (uint32_t)kSmemSize};
    stage(StMapped);
    survey();
    stage(StSurveyed);
    if (gMode < 2) return;
    if (!(wuji_soccp_stats[4] & (1 << 8))) {fail(StSmp2p, -19); return;}  // no apps-SOCCP partition: nothing to attach to
    gAttachAt = mach_absolute_time();
    attachIrqs();
    stage(StDoorbells);
    if (!startSmp2p()) return;
    if (gMode >= 3 && !(gSlave & kReady) && !start()) return;
    ping();
    if (!startGlink()) return;
    // From here on the thread answers doorbells and client sends. With the interrupt it sleeps until one comes, but at most a second
    // while a send waits for an intent or FIFO room, an intent or the answer to a CLOSE for FIFO room, or a channel to be opened, and a minute
    // otherwise (then it services the link whatever rang). Polled, it looks every 1 ms for 30 s after the attach, then every 20 ms.
    for (;;) {
        bool pending = qcom_glink_owes(&gGlink), waiting = false;
        for (unsigned i = 0, n = clients(); i < n; ++i) {
            for (const Lane &q : gClients[i].lane) pending |= any(q);
            waiting |= !gClients[i].glink || !gClients[i].glink->up;
        }
        uint32_t ms = pending || waiting ? 1000 : 60000;
        if (!gIrq) {
            ipccIrq(nullptr);
            ms = msSince(gAttachAt) < kFastForMs ? kFastPollMs : kSlowPollMs;
        }
        uint32_t bits = waitEvents(ms);
        if (!bits) bits = timedOut() | kEvSmp2p | kEvGlink;
        service(bits | (pending || waiting ? kEvSend : 0));
    }
}
}  // namespace

// ShengAdsp.h, as sheng's AdspProbe.cpp implements it for its DSP (unchanged); here the channels are the SOCCP's.
extern "C" ShengAdspChannel *sheng_adsp_channel(const char *name, uint32_t intent_size, uint32_t intent_count, int initiator,
                                                const ShengAdspClient *client, void *context) {
    if (!gClientLock || !name || !client || !intent_size || !intent_count || intent_count > QCOM_GLINK_MAX_LOCAL_INTENTS) return nullptr;
    uint8_t *storage = static_cast<uint8_t *>(IOMallocData((vm_size_t)intent_size * intent_count));
    Message *queue = static_cast<Message *>(IOMallocData(sizeof(Message) * kQueue * kLanes));
    IOLockLock(gClientLock);
    ShengAdspChannel *c = gClientCount < kClients && storage && queue ? &gClients[gClientCount] : nullptr;
    if (c) {
        bzero(c, sizeof *c);
        strlcpy(c->name, name, sizeof c->name);
        c->intent_size = intent_size; c->intent_count = intent_count; c->initiator = initiator;
        c->client = *client; c->context = context; c->storage = storage;
        for (unsigned i = 0; i < kLanes; ++i) c->lane[i].queue = queue + i * kQueue;
        __atomic_store_n(&gClientCount, gClientCount + 1, __ATOMIC_RELEASE);
    }
    IOLockUnlock(gClientLock);
    if (!c) {
        if (storage) IOFreeData(storage, (vm_size_t)intent_size * intent_count);
        if (queue) IOFreeData(queue, sizeof(Message) * kQueue * kLanes);
        return nullptr;
    }
    wake(kEvSend);
    return c;
}

extern "C" int sheng_adsp_send_on(ShengAdspChannel *c, unsigned lane, const void *data, uint32_t length, uint64_t until, uint32_t ticket) {
    if (!c || lane >= kLanes || !data || !length) return -2;
    if (length > SHENG_ADSP_MAX_MESSAGE) return -1;
    IOLockLock(gClientLock);
    Lane &q = c->lane[lane];
    if (q.count == kQueue) {IOLockUnlock(gClientLock); return -1;}
    Message &m = q.queue[(q.head + q.count) % kQueue];
    memcpy(m.data, data, length);
    m.length = length; m.until = until; m.ticket = ticket;
    q.count++;
    IOLockUnlock(gClientLock);
    wake(kEvSend);
    return 0;
}
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
extern "C" int sheng_adsp_cancel(ShengAdspChannel *c, unsigned lane, uint32_t ticket) {
    int found = 0;
    IOLockLock(gClientLock);
    Lane &q = c->lane[lane];
    for (uint32_t i = 0; i < q.count; ++i) {
        Message &m = q.queue[(q.head + i) % kQueue];
        if (found) q.queue[(q.head + i - 1) % kQueue] = m;
        else found = m.ticket == ticket;
    }
    q.count -= (uint32_t)found;
    IOLockUnlock(gClientLock);
    return found;
}
#endif
extern "C" int sheng_adsp_send(ShengAdspChannel *c, const void *data, uint32_t length) {
    return sheng_adsp_send_on(c, SHENG_ADSP_BATTERY, data, length, 0, 0);
}

// WujiBattery.cpp's wuji_battery_start, with its boot argument wuji-battery (1 survey, 2 attach, 3 start if needed and attach), before it registers its channel.
extern "C" void wuji_soccp_probe(unsigned mode) {
    if (!mode || wuji_soccp_stats[0]) return;
    gMode = mode;
    PE_parse_boot_argn("wuji-soccp-open", &gOpenNow, sizeof gOpenNow);
    gClientLock = IOLockAlloc();
    thread_t thread = nullptr;
    if (!gClientLock || kernel_thread_start(soccpThread, nullptr, &thread) != KERN_SUCCESS) {fail(StMapped, -7); return;}
    thread_deallocate(thread);
}

// The machine woke (WujiSleep.cpp): serve the link once whether or not a doorbell was kept.
extern "C" void wuji_soccp_look(void) {
    if (gMode >= 2) wake(kEvGlink | kEvSmp2p | kEvSend);
}
