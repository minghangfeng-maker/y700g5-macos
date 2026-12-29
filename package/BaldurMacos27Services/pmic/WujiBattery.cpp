// SPDX-License-Identifier: BSD-2-Clause-Patent
// The battery of wuji (Lenovo Y700 TB324ZC, SM8850) as iOS reads it: boot argument wuji-battery=2 (default 0, off; 1 only surveys the
// SOCCP link, WujiSoccp.cpp). An IOPMPowerSource whose values come from Qualcomm's battery manager on the SOCCP over the PMIC GLINK
// channel "PMIC_RTR_SOCCP_APPS" (Android's DT pmic-glink, qcom,subsys-name "soccp", battery-charger "qcom,battery-charger"). wuji has no
// fuel gauge on the I2C buses the main processor drives (Android's DT: only smart amplifiers, redriver, eUSB2 repeater, LED, haptics,
// NFC and camera parts there); the gauge is the PMIC's (pmih010x QBG) and the chargers (two SMB1501, the CPS4061 wireless receiver) sit
// on the SOCCP's own I2C bus (pmic-glink-debug i2c@104), so everything comes from the battery manager.
//
// This is UniXNU-sheng's package/ShengBattery.cpp (its class, work loop, ring, timers, refresh cycle and properties) with its
// Xiaomi-only parts left out: the charger authentication (ShengChargeAuth.c: Xiaomi's PMIC GLINK protocol and keys), the keyboard cover
// write, the USB-C owner (UCSI, QcomDwc3) on the same channel. The message codec is sheng's ShengBattmgr.c with qti_ids (the firmware is
// Qualcomm's numbering, not Xiaomi's; boot argument wuji-battery-qti=0 asks with sheng's ids instead, for the device test). As pandora
// (data-a-live pandora_adsp.c "Only reads go out; charging stays the SOCCP's"), nothing is written by default: sheng's input current
// limit on a computer's port is off unless boot argument usb-sdp-ma=N asks for it.
//
// powerd finds every IOPMPowerSource, reads CurrentCapacity/MaxCapacity, IsCharging, ExternalConnected, voltage, amperage and
// AdapterDetails and listens for the status change message updateStatus sends; the status bar, the lock screen's charging state and
// Settings > Battery follow from that.
//
// Design (sheng's): everything runs on the service's work loop. The SOCCP thread's callbacks only copy a message into a small ring and
// signal an IOInterruptEventSource (no provider: a software event), so that thread never waits for this driver. One request is in flight
// at a time; a 2 s timer gives up on an unanswered one. Battery notifications start a refresh at once, and a 30 s timer refreshes in any
// case (the fields that hardly change, every 20th time, still every 10 min). wuji B1: from the fourth cycle on, a power row ("wuji power:")
// at most every 25 s (powerRow).
//
// wuji b11: the low-battery guard (guardCheck, no wuji-f bit). iPadOS itself only warns (powerd, SpringBoard's low-power alerts); a real
// device relies on its gauge cutting off, and an orderly shutdown is not available here: launchd's halt is held by 0016 and reset by
// 0035, and reboot_kernel's unmount pass is the known vnode_rele_ext panic (wuji 6d639da, aston boot 5, sheng porting.toml). So the
// guard ends the boot the way every wuji boot ends: at "critical" (no external power, discharging, uptime >= 120 s, and <= 3 % with the
// cell below 3800 mV on two refreshes in a row or <= 3450 mV on three), a 60 s grace that external power cancels, then sync (kernel sync(), on its own thread,
// waited for at most 10 s) and 0035's autoreset flag (wuji_autoreset_note_reboot: the autoreset thread flushes the log and does the PSCI
// SYSTEM_RESET2 warm reset 5 s later). Android then shuts down at its own empty point. AtCriticalLevel stays sheng's <= 2 % (publish).
// While the battery is low on battery power the refresh runs every 10 s instead of 30 s. Plugged in, the guard only logs its row.
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include "WujiLog.h"
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
extern "C" {
extern kmod_info_t g_kernel_kmod_info;
void wuji_battery_static_init(void) __asm__("__GLOBAL__sub_I_WujiBattery.cpp");
}
extern "C" {
#include "ShengAdsp.h"
#include "ShengBattmgr.h"
}
#include <sys/errno.h>
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#include "WujiPmicGlink.h"   // the USB-C ports' messages on this channel, and a reading when it asks
#endif

extern "C" void wuji_soccp_probe(unsigned mode);  // WujiSoccp.cpp
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
extern "C" uint32_t wuji_display_transfers(void);     // WujiDisplayStandby.cpp
#else
extern "C" uint32_t wuji_dpu_transfers(void);         // WujiDpu.c
#define wuji_display_transfers wuji_dpu_transfers
#endif
// sheng's statistics words, unchanged: [0] stage (1 class up, 2 channel registered, 3 channel up, 4 published; negative: the step that
// failed), [1] percent, [2] mV, [3] mA, [4] temperature (raw), [5] flags (bit 0 present, 1 external, 2 charging, 3 full, 4 notifications
// enabled), [6] refresh cycles, [7] answers, [8] timeouts | errors << 16, [9] notifications, [10] USB type (raw), [11] full mAh, [12]
// design mAh, [13] cycles, [14] messages dropped (ring full) | ignored << 16, [15] send refusals
extern "C" {volatile int32_t native_battery_stats[16];}
// mach_absolute_time of the last refresh cycle that read the capacity and the temperature; 0: none since the channel came up. The words
// above keep their last values when the channel goes or the firmware stops answering.
extern "C" {volatile uint64_t native_battery_at;}
static volatile uint32_t gQuiet;    // the machine's sleep: 1 asked, no request goes out any more; 2 none is out; 3 over, what came meanwhile is read first
class WujiBattery;
static WujiBattery *volatile gBattery;
// The raw readings behind the values: [0] capacity property (hundredths of a percent), [1] gauge 1 remaining, [2] gauge 1 full, [3] gauge 2
// remaining, [4] gauge 2 full, [5] temperature property, [6] current property (uA, discharge positive), [7] valid field bits, [8] the field
// the last timeout skipped (-1 none)
extern "C" {volatile int32_t native_battery_raw[10];}
// The charger as the firmware reports it (-1 no reading): [0] USB online, [1] USB type, [2] adapter type, [3] the board's adapter type,
// [4] input current limit mA, [5] the most the port offers mA, [6] USB mV, [7] USB mA, [8] battery status, [9] charge type, [10] thermal
// level, [11] charge current mA, [12] adapter watts, [13] bits: 0 cell 1 authenticated, 1 cell 2, 2 PD adapter authenticated, 3 input
// suspended (each with bit +8 set when read), [14] limit sets | tries << 8 | port type << 16, [15] last limit result
extern "C" {volatile int32_t native_charger_stats[16];}

namespace {
constexpr uint32_t kRequestMs = 2000, kRefreshMs = 30000, kSlowEvery = 20, kRing = 16, kMessage = 560;
// wuji: the message ring lives outside the class (one service), allocated at start: inside the class, its kalloc_type signature took
// 1.2 KB of the kernel's __TEXT, and as a static array its 9 KB did not fit the kernel's __DATA (apfs-90 builds).
struct RingSlot {uint32_t length; uint8_t data[kMessage];};
RingSlot *gRing;
// wuji: the first refresh cycles are logged in full, so a device test shows whether the property ids are the firmware's (qti_ids).
constexpr uint32_t kLoggedCycles = 3;
// wuji B1: the last power row (mach time) and the charge counter then; outside the class as gRing (its kalloc_type signature is __TEXT).
uint64_t gRowAt;
int32_t gRowUah;
int gCharge;            // mA into the cell, averaged; negative while it runs down
bool gDraining;
// wuji b11 low-battery guard (guardCheck); outside the class for the same reason as gRing.
constexpr uint32_t kLowRefreshMs = 10000, kGuardPercent = 3, kGuardMv = 3450, kGuardPercentHits = 2, kGuardMvHits = 3;
// A gauge reading of <= 3 % counts only while the cell voltage agrees (below this, or unread): a cell that is really at 3 % and
// discharging sits near 3.5 V (Android healthd here: 4456 mV at 100 %), so this never holds back a real trigger, only a gauge glitch.
constexpr int kGuardPercentAgreeMv = 3800;
constexpr uint32_t kGuardGraceS = 60, kGuardSyncMs = 10000, kGuardMinUptimeS = 120, kGuardRowS = 300;
constexpr uint64_t kGuardSameRefreshNs = 8000000000ull;   // cycles closer than this (a notification burst) count as one refresh
enum GuardState : uint32_t {GuardIdle = 0, GuardGrace = 1, GuardSyncing = 2, GuardDone = 3};
volatile uint32_t gGuardState, gGuardCancel, gGuardSyncDone;
bool gGuardFast, gGuardDryShown;
uint32_t gGuardPercentHits, gGuardMvHits;
uint64_t gGuardLastNs, gGuardRowNs;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// WujiPmicGlink.cpp's wish for a reading (wuji_battery_cycle): the last one, the one taken up, and the cycle that began after it.
volatile uint32_t gAsk;
uint32_t gAskTaken, gAskCycle, gAskDone;
IOInterruptEventSource *gInbox;
volatile uint32_t gUsbMa;       // kern.wuji_usb_ma's wish, 0 none: the work loop takes it
#endif
// BALDUR M11: Firmware-native charge control limit (0x48) and bypass charging (0x31 BATT_CHG_CTRL_LIM).
constexpr uint32_t kChargeLimitMin = 50u, kChargeLimitMax = 100u;
constexpr uint32_t kChargeLimitDelta = 3u, kChargeUnlimitedDelta = 5u;
constexpr int kBypassMinSoc = 20;                // safety floor: never engage bypass at <= 20% SoC
constexpr uint32_t kBypassCurrentUa = 100000u;   // 100 mA keeps 9V/45W PD contract up on TB323FU (patch 0132)
constexpr uint32_t kBypassCurrConfirmMaxUa = 150000u;
constexpr uint32_t kMaxBypassRestarts = 3u;
constexpr uint64_t kBypassRestartCooldownNs = 15000000000ull;
constexpr uint64_t kRetryBaseNs = 1000000000ull;
constexpr uint64_t kRetryMaxNormalNs = 15000000000ull;
constexpr uint64_t kRetryMaxRestoreNs = 5000000000ull;
constexpr uint32_t kShutdownDeadlineMs = 1500u;
constexpr uint32_t kShutdownReqMs = 400u;

enum BypassStatus : uint32_t {
    BypassOff = 0u,
    BypassPending = 1u,
    BypassCurrLimit = 2u,
    BypassAtLimit = 3u,
    BypassFailed = 4u,
};
enum CtrlStatus : uint32_t {
    CtrlIdle = 0u,
    CtrlPending = 1u,
    CtrlConfirmed = 2u,
    CtrlFailed = 3u,
};
enum ShutdownRestoreState : uint32_t {
    ShutdownIdle = 0u,
    ShutdownRequested = 1u,
    ShutdownDone = 2u,
    ShutdownFailed = 3u,
};

struct BattInfoSnap {
    uint32_t seq;
    int32_t  stage;
    int32_t  pct;
    int32_t  mv;
    int32_t  ma;
    int32_t  tempRaw;
    int32_t  tempValid;
    int32_t  flags;
    int32_t  usbType;
    int32_t  usbMv;
    int32_t  usbMa;
    uint32_t limit;
    uint32_t bypassReq;
    uint32_t bypassAct;
    uint32_t bypassState;
    uint32_t ctrlState;
    int32_t  chgLimMa;
    int32_t  chgMaxMa;
    int32_t  pmicRc;
    uint32_t policyGen;
    uint32_t quiesceMask;
};

volatile uint32_t gChargeLimit = 0u;             // 0 = off/100%, or 50..100
volatile uint32_t gBypassWanted = 0u;            // 0 = normal, 1 = bypass requested
volatile uint32_t gBypassActive = 0u;            // 1 = hardware bypass confirmed active
volatile uint32_t gPolicyGen = 0u;               // monotonic generation bumped on every policy/safety/shutdown change
volatile int32_t  gLastPmicRc = 0;               // last PMIC GLINK write result (0 ok, -60 timeout, -5 send fail)
volatile uint32_t gQuiesceRestoreNeeded = 0u;    // bit 0: chg_ctrl modified, bit 1: chg_curr lowered
volatile uint32_t gShutdownRequested = 0u;       // 1 once IOPMrootDomain signals WillPowerOff/WillRestart
volatile uint32_t gShutdownState = ShutdownIdle;
volatile uint32_t gShutdownMaskRemaining = 0u;

IOSimpleLock *gSnapLock = nullptr;
BattInfoSnap  gBattSnap = {};
}
extern "C" void boot_reset_watchdog_stop(void) __attribute__((weak_import));   // BootReset.c
extern "C" void wuji_autoreset_note_reboot(void) __attribute__((weak_import));   // 0035 (bsd/kern/kern_xxx.c): reset 5 s later
extern "C" int sync(void *p, void *uap, int32_t *retval);                         // bsd/vfs/vfs_syscalls.c: every mount, MNT_NOWAIT

namespace {
// The guard's words, in __DATA_CONST as WUJI_LOG's formats (the kernel's __TEXT has to fit a hole of the original __PRELINK_TEXT).
#define GUARD_TEXT(name, text) const char name[] __attribute__((section("__DATA_CONST,__const"))) = text
GUARD_TEXT(kGuardIdle, "idle");
GUARD_TEXT(kGuardGrace, "grace");
GUARD_TEXT(kGuardSyncing, "syncing");
GUARD_TEXT(kGuardDone, "done");
GUARD_TEXT(kGuardFastText, " fast");
GUARD_TEXT(kGuardNone, "");
GUARD_TEXT(kGuardSyncLate, "still running, going on");
GUARD_TEXT(kGuardAutoreset, "wuji-autoreset");
#undef GUARD_TEXT
uint64_t uptimeNs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}
void guardSyncThread(void *, wait_result_t) {
    (void)sync(nullptr, nullptr, nullptr);
    __atomic_store_n(&gGuardSyncDone, 1u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}
// The grace, then the bounded sync and the reset request. Runs on its own thread so the work loop never waits.
void guardThread(void *, wait_result_t) {
    for (uint32_t i = 0; i < kGuardGraceS; ++i) {
        IOSleep(1000);
        if (__atomic_load_n(&gGuardCancel, __ATOMIC_ACQUIRE)) {
            __atomic_store_n(&gGuardState, (uint32_t)GuardIdle, __ATOMIC_RELEASE);
            WUJI_LOG("wuji battery guard: external power returned, reset cancelled after %u s\n", i + 1);
            thread_terminate(current_thread());
            return;
        }
    }
    __atomic_store_n(&gGuardState, (uint32_t)GuardSyncing, __ATOMIC_RELEASE);
    WUJI_LOG("wuji battery guard: grace over; sync (at most %u ms)\n", kGuardSyncMs);
    // The reset is certain from here on: no more pings, so that it comes whatever hangs below.
    int autoreset = 0;
    PE_parse_boot_argn(kGuardAutoreset, &autoreset, sizeof autoreset);
    if (autoreset > 0 && &boot_reset_watchdog_stop) boot_reset_watchdog_stop();
    const uint64_t from = uptimeNs();
    thread_t syncer = nullptr;
    if (kernel_thread_start(guardSyncThread, nullptr, &syncer) == KERN_SUCCESS) thread_deallocate(syncer);
    else __atomic_store_n(&gGuardSyncDone, 1u, __ATOMIC_RELEASE);
    for (uint32_t waited = 0; waited < kGuardSyncMs && !__atomic_load_n(&gGuardSyncDone, __ATOMIC_ACQUIRE); waited += 100) IOSleep(100);
    const bool done = __atomic_load_n(&gGuardSyncDone, __ATOMIC_ACQUIRE) != 0;
    WUJI_LOG("wuji battery guard: sync %s after %llu ms\n", done ? kGuardDone : kGuardSyncLate, (uptimeNs() - from) / 1000000ull);
    __atomic_store_n(&gGuardState, (uint32_t)GuardDone, __ATOMIC_RELEASE);
    if (autoreset > 0 && &wuji_autoreset_note_reboot) {
        WUJI_LOG("wuji battery guard: low battery: resetting through wuji-autoreset (log flush, PSCI reset in 5 s)\n");
        wuji_autoreset_note_reboot();
    } else {
        WUJI_LOG("wuji battery guard: low battery, but wuji-autoreset is off in this boot: no reset\n");
    }
    thread_terminate(current_thread());
}
}

class WujiBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(WujiBattery)
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *request = nullptr, *refresh = nullptr;
    IOInterruptEventSource *inbox = nullptr;
    IOSimpleLock *ringLock = nullptr;
    uint32_t ringHead = 0, ringCount = 0;
    volatile uint32_t channelUp = 0, channelChanged = 0, channelLost = 0;
    bool wasUp = false, published = false;
    uint32_t refreshes = 0;
    ShengBattmgr bm;
    uint32_t sdpLimit = 0;
    bool sdpAsked = false;       // by kern.wuji_usb_ma, not usb-sdp-ma: for this plug only
    int32_t askedPort = -1;      // and what limit_port was then
    uint8_t qtiIds = 1;  // wuji: ShengBattmgr.h qti_ids, kept across the codec's re-inits as sheng keeps sdpLimit
    ShengAdspChannel *channel = nullptr;
    IONotifier *pmNotifier = nullptr;
    // Policy & charge control state (work-loop owned).
    uint32_t sessionEpoch = 0;
    uint32_t policySeenGen = 0;
    uint32_t savedInitChgLimUa = 0;       // prop 10 observed before first modification
    uint32_t sessionMaxChgUa = 0;         // prop 11 observed in current GLINK session
    uint32_t sessionCurChgLimUa = 0;      // latest prop 10 observed in current GLINK session
    bool sessionMaxValid = false;
    bool sessionLimValid = false;
    bool savedInitCtrlValid = false;
    uint8_t savedInitCtrlEn = 1u;
    uint8_t savedInitCtrlEnd = 100u;
    uint8_t savedInitCtrlDelta = (uint8_t)kChargeUnlimitedDelta;
    uint8_t ctrlDesiredTarget = 100u, ctrlDesiredDelta = (uint8_t)kChargeUnlimitedDelta;
    uint32_t currDesiredUa = 0;
    uint32_t ctrlFailCount = 0, currFailCount = 0;
    uint64_t ctrlNextRetryNs = 0, currNextRetryNs = 0;
    bool chgCtrlModified = false;
    bool bypassCurrLowered = false;
    uint32_t bypassRestartCount = 0;
    uint64_t lastBypassRestartNs = 0;
    uint32_t bypassStatus = BypassOff;
    uint32_t ctrlStatus = CtrlIdle;
    // Early PM shutdown/restart restore state machine (work-loop owned).
    enum SdPhase : uint8_t {
        SdNone = 0,
        SdDrain = 1,
        SdRestoreCurr = 2,
        SdReadbackCurr = 3,
        SdRestoreCtrl = 4,
        SdReadbackCtrl = 5,
        SdDone = 6,
    };
    SdPhase sdPhase = SdNone;
    uint64_t sdDeadlineNs = 0;
    uint8_t sdCurrRetries = 0;
    uint8_t sdCtrlRetries = 0;
    bool sdCtrlReadbackTried = false;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    struct wuji_cell cell = {};                 // the last cycle's, and when it ended; 0: it lacked a part, or the channel went. With ringLock
    uint64_t cellAt = 0;
    uint32_t connection = 0;                    // the one the codec asks on
    // For the sleep's judgement only. The codec takes a question's answer by its name; one that was given up on may still come, and is then taken for
    // the next question's of that name. So the answers still owed are counted, and a reading taken while another was owed is in doubt.
    struct {uint32_t opcode, property, count;} owed[BmFields] = {};
    uint64_t doubted = 0;
    static constexpr uint64_t kCellFields = 1ull << BmCapacity | 1ull << BmGauge1Remaining | 1ull << BmGauge1Full | 1ull << BmGauge2Remaining |
                                            1ull << BmGauge2Full | 1ull << BmVoltage | 1ull << BmTemperature | 1ull << BmUsbOnline;
    void questionSent(const uint8_t *out) {
        if (!bm.in_flight) return;              // it was a setting
        const uint8_t fld = (bm.readback_field != 0xffu) ? bm.readback_field : bm.cursor;
        if (fld >= BmFields) return;
        auto &o = owed[fld];
        memcpy(&o.opcode, out + 8, 4);
        memcpy(&o.property, out + 16, 4);
        o.count++;
    }
    void answerCame(const uint8_t *data, uint32_t length) {   // before the codec has it
        uint32_t w[6];
        if (length < sizeof w) return;
        memcpy(w, data, sizeof w);
        if (w[0] != SHENG_BATTMGR_OWNER || w[1] != SHENG_BATTMGR_TYPE_REQUEST) return;
        const uint8_t activeFld = (bm.readback_field != 0xffu) ? bm.readback_field : bm.cursor;
        for (unsigned i = 0; i < BmFields; ++i) {
            auto &o = owed[i];
            if (!o.count || o.opcode != w[2] || o.property != w[3]) continue;
            o.count--;
            if (bm.in_flight && activeFld == i) doubted = o.count ? doubted | 1ull << i : doubted & ~(1ull << i);
            return;
        }
    }
    bool cellSure() const {return !(doubted & kCellFields);}
#endif

    // sheng's reset of the codec after a lost channel, with the settings it must keep.
    void resetCodec() {
        sheng_battmgr_init(&bm);
        bm.sdp_limit_ua = sdpLimit;
        bm.qti_ids = qtiIds;
        sessionEpoch++;
        sessionMaxValid = false;
        sessionLimValid = false;
        sessionMaxChgUa = 0;
        sessionCurChgLimUa = 0;
        currFailCount = 0;
        ctrlFailCount = 0;
        currNextRetryNs = 0;
        ctrlNextRetryNs = 0;
        bypassRestartCount = 0;
        bypassStatus = __atomic_load_n(&gBypassWanted, __ATOMIC_ACQUIRE) ? BypassPending : BypassOff;
        ctrlStatus = (__atomic_load_n(&gChargeLimit, __ATOMIC_ACQUIRE) >= kChargeLimitMin &&
                      __atomic_load_n(&gChargeLimit, __ATOMIC_ACQUIRE) < kChargeLimitMax) ? CtrlPending : CtrlIdle;
        __atomic_store_n(&gBypassActive, 0u, __ATOMIC_RELEASE);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        memset(owed, 0, sizeof owed);           // what the old connection owed does not come any more
        doubted = 0;
#endif
        __atomic_store_n(&native_battery_at, 0ull, __ATOMIC_RELEASE);
        publishTelemetrySnap(nullptr);
    }
    // At the end of a cycle, whose unanswered fields are not valid any more, and after the statistics words.
    // Not after a drop (dspState, another thread) that the work loop has not answered with resetCodec: these values are from before it.
    void stamp(const ShengBatterySnapshot &s) {
        if (!s.temperature_valid || !s.charge_known) return;
        IOSimpleLockLock(ringLock);
        if (!__atomic_load_n(&channelLost, __ATOMIC_ACQUIRE)) __atomic_store_n(&native_battery_at, mach_absolute_time(), __ATOMIC_RELEASE);
        IOSimpleLockUnlock(ringLock);
    }

    static void dspState(void *context, int up) {
        WujiBattery *self = static_cast<WujiBattery *>(context);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        wuji_pmic_state(up);
#endif
        if (!up) {
            IOSimpleLockLock(self->ringLock);
            __atomic_store_n(&self->channelLost, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&native_battery_at, 0ull, __ATOMIC_RELEASE);   // at once, and stamp leaves it so
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            self->cellAt = 0;
#endif
            IOSimpleLockUnlock(self->ringLock);
        }
        __atomic_store_n(&self->channelUp, up ? 1u : 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&self->channelChanged, 1u, __ATOMIC_RELEASE);
        self->inbox->interruptOccurred(nullptr, nullptr, 0);
    }
    static void dspReceive(void *context, const uint8_t *data, uint32_t length) {
        WujiBattery *self = static_cast<WujiBattery *>(context);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        if (wuji_pmic_receive(data, length)) return;   // before the ring: a burst of theirs takes none of its slots
#endif
        IOSimpleLockLock(self->ringLock);
        if (self->ringCount < kRing && length <= kMessage) {
            auto &slot = gRing[(self->ringHead + self->ringCount) % kRing];
            memcpy(slot.data, data, length);
            slot.length = length;
            self->ringCount++;
        } else {
            native_battery_stats[14] = native_battery_stats[14] + 1;
        }
        IOSimpleLockUnlock(self->ringLock);
        self->inbox->interruptOccurred(nullptr, nullptr, 0);
    }

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    // For the machine's sleep: charge, voltage, temperature, outer power and time of one and the same cycle, or nothing. The snapshot's external_known
    // may be an earlier cycle's. After a drop nothing, as in stamp.
    bool whole(const ShengBatterySnapshot &s) const {
        return s.charge_known && s.temperature_valid && ((bm.valid >> BmVoltage) & (bm.valid >> BmUsbOnline) & 1) && cellSure();
    }
    void keepCell(const ShengBatterySnapshot &s) {
        IOSimpleLockLock(ringLock);
        cell = {s.percent, s.temperature, s.voltage_mv < 3600};
        cellAt = whole(s) && !__atomic_load_n(&channelLost, __ATOMIC_ACQUIRE) ? mach_absolute_time() : 0;
        IOSimpleLockUnlock(ringLock);
    }
    // One of them got no answer, or none that will do: the last cycle's are over at once, not only when this one ends. The sleep may stop it before.
    void dropCell() {
        ShengBatterySnapshot s;
        sheng_battmgr_snapshot(&bm, &s);
        if (whole(s)) return;
        IOSimpleLockLock(ringLock);
        cellAt = 0;
        IOSimpleLockUnlock(ringLock);
    }
#endif

    // sheng's pump without the charger authentication queue that shared it.
    // A cycle that is held up goes on where it was; its readings are then no news (wuji_pmic_ask's cycle begins after it).
    static bool quiet() {
        uint32_t asked = 1;
        return __atomic_compare_exchange_n(&gQuiet, &asked, 2u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) || asked;
    }
    static uint64_t backoffNs(uint32_t fails, uint64_t maxNs) {
        if (!fails) return 0;
        uint32_t shift = fails > 5u ? 5u : (fails - 1u);
        uint64_t d = kRetryBaseNs << shift;
        return d > maxNs ? maxNs : d;
    }
    bool sessionFresh() const {
        if (!wasUp || bm.cycles_done == 0 || __atomic_load_n(&channelLost, __ATOMIC_ACQUIRE) != 0u) return false;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        if (!cellSure()) return false;
#endif
        return true;
    }
    bool freshCap(const ShengBatterySnapshot &s) const {
        if (!s.charge_known) return false;
        const bool g = ((bm.valid >> BmGauge1Remaining) & 1ull) && ((bm.valid >> BmGauge1Full) & 1ull) &&
                       ((bm.valid >> BmGauge2Remaining) & 1ull) && ((bm.valid >> BmGauge2Full) & 1ull);
        return g || (((bm.valid >> BmCapacity) & 1ull) != 0);
    }
    uint32_t restoreCurrUa() const {
        if (savedInitChgLimUa >= 1000000u && sessionMaxValid && sessionMaxChgUa >= 1000000u)
            return savedInitChgLimUa < sessionMaxChgUa ? savedInitChgLimUa : sessionMaxChgUa;
        if (savedInitChgLimUa >= 1000000u) return savedInitChgLimUa;
        if (sessionMaxValid && sessionMaxChgUa >= 1000000u) return sessionMaxChgUa;
        return 0u;
    }
    void restoreCtrlParams(uint8_t &en, uint8_t &target, uint8_t &delta) const {
        if (savedInitCtrlValid) {
            en = savedInitCtrlEn ? 1u : 0u;
            target = savedInitCtrlEnd;
            delta = savedInitCtrlDelta;
        } else {
            en = 1u;
            target = 100u;
            delta = (uint8_t)kChargeUnlimitedDelta;
        }
        if (target < kChargeLimitMin) target = (uint8_t)kChargeLimitMin;
        if (target > kChargeLimitMax) target = (uint8_t)kChargeLimitMax;
        if (delta < 1u) delta = (uint8_t)kChargeUnlimitedDelta;
        if (delta > 50u) delta = 50u;
    }
    bool sendNextLocked(uint32_t timeoutMs) {
        uint8_t out[SHENG_BATTMGR_REQUEST_BYTES];
        const uint32_t n = sheng_battmgr_next(&bm, out);
        if (!n) return false;
        const bool wasCurr = bm.chg_curr_in_flight != 0u;
        const bool wasCtrl = bm.chg_ctrl_in_flight != 0u;
        if (sheng_adsp_send(channel, out, n) != 0) {
            native_battery_stats[15] = native_battery_stats[15] + 1;
            sheng_battmgr_send_failed(&bm);
            const uint64_t now = uptimeNs();
            if (wasCurr) {
                currFailCount++;
                const bool restoring = (bm.chg_curr_if_ua >= 1000000u);
                currNextRetryNs = now + backoffNs(currFailCount, restoring ? kRetryMaxRestoreNs : kRetryMaxNormalNs);
                __atomic_store_n(&gLastPmicRc, -5, __ATOMIC_RELEASE);
            } else if (wasCtrl) {
                ctrlFailCount++;
                const bool restoring = (bm.chg_ctrl_if_target >= 100u);
                ctrlNextRetryNs = now + backoffNs(ctrlFailCount, restoring ? kRetryMaxRestoreNs : kRetryMaxNormalNs);
                __atomic_store_n(&gLastPmicRc, -5, __ATOMIC_RELEASE);
            }
            return false;
        }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        questionSent(out);
#endif
        request->setTimeoutMS(timeoutMs);
        return true;
    }
    // Re-validate queued policy writes right before emitting on the wire (P0-4).
    void validatePendingWritesBeforeSend() {
        if (!bm.chg_curr_due && !bm.chg_ctrl_due) return;
        ShengBatterySnapshot snap;
        sheng_battmgr_snapshot(&bm, &snap);
        const uint32_t curGen = __atomic_load_n(&gPolicyGen, __ATOMIC_ACQUIRE);
        const bool fresh = sessionFresh();
        const bool freshUsb = fresh && (((bm.valid >> BmUsbOnline) & 1ull) != 0);
        const bool acOnline = freshUsb && snap.external;
        const bool capOk = fresh && freshCap(snap) && (snap.percent > kBypassMinSoc);
        const uint32_t bypassReq = __atomic_load_n(&gBypassWanted, __ATOMIC_ACQUIRE);
        bool needReconcile = false;

        if (bm.chg_curr_due) {
            const uint32_t restUa = restoreCurrUa();
            const bool isLowering = (restUa == 0u) || (bm.chg_curr_ua < restUa);
            if (isLowering &&
                (bm.chg_curr_gen != curGen || !bypassReq || !acOnline || !capOk ||
                 __atomic_load_n(&gShutdownRequested, __ATOMIC_ACQUIRE) != 0u)) {
                sheng_battmgr_cancel_chg_current(&bm);
                needReconcile = true;
            }
        }
        if (bm.chg_ctrl_due) {
            if (bm.chg_ctrl_target_soc < kChargeLimitMin || bm.chg_ctrl_target_soc > kChargeLimitMax) {
                sheng_battmgr_cancel_chg_ctrl(&bm);
                needReconcile = true;
            } else if (bm.chg_ctrl_target_soc < kChargeLimitMax &&
                       (bm.chg_ctrl_gen != curGen || !fresh ||
                        __atomic_load_n(&gShutdownRequested, __ATOMIC_ACQUIRE) != 0u)) {
                sheng_battmgr_cancel_chg_ctrl(&bm);
                needReconcile = true;
            }
        }
        if (needReconcile && __atomic_load_n(&gShutdownRequested, __ATOMIC_ACQUIRE) == 0u) {
            reconcileChargeControl(snap);
        }
    }
    void stepShutdownRestore() {
        if (sdPhase == SdNone) {
            sdPhase = SdDrain;
            sdDeadlineNs = uptimeNs() + (uint64_t)kShutdownDeadlineMs * 1000000ull;
            sdCurrRetries = 0;
            sdCtrlRetries = 0;
            sdCtrlReadbackTried = false;
            sheng_battmgr_cancel_chg_current(&bm);
            sheng_battmgr_cancel_chg_ctrl(&bm);
            bm.limit_due = 0;
            bm.readback_mask = 0;
            bm.cursor = 0xffu;
            bm.refresh_wanted = 0;
            refresh->cancelTimeout();
        }
        if (sdPhase == SdDone) return;
        if (!wasUp || uptimeNs() >= sdDeadlineNs) {
            sdPhase = SdDone;
        }
        if (sdPhase != SdDone && sheng_battmgr_busy(&bm)) return;

        for (;;) {
            if (sdPhase == SdDrain) {
                sdPhase = SdRestoreCurr;
            }
            if (sdPhase == SdRestoreCurr) {
                if (!bypassCurrLowered) {
                    sdPhase = SdRestoreCtrl;
                } else {
                    const uint32_t targetUa = restoreCurrUa();
                    if (targetUa < 1000000u || sdCurrRetries >= 3u) {
                        sdPhase = SdRestoreCtrl;
                    } else {
                        sdCurrRetries++;
                        sheng_battmgr_set_chg_current(&bm, targetUa, ++policySeenGen);
                        sdPhase = SdReadbackCurr;
                        if (sendNextLocked(kShutdownReqMs)) return;
                        sdPhase = SdRestoreCurr;
                        continue;
                    }
                }
            }
            if (sdPhase == SdReadbackCurr) {
                const uint32_t targetUa = restoreCurrUa();
                const uint32_t tolUa = targetUa > 100000u ? targetUa - 100000u : targetUa;
                const bool prop10Valid = ((bm.valid >> BmThermalLevel) & 1ull) != 0;
                if (!bm.chg_curr_needs_readback && prop10Valid &&
                    bm.value[BmThermalLevel] >= (int32_t)tolUa) {
                    bypassCurrLowered = false;
                    const uint32_t qMask = (chgCtrlModified ? 1u : 0u);
                    __atomic_store_n(&gQuiesceRestoreNeeded, qMask, __ATOMIC_RELEASE);
                    sdPhase = SdRestoreCtrl;
                } else if (bm.chg_curr_needs_readback) {
                    bm.readback_mask = 0;
                    sheng_battmgr_request_readback(&bm, 1ull << BmThermalLevel);
                    if (sendNextLocked(kShutdownReqMs)) return;
                    sdPhase = SdRestoreCurr;
                    continue;
                } else {
                    sdPhase = SdRestoreCurr;
                    continue;
                }
            }
            if (sdPhase == SdRestoreCtrl) {
                if (!chgCtrlModified || sdCtrlRetries >= 3u) {
                    sdPhase = SdDone;
                } else {
                    uint8_t en = 1u, target = 100u, delta = (uint8_t)kChargeUnlimitedDelta;
                    restoreCtrlParams(en, target, delta);
                    sdCtrlRetries++;
                    sdCtrlReadbackTried = false;
                    sheng_battmgr_set_chg_ctrl(&bm, en, target, delta, ++policySeenGen);
                    sdPhase = SdReadbackCtrl;
                    if (sendNextLocked(kShutdownReqMs)) return;
                    sdPhase = SdRestoreCtrl;
                    continue;
                }
            }
            if (sdPhase == SdReadbackCtrl) {
                uint8_t en = 1u, target = 100u, delta = (uint8_t)kChargeUnlimitedDelta;
                restoreCtrlParams(en, target, delta);
                if (bm.qti_ids && bm.chg_ctrl_needs_readback && !sdCtrlReadbackTried) {
                    sdCtrlReadbackTried = true;
                    bm.readback_mask = 0;
                    sheng_battmgr_request_readback(&bm, 1ull << BmChgCtrlEnd);
                    if (sendNextLocked(kShutdownReqMs)) return;
                }
                const bool prop26Valid = ((bm.valid >> BmChgCtrlEnd) & 1ull) != 0;
                const bool readbackOk = prop26Valid && (bm.value[BmChgCtrlEnd] == (int32_t)target);
                const bool ackFallbackOk = !prop26Valid && (!bm.qti_ids || sdCtrlReadbackTried) &&
                                           bm.chg_ctrl_acked_valid && bm.chg_ctrl_acked_target == target;
                if (readbackOk || ackFallbackOk) {
                    chgCtrlModified = false;
                    const uint32_t qMask = (bypassCurrLowered ? 2u : 0u);
                    __atomic_store_n(&gQuiesceRestoreNeeded, qMask, __ATOMIC_RELEASE);
                    sdPhase = SdDone;
                } else {
                    sdPhase = SdRestoreCtrl;
                    continue;
                }
            }
            if (sdPhase == SdDone) {
                const uint32_t rem = (chgCtrlModified ? 1u : 0u) | (bypassCurrLowered ? 2u : 0u);
                __atomic_store_n(&gQuiesceRestoreNeeded, rem, __ATOMIC_RELEASE);
                __atomic_store_n(&gBypassActive, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&gQuiet, 2u, __ATOMIC_RELEASE);
                __atomic_store_n(&gShutdownMaskRemaining, rem, __ATOMIC_RELEASE);
                __atomic_store_n(&gShutdownState,
                                 rem == 0u ? (uint32_t)ShutdownDone : (uint32_t)ShutdownFailed,
                                 __ATOMIC_RELEASE);
                publishTelemetrySnap(nullptr);
                return;
            }
        }
    }
    void pump() {
        if (__atomic_load_n(&gShutdownRequested, __ATOMIC_ACQUIRE) != 0u) {
            stepShutdownRestore();
            return;
        }
        if (!wasUp) return;
        if (sheng_battmgr_busy(&bm)) return;
        if (quiet()) return;
        // wuji: without usb-sdp-ma no limit goes out at all; the codec still asks for 1.5 A on a charging downstream port (CDP).
        if (!sdpLimit) bm.limit_due = 0;
        validatePendingWritesBeforeSend();
        (void)sendNextLocked(kRequestMs);
    }
    void publishTelemetrySnap(const ShengBatterySnapshot *snapPtr) {
        if (!gSnapLock) return;
        ShengBatterySnapshot localSnap;
        if (!snapPtr) {
            sheng_battmgr_snapshot(&bm, &localSnap);
            snapPtr = &localSnap;
        }
        const ShengBatterySnapshot &s = *snapPtr;
        const int32_t stage = __atomic_load_n(&native_battery_stats[0], __ATOMIC_ACQUIRE);
        const int32_t usbType = ((bm.valid >> BmUsbType) & 1ull) ? bm.value[BmUsbType] : -1;
        const int32_t usbMv = ((bm.valid >> BmUsbVoltage) & 1ull) ? bm.value[BmUsbVoltage] / 1000 : -1;
        const int32_t usbMa = ((bm.valid >> BmUsbCurrent) & 1ull) ? bm.value[BmUsbCurrent] / 1000 : -1;
        const uint32_t qMask = (chgCtrlModified ? 1u : 0u) | (bypassCurrLowered ? 2u : 0u);
        const uint32_t bAct = (bypassStatus == BypassCurrLimit || bypassStatus == BypassAtLimit) ? 1u : 0u;

        IOSimpleLockLock(gSnapLock);
        gBattSnap.seq++;
        gBattSnap.stage = stage;
        gBattSnap.pct = s.percent;
        gBattSnap.mv = s.voltage_mv;
        gBattSnap.ma = s.current_ma;
        gBattSnap.tempRaw = s.temperature_valid ? s.temperature : -9990;
        gBattSnap.tempValid = s.temperature_valid ? 1 : 0;
        gBattSnap.flags = s.present | (s.external << 1) | (s.charging << 2) | (s.fully_charged << 3) | (bm.enabled << 4);
        gBattSnap.usbType = usbType;
        gBattSnap.usbMv = usbMv;
        gBattSnap.usbMa = usbMa;
        gBattSnap.limit = __atomic_load_n(&gChargeLimit, __ATOMIC_ACQUIRE);
        gBattSnap.bypassReq = __atomic_load_n(&gBypassWanted, __ATOMIC_ACQUIRE);
        gBattSnap.bypassAct = bAct;
        gBattSnap.bypassState = bypassStatus;
        gBattSnap.ctrlState = ctrlStatus;
        gBattSnap.chgLimMa = sessionLimValid ? (int32_t)(sessionCurChgLimUa / 1000u) : -1;
        gBattSnap.chgMaxMa = sessionMaxValid ? (int32_t)(sessionMaxChgUa / 1000u) : -1;
        gBattSnap.pmicRc = __atomic_load_n(&gLastPmicRc, __ATOMIC_ACQUIRE);
        gBattSnap.policyGen = __atomic_load_n(&gPolicyGen, __ATOMIC_ACQUIRE);
        gBattSnap.quiesceMask = qMask;
        IOSimpleLockUnlock(gSnapLock);
    }
    // BALDUR M11: Reconcile firmware-native charge limit (0x48) & bypass charging (0x31 BATT_CHG_CTRL_LIM).
    // Runs only on the work loop; never blocks and emits zero writes when stock defaults are untouched.
    void reconcileChargeControl(const ShengBatterySnapshot &s) {
        if (__atomic_load_n(&gShutdownRequested, __ATOMIC_ACQUIRE) != 0u) return;

        // 1. Update session-fresh readings & capture initial firmware defaults BEFORE first modification.
        if (((bm.valid >> BmChargeLimitMax) & 1ull) && bm.value[BmChargeLimitMax] >= 1000000) {
            sessionMaxChgUa = (uint32_t)bm.value[BmChargeLimitMax];
            sessionMaxValid = true;
        }
        if (((bm.valid >> BmThermalLevel) & 1ull) && bm.value[BmThermalLevel] >= 0) {
            sessionCurChgLimUa = (uint32_t)bm.value[BmThermalLevel];
            sessionLimValid = true;
            if (!savedInitChgLimUa && !bypassCurrLowered && bm.value[BmThermalLevel] >= 1000000) {
                savedInitChgLimUa = (uint32_t)bm.value[BmThermalLevel];
            }
        }
        if (!savedInitCtrlValid && !chgCtrlModified &&
            ((bm.valid >> BmChgCtrlEnd) & 1ull) &&
            bm.value[BmChgCtrlEnd] >= (int32_t)kChargeLimitMin &&
            bm.value[BmChgCtrlEnd] <= (int32_t)kChargeLimitMax) {
            savedInitCtrlEnd = (uint8_t)bm.value[BmChgCtrlEnd];
            savedInitCtrlEn = ((bm.valid >> BmChgCtrlEn) & 1ull) ? (bm.value[BmChgCtrlEn] != 0 ? 1u : 0u) : 1u;
            uint8_t d = (uint8_t)kChargeUnlimitedDelta;
            if (((bm.valid >> BmChgCtrlStart) & 1ull) &&
                bm.value[BmChgCtrlStart] >= 0 && bm.value[BmChgCtrlStart] < bm.value[BmChgCtrlEnd]) {
                int diff = bm.value[BmChgCtrlEnd] - bm.value[BmChgCtrlStart];
                if (diff >= 1 && diff <= 50) d = (uint8_t)diff;
            }
            savedInitCtrlDelta = d;
            savedInitCtrlValid = true;
        }

        // 2. React immediately to any policy generation change (replace pending due writes, reset backoff).
        uint32_t curGen = __atomic_load_n(&gPolicyGen, __ATOMIC_ACQUIRE);
        if (curGen != policySeenGen) {
            policySeenGen = curGen;
            currFailCount = 0;
            ctrlFailCount = 0;
            currNextRetryNs = 0;
            ctrlNextRetryNs = 0;
            bypassRestartCount = 0;
            bm.chg_curr_needs_readback = 0u;
            bm.chg_ctrl_needs_readback = 0u;
            sheng_battmgr_cancel_chg_current(&bm);
            sheng_battmgr_cancel_chg_ctrl(&bm);
        }

        // 3. Require current-session freshness before trusting AC online or SoC.
        const bool fresh = sessionFresh();
        const bool freshUsb = fresh && (((bm.valid >> BmUsbOnline) & 1ull) != 0);
        const bool freshStatus = fresh && (((bm.valid >> BmStatus) & 1ull) != 0);
        const bool capFresh = fresh && freshCap(s);
        const bool external = freshUsb && s.external;
        const int rawStatus = freshStatus ? bm.value[BmStatus] : 0;

        if (!external) {
            bypassRestartCount = 0;
        }

        const uint32_t limit = __atomic_load_n(&gChargeLimit, __ATOMIC_ACQUIRE);
        uint32_t bypassReq = __atomic_load_n(&gBypassWanted, __ATOMIC_ACQUIRE);

        // Safety invariant: auto-disengage bypass at critically low SoC (<= 20%).
        if (bypassReq && capFresh && s.percent <= kBypassMinSoc) {
            WUJI_LOG("baldur battery: SoC %d%% <= %d%%; auto-disengaging bypass charging\n", s.percent, kBypassMinSoc);
            __atomic_store_n(&gBypassWanted, 0u, __ATOMIC_RELEASE);
            curGen = __atomic_add_fetch(&gPolicyGen, 1u, __ATOMIC_ACQ_REL);
            policySeenGen = curGen;
            bypassReq = 0u;
            currFailCount = 0;
            currNextRetryNs = 0;
            sheng_battmgr_cancel_chg_current(&bm);
        }

        // 4. Compute desired charge_limit ceiling (NEVER let bypass overwrite a stricter active charge_limit!).
        uint8_t baseTarget = 100u;
        uint8_t baseDelta = (uint8_t)kChargeUnlimitedDelta;
        uint8_t baseEn = 1u;
        if (limit >= kChargeLimitMin && limit < kChargeLimitMax) {
            baseTarget = (uint8_t)limit;
            baseDelta = (uint8_t)kChargeLimitDelta;
            baseEn = 1u;
        } else if (savedInitCtrlValid) {
            restoreCtrlParams(baseEn, baseTarget, baseDelta);
        }

        const bool wantBypassHw = (bypassReq != 0u) && external && capFresh && (s.percent > kBypassMinSoc);
        const uint32_t restUa = restoreCurrUa();
        const uint64_t now = uptimeNs();

        bool wantLowerCurr = false;
        bool wantRestoreCurr = false;
        uint8_t wantEn = baseEn;
        uint8_t wantTarget = baseTarget;
        uint8_t wantDelta = baseDelta;
        uint32_t nextBypassStatus = BypassOff;

        if (!wantBypassHw) {
            // Unplugged, unknown, low battery (<= 20%), or disabled: ALWAYS prioritize restoring charge current!
            if (bypassCurrLowered || (sessionLimValid && restUa >= 1000000u && sessionCurChgLimUa < 500000u)) {
                wantRestoreCurr = true;
            }
            nextBypassStatus = bypassReq ? BypassPending : BypassOff;
        } else {
            // Bypass wanted on AC with fresh SoC > 20%.
            if (!sessionMaxValid || restUa < 1000000u) {
                // Must read prop 10 & 11 first before lowering current; never fake active status.
                sheng_battmgr_request_readback(&bm, (1ull << BmThermalLevel) | (1ull << BmChargeLimitMax));
                nextBypassStatus = BypassPending;
            } else {
                const bool atStricterLimit = (limit >= kChargeLimitMin && limit < kChargeLimitMax && s.percent >= (int)limit);
                if (atStricterLimit) {
                    // Respect active stricter charge limit; restore fast-charge current while held at limit.
                    if (bypassCurrLowered) wantRestoreCurr = true;
                    nextBypassStatus = BypassAtLimit;
                } else if (rawStatus == 4 || s.percent >= 98) {
                    // Near-full: hold at min(baseTarget, clamped SoC in 50..98) without ever violating charge_limit or <50%.
                    int holdSoc = (s.percent >= 99) ? 98 : s.percent;
                    if (holdSoc < (int)kChargeLimitMin) holdSoc = (int)kChargeLimitMin;
                    if (holdSoc > (int)baseTarget) holdSoc = (int)baseTarget;
                    wantEn = 1u;
                    wantTarget = (uint8_t)holdSoc;
                    wantDelta = (uint8_t)kChargeLimitDelta;
                    if (bypassCurrLowered) wantRestoreCurr = true;
                    nextBypassStatus = BypassAtLimit;
                } else if (rawStatus == 1) {
                    // Preferred TB323FU bypass (patch 0132): 100 mA fast-charge current keeps 9V/45W USB-C PD up,
                    // while keeping baseTarget (e.g. 80% charge_limit) intact!
                    wantLowerCurr = true;
                    const bool readbackConfirmed = sessionLimValid && !bm.chg_curr_needs_readback &&
                                                   sessionCurChgLimUa <= kBypassCurrConfirmMaxUa;
                    const bool ackConfirmed = bm.chg_curr_acked_valid &&
                                              bm.chg_curr_acked_ua == kBypassCurrentUa &&
                                              bm.chg_curr_acked_gen == curGen &&
                                              !bm.chg_curr_needs_readback;
                    if (readbackConfirmed || ackConfirmed) {
                        nextBypassStatus = BypassCurrLimit;
                    } else if (currFailCount > 0u && !bm.chg_curr_in_flight) {
                        nextBypassStatus = BypassFailed;
                    } else {
                        nextBypassStatus = BypassPending;
                    }
                } else {
                    // Plugged in, below limit, not charging: bounded restart attempts so we don't oscillate forever.
                    if (bypassCurrLowered && bypassRestartCount < kMaxBypassRestarts &&
                        (!lastBypassRestartNs || now - lastBypassRestartNs >= kBypassRestartCooldownNs)) {
                        lastBypassRestartNs = now;
                        bypassRestartCount++;
                        wantRestoreCurr = true;
                    }
                    nextBypassStatus = BypassPending;
                }
            }
        }

        // 5. Execute fast-charge current limit reconciliation (restore ALWAYS has priority over lowering!).
        if (wantRestoreCurr) {
            if (restUa < 1000000u) {
                sheng_battmgr_request_readback(&bm, (1ull << BmThermalLevel) | (1ull << BmChargeLimitMax));
            } else {
                const uint32_t tolUa = restUa > 100000u ? restUa - 100000u : restUa;
                const bool readbackRestored = sessionLimValid && !bm.chg_curr_needs_readback &&
                                              sessionCurChgLimUa >= tolUa;
                if (readbackRestored) {
                    bypassCurrLowered = false;
                    currFailCount = 0;
                    currNextRetryNs = 0;
                    sheng_battmgr_cancel_chg_current(&bm);
                } else {
                    if (currDesiredUa != restUa) {
                        currDesiredUa = restUa;
                        currFailCount = 0;
                        currNextRetryNs = 0;
                        bm.chg_curr_needs_readback = 0u;
                        sheng_battmgr_cancel_chg_current(&bm);
                    }
                    // Never permanently give up restoring: bounded exponential backoff (max 5s).
                    if (!bm.chg_curr_in_flight && !bm.chg_curr_due && !bm.chg_curr_needs_readback && now >= currNextRetryNs) {
                        sheng_battmgr_set_chg_current(&bm, restUa, curGen);
                    }
                }
            }
        } else if (wantLowerCurr) {
            const bool readbackLow = sessionLimValid && !bm.chg_curr_needs_readback &&
                                     sessionCurChgLimUa <= kBypassCurrConfirmMaxUa;
            if (readbackLow) {
                bypassCurrLowered = true;
                currFailCount = 0;
                currNextRetryNs = 0;
                sheng_battmgr_cancel_chg_current(&bm);
            } else {
                if (currDesiredUa != kBypassCurrentUa) {
                    currDesiredUa = kBypassCurrentUa;
                    currFailCount = 0;
                    currNextRetryNs = 0;
                    bm.chg_curr_needs_readback = 0u;
                    sheng_battmgr_cancel_chg_current(&bm);
                }
                if (!bm.chg_curr_in_flight && !bm.chg_curr_due && !bm.chg_curr_needs_readback && now >= currNextRetryNs) {
                    sheng_battmgr_set_chg_current(&bm, kBypassCurrentUa, curGen);
                    bypassCurrLowered = true;
                }
            }
        } else {
            sheng_battmgr_cancel_chg_current(&bm);
        }

        // 6. Execute charge control threshold reconciliation (0x48), strictly clamped to [50, 100].
        if (wantTarget < kChargeLimitMin) wantTarget = (uint8_t)kChargeLimitMin;
        if (wantTarget > kChargeLimitMax) wantTarget = (uint8_t)kChargeLimitMax;

        const bool isRestoringCtrl = (limit == 0u || limit >= kChargeLimitMax) && (wantTarget >= baseTarget) && !wantBypassHw;
        const bool needCtrlWrite = chgCtrlModified || (wantTarget < kChargeLimitMax);
        uint32_t nextCtrlStatus = CtrlIdle;
        if (needCtrlWrite) {
            if (ctrlDesiredTarget != wantTarget || ctrlDesiredDelta != wantDelta) {
                ctrlDesiredTarget = wantTarget;
                ctrlDesiredDelta = wantDelta;
                ctrlFailCount = 0;
                ctrlNextRetryNs = 0;
                bm.chg_ctrl_needs_readback = 0u;
                sheng_battmgr_cancel_chg_ctrl(&bm);
            }
            const bool prop26Valid = ((bm.valid >> BmChgCtrlEnd) & 1ull) != 0;
            const bool readbackMatched = prop26Valid && !bm.chg_ctrl_needs_readback &&
                                         bm.value[BmChgCtrlEnd] == (int32_t)wantTarget;
            const bool ackMatched = bm.chg_ctrl_acked_valid &&
                                    bm.chg_ctrl_acked_enable == wantEn &&
                                    bm.chg_ctrl_acked_target == wantTarget &&
                                    bm.chg_ctrl_acked_delta == wantDelta &&
                                    bm.chg_ctrl_acked_gen == curGen &&
                                    !bm.chg_ctrl_needs_readback;
            if (readbackMatched || (!prop26Valid && ackMatched)) {
                ctrlFailCount = 0;
                ctrlNextRetryNs = 0;
                sheng_battmgr_cancel_chg_ctrl(&bm);
                if (isRestoringCtrl) chgCtrlModified = false;
                nextCtrlStatus = (wantTarget < kChargeLimitMax) ? CtrlConfirmed : CtrlIdle;
            } else {
                if (!bm.chg_ctrl_in_flight && !bm.chg_ctrl_due && !bm.chg_ctrl_needs_readback && now >= ctrlNextRetryNs) {
                    sheng_battmgr_set_chg_ctrl(&bm, wantEn, wantTarget, wantDelta, curGen);
                    chgCtrlModified = true;
                }
                nextCtrlStatus = (ctrlFailCount > 0u && !bm.chg_ctrl_in_flight) ? CtrlFailed : CtrlPending;
            }
        } else {
            sheng_battmgr_cancel_chg_ctrl(&bm);
            nextCtrlStatus = CtrlIdle;
        }

        // 7. Publish honest status & quiesce restore mask.
        bypassStatus = nextBypassStatus;
        ctrlStatus = nextCtrlStatus;
        const bool confirmedBypass = (bypassStatus == BypassCurrLimit || bypassStatus == BypassAtLimit);
        __atomic_store_n(&gBypassActive, confirmedBypass ? 1u : 0u, __ATOMIC_RELEASE);
        const uint32_t qMask = (chgCtrlModified ? 1u : 0u) | (bypassCurrLowered ? 2u : 0u);
        __atomic_store_n(&gQuiesceRestoreNeeded, qMask, __ATOMIC_RELEASE);
        if (bm.chg_curr_result != 0) __atomic_store_n(&gLastPmicRc, bm.chg_curr_result, __ATOMIC_RELEASE);
        else if (bm.chg_ctrl_result != 0) __atomic_store_n(&gLastPmicRc, bm.chg_ctrl_result, __ATOMIC_RELEASE);
        else if (bm.chg_curr_sets || bm.chg_ctrl_sets) __atomic_store_n(&gLastPmicRc, 0, __ATOMIC_RELEASE);
        publishTelemetrySnap(&s);
    }
    void number(const char *key, int64_t value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        OSNumber *n = OSNumber::withNumber((unsigned long long)value, 32);
        if (symbol && n) setPSProperty(symbol, n);
        OSSafeReleaseNULL(n); OSSafeReleaseNULL(symbol);
    }
    void flag(const char *key, bool value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        if (symbol) setPSProperty(symbol, value ? kOSBooleanTrue : kOSBooleanFalse);
        OSSafeReleaseNULL(symbol);
    }
    void recordRaw() {
        static const int fields[8] = {BmCapacity, BmGauge1Remaining, BmGauge1Full, BmGauge2Remaining, BmGauge2Full, BmTemperature, BmCurrent, -1};
        for (unsigned i = 0; i < 7; ++i) native_battery_raw[i] = (bm.valid >> fields[i]) & 1 ? bm.value[fields[i]] : -999999;
        native_battery_raw[7] = (int32_t)(bm.valid & 0xffffffffull);
        native_battery_raw[8] = bm.last_timeout;
        native_battery_raw[9] = (int32_t)(bm.valid >> 32);
        static const int charger[13] = {BmUsbOnline, BmUsbType, BmUsbAdapter, BmRealType, BmUsbLimit, BmUsbMax, BmUsbVoltage, BmUsbCurrent,
                                        BmStatus, BmChargeType, BmThermalLevel, BmChargeCurrent, BmPowerMax};
        static const int milli[13] = {0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 1, 0};
        for (unsigned i = 0; i < 13; ++i)
            native_charger_stats[i] = (bm.valid >> charger[i]) & 1 ? (milli[i] ? bm.value[charger[i]] / 1000 : bm.value[charger[i]]) : -1;
        static const int bits[4] = {BmAuthentic, BmSlaveAuthentic, BmPdVerified, BmInputSuspend};
        int32_t flags = 0;
        for (unsigned i = 0; i < 4; ++i)
            if ((bm.valid >> bits[i]) & 1) flags |= (bm.value[bits[i]] != 0) << i | 1 << (i + 8);
        native_charger_stats[13] = flags;
        native_charger_stats[14] = (int32_t)(bm.limit_sets | bm.limit_tries << 8 | (uint32_t)(bm.limit_port & 0xff) << 16);
        native_charger_stats[15] = bm.limit_result;
    }
    // wuji: the device test's evidence for the property ids. Android's healthd on this tablet (apfs-82 dmesg): "l=100 v=4456 t=37.7
    // ... fc=7233000 cc=17 chg=a", so with the right ids capacity reads about 10000, voltage about 4456000, temperature about 3770,
    // full about 7233000 and cycles about 17.
    void logCycle() {
        if (bm.cycles_done > kLoggedCycles) return;
        static const struct {int field; const char *name;} shown[] = {
            {BmStatus, "status"}, {BmPresent, "present"}, {BmCapacity, "capacity"}, {BmVoltage, "uV"}, {BmCurrent, "uA"},
            {BmTemperature, "temp"}, {BmCharge, "uAh"}, {BmFull, "full"}, {BmDesign, "design"}, {BmCycles, "cycles"},
            {BmTimeToFull, "ttf"}, {BmTimeToEmpty, "tte"}, {BmUsbOnline, "usb"}, {BmUsbType, "usbtype"}, {BmUsbVoltage, "usbuV"},
            {BmUsbCurrent, "usbuA"}, {BmUsbLimit, "icl"}};
        char line[400];
        int at = snprintf(line, sizeof line, "wuji battery: cycle %u (ids %s):", bm.cycles_done, bm.qti_ids ? "qti" : "sheng");
        for (const auto &s : shown) {
            if (at >= (int)sizeof line - 24) break;
            if ((bm.valid >> s.field) & 1) at += snprintf(line + at, sizeof line - at, " %s=%d", s.name, bm.value[s.field]);
            else at += snprintf(line + at, sizeof line - at, " %s=?", s.name);
        }
        WUJI_LOG("%s (answers %u errors %u timeouts %u ignored %u)\n", line, bm.responses, bm.errors, bm.timeouts, bm.ignored);
    }
    // wuji B1 (P2): after the full cycles above, one power row per refresh (30 s; notification refreshes in between are skipped): the
    // battery (uV, uA with discharge positive, the charge counter uAh, temperature, status) and the USB input (uV, uA, input current
    // limit), with in = USB uV x uA, bat = battery uV x uA (positive: the cell supplies the system) and sys = in + bat, all in mW. At
    // 100 % on USB the cell still moves (live127 -90 mA, apfs-100 +228 mA), so in alone is not the system's power. dQ is the charge
    // counter's change since the last row, and its mW the average the cell gave (+) or took (-) over that span. -1: no reading.
    void powerRow() {
        if (bm.cycles_done <= kLoggedCycles) return;
        const uint64_t now = mach_absolute_time();
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(now - gRowAt, &ns);
        if (gRowAt && ns < 25000000000ull) return;
        auto get = [this](int field) -> int64_t { return (bm.valid >> field) & 1 ? (int64_t)bm.value[field] : -1; };
        const int64_t uv = get(BmVoltage), ua = (bm.valid >> BmCurrent) & 1 ? (int64_t)bm.value[BmCurrent] : 0, uah = get(BmCharge);
        const int64_t usbUv = get(BmUsbVoltage), usbUa = get(BmUsbCurrent);
        const int64_t in = usbUv > 0 && usbUa > 0 ? usbUv * usbUa / 1000000000 : 0, bat = uv > 0 ? uv * ua / 1000000000 : 0;
        int64_t dq = 0, dqMw = 0;
        const uint64_t secs = ns / 1000000000ull;
        if (gRowAt && gRowUah > 0 && (bm.valid >> BmCharge) & 1 && secs) {
            dq = uah - gRowUah;
            dqMw = uv > 0 ? -dq * 3600 * uv / (int64_t)secs / 1000000000 : 0;
        }
        WUJI_LOG("wuji power: bat %lld uV %lld uA %lld uAh temp %lld st %lld | usb %lld uV %lld uA icl %lld | in %lld mW bat %lld mW "
                 "sys %lld mW | dQ %lld uAh in %llu s (%lld mW) | panel %u\n", uv, (bm.valid >> BmCurrent) & 1 ? ua : -1, uah, get(BmTemperature),
                 get(BmStatus), usbUv, usbUa, get(BmUsbLimit), in, bat, in + bat, dq, gRowAt ? secs : 0ull, dqMw, wuji_display_transfers());
        gRowAt = now;
        if ((bm.valid >> BmCharge) & 1) gRowUah = (int32_t)uah;
    }
    // wuji b11: the low-battery guard (file comment). Every finished refresh cycle; cycles within 8 s of the last one that counted are
    // one refresh (a notification burst), except that external power cancels a running grace at once.
    void guardCheck(const ShengBatterySnapshot &s) {
        const uint64_t now = uptimeNs();
        const bool external = !s.external_known || s.external;   // unknown counts as plugged: never trigger on a missing reading
        const bool discharging = !external && s.current_ma < 0;  // snapshot current: positive while the cell takes charge
        gGuardFast = !external && ((s.charge_known && s.percent <= 10) || (s.voltage_mv > 0 && s.voltage_mv < 3600));
        const uint32_t state = __atomic_load_n(&gGuardState, __ATOMIC_ACQUIRE);
        if (state == GuardGrace && external) __atomic_store_n(&gGuardCancel, 1u, __ATOMIC_RELEASE);
        if (!gGuardRowNs || now - gGuardRowNs >= kGuardRowS * 1000000000ull) {
            if (!gGuardRowNs)
                WUJI_LOG("wuji battery guard: on (critical = no external power, discharging, uptime >= %u s, <= %u %% below %d mV on %u "
                         "refreshes or <= %u mV on %u; grace %u s, then sync <= %u ms and wuji-autoreset; AtCriticalLevel stays <= 2 %%)\n",
                         kGuardMinUptimeS, kGuardPercent, kGuardPercentAgreeMv, kGuardPercentHits, kGuardMv, kGuardMvHits, kGuardGraceS,
                         kGuardSyncMs);
            gGuardRowNs = now;
            WUJI_LOG("wuji battery guard: %d%% %d mV %d mA ext %d%s -> %s (hits %u/%u)\n", s.percent, s.voltage_mv, s.current_ma,
                     s.external_known ? s.external : -1, gGuardFast ? kGuardFastText : kGuardNone,
                     state == GuardIdle ? kGuardIdle : state == GuardGrace ? kGuardGrace : state == GuardSyncing ? kGuardSyncing : kGuardDone,
                     gGuardPercentHits, gGuardMvHits);
        }
        if (state != GuardIdle) return;
        if (gGuardLastNs && now - gGuardLastNs < kGuardSameRefreshNs) return;
        gGuardLastNs = now;
        const bool low = discharging && s.charge_known && s.percent <= (int)kGuardPercent &&
                         (s.voltage_mv <= 0 || s.voltage_mv < kGuardPercentAgreeMv);
        const bool weak = discharging && s.voltage_mv > 0 && s.voltage_mv <= (int)kGuardMv;
        gGuardPercentHits = low ? gGuardPercentHits + 1 : 0;
        gGuardMvHits = weak ? gGuardMvHits + 1 : 0;
        if (gGuardPercentHits < kGuardPercentHits && gGuardMvHits < kGuardMvHits) return;
        if (now < kGuardMinUptimeS * 1000000000ull) {
            if (!gGuardDryShown)
                WUJI_LOG("wuji battery guard: critical (%d%%, %d mV, %d mA) at %llu s: would reset (dry, uptime < %u s)\n", s.percent,
                         s.voltage_mv, s.current_ma, now / 1000000000ull, kGuardMinUptimeS);
            gGuardDryShown = true;
            return;
        }
        __atomic_store_n(&gGuardCancel, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gGuardSyncDone, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gGuardState, (uint32_t)GuardGrace, __ATOMIC_RELEASE);
        gGuardPercentHits = gGuardMvHits = 0;
        WUJI_LOG("wuji battery guard: critical (%d%%, %d mV, %d mA out) at %llu s: reset in %u s unless external power returns\n",
                 s.percent, s.voltage_mv, -s.current_ma, now / 1000000000ull, kGuardGraceS);
        thread_t thread = nullptr;
        if (kernel_thread_start(guardThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
        else __atomic_store_n(&gGuardState, (uint32_t)GuardIdle, __ATOMIC_RELEASE);
    }
    void publish() {
        ShengBatterySnapshot s;
        sheng_battmgr_snapshot(&bm, &s);
        // wuji: the firmware says "charging" whenever the input is on. On a computer's port (4.4 W) a busy system takes more than that and
        // the cell runs down: then this is "plugged in, not charging". Averaged over about four readings, with a gap, so that it does not flicker.
        if ((bm.valid >> BmCurrent) & 1ull) gCharge = (gCharge * 3 + s.current_ma) / 4;
        gDraining = gDraining ? gCharge < 50 : gCharge < -150;
        reconcileChargeControl(s);
        const bool bypassNow = __atomic_load_n(&gBypassActive, __ATOMIC_ACQUIRE) != 0u;
        const uint32_t curLimit = __atomic_load_n(&gChargeLimit, __ATOMIC_ACQUIRE);
        const bool idleCell = s.current_ma >= -300 && s.current_ma <= 300;
        const bool heldAtLimit = s.external && curLimit >= kChargeLimitMin && curLimit < kChargeLimitMax &&
                                 s.charge_known && s.percent >= (int)curLimit && idleCell;
        s.charging = s.charging && !gDraining && !(bypassNow && s.external && idleCell) && !heldAtLimit;
        setBatteryInstalled(s.present);
        if (s.external_known) {
            setExternalConnected(s.external);
            setExternalChargeCapable(s.external);
            // macOS powerd reads AppleRawExternalConnected to decide whether displayed capacity may rise while charging.
            flag("AppleRawExternalConnected", s.external);
        }
        if (s.external_known && s.status_known) setIsCharging(s.charging);
        setAtCriticalLevel(s.critical);
        setCurrentCapacity((unsigned)s.percent);
        setMaxCapacity(100);
        setVoltage((unsigned)(s.voltage_mv > 0 ? s.voltage_mv : 0));
        setAmperage(s.current_ma);
        if (s.cycles > 0) setCycleCount((unsigned)s.cycles);
        setTimeRemaining(s.charging ? (s.time_to_full_min >= 0 ? s.time_to_full_min : 0xffff)
                                    : (s.time_to_empty_min >= 0 ? s.time_to_empty_min : 0xffff));
        if (s.external_known && s.status_known) flag("FullyCharged", s.fully_charged);
        number("InstantAmperage", s.current_ma);
        if (s.temperature_valid) number("Temperature", s.temperature);
        if (s.raw_mah > 0) number("AppleRawCurrentCapacity", s.raw_mah);
        if (s.full_mah > 0) {number("AppleRawMaxCapacity", s.full_mah); number("NominalChargeCapacity", s.full_mah);}
        if (s.design_mah > 0) number("DesignCapacity", s.design_mah);
        OSDictionary *adapter = OSDictionary::withCapacity(5);
        if (adapter) {
            OSNumber *family = OSNumber::withNumber(s.adapter_family, 32);
            if (family) {adapter->setObject(kIOPMPSAdapterDetailsFamilyKey, family); family->release();}
            if (s.external) {
                OSNumber *w = OSNumber::withNumber((unsigned long long)s.adapter_watts, 32), *mv = OSNumber::withNumber((unsigned long long)s.adapter_mv, 32),
                         *ma = OSNumber::withNumber((unsigned long long)s.adapter_ma, 32);
                if (w) {adapter->setObject(kIOPMPSAdapterDetailsWattsKey, w); w->release();}
                if (mv) {adapter->setObject(kIOPMPSAdapterDetailsVoltage, mv); mv->release();}
                if (ma) {adapter->setObject(kIOPMPSAdapterDetailsAmperageKey, ma); ma->release();}
            }
            const OSSymbol *key = OSSymbol::withCString(kIOPMPSAdapterDetailsKey);
            if (key) setPSProperty(key, adapter);
            OSSafeReleaseNULL(key);
            adapter->release();
        }
        native_battery_stats[1] = s.percent; native_battery_stats[2] = s.voltage_mv; native_battery_stats[3] = s.current_ma;
        native_battery_stats[4] = s.temperature;
        native_battery_stats[5] = s.present | s.external << 1 | s.charging << 2 | s.fully_charged << 3 | bm.enabled << 4;
        native_battery_stats[10] = (bm.valid >> BmUsbType) & 1 ? bm.value[BmUsbType] : -1;
        native_battery_stats[11] = s.full_mah; native_battery_stats[12] = s.design_mah; native_battery_stats[13] = s.cycles;
        stamp(s);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        keepCell(s);
#endif
        recordRaw();
        logCycle();
        powerRow();
        guardCheck(s);
        if (!published && !s.charge_known) {
            WUJI_LOG("wuji battery: not published yet (no charge reading, cycle %u)\n", bm.cycles_done);
            return;  // no charge reading yet: 0 % would read as an empty battery
        }
        if (!published) {
            // The properties are in place before anyone finds the service.
            published = true;
            WUJI_LOG("wuji battery: registering (%d%%)\n", s.percent);
            registerService();
            native_battery_stats[0] = 4;
            WUJI_LOG("wuji battery: published: %d%%, %d mV, %d mA, %s\n", s.percent, s.voltage_mv, s.current_ma,
                  s.external ? (s.charging ? "charging" : "plugged in") : "on battery");
        }
        publishTelemetrySnap(&s);
        updateStatus();
    }
    void counters() {
        native_battery_stats[6] = (int32_t)bm.cycles_done;
        native_battery_stats[7] = (int32_t)bm.responses;
        native_battery_stats[8] = (int32_t)(bm.timeouts | bm.errors << 16);
        native_battery_stats[9] = (int32_t)bm.notifications;
        native_battery_stats[14] = (native_battery_stats[14] & 0xffff) | (int32_t)(bm.ignored << 16);
    }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    void tellPower() {
        static const int fields[7] = {BmVoltage, BmCurrent, BmUsbOnline, BmStatus, BmUsbType, BmUsbVoltage, BmUsbCurrent};
        if (gAskTaken && (int32_t)(bm.cycles_done - gAskCycle) >= 0) gAskDone = gAskTaken;
        int32_t v[7];
        uint32_t valid = 0;
        for (unsigned i = 0; i < 7; ++i) {
            const bool have = (bm.valid >> fields[i]) & 1;
            valid |= (uint32_t)have << i;
            v[i] = have ? bm.value[fields[i]] : 0;
        }
        ShengBatterySnapshot s;
        sheng_battmgr_snapshot(&bm, &s);
        // The current as the snapshot has it: positive while the cell takes charge; widen before negation to avoid UB on INT32_MIN.
        const int64_t rawCurr = (int64_t)v[1];
        const int32_t curMa = (rawCurr >= -50000000ll && rawCurr <= 50000000ll) ? (int32_t)(-rawCurr / 1000ll) : 0;
        const struct wuji_power p = {gAskDone, bm.cycles_done, valid, v[0] / 1000, curMa, v[2], v[3], v[4], v[5] / 1000, v[6] / 1000, s.charge_known && s.temperature_valid && cellSure(),
                                     connection};
        wuji_pmic_power(&p);
    }
    void takeAsk() {
        const uint32_t ask = __atomic_load_n(&gAsk, __ATOMIC_ACQUIRE);
        if (!wasUp || ask == gAskTaken) return;
        gAskTaken = ask;
        gAskCycle = bm.cycles_done + (bm.cursor < BmFields ? 2 : 1);   // the one that runs began before
        sheng_battmgr_refresh(&bm, 0);
        handle(BmAnswer);
    }
    // A computer's port, whatever the connector: the USB type is the port's own (1, SDP), limit_port may be the connector's (5, Type-C).
    bool computer() const {return (bm.valid >> BmUsbType) & 1 && bm.value[BmUsbType] == 1;}
    void takeLimit() {
        const uint32_t ma = __atomic_exchange_n(&gUsbMa, 0u, __ATOMIC_ACQ_REL);
        if (!ma || !wasUp) return;
        WUJI_LOG("wuji battery: %u mA asked of the USB port, a computer's %d, port %d; before this %u taken, the last answer %d\n", ma, computer(), bm.limit_port,
                 bm.limit_sets, bm.limit_result);
        if (!computer()) return;                // a charger's limit is the firmware's
        sdpAsked = true;
        askedPort = bm.limit_port;
        sdpLimit = bm.sdp_limit_ua = bm.limit_due = ma * 1000u;
        bm.limit_tries = 0;
        handle(BmAnswer);
    }
    // At the end of a cycle: another port has not been asked about.
    void dropLimit() {
        if (!sdpAsked || (computer() && bm.limit_port == askedPort)) return;
        sdpAsked = false;
        sdpLimit = bm.sdp_limit_ua = 0;
    }
#endif
    void handle(int result) {
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        dropCell();                             // before pump, which tells the sleep that nothing is out any more
#endif
        if (result == BmCycleDone) publish();
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        if (result == BmCycleDone) {tellPower(); dropLimit();}
#endif
        pump();
        counters();
    }

    static void inboxAction(OSObject *owner, IOInterruptEventSource *, int) {
        WujiBattery *self = OSDynamicCast(WujiBattery, owner);
        if (!self || !__atomic_load_n(&self->channel, __ATOMIC_ACQUIRE)) return;
        if (__atomic_exchange_n(&self->channelChanged, 0u, __ATOMIC_ACQ_REL)) {
            const bool up = __atomic_load_n(&self->channelUp, __ATOMIC_ACQUIRE) != 0;
            // A down/up pair may coalesce into one event. Remember the loss so the codec starts over.
            if (__atomic_exchange_n(&self->channelLost, 0u, __ATOMIC_ACQ_REL)) {
                self->request->cancelTimeout();
                IOSimpleLockLock(self->ringLock);
                self->ringCount = 0;        // what came before the break is no answer to what is asked after it
                IOSimpleLockUnlock(self->ringLock);
                self->resetCodec();
                self->wasUp = false;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
                gAskTaken = gAskDone;   // the cycles count from 0 again: take the wish up anew
#endif
            }
            const bool before = self->wasUp;
            self->wasUp = up;
            if (up && !before) {
                native_battery_stats[0] = self->published ? 4 : 3;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
                self->connection = wuji_pmic_connection();   // before the first request; if it is another one by now, channelLost says so
#endif
                uint8_t enable[SHENG_BATTMGR_ENABLE_BYTES];
                sheng_adsp_send(self->channel, enable, sheng_battmgr_enable_request(enable));
                sheng_battmgr_refresh(&self->bm, 1);
                self->pump();
                self->refresh->setTimeoutMS(kRefreshMs);
            }
            if (!up && before) {
                self->request->cancelTimeout();
                self->resetCodec();
            }
        }
        if (__atomic_load_n(&gQuiet, __ATOMIC_ACQUIRE) == 1) self->pump();
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        const bool woke = __atomic_load_n(&gQuiet, __ATOMIC_ACQUIRE) == 3;
        if (!woke) {self->takeAsk(); self->takeLimit();}
#endif
        if (self->wasUp && self->bm.cycles_done > 0 &&
            __atomic_load_n(&gShutdownRequested, __ATOMIC_ACQUIRE) == 0u &&
            __atomic_load_n(&gPolicyGen, __ATOMIC_ACQUIRE) != self->policySeenGen) {
            ShengBatterySnapshot snap;
            sheng_battmgr_snapshot(&self->bm, &snap);
            self->reconcileChargeControl(snap);
            self->pump();
        }
        if (__atomic_load_n(&gShutdownRequested, __ATOMIC_ACQUIRE) != 0u) {
            self->pump();
        }
        for (;;) {
            uint8_t data[kMessage];
            uint32_t length = 0;
            IOSimpleLockLock(self->ringLock);
            if (self->ringCount) {
                auto &slot = gRing[self->ringHead];
                length = slot.length;
                memcpy(data, slot.data, length);
                self->ringHead = (self->ringHead + 1) % kRing;
                self->ringCount--;
            }
            IOSimpleLockUnlock(self->ringLock);
            if (!length) break;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            self->answerCame(data, length);
#endif
            const bool wasCurr = self->bm.chg_curr_in_flight != 0u;
            const bool wasCtrl = self->bm.chg_ctrl_in_flight != 0u;
            const int result = sheng_battmgr_receive(&self->bm, data, length);
            if (result == BmAnswer || result == BmCycleDone) {
                self->request->cancelTimeout();
                const uint64_t now = uptimeNs();
                if (wasCurr && !self->bm.chg_curr_in_flight) {
                    if (self->bm.chg_curr_result != 0) {
                        self->currFailCount++;
                        const bool rest = self->bm.chg_curr_if_ua >= 1000000u;
                        self->currNextRetryNs = now + backoffNs(self->currFailCount, rest ? kRetryMaxRestoreNs : kRetryMaxNormalNs);
                        __atomic_store_n(&gLastPmicRc, self->bm.chg_curr_result, __ATOMIC_RELEASE);
                    } else if (self->bm.chg_curr_acked_valid) {
                        self->currFailCount = 0;
                        self->currNextRetryNs = 0;
                    }
                }
                if (wasCtrl && !self->bm.chg_ctrl_in_flight) {
                    if (self->bm.chg_ctrl_result != 0) {
                        self->ctrlFailCount++;
                        const bool rest = self->bm.chg_ctrl_if_target >= 100u;
                        self->ctrlNextRetryNs = now + backoffNs(self->ctrlFailCount, rest ? kRetryMaxRestoreNs : kRetryMaxNormalNs);
                        __atomic_store_n(&gLastPmicRc, self->bm.chg_ctrl_result, __ATOMIC_RELEASE);
                    } else if (self->bm.chg_ctrl_acked_valid) {
                        self->ctrlFailCount = 0;
                        self->ctrlNextRetryNs = 0;
                    }
                }
                if (result == BmAnswer && self->wasUp && self->bm.cycles_done > 0 &&
                    __atomic_load_n(&gShutdownRequested, __ATOMIC_ACQUIRE) == 0u &&
                    (wasCurr || wasCtrl ||
                     ((self->bm.valid >> BmThermalLevel) & 1ull) ||
                     ((self->bm.valid >> BmChargeLimitMax) & 1ull) ||
                     ((self->bm.valid >> BmChgCtrlEnd) & 1ull))) {
                    ShengBatterySnapshot snap;
                    sheng_battmgr_snapshot(&self->bm, &snap);
                    self->reconcileChargeControl(snap);
                }
            }
            self->handle(result);
        }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        uint32_t over = 3;                  // an answer that came late, to a question of before, is no answer to the next one
        if (!woke || !__atomic_compare_exchange_n(&gQuiet, &over, 0u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return;
        self->pump();
        self->takeAsk();
#endif
    }
    static void requestAction(OSObject *owner, IOTimerEventSource *) {
        WujiBattery *self = OSDynamicCast(WujiBattery, owner);
        if (!self || !self->wasUp) return;
        const bool wasCurr = self->bm.chg_curr_in_flight != 0u;
        const bool wasCtrl = self->bm.chg_ctrl_in_flight != 0u;
        const uint32_t before = self->bm.cycles_done;
        sheng_battmgr_timeout(&self->bm);
        const uint64_t now = uptimeNs();
        if (wasCurr) {
            self->currFailCount++;
            const bool rest = self->bm.chg_curr_if_ua >= 1000000u;
            self->currNextRetryNs = now + backoffNs(self->currFailCount, rest ? kRetryMaxRestoreNs : kRetryMaxNormalNs);
            __atomic_store_n(&gLastPmicRc, -60, __ATOMIC_RELEASE);
        } else if (wasCtrl) {
            self->ctrlFailCount++;
            const bool rest = self->bm.chg_ctrl_if_target >= 100u;
            self->ctrlNextRetryNs = now + backoffNs(self->ctrlFailCount, rest ? kRetryMaxRestoreNs : kRetryMaxNormalNs);
            __atomic_store_n(&gLastPmicRc, -60, __ATOMIC_RELEASE);
        }
        if ((wasCurr || wasCtrl) && self->bm.cycles_done > 0 &&
            __atomic_load_n(&gShutdownRequested, __ATOMIC_ACQUIRE) == 0u) {
            ShengBatterySnapshot snap;
            sheng_battmgr_snapshot(&self->bm, &snap);
            self->reconcileChargeControl(snap);
        }
        self->handle(self->bm.cycles_done != before ? BmCycleDone : BmAnswer);
    }
    static void refreshAction(OSObject *owner, IOTimerEventSource *sender) {
        WujiBattery *self = OSDynamicCast(WujiBattery, owner);
        if (!self || !self->wasUp) return;
        if (__atomic_load_n(&gShutdownRequested, __ATOMIC_ACQUIRE) != 0u) return;
        sheng_battmgr_refresh(&self->bm, ++self->refreshes % kSlowEvery == 0);
        self->handle(BmAnswer);
        sender->setTimeoutMS(gGuardFast ? kLowRefreshMs : kRefreshMs);   // wuji b11: every 10 s while low on battery power
    }
    static IOReturn pmShutdownHandler(void *target, void *, UInt32 messageType, IOService *, void *, vm_size_t) {
        if (messageType != kIOMessageSystemWillPowerOff && messageType != kIOMessageSystemWillRestart) {
            return kIOReturnSuccess;
        }
        WujiBattery *self = static_cast<WujiBattery *>(target);
        if (self) {
            self->runShutdownRestore(messageType == kIOMessageSystemWillPowerOff ? "PowerOff" : "Restart");
        }
        return kIOReturnSuccess;
    }

public:
    void poke() {inbox->interruptOccurred(nullptr, nullptr, 0);}
    bool up() {return __atomic_load_n(&channelUp, __ATOMIC_ACQUIRE);}
    // Early schedulable PM shutdown/restart restore: freezes new policy writes and dispatches onto
    // the original WujiBattery work loop to drain in-flight GLINK traffic, serially restore saved
    // charge limits, and confirm readback within a bounded deadline.
    void runShutdownRestore(const char *reason) {
        uint32_t expected = ShutdownIdle;
        if (!__atomic_compare_exchange_n(&gShutdownState, &expected, (uint32_t)ShutdownRequested,
                                         false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            return;
        }
        const uint32_t initMask = __atomic_load_n(&gQuiesceRestoreNeeded, __ATOMIC_ACQUIRE);
        __atomic_store_n(&gShutdownRequested, 1u, __ATOMIC_RELEASE);
        __atomic_add_fetch(&gPolicyGen, 1u, __ATOMIC_ACQ_REL);
        WUJI_LOG("baldur battery: PM %s restore start (mask=0x%x up=%u)\n", reason, initMask, up() ? 1u : 0u);

        if (!up()) {
            __atomic_store_n(&gQuiet, 2u, __ATOMIC_RELEASE);
            __atomic_store_n(&gShutdownMaskRemaining, initMask, __ATOMIC_RELEASE);
            __atomic_store_n(&gShutdownState, initMask == 0u ? (uint32_t)ShutdownDone : (uint32_t)ShutdownFailed, __ATOMIC_RELEASE);
            return;
        }

        poke();
        const uint64_t deadline = uptimeNs() + (uint64_t)kShutdownDeadlineMs * 1000000ull;
        while (uptimeNs() < deadline) {
            const uint32_t st = __atomic_load_n(&gShutdownState, __ATOMIC_ACQUIRE);
            if (st == ShutdownDone || st == ShutdownFailed) break;
            if (!up()) break;
            IOSleep(10);
        }
        uint32_t st = __atomic_load_n(&gShutdownState, __ATOMIC_ACQUIRE);
        if (st == ShutdownRequested) {
            const uint32_t rem = __atomic_load_n(&gQuiesceRestoreNeeded, __ATOMIC_ACQUIRE);
            __atomic_store_n(&gQuiet, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&gShutdownMaskRemaining, rem, __ATOMIC_RELEASE);
            __atomic_store_n(&gShutdownState, rem == 0u ? (uint32_t)ShutdownDone : (uint32_t)ShutdownFailed, __ATOMIC_RELEASE);
            st = __atomic_load_n(&gShutdownState, __ATOMIC_ACQUIRE);
        }
        WUJI_LOG("baldur battery: PM %s restore finished (state=%u remaining_mask=0x%x)\n",
                 reason, st, __atomic_load_n(&gQuiesceRestoreNeeded, __ATOMIC_ACQUIRE));
    }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    uint64_t lastCell(struct wuji_cell *c) {
        IOSimpleLockLock(ringLock);
        *c = cell;
        const uint64_t at = cellAt;
        IOSimpleLockUnlock(ringLock);
        return at;
    }
#endif
    bool startBattery() {
        // wuji: reads only unless asked (pandora's rule); sheng's codec defaults to 900 mA on a computer's port.
        uint32_t ma = 0;
        PE_parse_boot_argn("usb-sdp-ma", &ma, sizeof ma);
        sdpLimit = ma > 3000 ? 3000000u : ma * 1000u;
        uint32_t qti = 1;
        PE_parse_boot_argn("wuji-battery-qti", &qti, sizeof qti);
        qtiIds = qti != 0;
        uint32_t limitArg = 0;
        if (PE_parse_boot_argn("baldur-charge-limit", &limitArg, sizeof limitArg)) {
            if (limitArg == 0u || (limitArg >= kChargeLimitMin && limitArg <= kChargeLimitMax)) {
                __atomic_store_n(&gChargeLimit, limitArg, __ATOMIC_RELEASE);
                WUJI_LOG("baldur battery: boot-arg baldur-charge-limit=%u\n", limitArg);
            }
        }
        resetCodec();
        loop = IOWorkLoop::workLoop();
        ringLock = IOSimpleLockAlloc();
        if (!gSnapLock) gSnapLock = IOSimpleLockAlloc();
        inbox = IOInterruptEventSource::interruptEventSource(this, &WujiBattery::inboxAction);
        request = IOTimerEventSource::timerEventSource(this, &WujiBattery::requestAction);
        refresh = IOTimerEventSource::timerEventSource(this, &WujiBattery::refreshAction);
        if (!loop || !ringLock || !gSnapLock || !inbox || !request || !refresh || loop->addEventSource(inbox) != kIOReturnSuccess ||
            loop->addEventSource(request) != kIOReturnSuccess || loop->addEventSource(refresh) != kIOReturnSuccess)
            return false;
        native_battery_stats[0] = 1;
        publishTelemetrySnap(nullptr);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        wuji_pmic_start();
        __atomic_store_n(&gInbox, inbox, __ATOMIC_RELEASE);
        const ShengAdspClient client = {&WujiBattery::dspState, &WujiBattery::dspReceive, &wuji_pmic_sent, &wuji_pmic_lost};
#else
        const ShengAdspClient client = {&WujiBattery::dspState, &WujiBattery::dspReceive, nullptr, nullptr};
#endif
        // wuji: the SOCCP's channel (sheng: "PMIC_RTR_ADSP_APPS" on its DSP); sheng's four 1 KiB receive intents, not the initiator.
        ShengAdspChannel *opened = sheng_adsp_channel("PMIC_RTR_SOCCP_APPS", 1024, 4, 0, &client, this);
        if (!opened) return false;
        native_battery_stats[0] = 2;   // before the store: the work loop sets 3 once it sees the channel up
        __atomic_store_n(&channel, opened, __ATOMIC_RELEASE);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        wuji_pmic_channel(opened);
#endif
        // The channel may have come up (dspState) before `channel` was set, when inboxAction returned without consuming the event:
        // look again now (channelChanged is still set in that case; otherwise the action only drains the empty ring).
        poke();
        if (IOService::getPMRootDomain()) {
            pmNotifier = registerPrioritySleepWakeInterest(&WujiBattery::pmShutdownHandler, this, nullptr);
        }
        __atomic_store_n(&gBattery, this, __ATOMIC_RELEASE);
        return true;
    }
};
OSDefineMetaClassAndStructors(WujiBattery, IOPMPowerSource)
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// kern.wuji_usb_ma (BootDiagExport.c): how much may be drawn from a computer's port, until it is unplugged or the next boot. The caller knows
// the port and what else hangs on it. The firmware still backs off when the voltage sags.
extern "C" int wuji_battery_usb_limit(uint32_t ma) {
    if (ma < 500 || ma > 2000) return EINVAL;
    IOInterruptEventSource *inbox = __atomic_load_n(&gInbox, __ATOMIC_ACQUIRE);
    if (!inbox) return ENXIO;
    __atomic_store_n(&gUsbMa, ma, __ATOMIC_RELEASE);
    inbox->interruptOccurred(nullptr, nullptr, 0);
    return 0;
}
extern "C" void wuji_battery_cycle(uint32_t number) {
    __atomic_store_n(&gAsk, number, __ATOMIC_RELEASE);
    if (IOInterruptEventSource *inbox = __atomic_load_n(&gInbox, __ATOMIC_ACQUIRE)) inbox->interruptOccurred(nullptr, nullptr, 0);
}
#endif

// LegacyDisplayProbe.cpp's late probe. wuji-battery: 0 (default) nothing, 1 the SOCCP survey only (reads), 2 the SOCCP attach and this
// service, 3 as 2 with the SOCCP loaded and started first when it is not ready (WujiSoccpStart.c).
// The class registers through the kernel's own initializers, as WujiBacklight's does.
extern "C" void wuji_battery_start(void) {
    unsigned mode = 2;
    PE_parse_boot_argn("wuji-battery", &mode, sizeof mode);
    if (!mode || native_battery_stats[0]) return;
    wuji_soccp_probe(mode);
    if (mode < 2) return;
    static bool gMetaInit = false;
    if (!gMetaInit) {
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (!handle) {native_battery_stats[0] = -1; WUJI_LOG("wuji battery: preModLoad failed\n"); return;}
        wuji_battery_static_init();
        if (OSMetaClass::postModLoad(handle) != 0) {native_battery_stats[0] = -1; WUJI_LOG("wuji battery: postModLoad failed\n"); return;}
        gMetaInit = true;
    }
    if (!gRing) gRing = static_cast<RingSlot *>(IOMallocZeroData(kRing * sizeof(RingSlot)));
    if (!gRing) {native_battery_stats[0] = -1; return;}
    WujiBattery *battery = OSTypeAlloc(WujiBattery);
    if (!battery || !battery->init() || !battery->attach(IOService::getPlatform())) {
        if (battery) battery->release();
        native_battery_stats[0] = -1;
        WUJI_LOG("wuji battery: service not created\n");
        return;
    }
    if (!battery->startBattery()) {
        native_battery_stats[0] = native_battery_stats[0] > 0 ? -native_battery_stats[0] - 1 : -1;
        battery->detach(IOService::getPlatform());
        battery->release();
        WUJI_LOG("wuji battery: service not started (%d)\n", native_battery_stats[0]);
        return;
    }
    battery->release();  // the platform's attachment keeps it
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// ---- the whole machine's sleep (WujiSleep.cpp) ----
// Whether this image has the battery at all: only then may it be left out.
static bool wanted() {
    unsigned mode = 2;
    (void)PE_parse_boot_argn("wuji-battery", &mode, sizeof mode);
    return mode >= 2;
}
extern "C" int32_t wuji_battery_cell(struct wuji_cell *cell) {
    WujiBattery *battery = __atomic_load_n(&gBattery, __ATOMIC_ACQUIRE);
    const uint64_t at = battery ? battery->lastCell(cell) : 0, now = mach_absolute_time();
    uint64_t ns = 0;
    if (!at) return wanted() ? -2 : -1;
    cell->low = cell->low || __atomic_load_n(&gGuardState, __ATOMIC_ACQUIRE) != GuardIdle;
    if (now > at) absolutetime_to_nanoseconds(now - at, &ns);
    return ns / 1000000000ull > 0x7fffffffull ? 0x7fffffff : (int32_t)(ns / 1000000000ull);
}
// No request out and none goes out. 0, ENOTSUP: no battery on this image, ENXIO: it did not come up or its channel is down, ETIMEDOUT. The channel and the co-processor stay on.
extern "C" int wuji_battery_sleep(uint32_t limit) {
    WujiBattery *battery = __atomic_load_n(&gBattery, __ATOMIC_ACQUIRE);
    if (!wanted()) return ENOTSUP;
    if (!battery || native_battery_stats[0] < 4 || !battery->up()) return ENXIO;
    __atomic_store_n(&gQuiet, 1u, __ATOMIC_RELEASE);
    battery->poke();
    const uint64_t until = uptimeNs() + limit * 1000000ull;
    while (__atomic_load_n(&gQuiet, __ATOMIC_ACQUIRE) != 2) {
        if (uptimeNs() >= until) return ETIMEDOUT;
        IOSleep(5);
    }
    return 0;
}
extern "C" void wuji_battery_wake(void) {
    if (__atomic_load_n(&gQuiet, __ATOMIC_ACQUIRE)) __atomic_store_n(&gQuiet, 3u, __ATOMIC_RELEASE);
    if (WujiBattery *battery = __atomic_load_n(&gBattery, __ATOMIC_ACQUIRE)) battery->poke();
}
#endif

// ---- BALDUR M11 Charge Control, Bypass Charging & Telemetry C API ----
extern "C" int baldur_battery_get_charge_limit(void) {
    return (int)__atomic_load_n(&gChargeLimit, __ATOMIC_ACQUIRE);
}

extern "C" int baldur_battery_set_charge_limit(int value) {
    if (value != 0 && (value < (int)kChargeLimitMin || value > (int)kChargeLimitMax)) {
        return EINVAL;
    }
    if (__atomic_load_n(&gShutdownRequested, __ATOMIC_ACQUIRE) != 0u) {
        return EBUSY;
    }
    __atomic_store_n(&gChargeLimit, (uint32_t)value, __ATOMIC_RELEASE);
    __atomic_add_fetch(&gPolicyGen, 1u, __ATOMIC_ACQ_REL);
    WUJI_LOG("baldur battery: charge_limit=%d\n", value);
    if (WujiBattery *battery = __atomic_load_n(&gBattery, __ATOMIC_ACQUIRE)) {
        battery->poke();
    }
    return 0;
}

extern "C" int baldur_battery_get_bypass_charge(void) {
    return (int)__atomic_load_n(&gBypassWanted, __ATOMIC_ACQUIRE);
}

extern "C" int baldur_battery_set_bypass_charge(int value) {
    if (value != 0 && value != 1) {
        return EINVAL;
    }
    if (__atomic_load_n(&gShutdownRequested, __ATOMIC_ACQUIRE) != 0u) {
        return EBUSY;
    }
    if (value == 1) {
        int32_t stage = 0, pct = 100;
        if (gSnapLock) {
            IOSimpleLockLock(gSnapLock);
            stage = gBattSnap.stage;
            pct = gBattSnap.pct;
            IOSimpleLockUnlock(gSnapLock);
        } else {
            stage = __atomic_load_n(&native_battery_stats[0], __ATOMIC_ACQUIRE);
            pct = __atomic_load_n(&native_battery_stats[1], __ATOMIC_ACQUIRE);
        }
        if (stage >= 4 && pct <= kBypassMinSoc) {
            WUJI_LOG("baldur battery: bypass_charge=1 rejected (SoC %d%% <= %d%%)\n", pct, kBypassMinSoc);
            return EAGAIN;
        }
    }
    __atomic_store_n(&gBypassWanted, (uint32_t)value, __ATOMIC_RELEASE);
    __atomic_add_fetch(&gPolicyGen, 1u, __ATOMIC_ACQ_REL);
    WUJI_LOG("baldur battery: bypass_charge=%d\n", value);
    if (WujiBattery *battery = __atomic_load_n(&gBattery, __ATOMIC_ACQUIRE)) {
        battery->poke();
    }
    return 0;
}

// Terminal PE_halt_restart hook: lock-free, allocation-free, no GLINK sends.
// Actual PMIC restore runs earlier in schedulable IOPMrootDomain WillPowerOff/WillRestart context.
extern "C" void baldur_battery_quiesce(void) {
    const uint32_t st = __atomic_load_n(&gShutdownState, __ATOMIC_ACQUIRE);
    const uint32_t rem = __atomic_load_n(&gQuiesceRestoreNeeded, __ATOMIC_ACQUIRE);
    const uint32_t act = __atomic_load_n(&gBypassActive, __ATOMIC_ACQUIRE);
    if (st == ShutdownIdle && rem == 0u && act == 0u) return;
    printf("BALDUR Battery: terminal quiesce state=%u remaining_mask=0x%x bypass_act=%u\n",
           st, rem, act);
}

static const char *bypassStateName(uint32_t st) {
    switch (st) {
    case BypassPending:   return "pending";
    case BypassCurrLimit: return "curr_limit";
    case BypassAtLimit:   return "at_limit";
    case BypassFailed:    return "failed";
    default:              return "off";
    }
}

static const char *ctrlStateName(uint32_t st) {
    switch (st) {
    case CtrlPending:   return "pending";
    case CtrlConfirmed: return "confirmed";
    case CtrlFailed:    return "failed";
    default:            return "idle";
    }
}

extern "C" size_t baldur_battery_info_text(char *buf, size_t room) {
    if (!buf || room == 0) return 0;
    BattInfoSnap snap = {};
    snap.chgLimMa = -1;
    snap.chgMaxMa = -1;
    snap.usbType = -1;
    snap.tempValid = 0;
    if (gSnapLock) {
        IOSimpleLockLock(gSnapLock);
        snap = gBattSnap;
        IOSimpleLockUnlock(gSnapLock);
    } else {
        snap.stage = __atomic_load_n(&native_battery_stats[0], __ATOMIC_ACQUIRE);
        snap.limit = __atomic_load_n(&gChargeLimit, __ATOMIC_ACQUIRE);
        snap.bypassReq = __atomic_load_n(&gBypassWanted, __ATOMIC_ACQUIRE);
        snap.bypassAct = __atomic_load_n(&gBypassActive, __ATOMIC_ACQUIRE);
        snap.pmicRc = __atomic_load_n(&gLastPmicRc, __ATOMIC_ACQUIRE);
    }

    const int ac = (snap.flags >> 1) & 1;
    const int chg = (snap.flags >> 2) & 1;
    const int full = (snap.flags >> 3) & 1;
    const int64_t mw = (snap.mv > 0) ? ((int64_t)snap.mv * (int64_t)snap.ma / 1000) : 0;
    const int64_t usbMw = (snap.usbMv > 0 && snap.usbMa > 0) ? ((int64_t)snap.usbMv * (int64_t)snap.usbMa / 1000) : 0;
    const int32_t tempDc = snap.tempValid ? (snap.tempRaw / 10) : -999;

    const char *state = "offline";
    if (snap.stage >= 4) {
        if (!ac) state = "discharging";
        else if (snap.bypassState == BypassCurrLimit) state = "bypass";
        else if (snap.bypassState == BypassAtLimit) state = "limit";
        else if (full) state = "full";
        else if (snap.limit >= kChargeLimitMin && snap.limit < kChargeLimitMax &&
                 snap.pct >= (int32_t)snap.limit && snap.ma >= -300 && snap.ma <= 300) state = "limit";
        else if (chg) state = "charging";
        else state = "idle";
    }

    int n = snprintf(buf, room,
                     "stage=%d pct=%d mv=%d ma=%d mw=%lld temp_valid=%d temp_dc=%d ac=%d chg=%d full=%d "
                     "usb_mv=%d usb_ma=%d usb_mw=%lld usb_type=%d state=%s "
                     "bypass_req=%u bypass_act=%u bypass_state=%s ctrl_state=%s "
                     "limit=%u chg_lim_ma=%d chg_max_ma=%d pmic_rc=%d gen=%u qmask=%u\n",
                     snap.stage, snap.pct, snap.mv, snap.ma, (long long)mw,
                     snap.tempValid, tempDc, ac, chg, full,
                     snap.usbMv > 0 ? snap.usbMv : 0, snap.usbMa > 0 ? snap.usbMa : 0,
                     (long long)usbMw, snap.usbType, state,
                     snap.bypassReq, snap.bypassAct,
                     bypassStateName(snap.bypassState), ctrlStateName(snap.ctrlState),
                     snap.limit, snap.chgLimMa, snap.chgMaxMa, snap.pmicRc,
                     snap.policyGen, snap.quiesceMask);
    if (n < 0) {
        buf[0] = '\0';
        return 1;
    }
    return ((size_t)n < room) ? (size_t)n + 1 : room;
}
