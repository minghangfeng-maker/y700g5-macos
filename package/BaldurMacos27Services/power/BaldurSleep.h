// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P) Platform Sleep
// pure logic, hardware constants, ArmCpu ABI mirror, and kernel C API.
//
// Authoritative TB323FU hardware verification:
//   - Stock vendor_boot_a.img FDT #12 (CanoeP v2.0, qcom,msm-id=<0x295 0x20000>):
//       /soc/pinctrl@f000000 (qcom,canoe-tlmm):
//         tile base = 0x0f100000, stride = 0x1000, INTR_CFG = +0x08,
//         TARGET_PROC = bits[10:8] (3 = AP), INTR_ENABLE = bit 0.
//         qcom,gpios-reserved = <38 39 74 119 120 144 145 146 147>.
//       /soc/interrupt-controller@b220000 (qcom,canoe-pdc):
//         qcom,pdc-ranges starts at PDC pin 0 -> GIC SPI 0x2e9 (745), count 38.
//       /soc/arbiter@c400000/spmi@c426000 (SPMI bus 0):
//         interrupts-extended = <&pdc 1 IRQ_TYPE_LEVEL_HIGH> -> GIC SPI 746 -> INTID 778.
//       /soc/arbiter@c400000/spmi@c426000/pmk8850@0/pon_hlos@1300:
//         PPID 0x013, pwrkey = bit 7 (0x80), resin = bit 6 (0x40), RT_STS = 0x10.
//   - Stock xbl_cfg_3_1116c.dts:
//       pinctrl@f100000: ngpios = <0xd9> (217 standard GPIOs: 0..216; pin 217 is
//       special UFS_RESET outside the standard per-GPIO INTR_CFG array).
//       qup1_se4 (GPIOs 36..39) and qup1_se2 (GPIOs 40..43) are unused by TB323FU
//       HLOS and conservatively skipped alongside qcom,gpios-reserved so Gunyah/TZ
//       XPU can never raise an SError on TLMM access.
#ifndef BALDUR_SLEEP_H
#define BALDUR_SLEEP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
#ifdef KERNEL
#include <libkern/libkern.h>
#else
#include <stdio.h>
#endif
#endif

// Mirror ArmCpuSleep.h ABI when ArmCpuSleep.h is not directly included.
#ifndef ARMCPU_SLEEP_H
#ifdef __cplusplus
extern "C" {
#endif

struct armcpu_sleep_board {
    void (*prepare)(void);
    int (*should_wake)(uint32_t intid);
    void (*restore)(void);
    const uint32_t *wake_spis;
    uint32_t wake_spi_count;
    void (*tick)(void);
    uint32_t tick_s;
};
#define ARMCPU_SLEEP_BOARD_SIZE 56u

enum armcpu_wake_reason {
    ArmcpuWakeNone = 0,
    ArmcpuWakeSource = 1,
    ArmcpuWakeTimer = 2,
    ArmcpuWakeStorm = 3,
};

struct armcpu_sleep_stats {
    uint32_t phase, entries, spurious, last_intid, last_reason, cpu_off_failures;
    uint64_t asleep_ticks;
    uint32_t masked, ticks, unarmed;
};
#define ARMCPU_SLEEP_STATS_SIZE 48u

#ifdef __cplusplus
}
#endif
#endif  // ARMCPU_SLEEP_H

#ifdef __cplusplus
extern "C" {
#endif

// Coordinator entrypoint (Macos27Services.cpp): unconditionally registers the
// read-only kern.baldur_sleep sysctl; starts platform sleep ONLY when boot-arg
// platform-sleep=1 is passed. Completely inert by default (platform-sleep=0).
void baldur_sleep_start(void);
bool baldur_sleep_enabled(void);
// Primary-IRQ-safe callback invoked by BaldurButtons when wake IRQ trips/disarms.
void baldur_sleep_on_wake_irq_lost(void);

// Power-key SPMI/PDC wake helpers implemented in BaldurButtons.cpp.
// Never called unless platform-sleep=1 is active.
bool baldur_buttons_sleep_arm(void);
void baldur_buttons_sleep_disarm(void);
int baldur_buttons_sleep_check(void);
bool baldur_buttons_sleep_irq_ready(void);
bool baldur_buttons_sleep_irq_tripped(void);
void baldur_buttons_sleep_stats(uint32_t *outIrqs, uint32_t *outForeign, uint32_t *outSpurious);

#ifdef __cplusplus
}  // extern "C"

namespace baldur_sleep {

// ---- ABI checks against package/BaldurArmCpu/ArmCpuSleep.h ----
static_assert(sizeof(struct armcpu_sleep_board) == ARMCPU_SLEEP_BOARD_SIZE,
              "armcpu_sleep_board size mismatch with ArmCpuSleep.h");
static_assert(sizeof(struct armcpu_sleep_stats) == ARMCPU_SLEEP_STATS_SIZE,
              "armcpu_sleep_stats size mismatch with ArmCpuSleep.h");
static_assert(offsetof(struct armcpu_sleep_board, prepare) == 0u, "prepare offset");
static_assert(offsetof(struct armcpu_sleep_board, should_wake) == 8u, "should_wake offset");
static_assert(offsetof(struct armcpu_sleep_board, restore) == 16u, "restore offset");
static_assert(offsetof(struct armcpu_sleep_board, wake_spis) == 24u, "wake_spis offset");
static_assert(offsetof(struct armcpu_sleep_board, wake_spi_count) == 32u, "wake_spi_count offset");
static_assert(offsetof(struct armcpu_sleep_board, tick) == 40u, "tick offset");
static_assert(offsetof(struct armcpu_sleep_board, tick_s) == 48u, "tick_s offset");

static_assert(offsetof(struct armcpu_sleep_stats, phase) == 0u, "phase offset");
static_assert(offsetof(struct armcpu_sleep_stats, entries) == 4u, "entries offset");
static_assert(offsetof(struct armcpu_sleep_stats, spurious) == 8u, "spurious offset");
static_assert(offsetof(struct armcpu_sleep_stats, last_intid) == 12u, "last_intid offset");
static_assert(offsetof(struct armcpu_sleep_stats, last_reason) == 16u, "last_reason offset");
static_assert(offsetof(struct armcpu_sleep_stats, cpu_off_failures) == 20u, "cpu_off_failures offset");
static_assert(offsetof(struct armcpu_sleep_stats, asleep_ticks) == 24u, "asleep_ticks offset");
static_assert(offsetof(struct armcpu_sleep_stats, masked) == 32u, "masked offset");
static_assert(offsetof(struct armcpu_sleep_stats, ticks) == 36u, "ticks offset");
static_assert(offsetof(struct armcpu_sleep_stats, unarmed) == 40u, "unarmed offset");

// ---- Verified TB323FU (SM8850P / CanoeP) hardware constants ----
constexpr uint64_t kTlmmBase      = 0x0f100000ULL;
constexpr uint32_t kTlmmPins      = 217u;     // xbl_cfg_3_1116c.dts ngpios = 0xd9 (GPIO 0..216)
constexpr uint32_t kTlmmStride    = 0x1000u;
constexpr uint32_t kIntrCfgOff    = 0x08u;
constexpr uint32_t kIntrEnableBit = 1u << 0;
constexpr uint32_t kTargetShift   = 8u;       // Kaanapali INTR_CFG[10:8]
constexpr uint32_t kTargetMask    = 0x7u;
constexpr uint32_t kTargetAp      = 3u;       // AP target processor ID

struct GpioRange {
    uint32_t start;
    uint32_t count;
};

// Superset of TB323FU CanoeP v2.0 vendor_boot qcom,gpios-reserved
// [38, 39, 74, 119, 120, 144, 145, 146, 147] and SM8850P TZ QUP1 SE4/SE2
// [36..43]. None of these pins are used by TB323FU HLOS drivers.
constexpr GpioRange kReservedRanges[] = {
    {36u, 8u},   // 36..43 (includes stock reserved 38..39 + TZ QUP1 SE4/SE2)
    {74u, 1u},   // 74     (stock reserved)
    {119u, 2u},  // 119..120 (stock reserved)
    {144u, 4u},  // 144..147 (stock reserved)
};
constexpr size_t kReservedRangeCount = sizeof(kReservedRanges) / sizeof(kReservedRanges[0]);

constexpr uint64_t kPdcBase        = 0x0b220000ULL;
constexpr uint32_t kPdcPinSpmi0    = 1u;
constexpr uint32_t kPdcGicSpiBase  = 745u;     // 0x2e9 from vendor_boot qcom,pdc-ranges
constexpr uint32_t kPowerWakeSpi   = kPdcGicSpiBase + kPdcPinSpmi0;  // GIC SPI 746
constexpr uint32_t kPowerWakeIntid = 32u + kPowerWakeSpi;            // GIC INTID 778

// Opt-in NT36536 DT2W wake mapping (baldur-dt2w=1, default 0):
//   pinctrl-kaanapali.c kaanapali_pdc_map { 158, 104 }
//   qcom,pdc-ranges <0x62 0x261 0x20>: 609 + (104 - 98) = GIC SPI 615 -> INTID 647.
constexpr uint32_t kTouchIrqGpio   = 158u;
constexpr uint32_t kPdcPinTouch    = 104u;
constexpr uint32_t kTouchWakeSpi   = 609u + (kPdcPinTouch - 98u);    // GIC SPI 615
constexpr uint32_t kTouchWakeIntid = 32u + kTouchWakeSpi;            // GIC INTID 647

constexpr uint32_t kMinSpiIntid    = 32u;
constexpr uint32_t kMaxSpiIntid    = 1019u;

enum WakeSource : int {
    WakeNone      = 0,
    WakePower     = 1,
    WakeTimer     = 2,
    WakeTouchDt2w = 3,
};

// ---- User-initiated wake / FullWake promotion policy (xnu-12377.121.6) ----
// kIOMessageSystemWillPowerOn is dispatched by IOPMrootDomain::willEnterFullWake()
// (the dark->full promotion path), while a dark wake that never promotes does
// not deliver kIOMessageSystemHasPoweredOn to this backend. Power-key and
// touch-DT2W wakes are user-initiated, so they claim FullWake and request user
// activity directly inside WillPowerOn; HasPoweredOn keeps the same request as
// a fallback. Flag values verified in xnu-12377.121.6:
//   kIOPMWakeEventSource   = 0x1 (IOService.iig:65, IOPMPrivate.h:716)
//   kIOPMWakeEventFullWake = 0x2 (IOService.iig:66)
// NOTE: IOPMPrivate.h:725 reuses 0x2 as kIOPMWakeEventAOTExit; the M17.1
// contract explicitly requires passing 0x1|0x2 for these user wake sources.
constexpr uint32_t kIopmWakeEventSource    = 0x1u;
constexpr uint32_t kIopmWakeEventFullWake  = 0x2u;
constexpr uint32_t kIopmUserWakeClaimFlags = kIopmWakeEventSource | kIopmWakeEventFullWake;

inline bool wake_source_is_user_initiated(int32_t wake_source) {
    return wake_source == WakePower || wake_source == WakeTouchDt2w;
}

// claimSystemWakeEvent() flags for a wake reason observed in WillPowerOn:
// user wakes claim Source|FullWake, timer wakes claim Source only, and
// WakeNone claims nothing.
inline uint32_t power_on_claim_flags(int32_t wake_source) {
    if (wake_source == WakeNone) {
        return 0u;
    }
    return wake_source_is_user_initiated(wake_source)
        ? kIopmUserWakeClaimFlags
        : kIopmWakeEventSource;
}

// requestUserActive() reason string shared by WillPowerOn and HasPoweredOn.
inline const char *user_active_reason(int32_t wake_source) {
    if (wake_source == WakePower) return "baldur power key";
    if (wake_source == WakeTouchDt2w) return "baldur touch dt2w";
    return nullptr;
}

// ---- PDC pin 104 wake programming (PDC v3.2+) ----
// IRQ_i_CFG = 0x110 + 4*i: type[2:0], irq_enable bit 3, gpio_irq_mask bit 4,
// gpio_irq_sts bit 5. Type values follow Linux qcom-pdc pdc_v3_2: falling=2,
// level-high=4, rising=6, dual=7.
constexpr uint32_t kPdcEnable32    = 1u << 3;
constexpr uint32_t kPdcGpioMaskBit = 1u << 4;
constexpr uint32_t kPdcEdgeRising  = 6u;
constexpr uint32_t kPdcEdgeFall    = 2u;
constexpr uint32_t kPdcCfgArmMask  = 0x3fu;  // type[2:0] + enable + gpio mask/sts

// Arm PDC pin 104 as an edge source: clear type and gpio_irq_mask/sts, then set
// irq_enable + edge type. Matches Linux pdc_v3_2 and the SM8850 reference
// PDC arming helper; bits above [5:0] are preserved.
inline uint32_t pdc_cfg_arm_v32(uint32_t cur, bool activeHigh) {
    const uint32_t trig = activeHigh ? kPdcEdgeRising : kPdcEdgeFall;
    return (cur & ~kPdcCfgArmMask) | kPdcEnable32 | trig;
}

inline uint32_t pdc_cfg_disarm_v32(uint32_t cur) {
    return (cur & ~kPdcEnable32) | kPdcGpioMaskBit;
}

inline bool pdc_cfg_armed_v32(uint32_t rb, bool activeHigh) {
    const uint32_t trig = activeHigh ? kPdcEdgeRising : kPdcEdgeFall;
    // Only verify type + irq_enable [3:0]; bits 4/5 are cleared on the write but
    // a status bit may be sticky/read-only, so they must not fail the arm.
    return (rb & 0xfu) == (kPdcEnable32 | trig);
}

// qcom,canoe-pdc second reg (live FDT of TB323FU: <0 0xb220000 0 0x10000
// 0 0x179600f0 0 0xf4>): PDC "SPI interface" bits, one per GIC SPI covered by
// the 0xf4-byte region (SPI 0..1951), where 1 = level and 0 = edge. A PDC GPIO
// wake routed as an edge must clear its bit before enabling the PDC line,
// otherwise the GIC sees a level output.
// SPI 615 -> word (0xf0 + 4*(615/32))/4 = 79, bit 615%32 = 7.
constexpr uint64_t kPdcSpiCfgPagePa = 0x17960000ULL;
constexpr uint32_t kPdcSpiCfgOff    = 0xf0u;
constexpr uint32_t kPdcSpiCfgBytes  = 0xf4u;

inline bool pdc_spi_cfg_pos_valid(uint32_t intid) {
    if (intid < kMinSpiIntid) {
        return false;
    }
    const uint32_t spi = intid - kMinSpiIntid;
    const uint32_t off = kPdcSpiCfgOff + 4u * (spi / 32u);
    return off + 4u <= kPdcSpiCfgOff + kPdcSpiCfgBytes;
}

inline uint32_t pdc_spi_cfg_word_index(uint32_t intid) {
    return (kPdcSpiCfgOff + 4u * ((intid - kMinSpiIntid) / 32u)) / 4u;
}

inline uint32_t pdc_spi_cfg_bit(uint32_t intid) {
    return 1u << ((intid - kMinSpiIntid) % 32u);
}

// ---- TLMM GPIO 158 wake routing (GPIO 158 -> PDC pin 104) ----
// qcom,canoe-tlmm: stride 0x1000, INTR_CFG +0x08, INTR_STATUS +0x0c. Encoding
// verified against Linux pinctrl-msm/pinctrl-kaanapali.c (kaanapali_pdc_map
// {158, 104}) and the SM8850P TLMM references:
//   bit 0      INTR_ENABLE        route to target line (AP summary SPI if target=3)
//   bit 1      INTR_POLARITY      1 for every edge trigger and level-high
//   bits 3:2   INTR_DETECTION     0=level, 1=rising, 2=falling, 3=both
//   bit 4      INTR_RAW_STATUS    latch edges into INTR_STATUS while disabled
//   bit 6      INTR_WAKEUP_PRESENT read-only hardware capability
//   bit 7      INTR_WAKEUP_ENABLE route wakeup edges to the PDC (gated on bit 6)
//   bits 10:8  INTR_TARGET        3 = AP/KPSS
// There is NO separate dir_conn register for this generation: bit 7 is the
// PDC wake-enable ("direct connection"), and the PDC does not see GPIO 158
// unless it is set (Linux pinctrl-msm sets it iff bit 6 is present).
constexpr uint32_t kIntrStatusOff        = 0x0cu;
constexpr uint32_t kIntrPolarityBit      = 1u << 1;
constexpr uint32_t kIntrDetectShift      = 2u;
constexpr uint32_t kIntrDetectMask       = 3u << kIntrDetectShift;
constexpr uint32_t kIntrDetectRising     = 1u << kIntrDetectShift;
constexpr uint32_t kIntrDetectFalling    = 2u << kIntrDetectShift;
constexpr uint32_t kIntrRawStatusBit     = 1u << 4;
constexpr uint32_t kIntrWakeupPresentBit = 1u << 6;
constexpr uint32_t kIntrWakeupEnableBit  = 1u << 7;

// Program GPIO 158 for PDC wake: active edge detection + polarity + raw status
// + AP target, AP interrupt line disabled, and wakeup_enable set only when
// hardware reports wakeup_present. Unrelated bits are preserved.
inline uint32_t intr_cfg_wakeup_arm(uint32_t cur, bool activeHigh) {
    const uint32_t detect = activeHigh ? kIntrDetectRising : kIntrDetectFalling;
    uint32_t v = cur & ~(kIntrEnableBit | kIntrPolarityBit | kIntrDetectMask |
                         (kTargetMask << kTargetShift) | kIntrWakeupEnableBit);
    v |= detect | kIntrPolarityBit | kIntrRawStatusBit | (kTargetAp << kTargetShift);
    if ((cur & kIntrWakeupPresentBit) != 0u) {
        v |= kIntrWakeupEnableBit;
    }
    return v;
}

// Drop the PDC wake route and AP line enable; leave detection/target as armed
// so the next arm only has to re-set wakeup_enable (reference disarm).
inline uint32_t intr_cfg_wakeup_disarm(uint32_t cur) {
    return cur & ~(kIntrWakeupEnableBit | kIntrEnableBit);
}

// Arm succeeds ONLY when the edge route to the PDC is actually in place:
// wakeup_enable bit 7 stuck on readback (hardware bit 6 wakeup_present gated
// it), the AP interrupt line is off, and the falling/rising detector + AP
// target match. A pin that reports wakeup_present=0 cannot set bit 7 and must
// fail closed so DT2W is never published as armed without a usable wake path.
inline bool intr_cfg_wakeup_armed(uint32_t cfg, bool activeHigh) {
    const uint32_t detect = activeHigh ? kIntrDetectRising : kIntrDetectFalling;
    return (cfg & kIntrDetectMask) == detect &&
           (cfg & kIntrEnableBit) == 0u &&
           (cfg & kIntrWakeupEnableBit) != 0u &&
           ((cfg >> kTargetShift) & kTargetMask) == kTargetAp;
}

// ---- Terminal shutdown / init / sleep-callback serialization gate ----
// Serializes sleepInitThread registration, WillSleep/HasPoweredOn/WillNotSleep
// callbacks, and WillPowerOff/WillRestart teardown so:
//   1. Once shutting_down=1 is latched, no late init thread can re-register
//      ArmCpu sleep hooks and no new sleep callback can start.
//   2. Shutdown teardown waits for any in-flight sleep callback or init
//      registration critical section to exit BEFORE unregistering hooks.
struct SleepLifecycleGate {
    volatile uint32_t shutting_down;    // terminal latch (0 -> 1, never clears)
    volatile uint32_t sleep_cb_active;  // count of in-flight WillSleep/WillNotSleep/HasPoweredOn
    volatile uint32_t init_active;      // count of in-flight init registration critical sections

    bool is_shutting_down() const {
        return __atomic_load_n(&shutting_down, __ATOMIC_SEQ_CST) != 0u;
    }

    bool enter_sleep_callback() {
        if (is_shutting_down()) {
            return false;
        }
        __atomic_fetch_add(&sleep_cb_active, 1u, __ATOMIC_SEQ_CST);
        if (is_shutting_down()) {
            __atomic_fetch_sub(&sleep_cb_active, 1u, __ATOMIC_SEQ_CST);
            return false;
        }
        return true;
    }

    void leave_sleep_callback() {
        __atomic_fetch_sub(&sleep_cb_active, 1u, __ATOMIC_SEQ_CST);
    }

    bool enter_init_critical() {
        if (is_shutting_down()) {
            return false;
        }
        __atomic_fetch_add(&init_active, 1u, __ATOMIC_SEQ_CST);
        if (is_shutting_down()) {
            __atomic_fetch_sub(&init_active, 1u, __ATOMIC_SEQ_CST);
            return false;
        }
        return true;
    }

    void leave_init_critical() {
        __atomic_fetch_sub(&init_active, 1u, __ATOMIC_SEQ_CST);
    }

    // Latches terminal shutting_down=1 and waits boundedly for all in-flight
    // sleep callbacks and init critical sections to drain.
    // Returns true if cleanly drained, false on wait timeout.
    template <typename WaitStepFn>
    bool begin_shutdown_and_drain(unsigned max_steps, WaitStepFn &&wait_step) {
        __atomic_store_n(&shutting_down, 1u, __ATOMIC_SEQ_CST);
        for (unsigned i = 0u; i < max_steps; ++i) {
            if (__atomic_load_n(&sleep_cb_active, __ATOMIC_SEQ_CST) == 0u &&
                __atomic_load_n(&init_active, __ATOMIC_SEQ_CST) == 0u) {
                return true;
            }
            wait_step();
        }
        return (__atomic_load_n(&sleep_cb_active, __ATOMIC_SEQ_CST) == 0u &&
                __atomic_load_n(&init_active, __ATOMIC_SEQ_CST) == 0u);
    }

    void begin_shutdown_only() {
        __atomic_store_n(&shutting_down, 1u, __ATOMIC_SEQ_CST);
    }

    template <typename WaitStepFn>
    bool wait_drained(unsigned max_steps, WaitStepFn &&wait_step) {
        for (unsigned i = 0; i < max_steps; ++i) {
            if (__atomic_load_n(&sleep_cb_active, __ATOMIC_SEQ_CST) == 0u &&
                __atomic_load_n(&init_active, __ATOMIC_SEQ_CST) == 0u) {
                return true;
            }
            wait_step();
        }
        return (__atomic_load_n(&sleep_cb_active, __ATOMIC_SEQ_CST) == 0u &&
                __atomic_load_n(&init_active, __ATOMIC_SEQ_CST) == 0u);
    }

    // Terminal shutdown helper: latches shutting_down=1 permanently and ONLY
    // invokes teardown_fn() when all in-flight callbacks/init sections drained.
    // If timed out with in-flight callbacks still running, skips teardown_fn()
    // so live callback structures are never torn down mid-execution while
    // shutting_down=1 stays permanently latched.
    template <typename WaitStepFn, typename TeardownFn>
    bool shutdown_and_teardown_if_drained(unsigned max_steps,
                                          WaitStepFn &&wait_step,
                                          TeardownFn &&teardown_fn) {
        const bool drained = begin_shutdown_and_drain(max_steps, wait_step);
        if (drained) {
            teardown_fn();
        }
        return drained;
    }
};

// ---- Serialized Wi-Fi sleep suspend/resume coordinator (P1-8) ----
// Serializes WillSleep suspend(true) against WillNotSleep/HasPoweredOn/Shutdown
// resume(false) via a caller-provided lock (IOLock in kernel, std::mutex in host
// tests) plus a monotonic epoch, making flag==0 && paused==1 impossible.
struct WifiSleepCoordinator {
    volatile uint32_t epoch;
    volatile uint32_t suspended;

    uint32_t begin_sleep_cycle() {
        return __atomic_add_fetch(&epoch, 1u, __ATOMIC_SEQ_CST);
    }

    uint32_t bump_epoch() {
        return __atomic_add_fetch(&epoch, 1u, __ATOMIC_SEQ_CST);
    }

    uint32_t current_epoch() const {
        return __atomic_load_n(&epoch, __ATOMIC_SEQ_CST);
    }

    bool is_suspended() const {
        return __atomic_load_n(&suspended, __ATOMIC_ACQUIRE) != 0u;
    }

    template <typename LockFn, typename UnlockFn, typename IsShuttingDownFn, typename SuspendFn>
    bool suspend_serialized(uint32_t sleep_epoch,
                            LockFn &&lock_fn,
                            UnlockFn &&unlock_fn,
                            IsShuttingDownFn &&is_shutting_down,
                            SuspendFn &&suspend_fn) {
        lock_fn();
        if (is_shutting_down() || current_epoch() != sleep_epoch) {
            unlock_fn();
            return false;
        }
        __atomic_store_n(&suspended, 1u, __ATOMIC_SEQ_CST);
        const bool ok = suspend_fn(true);
        if (!ok) {
            __atomic_store_n(&suspended, 0u, __ATOMIC_SEQ_CST);
            unlock_fn();
            return false;
        }
        if (is_shutting_down() || current_epoch() != sleep_epoch) {
            __atomic_store_n(&suspended, 0u, __ATOMIC_SEQ_CST);
            (void)suspend_fn(false);
            unlock_fn();
            return false;
        }
        unlock_fn();
        return true;
    }

    template <typename LockFn, typename UnlockFn, typename SuspendFn>
    bool resume_serialized(LockFn &&lock_fn,
                           UnlockFn &&unlock_fn,
                           SuspendFn &&suspend_fn) {
        (void)bump_epoch();
        (void)suspend_fn(false);
        lock_fn();
        const bool confirmed = suspend_fn(false);
        if (confirmed) {
            __atomic_store_n(&suspended, 0u, __ATOMIC_SEQ_CST);
        }
        unlock_fn();
        return confirmed;
    }
};

// ---- DT2W WillSleep arming helpers with strict clear_pending check & shutdown guards (P1-6 + P1-8) ----
enum Dt2wArmResult : uint32_t {
    Dt2wArmOk              = 0u,
    Dt2wArmAbortedShutdown = 1u,
    Dt2wArmTouchEnterFail  = 2u,
    Dt2wArmPdcFail         = 3u,
    Dt2wArmClearPendFail   = 4u,
    Dt2wArmUnmaskFail      = 5u,
    Dt2wArmGpioFail        = 6u,
    // Decision-only codes recorded in kern.baldur_sleep dt2w_arm_rc.
    Dt2wArmSkippedDisabled         = 7u,
    Dt2wArmSkippedNotAttached      = 8u,
    Dt2wArmSkippedAlreadyArmed     = 9u,
    Dt2wArmSkippedTouchUnavailable = 10u,
    Dt2wArmNotAttempted            = 255u,
};

// NT36536 mode-switch settle: after the 0x13 wakeup-gesture host command the
// IRQ line needs >= 30 ms to settle before armcpu_spi_clear_pending(647); use
// 35 ms for margin. Only the full DT2W WillSleep park path waits (never normal
// touch and never the already-parked re-arm).
constexpr uint32_t kDt2wStabilizeMs = 35u;
static_assert(kDt2wStabilizeMs >= 30u && kDt2wStabilizeMs <= 50u,
              "DT2W 0x13 settle window must stay within 30..50 ms");

enum Dt2wSleepArmMode : uint32_t {
    Dt2wSleepArmNone         = 0u,
    Dt2wSleepArmFull         = 1u,  // park touch (0x13), settle, arm GPIO/PDC/GIC
    Dt2wSleepArmResumeParked = 2u,  // touch already parked in 0x13: arm GPIO/PDC/GIC only
};

struct Dt2wSleepArmPlan {
    Dt2wArmResult rc;      // Dt2wArmOk when mode != Dt2wSleepArmNone
    Dt2wSleepArmMode mode;
};

// Pure WillSleep decision for DT2W. Covers both the first sleep entry
// (entered == true) and the DarkWake -> Maintenance Sleep re-entry where the
// sleep hold is still owned (entered == false): once the previous wake's
// sleepRestore() disarmed PDC pin 104 / INTID 647, the sleep must be re-armed.
// An already armed DT2W is never re-armed, and an already parked NT36536 in
// 0x13 is never parked a second time.
inline Dt2wSleepArmPlan plan_dt2w_sleep_arm(bool shutting_down,
                                            bool dt2w_enabled,
                                            bool spi_attached,
                                            bool already_armed,
                                            bool touch_dt2w_ready,
                                            bool touch_parked) {
    if (shutting_down) {
        return {Dt2wArmAbortedShutdown, Dt2wSleepArmNone};
    }
    if (!dt2w_enabled) {
        return {Dt2wArmSkippedDisabled, Dt2wSleepArmNone};
    }
    if (!spi_attached) {
        return {Dt2wArmSkippedNotAttached, Dt2wSleepArmNone};
    }
    if (already_armed) {
        return {Dt2wArmSkippedAlreadyArmed, Dt2wSleepArmNone};
    }
    if (!touch_dt2w_ready) {
        return {Dt2wArmSkippedTouchUnavailable, Dt2wSleepArmNone};
    }
    return {Dt2wArmOk, touch_parked ? Dt2wSleepArmResumeParked : Dt2wSleepArmFull};
}

// Full DT2W WillSleep arm: park touch in 0x13, wait settle, arm GPIO wakeup,
// program PDC, clear stale pending on INTID 647, publish armed=1, then unmask
// 647. Shutdown is re-checked before EVERY hardware mutation; any failure or
// shutdown rolls back armed, hardware, and the touch park without touching
// power-key wake (INTID 778 / PDC pin 1).
template <typename IsShuttingDownFn,
          typename TouchEnterFn,
          typename SettleFn,
          typename ArmGpioFn,
          typename EnablePdcFn,
          typename ClearPendingFn,
          typename UnmaskSpiFn,
          typename DisarmHwFn,
          typename TouchExitFn>
inline Dt2wArmResult arm_dt2w_for_sleep_full(volatile uint32_t *armed_flag,
                                             IsShuttingDownFn &&is_shutting_down,
                                             TouchEnterFn &&touch_enter_sleep,
                                             SettleFn &&settle_after_touch,
                                             ArmGpioFn &&arm_gpio,
                                             EnablePdcFn &&enable_pdc,
                                             ClearPendingFn &&clear_pending,
                                             UnmaskSpiFn &&unmask_spi,
                                             DisarmHwFn &&disarm_hw,
                                             TouchExitFn &&touch_exit_sleep) {
    if (is_shutting_down()) {
        return Dt2wArmAbortedShutdown;
    }
    if (!touch_enter_sleep()) {
        return Dt2wArmTouchEnterFail;
    }
    auto rollback = [&]() {
        if (armed_flag) {
            __atomic_store_n(armed_flag, 0u, __ATOMIC_SEQ_CST);
        }
        disarm_hw();
        touch_exit_sleep();
    };
    if (is_shutting_down()) {
        rollback();
        return Dt2wArmAbortedShutdown;
    }
    settle_after_touch();
    if (is_shutting_down()) {
        rollback();
        return Dt2wArmAbortedShutdown;
    }
    if (!arm_gpio()) {
        rollback();
        return Dt2wArmGpioFail;
    }
    if (is_shutting_down()) {
        rollback();
        return Dt2wArmAbortedShutdown;
    }
    if (!enable_pdc()) {
        rollback();
        return Dt2wArmPdcFail;
    }
    if (is_shutting_down()) {
        rollback();
        return Dt2wArmAbortedShutdown;
    }
    if (!clear_pending()) {
        rollback();
        return Dt2wArmClearPendFail;
    }
    if (is_shutting_down()) {
        rollback();
        return Dt2wArmAbortedShutdown;
    }
    if (armed_flag) {
        __atomic_store_n(armed_flag, 1u, __ATOMIC_SEQ_CST);
    }
    if (is_shutting_down()) {
        rollback();
        return Dt2wArmAbortedShutdown;
    }
    if (!unmask_spi()) {
        rollback();
        return Dt2wArmUnmaskFail;
    }
    if (is_shutting_down()) {
        rollback();
        return Dt2wArmAbortedShutdown;
    }
    return Dt2wArmOk;
}

// Legacy 8-argument wrapper (no settle/GPIO step) kept for existing callers.
template <typename IsShuttingDownFn,
          typename TouchEnterFn,
          typename EnablePdcFn,
          typename ClearPendingFn,
          typename UnmaskSpiFn,
          typename DisarmHwFn,
          typename TouchExitFn>
inline Dt2wArmResult arm_dt2w_for_sleep(volatile uint32_t *armed_flag,
                                        IsShuttingDownFn &&is_shutting_down,
                                        TouchEnterFn &&touch_enter_sleep,
                                        EnablePdcFn &&enable_pdc,
                                        ClearPendingFn &&clear_pending,
                                        UnmaskSpiFn &&unmask_spi,
                                        DisarmHwFn &&disarm_hw,
                                        TouchExitFn &&touch_exit_sleep) {
    return arm_dt2w_for_sleep_full(
        armed_flag, is_shutting_down, touch_enter_sleep,
        []() {},
        []() -> bool { return true; },
        enable_pdc, clear_pending, unmask_spi, disarm_hw, touch_exit_sleep);
}

// DT2W re-arm while BaldurTouch is already parked in 0x13 (DarkWake ->
// Maintenance Sleep): no second 0x13 park and no settle wait. Same order and
// shutdown checks as arm_dt2w_for_sleep_full; rollback returns to the pre-call
// state (touch stays parked, hardware disarmed) so a failed re-arm never
// leaves PDC/GIC half-armed and never disturbs power-key wake (778 / pin 1).
template <typename IsShuttingDownFn,
          typename ArmGpioFn,
          typename EnablePdcFn,
          typename ClearPendingFn,
          typename UnmaskSpiFn,
          typename DisarmHwFn>
inline Dt2wArmResult arm_dt2w_parked_for_sleep(volatile uint32_t *armed_flag,
                                               IsShuttingDownFn &&is_shutting_down,
                                               ArmGpioFn &&arm_gpio,
                                               EnablePdcFn &&enable_pdc,
                                               ClearPendingFn &&clear_pending,
                                               UnmaskSpiFn &&unmask_spi,
                                               DisarmHwFn &&disarm_hw) {
    if (is_shutting_down()) {
        return Dt2wArmAbortedShutdown;
    }
    auto rollback = [&]() {
        if (armed_flag) {
            __atomic_store_n(armed_flag, 0u, __ATOMIC_SEQ_CST);
        }
        disarm_hw();
    };
    if (!arm_gpio()) {
        rollback();
        return Dt2wArmGpioFail;
    }
    if (is_shutting_down()) {
        rollback();
        return Dt2wArmAbortedShutdown;
    }
    if (!enable_pdc()) {
        rollback();
        return Dt2wArmPdcFail;
    }
    if (is_shutting_down()) {
        rollback();
        return Dt2wArmAbortedShutdown;
    }
    if (!clear_pending()) {
        rollback();
        return Dt2wArmClearPendFail;
    }
    if (is_shutting_down()) {
        rollback();
        return Dt2wArmAbortedShutdown;
    }
    if (armed_flag) {
        __atomic_store_n(armed_flag, 1u, __ATOMIC_SEQ_CST);
    }
    if (is_shutting_down()) {
        rollback();
        return Dt2wArmAbortedShutdown;
    }
    if (!unmask_spi()) {
        rollback();
        return Dt2wArmUnmaskFail;
    }
    if (is_shutting_down()) {
        rollback();
        return Dt2wArmAbortedShutdown;
    }
    return Dt2wArmOk;
}

// ---- Generation-based Wi-Fi sleep pause handshake (mirrors BaldurAth12kRuntime.cpp) ----
// Tracks monotonic request generations and explicit worker confirmation so:
//   - WMI PS failure NEVER reports paused.
//   - Timeout cancels the exact generation via CAS and triggers PS rollback.
//   - Concurrent WillNotSleep/resume cancels in-flight enter cleanly.
struct WifiSleepPauseHandshake {
    volatile uint32_t seq;
    volatile uint32_t req_gen;    // 0 = resume/cancelled, >0 = requested pause gen
    volatile uint32_t ack_gen;    // last generation processed by worker
    volatile uint32_t result;     // 0 = pending, 1 = paused OK, 2 = failed/cancelled
    volatile uint32_t paused;     // 1 ONLY while worker is parked with confirmed pause

    uint32_t begin_pause() {
        uint32_t g = __atomic_add_fetch(&seq, 1u, __ATOMIC_SEQ_CST);
        if (g == 0u) {
            g = __atomic_add_fetch(&seq, 1u, __ATOMIC_SEQ_CST);
        }
        __atomic_store_n(&result, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&req_gen, g, __ATOMIC_SEQ_CST);
        return g;
    }

    // Returns: 0 = still waiting, 1 = confirmed paused, 2 = failed/aborted, 3 = externally cancelled.
    uint32_t poll_pause(uint32_t gen) const {
        if (__atomic_load_n(&req_gen, __ATOMIC_SEQ_CST) != gen) {
            return 3u;
        }
        if (__atomic_load_n(&ack_gen, __ATOMIC_ACQUIRE) != gen) {
            return 0u;
        }
        return __atomic_load_n(&result, __ATOMIC_ACQUIRE);
    }

    void cancel_pause(uint32_t gen) {
        uint32_t expected = gen;
        (void)__atomic_compare_exchange_n(&req_gen, &expected, 0u, false,
                                          __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
    }

    void resume_all() {
        __atomic_store_n(&req_gen, 0u, __ATOMIC_SEQ_CST);
    }

    bool is_paused() const {
        return __atomic_load_n(&paused, __ATOMIC_ACQUIRE) != 0u;
    }
};

// ---- Init stage machine with sticky ISR storm loss (-8) and READY CAS ----
// Prevents ISR baldur_sleep_on_wake_irq_lost() (-8) from ever being overwritten
// back to READY (2), and requires armcpu_sleep_board_ready != 0 both before and
// after the atomic 1 -> 2 publication.
struct SleepInitStageMachine {
    volatile int32_t stage;  // 0=off, 1=init, 2=ready, <0=error (-8=wake_irq_lost sticky)

    void set_init() {
        __atomic_store_n(&stage, 1, __ATOMIC_RELEASE);
    }

    // ISR-safe, lock-free sticky failure when wake IRQ storm breaker trips.
    void mark_wake_irq_lost() {
        __atomic_store_n(&stage, -8, __ATOMIC_RELEASE);
    }

    // Records a non-storm init error without clobbering a sticky -8 state.
    void set_error(int32_t err) {
        int32_t cur = __atomic_load_n(&stage, __ATOMIC_ACQUIRE);
        while (cur != -8) {
            if (__atomic_compare_exchange_n(&stage, &cur, err, false,
                                            __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                return;
            }
        }
    }

    bool try_publish_ready(const volatile uint32_t *board_ready, int32_t *out_stage = nullptr) {
        if (!board_ready || __atomic_load_n(board_ready, __ATOMIC_ACQUIRE) == 0u) {
            if (out_stage) *out_stage = __atomic_load_n(&stage, __ATOMIC_ACQUIRE);
            return false;
        }
        int32_t expected = 1;
        if (!__atomic_compare_exchange_n(&stage, &expected, 2, false,
                                         __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            if (out_stage) *out_stage = expected;
            return false;
        }
        if (__atomic_load_n(board_ready, __ATOMIC_ACQUIRE) == 0u ||
            __atomic_load_n(&stage, __ATOMIC_ACQUIRE) != 2) {
            if (out_stage) *out_stage = __atomic_load_n(&stage, __ATOMIC_ACQUIRE);
            return false;
        }
        if (out_stage) *out_stage = 2;
        return true;
    }

    int32_t load() const {
        return __atomic_load_n(&stage, __ATOMIC_ACQUIRE);
    }
};

// ---- Confirmed hardware backlight-off state machine (mirrors BaldurBacklight.cpp) ----
// True ONLY after a brightness==0 + STR_EN==0 hardware write succeeds, and
// immediately cleared when any non-zero brightness, power-on, or rescue starts.
struct BacklightHwOffTracker {
    volatile uint32_t hw_confirmed_off;
    volatile uint32_t str_is_on;
    volatile uint32_t pending_on;
    volatile uint32_t pending_rescue;

    void on_power_on_or_rescue_start(bool is_rescue) {
        __atomic_store_n(&hw_confirmed_off, 0u, __ATOMIC_RELEASE);
        if (is_rescue) {
            __atomic_store_n(&pending_rescue, 1u, __ATOMIC_RELEASE);
        } else {
            __atomic_store_n(&pending_on, 1u, __ATOMIC_RELEASE);
        }
    }

    void on_nonzero_start() {
        __atomic_store_n(&hw_confirmed_off, 0u, __ATOMIC_RELEASE);
    }

    void on_hw_write_complete(uint32_t level, bool cut_str, bool ok) {
        const bool want_on = (level > 0u) || !cut_str;
        if (ok) {
            __atomic_store_n(&str_is_on, want_on ? 1u : 0u, __ATOMIC_RELEASE);
        }
        if (ok && level == 0u && !want_on) {
            __atomic_store_n(&hw_confirmed_off, 1u, __ATOMIC_RELEASE);
        } else {
            __atomic_store_n(&hw_confirmed_off, 0u, __ATOMIC_RELEASE);
        }
        if (want_on) {
            __atomic_store_n(&pending_on, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&pending_rescue, 0u, __ATOMIC_RELEASE);
        }
    }

    bool is_hw_off() const {
        if (__atomic_load_n(&pending_on, __ATOMIC_ACQUIRE) != 0u ||
            __atomic_load_n(&pending_rescue, __ATOMIC_ACQUIRE) != 0u) {
            return false;
        }
        return (__atomic_load_n(&hw_confirmed_off, __ATOMIC_ACQUIRE) != 0u) &&
               (__atomic_load_n(&str_is_on, __ATOMIC_ACQUIRE) == 0u);
    }
};

// ---- Decision helper for whether BaldurSleep must explicitly quiesce DP ----
// Avoids redundant concurrent wuji_dpout_quiesce when GopDisplaySupport's
// coordinator already handles DP quiesce (internal display transitioned OFF
// with no active external display and DP already idle under wuji_sleep_hold),
// while ALWAYS quiescing DP when saved_internal_on == false (Display-2-Only),
// when an external display is active, when no coordinator exists, or when DP
// is still busy.
inline bool sleep_needs_explicit_dp_quiesce(bool saved_internal_on,
                                            bool has_coordinator,
                                            bool ext_display_active,
                                            bool dp_busy) {
    if (!saved_internal_on) {
        return true;  // Display-2-Only (or internal already off): coordinator won't transition internal.
    }
    if (!has_coordinator || ext_display_active || dp_busy) {
        return true;
    }
    return false;
}

// ---- Single atomic once-entry helper (mirrors ArmCpu::armcpu_complete_cpu_init_once) ----
struct CpuInitOnceMachine {
    uint32_t state;      // 0 = not started, 1 = in progress, 2 = done
    uint32_t completed;  // 1 once init_fn has finished

    template <typename InitFn, typename WaitFn>
    void complete_once(InitFn &&init_fn, WaitFn &&wait_fn) {
        uint32_t expected = 0u;
        if (__atomic_compare_exchange_n(&state, &expected, 1u, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            init_fn();
            __atomic_store_n(&completed, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&state, 2u, __ATOMIC_RELEASE);
            return;
        }
        while (__atomic_load_n(&state, __ATOMIC_ACQUIRE) == 1u) {
            wait_fn();
        }
    }
};

// ---- Unified wake IRQ arm / storm-trip state machine ----
constexpr uint32_t kWakeIrqStormLimit = 1000u;

enum WakeIrqState : uint32_t {
    WakeIrqDisarmed = 0u,
    WakeIrqArming   = 1u,
    WakeIrqArmed    = 2u,
    WakeIrqTripped  = 3u,
};

// Zero initialization closes admission. A single CAS also excludes overlapping
// handlers from the shared command channel and non-atomic storm counters.
struct WakeIrqGate {
    enum : uint32_t { Busy = 1u, Open = 2u };
    uint32_t bits;

    bool is_open() const { return (__atomic_load_n(&bits, __ATOMIC_ACQUIRE) & Open) != 0u; }
    void open() { __atomic_store_n(&bits, Open, __ATOMIC_RELEASE); }
    void close() { __atomic_fetch_and(&bits, Busy, __ATOMIC_ACQ_REL); }
    bool enter() {
        uint32_t expected = Open;
        return __atomic_compare_exchange_n(&bits, &expected, Open | Busy, false,
                                           __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    }
    void leave() { __atomic_fetch_and(&bits, Open, __ATOMIC_RELEASE); }

    template <typename Delay>
    bool drain(Delay delay) const {
        for (unsigned i = 0; i < 100u; ++i) {
            if (__atomic_load_n(&bits, __ATOMIC_ACQUIRE) == 0u) return true;
            delay(100u);
        }
        return __atomic_load_n(&bits, __ATOMIC_ACQUIRE) == 0u;
    }
};

struct WakeIrqStormGuard {
    uint32_t state;         // WakeIrqState
    uint32_t tripped;       // 1 once storm breaker tripped
    uint32_t no_progress;   // no-progress ISR count within current 1s window
    uint64_t window_start;  // counter ticks at window start

    void begin_arm() {
        no_progress = 0u;
        window_start = 0ULL;
        __atomic_store_n(&tripped, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&state, WakeIrqArming, __ATOMIC_RELEASE);
    }

    // Commits Armed ONLY if no storm trip raced in during attach.
    bool commit_arm() {
        if (__atomic_load_n(&tripped, __ATOMIC_ACQUIRE) != 0u) {
            return false;
        }
        uint32_t expected = WakeIrqArming;
        return __atomic_compare_exchange_n(&state, &expected, WakeIrqArmed, false,
                                           __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    }

    // Admission must already be closed. Leave counters untouched and the
    // request outstanding until the last handler releases the channel.
    template <typename Delay>
    bool drain_and_disarm(WakeIrqGate &gate, volatile uint32_t &pending, Delay delay) {
        if (!gate.drain(delay)) {
            __atomic_store_n(&pending, 1u, __ATOMIC_RELEASE);
            return false;
        }
        disarm();
        return true;
    }

    void disarm() {
        no_progress = 0u;
        window_start = 0ULL;
        __atomic_store_n(&state, WakeIrqDisarmed, __ATOMIC_RELEASE);
    }

    bool is_armed() const {
        return __atomic_load_n(&state, __ATOMIC_ACQUIRE) == WakeIrqArmed &&
               __atomic_load_n(&tripped, __ATOMIC_ACQUIRE) == 0u;
    }

    bool is_tripped() const {
        return __atomic_load_n(&tripped, __ATOMIC_ACQUIRE) != 0u ||
               __atomic_load_n(&state, __ATOMIC_ACQUIRE) == WakeIrqTripped;
    }

    // made_progress must be true ONLY when our own wake bit was pending and
    // cleared cleanly (SPMI latch write + arbiter status readback verified).
    // Returns true when the storm threshold is reached and breaker trips.
    bool record_isr(bool made_progress, uint64_t now_ticks, uint64_t freq_hz) {
        if (made_progress) {
            no_progress = 0u;
            window_start = 0ULL;
            return false;
        }
        if (freq_hz == 0ULL) {
            freq_hz = 19200000ULL;
        }
        if (window_start == 0ULL || (now_ticks - window_start) >= freq_hz) {
            window_start = now_ticks;
            no_progress = 1u;
            return false;
        }
        if (++no_progress >= kWakeIrqStormLimit) {
            __atomic_store_n(&tripped, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&state, WakeIrqTripped, __ATOMIC_RELEASE);
            return true;
        }
        return false;
    }
};

// ---- Pure TLMM reserved-range & AP-target masking logic ----
inline bool pin_is_usable(uint32_t pin) {
    if (pin >= kTlmmPins) {
        return false;
    }
    for (size_t i = 0; i < kReservedRangeCount; ++i) {
        const uint32_t start = kReservedRanges[i].start;
        const uint32_t count = kReservedRanges[i].count;
        if (pin >= start && (pin - start) < count) {
            return false;
        }
    }
    return true;
}

inline bool intr_cfg_is_ap_targeted(uint32_t cfg) {
    return ((cfg >> kTargetShift) & kTargetMask) == kTargetAp;
}

inline uint32_t intr_cfg_masked_value(uint32_t cfg) {
    return intr_cfg_is_ap_targeted(cfg) ? (cfg & ~kIntrEnableBit) : cfg;
}

struct TlmmSleepContext {
    uint32_t saved[kTlmmPins];
    uint32_t asleep[kTlmmPins];
    uint32_t last_masked_count;
};

template <typename ReadFn, typename WriteFn>
inline uint32_t tlmm_prepare_sleep(TlmmSleepContext &ctx, ReadFn &&read_cfg, WriteFn &&write_cfg) {
    uint32_t masked = 0u;
    for (uint32_t pin = 0; pin < kTlmmPins; ++pin) {
        if (!pin_is_usable(pin)) {
            ctx.saved[pin] = 0u;
            ctx.asleep[pin] = 0u;
            continue;
        }
        const uint32_t cfg = read_cfg(pin);
        const uint32_t next = intr_cfg_masked_value(cfg);
        ctx.saved[pin] = cfg;
        ctx.asleep[pin] = next;
        if (next != cfg) {
            write_cfg(pin, next);
            masked++;
        }
    }
    ctx.last_masked_count = masked;
    return masked;
}

template <typename WriteFn>
inline uint32_t tlmm_restore_sleep(const TlmmSleepContext &ctx, WriteFn &&write_cfg) {
    uint32_t restored = 0u;
    for (uint32_t pin = 0; pin < kTlmmPins; ++pin) {
        if (!pin_is_usable(pin)) {
            continue;
        }
        if (ctx.asleep[pin] != ctx.saved[pin]) {
            write_cfg(pin, ctx.saved[pin]);
            restored++;
        }
    }
    return restored;
}

// ---- Wake SPI matching ----
inline bool wake_spi_matches(uint32_t intid, const uint32_t *wake_spis, uint32_t count) {
    if (!wake_spis || intid < kMinSpiIntid || intid > kMaxSpiIntid) {
        return false;
    }
    for (uint32_t i = 0; i < count; ++i) {
        if (wake_spis[i] == intid) {
            return true;
        }
    }
    return false;
}

// ---- Balanced wuji_sleep_hold state machine ----
// Prevents double-increment or underflow even across duplicate or aborted
// IOPMrootDomain notifications (WillSleep -> WillNotSleep / HasPoweredOn).
struct SleepHoldMachine {
    uint32_t active;  // 0 = awake, 1 = hold currently owned by BaldurSleep

    bool is_holding() const {
        return __atomic_load_n(&active, __ATOMIC_ACQUIRE) != 0u;
    }

    bool enter_sleep(volatile uint32_t *shared_hold_counter) {
        if (__atomic_exchange_n(&active, 1u, __ATOMIC_ACQ_REL) != 0u) {
            return false;
        }
        if (shared_hold_counter) {
            __atomic_add_fetch(shared_hold_counter, 1u, __ATOMIC_SEQ_CST);
        }
        return true;
    }

    bool release_sleep(volatile uint32_t *shared_hold_counter) {
        if (__atomic_exchange_n(&active, 0u, __ATOMIC_ACQ_REL) == 0u) {
            return false;
        }
        if (shared_hold_counter) {
            // Saturated atomic decrement: never underflow below 0.
            uint32_t cur = __atomic_load_n(shared_hold_counter, __ATOMIC_SEQ_CST);
            while (cur > 0u) {
                if (__atomic_compare_exchange_n(shared_hold_counter, &cur, cur - 1u,
                                                false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {
                    break;
                }
            }
        }
        return true;
    }
};

// ---- Wake power-key swallow state machine (shared with BaldurButtons.cpp) ----
// When the power key wakes the tablet from sleep, suppress reporting kBitPower
// until the key is physically released on a fresh, valid SPMI sample from the
// same wake generation, so SPMI errors or cross-sleep stale samples can never
// prematurely clear swallow and trigger an immediate re-sleep.
struct WakePowerSwallow {
    uint64_t state;  // bit 0 = pending, bits [63:1] = monotonic wake generation

    void arm_on_wake() {
        uint64_t cur = __atomic_load_n(&state, __ATOMIC_ACQUIRE);
        for (;;) {
            const uint64_t nextGen = (cur >> 1) + 1ULL;
            const uint64_t next = (nextGen << 1) | 1ULL;
            if (__atomic_compare_exchange_n(&state, &cur, next, false,
                                            __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                return;
            }
        }
    }

    uint64_t begin_sample() const {
        return __atomic_load_n(&state, __ATOMIC_ACQUIRE);
    }

    bool is_pending() const {
        return (__atomic_load_n(&state, __ATOMIC_ACQUIRE) & 1ULL) != 0ULL;
    }

    uint64_t generation() const {
        return __atomic_load_n(&state, __ATOMIC_ACQUIRE) >> 1;
    }

    bool step(uint64_t sample_snapshot, bool sample_valid, bool raw_power_pressed) {
        const uint64_t cur = __atomic_load_n(&state, __ATOMIC_ACQUIRE);
        if ((cur & 1ULL) == 0ULL) {
            return raw_power_pressed;
        }
        if (!sample_valid) {
            return false;
        }
        if ((cur >> 1) != (sample_snapshot >> 1)) {
            return false;
        }
        if (!raw_power_pressed) {
            uint64_t expected = cur;
            (void)__atomic_compare_exchange_n(&state, &expected, cur & ~1ULL, false,
                                              __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
        }
        return false;
    }
};

inline bool swallow_wake_power_step(int *swallow_pending, bool raw_power_pressed) {
    if (!swallow_pending) {
        return raw_power_pressed;
    }
    if (!*swallow_pending) {
        return raw_power_pressed;
    }
    if (!raw_power_pressed) {
        *swallow_pending = 0;
    }
    return false;
}

// ---- Telemetry & per-cycle display/wake-source helpers ----
inline uint64_t ticks_to_ms(uint64_t ticks, uint64_t hz) {
    if (hz == 0ULL) {
        return 0ULL;
    }
    const uint64_t secs = ticks / hz;
    const uint64_t rem = ticks % hz;
    return secs * 1000ULL + (rem * 1000ULL) / hz;
}

inline int32_t resolve_cycle_wake_source(uint32_t armcpu_reason, int32_t cycle_wake_source) {
    if (armcpu_reason == ArmcpuWakeSource && cycle_wake_source == WakePower) {
        return WakePower;
    }
    if (armcpu_reason == ArmcpuWakeSource && cycle_wake_source == WakeTouchDt2w) {
        return WakeTouchDt2w;
    }
    if (armcpu_reason == ArmcpuWakeTimer) {
        return WakeTimer;
    }
    return WakeNone;
}

inline const char *wake_reason_name(uint32_t armcpu_reason, int wake_source) {
    if (wake_source == WakePower) return "power_key";
    if (wake_source == WakeTouchDt2w) return "touch_dt2w";
    if (wake_source == WakeTimer) return "timer";
    switch (armcpu_reason) {
    case ArmcpuWakeSource: return "wake_source";
    case ArmcpuWakeTimer:  return "timer";
    case ArmcpuWakeStorm:  return "storm";
    default:               return "none";
    }
}

// Coordinates WillSleep / WillNotSleep / HasPoweredOn hold ownership,
// external-only display preservation, and per-cycle wake-source publication.
// Note: IOPMrootDomain dispatches sleep/wake interest notifications serially.
struct SleepDisplayCycleState {
    SleepHoldMachine hold;
    uint32_t saved_internal_on;
    uint32_t dp_quiesced_by_sleep;
    int32_t wake_source;
    int32_t last_wake_source;

    template <typename IsInternalOnFn, typename ShouldQuiesceDpFn, typename QuiesceDpFn,
              typename SetInternalPowerFn, typename WaitBlOffFn>
    bool on_will_sleep_coordinated(volatile uint32_t *shared_hold,
                                   IsInternalOnFn &&is_internal_on,
                                   ShouldQuiesceDpFn &&should_quiesce_dp,
                                   QuiesceDpFn &&quiesce_dp,
                                   SetInternalPowerFn &&set_internal_power,
                                   WaitBlOffFn &&wait_bl_off) {
        if (!hold.enter_sleep(shared_hold)) {
            return false;
        }
        __atomic_store_n(&wake_source, WakeNone, __ATOMIC_RELEASE);
        __atomic_store_n(&dp_quiesced_by_sleep, 0u, __ATOMIC_RELEASE);
        const bool internalOn = is_internal_on();
        __atomic_store_n(&saved_internal_on, internalOn ? 1u : 0u, __ATOMIC_RELEASE);
        if (internalOn) {
            set_internal_power(false);
            wait_bl_off();
        }
        if (should_quiesce_dp(internalOn)) {
            quiesce_dp();
            __atomic_store_n(&dp_quiesced_by_sleep, 1u, __ATOMIC_RELEASE);
        }
        return true;
    }

    template <typename IsInternalOnFn, typename QuiesceDpFn, typename SetInternalPowerFn, typename WaitBlOffFn>
    bool on_will_sleep(volatile uint32_t *shared_hold,
                       IsInternalOnFn &&is_internal_on,
                       QuiesceDpFn &&quiesce_dp,
                       SetInternalPowerFn &&set_internal_power,
                       WaitBlOffFn &&wait_bl_off) {
        return on_will_sleep_coordinated(
            shared_hold,
            is_internal_on,
            [](bool) -> bool { return true; },
            quiesce_dp,
            set_internal_power,
            wait_bl_off);
    }

    template <typename SetInternalPowerFn, typename ResumeDpFn, typename IsShuttingDownFn>
    bool on_will_not_sleep(volatile uint32_t *shared_hold,
                           SetInternalPowerFn &&set_internal_power,
                           ResumeDpFn &&resume_dp,
                           IsShuttingDownFn &&is_shutting_down) {
        if (!hold.release_sleep(shared_hold)) {
            return false;
        }
        __atomic_store_n(&wake_source, WakeNone, __ATOMIC_RELEASE);
        if (is_shutting_down()) {
            return false;
        }
        if (__atomic_load_n(&saved_internal_on, __ATOMIC_ACQUIRE) != 0u) {
            set_internal_power(true);
        }
        if (is_shutting_down()) {
            return false;
        }
        resume_dp();
        return true;
    }

    template <typename SetInternalPowerFn, typename ResumeDpFn>
    bool on_will_not_sleep(volatile uint32_t *shared_hold,
                           SetInternalPowerFn &&set_internal_power,
                           ResumeDpFn &&resume_dp) {
        return on_will_not_sleep(shared_hold, set_internal_power, resume_dp,
                                 []() -> bool { return false; });
    }

    template <typename SetInternalPowerFn, typename ResumeDpFn, typename IsShuttingDownFn>
    bool on_has_powered_on(volatile uint32_t *shared_hold,
                           uint32_t armcpu_last_reason,
                           SetInternalPowerFn &&set_internal_power,
                           ResumeDpFn &&resume_dp,
                           int32_t *out_cycle_source,
                           IsShuttingDownFn &&is_shutting_down) {
        if (!hold.release_sleep(shared_hold)) {
            return false;
        }
        if (!is_shutting_down()) {
            if (__atomic_load_n(&saved_internal_on, __ATOMIC_ACQUIRE) != 0u) {
                set_internal_power(true);
            }
            if (!is_shutting_down()) {
                resume_dp();
            }
        }
        const int32_t src = __atomic_load_n(&wake_source, __ATOMIC_ACQUIRE);
        const int32_t resolved = resolve_cycle_wake_source(armcpu_last_reason, src);
        __atomic_store_n(&last_wake_source, resolved, __ATOMIC_RELEASE);
        if (out_cycle_source) {
            *out_cycle_source = resolved;
        }
        return !is_shutting_down();
    }

    template <typename SetInternalPowerFn, typename ResumeDpFn>
    bool on_has_powered_on(volatile uint32_t *shared_hold,
                           uint32_t armcpu_last_reason,
                           SetInternalPowerFn &&set_internal_power,
                           ResumeDpFn &&resume_dp,
                           int32_t *out_cycle_source) {
        return on_has_powered_on(shared_hold, armcpu_last_reason,
                                 set_internal_power, resume_dp, out_cycle_source,
                                 []() -> bool { return false; });
    }
};

struct SleepTelemetrySnapshot {
    uint32_t enabled;
    int32_t stage;
    uint32_t hold;
    uint32_t entries;
    uint32_t spurious;
    uint32_t last_intid;
    uint32_t last_reason;
    int32_t wake_source;
    uint32_t cpu_off_failures;
    uint64_t asleep_ms;
    uint32_t masked_gpios;
    uint32_t armcpu_phase;
    uint32_t unarmed;
    uint32_t wake_irq_ready;
    uint32_t btn_irqs;
    uint32_t btn_foreign;
    uint32_t btn_spurious;
    uint32_t dt2w_enabled;
    uint32_t dt2w_armed;
    uint32_t dt2w_wakes;
    uint32_t dt2w_ignored;
    uint32_t dt2w_storms;
    uint32_t deep_sleep;
    uint32_t dt2w_pre_irqs;   // INTID 647 entries counted since last DT2W arm
    uint32_t pdc_cfg_rb;      // PDC pin 104 IRQ_CFG readback at last arm
    uint32_t pdc_spi_rb;      // PDC SPI_CFG edge/level bit for SPI 615 (0xffffffff = unreadable)
    uint32_t gpio158_cfg_rb;  // TLMM GPIO 158 INTR_CFG readback at last arm
    uint32_t dt2w_arm_rc;     // last Dt2wArmResult / skip code
};

inline size_t format_sleep_telemetry(char *buf, size_t size, const SleepTelemetrySnapshot &s) {
    if (!buf || size == 0u) {
        return 0u;
    }
    const int n = snprintf(
        buf, size,
        "enabled=%u stage=%d hold=%u entries=%u spurious=%u last_intid=%u "
        "last_reason=%s(%u) cpu_off_failures=%u asleep_ms=%llu masked_gpios=%u "
        "phase=%u unarmed=%u wake_irq=%u btn_irq=%u,%u,%u dt2w=%u,%u,%u,%u,%u deep=%u "
        "dt2w_pre_irqs=%u pdc_cfg_rb=0x%x pdc_spi_rb=0x%x gpio158_cfg_rb=0x%x dt2w_arm_rc=%u",
        s.enabled, s.stage, s.hold, s.entries, s.spurious, s.last_intid,
        wake_reason_name(s.last_reason, s.wake_source), s.last_reason,
        s.cpu_off_failures, (unsigned long long)s.asleep_ms, s.masked_gpios,
        s.armcpu_phase, s.unarmed, s.wake_irq_ready,
        s.btn_irqs, s.btn_foreign, s.btn_spurious,
        s.dt2w_enabled, s.dt2w_armed, s.dt2w_wakes, s.dt2w_ignored, s.dt2w_storms,
        s.deep_sleep,
        s.dt2w_pre_irqs, s.pdc_cfg_rb, s.pdc_spi_rb, s.gpio158_cfg_rb, s.dt2w_arm_rc);
    if (n <= 0) {
        buf[0] = '\0';
        return 0u;
    }
    const size_t len = static_cast<size_t>(n);
    return (len < size) ? len : (size - 1u);
}

}  // namespace baldur_sleep
#endif  // __cplusplus

#endif  // BALDUR_SLEEP_H
