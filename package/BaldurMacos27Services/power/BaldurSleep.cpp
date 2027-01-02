// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P) Native Platform
// Sleep Coordinator (strictly opt-in via boot-arg platform-sleep=1).
//
// Default behavior (platform-sleep omitted or 0):
//   - Registers only the read-only kern.baldur_sleep sysctl (reporting enabled=0).
//   - Maps no MMIO, starts no threads, registers no ArmCpu hooks, registers no
//     IOPMrootDomain interest, and leaves /defaults/sleep-disabled=1 untouched.
//
// Opt-in behavior (platform-sleep=1):
//   - Waits for all Oryon CPUs to come online and calls ml_cpu_init_completed()
//     so IOCPUSleepKernel() / sched_override_available_cores_for_sleep() succeeds.
//   - Arms PMK8850 PON power-key wake interrupt on PDC pin 1 -> GIC SPI 746 ->
//     INTID 778 via baldur_buttons_sleep_arm().
//   - Registers SM8850P board callbacks with BaldurArmCpu (armcpu_sleep_register):
//       * prepare(): saves TLMM INTR_CFG (0x0f100000, 217 pins 0..216, skipping
//         reserved/TZ ranges {36,8}, {74,1}, {119,2}, {144,4}) and masks AP-target
//         interrupts (INTR_CFG[10:8] == 3).
//       * should_wake(778): delegates to baldur_buttons_sleep_check().
//       * restore(): restores only the TLMM INTR_CFG registers modified in prepare().
//   - Coordinates IOPMrootDomain sleep/wake with M13.8 drivers:
//       * kIOMessageSystemWillSleep: acquires wuji_sleep_hold (idempotent),
//         records baldur_internal_display_is_on(), quiesces external DP
//         (wuji_dpout_quiesce), and if internal display is ON transitions it OFF
//         through M13.8 native_legacy_power_transition(false) while waiting for
//         backlight hardware off (bounded <= 80 ms).
//       * DT2W (baldur-dt2w=1): arms TLMM GPIO 158 wakeup -> PDC pin 104 ->
//         GIC INTID 647; also re-arms on a DarkWake -> Maintenance Sleep
//         re-entry even though the sleep hold is still owned.
//       * kIOMessageSystemWillPowerOn: claims power-key / touch-DT2W wake with
//         Source|FullWake and requests user activity to promote dark->full.
//       * kIOMessageSystemHasPoweredOn / aborted WillNotSleep: releases
//         wuji_sleep_hold (refusing duplicate restores), restores internal
//         display ONLY if it was ON before sleep (preserving external-only mode),
//         resumes DP, updates gLastWakeSource per cycle, and logs telemetry.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOService.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <stdint.h>

#include "BaldurSleep.h"

SYSCTL_DECL(_kern);

extern "C" {
extern unsigned int processor_avail_count;
extern volatile uint32_t wuji_sleep_hold;

extern volatile uint32_t armcpu_cpu_init_completed __attribute__((weak_import));
extern volatile uint32_t armcpu_sleep_board_ready __attribute__((weak_import));
extern volatile struct armcpu_sleep_stats armcpu_sleep_stats __attribute__((weak_import));
void armcpu_complete_cpu_init_once(void) __attribute__((weak_import));
int armcpu_sleep_register(const struct armcpu_sleep_board *board) __attribute__((weak_import));
void armcpu_sleep_unregister(void) __attribute__((weak_import));
void armcpu_sleep_begin_shutdown(void) __attribute__((weak_import));
bool armcpu_sleep_shutdown(void) __attribute__((weak_import));
void armcpu_sleep_mask_wake_spi(uint32_t intid) __attribute__((weak_import));
IOReturn armcpu_spi_attach_masked(uint32_t intid, void (*handler)(void *), void *context)
    __attribute__((weak_import));
IOReturn armcpu_spi_attach_masked_edge(uint32_t intid, void (*handler)(void *), void *context)
    __attribute__((weak_import));
IOReturn armcpu_spi_clear_pending(uint32_t intid) __attribute__((weak_import));
IOReturn armcpu_spi_mask(uint32_t intid, bool masked) __attribute__((weak_import));

bool baldur_internal_display_is_on(void) __attribute__((weak_import));
bool baldur_ext_display_active(void) __attribute__((weak_import));
void native_legacy_power_transition(bool on) __attribute__((weak_import));
bool baldur_backlight_is_hw_off(void) __attribute__((weak_import));
bool baldur_backlight_is_dark(void) __attribute__((weak_import));
void baldur_backlight_diag(int32_t *outStage, uint32_t *outLevel,
                           uint32_t *outWrites, uint32_t *outErrs) __attribute__((weak_import));
bool baldur_backlight_power(bool on) __attribute__((weak_import));
void baldur_dpu_power(bool on) __attribute__((weak_import));
int wuji_dpout_quiesce(uint32_t ms) __attribute__((weak_import));
void wuji_dpout_resume(void) __attribute__((weak_import));
bool wuji_dpout_busy(void) __attribute__((weak_import));
bool baldur_touch_dt2w_enabled(void) __attribute__((weak_import));
bool baldur_touch_dt2w_enter_sleep(void) __attribute__((weak_import));
bool baldur_touch_dt2w_is_parked(void) __attribute__((weak_import));
int baldur_touch_dt2w_sleep_check(uint8_t *outKind, uint8_t *outGid) __attribute__((weak_import));
void baldur_touch_dt2w_exit_sleep(bool wokeByTouch) __attribute__((weak_import));
uint32_t baldur_touch_dt2w_irq_active_level(void) __attribute__((weak_import));
void baldur_touch_dt2w_stats(uint32_t *outEnabled, uint32_t *outArmed,
                             uint32_t *outWakes, uint32_t *outIgnored,
                             uint32_t *outStorms) __attribute__((weak_import));
bool baldur_wifi_sleep_suspend(bool enter) __attribute__((weak_import));
}

namespace {
using namespace baldur_sleep;

constexpr uint32_t kDpQuiesceTimeoutMs   = 500u;
constexpr uint32_t kButtonsArmTimeoutMs  = 20000u;
constexpr uint32_t kBacklightOffWaitMs   = 80u;

constexpr uint32_t kPdcVersionOff = 0x1000u;
constexpr uint32_t kPdcCfgOff     = 0x110u;
constexpr uint32_t kPdcBankOff    = 0x10u;

volatile uint32_t gStarted = 0u;
volatile uint32_t gEnabled = 0u;
volatile uint32_t gDpQuiesceFailures = 0u;
volatile uint32_t gDt2wEnabled = 0u;        // opt-in baldur-dt2w=1 (default 0)
volatile uint32_t gDt2wSpiAttached = 0u;
volatile uint32_t gDt2wArmedForSleep = 0u;
volatile uint32_t gDt2wPreSleepIrqs = 0u;
// Latched diagnostics for kern.baldur_sleep (survive disarm for post-wake reads):
//   gDt2wPdcCfgLast  : PDC pin 104 IRQ_CFG readback right after the last arm
//   gDt2wGpioCfgLast : TLMM GPIO 158 INTR_CFG readback right after the last arm
//   gDt2wPdcSpiLast  : PDC SPI_CFG bit for GIC SPI 615 (0=edge, 1=level, ~0 unreadable)
//   gDt2wLastArmRc   : last Dt2wArmResult / decision-skip code
volatile uint32_t gDt2wPdcCfgLast = 0u;
volatile uint32_t gDt2wGpioCfgLast = 0u;
volatile uint32_t gDt2wPdcSpiLast = UINT32_MAX;
volatile uint32_t gDt2wLastArmRc = Dt2wArmNotAttempted;
volatile uint32_t gDeepSleepEnabled = 0u;   // opt-in baldur-deep-sleep=1 (default 0)
uint32_t gWakeAfterS = 0u;
IOLock *gWifiSleepLock = nullptr;

IOMemoryMap *gTlmmMap = nullptr;
uintptr_t gTlmmVa = 0u;
bool gTlmmMaskEnabled = true;

IOMemoryMap *gDt2wPdcMap = nullptr;
volatile uint32_t *gDt2wPdcVa = nullptr;
uint32_t gDt2wPdcVer = 0u;
IOMemoryMap *gDt2wPdcSpiMap = nullptr;
volatile uint32_t *gDt2wPdcSpiVa = nullptr;

// Trivially zero-initialized POD state (emits zero __mod_init_func constructors).
SleepLifecycleGate gLifecycle = {};
WifiSleepCoordinator gWifiSleepCoord = {};
SleepInitStageMachine gStageMachine = {};
TlmmSleepContext gTlmmCtx = {};
SleepDisplayCycleState gCycle = {};

uint32_t gWakeSpis[2] = { kPowerWakeIntid, kTouchWakeIntid };
uint32_t gWakeSpiCount = 1u;

struct sysctl_oid gSleepSysctlOid;
bool gSleepSysctlReg = false;

inline void memoryBarrier() {
    __asm__ volatile("dsb sy" ::: "memory");
}

inline volatile uint32_t *pinIntrCfg(uint32_t pin) {
    return reinterpret_cast<volatile uint32_t *>(
        gTlmmVa + static_cast<uintptr_t>(pin) * kTlmmStride + kIntrCfgOff);
}

inline volatile uint32_t *pinIntrStatus(uint32_t pin) {
    return reinterpret_cast<volatile uint32_t *>(
        gTlmmVa + static_cast<uintptr_t>(pin) * kTlmmStride + kIntrStatusOff);
}

uint64_t readCounterHz() {
    uint64_t hz = 0ULL;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
    return hz;
}

uint64_t nowMs() {
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

// Route GPIO 158 wake edges to the PDC and clear any stale latch. On this TLMM
// generation there is no separate dir_conn register: INTR_CFG bit 7
// (wakeup_enable, gated on read-only bit 6 wakeup_present) is the PDC route.
// Fail closed: if TLMM is unmapped, hardware bit 6 wakeup_present is 0 (so
// bit 7 cannot be set), or the bit 7 route does not read back, return false so
// the whole DT2W arm rolls back and kern.baldur_sleep reports dt2w_arm_rc=6
// with the gpio158_cfg_rb readback for diagnosis.
bool armTouchWakeGpio(bool activeHigh) {
    if (gTlmmVa == 0u) {
        // platform-sleep-tlmm=0 or TLMM map failed: no path from GPIO 158 to PDC.
        __atomic_store_n(&gDt2wGpioCfgLast, 0u, __ATOMIC_RELEASE);
        return false;
    }
    volatile uint32_t *cfg = pinIntrCfg(kTouchIrqGpio);
    const uint32_t cur = *cfg;
    *cfg = intr_cfg_wakeup_arm(cur, activeHigh);
    *pinIntrStatus(kTouchIrqGpio) = 0u;  // clear stale edge latch
    memoryBarrier();
    const uint32_t rb = *cfg;
    __atomic_store_n(&gDt2wGpioCfgLast, rb, __ATOMIC_RELEASE);
    return intr_cfg_wakeup_armed(rb, activeHigh);
}

void disarmTouchWakeGpio() {
    if (gTlmmVa == 0u) {
        return;
    }
    volatile uint32_t *cfg = pinIntrCfg(kTouchIrqGpio);
    *cfg = intr_cfg_wakeup_disarm(*cfg);
    *pinIntrStatus(kTouchIrqGpio) = 0u;
    memoryBarrier();
}

// PDC "SPI interface" bit for GIC SPI 615 must be 0 (edge) before PDC pin 104
// forwards a falling/rising edge to the GIC. The readback is latched for
// kern.baldur_sleep (0 = edge, 1 = level, UINT32_MAX = map/pos unavailable).
bool programPdcSpiCfgEdge() {
    if (!gDt2wPdcSpiVa || !pdc_spi_cfg_pos_valid(kTouchWakeIntid)) {
        __atomic_store_n(&gDt2wPdcSpiLast, UINT32_MAX, __ATOMIC_RELEASE);
        return false;
    }
    const uint32_t idx = pdc_spi_cfg_word_index(kTouchWakeIntid);
    const uint32_t bit = pdc_spi_cfg_bit(kTouchWakeIntid);
    const uint32_t v = gDt2wPdcSpiVa[idx] & ~bit;
    gDt2wPdcSpiVa[idx] = v;
    memoryBarrier();
    const uint32_t rb = gDt2wPdcSpiVa[idx];
    __atomic_store_n(&gDt2wPdcSpiLast, (rb & bit) ? 1u : 0u, __ATOMIC_RELEASE);
    return (rb & bit) == 0u;
}

void maskPdcPinTouch() {
    if (!gDt2wPdcVa || !gDt2wPdcVer) return;
    const uint32_t cfgIdx = (kPdcCfgOff + 4u * kPdcPinTouch) / 4u;
    if (gDt2wPdcVer >= 0x30200u) {
        gDt2wPdcVa[cfgIdx] = pdc_cfg_disarm_v32(gDt2wPdcVa[cfgIdx]);
    } else {
        gDt2wPdcVa[(kPdcBankOff + 4u * (kPdcPinTouch / 32u)) / 4u] &= ~(1u << (kPdcPinTouch % 32u));
    }
    memoryBarrier();
}

bool enablePdcPinTouch(bool activeHigh) {
    if (!gDt2wPdcVa || !gDt2wPdcVer) return false;
    const uint32_t trig = activeHigh ? kPdcEdgeRising : kPdcEdgeFall;
    const uint32_t cfgIdx = (kPdcCfgOff + 4u * kPdcPinTouch) / 4u;
    const uint32_t bankIdx = (kPdcBankOff + 4u * (kPdcPinTouch / 32u)) / 4u;
    if (gDt2wPdcVer >= 0x30200u) {
        gDt2wPdcVa[cfgIdx] = pdc_cfg_arm_v32(gDt2wPdcVa[cfgIdx], activeHigh);
        memoryBarrier();
        const uint32_t rb = gDt2wPdcVa[cfgIdx];
        __atomic_store_n(&gDt2wPdcCfgLast, rb, __ATOMIC_RELEASE);
        return pdc_cfg_armed_v32(rb, activeHigh);
    }
    gDt2wPdcVa[cfgIdx] = (gDt2wPdcVa[cfgIdx] & ~7u) | trig;
    gDt2wPdcVa[bankIdx] |= (1u << (kPdcPinTouch % 32u));
    memoryBarrier();
    const uint32_t rb = gDt2wPdcVa[cfgIdx];
    __atomic_store_n(&gDt2wPdcCfgLast, rb, __ATOMIC_RELEASE);
    return ((rb & 7u) == trig) &&
           ((gDt2wPdcVa[bankIdx] & (1u << (kPdcPinTouch % 32u))) != 0u);
}

void disarmDt2wHardwareOnly() {
    __atomic_store_n(&gDt2wArmedForSleep, 0u, __ATOMIC_RELEASE);
    disarmTouchWakeGpio();
    maskPdcPinTouch();
    if (__atomic_load_n(&gDt2wSpiAttached, __ATOMIC_ACQUIRE) != 0u) {
        if (armcpu_sleep_mask_wake_spi) {
            armcpu_sleep_mask_wake_spi(kTouchWakeIntid);
        } else if (armcpu_spi_mask) {
            (void)armcpu_spi_mask(kTouchWakeIntid, true);
        }
    }
}

// Primary-IRQ-safe handler for GIC INTID 647 (attached masked, only unmasked during WillSleep
// when baldur-dt2w=1). Never touches power-key wake (INTID 778 / PDC pin 1).
void dt2wPrimaryIrq(void *) {
    const uint32_t count = __atomic_add_fetch(&gDt2wPreSleepIrqs, 1u, __ATOMIC_RELAXED);
    if (__atomic_load_n(&gDt2wArmedForSleep, __ATOMIC_ACQUIRE) == 0u || count >= 32u) {
        disarmDt2wHardwareOnly();
    }
}

// Runs on the boot core alone with interrupts masked while secondary cores are in PSCI CPU_OFF.
void sleepPrepare() {
    __atomic_store_n(&gCycle.wake_source, WakeNone, __ATOMIC_RELEASE);
    if (gTlmmMaskEnabled && gTlmmVa != 0u) {
        (void)tlmm_prepare_sleep(
            gTlmmCtx,
            [](uint32_t pin) -> uint32_t { return *pinIntrCfg(pin); },
            [](uint32_t pin, uint32_t val) { *pinIntrCfg(pin) = val; });
        memoryBarrier();
    } else {
        gTlmmCtx.last_masked_count = 0u;
    }
}

int sleepShouldWake(uint32_t intid) {
    if (wake_spi_matches(intid, gWakeSpis, gWakeSpiCount)) {
        if (intid == kPowerWakeIntid) {
            if (baldur_buttons_sleep_check()) {
                __atomic_store_n(&gCycle.wake_source, WakePower, __ATOMIC_RELEASE);
                return 1;
            }
            return 0;
        }
        if (intid == kTouchWakeIntid &&
            __atomic_load_n(&gDt2wArmedForSleep, __ATOMIC_ACQUIRE) != 0u &&
            baldur_touch_dt2w_sleep_check != nullptr) {
            // Count every INTID 647 delivery in the current armed window (the
            // boot-core s2idle poll and the primary handler both land here) so
            // dt2w_pre_irqs > 0 proves the PDC/GIC path actually fired.
            (void)__atomic_add_fetch(&gDt2wPreSleepIrqs, 1u, __ATOMIC_RELAXED);
            const int dtRc = baldur_touch_dt2w_sleep_check(nullptr, nullptr);
            if (dtRc > 0) {
                __atomic_store_n(&gCycle.wake_source, WakeTouchDt2w, __ATOMIC_RELEASE);
                return 1;
            }
            if (dtRc < 0) {
                // DT2W storm breaker tripped: disarm ONLY touch PDC pin 104 + INTID 647.
                // Power-key wake (INTID 778 / PDC pin 1) remains 100% intact.
                disarmDt2wHardwareOnly();
            }
            return 0;
        }
    }
    return 0;
}

void sleepRestore() {
    if (__atomic_load_n(&gDt2wSpiAttached, __ATOMIC_ACQUIRE) != 0u) {
        disarmDt2wHardwareOnly();
    }
    if (gTlmmMaskEnabled && gTlmmVa != 0u) {
        (void)tlmm_restore_sleep(
            gTlmmCtx,
            [](uint32_t pin, uint32_t val) { *pinIntrCfg(pin) = val; });
        memoryBarrier();
    }
}

struct armcpu_sleep_board gBoard = {
    sleepPrepare,
    sleepShouldWake,
    sleepRestore,
    gWakeSpis,
    1u,
    nullptr,
    0u,
};

void setInternalDisplayPower(bool on) {
    if (native_legacy_power_transition) {
        // Route through M13.8 serialized PM coordinator so GopDisplaySupport internalOn/internalGen stay coherent.
        native_legacy_power_transition(on);
        return;
    }
    if (on) {
        if (baldur_dpu_power) baldur_dpu_power(true);
        if (baldur_backlight_power) (void)baldur_backlight_power(true);
    } else {
        if (baldur_backlight_power) (void)baldur_backlight_power(false);
        if (baldur_dpu_power) baldur_dpu_power(false);
    }
}

void resumeExternalDp() {
    if (wuji_dpout_resume) {
        wuji_dpout_resume();
    }
}

void wifiSleepResumeSerialized() {
    if (__atomic_load_n(&gDeepSleepEnabled, __ATOMIC_ACQUIRE) == 0u ||
        baldur_wifi_sleep_suspend == nullptr) {
        (void)gWifiSleepCoord.bump_epoch();
        return;
    }
    if (gWifiSleepLock == nullptr) {
        (void)gWifiSleepCoord.bump_epoch();
        __atomic_store_n(&gWifiSleepCoord.suspended, 0u, __ATOMIC_SEQ_CST);
        (void)baldur_wifi_sleep_suspend(false);
        return;
    }
    gWifiSleepCoord.resume_serialized(
        []() { IOLockLock(gWifiSleepLock); },
        []() { IOLockUnlock(gWifiSleepLock); },
        [](bool enter) -> bool { return baldur_wifi_sleep_suspend(enter); });
}

IOReturn sleepWakeInterest(void *, void *, natural_t message, IOService *, void *, vm_size_t) {
    if (message == kIOMessageSystemWillPowerOff || message == kIOMessageSystemWillRestart) {
        // Terminal shutdown/restart teardown:
        //  1. Latch BOTH outer lifecycle and inner ArmCpu shutting_down=1 immediately
        //     and bump sleep epoch so no new callbacks or WFI entries can begin.
        //  2. Drain BOTH outer callbacks/init and inner ArmCpu sleepBootWait().
        //  3. ONLY disarm live hooks when BOTH outer and inner drained cleanly!
        gLifecycle.begin_shutdown_only();
        if (armcpu_sleep_begin_shutdown) {
            armcpu_sleep_begin_shutdown();
        }
        (void)gWifiSleepCoord.bump_epoch();
        gStageMachine.set_error(-9);
        const bool outerDrained = gLifecycle.wait_drained(100u, []() { IOSleep(10); });
        bool innerDrained = true;
        if (armcpu_sleep_shutdown) {
            innerDrained = armcpu_sleep_shutdown();
        } else if (outerDrained && armcpu_sleep_unregister) {
            armcpu_sleep_unregister();
        }
        if (!outerDrained || !innerDrained) {
            printf("BALDUR Sleep: WARNING system %s drain timed out "
                   "(outer=%u inner=%u cb=%u init=%u) -> leaving shutting_down=1 latched, skipping live teardown\n",
                   message == kIOMessageSystemWillPowerOff ? "poweroff" : "restart",
                   outerDrained ? 1u : 0u, innerDrained ? 1u : 0u,
                   __atomic_load_n(&gLifecycle.sleep_cb_active, __ATOMIC_ACQUIRE),
                   __atomic_load_n(&gLifecycle.init_active, __ATOMIC_ACQUIRE));
            return kIOReturnSuccess;
        }
        if (__atomic_load_n(&gDt2wSpiAttached, __ATOMIC_ACQUIRE) != 0u) {
            disarmDt2wHardwareOnly();
        }
        wifiSleepResumeSerialized();
        baldur_buttons_sleep_disarm();
        printf("BALDUR Sleep: system %s -> disarmed sleep/wake hooks cleanly\n",
               message == kIOMessageSystemWillPowerOff ? "poweroff" : "restart");
        return kIOReturnSuccess;
    }

    if (!gLifecycle.enter_sleep_callback()) {
        return kIOReturnSuccess;
    }
    struct CallbackScope {
        ~CallbackScope() { gLifecycle.leave_sleep_callback(); }
    } cbScope;

    IOPMrootDomain *root = IOService::getPMRootDomain();
    switch (message) {
    case kIOMessageSystemWillSleep: {
        const uint32_t sleepEpoch = gWifiSleepCoord.begin_sleep_cycle();
        if (gLifecycle.is_shutting_down()) {
            break;
        }

        int32_t preBlStage = 0;
        if (baldur_backlight_diag) {
            baldur_backlight_diag(&preBlStage, nullptr, nullptr, nullptr);
        }

        const bool entered = gCycle.on_will_sleep_coordinated(
            &wuji_sleep_hold,
            []() -> bool {
                const bool on = baldur_internal_display_is_on ? baldur_internal_display_is_on() : true;
                const bool pwrArmed = baldur_buttons_sleep_irq_ready();
                printf("BALDUR Sleep: entering system sleep (wake_irq=%u internal_on=%u tlmm_mask=%u hold=%u)\n",
                       pwrArmed ? 1u : 0u, on ? 1u : 0u,
                       gTlmmMaskEnabled ? 1u : 0u,
                       __atomic_load_n(&wuji_sleep_hold, __ATOMIC_ACQUIRE));
                return on;
            },
            [](bool savedInternalOn) -> bool {
                if (gLifecycle.is_shutting_down()) {
                    return false;
                }
                const bool hasCoord = (native_legacy_power_transition != nullptr);
                const bool extActive = baldur_ext_display_active ? baldur_ext_display_active() : false;
                const bool dpBusy = wuji_dpout_busy ? wuji_dpout_busy() : false;
                return sleep_needs_explicit_dp_quiesce(savedInternalOn, hasCoord, extActive, dpBusy);
            },
            []() {
                if (gLifecycle.is_shutting_down()) {
                    return;
                }
                if (wuji_dpout_quiesce) {
                    const int qrc = wuji_dpout_quiesce(kDpQuiesceTimeoutMs);
                    if (qrc != 0) {
                        const uint32_t fails = __atomic_add_fetch(&gDpQuiesceFailures, 1u, __ATOMIC_RELAXED);
                        printf("BALDUR Sleep: wuji_dpout_quiesce(%ums) failed rc=%d (failures=%u)\n",
                               kDpQuiesceTimeoutMs, qrc, fails);
                    }
                }
            },
            [](bool on) {
                if (gLifecycle.is_shutting_down()) {
                    return;
                }
                setInternalDisplayPower(on);
            },
            [&]() {
                if (gLifecycle.is_shutting_down()) {
                    return;
                }
                if (baldur_backlight_diag && preBlStage < 2) {
                    return;  // Backlight driver disabled or failed probe.
                }
                bool confirmed = false;
                for (unsigned waited = 0u; waited < kBacklightOffWaitMs; waited += 5u) {
                    if (gLifecycle.is_shutting_down()) {
                        return;
                    }
                    if (baldur_backlight_is_hw_off) {
                        if (baldur_backlight_is_hw_off()) {
                            confirmed = true;
                            break;
                        }
                    } else if (baldur_backlight_is_dark) {
                        if (baldur_backlight_is_dark()) {
                            confirmed = true;
                            break;
                        }
                    } else {
                        confirmed = true;
                        break;
                    }
                    IOSleep(5);
                }
                if (!confirmed) {
                    printf("BALDUR Sleep: backlight hardware-off wait timed out after %u ms\n",
                           kBacklightOffWaitMs);
                }
            });
        if (gLifecycle.is_shutting_down()) {
            break;
        }

        // Opt-in NT36536 DT2W over s2idle PDC pin 104 / INTID 647 (baldur-dt2w=1, default 0).
        // Runs on BOTH the first sleep entry (entered == true) and a re-entry while the
        // sleep hold is still owned (entered == false, e.g. DarkWake timeout -> Maintenance
        // Sleep): sleepRestore() already disarmed PDC 104 / INTID 647 on the intermediate
        // wake and a Maintenance Sleep has no HasPoweredOn to re-arm later, so the DT2W
        // hardware MUST be re-armed here. Decision is pure/unit-tested in
        // plan_dt2w_sleep_arm():
        //   - already armed                     -> skip (no duplicate arm)
        //   - touch already parked in 0x13      -> GPIO/PDC/clear_pending/unmask only
        //                                          (never park NT36536 a second time)
        //   - touch not parked                  -> full path: 0x13 park, settle >= 30 ms,
        //                                          TLMM GPIO 158 wakeup, PDC pin 104 + SPI_CFG
        //                                          edge bit, clear_pending(647), armed=1, unmask
        // Every hardware mutation is preceded by a shutdown check; failures roll back
        // cleanly without touching power-key wake (INTID 778 / PDC pin 1).
        {
            const bool dt2wEnabled = __atomic_load_n(&gDt2wEnabled, __ATOMIC_ACQUIRE) != 0u;
            const bool dt2wAttached = __atomic_load_n(&gDt2wSpiAttached, __ATOMIC_ACQUIRE) != 0u;
            const bool alreadyArmed = __atomic_load_n(&gDt2wArmedForSleep, __ATOMIC_ACQUIRE) != 0u;
            const bool touchParked =
                (baldur_touch_dt2w_is_parked != nullptr) && baldur_touch_dt2w_is_parked();
            const bool touchReady =
                (baldur_touch_dt2w_enabled != nullptr) && baldur_touch_dt2w_enabled() &&
                (touchParked || baldur_touch_dt2w_enter_sleep != nullptr);
            const Dt2wSleepArmPlan plan = plan_dt2w_sleep_arm(
                gLifecycle.is_shutting_down(), dt2wEnabled, dt2wAttached,
                alreadyArmed, touchReady, touchParked);
            if (plan.mode == Dt2wSleepArmNone) {
                __atomic_store_n(&gDt2wLastArmRc, plan.rc, __ATOMIC_RELEASE);
            } else {
                __atomic_store_n(&gDt2wPreSleepIrqs, 0u, __ATOMIC_RELEASE);
                const bool activeHigh = baldur_touch_dt2w_irq_active_level
                    ? (baldur_touch_dt2w_irq_active_level() != 0u) : false;
                IOReturn clearPendRc = kIOReturnSuccess;
                auto enablePdcRoute = [&]() -> bool {
                    return programPdcSpiCfgEdge() && enablePdcPinTouch(activeHigh);
                };
                auto clearPending = [&]() -> bool {
                    if (!armcpu_spi_clear_pending) {
                        clearPendRc = kIOReturnUnsupported;
                        return false;
                    }
                    clearPendRc = armcpu_spi_clear_pending(kTouchWakeIntid);
                    return clearPendRc == kIOReturnSuccess;
                };
                auto unmaskTouch = []() -> bool {
                    return armcpu_spi_mask != nullptr &&
                           armcpu_spi_mask(kTouchWakeIntid, false) == kIOReturnSuccess;
                };
                Dt2wArmResult dtRes = Dt2wArmOk;
                if (plan.mode == Dt2wSleepArmResumeParked) {
                    dtRes = arm_dt2w_parked_for_sleep(
                        &gDt2wArmedForSleep,
                        []() -> bool { return gLifecycle.is_shutting_down(); },
                        [&]() -> bool { return armTouchWakeGpio(activeHigh); },
                        enablePdcRoute,
                        clearPending,
                        unmaskTouch,
                        []() { disarmDt2wHardwareOnly(); });
                } else {
                    dtRes = arm_dt2w_for_sleep_full(
                        &gDt2wArmedForSleep,
                        []() -> bool { return gLifecycle.is_shutting_down(); },
                        []() -> bool { return baldur_touch_dt2w_enter_sleep(); },
                        []() { IOSleep(kDt2wStabilizeMs); },
                        [&]() -> bool { return armTouchWakeGpio(activeHigh); },
                        enablePdcRoute,
                        clearPending,
                        unmaskTouch,
                        []() { disarmDt2wHardwareOnly(); },
                        []() {
                            if (baldur_touch_dt2w_exit_sleep) {
                                baldur_touch_dt2w_exit_sleep(false);
                            }
                        });
                }
                __atomic_store_n(&gDt2wLastArmRc, dtRes, __ATOMIC_RELEASE);
                if (dtRes == Dt2wArmOk) {
                    printf("BALDUR Sleep: NT36536 DT2W %s (gpio=%u pdc=%u intid=%u activeHigh=%u "
                           "gpio_cfg=0x%x pdc_cfg=0x%x pdc_spi=0x%x)\n",
                           plan.mode == Dt2wSleepArmResumeParked ? "re-armed while parked" : "armed",
                           kTouchIrqGpio, kPdcPinTouch, kTouchWakeIntid, activeHigh ? 1u : 0u,
                           (unsigned)__atomic_load_n(&gDt2wGpioCfgLast, __ATOMIC_ACQUIRE),
                           (unsigned)__atomic_load_n(&gDt2wPdcCfgLast, __ATOMIC_ACQUIRE),
                           (unsigned)__atomic_load_n(&gDt2wPdcSpiLast, __ATOMIC_ACQUIRE));
                } else if (dtRes == Dt2wArmClearPendFail) {
                    printf("BALDUR Sleep: NT36536 DT2W clear_pending(%u) failed rc=0x%x -> aborted DT2W arm\n",
                           kTouchWakeIntid, (unsigned)clearPendRc);
                } else if (dtRes != Dt2wArmTouchEnterFail) {
                    printf("BALDUR Sleep: NT36536 DT2W arm aborted/failed (rc=%u) -> power-key wake only\n",
                           (unsigned)dtRes);
                }
            }
        }

        if (gLifecycle.is_shutting_down()) {
            if (__atomic_load_n(&gDt2wSpiAttached, __ATOMIC_ACQUIRE) != 0u) {
                disarmDt2wHardwareOnly();
            }
            if (__atomic_load_n(&gDt2wEnabled, __ATOMIC_ACQUIRE) != 0u &&
                baldur_touch_dt2w_exit_sleep != nullptr) {
                baldur_touch_dt2w_exit_sleep(false);
            }
            break;
        }

        // A re-entry with the sleep hold already owned (DarkWake timeout -> Maintenance
        // Sleep) re-armed DT2W above; the display/DP were already turned off on the first
        // entry and the deep-sleep Wi-Fi pause (if enabled) is still held. Nothing else to do.
        if (!entered) {
            break;
        }

        // Opt-in deeper sleep Wi-Fi STA-PS + worker pause (baldur-deep-sleep=1, default 0).
        // Serialized with WillNotSleep/HasPoweredOn/Shutdown via gWifiSleepLock + sleepEpoch
        // so an older WillSleep can never publish a pause request after resume cleared the flag.
        if (__atomic_load_n(&gDeepSleepEnabled, __ATOMIC_ACQUIRE) != 0u &&
            baldur_wifi_sleep_suspend != nullptr &&
            gWifiSleepLock != nullptr) {
            (void)gWifiSleepCoord.suspend_serialized(
                sleepEpoch,
                []() { IOLockLock(gWifiSleepLock); },
                []() { IOLockUnlock(gWifiSleepLock); },
                []() -> bool { return gLifecycle.is_shutting_down(); },
                [](bool enter) -> bool { return baldur_wifi_sleep_suspend(enter); });
        }
        break;
    }
    case kIOMessageSystemWillPowerOn: {
        const int32_t src = __atomic_load_n(&gCycle.wake_source, __ATOMIC_ACQUIRE);
        const uint32_t claimFlags = power_on_claim_flags(src);
        if (root && claimFlags != 0u) {
            root->claimSystemWakeEvent(root, claimFlags, wake_reason_name(ArmcpuWakeSource, src));
        }
        // DarkWake does not deliver HasPoweredOn to this backend. Power-key and
        // touch-DT2W wakes are user-initiated: promote dark->full right here so
        // the panel lights up and HasPoweredOn follows (which keeps the same
        // requestUserActive call as a fallback).
        const char *reason = user_active_reason(src);
        if (root && reason != nullptr) {
            root->requestUserActive(root, reason);
        }
        break;
    }
    case kIOMessageSystemWillNotSleep: {
        wifiSleepResumeSerialized();
        if (__atomic_load_n(&gDt2wSpiAttached, __ATOMIC_ACQUIRE) != 0u) {
            disarmDt2wHardwareOnly();
        }
        if (__atomic_load_n(&gDt2wEnabled, __ATOMIC_ACQUIRE) != 0u &&
            baldur_touch_dt2w_exit_sleep != nullptr) {
            baldur_touch_dt2w_exit_sleep(false);
        }
        if (!gCycle.on_will_not_sleep(
                &wuji_sleep_hold,
                [](bool on) { setInternalDisplayPower(on); },
                []() { resumeExternalDp(); },
                []() -> bool { return gLifecycle.is_shutting_down(); })) {
            break;
        }
        printf("BALDUR Sleep: sleep aborted (WillNotSleep) -> restored display (internal=%u)\n",
               __atomic_load_n(&gCycle.saved_internal_on, __ATOMIC_ACQUIRE));
        break;
    }
    case kIOMessageSystemHasPoweredOn: {
        const uint32_t armcpuReason = (&armcpu_sleep_stats) ? armcpu_sleep_stats.last_reason : ArmcpuWakeNone;
        int32_t cycleSource = WakeNone;
        if (!gCycle.on_has_powered_on(
                &wuji_sleep_hold,
                armcpuReason,
                [](bool on) { setInternalDisplayPower(on); },
                []() { resumeExternalDp(); },
                &cycleSource,
                []() -> bool { return gLifecycle.is_shutting_down(); })) {
            if (__atomic_load_n(&gDt2wSpiAttached, __ATOMIC_ACQUIRE) != 0u) {
                disarmDt2wHardwareOnly();
            }
            wifiSleepResumeSerialized();
            break;
        }

        if (__atomic_load_n(&gDt2wSpiAttached, __ATOMIC_ACQUIRE) != 0u) {
            disarmDt2wHardwareOnly();
        }
        if (__atomic_load_n(&gDt2wEnabled, __ATOMIC_ACQUIRE) != 0u &&
            baldur_touch_dt2w_exit_sleep != nullptr) {
            baldur_touch_dt2w_exit_sleep(cycleSource == WakeTouchDt2w);
        }
        wifiSleepResumeSerialized();

        uint32_t btnIrqs = 0u, btnForeign = 0u, btnSpurious = 0u;
        baldur_buttons_sleep_stats(&btnIrqs, &btnForeign, &btnSpurious);
        if (&armcpu_sleep_stats) {
            const volatile struct armcpu_sleep_stats &st = armcpu_sleep_stats;
            const uint64_t asleepMs = ticks_to_ms(st.asleep_ticks, readCounterHz());
            printf("BALDUR Sleep: woke by %s (reason=%u intid=%u) after %llu ms; "
                   "internal=%u entries=%u spurious=%u masked_gpios=%u cpu_off_fail=%u unarmed=%u "
                   "phase=%u btn_irq=(%u,%u,%u)\n",
                   wake_reason_name(st.last_reason, cycleSource), st.last_reason, st.last_intid,
                   (unsigned long long)asleepMs,
                   __atomic_load_n(&gCycle.saved_internal_on, __ATOMIC_ACQUIRE),
                   st.entries, st.spurious,
                   gTlmmCtx.last_masked_count, st.cpu_off_failures, st.unarmed,
                   st.phase, btnIrqs, btnForeign, btnSpurious);
        }
        if (root) {
            const char *reason = user_active_reason(cycleSource);
            if (reason != nullptr) {
                root->requestUserActive(root, reason);
            }
        }
        break;
    }
    default:
        break;
    }
    return kIOReturnSuccess;
}

bool waitAllCpusCompleted() {
    for (unsigned tries = 0u; tries < 480u; ++tries) {
        if (gLifecycle.is_shutting_down()) {
            return false;
        }
        const unsigned avail = processor_avail_count;
        const unsigned total = static_cast<unsigned>(ml_get_cpu_count());
        if (total > 0u && avail >= total) {
            armcpu_complete_cpu_init_once();
            printf("BALDUR Sleep: all %u/%u CPUs online -> armcpu_complete_cpu_init_once() done\n",
                   avail, total);
            return true;
        }
        IOSleep(250);
    }
    printf("BALDUR Sleep: TIMEOUT only %u/%u CPUs online; refusing to register sleep\n",
           processor_avail_count, static_cast<unsigned>(ml_get_cpu_count()));
    return false;
}

void sleepInitThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "baldur sleep");

    if (!waitAllCpusCompleted()) {
        gStageMachine.set_error(gLifecycle.is_shutting_down() ? -9 : -6);
        thread_terminate(current_thread());
        return;
    }

    // Wait within a bounded <= 20s wall-clock budget for BaldurButtons probe + wake IRQ arm.
    bool wakeIrqReady = false;
    const uint64_t armStartMs = nowMs();
    while ((nowMs() - armStartMs) < kButtonsArmTimeoutMs) {
        if (gLifecycle.is_shutting_down()) {
            gStageMachine.set_error(-9);
            thread_terminate(current_thread());
            return;
        }
        if (baldur_buttons_sleep_arm()) {
            wakeIrqReady = true;
            break;
        }
        if (baldur_buttons_sleep_irq_tripped()) {
            break;
        }
        IOSleep(250);
    }
    if (gLifecycle.is_shutting_down()) {
        baldur_buttons_sleep_disarm();
        gStageMachine.set_error(-9);
        thread_terminate(current_thread());
        return;
    }
    if (!wakeIrqReady && gWakeAfterS == 0u) {
        gStageMachine.set_error(-7);
        printf("BALDUR Sleep: power-key wake IRQ (INTID %u) unavailable and wake-after=0; refusing sleep\n",
               kPowerWakeIntid);
        thread_terminate(current_thread());
        return;
    }
    if (!wakeIrqReady) {
        printf("BALDUR Sleep: power-key wake IRQ (INTID %u) unavailable; proceeding with wake-after=%us\n",
               kPowerWakeIntid, gWakeAfterS);
    }

    // Register IOPMrootDomain sleep/wake notifier BEFORE armcpu_sleep_register(&gBoard)
    // so armcpu_sleep_board_ready is never published until our sleep/wake handler is active.
    IONotifier *notifier = nullptr;
    for (unsigned tries = 0u; tries < 80u && !notifier; ++tries) {
        if (gLifecycle.is_shutting_down()) {
            break;
        }
        if (IOService::getPMRootDomain()) {
            notifier = registerSleepWakeInterest(sleepWakeInterest, nullptr, nullptr);
        }
        if (!notifier) {
            IOSleep(250);
        }
    }
    if (!notifier || gLifecycle.is_shutting_down()) {
        if (notifier) notifier->remove();
        baldur_buttons_sleep_disarm();
        gStageMachine.set_error(gLifecycle.is_shutting_down() ? -9 : -4);
        printf("BALDUR Sleep: registerSleepWakeInterest aborted/failed -> rolled back wake IRQ\n");
        thread_terminate(current_thread());
        return;
    }

    if (!baldur_buttons_sleep_irq_ready() && gWakeAfterS == 0u) {
        notifier->remove();
        baldur_buttons_sleep_disarm();
        gStageMachine.mark_wake_irq_lost();
        printf("BALDUR Sleep: wake IRQ lost before board register -> rolled back\n");
        thread_terminate(current_thread());
        return;
    }

    // Opt-in NT36536 DT2W PDC + masked EDGE-triggered SPI 647 setup (baldur-dt2w=1, default 0).
    // Linux drivers/irqchip/qcom-pdc.c forwards PDC_EDGE_FALLING/RISING to GIC as IRQ_TYPE_EDGE_RISING.
    // Strictly additive: any failure leaves gWakeSpiCount=1 (power-key 778 untouched).
    gWakeSpiCount = 1u;
    gBoard.wake_spi_count = 1u;
    if (__atomic_load_n(&gDt2wEnabled, __ATOMIC_ACQUIRE) != 0u &&
        armcpu_spi_attach_masked_edge != nullptr && armcpu_spi_mask != nullptr &&
        !gLifecycle.is_shutting_down()) {
        IODeviceMemory *pm = IODeviceMemory::withRange(kPdcBase, 0x2000ULL);
        gDt2wPdcMap = pm ? pm->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (pm) pm->release();
        gDt2wPdcVa = gDt2wPdcMap
            ? reinterpret_cast<volatile uint32_t *>(gDt2wPdcMap->getVirtualAddress()) : nullptr;
        // PDC SPI interface page (qcom,canoe-pdc second reg 0x179600f0 size 0xf4):
        // the INTID 647 bit must be edge (0) before the PDC forwards GPIO 158's
        // falling/rising edge to GIC SPI 615.
        IODeviceMemory *sm = IODeviceMemory::withRange(kPdcSpiCfgPagePa, 0x1000ULL);
        gDt2wPdcSpiMap = sm ? sm->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (sm) sm->release();
        gDt2wPdcSpiVa = gDt2wPdcSpiMap
            ? reinterpret_cast<volatile uint32_t *>(gDt2wPdcSpiMap->getVirtualAddress()) : nullptr;
        const uint32_t ver = gDt2wPdcVa ? gDt2wPdcVa[kPdcVersionOff / 4u] : 0u;
        if (gDt2wPdcVa && ver != 0u && ver != UINT32_MAX) {
            const IOReturn trc = armcpu_spi_attach_masked_edge(kTouchWakeIntid, dt2wPrimaryIrq, nullptr);
            if (trc == kIOReturnSuccess) {
                gDt2wPdcVer = ver;
                maskPdcPinTouch();
                const IOReturn clearRc = armcpu_spi_clear_pending
                    ? armcpu_spi_clear_pending(kTouchWakeIntid) : kIOReturnUnsupported;
                if (clearRc == kIOReturnSuccess) {
                    __atomic_store_n(&gDt2wSpiAttached, 1u, __ATOMIC_RELEASE);
                    gWakeSpiCount = 2u;
                    gBoard.wake_spi_count = 2u;
                    printf("BALDUR Sleep: opt-in DT2W PDC pin %u -> GIC INTID %u attached masked edge "
                           "(pdc ver=0x%x spi_cfg_map=%u)\n",
                           kPdcPinTouch, kTouchWakeIntid, ver, gDt2wPdcSpiVa ? 1u : 0u);
                } else {
                    printf("BALDUR Sleep: opt-in DT2W SPI %u clear_pending failed rc=0x%x -> power-key wake only\n",
                           kTouchWakeIntid, (unsigned)clearRc);
                }
            } else {
                printf("BALDUR Sleep: opt-in DT2W SPI %u attach failed rc=0x%x -> power-key wake only\n",
                       kTouchWakeIntid, (unsigned)trc);
            }
        } else {
            printf("BALDUR Sleep: opt-in DT2W PDC map/version unavailable -> power-key wake only\n");
        }
    }

    int rc = -1;
    for (unsigned tries = 0u; tries < 20u; ++tries) {
        if (!gLifecycle.enter_init_critical()) {
            rc = -9;
            break;
        }
        rc = armcpu_sleep_register(&gBoard);
        gLifecycle.leave_init_critical();
        if (rc == 0) {
            break;
        }
        if (gLifecycle.is_shutting_down()) {
            rc = -9;
            break;
        }
        IOSleep(250);
    }
    if (rc != 0 || gLifecycle.is_shutting_down()) {
        armcpu_sleep_unregister();
        notifier->remove();
        if (__atomic_load_n(&gDt2wSpiAttached, __ATOMIC_ACQUIRE) != 0u) {
            disarmDt2wHardwareOnly();
        }
        baldur_buttons_sleep_disarm();
        gStageMachine.set_error(gLifecycle.is_shutting_down() ? -9 : -3);
        printf("BALDUR Sleep: armcpu_sleep_register failed/aborted rc=%d\n", rc);
        thread_terminate(current_thread());
        return;
    }

    if (!baldur_buttons_sleep_irq_ready() && gWakeAfterS == 0u) {
        // Storm tripped right as board registered: roll back cleanly.
        armcpu_sleep_unregister();
        notifier->remove();
        if (__atomic_load_n(&gDt2wSpiAttached, __ATOMIC_ACQUIRE) != 0u) {
            disarmDt2wHardwareOnly();
        }
        baldur_buttons_sleep_disarm();
        gStageMachine.mark_wake_irq_lost();
        printf("BALDUR Sleep: wake IRQ lost during init -> rolled back sleep registration\n");
        thread_terminate(current_thread());
        return;
    }

    int32_t finalStage = 0;
    const volatile uint32_t *boardReadyPtr = (&armcpu_sleep_board_ready != nullptr) ? &armcpu_sleep_board_ready : nullptr;
    bool published = false;
    if (gLifecycle.enter_init_critical()) {
        published = gStageMachine.try_publish_ready(boardReadyPtr, &finalStage);
        gLifecycle.leave_init_critical();
    }
    if (!published || gLifecycle.is_shutting_down()) {
        // Concurrent storm handler or shutdown already revoked readiness; tear down cleanly.
        armcpu_sleep_unregister();
        notifier->remove();
        if (__atomic_load_n(&gDt2wSpiAttached, __ATOMIC_ACQUIRE) != 0u) {
            disarmDt2wHardwareOnly();
        }
        baldur_buttons_sleep_disarm();
        printf("BALDUR Sleep: aborted READY transition (stage=%d board_ready=%u shutdown=%u)\n",
               finalStage, boardReadyPtr ? __atomic_load_n(boardReadyPtr, __ATOMIC_ACQUIRE) : 0u,
               gLifecycle.is_shutting_down() ? 1u : 0u);
        thread_terminate(current_thread());
        return;
    }
    printf("BALDUR Sleep: READY wake_intid=%u wake_spis=%u wake_after=%us tlmm_mask=%u wake_irq=%s dt2w=%u deep=%u board_ready=1\n",
           kPowerWakeIntid, gWakeSpiCount, gWakeAfterS, gTlmmMaskEnabled ? 1u : 0u,
           baldur_buttons_sleep_irq_ready() ? "ready" : "timer-only",
           __atomic_load_n(&gDt2wSpiAttached, __ATOMIC_ACQUIRE),
           __atomic_load_n(&gDeepSleepEnabled, __ATOMIC_ACQUIRE));
    thread_terminate(current_thread());
}

int baldurSleepSysctlHandler(struct sysctl_oid *oidp, void *arg1, int arg2,
                             struct sysctl_req *req) {
    (void)oidp;
    (void)arg1;
    (void)arg2;
    if (req->newptr) {
        return EPERM;
    }

    SleepTelemetrySnapshot snap = {};
    snap.enabled = __atomic_load_n(&gEnabled, __ATOMIC_ACQUIRE);
    snap.stage = gStageMachine.load();
    snap.hold = __atomic_load_n(&wuji_sleep_hold, __ATOMIC_ACQUIRE);
    snap.wake_source = __atomic_load_n(&gCycle.last_wake_source, __ATOMIC_ACQUIRE);
    snap.masked_gpios = gTlmmCtx.last_masked_count;
    snap.wake_irq_ready = baldur_buttons_sleep_irq_ready() ? 1u : 0u;
    baldur_buttons_sleep_stats(&snap.btn_irqs, &snap.btn_foreign, &snap.btn_spurious);
    snap.dt2w_enabled = __atomic_load_n(&gDt2wEnabled, __ATOMIC_ACQUIRE);
    snap.deep_sleep = __atomic_load_n(&gDeepSleepEnabled, __ATOMIC_ACQUIRE);
    if (baldur_touch_dt2w_stats != nullptr) {
        baldur_touch_dt2w_stats(&snap.dt2w_enabled, &snap.dt2w_armed,
                                &snap.dt2w_wakes, &snap.dt2w_ignored, &snap.dt2w_storms);
    }
    // DT2W / PDC / GPIO 158 field diagnostics: pre_irqs is the INTID 647 count
    // since the last arm (s2idle wake poll + primary handler); the *_rb values
    // are latched at arm time so a single post-wake read shows the configuration
    // that was live during sleep.
    snap.dt2w_pre_irqs = __atomic_load_n(&gDt2wPreSleepIrqs, __ATOMIC_ACQUIRE);
    snap.pdc_cfg_rb = __atomic_load_n(&gDt2wPdcCfgLast, __ATOMIC_ACQUIRE);
    snap.pdc_spi_rb = __atomic_load_n(&gDt2wPdcSpiLast, __ATOMIC_ACQUIRE);
    snap.gpio158_cfg_rb = __atomic_load_n(&gDt2wGpioCfgLast, __ATOMIC_ACQUIRE);
    snap.dt2w_arm_rc = __atomic_load_n(&gDt2wLastArmRc, __ATOMIC_ACQUIRE);

    if (&armcpu_sleep_stats) {
        const volatile struct armcpu_sleep_stats &st = armcpu_sleep_stats;
        snap.entries = st.entries;
        snap.spurious = st.spurious;
        snap.last_intid = st.last_intid;
        snap.last_reason = st.last_reason;
        snap.cpu_off_failures = st.cpu_off_failures;
        snap.asleep_ms = ticks_to_ms(st.asleep_ticks, readCounterHz());
        snap.armcpu_phase = st.phase;
        snap.unarmed = st.unarmed;
    }

    char buf[640];
    const size_t len = format_sleep_telemetry(buf, sizeof(buf), snap);
    return SYSCTL_OUT(req, buf, len + 1u);
}

void registerSleepSysctl() {
    if (gSleepSysctlReg) {
        return;
    }
    gSleepSysctlOid.oid_parent = &sysctl__kern_children;
    gSleepSysctlOid.oid_number = OID_AUTO;
    gSleepSysctlOid.oid_kind = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gSleepSysctlOid.oid_name = "baldur_sleep";
    gSleepSysctlOid.oid_handler = baldurSleepSysctlHandler;
    gSleepSysctlOid.oid_fmt = "A";
    gSleepSysctlOid.oid_descr = "BALDUR platform sleep status and telemetry";
    gSleepSysctlOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gSleepSysctlOid);
    gSleepSysctlReg = true;
}
}  // namespace

extern "C" bool baldur_sleep_enabled(void) {
    return __atomic_load_n(&gEnabled, __ATOMIC_ACQUIRE) != 0u;
}

// Primary-IRQ-safe: atomically revokes ArmCpu sleep registration when the wake IRQ
// trips its storm breaker and no independent timer wake-after fallback exists.
extern "C" void baldur_sleep_on_wake_irq_lost(void) {
    if (gWakeAfterS == 0u) {
        if (armcpu_sleep_unregister) {
            armcpu_sleep_unregister();
        }
        gStageMachine.mark_wake_irq_lost();
    }
}

extern "C" void baldur_sleep_start(void) {
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return;
    }

    // Always expose read-only kern.baldur_sleep so userland can confirm enabled=0 on default boots.
    registerSleepSysctl();

    unsigned enabled = 0u;
    if (!PE_parse_boot_argn("platform-sleep", &enabled, sizeof(enabled)) || enabled != 1u) {
        return;
    }
    unsigned wakeAfter = 0u;
    (void)PE_parse_boot_argn("platform-sleep-wake-after", &wakeAfter, sizeof(wakeAfter));
    gWakeAfterS = wakeAfter;

    unsigned dt2w = 0u;
    (void)PE_parse_boot_argn("baldur-dt2w", &dt2w, sizeof(dt2w));
    __atomic_store_n(&gDt2wEnabled, (dt2w == 1u) ? 1u : 0u, __ATOMIC_RELEASE);

    unsigned deepSleep = 0u;
    (void)PE_parse_boot_argn("baldur-deep-sleep", &deepSleep, sizeof(deepSleep));
    __atomic_store_n(&gDeepSleepEnabled, (deepSleep == 1u) ? 1u : 0u, __ATOMIC_RELEASE);

    __atomic_store_n(&gEnabled, 1u, __ATOMIC_RELEASE);
    gStageMachine.set_init();

    if (!armcpu_sleep_register || !armcpu_sleep_unregister || !armcpu_complete_cpu_init_once) {
        gStageMachine.set_error(-1);
        printf("BALDUR Sleep: ArmCpu sleep/once-init API absent\n");
        return;
    }

    unsigned tlmm = 1u;
    (void)PE_parse_boot_argn("platform-sleep-tlmm", &tlmm, sizeof(tlmm));
    gTlmmMaskEnabled = (tlmm != 0u);
    if (gTlmmMaskEnabled) {
        IODeviceMemory *m = IODeviceMemory::withRange(
            kTlmmBase, static_cast<IOByteCount>(kTlmmPins) * kTlmmStride);
        gTlmmMap = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (m) {
            m->release();
        }
        gTlmmVa = gTlmmMap ? static_cast<uintptr_t>(gTlmmMap->getVirtualAddress()) : 0u;
        if (gTlmmVa == 0u) {
            gStageMachine.set_error(-2);
            printf("BALDUR Sleep: TLMM MMIO map failed\n");
            return;
        }
    }

    gWifiSleepLock = IOLockAlloc();
    if (!gWifiSleepLock) {
        gStageMachine.set_error(-10);
        printf("BALDUR Sleep: IOLockAlloc failed\n");
        return;
    }

    thread_t th = nullptr;
    if (kernel_thread_start(sleepInitThread, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    } else {
        gStageMachine.set_error(-5);
        printf("BALDUR Sleep: failed to start init thread\n");
    }
}
