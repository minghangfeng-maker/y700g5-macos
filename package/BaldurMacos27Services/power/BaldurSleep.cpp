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
//       * kIOMessageSystemWillPowerOn: claims power-key system wake event.
//       * kIOMessageSystemHasPoweredOn / aborted WillNotSleep: releases
//         wuji_sleep_hold (refusing duplicate restores), restores internal
//         display ONLY if it was ON before sleep (preserving external-only mode),
//         resumes DP, updates gLastWakeSource per cycle, and logs telemetry.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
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

bool baldur_internal_display_is_on(void) __attribute__((weak_import));
void native_legacy_power_transition(bool on) __attribute__((weak_import));
bool baldur_backlight_is_hw_off(void) __attribute__((weak_import));
bool baldur_backlight_is_dark(void) __attribute__((weak_import));
void baldur_backlight_diag(int32_t *outStage, uint32_t *outLevel,
                           uint32_t *outWrites, uint32_t *outErrs) __attribute__((weak_import));
bool baldur_backlight_power(bool on) __attribute__((weak_import));
void baldur_dpu_power(bool on) __attribute__((weak_import));
int wuji_dpout_quiesce(uint32_t ms) __attribute__((weak_import));
void wuji_dpout_resume(void) __attribute__((weak_import));
}

namespace {
using namespace baldur_sleep;

constexpr IOOptionBits kWakeSourceOption = 0x1u;  // kIOPMWakeEventSource
constexpr uint32_t kDpQuiesceTimeoutMs   = 500u;
constexpr uint32_t kButtonsArmTimeoutMs  = 20000u;
constexpr uint32_t kBacklightOffWaitMs   = 80u;

volatile uint32_t gStarted = 0u;
volatile uint32_t gEnabled = 0u;
volatile int32_t  gStage   = 0;   // 0=off, 1=init, 2=ready, <0=error
volatile uint32_t gDpQuiesceFailures = 0u;
uint32_t gWakeAfterS = 0u;

IOMemoryMap *gTlmmMap = nullptr;
uintptr_t gTlmmVa = 0u;
bool gTlmmMaskEnabled = true;

// Trivially zero-initialized POD state (emits zero __mod_init_func constructors).
TlmmSleepContext gTlmmCtx = {};
SleepDisplayCycleState gCycle = {};

const uint32_t kWakeSpis[1] = { kPowerWakeIntid };

struct sysctl_oid gSleepSysctlOid;
bool gSleepSysctlReg = false;

inline void memoryBarrier() {
    __asm__ volatile("dsb sy" ::: "memory");
}

inline volatile uint32_t *pinIntrCfg(uint32_t pin) {
    return reinterpret_cast<volatile uint32_t *>(
        gTlmmVa + static_cast<uintptr_t>(pin) * kTlmmStride + kIntrCfgOff);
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
    if (wake_spi_matches(intid, kWakeSpis, 1u) && intid == kPowerWakeIntid) {
        if (baldur_buttons_sleep_check()) {
            __atomic_store_n(&gCycle.wake_source, WakePower, __ATOMIC_RELEASE);
            return 1;
        }
    }
    return 0;
}

void sleepRestore() {
    if (gTlmmMaskEnabled && gTlmmVa != 0u) {
        (void)tlmm_restore_sleep(
            gTlmmCtx,
            [](uint32_t pin, uint32_t val) { *pinIntrCfg(pin) = val; });
        memoryBarrier();
    }
}

const struct armcpu_sleep_board gBoard = {
    sleepPrepare,
    sleepShouldWake,
    sleepRestore,
    kWakeSpis,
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

IOReturn sleepWakeInterest(void *, void *, natural_t message, IOService *, void *, vm_size_t) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    switch (message) {
    case kIOMessageSystemWillSleep: {
        int32_t preBlStage = 0;
        uint32_t preBlLvl = 0u, preBlWrites = 0u, preBlErrs = 0u;
        if (baldur_backlight_diag) {
            baldur_backlight_diag(&preBlStage, &preBlLvl, &preBlWrites, &preBlErrs);
        }

        const bool entered = gCycle.on_will_sleep(
            &wuji_sleep_hold,
            []() -> bool {
                return baldur_internal_display_is_on ? baldur_internal_display_is_on() : true;
            },
            []() {
                const bool pwrArmed = baldur_buttons_sleep_irq_ready();
                printf("BALDUR Sleep: entering system sleep (wake_irq=%u internal_on=%u tlmm_mask=%u hold=%u)\n",
                       pwrArmed ? 1u : 0u,
                       __atomic_load_n(&gCycle.saved_internal_on, __ATOMIC_ACQUIRE),
                       gTlmmMaskEnabled ? 1u : 0u,
                       __atomic_load_n(&wuji_sleep_hold, __ATOMIC_ACQUIRE));
                if (wuji_dpout_quiesce) {
                    const int qrc = wuji_dpout_quiesce(kDpQuiesceTimeoutMs);
                    if (qrc != 0) {
                        const uint32_t fails = __atomic_add_fetch(&gDpQuiesceFailures, 1u, __ATOMIC_RELAXED);
                        printf("BALDUR Sleep: wuji_dpout_quiesce(%ums) failed rc=%d (failures=%u)\n",
                               kDpQuiesceTimeoutMs, qrc, fails);
                    }
                }
            },
            [](bool on) { setInternalDisplayPower(on); },
            [&]() {
                bool confirmed = false;
                for (unsigned waited = 0u; waited < kBacklightOffWaitMs; waited += 5u) {
                    if (baldur_backlight_is_hw_off) {
                        if (baldur_backlight_is_hw_off()) {
                            confirmed = true;
                            break;
                        }
                    } else if (baldur_backlight_diag && preBlStage >= 2) {
                        int32_t curStage = 0;
                        uint32_t curLvl = 0u, curWrites = 0u, curErrs = 0u;
                        baldur_backlight_diag(&curStage, &curLvl, &curWrites, &curErrs);
                        const bool writeOk = (curWrites > preBlWrites) &&
                                             ((curWrites - preBlWrites) > (curErrs - preBlErrs));
                        if (writeOk && baldur_backlight_is_dark && baldur_backlight_is_dark()) {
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
        if (!entered) {
            break;
        }
        break;
    }
    case kIOMessageSystemWillPowerOn: {
        const int32_t src = __atomic_load_n(&gCycle.wake_source, __ATOMIC_ACQUIRE);
        if (root && src != WakeNone) {
            root->claimSystemWakeEvent(root, kWakeSourceOption, wake_reason_name(ArmcpuWakeSource, src));
        }
        break;
    }
    case kIOMessageSystemWillNotSleep: {
        if (!gCycle.on_will_not_sleep(
                &wuji_sleep_hold,
                [](bool on) { setInternalDisplayPower(on); },
                []() { resumeExternalDp(); })) {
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
                &cycleSource)) {
            break;
        }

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
        if (root && cycleSource == WakePower) {
            root->requestUserActive(root, "baldur power key");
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
        __atomic_store_n(&gStage, -6, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    // Wait within a bounded <= 20s wall-clock budget for BaldurButtons probe + wake IRQ arm.
    bool wakeIrqReady = false;
    const uint64_t armStartMs = nowMs();
    while ((nowMs() - armStartMs) < kButtonsArmTimeoutMs) {
        if (baldur_buttons_sleep_arm()) {
            wakeIrqReady = true;
            break;
        }
        if (baldur_buttons_sleep_irq_tripped()) {
            break;
        }
        IOSleep(250);
    }
    if (!wakeIrqReady && gWakeAfterS == 0u) {
        __atomic_store_n(&gStage, -7, __ATOMIC_RELEASE);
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
        if (IOService::getPMRootDomain()) {
            notifier = registerSleepWakeInterest(sleepWakeInterest, nullptr, nullptr);
        }
        if (!notifier) {
            IOSleep(250);
        }
    }
    if (!notifier) {
        baldur_buttons_sleep_disarm();
        __atomic_store_n(&gStage, -4, __ATOMIC_RELEASE);
        printf("BALDUR Sleep: registerSleepWakeInterest failed -> rolled back wake IRQ\n");
        thread_terminate(current_thread());
        return;
    }

    if (!baldur_buttons_sleep_irq_ready() && gWakeAfterS == 0u) {
        notifier->remove();
        baldur_buttons_sleep_disarm();
        __atomic_store_n(&gStage, -8, __ATOMIC_RELEASE);
        printf("BALDUR Sleep: wake IRQ lost before board register -> rolled back\n");
        thread_terminate(current_thread());
        return;
    }

    int rc = -1;
    for (unsigned tries = 0u; tries < 20u; ++tries) {
        rc = armcpu_sleep_register(&gBoard);
        if (rc == 0) {
            break;
        }
        IOSleep(250);
    }
    if (rc != 0) {
        notifier->remove();
        baldur_buttons_sleep_disarm();
        __atomic_store_n(&gStage, -3, __ATOMIC_RELEASE);
        printf("BALDUR Sleep: armcpu_sleep_register failed rc=%d\n", rc);
        thread_terminate(current_thread());
        return;
    }

    if (!baldur_buttons_sleep_irq_ready() && gWakeAfterS == 0u) {
        // Storm tripped right as board registered: roll back cleanly.
        armcpu_sleep_unregister();
        notifier->remove();
        baldur_buttons_sleep_disarm();
        __atomic_store_n(&gStage, -8, __ATOMIC_RELEASE);
        printf("BALDUR Sleep: wake IRQ lost during init -> rolled back sleep registration\n");
        thread_terminate(current_thread());
        return;
    }

    int32_t expectedStage = 1;
    if (!__atomic_compare_exchange_n(&gStage, &expectedStage, 2, false,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        // Concurrent storm handler already moved gStage to -8; ensure full teardown.
        armcpu_sleep_unregister();
        notifier->remove();
        baldur_buttons_sleep_disarm();
        printf("BALDUR Sleep: aborted READY transition (stage=%d)\n", expectedStage);
        thread_terminate(current_thread());
        return;
    }
    printf("BALDUR Sleep: READY wake_intid=%u wake_after=%us tlmm_mask=%u wake_irq=%s board_ready=%u\n",
           kPowerWakeIntid, gWakeAfterS, gTlmmMaskEnabled ? 1u : 0u,
           baldur_buttons_sleep_irq_ready() ? "ready" : "timer-only",
           (&armcpu_sleep_board_ready) ? __atomic_load_n(&armcpu_sleep_board_ready, __ATOMIC_ACQUIRE) : 0u);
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
    snap.stage = __atomic_load_n(&gStage, __ATOMIC_ACQUIRE);
    snap.hold = __atomic_load_n(&wuji_sleep_hold, __ATOMIC_ACQUIRE);
    snap.wake_source = __atomic_load_n(&gCycle.last_wake_source, __ATOMIC_ACQUIRE);
    snap.masked_gpios = gTlmmCtx.last_masked_count;
    snap.wake_irq_ready = baldur_buttons_sleep_irq_ready() ? 1u : 0u;
    baldur_buttons_sleep_stats(&snap.btn_irqs, &snap.btn_foreign, &snap.btn_spurious);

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

    char buf[384];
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
        __atomic_store_n(&gStage, -8, __ATOMIC_RELEASE);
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

    __atomic_store_n(&gEnabled, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gStage, 1, __ATOMIC_RELEASE);

    if (!armcpu_sleep_register || !armcpu_sleep_unregister || !armcpu_complete_cpu_init_once) {
        __atomic_store_n(&gStage, -1, __ATOMIC_RELEASE);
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
            __atomic_store_n(&gStage, -2, __ATOMIC_RELEASE);
            printf("BALDUR Sleep: TLMM MMIO map failed\n");
            return;
        }
    }

    thread_t th = nullptr;
    if (kernel_thread_start(sleepInitThread, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    } else {
        __atomic_store_n(&gStage, -5, __ATOMIC_RELEASE);
        printf("BALDUR Sleep: failed to start init thread\n");
    }
}
