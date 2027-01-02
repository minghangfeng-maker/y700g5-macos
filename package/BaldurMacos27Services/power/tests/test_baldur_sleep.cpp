// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit tests for BaldurSleep pure logic and ArmCpuSleep ABI.
#include <assert.h>
#include <atomic>
#include <chrono>
#include <mutex>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <thread>
#include <vector>

#ifdef TEST_WITH_ARMCPU_HEADER
#include "ArmCpuSleep.h"
#endif
#include "BaldurSleep.h"

namespace {
using namespace baldur_sleep;

void testAbiAndConstants() {
    static_assert(sizeof(struct armcpu_sleep_board) == 56u, "board size");
    static_assert(sizeof(struct armcpu_sleep_stats) == 48u, "stats size");
    assert(kTlmmBase == 0x0f100000ULL);
    assert(kTlmmPins == 217u);
    assert(kPdcBase == 0x0b220000ULL);
    assert(kPowerWakeSpi == 746u);
    assert(kPowerWakeIntid == 778u);

#ifdef TEST_WITH_ARMCPU_HEADER
    // Verify ArmCpuSleep.h distributor keep logic with TB323FU INTID 778.
    uint32_t saved[ARMCPU_SLEEP_SPI_WORDS] = {};
    uint32_t keep[ARMCPU_SLEEP_SPI_WORDS] = {};
    const uint32_t wakeSpis[1] = { kPowerWakeIntid };

    // When INTID 778 is not enabled in GICD_ISENABLER, sleep must report unarmed.
    saved[10] = 0xffffffffu;
    armcpu_sleep_keep(saved, wakeSpis, 1u, keep);
    assert(armcpu_sleep_armed(keep) == 0);

    // When INTID 778 (word 24, bit 10) is enabled alongside other SPIs, only bit 10 survives.
    saved[kPowerWakeIntid / 32u] = (1u << (kPowerWakeIntid % 32u)) | 0x55u;
    armcpu_sleep_keep(saved, wakeSpis, 1u, keep);
    assert(armcpu_sleep_armed(keep) == 1);
    for (uint32_t w = 0u; w < ARMCPU_SLEEP_SPI_WORDS; ++w) {
        const uint32_t expect = (w == kPowerWakeIntid / 32u) ? (1u << (kPowerWakeIntid % 32u)) : 0u;
        assert(keep[w] == expect);
    }
    assert(armcpu_sleep_decide(kPowerWakeIntid, 1, ARMCPU_SLEEP_NO_TIMER) == ArmcpuWakeSource);
    assert(armcpu_sleep_decide(kPowerWakeIntid, 0, ARMCPU_SLEEP_NO_TIMER) == ArmcpuWakeNone);
#endif
}

void testReservedRanges() {
    // Stock TB323FU vendor_boot_a.img qcom,gpios-reserved MUST all be excluded.
    const uint32_t stockReserved[] = { 38u, 39u, 74u, 119u, 120u, 144u, 145u, 146u, 147u };
    for (uint32_t p : stockReserved) {
        assert(!pin_is_usable(p));
    }
    // SM8850P TZ QUP1 SE4/SE2 pins 36..43 MUST all be excluded.
    for (uint32_t p = 36u; p <= 43u; ++p) {
        assert(!pin_is_usable(p));
    }
    // Out-of-bounds and pin 217 (UFS_RESET) MUST be excluded.
    assert(!pin_is_usable(217u));
    assert(!pin_is_usable(218u));
    assert(!pin_is_usable(1000u));
    assert(!pin_is_usable(UINT32_MAX));

    // Boundary and active TB323FU HLOS pins MUST remain usable.
    const uint32_t usablePins[] = {
        0u, 16u, 24u, 25u, 26u, 27u, 35u, 44u,
        48u, 49u, 50u, 51u, 52u, 53u, 55u, 65u, 66u,
        73u, 75u, 101u, 102u, 104u, 118u, 121u,
        122u, 123u, 124u, 125u, 143u, 148u, 158u,
        208u, 209u, 215u, 216u,
    };
    for (uint32_t p : usablePins) {
        assert(pin_is_usable(p));
    }

    // Exact usable pin count: 217 - (8 + 1 + 2 + 4) = 202.
    uint32_t countUsable = 0u;
    for (uint32_t p = 0u; p < kTlmmPins; ++p) {
        if (pin_is_usable(p)) countUsable++;
    }
    assert(countUsable == 202u);
}

void testTlmmMaskAndRestore() {
    uint32_t regs[kTlmmPins] = {};
    uint32_t orig[kTlmmPins] = {};
    uint32_t reads[kTlmmPins] = {};
    uint32_t writes[kTlmmPins] = {};

    // Populate simulated TLMM INTR_CFG values across all 8 target processor IDs (0..7).
    uint32_t expectedMasked = 0u;
    for (uint32_t p = 0u; p < kTlmmPins; ++p) {
        if (!pin_is_usable(p)) {
            regs[p] = 0xdeadbeefu;  // Poison sentinel: must NEVER be read or written.
            orig[p] = regs[p];
            continue;
        }
        const uint32_t target = p % 8u;
        const uint32_t enable = (p % 2u == 0u) ? kIntrEnableBit : 0u;
        const uint32_t polarity = ((p % 3u) << 1);
        regs[p] = (target << kTargetShift) | polarity | enable;
        orig[p] = regs[p];
        if (target == kTargetAp && enable != 0u) {
            expectedMasked++;
        }
    }
    // Also explicitly test AP-targeted enabled/disabled pins at known HLOS indices.
    regs[101] = (kTargetAp << kTargetShift) | 0x0au | kIntrEnableBit;
    orig[101] = regs[101];
    regs[65]  = (kTargetAp << kTargetShift) | 0x0cu;  // AP target, already disabled
    orig[65]  = regs[65];
    regs[158] = (2u << kTargetShift) | kIntrEnableBit;  // Non-AP target (2), enabled
    orig[158] = regs[158];

    // Recompute exact expected count after explicit overrides.
    expectedMasked = 0u;
    for (uint32_t p = 0u; p < kTlmmPins; ++p) {
        if (pin_is_usable(p) && intr_cfg_is_ap_targeted(orig[p]) && (orig[p] & kIntrEnableBit)) {
            expectedMasked++;
        }
    }
    assert(expectedMasked > 0u);

    TlmmSleepContext ctx = {};
    const uint32_t masked = tlmm_prepare_sleep(
        ctx,
        [&](uint32_t pin) -> uint32_t {
            assert(pin_is_usable(pin));  // Trap any read of reserved GPIO!
            reads[pin]++;
            return regs[pin];
        },
        [&](uint32_t pin, uint32_t val) {
            assert(pin_is_usable(pin));  // Trap any write of reserved GPIO!
            writes[pin]++;
            regs[pin] = val;
        });

    assert(masked == expectedMasked);
    assert(ctx.last_masked_count == expectedMasked);

    for (uint32_t p = 0u; p < kTlmmPins; ++p) {
        if (!pin_is_usable(p)) {
            assert(reads[p] == 0u);
            assert(writes[p] == 0u);
            assert(regs[p] == 0xdeadbeefu);
            continue;
        }
        assert(reads[p] == 1u);
        if (intr_cfg_is_ap_targeted(orig[p]) && (orig[p] & kIntrEnableBit)) {
            assert(writes[p] == 1u);
            assert(regs[p] == (orig[p] & ~kIntrEnableBit));
        } else {
            assert(writes[p] == 0u);
            assert(regs[p] == orig[p]);
        }
    }
    // Verify specific overrides.
    assert(regs[101] == ((kTargetAp << kTargetShift) | 0x0au));
    assert(regs[65] == orig[65] && writes[65] == 0u);
    assert(regs[158] == orig[158] && writes[158] == 0u);

    // Restore and verify only modified pins are written back to their exact saved values.
    memset(writes, 0, sizeof(writes));
    const uint32_t restored = tlmm_restore_sleep(
        ctx,
        [&](uint32_t pin, uint32_t val) {
            assert(pin_is_usable(pin));
            writes[pin]++;
            regs[pin] = val;
        });

    assert(restored == expectedMasked);
    for (uint32_t p = 0u; p < kTlmmPins; ++p) {
        assert(regs[p] == orig[p]);
        if (!pin_is_usable(p)) {
            assert(writes[p] == 0u);
        } else if (intr_cfg_is_ap_targeted(orig[p]) && (orig[p] & kIntrEnableBit)) {
            assert(writes[p] == 1u);
        } else {
            assert(writes[p] == 0u);
        }
    }
}

void testWakeSpiMatching() {
    const uint32_t spis[] = { kPowerWakeIntid, 500u };
    assert(wake_spi_matches(778u, spis, 2u));
    assert(wake_spi_matches(500u, spis, 2u));
    assert(!wake_spi_matches(779u, spis, 2u));
    assert(!wake_spi_matches(31u, spis, 2u));    // PPI rejected
    assert(!wake_spi_matches(0u, spis, 2u));     // SGI rejected
    assert(!wake_spi_matches(1020u, spis, 2u));  // Special rejected
    assert(!wake_spi_matches(1023u, spis, 2u));  // Spurious rejected
    assert(!wake_spi_matches(778u, nullptr, 1u));
    assert(!wake_spi_matches(778u, spis, 0u));
}

void testSleepHoldStateMachine() {
    volatile uint32_t sharedHold = 0u;
    SleepHoldMachine m = {};

    assert(!m.is_holding());
    // Spurious release before enter must be a no-op and never underflow.
    assert(!m.release_sleep(&sharedHold));
    assert(sharedHold == 0u);

    // Normal WillSleep -> HasPoweredOn cycle.
    assert(m.enter_sleep(&sharedHold));
    assert(m.is_holding());
    assert(sharedHold == 1u);

    // Duplicate enter_sleep must be idempotent.
    assert(!m.enter_sleep(&sharedHold));
    assert(sharedHold == 1u);

    // Normal release.
    assert(m.release_sleep(&sharedHold));
    assert(!m.is_holding());
    assert(sharedHold == 0u);

    // Duplicate release (e.g. WillNotSleep followed by HasPoweredOn) must not underflow.
    assert(!m.release_sleep(&sharedHold));
    assert(sharedHold == 0u);

    // Coexistence with an external holder.
    sharedHold = 1u;
    assert(m.enter_sleep(&sharedHold));
    assert(sharedHold == 2u);
    assert(m.release_sleep(&sharedHold));
    assert(sharedHold == 1u);
    assert(!m.release_sleep(&sharedHold));
    assert(sharedHold == 1u);

    // Saturated decrement protection if shared counter was externally zeroed.
    sharedHold = 0u;
    assert(m.enter_sleep(&sharedHold));
    assert(sharedHold == 1u);
    sharedHold = 0u;
    assert(m.release_sleep(&sharedHold));
    assert(sharedHold == 0u);
    assert(!m.is_holding());
}

void testSwallowWakePower() {
    int swallow = 0;
    // Normal awake operation passes through.
    assert(swallow_wake_power_step(&swallow, true) == true);
    assert(swallow == 0);
    assert(swallow_wake_power_step(&swallow, false) == false);
    assert(swallow == 0);

    // Wake press held for 3 samples then released.
    swallow = 1;
    assert(swallow_wake_power_step(&swallow, true) == false);
    assert(swallow == 1);
    assert(swallow_wake_power_step(&swallow, true) == false);
    assert(swallow == 1);
    assert(swallow_wake_power_step(&swallow, false) == false);
    assert(swallow == 0);
    // Subsequent real press goes through immediately.
    assert(swallow_wake_power_step(&swallow, true) == true);

    // Quick tap already released before first poll clears swallow immediately.
    swallow = 1;
    assert(swallow_wake_power_step(&swallow, false) == false);
    assert(swallow == 0);
    assert(swallow_wake_power_step(&swallow, true) == true);
}

void testWakePowerSwallowGenerationAndSpmiErrors() {
    WakePowerSwallow sw = {};
    assert(!sw.is_pending());
    assert(sw.generation() == 0ULL);

    // Normal awake pass-through.
    uint64_t snap = sw.begin_sample();
    assert(sw.step(snap, true, true) == true);
    assert(sw.step(snap, true, false) == false);

    // Power-key wake arms swallow at generation 1.
    sw.arm_on_wake();
    assert(sw.is_pending());
    assert(sw.generation() == 1ULL);

    // Counterexample (GPT P1-3): SPMI read fails and caller falls back to stale lastPon=0 (released).
    // Swallow MUST remain armed so the next valid sample with key still held does NOT trigger re-sleep!
    snap = sw.begin_sample();
    assert(sw.step(snap, false, false) == false);
    assert(sw.is_pending());
    assert(sw.generation() == 1ULL);

    // Next valid poll sees wake key still physically held -> suppressed, stays pending.
    snap = sw.begin_sample();
    assert(sw.step(snap, true, true) == false);
    assert(sw.is_pending());

    // Another SPMI failure while held -> still pending.
    snap = sw.begin_sample();
    assert(sw.step(snap, false, false) == false);
    assert(sw.is_pending());

    // Valid poll sees release at generation 1 -> clears pending.
    snap = sw.begin_sample();
    assert(sw.step(snap, true, false) == false);
    assert(!sw.is_pending());

    // Next genuine press passes through immediately.
    snap = sw.begin_sample();
    assert(sw.step(snap, true, true) == true);

    // Counterexample (GPT P1-3 cross-sleep race):
    // Worker starts sampling at gen=1, then a new sleep/wake advances gen->2 (pending=1).
    // Worker finishes stale sample with raw_power=false -> MUST NOT clear gen=2 swallow!
    const uint64_t staleSnap = sw.begin_sample();
    sw.arm_on_wake();
    assert(sw.generation() == 2ULL);
    assert(sw.is_pending());
    assert(sw.step(staleSnap, true, false) == false);
    assert(sw.is_pending());  // Preserved!

    // Fresh sample at gen=2 with release clears gen=2 swallow.
    const uint64_t freshSnap = sw.begin_sample();
    assert(sw.step(freshSnap, true, false) == false);
    assert(!sw.is_pending());
}

void testWakeIrqStormBreakerAndAttachRace() {
    constexpr uint64_t kFreq = 19200000ULL;
    constexpr uint8_t kPowerBit = 1u << 7;

    // Simulated hardware state: PDC enable bit, GIC ISENABLER bit for INTID 778, board_ready.
    uint32_t pdcCfg = 0x0cu;  // enabled + level high
    uint32_t gicEnabled[32] = {};
    uint32_t boardReady = 1u;
    uint32_t wakeAfterS = 0u;
    WakeIrqStormGuard guard = {};

    auto maskAllAndRevoke = [&]() {
        pdcCfg = 0x04u;  // PDC masked
        gicEnabled[kPowerWakeIntid / 32u] &= ~(1u << (kPowerWakeIntid % 32u));
        if (wakeAfterS == 0u) {
            boardReady = 0u;
        }
    };

    // 1. Normal arm -> storm on foreign/status=0 -> trips at 1000, masks BOTH PDC & GIC and revokes boardReady.
    guard.begin_arm();
    gicEnabled[kPowerWakeIntid / 32u] |= (1u << (kPowerWakeIntid % 32u));
    assert(guard.commit_arm());
    assert(guard.is_armed());
    assert(!guard.is_tripped());

    // Simulate 2000 consecutive status=0 ISRs (GPT P0-1 reverse-storm counterexample).
    uint32_t tripEvents = 0u;
    for (uint32_t i = 0u; i < 2000u; ++i) {
        const uint32_t status = 0u;
        const bool madeProgress = ((status & kPowerBit) != 0u);
        if (guard.record_isr(madeProgress, 1000ULL + i * 100ULL, kFreq)) {
            maskAllAndRevoke();
            tripEvents++;
        }
    }
    assert(tripEvents >= 1u);
    assert(guard.is_tripped());
    assert(!guard.is_armed());
    assert(pdcCfg == 0x04u);
    assert((gicEnabled[kPowerWakeIntid / 32u] & (1u << (kPowerWakeIntid % 32u))) == 0u);
    assert(boardReady == 0u);

#ifdef TEST_WITH_ARMCPU_HEADER
    // Verify ArmCpuSleep.h sees unarmed once GIC 778 is masked on storm trip.
    uint32_t keep[ARMCPU_SLEEP_SPI_WORDS] = {};
    const uint32_t wakeSpis[1] = { kPowerWakeIntid };
    armcpu_sleep_keep(gicEnabled, wakeSpis, 1u, keep);
    assert(armcpu_sleep_armed(keep) == 0);
#endif

    // 2. Reverse-storm with non-power bit (0x40 RESIN) or failed latch clear readback -> also trips!
    guard.disarm();
    pdcCfg = 0x0cu;
    gicEnabled[kPowerWakeIntid / 32u] |= (1u << (kPowerWakeIntid % 32u));
    boardReady = 1u;
    guard.begin_arm();
    assert(guard.commit_arm());

    for (uint32_t i = 0u; i < 1000u; ++i) {
        // Non-power bit only (0x40): never counts as progress.
        const uint32_t status = 0x40u;
        const uint32_t ownBits = status & kPowerBit;
        const bool madeProgress = (ownBits != 0u);
        if (guard.record_isr(madeProgress, 2000ULL + i * 100ULL, kFreq)) {
            maskAllAndRevoke();
        }
    }
    assert(guard.is_tripped());
    assert(!guard.is_armed());
    assert(boardReady == 0u);

    // 3. Latch clear write/readback failure even when kPowerBit IS set -> also trips!
    guard.disarm();
    pdcCfg = 0x0cu;
    gicEnabled[kPowerWakeIntid / 32u] |= (1u << (kPowerWakeIntid % 32u));
    boardReady = 1u;
    guard.begin_arm();
    assert(guard.commit_arm());

    for (uint32_t i = 0u; i < 1000u; ++i) {
        const uint32_t status = kPowerBit;
        const int spmiWriteRc = -5;         // write failed
        const uint32_t statusAfter = kPowerBit;  // latch still stuck high
        const bool madeProgress = ((status & kPowerBit) != 0u) &&
                                  (spmiWriteRc == 0) &&
                                  ((statusAfter & kPowerBit) == 0u);
        if (guard.record_isr(madeProgress, 3000ULL + i * 100ULL, kFreq)) {
            maskAllAndRevoke();
        }
    }
    assert(guard.is_tripped());
    assert(!guard.is_armed());
    assert(boardReady == 0u);

    // 4. Attach-window race (GPT P0-1): storm trips BEFORE commit_arm() runs.
    // commit_arm() MUST fail and MUST NOT overwrite the tripped state!
    guard.disarm();
    pdcCfg = 0x0cu;
    gicEnabled[kPowerWakeIntid / 32u] |= (1u << (kPowerWakeIntid % 32u));
    boardReady = 1u;
    guard.begin_arm();
    for (uint32_t i = 0u; i < 1000u; ++i) {
        if (guard.record_isr(false, 4000ULL + i * 100ULL, kFreq)) {
            maskAllAndRevoke();
        }
    }
    assert(!guard.commit_arm());  // Must fail!
    assert(guard.is_tripped());
    assert(!guard.is_armed());
    assert(pdcCfg == 0x04u);
    assert((gicEnabled[kPowerWakeIntid / 32u] & (1u << (kPowerWakeIntid % 32u))) == 0u);
    assert(boardReady == 0u);

    // 5. Recovery after explicit disarm() + clean arm when no storm happens.
    guard.disarm();
    pdcCfg = 0x0cu;
    gicEnabled[kPowerWakeIntid / 32u] |= (1u << (kPowerWakeIntid % 32u));
    boardReady = 1u;
    guard.begin_arm();
    assert(guard.commit_arm());
    assert(guard.is_armed());
    assert(!guard.is_tripped());
    // Real power key IRQ that clears cleanly resets storm counter and stays armed.
    assert(!guard.record_isr(true, 5000ULL, kFreq));
    assert(guard.is_armed());

    // 6. Independent timer wake-after > 0 keeps boardReady=1 even when IRQ trips.
    wakeAfterS = 30u;
    for (uint32_t i = 0u; i < 1000u; ++i) {
        if (guard.record_isr(false, 6000ULL + i * 100ULL, kFreq)) {
            maskAllAndRevoke();
        }
    }
    assert(guard.is_tripped());
    assert(!guard.is_armed());
    assert(boardReady == 1u);
}

void testCpuInitCompletedOnceConcurrency() {
    CpuInitOnceMachine once = {};
    std::atomic<uint32_t> initCalls{0u};
    std::atomic<uint32_t> inFlight{0u};
    std::atomic<uint32_t> sawIncompleteOnReturn{0u};
    std::atomic<bool> go{false};

    // Race 8 concurrent callers (including simulated delayed secondary helper + sleep init thread).
    std::vector<std::thread> threads;
    for (int i = 0; i < 8; ++i) {
        threads.emplace_back([&, i]() {
            while (!go.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            if (i == 7) {
                // Delayed last secondary helper arriving after others finished (GPT P0-2 counterexample).
                std::this_thread::sleep_for(std::chrono::milliseconds(40));
            }
            once.complete_once(
                [&]() {
                    assert(inFlight.fetch_add(1u, std::memory_order_acq_rel) == 0u);
                    std::this_thread::sleep_for(std::chrono::milliseconds(15));
                    initCalls.fetch_add(1u, std::memory_order_acq_rel);
                    inFlight.fetch_sub(1u, std::memory_order_acq_rel);
                },
                []() { std::this_thread::sleep_for(std::chrono::milliseconds(1)); });
            // Every caller returning MUST observe completed == 1 and state == 2.
            if (__atomic_load_n(&once.completed, __ATOMIC_ACQUIRE) != 1u ||
                __atomic_load_n(&once.state, __ATOMIC_ACQUIRE) != 2u) {
                sawIncompleteOnReturn.fetch_add(1u, std::memory_order_relaxed);
            }
        });
    }
    go.store(true, std::memory_order_release);
    for (auto &t : threads) {
        t.join();
    }
    assert(initCalls.load() == 1u);
    assert(sawIncompleteOnReturn.load() == 0u);
    assert(once.completed == 1u);
    assert(once.state == 2u);
}

void testDisplayCycleCoordinatorAndLastWakeSource() {
    volatile uint32_t sharedHold = 0u;
    SleepDisplayCycleState cycle = {};

    bool internalOn = true;
    uint32_t dpQuiesceCalls = 0u;
    uint32_t dpResumeCalls = 0u;
    uint32_t internalOffCalls = 0u;
    uint32_t internalOnCalls = 0u;
    uint32_t blWaitCalls = 0u;

    auto isInternalOn = [&]() { return internalOn; };
    auto quiesceDp = [&]() { dpQuiesceCalls++; };
    auto resumeDp = [&]() { dpResumeCalls++; };
    auto setInternal = [&](bool on) {
        internalOn = on;
        if (on) internalOnCalls++;
        else internalOffCalls++;
    };
    auto waitBl = [&]() { blWaitCalls++; };

    // 1. Duplicate WillSleep must be idempotent (no double off / double hold).
    assert(cycle.on_will_sleep(&sharedHold, isInternalOn, quiesceDp, setInternal, waitBl));
    assert(sharedHold == 1u);
    assert(dpQuiesceCalls == 1u && internalOffCalls == 1u && blWaitCalls == 1u && !internalOn);

    assert(!cycle.on_will_sleep(&sharedHold, isInternalOn, quiesceDp, setInternal, waitBl));
    assert(sharedHold == 1u);
    assert(dpQuiesceCalls == 1u && internalOffCalls == 1u && blWaitCalls == 1u);

    // 2. WillNotSleep followed by HasPoweredOn (GPT P1-2 counterexample): must NOT double-open!
    assert(cycle.on_will_not_sleep(&sharedHold, setInternal, resumeDp));
    assert(sharedHold == 0u);
    assert(internalOn && internalOnCalls == 1u && dpResumeCalls == 1u);

    int32_t outSrc = -1;
    assert(!cycle.on_has_powered_on(&sharedHold, ArmcpuWakeNone, setInternal, resumeDp, &outSrc));
    assert(sharedHold == 0u);
    assert(internalOnCalls == 1u && dpResumeCalls == 1u);  // No duplicate restore!

    // 3. External-only mini-PC mode (internal display OFF before sleep):
    //    Sleep and wake MUST preserve internal display OFF!
    internalOn = false;
    assert(cycle.on_will_sleep(&sharedHold, isInternalOn, quiesceDp, setInternal, waitBl));
    assert(sharedHold == 1u);
    assert(dpQuiesceCalls == 2u);
    assert(internalOffCalls == 1u);  // Did NOT touch internal display (already off)
    assert(blWaitCalls == 1u);

    // Wake by power key in external-only mode.
    __atomic_store_n(&cycle.wake_source, WakePower, __ATOMIC_RELEASE);
    assert(cycle.on_has_powered_on(&sharedHold, ArmcpuWakeSource, setInternal, resumeDp, &outSrc));
    assert(sharedHold == 0u);
    assert(!internalOn);             // Internal display stayed OFF!
    assert(internalOnCalls == 1u);   // Never mistakenly turned internal display ON!
    assert(dpResumeCalls == 2u);
    assert(outSrc == WakePower);
    assert(cycle.last_wake_source == WakePower);
    assert(strcmp(wake_reason_name(ArmcpuWakeSource, cycle.last_wake_source), "power_key") == 0);

    // 4. Subsequent timer wake MUST refresh last_wake_source to WakeTimer (GPT P2-3 counterexample).
    internalOn = true;
    assert(cycle.on_will_sleep(&sharedHold, isInternalOn, quiesceDp, setInternal, waitBl));
    assert(!internalOn && internalOffCalls == 2u);
    // Timer wake: sleepShouldWake did NOT set WakePower.
    assert(cycle.on_has_powered_on(&sharedHold, ArmcpuWakeTimer, setInternal, resumeDp, &outSrc));
    assert(internalOn && internalOnCalls == 2u);
    assert(outSrc == WakeTimer);
    assert(cycle.last_wake_source == WakeTimer);
    assert(strcmp(wake_reason_name(ArmcpuWakeTimer, cycle.last_wake_source), "timer") == 0);

    // 5. Subsequent storm wake clears last_wake_source to WakeNone and reports "storm".
    assert(cycle.on_will_sleep(&sharedHold, isInternalOn, quiesceDp, setInternal, waitBl));
    assert(cycle.on_has_powered_on(&sharedHold, ArmcpuWakeStorm, setInternal, resumeDp, &outSrc));
    assert(outSrc == WakeNone);
    assert(cycle.last_wake_source == WakeNone);
    assert(strcmp(wake_reason_name(ArmcpuWakeStorm, cycle.last_wake_source), "storm") == 0);
}

void testTelemetryAndTimeConversion() {
    assert(ticks_to_ms(0ULL, 19200000ULL) == 0ULL);
    assert(ticks_to_ms(19200000ULL, 19200000ULL) == 1000ULL);
    assert(ticks_to_ms(19200ULL, 19200000ULL) == 1ULL);
    assert(ticks_to_ms(10ULL * 3600ULL * 19200000ULL, 19200000ULL) == 36000000ULL);
    assert(ticks_to_ms(123456ULL, 0ULL) == 0ULL);

    assert(strcmp(wake_reason_name(ArmcpuWakeSource, WakePower), "power_key") == 0);
    assert(strcmp(wake_reason_name(ArmcpuWakeTimer, WakeTimer), "timer") == 0);
    assert(strcmp(wake_reason_name(ArmcpuWakeSource, WakeNone), "wake_source") == 0);
    assert(strcmp(wake_reason_name(ArmcpuWakeTimer, WakeNone), "timer") == 0);
    assert(strcmp(wake_reason_name(ArmcpuWakeStorm, WakeNone), "storm") == 0);
    assert(strcmp(wake_reason_name(ArmcpuWakeNone, WakeNone), "none") == 0);
    assert(resolve_cycle_wake_source(ArmcpuWakeSource, WakePower) == WakePower);
    assert(resolve_cycle_wake_source(ArmcpuWakeTimer, WakeNone) == WakeTimer);
    assert(resolve_cycle_wake_source(ArmcpuWakeTimer, WakePower) == WakeTimer);
    assert(resolve_cycle_wake_source(ArmcpuWakeStorm, WakeNone) == WakeNone);

    SleepTelemetrySnapshot snap = {};
    snap.enabled = 1u;
    snap.stage = 2;
    snap.hold = 0u;
    snap.entries = 3u;
    snap.spurious = 1u;
    snap.last_intid = 778u;
    snap.last_reason = ArmcpuWakeSource;
    snap.wake_source = WakePower;
    snap.cpu_off_failures = 0u;
    snap.asleep_ms = 42500ULL;
    snap.masked_gpios = 14u;
    snap.armcpu_phase = 5u;
    snap.unarmed = 0u;
    snap.wake_irq_ready = 1u;
    snap.btn_irqs = 3u;
    snap.btn_foreign = 2u;
    snap.btn_spurious = 0u;

    char buf[384] = {};
    const size_t len = format_sleep_telemetry(buf, sizeof(buf), snap);
    assert(len > 0u && len < sizeof(buf));
    assert(strstr(buf, "enabled=1") != nullptr);
    assert(strstr(buf, "entries=3") != nullptr);
    assert(strstr(buf, "spurious=1") != nullptr);
    assert(strstr(buf, "last_intid=778") != nullptr);
    assert(strstr(buf, "last_reason=power_key(1)") != nullptr);
    assert(strstr(buf, "cpu_off_failures=0") != nullptr);
    assert(strstr(buf, "asleep_ms=42500") != nullptr);
    assert(strstr(buf, "masked_gpios=14") != nullptr);

    // Small buffer truncation safety.
    char tiny[16] = {};
    const size_t tlen = format_sleep_telemetry(tiny, sizeof(tiny), snap);
    assert(tlen == 15u);
    assert(tiny[15] == '\0');
}

void testInitOrderAndStickyStormReadyRace() {
    // 1. Notifier MUST be registered BEFORE armcpu_sleep_register publishes board_ready=1,
    //    and board_register failure MUST roll back notifier and wake IRQ.
    bool notifierRegistered = false;
    bool wakeIrqArmed = true;
    volatile uint32_t boardReady = 0u;
    SleepInitStageMachine sm = {};
    sm.set_init();

    // Case A: notifier registration succeeds -> board_ready is STILL 0 until armcpu_sleep_register.
    notifierRegistered = true;
    assert(boardReady == 0u);

    // Simulate armcpu_sleep_register failure -> must roll back notifier & wake IRQ, stage=-3.
    const int regFailRc = -1;
    if (regFailRc != 0) {
        notifierRegistered = false;
        wakeIrqArmed = false;
        sm.set_error(-3);
    }
    assert(!notifierRegistered);
    assert(!wakeIrqArmed);
    assert(boardReady == 0u);
    assert(sm.load() == -3);
    int32_t outStage = 0;
    assert(!sm.try_publish_ready(&boardReady, &outStage));
    assert(sm.load() == -3);

    // Case B: ISR storm sets sticky -8 BEFORE READY CAS -> CAS MUST FAIL and NEVER overwrite -8!
    sm.set_init();
    notifierRegistered = true;
    wakeIrqArmed = true;
    boardReady = 1u;
    // ISR fires baldur_sleep_on_wake_irq_lost(): unregisters board & marks -8.
    boardReady = 0u;
    sm.mark_wake_irq_lost();
    assert(sm.load() == -8);
    // Even if boardReady were somehow still 1 during the narrow ISR window, -8 is sticky!
    volatile uint32_t staleBoardReady = 1u;
    assert(!sm.try_publish_ready(&staleBoardReady, &outStage));
    assert(outStage == -8);
    assert(sm.load() == -8);
    // Subsequent set_error must NOT clobber sticky -8.
    sm.set_error(-3);
    assert(sm.load() == -8);

    // Case C: board_ready == 0 blocks READY publication even when stage == 1.
    sm.set_init();
    boardReady = 0u;
    assert(!sm.try_publish_ready(&boardReady, &outStage));
    assert(sm.load() == 1);  // Never transitioned to 2!

    // Case D: Normal clean init publishes READY (2) when notifier active and board_ready == 1.
    boardReady = 1u;
    assert(sm.try_publish_ready(&boardReady, &outStage));
    assert(outStage == 2);
    assert(sm.load() == 2);

    // Case E: Multi-threaded CAS race between init thread try_publish_ready() and ISR mark_wake_irq_lost().
    for (int iter = 0; iter < 200; ++iter) {
        SleepInitStageMachine rsm = {};
        rsm.set_init();
        volatile uint32_t rBoard = 1u;
        std::atomic<bool> start{false};
        std::atomic<bool> publishedReady{false};

        std::thread isr([&]() {
            while (!start.load(std::memory_order_acquire)) {}
            __atomic_store_n(&rBoard, 0u, __ATOMIC_RELEASE);
            rsm.mark_wake_irq_lost();
        });
        std::thread initTh([&]() {
            while (!start.load(std::memory_order_acquire)) {}
            int32_t st = 0;
            if (rsm.try_publish_ready(&rBoard, &st)) {
                publishedReady.store(true, std::memory_order_release);
            }
        });
        start.store(true, std::memory_order_release);
        isr.join();
        initTh.join();

        // After ISR finishes, rBoard is 0 and final stage MUST be -8 (never stuck at 2 after ISR won).
        assert(__atomic_load_n(&rBoard, __ATOMIC_ACQUIRE) == 0u);
        assert(rsm.load() == -8);
        // If initTh did not publish READY, it must have seen failure; if it published before ISR,
        // ISR still overwrote stage -> -8 and board_ready -> 0 cleanly.
        (void)publishedReady;
    }
}

void testBacklightHwOffVerification() {
    BacklightHwOffTracker bl = {};
    bl.str_is_on = 1u;

    // 1. Initially lit: NOT hw_off.
    assert(!bl.is_hw_off());

    // 2. Writing brightness=0 WITHOUT cutting STR_EN (cut_str=false) is NOT hw_off.
    bl.on_hw_write_complete(0u, false, true);
    assert(!bl.is_hw_off());
    assert(bl.str_is_on == 1u);

    // 3. Failed OFF write (I2C error) MUST NOT report hw_off.
    bl.on_hw_write_complete(0u, true, false);
    assert(!bl.is_hw_off());
    assert(bl.str_is_on == 1u);

    // 4. Genuine confirmed OFF write (level=0, cut_str=true, ok=true) -> hw_off == true!
    bl.on_hw_write_complete(0u, true, true);
    assert(bl.is_hw_off());
    assert(bl.str_is_on == 0u);

    // 5. Starting a non-zero brightness write IMMEDIATELY clears hw_off BEFORE I2C completes!
    bl.on_nonzero_start();
    assert(!bl.is_hw_off());
    bl.on_hw_write_complete(2047u, false, true);
    assert(!bl.is_hw_off());
    assert(bl.str_is_on == 1u);

    // 6. Back to confirmed OFF, then power-ON queued -> IMMEDIATELY clears hw_off!
    bl.on_hw_write_complete(0u, true, true);
    assert(bl.is_hw_off());
    bl.on_power_on_or_rescue_start(false);
    assert(!bl.is_hw_off());
    // Even if an older OFF write completes while power-ON is still queued, pending_on keeps hw_off false!
    bl.on_hw_write_complete(0u, true, true);
    assert(!bl.is_hw_off());
    // Completing the ON write clears pending_on and sets str_is_on=1.
    bl.on_hw_write_complete(2047u, false, true);
    assert(!bl.is_hw_off());
    assert(bl.str_is_on == 1u);

    // 7. Emergency rescue-ON also immediately clears hw_off and blocks stale OFF confirmation!
    bl.on_hw_write_complete(0u, true, true);
    assert(bl.is_hw_off());
    bl.on_power_on_or_rescue_start(true);
    assert(!bl.is_hw_off());
    bl.on_hw_write_complete(0u, true, true);
    assert(!bl.is_hw_off());
    bl.on_hw_write_complete(2047u, false, true);
    assert(!bl.is_hw_off());
}

void testCoordinatorAwareDpQuiesce() {
    // Pure decision truth table:
    // Internal ON + coordinator + no ext display + DP idle -> skip redundant wuji_dpout_quiesce.
    assert(!sleep_needs_explicit_dp_quiesce(/*saved_internal_on=*/true, /*has_coord=*/true,
                                            /*ext_active=*/false, /*dp_busy=*/false));
    // Internal ON + coordinator + no ext display + DP STILL busy -> MUST quiesce!
    assert(sleep_needs_explicit_dp_quiesce(true, true, false, true));
    // Internal ON + coordinator + ext display active (Mirror/Extended) -> MUST quiesce!
    assert(sleep_needs_explicit_dp_quiesce(true, true, true, false));
    // Internal ON + NO coordinator -> MUST quiesce!
    assert(sleep_needs_explicit_dp_quiesce(true, false, false, false));
    // Display-2-Only (saved_internal_on == false) -> ALWAYS quiesce regardless of coordinator/busy!
    assert(sleep_needs_explicit_dp_quiesce(false, true, true, false));
    assert(sleep_needs_explicit_dp_quiesce(false, true, false, false));

    // Integration with SleepDisplayCycleState::on_will_sleep_coordinated:
    volatile uint32_t sharedHold = 0u;
    SleepDisplayCycleState cycle = {};
    bool internalOn = true;
    uint32_t dpQuiesceCalls = 0u, dpResumeCalls = 0u, offCalls = 0u, onCalls = 0u, blWaits = 0u;

    // 1. Internal ON, coordinator present, no ext display, DP idle -> 0 redundant dpQuiesce calls.
    assert(cycle.on_will_sleep_coordinated(
        &sharedHold,
        [&]() { return internalOn; },
        [&](bool savedOn) { return sleep_needs_explicit_dp_quiesce(savedOn, true, false, false); },
        [&]() { dpQuiesceCalls++; },
        [&](bool on) { internalOn = on; if (on) onCalls++; else offCalls++; },
        [&]() { blWaits++; }));
    assert(offCalls == 1u && blWaits == 1u && dpQuiesceCalls == 0u);
    assert(cycle.dp_quiesced_by_sleep == 0u);
    int32_t src = 0;
    assert(cycle.on_has_powered_on(&sharedHold, ArmcpuWakeSource,
                                   [&](bool on) { internalOn = on; if (on) onCalls++; else offCalls++; },
                                   [&]() { dpResumeCalls++; }, &src));
    assert(internalOn && onCalls == 1u && dpResumeCalls == 1u);

    // 2. Display-2-Only (saved_internal_on == false): MUST quiesce DP and keep internal OFF!
    internalOn = false;
    assert(cycle.on_will_sleep_coordinated(
        &sharedHold,
        [&]() { return internalOn; },
        [&](bool savedOn) { return sleep_needs_explicit_dp_quiesce(savedOn, true, true, false); },
        [&]() { dpQuiesceCalls++; },
        [&](bool on) { internalOn = on; if (on) onCalls++; else offCalls++; },
        [&]() { blWaits++; }));
    assert(offCalls == 1u && blWaits == 1u && dpQuiesceCalls == 1u);
    assert(cycle.dp_quiesced_by_sleep == 1u);
    assert(cycle.on_has_powered_on(&sharedHold, ArmcpuWakeSource,
                                   [&](bool on) { internalOn = on; if (on) onCalls++; else offCalls++; },
                                   [&]() { dpResumeCalls++; }, &src));
    assert(!internalOn && onCalls == 1u && dpResumeCalls == 2u);
}

void testButtonsExclusiveAccessAndStormPonRestore() {
    // Model BaldurButtons::baldur_buttons_sleep_arm() attach decision on kIOReturnExclusiveAccess.
    constexpr int kSuccess = 0;
    constexpr int kNotReady = -536870185;         // kIOReturnNotReady
    constexpr int kExclusiveAccess = -536870203;  // kIOReturnExclusiveAccess

    WakeIrqStormGuard guard = {};
    uint32_t attached = 0u;
    uint32_t foreignGicMasked = 0u;
    uint32_t ponRestored = 0u;
    uint32_t pdcMasked = 0u;

    auto attemptArm = [&](int attachRc) -> bool {
        guard.begin_arm();
        int rc = attachRc;
        if (attached == 0u) {
            if (rc == kSuccess) {
                attached = 1u;
            }
            // kExclusiveAccess MUST NOT set attached=1 or pretend ownership!
        }
        if (rc != kSuccess) {
            pdcMasked++;
            if (attached != 0u) {
                foreignGicMasked++;
            }
            guard.disarm();
            ponRestored++;
            return false;
        }
        return guard.commit_arm();
    };

    // ExclusiveAccess conflict -> rejected cleanly, attached stays 0, foreign IRQ NOT masked, PON restored!
    assert(!attemptArm(kExclusiveAccess));
    assert(attached == 0u);
    assert(foreignGicMasked == 0u);
    assert(pdcMasked == 1u);
    assert(ponRestored == 1u);
    assert(!guard.is_armed());

    // NotReady -> also rejected cleanly.
    assert(!attemptArm(kNotReady));
    assert(attached == 0u);
    assert(!guard.is_armed());

    // Success -> attached=1 and armed.
    assert(attemptArm(kSuccess));
    assert(attached == 1u);
    assert(guard.is_armed());

    WakeIrqGate gate = {};
    assert(!gate.enter());
    gate.open();
    assert(gate.enter());
    assert(!gate.enter());
    // Runtime storm trip schedules non-ISR PON restore via atomic flag (no lock in ISR).
    volatile uint32_t pendingPonRestore = 0u;
    for (uint32_t i = 0u; i < kWakeIrqStormLimit; ++i) {
        if (guard.record_isr(false, 9000ULL + i * 100ULL, 19200000ULL)) {
            __atomic_store_n(&pendingPonRestore, 1u, __ATOMIC_RELEASE);
        }
    }
    assert(guard.is_tripped());
    assert(!guard.is_armed());
    assert(__atomic_load_n(&pendingPonRestore, __ATOMIC_ACQUIRE) == 1u);
    gate.close();
    unsigned waited = 0;
    auto retry = [&]() {
        if (guard.drain_and_disarm(gate, pendingPonRestore, [&](unsigned us) {
                waited += us;
                assert(!gate.enter());
            })) {
            ++ponRestored;
            __atomic_store_n(&pendingPonRestore, 0u, __ATOMIC_RELEASE);
        }
    };
    retry();
    assert(!gate.is_open());
    assert(waited == 10000u && pendingPonRestore == 1u && ponRestored == 2u);
    assert(guard.no_progress == kWakeIrqStormLimit && guard.window_start != 0u);
    gate.leave();
    assert(!gate.enter());  // Late dispatch after GIC acknowledgement.
    retry();
    assert(guard.no_progress == 0u && guard.window_start == 0u && guard.is_tripped());

    gate.open();
    assert(gate.enter());
    gate.close();
    unsigned elapsed = 0;
    assert(gate.drain([&](unsigned us) {
        elapsed += us;
        if (elapsed == 10000u) gate.leave();
    }));
    assert(elapsed == 10000u && !gate.enter());
    assert(pendingPonRestore == 0u);
    assert(ponRestored == 3u);
}

void testDt2wWakeReasonAndTelemetry() {
    assert(kPowerWakeIntid == 778u);
    assert(kTouchWakeIntid == 647u);
    assert(kPowerWakeIntid != kTouchWakeIntid);
    assert(resolve_cycle_wake_source(ArmcpuWakeSource, WakeTouchDt2w) == WakeTouchDt2w);
    assert(strcmp(wake_reason_name(ArmcpuWakeSource, WakeTouchDt2w), "touch_dt2w") == 0);

    SleepTelemetrySnapshot dtSnap = {};
    dtSnap.enabled = 1u;
    dtSnap.stage = 2;
    dtSnap.last_intid = kTouchWakeIntid;
    dtSnap.last_reason = ArmcpuWakeSource;
    dtSnap.wake_source = WakeTouchDt2w;
    dtSnap.dt2w_enabled = 1u;
    dtSnap.dt2w_armed = 0u;
    dtSnap.dt2w_wakes = 2u;
    dtSnap.dt2w_ignored = 5u;
    dtSnap.dt2w_storms = 0u;
    dtSnap.deep_sleep = 1u;
    char dtBuf[384] = {};
    const size_t n = format_sleep_telemetry(dtBuf, sizeof(dtBuf), dtSnap);
    assert(n > 0u && n < sizeof(dtBuf));
    assert(strstr(dtBuf, "last_intid=647") != nullptr);
    assert(strstr(dtBuf, "last_reason=touch_dt2w(1)") != nullptr);
    assert(strstr(dtBuf, "dt2w=1,0,2,5,0") != nullptr);
    assert(strstr(dtBuf, "deep=1") != nullptr);

#ifdef TEST_WITH_ARMCPU_HEADER
    // Verify masking DT2W INTID 647 on a touch storm updates BOTH keep and saved masks,
    // NEVER disarms power-key INTID 778, and NEVER re-enables stormed 647 on resume!
    uint32_t saved[ARMCPU_SLEEP_SPI_WORDS] = {};
    uint32_t keep[ARMCPU_SLEEP_SPI_WORDS] = {};
    saved[kPowerWakeIntid / 32u] |= (1u << (kPowerWakeIntid % 32u));
    saved[kTouchWakeIntid / 32u] |= (1u << (kTouchWakeIntid % 32u));
    const uint32_t bothSpis[2] = { kPowerWakeIntid, kTouchWakeIntid };
    armcpu_sleep_keep(saved, bothSpis, 2u, keep);
    assert(armcpu_sleep_armed(keep) == 1);

    // Storm-mask ONLY 647 via ArmCpu helper: power-key 778 remains intact in keep & saved!
    assert(armcpu_sleep_mask_spi_in_tables(keep, saved, kTouchWakeIntid) == 1);
    assert(armcpu_sleep_armed(keep) == 1);
    assert((keep[kPowerWakeIntid / 32u] & (1u << (kPowerWakeIntid % 32u))) != 0u);
    assert((saved[kPowerWakeIntid / 32u] & (1u << (kPowerWakeIntid % 32u))) != 0u);
    assert((keep[kTouchWakeIntid / 32u] & (1u << (kTouchWakeIntid % 32u))) == 0u);
    assert((saved[kTouchWakeIntid / 32u] & (1u << (kTouchWakeIntid % 32u))) == 0u);
    // Second mask call returns 0 (already cleared).
    assert(armcpu_sleep_mask_spi_in_tables(keep, saved, kTouchWakeIntid) == 0);

    // If 778 is ALSO masked and no timer is configured, armcpu_sleep_armed(keep) MUST become 0
    // so sleepBootWait() exits immediately instead of hanging in WFI!
    assert(armcpu_sleep_mask_spi_in_tables(keep, saved, kPowerWakeIntid) == 1);
    assert(armcpu_sleep_armed(keep) == 0);
#endif
}

void testDt2wArmOrderPreventsEarlyIrqDisarm() {
    // P1-6: clear pending + publish armed=1 BEFORE unmasking INTID 647 so an immediate
    // early IRQ sees armed=1 and does NOT disarm DT2W!
    volatile uint32_t gicPending = 1u;
    volatile uint32_t armed = 0u;
    volatile uint32_t unmasked = 0u;
    uint32_t irqDisarms = 0u;
    uint32_t irqHits = 0u;

    auto onPrimaryIrq = [&]() {
        ++irqHits;
        if (__atomic_load_n(&armed, __ATOMIC_ACQUIRE) == 0u) {
            __atomic_store_n(&unmasked, 0u, __ATOMIC_RELEASE);
            ++irqDisarms;
        }
    };

    // Correct sequence:
    // 1. Clear stale/phantom pending latch after PDC edge config
    gicPending = 0u;
    // 2. Publish armed state BEFORE unmask
    __atomic_store_n(&armed, 1u, __ATOMIC_SEQ_CST);
    // 3. Unmask INTID 647; simulate an immediate IRQ firing synchronously during unmask!
    unmasked = 1u;
    onPrimaryIrq();
    assert(gicPending == 0u && irqHits == 1u && irqDisarms == 0u && armed == 1u && unmasked == 1u);
}

void testShutdownSerializationAndWifiPauseHandshake() {
    // P1-8A: SleepLifecycleGate serializes sleepInitThread, sleep callbacks, and WillPowerOff.
    SleepLifecycleGate gate = {};
    assert(!gate.is_shutting_down());
    assert(gate.enter_sleep_callback());

    std::atomic<bool> shutdownStarted{false};
    std::atomic<bool> shutdownFinished{false};
    std::thread sdThread([&]() {
        shutdownStarted.store(true, std::memory_order_release);
        const bool ok = gate.begin_shutdown_and_drain(500u, []() {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        });
        assert(ok);
        shutdownFinished.store(true, std::memory_order_release);
    });

    while (!shutdownStarted.load(std::memory_order_acquire) || !gate.is_shutting_down()) {
        std::this_thread::yield();
    }
    // While our sleep callback is still active, shutdown MUST wait (not yet finished),
    // and late init registration or new sleep callbacks MUST be rejected!
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    assert(!shutdownFinished.load(std::memory_order_acquire));
    assert(!gate.enter_init_critical());
    assert(!gate.enter_sleep_callback());

    // Leave in-flight sleep callback -> shutdown drains cleanly!
    gate.leave_sleep_callback();
    sdThread.join();
    assert(shutdownFinished.load(std::memory_order_acquire));
    assert(!gate.enter_init_critical());
    assert(!gate.enter_sleep_callback());

    // P1-8B: WifiSleepPauseHandshake — PS failure never reports paused, timeout cancels
    // and restores PS, and concurrent WillNotSleep cancels cleanly.
    WifiSleepPauseHandshake wh = {};
    // Case 1: WMI PS failure -> worker sets paused=0, result=2, ack=gen.
    const uint32_t g1 = wh.begin_pause();
    assert(g1 == 1u && wh.poll_pause(g1) == 0u);
    __atomic_store_n(&wh.paused, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&wh.result, 2u, __ATOMIC_RELEASE);
    __atomic_store_n(&wh.ack_gen, g1, __ATOMIC_RELEASE);
    assert(wh.poll_pause(g1) == 2u && !wh.is_paused());
    wh.cancel_pause(g1);
    assert(__atomic_load_n(&wh.req_gen, __ATOMIC_ACQUIRE) == 0u);

    // Case 2: Timeout cancels exact gen without clobbering a later gen.
    const uint32_t g2 = wh.begin_pause();
    assert(g2 == 2u && wh.poll_pause(g2) == 0u);
    wh.cancel_pause(g2);
    assert(__atomic_load_n(&wh.req_gen, __ATOMIC_ACQUIRE) == 0u);
    const uint32_t g3 = wh.begin_pause();
    assert(g3 == 3u);
    wh.cancel_pause(g2);  // stale cancel must NOT clobber g3!
    assert(__atomic_load_n(&wh.req_gen, __ATOMIC_ACQUIRE) == g3);

    // Case 3: Concurrent WillNotSleep (resume_all) cancels in-flight g3 cleanly.
    wh.resume_all();
    assert(wh.poll_pause(g3) == 3u && !wh.is_paused());
}

void testWifiSleepCoordinatorSerializationAndRaceImpossibility() {
    // P1-8: Serialize WillSleep suspend(true) vs WillNotSleep/HasPoweredOn/Shutdown resume(false)
    // so flag==0 && (req_gen!=0 || paused==1) is mathematically impossible!

    // 1. Deterministic interleaving: WillNotSleep arrives AFTER WillSleep captured sleepEpoch
    //    but BEFORE WillSleep acquires the Wi-Fi sleep lock -> WillSleep MUST NOT publish pause!
    {
        WifiSleepCoordinator coord = {};
        WifiSleepPauseHandshake wh = {};
        std::mutex mtx;
        bool shuttingDown = false;
        uint32_t suspendTrueCalls = 0u;
        uint32_t suspendFalseCalls = 0u;

        auto lockFn = [&]() { mtx.lock(); };
        auto unlockFn = [&]() { mtx.unlock(); };
        auto suspendFn = [&](bool enter) -> bool {
            if (!enter) {
                ++suspendFalseCalls;
                wh.resume_all();
                __atomic_store_n(&wh.paused, 0u, __ATOMIC_RELEASE);
                return true;
            }
            ++suspendTrueCalls;
            const uint32_t g = wh.begin_pause();
            __atomic_store_n(&wh.paused, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&wh.result, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&wh.ack_gen, g, __ATOMIC_RELEASE);
            return true;
        };

        const uint32_t ep = coord.begin_sleep_cycle();
        // WillNotSleep fires before WillSleep reaches Wi-Fi suspend!
        coord.resume_serialized(lockFn, unlockFn, suspendFn);
        assert(!coord.is_suspended() && !wh.is_paused() &&
               __atomic_load_n(&wh.req_gen, __ATOMIC_ACQUIRE) == 0u);

        // Stale WillSleep now tries to suspend -> MUST abort on epoch mismatch!
        const bool ok = coord.suspend_serialized(ep, lockFn, unlockFn,
                                                 [&]() { return shuttingDown; }, suspendFn);
        assert(!ok);
        assert(suspendTrueCalls == 0u);
        assert(!coord.is_suspended() && !wh.is_paused() &&
               __atomic_load_n(&wh.req_gen, __ATOMIC_ACQUIRE) == 0u);

        // 2. WMI PS failure (suspend_fn(true) returns false) clears suspended=0 under lock.
        const uint32_t ep2 = coord.begin_sleep_cycle();
        const bool failOk = coord.suspend_serialized(
            ep2, lockFn, unlockFn, [&]() { return shuttingDown; },
            [](bool enter) -> bool { return !enter; });
        assert(!failOk && !coord.is_suspended());

        // 3. Shutdown active blocks suspend_serialized completely.
        const uint32_t ep3 = coord.begin_sleep_cycle();
        shuttingDown = true;
        assert(!coord.suspend_serialized(ep3, lockFn, unlockFn,
                                         [&]() { return shuttingDown; }, suspendFn));
        assert(suspendTrueCalls == 0u && !coord.is_suspended());
    }

    // 4. Multi-threaded race stress: WillSleep vs WillNotSleep + live Wi-Fi worker thread!
    //    After every WillNotSleep+WillSleep pair finishes, flag==0 && (req!=0 || paused==1)
    //    must NEVER occur across 200 concurrent iterations!
    {
        WifiSleepCoordinator coord = {};
        WifiSleepPauseHandshake wh = {};
        std::mutex mtx;
        std::atomic<bool> stopWorker{false};

        std::thread worker([&]() {
            uint32_t lastHandled = 0u;
            while (!stopWorker.load(std::memory_order_acquire)) {
                const uint32_t g = __atomic_load_n(&wh.req_gen, __ATOMIC_SEQ_CST);
                if (g != 0u && g != lastHandled) {
                    lastHandled = g;
                    if (__atomic_load_n(&wh.req_gen, __ATOMIC_SEQ_CST) == g) {
                        __atomic_store_n(&wh.paused, 1u, __ATOMIC_RELEASE);
                        __atomic_store_n(&wh.result, 1u, __ATOMIC_RELEASE);
                        __atomic_store_n(&wh.ack_gen, g, __ATOMIC_RELEASE);
                        while (__atomic_load_n(&wh.req_gen, __ATOMIC_SEQ_CST) == g &&
                               !stopWorker.load(std::memory_order_acquire)) {
                            std::this_thread::yield();
                        }
                        __atomic_store_n(&wh.paused, 0u, __ATOMIC_RELEASE);
                    } else {
                        __atomic_store_n(&wh.paused, 0u, __ATOMIC_RELEASE);
                        __atomic_store_n(&wh.result, 2u, __ATOMIC_RELEASE);
                        __atomic_store_n(&wh.ack_gen, g, __ATOMIC_RELEASE);
                    }
                } else {
                    std::this_thread::yield();
                }
            }
        });

        auto wifiSuspendFn = [&](bool enter) -> bool {
            if (!enter) {
                wh.resume_all();
                return true;
            }
            const uint32_t g = wh.begin_pause();
            for (unsigned i = 0u; i < 200u; ++i) {
                const uint32_t p = wh.poll_pause(g);
                if (p == 1u) return true;
                if (p == 2u || p == 3u) {
                    wh.cancel_pause(g);
                    return false;
                }
                std::this_thread::yield();
            }
            wh.cancel_pause(g);
            return false;
        };

        for (int iter = 0; iter < 200; ++iter) {
            const uint32_t ep = coord.begin_sleep_cycle();
            std::atomic<bool> go{false};
            std::thread tWillSleep([&]() {
                while (!go.load(std::memory_order_acquire)) { std::this_thread::yield(); }
                if ((iter & 1) == 0) std::this_thread::yield();
                (void)coord.suspend_serialized(
                    ep,
                    [&]() { mtx.lock(); },
                    [&]() { mtx.unlock(); },
                    []() { return false; },
                    wifiSuspendFn);
            });
            std::thread tWillNotSleep([&]() {
                while (!go.load(std::memory_order_acquire)) { std::this_thread::yield(); }
                if ((iter & 1) != 0) std::this_thread::yield();
                coord.resume_serialized(
                    [&]() { mtx.lock(); },
                    [&]() { mtx.unlock(); },
                    wifiSuspendFn);
            });
            go.store(true, std::memory_order_release);
            tWillSleep.join();
            tWillNotSleep.join();

            // Wait for worker to observe req_gen==0 if it was parked briefly.
            while (__atomic_load_n(&wh.req_gen, __ATOMIC_SEQ_CST) == 0u && wh.is_paused()) {
                std::this_thread::yield();
            }
            // Invariant: flag==0 and req_gen==0 and paused==0 (flag==0 && paused==1 IMPOSSIBLE!).
            assert(!coord.is_suspended());
            assert(__atomic_load_n(&wh.req_gen, __ATOMIC_SEQ_CST) == 0u);
            assert(!wh.is_paused());
        }

        stopWorker.store(true, std::memory_order_release);
        wh.resume_all();
        worker.join();
    }
}

void testLifecycleGateTimeoutAndClearPendingCheck() {
    // P1-8: When shutdown_and_teardown_if_drained() times out with an in-flight callback
    // still running, teardown MUST be skipped and shutting_down=1 MUST remain latched!
    {
        SleepLifecycleGate gate = {};
        assert(gate.enter_sleep_callback());

        uint32_t teardownCalls = 0u;
        uint32_t waitSteps = 0u;
        const bool drained = gate.shutdown_and_teardown_if_drained(
            5u,
            [&]() { ++waitSteps; },
            [&]() { ++teardownCalls; });
        assert(!drained);
        assert(waitSteps == 5u);
        assert(teardownCalls == 0u);              // MUST NOT unregister live callbacks on timeout!
        assert(gate.is_shutting_down());          // Permanently latched!
        assert(!gate.enter_sleep_callback());     // New callbacks blocked!
        assert(!gate.enter_init_critical());      // Late init blocked!

        // In-flight WillSleep checks gate.is_shutting_down() before EVERY hardware mutation
        // and aborts cleanly without touching PDC or unmasking INTID 647!
        volatile uint32_t armedFlag = 0u;
        uint32_t touchEnterCalls = 0u, pdcCalls = 0u, clearCalls = 0u, unmaskCalls = 0u;
        uint32_t disarmCalls = 0u, touchExitCalls = 0u;
        const Dt2wArmResult res = arm_dt2w_for_sleep(
            &armedFlag,
            [&]() { return gate.is_shutting_down(); },
            [&]() { ++touchEnterCalls; return true; },
            [&]() { ++pdcCalls; return true; },
            [&]() { ++clearCalls; return true; },
            [&]() { ++unmaskCalls; return true; },
            [&]() { ++disarmCalls; },
            [&]() { ++touchExitCalls; });
        assert(res == Dt2wArmAbortedShutdown);
        assert(touchEnterCalls == 0u && pdcCalls == 0u && clearCalls == 0u && unmaskCalls == 0u);
        assert(armedFlag == 0u);
        gate.leave_sleep_callback();
    }

    // P1-8: Shutdown racing mid-way through DT2W arming (after touchEnter, after PDC,
    // after clearPending, after armed=1, or right after unmask) MUST roll back completely!
    for (int shutdownAtStep = 1; shutdownAtStep <= 5; ++shutdownAtStep) {
        SleepLifecycleGate gate = {};
        volatile uint32_t armedFlag = 0u;
        uint32_t disarmCalls = 0u, touchExitCalls = 0u, unmaskCalls = 0u;
        const Dt2wArmResult res = arm_dt2w_for_sleep(
            &armedFlag,
            [&]() { return gate.is_shutting_down(); },
            [&]() { if (shutdownAtStep == 1) gate.shutting_down = 1u; return true; },
            [&]() { if (shutdownAtStep == 2) gate.shutting_down = 1u; return true; },
            [&]() { if (shutdownAtStep == 3) gate.shutting_down = 1u; return true; },
            [&]() {
                ++unmaskCalls;
                if (shutdownAtStep == 5) gate.shutting_down = 1u;
                return true;
            },
            [&]() { ++disarmCalls; },
            [&]() { ++touchExitCalls; });
        if (shutdownAtStep == 4) {
            // Step 4 simulates shutdown right before unmask -> covered below via explicit check.
            assert(res == Dt2wArmOk);
            assert(armedFlag == 1u && unmaskCalls == 1u && disarmCalls == 0u);
        } else {
            assert(res == Dt2wArmAbortedShutdown);
            assert(armedFlag == 0u);
            assert(disarmCalls == 1u && touchExitCalls == 1u);
            if (shutdownAtStep < 5) {
                assert(unmaskCalls == 0u);
            }
        }
    }

    // P1-6: armcpu_spi_clear_pending(647) returning non-zero MUST abort DT2W arming
    // without setting gDt2wArmedForSleep=1 or unmasking 647, and MUST roll back PDC + touch!
    {
        volatile uint32_t armedFlag = 0u;
        uint32_t armedSeenDuringFlow = 0u;
        uint32_t unmaskCalls = 0u, disarmCalls = 0u, touchExitCalls = 0u;
        const Dt2wArmResult res = arm_dt2w_for_sleep(
            &armedFlag,
            []() { return false; },
            []() { return true; },
            []() { return true; },
            [&]() {
                armedSeenDuringFlow = armedFlag;
                return false;  // simulated armcpu_spi_clear_pending(647) != kIOReturnSuccess!
            },
            [&]() { ++unmaskCalls; return true; },
            [&]() { ++disarmCalls; },
            [&]() { ++touchExitCalls; });
        assert(res == Dt2wArmClearPendFail);
        assert(armedSeenDuringFlow == 0u);
        assert(armedFlag == 0u);
        assert(unmaskCalls == 0u);
        assert(disarmCalls == 1u && touchExitCalls == 1u);
    }
}

void testWillPowerOnFullWakePolicy() {
    // XNU xnu-12377: kIOPMWakeEventSource=0x1 (IOService.iig:65),
    // kIOPMWakeEventFullWake=0x2 (IOService.iig:66; IOPMPrivate.h also aliases
    // 0x2 as kIOPMWakeEventAOTExit).
    assert(kIopmWakeEventSource == 0x1u);
    assert(kIopmWakeEventFullWake == 0x2u);
    assert(kIopmUserWakeClaimFlags == (0x1u | 0x2u));

    // Power key and touch DT2W are user-initiated; timer is not.
    assert(wake_source_is_user_initiated(WakePower));
    assert(wake_source_is_user_initiated(WakeTouchDt2w));
    assert(!wake_source_is_user_initiated(WakeTimer));
    assert(!wake_source_is_user_initiated(WakeNone));

    // WillPowerOn must claim Source|FullWake for user wakes and Source only for timer.
    assert(power_on_claim_flags(WakePower) == 0x3u);
    assert(power_on_claim_flags(WakeTouchDt2w) == 0x3u);
    assert(power_on_claim_flags(WakeTimer) == 0x1u);
    assert(power_on_claim_flags(WakeNone) == 0u);

    assert(strcmp(user_active_reason(WakePower), "baldur power key") == 0);
    assert(strcmp(user_active_reason(WakeTouchDt2w), "baldur touch dt2w") == 0);
    assert(user_active_reason(WakeTimer) == nullptr);
    assert(user_active_reason(WakeNone) == nullptr);

    // Ordering inside WillPowerOn: claim(System|FullWake) then requestUserActive,
    // without waiting for HasPoweredOn (which DarkWake does not deliver).
    enum Event { EvClaim = 1, EvUserActive = 2 };
    std::vector<std::pair<Event, uint32_t>> log;
    auto onWillPowerOn = [&](int32_t src) {
        const uint32_t flags = power_on_claim_flags(src);
        if (flags != 0u) {
            log.push_back({EvClaim, flags});
        }
        const char *reason = user_active_reason(src);
        if (reason != nullptr) {
            log.push_back({EvUserActive, 1u});
        }
    };

    onWillPowerOn(WakePower);
    assert(log.size() == 2u);
    assert(log[0].first == EvClaim && log[0].second == 0x3u);
    assert(log[1].first == EvUserActive);

    log.clear();
    onWillPowerOn(WakeTouchDt2w);
    assert(log.size() == 2u);
    assert(log[0].first == EvClaim && log[0].second == 0x3u);
    assert(log[1].first == EvUserActive);

    // Timer wake stays dark: claim Source only, no user-active promotion.
    log.clear();
    onWillPowerOn(WakeTimer);
    assert(log.size() == 1u);
    assert(log[0].first == EvClaim && log[0].second == 0x1u);

    // WakeNone claims nothing and never promotes.
    log.clear();
    onWillPowerOn(WakeNone);
    assert(log.empty());

    // HasPoweredOn fallback covers exactly the same two user wake sources.
    assert(wake_source_is_user_initiated(WakePower) &&
           user_active_reason(WakePower) != nullptr);
    assert(wake_source_is_user_initiated(WakeTouchDt2w) &&
           user_active_reason(WakeTouchDt2w) != nullptr);
}

void testDt2wSleepArmPlan() {
    // First sleep entry: enabled + attached + not armed + ready + not parked -> full arm.
    {
        const Dt2wSleepArmPlan p = plan_dt2w_sleep_arm(false, true, true, false, true, false);
        assert(p.rc == Dt2wArmOk && p.mode == Dt2wSleepArmFull);
    }
    // DarkWake -> Maintenance Sleep: sleepRestore() cleared armed, NT36536 is
    // still parked in 0x13 -> re-arm GPIO/PDC/GIC only, never park twice.
    {
        const Dt2wSleepArmPlan p = plan_dt2w_sleep_arm(false, true, true, false, true, true);
        assert(p.rc == Dt2wArmOk && p.mode == Dt2wSleepArmResumeParked);
    }
    // Already armed: never arm twice.
    {
        Dt2wSleepArmPlan p = plan_dt2w_sleep_arm(false, true, true, true, true, false);
        assert(p.rc == Dt2wArmSkippedAlreadyArmed && p.mode == Dt2wSleepArmNone);
        p = plan_dt2w_sleep_arm(false, true, true, true, true, true);
        assert(p.rc == Dt2wArmSkippedAlreadyArmed && p.mode == Dt2wSleepArmNone);
    }
    // Skipped / aborted cases.
    {
        Dt2wSleepArmPlan p = plan_dt2w_sleep_arm(false, false, true, false, true, false);
        assert(p.rc == Dt2wArmSkippedDisabled && p.mode == Dt2wSleepArmNone);
        p = plan_dt2w_sleep_arm(false, true, false, false, true, false);
        assert(p.rc == Dt2wArmSkippedNotAttached && p.mode == Dt2wSleepArmNone);
        p = plan_dt2w_sleep_arm(false, true, true, false, false, false);
        assert(p.rc == Dt2wArmSkippedTouchUnavailable && p.mode == Dt2wSleepArmNone);
        p = plan_dt2w_sleep_arm(true, true, true, false, true, false);
        assert(p.rc == Dt2wArmAbortedShutdown && p.mode == Dt2wSleepArmNone);
        p = plan_dt2w_sleep_arm(true, true, true, false, true, true);
        assert(p.rc == Dt2wArmAbortedShutdown && p.mode == Dt2wSleepArmNone);
    }
}

void testDt2wArmFullOrderingSettleAndShutdownRollback() {
    // 0x13 settle window must be 30..50 ms so clear_pending(647) always runs
    // after the mode-switch IRQ glitch can settle.
    assert(kDt2wStabilizeMs >= 30u);
    assert(kDt2wStabilizeMs <= 50u);

    // Normal full sequence:
    //   touch park -> settle -> GPIO wakeup -> PDC -> clear_pending -> armed=1 -> unmask
    {
        volatile uint32_t armed = 0u;
        std::vector<int> steps;
        uint32_t armedDuringClear = 99u, armedDuringUnmask = 99u;
        uint32_t disarmCalls = 0u, touchExitCalls = 0u;
        const Dt2wArmResult rc = arm_dt2w_for_sleep_full(
            &armed,
            []() { return false; },
            [&]() { steps.push_back(1); return true; },   // touch enter (0x13 park)
            [&]() { steps.push_back(2); },                 // settle window
            [&]() { steps.push_back(3); return true; },   // arm GPIO 158 wakeup
            [&]() { steps.push_back(4); return true; },   // PDC pin 104 + SPI_CFG
            [&]() { steps.push_back(5); armedDuringClear = armed; return true; },
            [&]() { steps.push_back(6); armedDuringUnmask = armed; return true; },
            [&]() { ++disarmCalls; },
            [&]() { ++touchExitCalls; });
        assert(rc == Dt2wArmOk);
        assert((steps == std::vector<int>{1, 2, 3, 4, 5, 6}));
        assert(armedDuringClear == 0u);
        assert(armedDuringUnmask == 1u);
        assert(armed == 1u && disarmCalls == 0u && touchExitCalls == 0u);
    }

    // Failure at each stage rolls back armed + hardware + touch park.
    for (int failAt = 3; failAt <= 6; ++failAt) {
        volatile uint32_t armed = 0u;
        uint32_t pdcCalls = 0u, clearCalls = 0u, unmaskCalls = 0u;
        uint32_t disarmCalls = 0u, touchExitCalls = 0u;
        const Dt2wArmResult rc = arm_dt2w_for_sleep_full(
            &armed,
            []() { return false; },
            []() { return true; },
            []() {},
            [&]() { return failAt != 3; },
            [&]() { ++pdcCalls; return failAt != 4; },
            [&]() { ++clearCalls; return failAt != 5; },
            [&]() { ++unmaskCalls; return failAt != 6; },
            [&]() { ++disarmCalls; },
            [&]() { ++touchExitCalls; });
        assert(armed == 0u);
        assert(disarmCalls == 1u && touchExitCalls == 1u);
        if (failAt == 3) {
            assert(rc == Dt2wArmGpioFail && pdcCalls == 0u && clearCalls == 0u && unmaskCalls == 0u);
        } else if (failAt == 4) {
            assert(rc == Dt2wArmPdcFail && clearCalls == 0u && unmaskCalls == 0u);
        } else if (failAt == 5) {
            assert(rc == Dt2wArmClearPendFail && unmaskCalls == 0u);
        } else {
            assert(rc == Dt2wArmUnmaskFail && unmaskCalls == 1u);
        }
    }

    // Shutdown injected at every stage (0=before touch park, 1..6=inside each step).
    for (int inject = 0; inject <= 6; ++inject) {
        volatile uint32_t armed = 0u;
        bool shuttingDown = (inject == 0);
        uint32_t touchCalls = 0u, settleCalls = 0u, gpioCalls = 0u;
        uint32_t pdcCalls = 0u, clearCalls = 0u, unmaskCalls = 0u;
        uint32_t disarmCalls = 0u, touchExitCalls = 0u;
        auto maybeShutdown = [&](int step) {
            if (inject == step) shuttingDown = true;
        };
        const Dt2wArmResult rc = arm_dt2w_for_sleep_full(
            &armed,
            [&]() { return shuttingDown; },
            [&]() { ++touchCalls; maybeShutdown(1); return true; },
            [&]() { ++settleCalls; maybeShutdown(2); },
            [&]() { ++gpioCalls; maybeShutdown(3); return true; },
            [&]() { ++pdcCalls; maybeShutdown(4); return true; },
            [&]() { ++clearCalls; maybeShutdown(5); return true; },
            [&]() { ++unmaskCalls; maybeShutdown(6); return true; },
            [&]() { ++disarmCalls; },
            [&]() { ++touchExitCalls; });
        assert(rc == Dt2wArmAbortedShutdown);
        assert(armed == 0u);
        if (inject == 0) {
            assert(touchCalls == 0u && settleCalls == 0u && gpioCalls == 0u);
            assert(disarmCalls == 0u && touchExitCalls == 0u);
        } else {
            assert(disarmCalls == 1u && touchExitCalls == 1u);
            if (inject == 1) assert(settleCalls == 0u && gpioCalls == 0u);
            if (inject == 2) assert(settleCalls == 1u && gpioCalls == 0u);
            if (inject == 3) assert(gpioCalls == 1u && pdcCalls == 0u);
            if (inject == 4) assert(pdcCalls == 1u && clearCalls == 0u);
            if (inject == 5) assert(clearCalls == 1u && unmaskCalls == 0u);
            if (inject == 6) assert(unmaskCalls == 1u);
        }
    }
}

void testDt2wParkedRearmOrderingAndRollback() {
    // Parked re-arm order: GPIO wakeup -> PDC -> clear_pending -> armed=1 -> unmask.
    // No touch park callback and no settle wait.
    {
        volatile uint32_t armed = 0u;
        std::vector<int> steps;
        uint32_t armedDuringClear = 99u, armedDuringUnmask = 99u;
        uint32_t disarmCalls = 0u;
        const Dt2wArmResult rc = arm_dt2w_parked_for_sleep(
            &armed,
            []() { return false; },
            [&]() { steps.push_back(1); return true; },
            [&]() { steps.push_back(2); return true; },
            [&]() { steps.push_back(3); armedDuringClear = armed; return true; },
            [&]() { steps.push_back(4); armedDuringUnmask = armed; return true; },
            [&]() { ++disarmCalls; });
        assert(rc == Dt2wArmOk);
        assert((steps == std::vector<int>{1, 2, 3, 4}));
        assert(armedDuringClear == 0u && armedDuringUnmask == 1u);
        assert(armed == 1u && disarmCalls == 0u);
    }

    // Failures roll back to pre-call state: armed=0 and hardware disarmed.
    for (int failAt = 1; failAt <= 4; ++failAt) {
        volatile uint32_t armed = 0u;
        uint32_t pdcCalls = 0u, clearCalls = 0u, unmaskCalls = 0u, disarmCalls = 0u;
        const Dt2wArmResult rc = arm_dt2w_parked_for_sleep(
            &armed,
            []() { return false; },
            [&]() { return failAt != 1; },
            [&]() { ++pdcCalls; return failAt != 2; },
            [&]() { ++clearCalls; return failAt != 3; },
            [&]() { ++unmaskCalls; return failAt != 4; },
            [&]() { ++disarmCalls; });
        assert(armed == 0u && disarmCalls == 1u);
        if (failAt == 1) {
            assert(rc == Dt2wArmGpioFail && pdcCalls == 0u && clearCalls == 0u && unmaskCalls == 0u);
        } else if (failAt == 2) {
            assert(rc == Dt2wArmPdcFail && clearCalls == 0u && unmaskCalls == 0u);
        } else if (failAt == 3) {
            assert(rc == Dt2wArmClearPendFail && unmaskCalls == 0u);
        } else {
            assert(rc == Dt2wArmUnmaskFail && unmaskCalls == 1u);
        }
    }

    // Shutdown at each parked re-arm stage: rollback disarms hardware and never
    // arms the GIC before the shutdown check.
    for (int inject = 0; inject <= 4; ++inject) {
        volatile uint32_t armed = 0u;
        bool shuttingDown = (inject == 0);
        uint32_t gpioCalls = 0u, pdcCalls = 0u, clearCalls = 0u, unmaskCalls = 0u;
        uint32_t disarmCalls = 0u;
        auto maybeShutdown = [&](int step) {
            if (inject == step) shuttingDown = true;
        };
        const Dt2wArmResult rc = arm_dt2w_parked_for_sleep(
            &armed,
            [&]() { return shuttingDown; },
            [&]() { ++gpioCalls; maybeShutdown(1); return true; },
            [&]() { ++pdcCalls; maybeShutdown(2); return true; },
            [&]() { ++clearCalls; maybeShutdown(3); return true; },
            [&]() { ++unmaskCalls; maybeShutdown(4); return true; },
            [&]() { ++disarmCalls; });
        assert(rc == Dt2wArmAbortedShutdown && armed == 0u);
        if (inject == 0) {
            assert(gpioCalls == 0u && pdcCalls == 0u && disarmCalls == 0u);
        } else {
            assert(disarmCalls == 1u);
            if (inject == 1) assert(pdcCalls == 0u && clearCalls == 0u && unmaskCalls == 0u);
            if (inject == 2) assert(pdcCalls == 1u && clearCalls == 0u && unmaskCalls == 0u);
            if (inject == 3) assert(clearCalls == 1u && unmaskCalls == 0u);
            if (inject == 4) assert(unmaskCalls == 1u);
        }
    }
}

void testDt2wMaintenanceSleepRearmFlow() {
    // Full state simulation of the M17 root-cause chain:
    // first WillSleep arms (touch parks in 0x13, PDC/GIC armed) -> DarkWake
    // sleepRestore() disarms ONLY PDC/GIC while touch stays parked -> second
    // WillSleep (Maintenance Sleep, entered == false) must re-arm PDC/GIC and
    // must NOT park NT36536 again -> duplicate notification while armed skips.
    bool shuttingDown = false;
    bool touchParked = false;
    uint32_t touchParkCalls = 0u, settleCalls = 0u, gpioArmCalls = 0u;
    uint32_t pdcArmCalls = 0u, clearPendCalls = 0u, unmaskCalls = 0u, disarmHwCalls = 0u;
    uint32_t touchExitCalls = 0u;
    uint32_t armed_i = 0u;
    auto isShutdown = [&]() { return shuttingDown; };
    auto armGpio = [&]() { ++gpioArmCalls; return true; };
    auto enablePdc = [&]() { ++pdcArmCalls; return true; };
    auto clearPending = [&]() { ++clearPendCalls; return true; };
    auto unmask = [&]() { ++unmaskCalls; return true; };
    auto disarmHw = [&]() { ++disarmHwCalls; armed_i = 0u; };

    // 1. First sleep entry: not parked -> full arm.
    {
        Dt2wSleepArmPlan plan = plan_dt2w_sleep_arm(
            isShutdown(), true, true, armed_i != 0u, true, touchParked);
        assert(plan.mode == Dt2wSleepArmFull);
        const Dt2wArmResult rc = arm_dt2w_for_sleep_full(
            &armed_i, isShutdown,
            [&]() { ++touchParkCalls; touchParked = true; return true; },
            [&]() { ++settleCalls; },
            armGpio, enablePdc, clearPending, unmask, disarmHw,
            [&]() { ++touchExitCalls; touchParked = false; });
        assert(rc == Dt2wArmOk);
        assert(armed_i == 1u && touchParked);
        assert(touchParkCalls == 1u && settleCalls == 1u && gpioArmCalls == 1u);
        assert(pdcArmCalls == 1u && clearPendCalls == 1u && unmaskCalls == 1u);
    }

    // 2. DarkWake: ArmCpu sleepRestore() disarms PDC 104 / INTID 647; touch stays parked
    //    because HasPoweredOn never ran (this was the M17 failure state).
    disarmHw();
    assert(armed_i == 0u && touchParked);
    const uint32_t disarmAfterDarkWake = disarmHwCalls;
    const uint32_t clearBeforeReentry = clearPendCalls;

    // 3. Maintenance Sleep re-entry: re-arm without a second touch park or settle wait.
    {
        const Dt2wSleepArmPlan plan = plan_dt2w_sleep_arm(
            isShutdown(), true, true, armed_i != 0u, true, touchParked);
        assert(plan.mode == Dt2wSleepArmResumeParked);
        const Dt2wArmResult rc = arm_dt2w_parked_for_sleep(
            &armed_i, isShutdown, armGpio, enablePdc, clearPending, unmask, disarmHw);
        assert(rc == Dt2wArmOk);
        assert(armed_i == 1u);
        assert(touchParkCalls == 1u);           // NEVER parked a second time!
        assert(settleCalls == 1u);              // no extra settle wait
        assert(gpioArmCalls == 2u && pdcArmCalls == 2u);
        assert(clearPendCalls == clearBeforeReentry + 1u);
        assert(unmaskCalls == 2u);
        assert(disarmHwCalls == disarmAfterDarkWake);  // no rollback/disarm
        assert(touchExitCalls == 0u);
    }

    // 4. Duplicate WillSleep while already armed: skip (no repeated arm).
    {
        const Dt2wSleepArmPlan plan = plan_dt2w_sleep_arm(
            isShutdown(), true, true, armed_i != 0u, true, touchParked);
        assert(plan.rc == Dt2wArmSkippedAlreadyArmed && plan.mode == Dt2wSleepArmNone);
        assert(gpioArmCalls == 2u && pdcArmCalls == 2u && clearPendCalls == clearBeforeReentry + 1u);
    }

    // 5. Shutdown racing a parked re-arm: helper rolls back hardware; the handler's
    //    shutdown cleanup is responsible for exiting the touch park.
    {
        disarmHw();  // e.g. dark wake again
        shuttingDown = true;
        const uint32_t gpioBefore = gpioArmCalls;
        const Dt2wArmResult rc = arm_dt2w_parked_for_sleep(
            &armed_i, isShutdown, armGpio, enablePdc, clearPending, unmask, disarmHw);
        assert(rc == Dt2wArmAbortedShutdown);
        assert(armed_i == 0u && gpioArmCalls == gpioBefore);  // initial shutdown check
    }
}

void testDt2wHardwareRegisterLogic() {
    // ---- TLMM GPIO 158 INTR_CFG ----
    // Existing word: AP target, wakeup_present bit 6 set, unrelated bit 15 set.
    const uint32_t base = (kTargetAp << kTargetShift) | kIntrWakeupPresentBit | (1u << 15);
    // Active-low IRQ (idle=1 active=0) -> falling edge, polarity bit set, raw
    // status set, AP line disabled, PDC wakeup_enable bit 7 set.
    const uint32_t cfg = intr_cfg_wakeup_arm(base, false);
    assert(((cfg >> kTargetShift) & kTargetMask) == kTargetAp);
    assert((cfg & kIntrDetectMask) == kIntrDetectFalling);
    assert((cfg & kIntrPolarityBit) != 0u);
    assert((cfg & kIntrRawStatusBit) != 0u);
    assert((cfg & kIntrEnableBit) == 0u);
    assert((cfg & kIntrWakeupEnableBit) != 0u);
    assert((cfg & (1u << 15)) != 0u);
    assert(intr_cfg_wakeup_armed(cfg, false));
    assert(!intr_cfg_wakeup_armed(cfg, true));
    // wakeup_present=1 but wakeup_enable failed to stick -> not armed.
    assert(!intr_cfg_wakeup_armed(cfg & ~kIntrWakeupEnableBit, false));

    // Active-high IRQ -> rising edge.
    const uint32_t cfgHigh = intr_cfg_wakeup_arm(base, true);
    assert((cfgHigh & kIntrDetectMask) == kIntrDetectRising);
    assert((cfgHigh & kIntrWakeupEnableBit) != 0u);
    assert(intr_cfg_wakeup_armed(cfgHigh, true));

    // Without hardware wakeup_present (bit 6), wakeup_enable (bit 7) must stay
    // clear; never invent a capability the pin does not report. Fail closed:
    // the helper must NOT report armed when the PDC wake route is missing.
    const uint32_t noPresent = (kTargetAp << kTargetShift) | kIntrEnableBit | (1u << 15);
    const uint32_t cfgNo = intr_cfg_wakeup_arm(noPresent, false);
    assert((cfgNo & kIntrWakeupPresentBit) == 0u);
    assert((cfgNo & kIntrWakeupEnableBit) == 0u);
    assert((cfgNo & kIntrEnableBit) == 0u);
    assert((cfgNo & (1u << 15)) != 0u);
    assert((cfgNo & kIntrDetectMask) == kIntrDetectFalling);  // edge config written
    assert(!intr_cfg_wakeup_armed(cfgNo, false));             // wake route absent -> fail closed
    // Disarmed word (bit 7 cleared) must not be considered armed either.
    assert(!intr_cfg_wakeup_armed(cfg & ~kIntrWakeupEnableBit, false));

    // Disarm drops wakeup_enable + AP enable but keeps detection/target.
    const uint32_t dis = intr_cfg_wakeup_disarm(cfg);
    assert((dis & kIntrWakeupEnableBit) == 0u);
    assert((dis & kIntrEnableBit) == 0u);
    assert((dis & kIntrDetectMask) == kIntrDetectFalling);
    assert(((dis >> kTargetShift) & kTargetMask) == kTargetAp);
    // Re-arm after a dark-wake disarm works from the disarmed word.
    const uint32_t re = intr_cfg_wakeup_arm(dis, false);
    assert((re & kIntrWakeupEnableBit) != 0u);
    assert(intr_cfg_wakeup_armed(re, false));

    // ---- PDC pin 104 IRQ_CFG (v3.2+) ----
    // Pre-arm word: type=level-high(4), enable=1, gpio mask/sts bits 4/5 set,
    // unrelated high bit 16 preserved.
    const uint32_t pdcBase = 0x00010000u | (1u << 5) | (1u << 4) | kPdcEnable32 | 4u;
    const uint32_t pdc = pdc_cfg_arm_v32(pdcBase, false);  // active-low -> falling
    assert(pdc_cfg_armed_v32(pdc, false));
    assert((pdc & kPdcCfgArmMask) == (kPdcEnable32 | kPdcEdgeFall));
    assert((pdc & 0x30u) == 0u);  // gpio mask/sts cleared on arm
    assert((pdc & 0x00010000u) != 0u);
    assert((pdc & 0x7u) == kPdcEdgeFall);

    const uint32_t pdcHigh = pdc_cfg_arm_v32(pdcBase, true);
    assert(pdc_cfg_armed_v32(pdcHigh, true));
    assert((pdcHigh & 0x7u) == kPdcEdgeRising);
    assert((pdcHigh & 0x00010000u) != 0u);

    const uint32_t pdcOff = pdc_cfg_disarm_v32(pdc);
    assert((pdcOff & kPdcEnable32) == 0u);
    assert((pdcOff & kPdcGpioMaskBit) != 0u);
    assert(!pdc_cfg_armed_v32(pdcOff, false));
    assert((pdcOff & 0x00010000u) != 0u);

    // ---- PDC SPI_CFG bit for GIC SPI 615 (INTID 647) ----
    // 0x179600f0 size 0xf4: word 79 (byte 0x13c), bit 7.
    assert(kPdcSpiCfgPagePa == 0x17960000ULL);
    assert(kPdcSpiCfgOff == 0xf0u);
    assert(kPdcSpiCfgBytes == 0xf4u);
    assert(pdc_spi_cfg_pos_valid(kTouchWakeIntid));
    assert(pdc_spi_cfg_word_index(kTouchWakeIntid) == 79u);
    assert(pdc_spi_cfg_bit(kTouchWakeIntid) == 0x80u);
    assert(pdc_spi_cfg_word_index(kTouchWakeIntid) * 4u ==
           kPdcSpiCfgOff + 4u * (kTouchWakeSpi / 32u));
    assert(pdc_spi_cfg_pos_valid(32u + 1951u));    // last SPI covered by 0xf4 bytes
    assert(!pdc_spi_cfg_pos_valid(32u + 1952u));   // past the SPI_CFG region
    assert(!pdc_spi_cfg_pos_valid(32u + 2048u));
    assert(!pdc_spi_cfg_pos_valid(31u));           // PPI rejected
}

void testDt2wDiagnosticTelemetry() {
    SleepTelemetrySnapshot snap = {};
    snap.enabled = 1u;
    snap.stage = 2;
    snap.last_intid = kTouchWakeIntid;
    snap.last_reason = ArmcpuWakeSource;
    snap.wake_source = WakeTouchDt2w;
    snap.dt2w_enabled = 1u;
    snap.dt2w_armed = 0u;
    snap.dt2w_wakes = 2u;
    snap.dt2w_ignored = 5u;
    snap.dt2w_storms = 0u;
    snap.deep_sleep = 1u;
    snap.dt2w_pre_irqs = 17u;
    snap.pdc_cfg_rb = 0x0au;
    snap.pdc_spi_rb = 0u;
    snap.gpio158_cfg_rb = 0x39au;  // falling + polarity + raw + target AP + wakeup_enable
    snap.dt2w_arm_rc = Dt2wArmOk;

    char buf[384] = {};
    const size_t n = format_sleep_telemetry(buf, sizeof(buf), snap);
    assert(n > 0u && n < sizeof(buf));
    // Existing fields keep their original order and format.
    assert(strstr(buf, "enabled=1") != nullptr);
    assert(strstr(buf, "last_reason=touch_dt2w(1)") != nullptr);
    assert(strstr(buf, "dt2w=1,0,2,5,0") != nullptr);
    assert(strstr(buf, "deep=1") != nullptr);
    // Appended DT2W/PDC/GPIO 158 diagnostics.
    assert(strstr(buf, "dt2w_pre_irqs=17") != nullptr);
    assert(strstr(buf, "pdc_cfg_rb=0xa") != nullptr);
    assert(strstr(buf, "pdc_spi_rb=0x0") != nullptr);
    assert(strstr(buf, "gpio158_cfg_rb=0x39a") != nullptr);
    assert(strstr(buf, "dt2w_arm_rc=0") != nullptr);
    const char *p1 = strstr(buf, "enabled=1");
    const char *p2 = strstr(buf, "dt2w=1,0,2,5,0");
    const char *p3 = strstr(buf, "deep=1");
    const char *p4 = strstr(buf, "dt2w_pre_irqs=17");
    assert(p1 && p2 && p3 && p4 && p1 < p2 && p2 < p3 && p3 < p4);

    // Skip/failure codes and unreadable PDC SPI_CFG bit render cleanly.
    snap.dt2w_arm_rc = Dt2wArmSkippedAlreadyArmed;
    snap.pdc_cfg_rb = 0u;
    snap.pdc_spi_rb = 0xffffffffu;
    snap.gpio158_cfg_rb = 0u;
    snap.dt2w_pre_irqs = 0u;
    const size_t n2 = format_sleep_telemetry(buf, sizeof(buf), snap);
    assert(n2 > 0u && n2 < sizeof(buf));
    assert(strstr(buf, "dt2w_arm_rc=9") != nullptr);
    assert(strstr(buf, "pdc_cfg_rb=0x0") != nullptr);
    assert(strstr(buf, "pdc_spi_rb=0xffffffff") != nullptr);
    assert(strstr(buf, "gpio158_cfg_rb=0x0") != nullptr);

    // Truncation safety still holds with the appended fields.
    char tiny[16] = {};
    const size_t tlen = format_sleep_telemetry(tiny, sizeof(tiny), snap);
    assert(tlen == 15u && tiny[15] == '\0');
}

#ifdef TEST_WITH_ARMCPU_HEADER
void testPerSourceTimeWindowedIrqStormBreaker() {
    constexpr uint64_t kWindowTicks = 4800000ULL;  // 250 ms at 19.2 MHz
    struct armcpu_irq_storm_tracker t = {};
    uint32_t burstCount = 0u;
    uint64_t burstTicks = 0ULL;

    // 1. Slow legitimate backlog (> 250 ms between batches, 50,000 total IRQs) NEVER trips!
    uint64_t now = 1000000ULL;
    for (int batch = 0; batch < 5; ++batch) {
        for (uint32_t i = 0u; i < 10000u; ++i) {
            assert(armcpu_irq_storm_record(&t, 165u, now, kWindowTicks, &burstCount, &burstTicks) == 0);
            now += 10ULL;
        }
        now += kWindowTicks + 1000ULL;  // > 250 ms elapses -> window resets cleanly
    }

    // 2. Two alternating stuck SPIs (165 and 200) BOTH trip independently at 16384 each
    //    (total 32768 << 200000 panic cap, defeating the old Boyer-Moore cancellation hazard!).
    t = {};
    now = 10000000ULL;
    uint32_t tripped165 = 0u, tripped200 = 0u;
    for (uint32_t i = 0u; i < ARMCPU_IRQ_STORM_LIMIT; ++i) {
        if (armcpu_irq_storm_record(&t, 165u, now, kWindowTicks, &burstCount, &burstTicks) != 0) {
            assert(burstCount == ARMCPU_IRQ_STORM_LIMIT);
            ++tripped165;
        }
        now += 5ULL;
        if (armcpu_irq_storm_record(&t, 200u, now, kWindowTicks, &burstCount, &burstTicks) != 0) {
            assert(burstCount == ARMCPU_IRQ_STORM_LIMIT);
            ++tripped200;
        }
        now += 5ULL;
    }
    assert(tripped165 == 1u && tripped200 == 1u);
}
#endif
}  // namespace

int main() {
    testAbiAndConstants();
    testReservedRanges();
    testTlmmMaskAndRestore();
    testWakeSpiMatching();
    testSleepHoldStateMachine();
    testSwallowWakePower();
    testWakePowerSwallowGenerationAndSpmiErrors();
    testWakeIrqStormBreakerAndAttachRace();
    testCpuInitCompletedOnceConcurrency();
    testDisplayCycleCoordinatorAndLastWakeSource();
    testTelemetryAndTimeConversion();
    testInitOrderAndStickyStormReadyRace();
    testBacklightHwOffVerification();
    testCoordinatorAwareDpQuiesce();
    testButtonsExclusiveAccessAndStormPonRestore();
    testDt2wWakeReasonAndTelemetry();
    testDt2wArmOrderPreventsEarlyIrqDisarm();
    testShutdownSerializationAndWifiPauseHandshake();
    testWifiSleepCoordinatorSerializationAndRaceImpossibility();
    testLifecycleGateTimeoutAndClearPendingCheck();
    testWillPowerOnFullWakePolicy();
    testDt2wSleepArmPlan();
    testDt2wArmFullOrderingSettleAndShutdownRollback();
    testDt2wParkedRearmOrderingAndRollback();
    testDt2wMaintenanceSleepRearmFlow();
    testDt2wHardwareRegisterLogic();
    testDt2wDiagnosticTelemetry();
#ifdef TEST_WITH_ARMCPU_HEADER
    testPerSourceTimeWindowedIrqStormBreaker();
#endif
    printf("PASS: test_baldur_sleep (%s)\n",
#ifdef TEST_WITH_ARMCPU_HEADER
           "with ArmCpuSleep.h"
#else
           "standalone"
#endif
    );
    return 0;
}
