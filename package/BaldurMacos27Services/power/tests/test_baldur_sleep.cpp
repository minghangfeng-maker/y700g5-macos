// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit tests for BaldurSleep pure logic and ArmCpuSleep ABI.
#include <assert.h>
#include <atomic>
#include <chrono>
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
    printf("PASS: test_baldur_sleep (%s)\n",
#ifdef TEST_WITH_ARMCPU_HEADER
           "with ArmCpuSleep.h"
#else
           "standalone"
#endif
    );
    return 0;
}
