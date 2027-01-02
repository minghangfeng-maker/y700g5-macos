// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit test for opt-in NT36536 DT2W over s2idle PDC
// (package/BaldurTouch/BaldurTouchDt2w.h).
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <thread>

#include "BaldurTouchDt2w.h"

using namespace baldurtouch;

static void makeChecksummedFrame(uint8_t out[kDt2wGestureFrameBytes], uint8_t b0, uint8_t b1, uint8_t b2)
{
    memset(out, 0, kDt2wGestureFrameBytes);
    out[0] = b0;
    out[1] = b1;
    out[2] = b2;
    uint8_t sum = 0u;
    for (unsigned i = 0u; i < kDt2wGestureFrameBytes - 1u; ++i) {
        sum = static_cast<uint8_t>(sum + out[i]);
    }
    out[kDt2wGestureFrameBytes - 1u] = static_cast<uint8_t>(0u - sum);
}

int main()
{
    // 1. Hardware PDC/GIC mapping invariants for TB323FU (GPIO 158 -> PDC 104 -> SPI 615 -> INTID 647).
    assert(kDt2wIrqGpio == 158u);
    assert(kDt2wPdcPin == 104u);
    assert(kDt2wGicSpi == 615u);
    assert(kDt2wGicIntid == 647u);
    assert(kDt2wGicIntid != 778u);  // Must never collide with power-key SPMI0 INTID 778!

    // 2. Gesture frame classifier tests.
    uint8_t frame[kDt2wGestureFrameBytes];
    uint8_t gid = 0u;

    assert(classifyGestureFrame(nullptr, kDt2wGestureFrameBytes, &gid) == GestureKind::InvalidLen);
    assert(classifyGestureFrame(frame, kDt2wGestureFrameBytes - 1u, &gid) == GestureKind::InvalidLen);

    // Recovery frame (6x 0x77).
    memset(frame, 0x77, kDt2wGestureFrameBytes);
    assert(classifyGestureFrame(frame, sizeof(frame), &gid) == GestureKind::Recovery);
    assert(!isDoubleTapGesture(frame, sizeof(frame)));

    // Standard double-click (gid = 0x0F -> frame[0] = 0x0F << 3 = 0x78).
    makeChecksummedFrame(frame, static_cast<uint8_t>(kDt2wGidDoubleClick << 3), 0u, 0u);
    assert(classifyGestureFrame(frame, sizeof(frame), &gid) == GestureKind::DoubleTap);
    assert(gid == kDt2wGidDoubleClick);
    assert(isDoubleTapGesture(frame, sizeof(frame)));

    // Corrupted checksum rejected.
    frame[10] ^= 0x01u;
    assert(classifyGestureFrame(frame, sizeof(frame), &gid) == GestureKind::BadChecksum);

    // Extended double-click (gid = 0x1E, subcmd = 0x01, ext gid = 0x0F).
    makeChecksummedFrame(frame, static_cast<uint8_t>(kDt2wGidExtended << 3), kDt2wExtSubcmd, kDt2wGidDoubleClick);
    assert(classifyGestureFrame(frame, sizeof(frame), &gid) == GestureKind::DoubleTap);
    assert(gid == kDt2wGidDoubleClick);

    // Extended non-double-click (e.g., swipe 0x12).
    makeChecksummedFrame(frame, static_cast<uint8_t>(kDt2wGidExtended << 3), kDt2wExtSubcmd, 0x12u);
    assert(classifyGestureFrame(frame, sizeof(frame), &gid) == GestureKind::Other);
    assert(gid == 0x12u);

    // Standard non-double-click (e.g., single tap 0x0C).
    makeChecksummedFrame(frame, static_cast<uint8_t>(0x0Cu << 3), 0u, 0u);
    assert(classifyGestureFrame(frame, sizeof(frame), &gid) == GestureKind::Other);
    assert(gid == 0x0Cu);

    // 3. Default disabled state (baldur-dt2w=0): completely inert.
    Dt2wStateMachine sm = {};
    sm.configure(false);
    assert(!sm.isEnabled() && !sm.isArmed());
    bool cmdCalled = false;
    assert(!sm.enterSleep([&]() { cmdCalled = true; return true; }));
    assert(!cmdCalled && !sm.isArmed());
    assert(!sm.exitSleep());

    // 4. Opt-in enabled (baldur-dt2w=1): normal enter -> ignore non-DT -> DoubleTap wake -> reload!
    sm.configure(true);
    assert(sm.isEnabled() && !sm.isArmed());
    assert(!sm.enterSleep([]() { return false; }));  // SPI failure keeps disarmed
    assert(!sm.isArmed());

    assert(sm.enterSleep([&]() { cmdCalled = true; return true; }));
    assert(cmdCalled && sm.isArmed());

    // 31 ignored frames do NOT trip the storm breaker.
    uint8_t otherFrame[kDt2wGestureFrameBytes];
    makeChecksummedFrame(otherFrame, static_cast<uint8_t>(0x0Cu << 3), 0u, 0u);
    for (uint32_t i = 0u; i < kDt2wStormLimit - 1u; ++i) {
        GestureKind kind = GestureKind::InvalidLen;
        assert(sm.onSleepFrame(otherFrame, sizeof(otherFrame), true, &kind, &gid) == 0);
        assert(kind == GestureKind::Other);
        assert(sm.isArmed());
    }
    assert(sm.storm.ignored == kDt2wStormLimit - 1u && sm.storm.storms == 0u);

    // Valid double-tap resets streak and wakes!
    uint8_t dtFrame[kDt2wGestureFrameBytes];
    makeChecksummedFrame(dtFrame, static_cast<uint8_t>(kDt2wGidDoubleClick << 3), 0u, 0u);
    GestureKind wakeKind = GestureKind::InvalidLen;
    assert(sm.onSleepFrame(dtFrame, sizeof(dtFrame), true, &wakeKind, &gid) == 1);
    assert(wakeKind == GestureKind::DoubleTap && gid == kDt2wGidDoubleClick);
    assert(sm.phase == Dt2wPhaseWoken && sm.storm.wakes == 1u && sm.storm.ignoredStreak == 0u);

    // Exit sleep requires firmware reload to leave 0x13 gesture mode cleanly.
    assert(sm.exitSleep());
    assert(sm.phase == Dt2wPhaseReloading);
    sm.completeReload(true);
    assert(sm.phase == Dt2wPhaseIdle && sm.reloads == 1u);

    // 5. Storm protection: 32 consecutive bad/SPI-error frames trip breaker -> returns -1!
    assert(sm.enterSleep([]() { return true; }));
    assert(sm.isArmed());
    for (uint32_t i = 0u; i < kDt2wStormLimit - 1u; ++i) {
        assert(sm.onSleepFrame(otherFrame, sizeof(otherFrame), (i & 1u) != 0u) == 0);
        assert(sm.isArmed());
    }
    // 32nd ignored frame trips storm breaker!
    assert(sm.onSleepFrame(otherFrame, sizeof(otherFrame), false) == -1);
    assert(sm.phase == Dt2wPhaseTripped && !sm.isArmed());
    assert(sm.storm.storms == 1u && sm.storm.tripped == 1u);

    // Exit sleep after storm still reloads firmware cleanly and resets storm on next sleep.
    assert(sm.exitSleep());
    sm.completeReload(true);
    assert(sm.reloads == 2u);
    assert(sm.enterSleep([]() { return true; }));
    assert(sm.isArmed() && sm.storm.tripped == 0u && sm.storm.ignoredStreak == 0u);
    assert(sm.exitSleep());
    sm.completeReload(true);

    // 6. P0-4: GPI event ring RP offset (+0x10, NOT +0x20 INT_MOD), strict bounds validation,
    //    channel < 2 check, and first-timeout disarm + ringNeedsReset recovery.
    assert(kGpiEvRpRegOff == 0x10u);
    assert(kDt2wWakePollBudgetMs == 20u);
    constexpr uint32_t kEvBase = 0x80100000u;
    constexpr uint32_t kRingLen = 256u;
    uint32_t idx = 999u;
    assert(gpiValidateEvRp(kEvBase, kEvBase, kRingLen, &idx) && idx == 0u);
    assert(gpiValidateEvRp(kEvBase + 16u * 5u, kEvBase, kRingLen, &idx) && idx == 5u);
    assert(gpiValidateEvRp(kEvBase + 16u * (kRingLen - 1u), kEvBase, kRingLen, &idx) && idx == kRingLen - 1u);
    // Out-of-bounds / unaligned / overflow traps rejected!
    assert(!gpiValidateEvRp(0u, kEvBase, kRingLen, &idx));                            // +0x20 INT_MOD=0 rejected!
    assert(!gpiValidateEvRp(kEvBase - 16u, kEvBase, kRingLen, &idx));                 // below ring
    assert(!gpiValidateEvRp(kEvBase + 16u * kRingLen, kEvBase, kRingLen, &idx));      // past ring end
    assert(!gpiValidateEvRp(kEvBase + 4u, kEvBase, kRingLen, &idx));                  // not 16-byte aligned
    assert(!gpiValidateEvRp(0xfffffff0u, 0xfffff800u, kRingLen, &idx));               // 32-bit wrap rejected
    assert(!gpiValidateEvRp(kEvBase, kEvBase, 0u, &idx));                             // zero len rejected

    // Shared event decoder: ch < 2 enforced, valid completions vs errors classified cleanly.
    {
        const auto okTx = gpiDecodeEvent(2u << 24, (0u << 24) | (0x22u << 16));
        assert(okTx.kind == GpiEventKind::Complete && okTx.ch == 0u);
        const auto okRx = gpiDecodeEvent(2u << 24, (1u << 24) | (0x22u << 16));
        assert(okRx.kind == GpiEventKind::Complete && okRx.ch == 1u);
        const auto badCh = gpiDecodeEvent(2u << 24, (2u << 24) | (0x22u << 16));
        assert(badCh.kind == GpiEventKind::Error);
        const auto badCode = gpiDecodeEvent(16u << 24, (0u << 24) | (0x22u << 16));
        assert(badCode.kind == GpiEventKind::Error);
        const auto badTypeFf = gpiDecodeEvent(0u, (0u << 24) | (0xffu << 16));
        assert(badTypeFf.kind == GpiEventKind::Error);
        const auto badType40 = gpiDecodeEvent(0u, (0u << 24) | (0x40u << 16));
        assert(badType40.kind == GpiEventKind::Error);
    }

    // Simulated GPI register block: valid TX completion updates +0x10 (RP) while +0x20 (INT_MOD) stays 0.
    {
        uint32_t gpiRegs[0x40 / 4] = {};
        gpiRegs[0x10 / 4] = kEvBase + 16u;  // hardware RP advanced by 1 event
        gpiRegs[0x20 / 4] = 0u;             // INT_MOD stays 0
        uint32_t rpIdx = 0u;
        assert(gpiValidateEvRp(gpiRegs[kGpiEvRpRegOff / 4], kEvBase, kRingLen, &rpIdx));
        assert(rpIdx == 1u);
        assert(!gpiValidateEvRp(gpiRegs[0x20 / 4], kEvBase, kRingLen, &rpIdx));
    }

    // First sleep GPI timeout immediately disables DT2W for rest of sleep AND sets ringNeedsReset!
    {
        Dt2wStateMachine tsm = {};
        tsm.configure(true);
        assert(tsm.enterSleepTwoStep([]() { return true; }, []() { return true; }));
        assert(tsm.isArmed() && !tsm.needsRingReset() && tsm.needsFirmwareRecovery());
        GestureKind tk = GestureKind::DoubleTap;
        uint8_t tgid = 0xffu;
        assert(tsm.onSleepSpiTimeout(&tk, &tgid) == -1);
        assert(!tsm.isArmed() && tsm.phase == Dt2wPhaseTripped);
        assert(tsm.needsRingReset() && tsm.storm.storms == 1u && tsm.storm.tripped == 1u);
        // Subsequent sleep checks are no-ops once tripped.
        assert(tsm.onSleepSpiTimeout() == 0);
        // Cannot re-arm until ring reset + firmware reload complete.
        assert(tsm.exitSleep());
        assert(!tsm.enterSleepTwoStep([]() { return true; }, []() { return true; }));
        tsm.completeRingReset(false);
        assert(tsm.needsRingReset());
        tsm.completeRingReset(true);
        assert(!tsm.needsRingReset());
        tsm.completeReload(true);
        assert(!tsm.needsFirmwareRecovery());
        assert(tsm.enterSleepTwoStep([]() { return true; }, []() { return true; }));
    }

    // 7. P1-7: Two-step recovery invariants — 0x13 followed by page-select failure MUST stay
    //    marked needsRecovery=true, and failed FW upload MUST NOT be cleared by page-select!
    {
        Dt2wStateMachine rsm = {};
        rsm.configure(true);
        bool sent0x13 = false;
        assert(!rsm.enterSleepTwoStep(
            [&]() { sent0x13 = true; return true; },   // 0x13 succeeded on wire
            []() { return false; }));                  // page-select failed!
        assert(sent0x13);
        assert(!rsm.isArmed());
        assert(rsm.needsFirmwareRecovery());           // sticky!
        assert(rsm.exitSleep());                       // MUST require recovery!
        // Failed firmware upload must NOT clear needsRecovery even if page-select succeeded!
        rsm.completeReload(false);
        assert(rsm.needsFirmwareRecovery());
        assert(rsm.reloads == 0u);
        // Must refuse new DT2W arming while firmware recovery is still pending.
        assert(!rsm.enterSleepTwoStep([]() { return true; }, []() { return true; }));
        // Verified firmware reload succeeds -> clears needsRecovery and allows next sleep.
        rsm.completeReload(true);
        assert(!rsm.needsFirmwareRecovery() && rsm.reloads == 1u);
        assert(rsm.enterSleepTwoStep([]() { return true; }, []() { return true; }));
    }

    // 8. P1-7: Monotonic generation handshake — fast cancel+re-enter never skips recovery,
    //    and timeout cancel confirms worker exit cleanly across threads.
    {
        Dt2wParkHandshake hs = {};
        // Fast cancel + re-enter before worker wakes from park sleep:
        const uint32_t g1 = hs.beginRequest();
        assert(g1 == 1u);
        assert(hs.workerClaimRequest() == g1);
        hs.workerPublishParked(g1, true);
        assert(hs.pollParked(g1) == 1u && hs.isParkedAndArmed());
        assert(hs.workerShouldStayParked(g1));

        // Caller calls exitSleep (releaseAny) and immediately enterSleep (g2) before worker polls!
        assert(hs.releaseAny());
        const uint32_t g2 = hs.beginRequest();
        assert(g2 == 2u);
        // Worker MUST see workerShouldStayParked(g1) == false because activeReqGen == 2 != 1!
        assert(!hs.workerShouldStayParked(g1));
        assert(hs.pollParked(g2) == 0u);  // Caller MUST NOT misread stale g1 result!
        hs.workerMarkExited(g1);
        // Now worker claims g2 cleanly.
        assert(hs.workerClaimRequest() == g2);
        hs.workerPublishParked(g2, true);
        assert(hs.pollParked(g2) == 1u && hs.isParkedAndArmed());
        assert(hs.releaseAny());
        assert(!hs.workerShouldStayParked(g2));
        hs.workerMarkExited(g2);

        // Multi-threaded timeout + cancel + worker-exited confirmation:
        Dt2wParkHandshake mhs = {};
        std::atomic<bool> workerEntered{false};
        std::atomic<bool> allowWorkerFinish{false};
        std::atomic<uint32_t> workerExits{0u};

        const uint32_t gSlow = mhs.beginRequest();
        std::thread worker([&]() {
            const uint32_t claimed = mhs.workerClaimRequest();
            assert(claimed == gSlow);
            workerEntered.store(true, std::memory_order_release);
            while (!allowWorkerFinish.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            mhs.workerPublishParked(claimed, true);
            assert(!mhs.workerShouldStayParked(claimed));
            mhs.workerMarkExited(claimed);
            workerExits.fetch_add(1u, std::memory_order_release);
        });

        while (!workerEntered.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        // Caller times out and cancels gSlow while worker is mid-arm:
        mhs.cancelRequest(gSlow);
        assert(!mhs.isWorkerClearedOf(gSlow));  // Worker still in-flight!
        allowWorkerFinish.store(true, std::memory_order_release);
        while (!mhs.isWorkerClearedOf(gSlow)) {
            std::this_thread::yield();
        }
        worker.join();
        assert(workerExits.load() == 1u);
        assert(!mhs.isParkedAndArmed());
    }

    // 8b. Maintenance Sleep re-arm eligibility: the worker is parked in 0x13 AND
    //     the state machine is still armed. A parked-but-tripped/ring-reset state
    //     or a released park request must NOT take the resume-parked shortcut.
    {
        Dt2wStateMachine psm = {};
        psm.configure(true);
        Dt2wParkHandshake phs = {};
        assert(!dt2wParkedArmed(phs, psm));

        // Full arm: 0x13 sent, state armed, worker parked -> resume-parked eligible.
        assert(psm.enterSleepTwoStep([]() { return true; }, []() { return true; }));
        const uint32_t g = phs.beginRequest();
        assert(phs.workerClaimRequest() == g);
        // Park published but not yet armed -> still not eligible.
        phs.workerPublishParked(g, false);
        assert(!dt2wParkedArmed(phs, psm));
        phs.workerPublishParked(g, true);
        assert(dt2wParkedArmed(phs, psm));

        // A duplicate notification while parked+armed must be recognized as parked.
        assert(phs.isParkedAndArmed() && psm.isArmed());
        assert(phs.workerShouldStayParked(g));

        // Storm/timeout during sleep marks the state tripped + ringNeedsReset:
        // worker is still parked, but it is no longer usable for the shortcut.
        assert(psm.onSleepSpiTimeout() == -1);
        assert(phs.isParkedAndArmed());          // worker still parked
        assert(!psm.isArmed());                  // but state machine tripped
        assert(!dt2wParkedArmed(phs, psm));

        // Exit park releases the request -> not eligible even before worker exits.
        assert(phs.releaseAny());
        assert(!dt2wParkedArmed(phs, psm));
        phs.workerMarkExited(g);

        // Fresh normal armed+parked cycle is eligible again.
        Dt2wStateMachine rsm = {};
        rsm.configure(true);
        Dt2wParkHandshake rhs = {};
        assert(rsm.enterSleepTwoStep([]() { return true; }, []() { return true; }));
        const uint32_t g2 = rhs.beginRequest();
        assert(rhs.workerClaimRequest() == g2);
        rhs.workerPublishParked(g2, true);
        assert(dt2wParkedArmed(rhs, rsm));
        // A pending ring reset alone blocks eligibility.
        rsm.markRingNeedsReset();
        assert(!dt2wParkedArmed(rhs, rsm));
        rsm.completeRingReset(true);
        assert(dt2wParkedArmed(rhs, rsm));
        // After normal exitSleep the state is reloading -> no shortcut.
        assert(rhs.releaseAny());
        assert(rsm.exitSleep());
        assert(!dt2wParkedArmed(rhs, rsm));
    }

    // 9. New P1: Non-GPI FIFO mode has no 20 ms deadline -> DT2W arming and quiet sleep
    //    SPI transfer MUST fail closed whenever useGpiDma == false!
    {
        assert(!canArmDt2w(true, true, false));
        assert(!canArmDt2w(true, false, true));
        assert(!canArmDt2w(false, true, true));
        assert(canArmDt2w(true, true, true));
        assert(!dt2wSleepTransferAllowed(false));
        assert(dt2wSleepTransferAllowed(true));

        Dt2wStateMachine fifoSm = {};
        fifoSm.configure(true);
        bool sentWake = false;
        bool sentPage = false;
        assert(!fifoSm.enterSleepTwoStepGpi(
            /*useGpiDma=*/false,
            [&]() { sentWake = true; return true; },
            [&]() { sentPage = true; return true; }));
        assert(!sentWake && !sentPage);
        assert(!fifoSm.isArmed());
        assert(!fifoSm.needsFirmwareRecovery());
        assert(fifoSm.phase == Dt2wPhaseIdle);

        // With useGpiDma == true, arming proceeds normally.
        assert(fifoSm.enterSleepTwoStepGpi(
            /*useGpiDma=*/true,
            [&]() { sentWake = true; return true; },
            [&]() { sentPage = true; return true; }));
        assert(sentWake && sentPage && fifoSm.isArmed());
    }

    // 10. P0-4: gpiQuiesceRingsForReset checks STOP/RESET/DE_ALLOC return values and
    //     refuses to zero DMA ring memory if any channel/event stop or reset fails!
    {
        constexpr uint32_t kCh0 = 0x0000u;
        constexpr uint32_t kCh1 = 0x0080u;
        constexpr uint32_t kEv  = 0x1000u;

        auto runInitRingsSim = [&](uint32_t initCh0, uint32_t initCh1, uint32_t initEv,
                                   uint32_t failCmdOpcode, uint32_t failCtxOff,
                                   bool *outZeroed, unsigned *outStage) -> bool {
            uint32_t stCh0 = initCh0, stCh1 = initCh1, stEv = initEv;
            uint8_t dmaRing[64];
            memset(dmaRing, 0xA5, sizeof(dmaRing));
            *outZeroed = false;

            auto readSt = [&](uint32_t off) -> uint32_t {
                if (off == kCh0) return stCh0;
                if (off == kCh1) return stCh1;
                return stEv;
            };
            auto runCmd = [&](uint32_t, uint32_t cmdVal, uint32_t ctxOff, uint32_t wantState) -> bool {
                const uint32_t op = cmdVal >> 24;
                if (op == failCmdOpcode && ctxOff == failCtxOff) {
                    return false;
                }
                if (ctxOff == kCh0) stCh0 = wantState;
                else if (ctxOff == kCh1) stCh1 = wantState;
                else if (ctxOff == kEv) stEv = wantState;
                return true;
            };
            if (!gpiQuiesceRingsForReset(readSt, runCmd, kCh0, kCh1, kEv, outStage)) {
                // Verify DMA ring sentinel was NOT zeroed!
                for (uint8_t b : dmaRing) {
                    assert(b == 0xA5u);
                }
                return false;
            }
            memset(dmaRing, 0, sizeof(dmaRing));
            *outZeroed = true;
            assert(stCh0 == 0u && stCh1 == 0u && stEv == 0u);
            return true;
        };

        bool zeroed = false;
        unsigned stage = 0u;
        // Normal running channels + allocated event ring -> quiesces cleanly and zeroes DMA.
        assert(runInitRingsSim(2u, 2u, 1u, 0xffu, 0xffu, &zeroed, &stage));
        assert(zeroed && stage == 0u);

        // ch0 STOP failure -> returns false, refuses to zero DMA!
        assert(!runInitRingsSim(2u, 2u, 1u, 2u, kCh0, &zeroed, &stage));
        assert(!zeroed && stage == 1u);

        // ch1 STOP failure -> returns false, refuses to zero DMA!
        assert(!runInitRingsSim(2u, 2u, 1u, 2u, kCh1, &zeroed, &stage));
        assert(!zeroed && stage == 2u);

        // ch0 RESET failure -> returns false, refuses to zero DMA!
        assert(!runInitRingsSim(2u, 2u, 1u, 9u, kCh0, &zeroed, &stage));
        assert(!zeroed && stage == 3u);

        // ch1 DE_ALLOC failure -> returns false, refuses to zero DMA!
        assert(!runInitRingsSim(2u, 2u, 1u, 10u, kCh1, &zeroed, &stage));
        assert(!zeroed && stage == 6u);

        // Event ring RESET failure -> returns false, refuses to zero DMA!
        assert(!runInitRingsSim(2u, 2u, 1u, 9u, kEv, &zeroed, &stage));
        assert(!zeroed && stage == 7u);

        // Event ring DE_ALLOC failure -> returns false, refuses to zero DMA!
        assert(!runInitRingsSim(2u, 2u, 1u, 10u, kEv, &zeroed, &stage));
        assert(!zeroed && stage == 8u);
    }

    printf("PASS: test_dt2w_host\n");
    return 0;
}
