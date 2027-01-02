// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure Novatek NT36536 double-tap-to-wake (DT2W) gesture packet decoder,
// per-suspend IRQ storm guard, state machine, and soft-muted double-tap
// detector for Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P).
//
// Hardware protocol references:
//   - tb323fu-linux 0248-Input-nt36536-add-double-tap-to-wake-DT2W-via-power-.patch
//   - drivers/pinctrl/qcom/pinctrl-kaanapali.c: kaanapali_pdc_map { 158, 104 }
//   - qcom,pdc-ranges <0x62 0x261 0x20>: PDC pin 104 -> GIC SPI 615 -> INTID 647
//   - NT36536 EVENT_BUF_ADDR = 0x130900, EVENT_MAP_HOST_CMD = 0x50 (0x130950)
//   - Host command 0x11 = deep sleep, 0x13 = wakeup gesture mode
//   - Gesture packet = 65 bytes at 0x130900: bytes[0..63] + byte[64] negated sum
//     (total 8-bit sum == 0); gid = frame[0] >> 3; extended (gid == 0x1E &&
//     frame[1] == 0x01) -> gid = frame[2]; double-click gid == 0x0F.
//
// Zero kernel headers so host ASan/UBSan tests compile this file directly.
#pragma once

#include <stdbool.h>
#include <stdint.h>

namespace baldurtouch {

constexpr uint32_t kDt2wEventBufAddr      = 0x130900u;
constexpr uint32_t kDt2wHostCmdOffset     = 0x50u;
constexpr uint32_t kDt2wHostCmdAddr       = kDt2wEventBufAddr + kDt2wHostCmdOffset;
constexpr uint8_t  kDt2wCmdDeepSleep      = 0x11u;
constexpr uint8_t  kDt2wCmdWakeupGesture  = 0x13u;
// After writing 0x13 the IRQ line needs >= 30 ms to settle before the sleep
// coordinator clears the pending latch on GIC INTID 647 (BaldurSleep uses a
// 35 ms kDt2wStabilizeMs window on the full park path only).

constexpr unsigned kDt2wGestureFrameBytes = 65u;
constexpr uint8_t  kDt2wRecoveryByte      = 0x77u;
constexpr unsigned kDt2wRecoveryPrefix    = 6u;
constexpr uint8_t  kDt2wGidDoubleClick    = 0x0Fu;
constexpr uint8_t  kDt2wGidExtended       = 0x1Eu;
constexpr uint8_t  kDt2wExtSubcmd         = 0x01u;

// TB323FU (SM8850P / Kaanapali) NT36536 IRQ GPIO 158 -> PDC pin 104 -> GIC SPI 615 -> INTID 647.
constexpr uint32_t kDt2wIrqGpio           = 158u;
constexpr uint32_t kDt2wPdcPin            = 104u;
constexpr uint32_t kDt2wPdcRangeBasePin   = 98u;    // 0x62
constexpr uint32_t kDt2wPdcRangeGicSpi    = 609u;   // 0x261
constexpr uint32_t kDt2wGicSpi            = kDt2wPdcRangeGicSpi + (kDt2wPdcPin - kDt2wPdcRangeBasePin);
constexpr uint32_t kDt2wGicIntid          = 32u + kDt2wGicSpi;  // 647

// Per-suspend storm limit: after 32 consecutive non-double-tap frames (recovery,
// bad checksum, SPI error, or other gesture IDs), disarm DT2W for the remainder
// of that sleep without ever touching power-key wake (GIC INTID 778).
constexpr uint32_t kDt2wStormLimit        = 32u;

// QUP GPI event ring register offset (matches Linux drivers/dma/qcom/gpi.c:
// GPI_EV_CH_E_CNTXT_4_OFFS = base + 0x10 = Event Ring RP; +0x20 is INT_MOD!).
constexpr uint32_t kGpiEvRpRegOff         = 0x10u;
constexpr uint32_t kGpiTreBytes           = 16u;
constexpr uint32_t kGpiMaxChannels        = 2u;
// Total wall-clock budget across TX + RX during sleepBootWait() with DAIF.I=1.
constexpr uint32_t kDt2wWakePollBudgetMs  = 20u;

static_assert(kDt2wGicSpi == 615u, "TB323FU touch PDC pin 104 must map to GIC SPI 615");
static_assert(kDt2wGicIntid == 647u, "TB323FU touch wake GIC INTID must be 647");
static_assert(kGpiEvRpRegOff == 0x10u, "GPI event ring RP register offset must be +0x10");

// Overflow-safe validation that hardware event ring RP lies inside
// [evBaseLo, evBaseLo + ringLen * 16) and is 16-byte aligned.
constexpr bool gpiValidateEvRp(uint32_t hwRp, uint32_t evBaseLo, uint32_t ringLen,
                               uint32_t *outIdx = nullptr)
{
    if (ringLen == 0u || ringLen > (UINT32_MAX / kGpiTreBytes)) {
        return false;
    }
    const uint32_t ringBytes = ringLen * kGpiTreBytes;
    if (evBaseLo > UINT32_MAX - ringBytes) {
        return false;
    }
    if (hwRp < evBaseLo || hwRp >= evBaseLo + ringBytes) {
        return false;
    }
    const uint32_t delta = hwRp - evBaseLo;
    if ((delta & (kGpiTreBytes - 1u)) != 0u) {
        return false;
    }
    if (outIdx) {
        *outIdx = delta / kGpiTreBytes;
    }
    return true;
}

enum class GpiEventKind : uint8_t {
    Ignore = 0,
    Complete = 1,
    Error = 2,
};

struct GpiEventDecoded {
    GpiEventKind kind;
    uint32_t ch;
    uint32_t type;
    uint32_t code;
};

// Shared zero-log GPI event entry classifier used by both normal and sleep-poll paths.
constexpr GpiEventDecoded gpiDecodeEvent(uint32_t d2, uint32_t d3)
{
    const uint32_t code = (d2 >> 24) & 0xffu;
    const uint32_t type = (d3 >> 16) & 0xffu;
    const uint32_t ch = (d3 >> 24) & 0xffu;
    if (code == 16u || type == 0xffu || ch >= kGpiMaxChannels) {
        return {GpiEventKind::Error, ch, type, code};
    }
    if (type == 0x22u && code == 2u) {
        return {GpiEventKind::Complete, ch, type, code};
    }
    if (type == 0x40u) {
        return {GpiEventKind::Error, ch, type, code};
    }
    return {GpiEventKind::Ignore, ch, type, code};
}

// DT2W on TB323FU is strictly restricted to GPI DMA mode (non-GPI GENI FIFO has a
// 500 ms spin loop with no 20 ms wall-clock deadline).
constexpr bool canArmDt2w(bool dt2wBootEnabled, bool touchActive, bool useGpiDma)
{
    return dt2wBootEnabled && touchActive && useGpiDma;
}

constexpr bool dt2wSleepTransferAllowed(bool useGpiDma)
{
    return useGpiDma;
}

// Quiesces GPI TX/RX channels and the event ring into state 0 (DISABLED) BEFORE
// DMA ring memory is zeroed or re-initialized (P0-4). If any STOP, RESET, or
// DE_ALLOC command fails, returns false immediately so the caller MUST NOT zero
// or reuse DMA memory while a channel could still be running.
template <typename ReadStateFn, typename RunCmdFn>
bool gpiQuiesceRingsForReset(ReadStateFn &&readState, RunCmdFn &&runCmd,
                             uint32_t ch0Off, uint32_t ch1Off, uint32_t evOff,
                             unsigned *outFailedStage = nullptr)
{
    if (outFailedStage) {
        *outFailedStage = 0u;
    }
    for (unsigned k = 0u; k < 2u; ++k) {
        const uint32_t ch = k ? ch1Off : ch0Off;
        if (readState(ch) == 2u) {
            if (!runCmd(0x08u, (2u << 24) | k, ch, 3u)) {
                if (outFailedStage) *outFailedStage = 1u + k;
                return false;
            }
        }
        if (readState(ch) != 0u) {
            if (!runCmd(0x08u, (9u << 24) | k, ch, 1u)) {
                if (outFailedStage) *outFailedStage = 3u + k;
                return false;
            }
            if (!runCmd(0x08u, (10u << 24) | k, ch, 0u)) {
                if (outFailedStage) *outFailedStage = 5u + k;
                return false;
            }
        }
    }
    if (readState(evOff) != 0u) {
        if (!runCmd(0x10u, 9u << 24, evOff, 1u)) {
            if (outFailedStage) *outFailedStage = 7u;
            return false;
        }
        if (!runCmd(0x10u, 10u << 24, evOff, 0u)) {
            if (outFailedStage) *outFailedStage = 8u;
            return false;
        }
    }
    if (readState(ch0Off) != 0u || readState(ch1Off) != 0u || readState(evOff) != 0u) {
        if (outFailedStage) *outFailedStage = 9u;
        return false;
    }
    return true;
}

enum class GestureKind : uint8_t {
    InvalidLen = 0,
    Recovery,
    BadChecksum,
    Other,
    DoubleTap,
};

constexpr GestureKind classifyGestureFrame(const uint8_t *frame, unsigned len, uint8_t *outGid = nullptr)
{
    if (outGid) {
        *outGid = 0u;
    }
    if (!frame || len < kDt2wGestureFrameBytes) {
        return GestureKind::InvalidLen;
    }

    bool allRecovery = true;
    for (unsigned i = 0u; i < kDt2wRecoveryPrefix; ++i) {
        if (frame[i] != kDt2wRecoveryByte) {
            allRecovery = false;
            break;
        }
    }
    if (allRecovery) {
        return GestureKind::Recovery;
    }

    uint8_t sum = 0u;
    for (unsigned i = 0u; i < kDt2wGestureFrameBytes; ++i) {
        sum = static_cast<uint8_t>(sum + frame[i]);
    }
    if (sum != 0u) {
        return GestureKind::BadChecksum;
    }

    uint8_t gid = static_cast<uint8_t>(frame[0] >> 3);
    if (gid == kDt2wGidExtended && frame[1] == kDt2wExtSubcmd) {
        gid = frame[2];
    }
    if (outGid) {
        *outGid = gid;
    }
    return (gid == kDt2wGidDoubleClick) ? GestureKind::DoubleTap : GestureKind::Other;
}

constexpr bool isDoubleTapGesture(const uint8_t *frame, unsigned len, uint8_t *outGid = nullptr)
{
    return classifyGestureFrame(frame, len, outGid) == GestureKind::DoubleTap;
}

// Trivially zero-initialized POD storm guard + telemetry for s2idle DT2W.
struct Dt2wStormGuard {
    uint32_t ignoredStreak;
    uint32_t tripped;
    uint32_t wakes;
    uint32_t ignored;
    uint32_t storms;

    void resetForSleep()
    {
        ignoredStreak = 0u;
        tripped = 0u;
    }

    // Returns:
    //   +1 : verified DoubleTap -> wake the system
    //    0 : ignored non-double-tap -> stay asleep
    //   -1 : storm threshold reached -> disarm DT2W for rest of this sleep (keep power-key 778!)
    int evaluate(GestureKind kind)
    {
        if (kind == GestureKind::DoubleTap) {
            ignoredStreak = 0u;
            ++wakes;
            return 1;
        }
        ++ignored;
        if (tripped != 0u) {
            return -1;
        }
        if (++ignoredStreak >= kDt2wStormLimit) {
            tripped = 1u;
            ++storms;
            return -1;
        }
        return 0;
    }

    int recordSpiError()
    {
        return evaluate(GestureKind::InvalidLen);
    }
};

enum Dt2wPhase : uint32_t {
    Dt2wPhaseDisabled  = 0u,
    Dt2wPhaseIdle      = 1u,
    Dt2wPhaseArmed     = 2u,
    Dt2wPhaseWoken     = 3u,
    Dt2wPhaseTripped   = 4u,
    Dt2wPhaseReloading = 5u,
};

// Trivially zero-initialized POD lifecycle state machine for opt-in baldur-dt2w=1.
struct Dt2wStateMachine {
    uint32_t enabled;
    uint32_t phase;
    uint32_t reloads;
    volatile uint32_t needsRecovery;   // sticky once 0x13 is sent; cleared ONLY on verified FW ready
    volatile uint32_t ringNeedsReset;  // set on first sleep GPI timeout/error; cleared after ring reset
    Dt2wStormGuard storm;

    void configure(bool enable)
    {
        enabled = enable ? 1u : 0u;
        phase = enable ? Dt2wPhaseIdle : Dt2wPhaseDisabled;
        __atomic_store_n(&needsRecovery, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&ringNeedsReset, 0u, __ATOMIC_RELEASE);
        storm.resetForSleep();
    }

    bool isEnabled() const { return enabled != 0u; }
    bool isArmed() const
    {
        return enabled != 0u &&
               __atomic_load_n(&phase, __ATOMIC_ACQUIRE) == Dt2wPhaseArmed &&
               __atomic_load_n(&ringNeedsReset, __ATOMIC_ACQUIRE) == 0u;
    }

    bool needsFirmwareRecovery() const
    {
        return __atomic_load_n(&needsRecovery, __ATOMIC_ACQUIRE) != 0u;
    }

    bool needsRingReset() const
    {
        return __atomic_load_n(&ringNeedsReset, __ATOMIC_ACQUIRE) != 0u;
    }

    void markNeedsRecovery()
    {
        __atomic_store_n(&needsRecovery, 1u, __ATOMIC_RELEASE);
    }

    void markRingNeedsReset()
    {
        __atomic_store_n(&ringNeedsReset, 1u, __ATOMIC_RELEASE);
    }

    // GPI-gated two-step WillSleep arming: fails closed without sending 0x13 or
    // marking needsRecovery if SPI is not running in GPI DMA mode.
    template <typename SendWakeCmdFn, typename SetPageFn>
    bool enterSleepTwoStepGpi(bool useGpiDma, SendWakeCmdFn &&sendWakeCmd, SetPageFn &&setPage)
    {
        if (!useGpiDma) {
            __atomic_store_n(&phase, isEnabled() ? Dt2wPhaseIdle : Dt2wPhaseDisabled, __ATOMIC_RELEASE);
            return false;
        }
        return enterSleepTwoStep(sendWakeCmd, setPage);
    }

    // Two-step WillSleep arming: marks needsRecovery=1 IMMEDIATELY right when
    // sending 0x13 (before any page-select that might fail!), so a failed
    // page-select after 0x13 can NEVER skip firmware recovery on exit.
    template <typename SendWakeCmdFn, typename SetPageFn>
    bool enterSleepTwoStep(SendWakeCmdFn &&sendWakeCmd, SetPageFn &&setPage)
    {
        if (!isEnabled()) {
            __atomic_store_n(&phase, Dt2wPhaseDisabled, __ATOMIC_RELEASE);
            return false;
        }
        if (needsFirmwareRecovery() || needsRingReset()) {
            __atomic_store_n(&phase, Dt2wPhaseIdle, __ATOMIC_RELEASE);
            return false;
        }
        storm.resetForSleep();
        markNeedsRecovery();
        if (!sendWakeCmd()) {
            __atomic_store_n(&phase, Dt2wPhaseIdle, __ATOMIC_RELEASE);
            return false;
        }
        if (!setPage()) {
            __atomic_store_n(&phase, Dt2wPhaseIdle, __ATOMIC_RELEASE);
            return false;
        }
        __atomic_store_n(&phase, Dt2wPhaseArmed, __ATOMIC_RELEASE);
        return true;
    }

    // Single-callback convenience wrapper (marks needsRecovery right before sendGestureCmd).
    template <typename SendCmdFn>
    bool enterSleep(SendCmdFn &&sendGestureCmd)
    {
        if (!isEnabled()) {
            __atomic_store_n(&phase, Dt2wPhaseDisabled, __ATOMIC_RELEASE);
            return false;
        }
        storm.resetForSleep();
        markNeedsRecovery();
        if (!sendGestureCmd()) {
            __atomic_store_n(&phase, Dt2wPhaseIdle, __ATOMIC_RELEASE);
            return false;
        }
        __atomic_store_n(&phase, Dt2wPhaseArmed, __ATOMIC_RELEASE);
        return true;
    }

    // Called during sleepBootWait() on first GPI timeout or ring error:
    // immediately disables DT2W for the rest of this sleep cycle (returning -1)
    // and sets ringNeedsReset=1 so touchWorker resets the GPI ring + checks SPI
    // clocks on wake before resuming normal touch.
    int onSleepSpiTimeout(GestureKind *outKind = nullptr, uint8_t *outGid = nullptr)
    {
        if (outKind) *outKind = GestureKind::InvalidLen;
        if (outGid) *outGid = 0u;
        if (!isArmed()) {
            return 0;
        }
        markRingNeedsReset();
        ++storm.ignored;
        if (storm.tripped == 0u) {
            storm.tripped = 1u;
            ++storm.storms;
        }
        __atomic_store_n(&phase, Dt2wPhaseTripped, __ATOMIC_RELEASE);
        return -1;
    }

    // Called during sleepBootWait() on GIC INTID 647.
    // Returns +1 (wake), 0 (ignore), or -1 (storm/timeout -> caller disarms PDC pin 104 + INTID 647).
    int onSleepFrame(const uint8_t *frame, unsigned len, bool spiOk,
                     GestureKind *outKind = nullptr, uint8_t *outGid = nullptr)
    {
        if (!isArmed()) {
            if (outKind) *outKind = GestureKind::InvalidLen;
            if (outGid) *outGid = 0u;
            return 0;
        }
        if (!spiOk) {
            if (outKind) *outKind = GestureKind::InvalidLen;
            if (outGid) *outGid = 0u;
            const int rc = storm.recordSpiError();
            if (rc < 0) {
                __atomic_store_n(&phase, Dt2wPhaseTripped, __ATOMIC_RELEASE);
            }
            return rc;
        }
        uint8_t gid = 0u;
        const GestureKind kind = classifyGestureFrame(frame, len, &gid);
        if (outKind) *outKind = kind;
        if (outGid) *outGid = gid;
        const int rc = storm.evaluate(kind);
        if (rc > 0) {
            __atomic_store_n(&phase, Dt2wPhaseWoken, __ATOMIC_RELEASE);
        } else if (rc < 0) {
            __atomic_store_n(&phase, Dt2wPhaseTripped, __ATOMIC_RELEASE);
        }
        return rc;
    }

    // Called on HasPoweredOn, WillNotSleep, or failed arm exit. Returns true if
    // NT36536 firmware recovery is needed to leave 0x13 mode cleanly.
    bool exitSleep()
    {
        if (!isEnabled()) {
            __atomic_store_n(&phase, Dt2wPhaseDisabled, __ATOMIC_RELEASE);
            return false;
        }
        const uint32_t cur = __atomic_load_n(&phase, __ATOMIC_ACQUIRE);
        const bool needReload = (needsFirmwareRecovery() ||
                                 cur == Dt2wPhaseArmed ||
                                 cur == Dt2wPhaseWoken ||
                                 cur == Dt2wPhaseTripped);
        __atomic_store_n(&phase, needReload ? Dt2wPhaseReloading : Dt2wPhaseIdle, __ATOMIC_RELEASE);
        return needReload;
    }

    void completeRingReset(bool ok)
    {
        if (ok) {
            __atomic_store_n(&ringNeedsReset, 0u, __ATOMIC_RELEASE);
        }
    }

    // Clears needsRecovery ONLY when verified firmware reload / readiness succeeded.
    // A failed firmware upload NEVER has its recovery flag cleared by a fallback page-select!
    void completeReload(bool fwReadyOk)
    {
        if (!isEnabled()) {
            __atomic_store_n(&phase, Dt2wPhaseDisabled, __ATOMIC_RELEASE);
            return;
        }
        if (fwReadyOk) {
            ++reloads;
            __atomic_store_n(&needsRecovery, 0u, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&phase, Dt2wPhaseIdle, __ATOMIC_RELEASE);
    }
};

// Monotonic generation-based sleep-park handshake between WillSleep/HasPoweredOn
// and touchWorker. Eliminates 20 ms cancel+re-enter misses and 200 ms timeout
// without worker exit confirmation.
struct Dt2wParkHandshake {
    volatile uint32_t seq;
    volatile uint32_t activeReqGen;
    volatile uint32_t workerSeenGen;
    volatile uint32_t workerParkedGen;
    volatile uint32_t workerParkResult;  // 0=pending, 1=armed, 2=failed
    volatile uint32_t workerExitedGen;

    uint32_t beginRequest()
    {
        uint32_t g = __atomic_add_fetch(&seq, 1u, __ATOMIC_SEQ_CST);
        if (g == 0u) {
            g = __atomic_add_fetch(&seq, 1u, __ATOMIC_SEQ_CST);
        }
        __atomic_store_n(&workerParkResult, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&activeReqGen, g, __ATOMIC_SEQ_CST);
        return g;
    }

    // Returns 0 (pending), 1 (parked & armed), 2 (parked & failed).
    uint32_t pollParked(uint32_t gen) const
    {
        if (__atomic_load_n(&workerParkedGen, __ATOMIC_ACQUIRE) != gen) {
            return 0u;
        }
        return __atomic_load_n(&workerParkResult, __ATOMIC_ACQUIRE);
    }

    void cancelRequest(uint32_t gen)
    {
        uint32_t expected = gen;
        (void)__atomic_compare_exchange_n(&activeReqGen, &expected, 0u, false,
                                          __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
    }

    bool releaseAny()
    {
        return __atomic_exchange_n(&activeReqGen, 0u, __ATOMIC_SEQ_CST) != 0u;
    }

    bool isWorkerClearedOf(uint32_t gen) const
    {
        const uint32_t seen = __atomic_load_n(&workerSeenGen, __ATOMIC_SEQ_CST);
        if (seen != gen) {
            return true;
        }
        return __atomic_load_n(&workerExitedGen, __ATOMIC_ACQUIRE) == gen;
    }

    bool isParkedAndArmed() const
    {
        const uint32_t req = __atomic_load_n(&activeReqGen, __ATOMIC_ACQUIRE);
        if (req == 0u) {
            return false;
        }
        return (__atomic_load_n(&workerParkedGen, __ATOMIC_ACQUIRE) == req) &&
               (__atomic_load_n(&workerParkResult, __ATOMIC_ACQUIRE) == 1u);
    }

    uint32_t workerClaimRequest()
    {
        const uint32_t req = __atomic_load_n(&activeReqGen, __ATOMIC_SEQ_CST);
        if (req == 0u || req == __atomic_load_n(&workerExitedGen, __ATOMIC_ACQUIRE)) {
            return 0u;
        }
        __atomic_store_n(&workerSeenGen, req, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&activeReqGen, __ATOMIC_SEQ_CST) != req) {
            __atomic_store_n(&workerExitedGen, req, __ATOMIC_RELEASE);
            return 0u;
        }
        return req;
    }

    void workerPublishParked(uint32_t gen, bool armed)
    {
        __atomic_store_n(&workerParkResult, armed ? 1u : 2u, __ATOMIC_RELEASE);
        __atomic_store_n(&workerParkedGen, gen, __ATOMIC_RELEASE);
    }

    bool workerShouldStayParked(uint32_t gen) const
    {
        return __atomic_load_n(&activeReqGen, __ATOMIC_ACQUIRE) == gen;
    }

    void workerMarkExited(uint32_t gen)
    {
        __atomic_store_n(&workerExitedGen, gen, __ATOMIC_RELEASE);
    }
};

// True when the touch worker is actually parked in 0x13 gesture mode AND the
// DT2W state machine is still armed (not storm-tripped and no GPI ring reset
// pending). BaldurSleep uses this on the DarkWake -> Maintenance Sleep re-entry
// to re-arm only the PDC/GIC hardware without parking NT36536 a second time.
// A parked-but-tripped worker returns false so the full path re-runs recovery.
inline bool dt2wParkedArmed(const Dt2wParkHandshake &park, const Dt2wStateMachine &state)
{
    return park.isParkedAndArmed() && state.isArmed();
}

}  // namespace baldurtouch
