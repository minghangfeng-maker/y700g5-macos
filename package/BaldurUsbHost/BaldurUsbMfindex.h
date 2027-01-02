// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure xHCI MFINDEX MMIO read-timeout override policy for TB323FU (SM8850P).
//
// On Lenovo Legion Tab Y700 Gen 5 (TB323FU), a completed 32-bit MFINDEX read at
// RTSOFF (0x1000) took 787 us, exceeding XNU's 500 us MMIO timeout panic limit
// (juniorWee @ 337f742c). When RTSOFF matches the TB323FU layout, grant a 1 ms
// read limit to ONLY that 32-bit register (writes and all other registers keep
// XNU's default timeout), and remove the override cleanly on failed startup or
// host teardown.
//
// Pure header with zero kernel dependencies so host ASan/UBSan tests compile it directly.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace baldur_usb {

constexpr uint32_t kXhciMfindexOffset   = 0x1000u;
constexpr size_t   kXhciMfindexSize     = sizeof(uint32_t);
constexpr uint32_t kXhciMfindexReadUs   = 1000u;
constexpr uint32_t kXhciMfindexWriteUs  = 0u;
constexpr uint32_t kXhciRuntimeMinBytes = 0x80u;

// Overflow-safe check that a sub-window [baseOff + relOff, baseOff + relOff + len) fits in mmioLen.
constexpr bool mmioSubrangeInWindow(uint32_t baseOff, uint32_t relOff, uint32_t len, uint32_t mmioLen)
{
    return baseOff <= mmioLen &&
           relOff <= (mmioLen - baseOff) &&
           len <= (mmioLen - baseOff - relOff);
}

// Overflow-safe check that RTSOFF is 32-byte aligned, non-zero, and fits inside the xHCI window.
constexpr bool rtsoffInWindow(uint32_t rtsoff, uint32_t windowBytes)
{
    return rtsoff != 0u &&
           (rtsoff & 0x1fu) == 0u &&
           windowBytes >= kXhciRuntimeMinBytes &&
           rtsoff <= (windowBytes - kXhciRuntimeMinBytes);
}

// True only when RTSOFF matches TB323FU's verified 0x1000 layout within the mapped xHCI window.
constexpr bool mfindexMatchesTb323fu(uint32_t rtsoff, uint32_t windowBytes)
{
    return rtsoffInWindow(rtsoff, windowBytes) && rtsoff == kXhciMfindexOffset;
}

// Trivially zero-initialized POD guard tracking whether the 32-bit MFINDEX timeout override is active.
// active states: 0 = inactive, 1 = active, 2 = reset in progress (prevents concurrent double-reset).
struct MfindexTimeoutState {
    uint32_t active;
    uint32_t applyErrors;
    uint32_t resetErrors;

    bool isActive() const
    {
        return __atomic_load_n(&active, __ATOMIC_ACQUIRE) == 1u;
    }

    template <typename IncreaseFn>
    int apply(uint64_t corePa, uint32_t rtsoff, uint32_t windowBytes, IncreaseFn &&increaseFn)
    {
        if (!mfindexMatchesTb323fu(rtsoff, windowBytes) ||
            __atomic_load_n(&active, __ATOMIC_ACQUIRE) != 0u) {
            return 0;
        }
        const int err = increaseFn(corePa + kXhciMfindexOffset,
                                   kXhciMfindexSize,
                                   kXhciMfindexReadUs,
                                   kXhciMfindexWriteUs);
        if (err != 0) {
            __atomic_fetch_add(&applyErrors, 1u, __ATOMIC_RELAXED);
            return err;
        }
        __atomic_store_n(&active, 1u, __ATOMIC_RELEASE);
        return 0;
    }

    template <typename ResetFn>
    int reset(uint64_t corePa, ResetFn &&resetFn)
    {
        uint32_t expected = 1u;
        if (!__atomic_compare_exchange_n(&active, &expected, 2u, false,
                                         __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            return 0;
        }
        const int err = resetFn(corePa + kXhciMfindexOffset, kXhciMfindexSize);
        if (err != 0) {
            __atomic_fetch_add(&resetErrors, 1u, __ATOMIC_RELAXED);
            __atomic_store_n(&active, 1u, __ATOMIC_RELEASE);
            return err;
        }
        __atomic_store_n(&active, 0u, __ATOMIC_RELEASE);
        return 0;
    }
};

// Coordinates clean exit of runPortWatchLoop() BEFORE ml_io_reset_timeouts_phys() teardown.
struct MonitorStopState {
    volatile uint32_t stopRequested;
    volatile uint32_t running;
    volatile uint32_t exited;

    bool isStopRequested() const
    {
        return __atomic_load_n(&stopRequested, __ATOMIC_SEQ_CST) != 0u;
    }

    // Monitor thread entry: returns false if stop was already requested before loop start.
    bool enterMonitor()
    {
        __atomic_store_n(&running, 1u, __ATOMIC_SEQ_CST);
        if (isStopRequested()) {
            __atomic_store_n(&running, 0u, __ATOMIC_SEQ_CST);
            __atomic_store_n(&exited, 1u, __ATOMIC_RELEASE);
            return false;
        }
        return true;
    }

    void leaveMonitor()
    {
        __atomic_store_n(&running, 0u, __ATOMIC_SEQ_CST);
        __atomic_store_n(&exited, 1u, __ATOMIC_RELEASE);
    }

    // Monitor exit path (P1-9): runs strictly AFTER the monitor's last MMIO
    // access and BEFORE leaveMonitor(). If stop was requested, executes resetFn
    // (CAS-guarded in MfindexTimeoutState::reset so it runs at most once).
    template <typename ResetFn>
    void finishMonitorAndResetIfStopped(ResetFn &&resetFn)
    {
        if (isStopRequested()) {
            resetFn();
        }
        leaveMonitor();
    }

    bool isIdle() const
    {
        return __atomic_load_n(&running, __ATOMIC_SEQ_CST) == 0u;
    }

    // Teardown side: signals stop and waits boundedly until monitor loop has exited.
    template <typename WaitStepFn>
    bool stopAndWait(unsigned maxSteps, WaitStepFn &&waitStep)
    {
        __atomic_store_n(&stopRequested, 1u, __ATOMIC_SEQ_CST);
        for (unsigned i = 0u; i < maxSteps; ++i) {
            if (isIdle()) {
                return true;
            }
            waitStep();
        }
        return isIdle();
    }

    // Teardown side (P1-9): signals stop, waits boundedly, and ONLY invokes
    // resetFn() if the monitor is confirmed idle. On timeout, skips resetFn()
    // so the monitor thread's own finishMonitorAndResetIfStopped() performs the
    // single CAS-guarded reset strictly AFTER its final MMIO access!
    template <typename WaitStepFn, typename ResetFn>
    bool stopAndResetIfIdle(unsigned maxSteps, WaitStepFn &&waitStep, ResetFn &&resetFn)
    {
        const bool stopped = stopAndWait(maxSteps, waitStep);
        if (stopped) {
            resetFn();
        }
        return stopped;
    }
};

}  // namespace baldur_usb
