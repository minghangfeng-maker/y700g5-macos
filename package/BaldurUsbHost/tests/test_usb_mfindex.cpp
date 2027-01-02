// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit test for Y700 USB xHCI MFINDEX slow-read timeout override
// (juniorWee @ 337f742c -> package/BaldurUsbHost/BaldurUsbMfindex.h).
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <thread>

#include "BaldurUsbMfindex.h"

using namespace baldur_usb;

int main()
{
    constexpr uint64_t kDwc3Phys = 0x0a600000ull;
    constexpr uint32_t kWin = 0x8000u;

    // 1. RTSOFF bounds & overflow checks.
    assert(!rtsoffInWindow(0u, kWin));
    assert(!rtsoffInWindow(0x1004u, kWin));                       // unaligned
    assert(!rtsoffInWindow(kWin - 0x60u, kWin));                  // < 0x80 bytes remaining
    assert(!rtsoffInWindow(std::numeric_limits<uint32_t>::max() & ~0x1fu, kWin));  // overflow trap
    assert(!rtsoffInWindow(0x1000u, 0x40u));                      // window smaller than 0x80
    assert(rtsoffInWindow(0x1000u, kWin));
    assert(rtsoffInWindow(kWin - 0x80u, kWin));

    // 2. Only TB323FU layout (RTSOFF == 0x1000) gets the 1 ms MFINDEX override.
    assert(mfindexMatchesTb323fu(0x1000u, kWin));
    assert(!mfindexMatchesTb323fu(0x2000u, kWin));
    assert(!mfindexMatchesTb323fu(0x1000u, 0x1040u));
    assert(mfindexMatchesTb323fu(0x1000u, 0x1080u));

    // 3. Apply/reset lifecycle, exact register range (4 bytes, read=1000 us, write=0), idempotence.
    MfindexTimeoutState st = {};
    uint32_t incCalls = 0u, rstCalls = 0u;
    uint64_t lastPa = 0ull;
    size_t lastLen = 0u;
    uint32_t lastReadUs = 0u, lastWriteUs = 999u;
    int incRc = 0, rstRc = 0;

    auto incFn = [&](uint64_t pa, size_t len, uint32_t rUs, uint32_t wUs) -> int {
        ++incCalls;
        lastPa = pa;
        lastLen = len;
        lastReadUs = rUs;
        lastWriteUs = wUs;
        return incRc;
    };
    auto rstFn = [&](uint64_t pa, size_t len) -> int {
        ++rstCalls;
        lastPa = pa;
        lastLen = len;
        return rstRc;
    };

    // Non-matching RTSOFF is a strict no-op.
    assert(st.apply(kDwc3Phys, 0x2000u, kWin, incFn) == 0);
    assert(!st.isActive() && incCalls == 0u);

    // Failed XNU registration leaves active=0 and records error.
    incRc = -12;
    assert(st.apply(kDwc3Phys, 0x1000u, kWin, incFn) == -12);
    assert(!st.isActive() && incCalls == 1u && st.applyErrors == 1u);

    // Successful registration targets ONLY 32-bit MFINDEX at 0x0a601000 with 1000 us read / 0 write.
    incRc = 0;
    assert(st.apply(kDwc3Phys, 0x1000u, kWin, incFn) == 0);
    assert(st.isActive() && incCalls == 2u);
    assert(lastPa == kDwc3Phys + 0x1000ull);
    assert(lastLen == 4u);
    assert(lastReadUs == 1000u);
    assert(lastWriteUs == 0u);

    // Idempotent second apply does not double-register.
    assert(st.apply(kDwc3Phys, 0x1000u, kWin, incFn) == 0);
    assert(incCalls == 2u);

    // Failed reset keeps active=1 so teardown can retry.
    rstRc = -5;
    assert(st.reset(kDwc3Phys, rstFn) == -5);
    assert(st.isActive() && rstCalls == 1u && st.resetErrors == 1u);

    // Clean reset removes override for the exact 4-byte MFINDEX address.
    rstRc = 0;
    assert(st.reset(kDwc3Phys, rstFn) == 0);
    assert(!st.isActive() && rstCalls == 2u);
    assert(lastPa == kDwc3Phys + 0x1000ull && lastLen == 4u);

    // Second reset is a no-op.
    assert(st.reset(kDwc3Phys, rstFn) == 0);
    assert(rstCalls == 2u);

    // 4. P1-9: Overflow-safe MMIO subrange & RTSOFF wrap-around checks (0xffffffe0 + 0x40).
    constexpr uint32_t kDwc3Map = 0x10000u;
    assert(!rtsoffInWindow(0xffffffe0u, kWin));
    assert(!rtsoffInWindow(0xffffffe0u, kDwc3Map));
    assert(!mmioSubrangeInWindow(0xffffffe0u, 0x20u, 0x20u, kDwc3Map));
    assert(!mmioSubrangeInWindow(0x1000u, 0xffffffe0u, 0x20u, kDwc3Map));
    assert(!mmioSubrangeInWindow(0x1000u, 0x60u, 0xfffffff0u, kDwc3Map));
    assert(mmioSubrangeInWindow(0x1000u, 0x20u, 0x20u, kDwc3Map));
    assert(mmioSubrangeInWindow(0x1000u, 0x60u, 0x20u, kDwc3Map));
    assert(!mmioSubrangeInWindow(kDwc3Map - 0x20u, 0x20u, 0x20u, kDwc3Map));

    // 5. P1-9: MonitorStopState exits monitoring loop BEFORE ml_io_reset_timeouts_phys(),
    //    and concurrent MfindexTimeoutState::reset() calls never double-reset.
    {
        MonitorStopState mon = {};
        MfindexTimeoutState mst = {};
        std::atomic<uint32_t> resetCalls{0u};
        std::atomic<bool> monitorInside{false};
        std::atomic<bool> monitorExitedBeforeReset{false};

        assert(mst.apply(kDwc3Phys, 0x1000u, kWin,
                         [](uint64_t, size_t, uint32_t, uint32_t) { return 0; }) == 0);
        assert(mst.isActive());

        std::thread monTh([&]() {
            assert(mon.enterMonitor());
            monitorInside.store(true, std::memory_order_release);
            while (!mon.isStopRequested()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            mon.leaveMonitor();
        });

        while (!monitorInside.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        assert(!mon.isIdle());
        const bool stopped = mon.stopAndWait(200u, []() {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        });
        assert(stopped && mon.isIdle() && mon.exited == 1u);
        monitorExitedBeforeReset.store(mon.isIdle(), std::memory_order_release);
        assert(mst.reset(kDwc3Phys, [&](uint64_t, size_t) {
            assert(monitorExitedBeforeReset.load(std::memory_order_acquire));
            resetCalls.fetch_add(1u, std::memory_order_acq_rel);
            return 0;
        }) == 0);
        monTh.join();
        // Second concurrent/late reset (e.g., worker thread after stop()) is a strict no-op.
        assert(mst.reset(kDwc3Phys, [&](uint64_t, size_t) {
            resetCalls.fetch_add(1u, std::memory_order_acq_rel);
            return 0;
        }) == 0);
        assert(resetCalls.load() == 1u && !mst.isActive());
    }

    // 6. P1-9: enterMonitor() precedes the very first MMIO read — if stop() ran before
    //    runPortWatchLoop() entered, enterMonitor() returns false and ZERO MMIO reads occur!
    {
        MonitorStopState mon = {};
        MfindexTimeoutState mst = {};
        std::atomic<uint32_t> mmioReads{0u};
        std::atomic<uint32_t> resetCalls{0u};

        assert(mst.apply(kDwc3Phys, 0x1000u, kWin,
                         [](uint64_t, size_t, uint32_t, uint32_t) { return 0; }) == 0);
        // stop() runs BEFORE monitor thread enters runPortWatchLoop().
        const bool stopped = mon.stopAndResetIfIdle(
            10u, []() {},
            [&]() {
                assert(mst.reset(kDwc3Phys, [&](uint64_t, size_t) {
                    resetCalls.fetch_add(1u, std::memory_order_acq_rel);
                    return 0;
                }) == 0);
            });
        assert(stopped && resetCalls.load() == 1u && !mst.isActive());

        // Now monitor attempts to enter runPortWatchLoop(): MUST exit before first MMIO read!
        auto runMonitor = [&]() {
            if (!mon.enterMonitor()) {
                return;
            }
            mmioReads.fetch_add(1u, std::memory_order_acq_rel);  // first MMIO read
            mon.finishMonitorAndResetIfStopped([&]() {
                (void)mst.reset(kDwc3Phys, [&](uint64_t, size_t) {
                    resetCalls.fetch_add(1u, std::memory_order_acq_rel);
                    return 0;
                });
            });
        };
        runMonitor();
        assert(mmioReads.load() == 0u);
        assert(resetCalls.load() == 1u);
    }

    // 7. P1-9: When stopAndResetIfIdle() times out while monitor is still running, stop()
    //    MUST NOT reset MFINDEX timeout; monitor's own exit path performs the single
    //    CAS-guarded reset strictly AFTER its final MMIO read!
    {
        MonitorStopState mon = {};
        MfindexTimeoutState mst = {};
        std::atomic<bool> monitorInInitialMmio{false};
        std::atomic<bool> allowMonitorFinish{false};
        std::atomic<bool> finalMmioDone{false};
        std::atomic<uint32_t> resetCalls{0u};
        std::atomic<bool> resetObservedFinalMmioDone{false};

        assert(mst.apply(kDwc3Phys, 0x1000u, kWin,
                         [](uint64_t, size_t, uint32_t, uint32_t) { return 0; }) == 0);
        assert(mst.isActive());

        auto doReset = [&]() {
            assert(mst.reset(kDwc3Phys, [&](uint64_t, size_t) {
                resetObservedFinalMmioDone.store(finalMmioDone.load(std::memory_order_acquire),
                                                 std::memory_order_release);
                resetCalls.fetch_add(1u, std::memory_order_acq_rel);
                return 0;
            }) == 0);
        };

        std::thread monTh([&]() {
            assert(mon.enterMonitor());
            // Initial MMIO read happens INSIDE the monitored window!
            monitorInInitialMmio.store(true, std::memory_order_release);
            while (!allowMonitorFinish.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            // Final MMIO access completes BEFORE reset!
            finalMmioDone.store(true, std::memory_order_release);
            mon.finishMonitorAndResetIfStopped(doReset);
        });

        while (!monitorInInitialMmio.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        // stop() waits 10 short steps and times out while monitor is still running!
        const bool stopped = mon.stopAndResetIfIdle(
            10u,
            []() { std::this_thread::sleep_for(std::chrono::milliseconds(1)); },
            doReset);
        assert(!stopped);
        // CRITICAL: stop() MUST NOT have reset MFINDEX while monitor is still running!
        assert(resetCalls.load(std::memory_order_acquire) == 0u);
        assert(mst.isActive());

        // Now allow monitor to finish its final MMIO read and exit.
        allowMonitorFinish.store(true, std::memory_order_release);
        monTh.join();
        assert(mon.isIdle() && mon.exited == 1u);
        assert(resetCalls.load(std::memory_order_acquire) == 1u);
        assert(resetObservedFinalMmioDone.load(std::memory_order_acquire));
        assert(!mst.isActive());
    }

    // 8. P1-9: Normal stop (monitor exits within timeout) — both monitor exit and stop()
    //    invoke CAS-guarded reset, executing ml_io_reset_timeouts_phys() AT MOST ONCE!
    {
        MonitorStopState mon = {};
        MfindexTimeoutState mst = {};
        std::atomic<bool> entered{false};
        std::atomic<bool> finalMmioDone{false};
        std::atomic<uint32_t> resetCalls{0u};

        assert(mst.apply(kDwc3Phys, 0x1000u, kWin,
                         [](uint64_t, size_t, uint32_t, uint32_t) { return 0; }) == 0);
        auto doReset = [&]() {
            assert(mst.reset(kDwc3Phys, [&](uint64_t, size_t) {
                assert(finalMmioDone.load(std::memory_order_acquire));
                resetCalls.fetch_add(1u, std::memory_order_acq_rel);
                return 0;
            }) == 0);
        };

        std::thread monTh([&]() {
            assert(mon.enterMonitor());
            entered.store(true, std::memory_order_release);
            while (!mon.isStopRequested()) {
                std::this_thread::yield();
            }
            finalMmioDone.store(true, std::memory_order_release);
            mon.finishMonitorAndResetIfStopped(doReset);
        });

        while (!entered.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        const bool stopped = mon.stopAndResetIfIdle(
            200u,
            []() { std::this_thread::sleep_for(std::chrono::milliseconds(1)); },
            doReset);
        monTh.join();
        assert(stopped && mon.isIdle() && !mst.isActive());
        assert(resetCalls.load(std::memory_order_acquire) == 1u);
    }

    printf("PASS: test_usb_mfindex\n");
    return 0;
}
