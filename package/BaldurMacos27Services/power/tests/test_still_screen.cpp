// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit test for still-screen / dark-screen CPU boost suppression
// (simonpham @ 9c716e0d -> package/BaldurMacos27Services/power/BaldurStillScreen.h).
#include <cassert>
#include <cstdint>
#include <cstdio>

#include "BaldurStillScreen.h"

using namespace baldur_cpufreq;

int main()
{
    // 1. Lock screen / blinking cursor: both clusters < 20% for kStillConfirmPolls ->
    //    suppresses gpuLight and balPMinFloor, enables fastStepDown.
    {
        StillScreenState st = {};
        for (uint32_t i = 0u; i < kStillConfirmPolls - 1u; ++i) {
            const auto d = st.step(true, kStillProfileBalanced, true, 8u, 5u, false, false, false, false);
            assert(!d.stillActive && !d.suppressGpuLight && !d.suppressBalPMin && !d.fastStepDown);
        }
        const auto d = st.step(true, kStillProfileBalanced, true, 10u, 6u, false, false, false, false);
        assert(d.stillActive && d.suppressGpuLight && d.suppressBalPMin && d.fastStepDown);
        assert(st.suppressedPolls == 1u);

        // Hysteresis band (20..24%) stays in still-screen once entered.
        const auto h = st.step(true, kStillProfileBalanced, true, 22u, 14u, false, false, false, false);
        assert(h.stillActive && h.suppressGpuLight);

        // Real CPU work (>= 25%) wakes IMMEDIATELY (0-poll latency).
        const auto wake = st.step(true, kStillProfileBalanced, true, 26u, 10u, false, false, false, false);
        assert(!wake.stillActive && !wake.suppressGpuLight && !wake.suppressBalPMin && !wake.fastStepDown);
        assert(st.quietStreak == 0u);
    }

    // 2. Game / benchmark / user interaction wakes IMMEDIATELY on gpuHeavy, inputBoost, bootBoost, or Performance.
    {
        StillScreenState st = {};
        for (uint32_t i = 0u; i < kStillConfirmPolls; ++i) {
            (void)st.step(true, kStillProfileBalanced, true, 5u, 4u, false, false, false, false);
        }
        assert(st.active == 1u);

        // gpuHeavy clears immediately.
        auto d = st.step(true, kStillProfileBalanced, true, 10u, 8u, false, false, /*gpuHeavy=*/true, false);
        assert(!d.stillActive && !d.suppressGpuLight);

        // Re-enter still-screen, then inputBoost clears immediately.
        for (uint32_t i = 0u; i < kStillConfirmPolls; ++i) {
            (void)st.step(true, kStillProfileBalanced, true, 5u, 4u, false, false, false, false);
        }
        assert(st.active == 1u);
        d = st.step(true, kStillProfileBalanced, true, 5u, 4u, false, /*inputBoost=*/true, false, false);
        assert(!d.stillActive && !d.suppressGpuLight);

        // Performance profile never enters still-screen suppression.
        for (uint32_t i = 0u; i < 20u; ++i) {
            d = st.step(true, kStillProfilePerformance, true, 2u, 2u, false, false, false, true);
            assert(!d.stillActive && !d.suppressGpuLight);
        }

        // bootBoost never enters still-screen suppression.
        for (uint32_t i = 0u; i < 20u; ++i) {
            d = st.step(true, kStillProfileBalanced, true, 2u, 2u, /*bootBoost=*/true, false, false, true);
            assert(!d.stillActive && !d.suppressGpuLight);
        }
    }

    // 3. Dark screen (internal panel off, no external display): enters immediately even without utilOk,
    //    but STILL wakes immediately on real CPU load (>= 25%) or gpuHeavy.
    {
        StillScreenState st = {};
        auto d = st.step(true, kStillProfileBalanced, /*utilOk=*/false, 0u, 0u, false, false, false, /*panelDarkNoExt=*/true);
        assert(d.stillActive && d.suppressGpuLight && d.fastStepDown);

        // With utilOk=true and real background compile load (50%), must NOT suppress!
        d = st.step(true, kStillProfileBalanced, true, 50u, 15u, false, false, false, true);
        assert(!d.stillActive && !d.suppressGpuLight);
    }

    // 4. Opt-out baldur-still-screen=0: completely inert.
    {
        StillScreenState st = {};
        for (uint32_t i = 0u; i < 20u; ++i) {
            const auto d = st.step(/*featureEnabled=*/false, kStillProfileBalanced, true, 0u, 0u, false, false, false, true);
            assert(!d.stillActive && !d.suppressGpuLight && !d.suppressBalPMin && !d.fastStepDown);
        }
        assert(st.suppressedPolls == 0u);
    }

    printf("PASS: test_still_screen\n");
    return 0;
}
