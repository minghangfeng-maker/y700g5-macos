// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure still-screen & dark-screen CPU boost suppression policy for BALDUR
// (TB323FU / SM8850P), inspired by simonpham @ 9c716e0d.
//
// Motivation:
//   On a mostly still screen (lock screen, desktop with blinking cursor, small
//   status-bar ticks), intermittent light GPU commits (gpuLight) can hold high
//   CPU boost floors (62% M-cluster / 40% P-cluster) for minutes even while
//   both CPU clusters are nearly idle (< 20%), costing ~0.7-0.8 W extra.
//
// Policy guarantees:
//   - Suppresses gpuLight floor and P-core balanced idle floor ONLY when
//     !bootBoost && !inputBoost && !gpuHeavy && profile != Performance AND
//     both CPU clusters remain below kStillCpuUtilThresh for kStillConfirmPolls
//     consecutive polls (or the internal panel is dark with no external display).
//   - Wakes IMMEDIATELY (0-poll latency) on any inputBoost, gpuHeavy,
//     bootBoost, performance profile, or either cluster >= kWakeCpuUtilThresh
//     so games, benchmarks, and scrolling receive full boost instantly.
//   - NEVER modifies thermal caps, effCap, TSENS validation, or SCMI v4 guards.
//
// Zero kernel headers so host ASan/UBSan tests compile this file directly.
#pragma once

#include <stdbool.h>
#include <stdint.h>

namespace baldur_cpufreq {

constexpr uint32_t kStillProfileBalanced    = 0u;
constexpr uint32_t kStillProfilePerformance = 1u;
constexpr uint32_t kStillProfilePowersave   = 2u;

constexpr uint32_t kStillCpuUtilThresh  = 20u;  // both clusters < 20% to enter/stay still
constexpr uint32_t kWakeCpuUtilThresh   = 25u;  // either cluster >= 25% exits still immediately
constexpr uint32_t kStillConfirmPolls   = 6u;   // ~100-300 ms quiet confirmation before suppressing

struct StillScreenDecision {
    bool stillActive;
    bool suppressGpuLight;
    bool suppressBalPMin;
    bool fastStepDown;
};

// Trivially zero-initialized POD tracker (zero __mod_init_func constructors).
struct StillScreenState {
    uint32_t quietStreak;
    uint32_t active;
    uint32_t suppressedPolls;

    void reset()
    {
        quietStreak = 0u;
        active = 0u;
    }

    StillScreenDecision step(bool featureEnabled,
                             uint32_t profile,
                             bool utilOk,
                             uint32_t util0,
                             uint32_t util1,
                             bool bootBoost,
                             bool inputBoost,
                             bool gpuHeavy,
                             bool panelDarkNoExt)
    {
        StillScreenDecision out = {};
        if (!featureEnabled || profile == kStillProfilePerformance ||
            bootBoost || inputBoost || gpuHeavy) {
            quietStreak = 0u;
            active = 0u;
            return out;
        }

        const uint32_t maxUtil = (util0 > util1) ? util0 : util1;
        if (!utilOk) {
            // Without CPU utilization data, only dark-screen (panel off, no ext display) qualifies.
            if (panelDarkNoExt) {
                active = 1u;
                ++suppressedPolls;
                out.stillActive = true;
                out.suppressGpuLight = true;
                out.suppressBalPMin = true;
                out.fastStepDown = true;
                return out;
            }
            quietStreak = 0u;
            active = 0u;
            return out;
        }

        if (maxUtil >= kWakeCpuUtilThresh) {
            quietStreak = 0u;
            active = 0u;
            return out;
        }

        if (panelDarkNoExt) {
            quietStreak = kStillConfirmPolls;
            active = 1u;
        } else if (maxUtil < kStillCpuUtilThresh) {
            if (quietStreak < kStillConfirmPolls) {
                ++quietStreak;
            }
            if (quietStreak >= kStillConfirmPolls) {
                active = 1u;
            }
        } else {
            // Hysteresis band [20..24%]: do not newly enter still-screen, keep current state.
            if (active == 0u) {
                quietStreak = 0u;
            }
        }

        if (active != 0u) {
            ++suppressedPolls;
            out.stillActive = true;
            out.suppressGpuLight = true;
            out.suppressBalPMin = true;
            out.fastStepDown = true;
        }
        return out;
    }
};

}  // namespace baldur_cpufreq
