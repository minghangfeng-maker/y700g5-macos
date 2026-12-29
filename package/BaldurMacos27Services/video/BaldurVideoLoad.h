// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (SM8850P / Kaanapali) Iris VPU 4.0 shared session admission & cycle budget.
// Aligned with Linux iris_platform_vpu3x.c (kaanapali_data, patch 0086) and iris_vpu_common.c:
//   num_vpp_pipe = 2, max_session_count = 16, max_core_mbpf = NUM_MBS_8K * 2,
//   max_core_mbps = ((8192 * 4352) / 256) * 60.
#pragma once
#include <stdint.h>
#include "BaldurVideoCaps.h"

namespace baldurvideo {
namespace vload {

constexpr unsigned kMaxSessions = 16u;
constexpr uint32_t kMaxCoreMbpf = caps::kMaxMbpf * 2u;
constexpr uint32_t kMaxCoreMbps = caps::kMaxMacroblocksPerSecond;
constexpr uint32_t kDefaultFps = 30u, kMaximumFps = 480u;
constexpr uint64_t kMbCyclesVpp = 200ull, kMbCyclesFw = 489583ull, kMbCyclesFwVpp = 66234ull;
constexpr uint64_t kPipes = caps::kNumVppPipes; // 2 VPP pipes on SM8850P Iris VPU 4.0
static_assert(kPipes == 2ull, "SM8850P Iris VPU 4.0 has 2 VPP pipes");
constexpr uint64_t kOneSecondUs = 1000000ull;

inline uint32_t mbpf(uint32_t width, uint32_t height) {
  return ((width + 15u) / 16u) * ((height + 15u) / 16u);
}

struct Demand {
  uint32_t kind = 0;
  unsigned kindLimit = kMaxSessions;
  uint32_t mbpf = 0, fps = 0, stage = 2;
  uint32_t maxInput = 0;
  bool decoder = false, measured = false;
  uint32_t counted = 0;
  uint64_t windowUs = 0;

  void queued(uint64_t nowUs, uint32_t bytes) {
    if (bytes > maxInput) maxInput = bytes;
    if (!decoder) return;
    if (!counted) windowUs = nowUs;
    ++counted;
    if (nowUs - windowUs < kOneSecondUs) return;
    fps = counted < kDefaultFps ? kDefaultFps : counted > kMaximumFps ? kMaximumFps : counted;
    measured = true;
    counted = 0;
  }

  uint64_t admittedMbps() const {
    return uint64_t(mbpf) * (decoder && !measured ? kDefaultFps : fps);
  }

  // iris_vpu3x_vpu4x_calculate_frequency() in Hz using kPipes = 2.
  uint64_t cycles() const {
    const uint64_t rate = fps, mbps = uint64_t(mbpf) * rate;
    uint64_t vpp = mbps * kMbCyclesVpp / kPipes;
    const uint64_t fwVpp = rate * kMbCyclesFwVpp;
    vpp += vpp / 20u > fwVpp ? vpp / 20u : fwVpp;
    vpp += vpp * 59u / 1000u;
    if (stage == 2u) vpp += vpp * 5u / 100u;
    uint64_t vsp = rate * maxInput * 8u / 2u;
    vsp = vsp * 21u / 20u;
    if (stage == 1u) vsp *= 3u;
    const uint64_t fw = rate * kMbCyclesFw;
    const uint64_t most = vpp > vsp ? vpp : vsp;
    return most > fw ? most : fw;
  }
};

enum class Admit : uint8_t { Ok, Sessions, Kind, Mbpf, Mbps };

struct Budget {
  const Demand *sessions[kMaxSessions] = {};
  unsigned count = 0;

  Admit admit(const Demand &d) const {
    if (count >= kMaxSessions) return Admit::Sessions;
    unsigned sameKind = 0;
    uint64_t frames = d.mbpf, rate = d.admittedMbps();
    for (unsigned i = 0; i < count; ++i) {
      frames += sessions[i]->mbpf;
      rate += sessions[i]->admittedMbps();
      if (sessions[i]->kind == d.kind) ++sameKind;
    }
    if (sameKind >= d.kindLimit) return Admit::Kind;
    if (frames > kMaxCoreMbpf) return Admit::Mbpf;
    if (rate > kMaxCoreMbps) return Admit::Mbps;
    return Admit::Ok;
  }

  bool add(const Demand *d) {
    if (count >= kMaxSessions) return false;
    sessions[count++] = d;
    return true;
  }

  void remove(const Demand *d) {
    for (unsigned i = 0; i < count; ++i) {
      if (sessions[i] == d) {
        sessions[i] = sessions[--count];
        sessions[count] = nullptr;
        return;
      }
    }
  }

  uint64_t cycles() const {
    uint64_t sum = 0;
    for (unsigned i = 0; i < count; ++i) sum += sessions[i]->cycles();
    return sum;
  }
};

// Open sessions table (iris core->instances), each with a boot-unique ID.
struct Sessions {
  enum Phase : uint8_t { Idle, Reserved, Running, Closing, Poisoned };
  struct Entry {
    uint32_t id = 0;
    Phase phase = Idle;
  };
  Entry entries[kMaxSessions] = {};
  uint32_t serial = 0;

  int acquire(uint32_t *s) {
    if (!s) return -22;
    for (auto &e : entries) {
      if (e.phase == Idle && serial < 0xffffu) {
        e.id = 0x56340000u | ++serial;
        e.phase = Reserved;
        *s = e.id;
        return 0;
      }
    }
    return -16;
  }

  int index(uint32_t s) const {
    for (unsigned i = 0; s && i < kMaxSessions; ++i)
      if (entries[i].id == s && (entries[i].phase == Reserved || entries[i].phase == Running))
        return int(i);
    return -1;
  }

  bool start(uint32_t s) {
    const int i = index(s);
    if (i < 0 || entries[i].phase != Reserved) return false;
    entries[i].phase = Running;
    return true;
  }

  int closing(uint32_t s, bool loans) {
    const int i = index(s);
    if (i < 0) return -22;
    if (loans) return -16;
    entries[i].phase = Closing;
    return 0;
  }

  void closed(uint32_t s, bool poisoned) {
    for (auto &e : entries) {
      if (s && e.id == s && e.phase == Closing) {
        e.phase = poisoned ? Poisoned : Idle;
        if (!poisoned) e.id = 0;
        return;
      }
    }
  }
};

} // namespace vload
} // namespace baldurvideo
