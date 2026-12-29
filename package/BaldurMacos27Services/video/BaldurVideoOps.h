// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (SM8850P / Kaanapali) Iris VPU 4.0 portable error codes, steps, and bounded MMIO ops.
#pragma once
#include <stdint.h>
#include "BaldurVideoHw.h"

namespace baldurvideo {

struct Block {
  uint64_t base, bytes;
  const char *name;
};

constexpr Block kBlocks[] = {
  {BALDUR_GCC_VIDEO_BASE,  BALDUR_GCC_VIDEO_SIZE,  "gcc"},
  {BALDUR_VIDEO_CC_BASE,   BALDUR_VIDEO_CC_SIZE,   "videocc"},
  {BALDUR_VPU_BASE,        BALDUR_VPU_SIZE,        "iris"},
  {BALDUR_VIDEO_SMMU_BASE, BALDUR_VIDEO_SMMU_SIZE, "smmu"},
};

inline const char *blockOf(uint64_t pa, uint32_t *offset) {
  for (const Block &b : kBlocks) {
    if (pa >= b.base && pa < b.base + b.bytes) {
      *offset = uint32_t(pa - b.base);
      return b.name;
    }
  }
  *offset = uint32_t(pa);
  return "pa";
}

constexpr unsigned kWriteLogSlots = 256u;
struct WriteLog {
  uint64_t pa[kWriteLogSlots] = {};
  uint32_t value[kWriteLogSlots] = {};
  unsigned used = 0;
  uint32_t writes = 0, logged = 0, repeats = 0, overflow = 0;

  bool first(uint64_t a, uint32_t v) {
    for (unsigned i = 0; i < used; ++i)
      if (pa[i] == a && value[i] == v) return false;
    if (used < kWriteLogSlots) {
      pa[used] = a;
      value[used++] = v;
    } else {
      ++overflow;
    }
    return true;
  }
};

template <class Hw>
class Ops {
 public:
  Ops(Hw &hwRef, WriteLog &logRef) : hw(hwRef), log(logRef) {}
  Hw &hw;
  WriteLog &log;
  uint32_t reads = 0, polls = 0, timeouts = 0;

  uint32_t rd(uint64_t pa) {
    ++reads;
    return hw.rd(pa);
  }
  void wr(uint64_t pa, uint32_t v, const char *what) {
    ++log.writes;
    if (log.first(pa, v)) {
      ++log.logged;
      uint32_t off = 0;
      const char *b = blockOf(pa, &off);
      hw.note("write %s+%#x = %08x (%s)", b, off, v, what);
    } else {
      ++log.repeats;
    }
    hw.wr(pa, v);
  }
  uint32_t update(uint64_t pa, uint32_t mask, uint32_t value, const char *what) {
    const uint32_t old = rd(pa), want = (old & ~mask) | (value & mask);
    if (want != old) wr(pa, want, what);
    return want;
  }
  uint32_t set(uint64_t pa, uint32_t bits, const char *what) { return update(pa, bits, bits, what); }
  uint32_t clear(uint64_t pa, uint32_t bits, const char *what) { return update(pa, bits, 0, what); }

  template <class Ok>
  bool pollFor(uint64_t pa, Ok ok, uint32_t timeoutUs, uint32_t stepUs, uint32_t *last = nullptr) {
    ++polls;
    const uint32_t tries = stepUs ? timeoutUs / stepUs : 0u;
    uint32_t v = 0;
    for (uint32_t i = 0;; ++i) {
      v = rd(pa);
      if (ok(v)) {
        if (last) *last = v;
        return true;
      }
      if (i >= tries) break;
      hw.delayUs(stepUs);
    }
    ++timeouts;
    if (last) *last = v;
    return false;
  }
  bool poll(uint64_t pa, uint32_t mask, uint32_t want, uint32_t timeoutUs, uint32_t stepUs, uint32_t *last = nullptr) {
    return pollFor(pa, [mask, want](uint32_t v) { return (v & mask) == want; }, timeoutUs, stepUs, last);
  }
};

enum Step : int {
  kStepRails = 10, kStepBus = 11, kStepGcc = 12, kStepCcInit = 13, kStepCtrlGdsc = 14, kStepCtrlClocks = 15,
  kStepCodecGdsc = 16, kStepCodecClocks = 17, kStepPreset = 18, kStepReadout = 19, kStepCodecOff = 20,
  kStepCtrlOff = 21, kStepOffCheck = 22, kStepVotesOff = 23,
  kStepFwFile = 30, kStepFwPin = 31, kStepFwParse = 32, kStepFwMeta = 33, kStepPasInit = 34, kStepPasMemSetup = 35,
  kStepPasSegments = 36, kStepPasAuth = 37, kStepMpVideoVar = 38, kStepPasShutdown = 39,
  kStepSmmuPlan = 40, kStepSmmuTables = 41, kStepSmmuRoute = 42, kStepQueues = 43, kStepBoot = 44,
  kStepCtrlStatus = 45, kStepHwMode = 46, kStepHfiSend = 47, kStepHfiWait = 48, kStepIdle = 49, kStepPcPrep = 50,
  kStepRemoteSuspend = 51, kStepCollapsed = 52, kStepResume = 53, kStepRemoteResume = 54, kStepReboot = 55,
  kStepPing = 56, kStepUnload = 57, kStepSmmuTeardown = 58, kStepDone = 59,
};

enum Error : int {
  kOk = 0,
  kErrStopped = -1,
  kErrArgument = -2,
  kErrRpmh = -3,
  kErrGcc = -4,
  kErrPll = -5,
  kErrRcg = -6,
  kErrDivider = -7,
  kErrBranch = -8,
  kErrGdsc = -9,
  kErrReadout = -10,
  kErrOffCheck = -11,
  kErrFwFile = -12,
  kErrFwPin = -13,
  kErrFwImage = -14,
  kErrNoMemory = -15,
  kErrScm = -16,
  kErrSmmu = -17,
  kErrBoot = -18,
  kErrHfi = -19,
  kErrHfiTimeout = -20,
  kErrSysError = -21,
  kErrPc = -22,
  kErrFault = -23,
  kErrWatchdog = -24,
  kErrBusy = -25,
};

inline const char *errorName(int e) {
  switch (e) {
  case kOk: return "ok";
  case kErrStopped: return "stopped on request";
  case kErrArgument: return "bad arguments";
  case kErrRpmh: return "RPMh vote failed";
  case kErrGcc: return "GCC video branch failed";
  case kErrPll: return "VIDEO_CC PLL did not lock";
  case kErrRcg: return "VIDEO_CC RCG update failed";
  case kErrDivider: return "VIDEO_CC divider mismatch";
  case kErrBranch: return "VIDEO_CC branch failed";
  case kErrGdsc: return "VIDEO_CC GDSC failed";
  case kErrReadout: return "core readout invalid";
  case kErrOffCheck: return "GDSC still powered after off";
  case kErrFwFile: return "vpu40_2v.mbn not found";
  case kErrFwPin: return "firmware hash mismatch";
  case kErrFwImage: return "firmware image invalid";
  case kErrNoMemory: return "no memory";
  case kErrScm: return "SCM call failed";
  case kErrSmmu: return "SMMU bank setup/sync failed";
  case kErrBoot: return "VPU CTRL_STATUS boot failed";
  case kErrHfi: return "malformed or failed HFI response";
  case kErrHfiTimeout: return "HFI response timed out";
  case kErrSysError: return "firmware system error";
  case kErrPc: return "power collapse did not complete";
  case kErrFault: return "SMMU fault on video streams";
  case kErrWatchdog: return "VPU watchdog fired";
  case kErrBusy: return "core session/MB/IOVA budget exhausted";
  }
  return "?";
}

} // namespace baldurvideo
