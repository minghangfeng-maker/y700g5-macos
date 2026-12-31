// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (SM8850P / Kaanapali) single-writer streaming frame ownership & credit ledger.
#pragma once
#include <stdint.h>

namespace baldurvideo {
namespace stream {

constexpr unsigned Credits = 8u, Inputs = 2u, Raws = 64u;
constexpr unsigned PublishedWindow = 4u;
constexpr uint32_t kFlagNoShow = 2u;

enum class FinishDecision { Schedule, Failed, BadState };

inline FinishDecision finishDecision(bool started, bool invalidating, bool failed,
                                     bool running, bool stopping, bool pending) {
  if (!started || invalidating) return FinishDecision::BadState;
  if (failed) return FinishDecision::Failed;
  return running && !stopping && !pending ? FinishDecision::Schedule : FinishDecision::BadState;
}

struct HeldReplyPlan {
  bool admit = false;
  int32_t error = 0;
  uint32_t info = 0;
};

inline HeldReplyPlan heldCleanupPlan(bool invalidated, int32_t decodeError) {
  if (invalidated) return {false, decodeError, 0u};
  return {true, 0, 1u};
}

enum class Phase : uint8_t { Free, Admitting, SyncQueued, Queued, Submitted, Picture, Delivering, Emitted };

struct Completion {
  static constexpr uint64_t SyncDeadlineMs = 8000u;
  uint64_t request = 0, deadline = 0;
  bool synchronous = false, emitAttempted = false, emitSent = false,
       acknowledged = false, replied = false, failed = false;

  void begin(uint32_t flags, uint64_t id, uint64_t now) {
    *this = Completion{};
    synchronous = !(flags & 1u);
    request = synchronous ? id : 0u;
    deadline = synchronous ? now + SyncDeadlineMs : 0u;
  }
  bool expired(uint64_t now) const { return synchronous && !replied && now >= deadline; }
  bool claimEmit() {
    if (emitAttempted || replied) return false;
    emitAttempted = true;
    return true;
  }
  void forgo() { emitAttempted = true; }
  void sent(bool ok) {
    emitSent = ok;
    if (!ok) failed = true;
  }
  bool needsErrorEmit() const { return !synchronous && !emitSent; }
  bool ack() {
    if (!emitSent || acknowledged || replied) return false;
    acknowledged = true;
    return true;
  }
  uint64_t claimReply(bool success, uint64_t now) {
    if (!synchronous || replied || !request || (success && (!acknowledged || failed || expired(now))))
      return 0u;
    replied = true;
    if (!success) failed = true;
    return request;
  }
};

struct Record {
  uint64_t token = 0, serial = 0;
  uint32_t flags = 0;
  Phase phase = Phase::Free;
  Completion completion;
};

inline bool exitEmit(Record &f, bool tiles, bool invalidated) {
  (void)invalidated;
  if (f.phase == Phase::Free) return false;
  if (tiles) return f.completion.claimEmit();
  // Always emit an error/dropped Demt for every admitted async frame on worker exit,
  // INCLUDING during dinv (invalidated=true). Apple's RemoteVideoDecoder_Invalidate
  // blocks forever in FigSemaphoreWaitRelative until every admitted async frame
  // receives its output callback before dinv returns.
  return f.phase != Phase::Emitted && f.completion.needsErrorEmit() && f.completion.claimEmit();
}

inline void completeHeldReply(Record &f, const HeldReplyPlan &plan, bool sent) {
  if (!plan.admit || !sent) f.phase = Phase::Emitted;
}

struct Ledger {
  Record frames[Credits] = {};
  bool inputOwned[Inputs] = {}, rawHeld[Raws] = {};
  uint64_t inputToken[Inputs] = {}, rawToken[Raws] = {};
  unsigned pending = 0, highWater = 0, inputReuse = 0, rawReuse = 0, retired = 0, cancelled = 0;
  uint64_t accepted = 0, barrier = 0;
  unsigned inputUses[Inputs] = {}, rawUses[Raws] = {};
  bool draining = false, ack = false, last = false, paused = false, stopped = false;

  Record *find(uint64_t t) {
    for (auto &f : frames)
      if (f.phase != Phase::Free && f.token == t) return &f;
    return nullptr;
  }

  const Record *find(uint64_t t) const {
    for (const auto &f : frames)
      if (f.phase != Phase::Free && f.token == t) return &f;
    return nullptr;
  }

  unsigned published() const {
    unsigned n = 0;
    for (const auto &f : frames)
      if ((f.flags & 1u) && f.phase != Phase::Free && f.phase != Phase::Admitting) ++n;
    return n;
  }

  Record *nextAdmission() {
    Record *next = nullptr;
    for (auto &f : frames)
      if (f.phase == Phase::Admitting && (!next || f.serial < next->serial)) next = &f;
    return next;
  }

  Record *nextQueued() {
    Record *next = nullptr;
    for (auto &f : frames)
      if ((f.phase == Phase::Admitting || f.phase == Phase::Queued || f.phase == Phase::SyncQueued) &&
          (!next || f.serial < next->serial))
        next = &f;
    return next && next->phase != Phase::Admitting ? next : nullptr;
  }

  bool replyReady() const { return !stopped && published() < PublishedWindow; }

  Record *accept(uint64_t t, uint32_t flags = 1u, bool isPublished = true) {
    if (stopped || draining || pending == Credits || find(t)) return nullptr;
    for (auto &f : frames) {
      if (f.phase == Phase::Free) {
        f = Record{};
        f.token = t;
        f.serial = ++accepted;
        f.flags = flags;
        f.phase = isPublished ? Phase::Queued : ((flags & 1u) ? Phase::Admitting : Phase::SyncQueued);
        ++pending;
        if (pending > highWater) highWater = pending;
        return &f;
      }
    }
    return nullptr;
  }

  bool publish(uint64_t t) {
    auto *f = find(t);
    if (!f || f->phase != Phase::Admitting || stopped) return false;
    f->phase = Phase::Queued;
    return true;
  }

  int freeInput() const {
    int chosen = -1;
    for (unsigned i = 0u; i < Inputs; ++i)
      if (!inputOwned[i] && (chosen < 0 || inputUses[i] < inputUses[chosen]))
        chosen = int(i);
    return chosen;
  }

  bool submit(uint64_t t, unsigned i) {
    Record *f = find(t);
    if (stopped || !f || (f->phase != Phase::Queued && f->phase != Phase::SyncQueued) ||
        i >= Inputs || inputOwned[i])
      return false;
    inputOwned[i] = true;
    inputToken[i] = t;
    if (inputUses[i]++) ++inputReuse;
    f->phase = Phase::Submitted;
    return true;
  }

  bool ebd(unsigned i, uint64_t *tokOut = nullptr) {
    if (i >= Inputs || !inputOwned[i]) return false;
    if (tokOut) *tokOut = inputToken[i];
    inputOwned[i] = false;
    return true;
  }

  bool pictureNoOutput(uint64_t t) {
    Record *f = find(t);
    if (!f || f->phase != Phase::Submitted) return false;
    f->phase = Phase::Picture;
    return true;
  }

  bool picture(uint64_t t, unsigned i) {
    Record *f = find(t);
    if (!f || f->phase != Phase::Submitted || i >= Raws || rawHeld[i]) return false;
    f->phase = Phase::Picture;
    rawHeld[i] = true;
    rawToken[i] = t;
    if (rawUses[i]++) ++rawReuse;
    return true;
  }

  bool release(unsigned i, uint64_t t) {
    if (i >= Raws || !rawHeld[i] || rawToken[i] != t) return false;
    rawHeld[i] = false;
    return true;
  }

  bool retire(uint64_t t) {
    Record *f = find(t);
    if (!f) return false;
    f->phase = Phase::Free;
    --pending;
    ++retired;
    return true;
  }

  bool inputsEmpty() const {
    for (bool x : inputOwned) if (x) return false;
    return true;
  }

  bool loansEmpty() const {
    for (bool x : rawHeld) if (x) return false;
    return true;
  }

  bool beginDrain() {
    if (stopped) return false;
    if (draining || paused) return true;
    draining = true;
    barrier = accepted;
    ack = last = false;
    return true;
  }

  bool drainReady() const { return draining && ack && last && inputsEmpty(); }

  bool drained() {
    if (!drainReady() || pending || !loansEmpty()) return false;
    draining = false;
    paused = true;
    return true;
  }

  bool resume() {
    if (stopped || draining || pending || !paused) return false;
    paused = ack = last = false;
    return true;
  }

  void cancel() {
    stopped = true;
    for (auto &f : frames) {
      if (f.phase != Phase::Free) {
        f.phase = Phase::Free;
        ++cancelled;
      }
    }
    pending = 0u;
  }
};

struct Guest {
  uint64_t request = 0, deadline = 0;
  uint32_t type = 0;
  bool replied = false, stopped = false;

  bool begin(uint64_t id, uint32_t t, uint64_t now) {
    if (stopped || !id || !t || (type && !replied)) return false;
    request = id;
    type = t;
    deadline = now + 2000u;
    replied = false;
    return true;
  }
  bool matches(uint64_t id, uint32_t t) const { return !stopped && type && id == request && t == type && !replied; }
  bool reply(uint64_t id, uint32_t t) {
    if (!matches(id, t)) return false;
    replied = true;
    return true;
  }
  bool expired(uint64_t now) const { return type && !replied && now >= deadline; }
  void clear() { request = deadline = 0; type = 0; replied = false; }
  void cancel() { clear(); stopped = true; }
};

} // namespace stream
} // namespace baldurvideo
