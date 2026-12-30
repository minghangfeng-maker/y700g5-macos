// SPDX-License-Identifier: BSD-2-Clause-Patent
// VideoToolbox paravirtual decoder host on BALDUR (SM8850P) Iris VPU 4.0:
// H.264, HEVC, VP9, and AV1 decode with SMMU L1[1] zero-copy Dbuf binding,
// physical aperture copy fallback, and tile decompression (dsts/dtil/TDem).
// Hardware encoder requests (encs/+enc) are cleanly stubbed as empty/unsupported for M13.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <sys/proc.h>
#include "BaldurVideoVTWire.h"
#include "BaldurVideoVTContract.h"
#include "BaldurVideoHevcRandomAccess.h"
#include "BaldurVideoVTSurface.h"
#include "BaldurVideoVTCallerSurface.h"
#include "../BaldurVideoOps.h"
#include "../BaldurVideoSmmuPool.h"
#include "../BaldurVideoStreamState.h"
#include "../BaldurVideoZeroCopy.h"
#include "../BaldurVideoLoad.h"
#include "../BaldurVideoNative.h"

using namespace vtwire;
using baldurvideo::native::Frame;
namespace contract = baldurvideo::vtcontract;

extern "C" {
volatile uint32_t baldur_vthost_sessions, baldur_vthost_frames_in, baldur_vthost_frames_out, baldur_vthost_errors;
volatile uint32_t baldur_vthost_error_stage, baldur_vthost_replies, baldur_vthost_unknown, baldur_vthost_last_unknown;
volatile int32_t baldur_vthost_error_value;
int arm_aperture_contains_pa(unsigned long long pa);
boolean_t pmap_valid_address(uint64_t pa);
vm_offset_t phystokv_range(uint64_t pa, vm_size_t *length);
}

namespace {
constexpr int kBadData = -12909, kUnsupported = -12910, kBadState = -12903, kDecodeError = -12911, kNoMemory = -12904;
// kVTVideoDecoderNotAvailableNowErr: the core's budget is spent; VideoToolbox falls back to software for this stream.
constexpr int kNotAvailableNow = -12913;

bool isEncoderMessage(uint32_t type) {
  switch (type) {
  case cc("+enc"): case cc("-enc"): case cc("ecap"): case cc("esta"):
  case cc("ecan"): case cc("efrm"): case cc("efin"): case cc("einv"):
  case cc("esup"): case cc("ecop"): case cc("eset"): case cc("emul"):
    return true;
  default:
    return false;
  }
}

struct Client;
struct Session {
  Client *client = nullptr;
  uint8_t uuid[16] = {};
  uint32_t native = 0, selectedCodec = 0;
  IOLock *lock = nullptr;
  IOLock *fragLock = nullptr;
  uint32_t refs = 1;
  bool started = false, starting = false, stopping = false, invalidating = false, tearingDown = false, workerRunning = false;
  baldurvideo::codec::Config config;
  baldurvideo::hevcra::State hevcAccess{true};
  baldurvideo::hevc::PocTracker hevcPoc;
  uint64_t hevcDecodeOrder = 0;
  bool nativeInputSubmitted = false;
  baldurvideo::stream::Ledger frames;
  struct Input { uint8_t *bytes = nullptr; uint32_t size = 0, allocBytes = 0; uint64_t reply = 0, deadline = 0; bool dropNoOutput = false; } inputs[baldurvideo::stream::Credits];
  contract::RejectedFrames rejected;
  bool finishWanted = false;
  uint64_t finishRequest = 0;
  uint32_t finishType = 0;
  // A VTTileDecompressionSession (dsts): each dtil's crop goes to its place in the canvas it names,
  // held until its TDem; VideoToolbox ignores DecodeTile's status, so every accepted dtil gets one TDem.
  bool tiles = false;
  struct Tile { contract::Placement at; uint8_t canvas[16] = {}; baldurvideo::vtsurface::Caller surface; } tile[baldurvideo::stream::Credits];
  int firstError = 0, closeError = 0;
  uint64_t nextRequest = 100;
  baldurvideo::stream::Guest guest;
  uint32_t replySurfaceID = 0;
  bool replyHasSurface = false;
  int replyError = 0;
  uint8_t replyUuid[16] = {};
  unsigned surfaceLookups = 0, surfaceRefusals = 0;
  uint64_t copyFrames = 0, copyTotalUs = 0, copyMaxUs = 0, workerWakeups = 0, irqMissed = 0;
  Frame frame;
  bool zcReady = false, zcLoggedBound = false, zcDbufPending = false;
  uint32_t dpbaExtRight = 0, dpbaExtBottom = 0;
  uint64_t zcDbufToken = 0, zcFrames = 0, zcRefused = 0;
  const char *zcLastRefusal = "none";
  int zcDbufFrameIdx = -1;
  struct ZcRaw {
    bool active = false, direct = false;
    uint32_t iova = 0;
    int slot = -1;
    uint32_t surfaceID = 0;
    uint8_t uuid[16] = {};
    baldurvideo::vtsurface::Caller surface; // held from its Dbuf reply until the frame is emitted
  } zcRaw[baldurvideo::stream::Raws];
  bool frameDbufSent[baldurvideo::stream::Credits] = {};
  uint64_t currentToken = 0;
  bool current = false, currentAccepted = false, currentEmitted = false, currentImage = false;
  int currentError = 0;
  unsigned guestHighWater = 0;
  contract::FragmentAssembler frag;
};

struct Client {
  void *transport = nullptr;
  bool (*send)(void *, const uint8_t *, uint32_t) = nullptr;
  task_t task = nullptr;
  int pid = 0;
  IOLock *lock = nullptr;
  Session *sessions[baldurvideo::vload::kMaxSessions] = {}; // by the UUID each +dec names
};

Session *find(Client *c, const uint8_t uuid[16]);

void failure(Session *s, uint32_t stage, int error) {
  baldur_vthost_errors = baldur_vthost_errors + 1;
  baldur_vthost_error_stage = stage;
  baldur_vthost_error_value = error;
  if (s) {
    IOLockLock(s->lock);
    if (!s->firstError) s->firstError = error;
    IOLockUnlock(s->lock);
    baldur_video_native_wake();
  }
  IOLog("BaldurVideoVT: first-error stage %u status %d session %u\n", stage, error, s ? s->native : 0);
}

bool sendRaw(Client *c, const uint8_t *b, uint32_t size) {
  const bool ok = b && size && c->send(c->transport, b, size);
  if (ok) baldur_vthost_replies = baldur_vthost_replies + 1;
  else failure(nullptr, 20, kDecodeError);
  return ok;
}

bool send(Client *c, const Writer &w, const uint8_t *b) {
  return w.ok() && sendRaw(c, b, w.size());
}

bool status(Client *c, const Header &h, int error) {
  uint8_t b[128]; Writer w(b, sizeof b); w.header(h.type, FlagReply, h.uuid, h.request); w.s32(cc(",err"), error);
  if (error || h.type == cc("dsta") || h.type == cc("dinv"))
    IOLog("BaldurVideoVT: reply %c%c%c%c request %llu status %d\n",
          int(h.type >> 24), int((h.type >> 16) & 255), int((h.type >> 8) & 255), int(h.type & 255), (unsigned long long)h.request, error);
  return send(c, w, b);
}

// The surface the client named in a Dbuf reply, as the client itself may see it.
bool lookupSurface(Session *s, uint32_t id, baldurvideo::vtsurface::Caller &c) {
  if (!baldurvideo::vtsurface::resolve(s->client->task, id, c)) {
    if (!s->surfaceRefusals++) IOLog("BaldurVideoVT: surface %u refused to pid %d session %u\n", id, s->client->pid, s->native);
    failure(s, 42, kBadData); return false;
  }
  ++s->surfaceLookups;
  if (contract::surface(c.layout, s->config.s.width, s->config.s.height, s->config.pixelFormat())) return true;
  baldurvideo::vtsurface::release(c); failure(s, 42, kBadData); return false;
}

// Through the cacheable physical aperture, cleaning each written span to PoC for non-coherent readers.
bool copyToDescriptor(const Frame &f, const contract::Surface &v, IOMemoryDescriptor *md, uint64_t baseOff, const contract::Placement *at = nullptr) {
  if (!f.cpu || !md || baseOff > md->getLength() || v.size > md->getLength() - baseOff) return false;
  struct PhysicalWindow {
    IOMemoryDescriptor *md;
    uint64_t baseOff, limit;
    bool operator()(uint64_t offset, uint8_t *&va, uint64_t &len) const {
      if (offset >= limit) return false;
      IOByteCount segLen = 0;
      const addr64_t pa = md->getPhysicalSegment(IOByteCount(baseOff + offset), &segLen, kIOMemoryMapperNone);
      if (!pa || !segLen) return false;
      const uint64_t maxWant = limit - offset;
      vm_size_t run = segLen < maxWant ? vm_size_t(segLen) : vm_size_t(maxWant);
      if (!arm_aperture_contains_pa(pa) || !pmap_valid_address(pa)) return false;
      const vm_offset_t addr = phystokv_range(pa, &run);
      if (!addr || !run || run > maxWant || run > UINTPTR_MAX - addr) return false;
      va = reinterpret_cast<uint8_t *>(addr);
      len = uint64_t(run);
      return true;
    }
  } window{md, baseOff, v.size};
  struct Publisher {
    uintptr_t line;
    Publisher() { uint64_t ctr; __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr)); line = uintptr_t(4) << ((ctr >> 16) & 15); }
    void clean(const uint8_t *start, uint64_t length) const {
      if (!length) return;
      const uintptr_t step = line;
      const uintptr_t end = uintptr_t(start) + uintptr_t(length);
      for (uintptr_t a = uintptr_t(start) & ~(step - 1); ; a += step) {
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
        if (end - a <= step) break;
      }
    }
    void finish() const { __asm__ volatile("dsb sy" ::: "memory"); }
  } publisher;
  const uint8_t *src = const_cast<const uint8_t *>(f.cpu);
  return at ? baldurvideo::vtsurface::copyTileAndPublishSegments(f.layout, f.length, src, v, *at, window, publisher)
            : baldurvideo::vtsurface::copyAndPublishSegments(f.layout, f.length, src, v, window, publisher);
}

// The decoded picture into the client's surface, inside IOSurface's device lock.
bool copyFrame(Session *s, const Frame &f, baldurvideo::vtsurface::Caller &c) {
  if (!f.memory || f.memory->getLength() < f.length || !f.cpu || !contract::layout(f.layout, f.length) ||
      !contract::surface(c.layout, f.layout.width, f.layout.height, f.layout.format)) { failure(s, 60, kBadData); return false; }
  const IOReturn prepared = c.memory->prepare();
  if (prepared) { failure(s, 61, int(prepared)); return false; }
  if (!baldurvideo::vtsurface::lock(c, baldurvideo::vtsurface::kLockWrite)) {
    (void)c.memory->complete();
    failure(s, 61, kDecodeError);
    return false;
  }
  bool ok = copyToDescriptor(f, c.layout, c.memory, c.offset);
  baldurvideo::vtsurface::unlock(c);
  const IOReturn completed = c.memory->complete();
  if (completed) { failure(s, 83, int(completed)); ok = false; }
  if (!ok) failure(s, 62, kNoMemory);
  return ok;
}

// A tile's crop into its place in the canvas, inside IOSurface's device lock.
bool copyTile(Session *s, const Frame &f, Session::Tile &t) {
  if (!f.memory || f.memory->getLength() < f.length || !f.cpu || !contract::layout(f.layout, f.length) ||
      !contract::placement(t.surface.layout, f.layout.format, f.layout.width, f.layout.height, t.at)) { failure(s, 60, kBadData); return false; }
  const IOReturn prepared = t.surface.memory->prepare();
  if (prepared) { failure(s, 61, int(prepared)); return false; }
  if (!baldurvideo::vtsurface::lock(t.surface, baldurvideo::vtsurface::kLockWrite)) {
    (void)t.surface.memory->complete();
    failure(s, 61, kDecodeError);
    return false;
  }
  bool ok = copyToDescriptor(f, t.surface.layout, t.surface.memory, t.surface.offset, &t.at);
  baldurvideo::vtsurface::unlock(t.surface);
  const IOReturn completed = t.surface.memory->complete();
  if (completed) { failure(s, 83, int(completed)); ok = false; }
  if (!ok) failure(s, 62, kNoMemory);
  return ok;
}

uint64_t nowUs() { uint64_t t; clock_get_uptime(&t); uint64_t ns; absolutetime_to_nanoseconds(t, &ns); return ns / 1000; }
uint64_t nowMs() { uint64_t t; clock_get_uptime(&t); uint64_t ns; absolutetime_to_nanoseconds(t, &ns); return ns / 1000000; }

void releaseSurfaces(Session *s) {
  const bool quarantined = s->closeError != 0;
  for (auto &zr : s->zcRaw) {
    if (quarantined && zr.active && zr.direct) {
      // Hardware close failed (quarantined): do NOT deviceUnlockSurface or release direct zero-copy
      // surfaces while unquiesced VPU DMA may still hold mappings to their backing pages.
      zr = {};
      continue;
    }
    baldurvideo::vtsurface::release(zr.surface);
    zr = {};
  }
  for (auto &t : s->tile) { baldurvideo::vtsurface::release(t.surface); t = {}; }
}

uint32_t replyType(const Session *s) { return s->tiles ? cc("dtil") : cc("dfrm"); }

bool request(Session *s, Writer &w, const uint8_t *b, uint64_t id, uint32_t type) {
  IOLockLock(s->lock);
  const bool admitted = !s->stopping && !s->invalidating && !s->firstError && s->guest.begin(id, type, nowMs());
  s->replyHasSurface = false; s->replyError = kDecodeError;
  const bool ok = admitted && send(s->client, w, b);
  IOLockUnlock(s->lock);
  if (!ok) failure(s, 30, kDecodeError);
  return ok;
}

// Caller holds the session lock; exactly one original reply may be claimed.
bool syncReply(Session *s, baldurvideo::stream::Record &f, int error) {
  const bool success = !error && !s->stopping && !s->invalidating && !s->firstError;
  const uint64_t id = f.completion.claimReply(success, nowMs());
  if (!id) return false;
  uint8_t b[128]; Writer w(b, sizeof b); w.header(replyType(s), FlagReply, s->uuid, id);
  w.s32(cc(",err"), success ? 0 : (error ? error : kDecodeError)); w.u32(cc(",inf"), 0);
  return send(s->client, w, b);
}

// Demt (,frm and the Dbuf surface's UUID) or a tile's TDem (,til and its canvas's UUID).
uint32_t completionMessage(const Session *s, Writer &w, uint64_t id, int64_t token, int error, uint32_t info, const uint8_t *uuid) {
  const uint32_t type = s->tiles ? cc("TDem") : cc("Demt");
  w.header(type, FlagHostRequest, s->uuid, id); w.s64(s->tiles ? cc(",til") : cc(",frm"), token);
  w.s32(cc(",err"), error); w.u32(cc(",inf"), info);
  if (uuid) w.uuid(cc(",uui"), uuid);
  return type;
}

void emitCompletion(Session *s, int error, bool image, const uint8_t *uuid) {
  IOLockLock(s->lock);
  auto *record = s->currentAccepted ? s->frames.find(s->currentToken) : nullptr;
  const bool allowed = !s->stopping && !s->invalidating && !s->firstError &&
                       (!record || (!record->completion.expired(nowMs()) && record->completion.claimEmit()));
  const uint32_t async = record ? (record->flags & 1) : 1;
  IOLockUnlock(s->lock);
  if (!allowed) return;
  uint8_t b[192]; const uint64_t id = s->nextRequest++; Writer w(b, sizeof b);
  const uint32_t type = completionMessage(s, w, id, int64_t(s->currentToken), error, contract::completionInfo(async, image, error), uuid);
  s->currentError = error; s->currentImage = image && !error;
  const bool sent = request(s, w, b, id, type);
  IOLockLock(s->lock);
  s->currentEmitted = sent;
  if (s->currentAccepted) {
    auto *f = s->frames.find(s->currentToken);
    if (f) {
      f->completion.sent(sent);
      if (sent || f->completion.synchronous) f->phase = baldurvideo::stream::Phase::Emitted;
    }
  }
  IOLockUnlock(s->lock);
}

void emitFrame(Session *s, int error, const uint8_t *uuid = nullptr) { emitCompletion(s, error, uuid != nullptr, uuid); }

void emitTile(Session *s, unsigned index, int error, bool image) {
  baldurvideo::vtsurface::release(s->tile[index].surface);
  uint8_t canvas[16]; memcpy(canvas, s->tile[index].canvas, 16);
  emitCompletion(s, error, image, canvas);
}

void settleCurrent(Session *s) {
  IOLockLock(s->lock);
  if (s->currentAccepted && !s->frames.retire(s->currentToken) && !s->stopping) {
    IOLockUnlock(s->lock); failure(s, 73, kBadState); return;
  }
  s->guest.clear(); s->current = false; s->currentAccepted = false; s->currentEmitted = false;
  IOLockUnlock(s->lock);
}

bool sendDbuf(Session *s, uint64_t token) {
  uint8_t b[128]; const uint64_t id = s->nextRequest++; Writer w(b, sizeof b);
  w.header(cc("Dbuf"), FlagHostRequest, s->uuid, id); w.s64(cc(",frm"), int64_t(token));
  return request(s, w, b, id, cc("Dbuf"));
}

bool deliverStageA(Session *s, uint32_t surfaceID, const uint8_t uuid[16], bool hasSurface, int replyError) {
  baldurvideo::vtsurface::Caller c; bool ok = !replyError && hasSurface && lookupSurface(s, surfaceID, c);
  IOLockLock(s->lock); const bool cancelled = s->stopping; IOLockUnlock(s->lock);
  if (ok && !cancelled) {
    const uint64_t copyStart = nowUs();
    ok = copyFrame(s, s->frame, c);
    if (ok) {
      const uint64_t copyUs = nowUs() - copyStart;
      ++s->copyFrames; s->copyTotalUs += copyUs;
      if (copyUs > s->copyMaxUs) s->copyMaxUs = copyUs;
    }
  } else ok = false;
  baldurvideo::vtsurface::release(c);
  const int released = baldur_video_native_frame_release_ext(s->native, &s->frame, 0, -1, false);
  if (released) { failure(s, 74, released); return false; }
  if (cancelled) return false;
  emitFrame(s, ok ? 0 : kDecodeError, hasSurface ? uuid : nullptr);
  return true;
}

// Caller holds the session lock.
bool answerAdmission(Session *s, baldurvideo::stream::Record &f, uint64_t id, bool deferred = false) {
  if (s->stopping || s->invalidating || s->firstError || f.phase != baldurvideo::stream::Phase::Admitting) return false;
  uint8_t b[128]; Writer w(b, sizeof b); w.header(replyType(s), FlagReply, s->uuid, id);
  w.s32(cc(",err"), 0); w.u32(cc(",inf"), 1);
  const bool sent = send(s->client, w, b);
  if (sent) s->frames.publish(f.token);
  else {
    if (!deferred) { f.phase = baldurvideo::stream::Phase::Emitted; f.completion.forgo(); }
    s->stopping = true;
  }
  return sent;
}

void attributes(Session *s, uint32_t codedW, uint32_t codedH);

void worker(void *arg, wait_result_t) {
  Session *s = static_cast<Session *>(arg);
  thread_set_thread_name(current_thread(), "baldur-video-vt");
  const uint64_t irqStart = baldur_video_native_irq_count();
  for (;;) {
    const uint32_t seen = baldur_video_native_event_seq();
    bool progress = false;
    IOLockLock(s->lock); const bool stopping = s->stopping || s->firstError; IOLockUnlock(s->lock);
    if (stopping) break;
    IOLockLock(s->lock);
    auto *admission = s->frames.nextAdmission();
    bool expired = false;
    for (const auto &f : s->frames.frames)
      if (f.phase != baldurvideo::stream::Phase::Free && f.completion.expired(nowMs())) expired = true;
    if (admission && !s->stopping && !s->invalidating && !s->firstError) {
      auto &in = s->inputs[unsigned(admission - s->frames.frames)];
      expired = expired || (in.reply && nowMs() >= in.deadline);
      if (!expired && in.reply && s->frames.replyReady()) {
        const uint64_t reply = in.reply;
        if (answerAdmission(s, *admission, reply, true)) { in.reply = in.deadline = 0; progress = true; }
      }
    }
    const bool admissionStopped = s->stopping || s->invalidating || s->firstError;
    IOLockUnlock(s->lock);
    if (expired) { failure(s, 77, kDecodeError); break; }
    if (admissionStopped) break;
    {
      const int rc = baldur_video_native_poll(s->native, &s->frame);
      if (rc < 0) { failure(s, 70, rc); break; }
      if (!rc) progress = true;
    }
    IOLockLock(s->lock);
    const uint32_t stage = s->guest.type; const bool replied = s->guest.replied;
    const int replyError = s->replyError; const bool hasSurface = s->replyHasSurface;
    const uint32_t surfaceID = s->replySurfaceID; uint8_t uuid[16]; memcpy(uuid, s->replyUuid, 16);
    const bool timedOut = s->guest.expired(nowMs());
    IOLockUnlock(s->lock);
    if (timedOut) { failure(s, 30, kDecodeError); break; }
    if (stage && replied) {
      progress = true;
      if (stage == cc("Dbuf")) {
        if (s->zcDbufPending) {
          IOLockLock(s->lock); s->guest.clear(); const bool cancelled = s->stopping; IOLockUnlock(s->lock);
          s->zcDbufPending = false; s->zcDbufToken = 0; s->zcDbufFrameIdx = -1;
          if (cancelled) break;
          if (replyError || !hasSurface) {
            const int freeIdx = baldur_video_native_raw_free_index(s->native);
            if (freeIdx < 0) { failure(s, 31, replyError ? replyError : kDecodeError); break; }
            const int rrc = baldur_video_native_raw_requeue(s->native, uint32_t(freeIdx), 0, -1);
            if (rrc) { failure(s, 74, rrc); break; }
            ++s->zcRefused;
            if (s->zcRefused == 1 || strcmp(s->zcLastRefusal, "dbuf-unavailable"))
              IOLog("BaldurVideoVT: zerocopy copy-fallback dbuf-unavailable session %u err %d surf %u\n",
                    s->native, replyError, unsigned(hasSurface));
            s->zcLastRefusal = "dbuf-unavailable";
          } else {
            bool dupActive = false;
            for (unsigned j = 0; j < baldurvideo::stream::Raws; ++j)
              if (s->zcRaw[j].active && s->zcRaw[j].surfaceID == surfaceID) { dupActive = true; break; }
            if (dupActive) { failure(s, 86, kBadState); break; }
            baldurvideo::native::Layout l; baldurvideo::vtsurface::Caller c;
            const bool gotSurf = baldur_video_native_layout(s->native, &l) && lookupSurface(s, surfaceID, c);
            if (!gotSurf) { baldurvideo::vtsurface::release(c); failure(s, 42, kBadData); break; }
            const int freeIdx = baldur_video_native_raw_free_index(s->native);
            if (freeIdx < 0 || freeIdx >= int(baldurvideo::stream::Raws) || s->zcRaw[freeIdx].active) {
              baldurvideo::vtsurface::release(c);
              failure(s, 75, kBadState); break;
            }
            const auto plan = contract::zeroCopyPlan(l, c.layout, c.offset, baldurvideo::vsmmu::kZeroCopyBytes);
            const char *refusal = plan.refused;
            uint32_t zcIova = 0; int zcSlot = -1; int bindRc = 0;
            if (!refusal) {
              if (!baldurvideo::vtsurface::lock(c, baldurvideo::vtsurface::kLockWrite)) {
                refusal = "device-lock";
              } else {
                bindRc = baldur_video_native_zerocopy_bind(s->native, c.memory, plan.offset, l.bytes, &zcIova, &zcSlot);
                if (bindRc == baldurvideo::kErrSmmu) {
                  baldurvideo::vtsurface::release(c);
                  failure(s, 70, bindRc); break;
                }
                if (bindRc == 1) refusal = "slot-busy";
                else if (bindRc == baldurvideo::kErrNoMemory) refusal = "slots-full";
                else if (bindRc != 0) refusal = "memory";
                if (refusal) baldurvideo::vtsurface::unlock(c);
              }
            }
            if (!refusal) {
              const int rrc = baldur_video_native_raw_requeue(s->native, uint32_t(freeIdx), zcIova, zcSlot);
              if (rrc) {
                baldur_video_native_zerocopy_release_inflight(s->native, zcSlot);
                baldurvideo::vtsurface::release(c);
                failure(s, 74, rrc); break;
              }
              auto &zr = s->zcRaw[freeIdx];
              zr.active = true; zr.direct = true; zr.iova = zcIova; zr.slot = zcSlot; zr.surfaceID = surfaceID;
              memcpy(zr.uuid, uuid, 16); zr.surface = c;
              if (!s->zcLoggedBound) {
                s->zcLoggedBound = true;
                IOLog("BaldurVideoVT: zerocopy bound session %u slot %d iova %08x bytes %u\n", s->native, zcSlot, zcIova, l.bytes);
              }
            } else {
              const contract::Surface &v = c.layout;
              ++s->zcRefused;
              if (s->zcRefused == 1 || strcmp(s->zcLastRefusal, refusal))
                IOLog("BaldurVideoVT: zerocopy copy-fallback %s session %u sid %u fmt %08x/%08x p0 %llu/%llu p1 %llu/%llu want %u/%u crop %u/%u bindRc %d\n",
                      refusal, s->native, surfaceID, v.format, l.format,
                      (unsigned long long)v.plane[0].offset, (unsigned long long)v.plane[0].stride,
                      (unsigned long long)v.plane[1].offset, (unsigned long long)v.plane[1].stride,
                      l.stride, l.uvOffset, l.cropLeft, l.cropTop, bindRc);
              s->zcLastRefusal = refusal;
              const int rrc = baldur_video_native_raw_requeue(s->native, uint32_t(freeIdx), 0, -1);
              if (rrc) {
                baldurvideo::vtsurface::release(c);
                failure(s, 74, rrc); break;
              }
              auto &zr = s->zcRaw[freeIdx];
              zr.active = true; zr.direct = false; zr.iova = 0; zr.slot = -1; zr.surfaceID = surfaceID;
              memcpy(zr.uuid, uuid, 16); zr.surface = c;
            }
          }
        } else {
          if (!deliverStageA(s, surfaceID, uuid, hasSurface, replyError)) break;
        }
      } else {
        if (replyError) { failure(s, 31, replyError); break; }
        if (s->currentAccepted && s->currentImage) baldur_vthost_frames_out = baldur_vthost_frames_out + 1;
        IOLockLock(s->lock);
        auto *completed = s->currentAccepted ? s->frames.find(s->currentToken) : nullptr;
        bool syncFailed = false;
        if (completed) {
          if (!completed->completion.ack()) syncFailed = true;
          else if (completed->completion.synchronous && !syncReply(s, *completed, s->currentError)) syncFailed = true;
        }
        IOLockUnlock(s->lock);
        if (syncFailed) { failure(s, 78, kDecodeError); break; }
        settleCurrent(s);
      }
    }
    if (!s->current && !s->zcDbufPending) {
      contract::RejectedFrame rejected;
      IOLockLock(s->lock); const bool reject = s->rejected.pop(rejected); IOLockUnlock(s->lock);
      if (reject) {
        progress = true; s->current = true; s->currentToken = uint64_t(rejected.token); s->currentAccepted = false;
        emitFrame(s, rejected.error);
      } else if (s->frame.hasFrame()) {
        progress = true;
        IOLockLock(s->lock);
        auto *f = s->frames.find(s->frame.token);
        const bool valid = f && f->phase == baldurvideo::stream::Phase::Submitted;
        const uint32_t flags = valid ? f->flags : 0;
        const int fIdx = valid ? int(f - s->frames.frames) : -1;
        if (valid) f->phase = baldurvideo::stream::Phase::Delivering;
        IOLockUnlock(s->lock);
        if (!valid) { failure(s, 75, kBadData); break; }
        s->current = true; s->currentAccepted = true; s->currentToken = s->frame.token;
        if ((flags & 2) || s->frame.noOutput) {
          uint32_t nextIova = 0; int nextSlot = -1; bool requeue = false;
          if (s->frame.index != ~0u && s->frame.index < baldurvideo::stream::Raws && s->zcRaw[s->frame.index].active) {
            auto &zr = s->zcRaw[s->frame.index];
            if ((zr.direct && zr.slot != s->frame.zeroCopySlot) || (!zr.direct && s->frame.zeroCopySlot >= 0)) { failure(s, 75, kBadData); break; }
            nextIova = zr.direct ? zr.iova : 0; nextSlot = zr.direct ? zr.slot : -1; requeue = true;
          } else if (s->frame.zeroCopySlot >= 0) { failure(s, 75, kBadData); break; }
          const int released = baldur_video_native_frame_release_ext(s->native, &s->frame, nextIova, nextSlot, requeue);
          if (released) { failure(s, 74, released); break; }
          if (s->tiles) emitTile(s, unsigned(fIdx), 0, false); else emitFrame(s, 0);
        } else if (s->frame.index < baldurvideo::stream::Raws && s->zcRaw[s->frame.index].active) {
          auto &zr = s->zcRaw[s->frame.index];
          if ((zr.direct && zr.slot != s->frame.zeroCopySlot) || (!zr.direct && s->frame.zeroCopySlot >= 0)) { failure(s, 75, kBadData); break; }
          uint8_t zcUuid[16]; memcpy(zcUuid, zr.uuid, 16);
          if (zr.direct) {
            const int released = baldur_video_native_frame_release_ext(s->native, &s->frame, 0, -1, false);
            baldurvideo::vtsurface::release(zr.surface);
            zr = {};
            if (released) { failure(s, 74, released); break; }
            ++s->zcFrames;
            emitFrame(s, 0, zcUuid);
          } else {
            const uint64_t copyStart = nowUs();
            const bool ok = copyFrame(s, s->frame, zr.surface);
            if (ok) {
              const uint64_t copyUs = nowUs() - copyStart;
              ++s->copyFrames; s->copyTotalUs += copyUs; if (copyUs > s->copyMaxUs) s->copyMaxUs = copyUs;
            }
            baldurvideo::vtsurface::release(zr.surface);
            zr = {};
            const int released = baldur_video_native_frame_release_ext(s->native, &s->frame, 0, -1, false);
            if (released) { failure(s, 74, released); break; }
            emitFrame(s, ok ? 0 : kDecodeError, zcUuid);
          }
        } else if (s->tiles) {
          if (s->frame.zeroCopySlot >= 0) { failure(s, 75, kBadData); break; }
          const uint64_t copyStart = nowUs();
          const bool ok = copyTile(s, s->frame, s->tile[fIdx]);
          if (ok) {
            const uint64_t copyUs = nowUs() - copyStart;
            ++s->copyFrames; s->copyTotalUs += copyUs; if (copyUs > s->copyMaxUs) s->copyMaxUs = copyUs;
          }
          const int released = baldur_video_native_frame_release_ext(s->native, &s->frame, 0, -1, false);
          if (released) { failure(s, 74, released); break; }
          emitTile(s, unsigned(fIdx), ok ? 0 : kDecodeError, ok);
        } else {
          if (s->frame.zeroCopySlot >= 0) { failure(s, 75, kBadData); break; }
          uint64_t dbufTok = s->currentToken;
          IOLockLock(s->lock);
          if (fIdx >= 0 && !s->frameDbufSent[fIdx]) {
            s->frameDbufSent[fIdx] = true;
          } else {
            dbufTok = 0;
            int bestIdx = -1; uint64_t bestSerial = UINT64_MAX;
            for (unsigned i = 0; i < baldurvideo::stream::Credits; ++i) {
              const auto &lf = s->frames.frames[i];
              if ((lf.phase == baldurvideo::stream::Phase::Queued || lf.phase == baldurvideo::stream::Phase::SyncQueued ||
                   lf.phase == baldurvideo::stream::Phase::Submitted) &&
                  !(lf.flags & 2) && !s->frameDbufSent[i] && !s->inputs[i].dropNoOutput && lf.serial < bestSerial) {
                bestSerial = lf.serial; bestIdx = int(i);
              }
            }
            if (bestIdx >= 0) { s->frameDbufSent[bestIdx] = true; dbufTok = s->frames.frames[bestIdx].token; }
          }
          IOLockUnlock(s->lock);
          if (dbufTok) sendDbuf(s, dbufTok);
          else { failure(s, 75, kBadState); break; }
        }
      }
    }
    if (s->zcReady && !s->current && !s->zcDbufPending && !s->frame.hasFrame()) {
      const int freeIdx = baldur_video_native_raw_free_index(s->native);
      if (freeIdx >= 0) {
        IOLockLock(s->lock);
        int pickIdx = -1; uint64_t pickSerial = UINT64_MAX, pickTok = 0; bool pickNoOut = false;
        for (unsigned i = 0; i < baldurvideo::stream::Credits; ++i) {
          const auto &f = s->frames.frames[i];
          if ((f.phase == baldurvideo::stream::Phase::Queued || f.phase == baldurvideo::stream::Phase::SyncQueued ||
               f.phase == baldurvideo::stream::Phase::Submitted) && !s->frameDbufSent[i] && !s->inputs[i].dropNoOutput && f.serial < pickSerial) {
            pickSerial = f.serial; pickIdx = int(i); pickTok = f.token; pickNoOut = (f.flags & 2) != 0 || s->tiles;
          }
        }
        if (pickIdx >= 0) {
          s->frameDbufSent[pickIdx] = true;
          if (!pickNoOut) { s->zcDbufPending = true; s->zcDbufToken = pickTok; s->zcDbufFrameIdx = pickIdx; }
        }
        IOLockUnlock(s->lock);
        if (pickIdx >= 0) {
          progress = true;
          if (pickNoOut) {
            const int rrc = baldur_video_native_raw_requeue(s->native, uint32_t(freeIdx), 0, -1);
            if (rrc) { failure(s, 74, rrc); break; }
          } else if (!sendDbuf(s, pickTok)) { s->zcDbufPending = false; s->zcDbufToken = 0; s->zcDbufFrameIdx = -1; break; }
        }
      }
    }
    IOLockLock(s->lock);
    auto *queued = s->frames.nextQueued(); int chosen = queued ? int(queued - s->frames.frames) : -1;
    const bool dropChosen = chosen >= 0 && s->inputs[chosen].dropNoOutput;
    if (dropChosen) {
      bool earlierInFlight = false;
      for (unsigned i = 0; i < baldurvideo::stream::Credits; ++i) {
        const auto &f = s->frames.frames[i];
        if (f.phase != baldurvideo::stream::Phase::Free && f.serial < queued->serial) { earlierInFlight = true; break; }
      }
      if (earlierInFlight || s->current || s->zcDbufPending || s->frame.hasFrame()) {
        chosen = -1;
      } else {
        s->inputs[chosen].dropNoOutput = false;
        queued->phase = baldurvideo::stream::Phase::Delivering;
        s->current = true; s->currentAccepted = true; s->currentToken = queued->token;
      }
    } else if (chosen >= 0 && s->zcReady && !(queued->flags & 2) && !s->frameDbufSent[chosen]) {
      chosen = -1;
    }
    IOLockUnlock(s->lock);
    if (dropChosen && chosen >= 0) {
      progress = true;
      if (s->tiles) emitTile(s, unsigned(chosen), 0, false); else emitFrame(s, 0);
    } else if (chosen >= 0) {
      auto &in = s->inputs[chosen]; auto &record = s->frames.frames[chosen];
      const int rc = baldur_video_native_submit(s->native, in.bytes, in.size, record.token, &s->config);
      if (rc < 0) { failure(s, 70, rc); break; }
      if (!rc) {
        progress = true;
        IOFreeData(in.bytes, in.allocBytes); in = {};
        IOLockLock(s->lock); if (!s->stopping) record.phase = baldurvideo::stream::Phase::Submitted; IOLockUnlock(s->lock);
        if (!s->zcReady) {
          if (!baldur_video_native_zerocopy_init(s->native)) { failure(s, 70, kNoMemory); break; }
          baldurvideo::native::Layout l;
          if (!baldur_video_native_layout(s->native, &l)) { failure(s, 70, kBadState); break; }
          const auto wantA = baldurvideo::zerocopy::directAttributes(l.width, l.height, l.codedWidth, l.codedHeight, l.bitdepth);
          if (!s->tiles && (wantA.extendedPixelsRight != s->dpbaExtRight || wantA.extendedPixelsBottom != s->dpbaExtBottom))
            attributes(s, l.codedWidth, l.codedHeight);
          s->zcReady = true;
        }
      }
    }
    IOLockLock(s->lock); const bool finish = s->finishWanted; const bool rejectedPending = s->rejected.count != 0; IOLockUnlock(s->lock);
    if (finish && chosen < 0 && !s->current && !s->zcDbufPending && !s->frame.hasFrame() && !rejectedPending) {
      IOLockLock(s->lock); const bool done = s->frames.pending == 0;
      Header h; h.type = s->finishType; h.request = s->finishRequest; memcpy(h.uuid, s->uuid, 16);
      const bool answered = done && !s->stopping && !s->invalidating && !s->firstError;
      if (answered) { s->finishWanted = false; status(s->client, h, 0); progress = true; }
      IOLockUnlock(s->lock);
    }
    if (progress) continue;
    const uint64_t nativeDeadlineUs = baldur_video_native_deadline_us(s->native);
    uint64_t deadlineUs = nativeDeadlineUs;
    IOLockLock(s->lock);
    const bool stoppingNow = s->stopping || s->invalidating || s->firstError;
    const bool guestWaiting = s->guest.type && !s->guest.replied;
    if (guestWaiting) {
      const uint64_t d = s->guest.deadline * 1000ull;
      if (d < deadlineUs) deadlineUs = d;
    }
    for (const auto &f : s->frames.frames) {
      if (f.phase != baldurvideo::stream::Phase::Free && f.completion.synchronous && !f.completion.replied) {
        const uint64_t d = f.completion.deadline * 1000ull;
        if (d < deadlineUs) deadlineUs = d;
      }
    }
    for (unsigned i = 0; i < baldurvideo::stream::Credits; ++i) {
      if (s->inputs[i].reply) {
        const uint64_t d = s->inputs[i].deadline * 1000ull;
        if (d < deadlineUs) deadlineUs = d;
      }
    }
    IOLockUnlock(s->lock);
    if (stoppingNow) continue;
    const uint64_t irqBefore = baldur_video_native_irq_count();
    const int waited = baldur_video_native_wait(seen, deadlineUs);
    if (waited == 1 || waited == 2) ++s->workerWakeups;
    if ((waited == 2 || waited == 3) && nativeDeadlineUs != UINT64_MAX && !guestWaiting && baldur_video_native_irq_count() == irqBefore) {
      ++s->irqMissed;
      IOLog("BaldurVideoVT: progress timeout without decoder IRQ, polling HFI queue (session %u missed %llu irqs %llu)\n",
            s->native, (unsigned long long)s->irqMissed, (unsigned long long)irqBefore);
      if (deadlineUs < nativeDeadlineUs) {
        const int rc = baldur_video_native_poll(s->native, &s->frame);
        if (rc < 0) { failure(s, 70, rc); break; }
      }
    }
  }
  IOLockLock(s->lock); const bool invalidated = s->invalidating; s->stopping = true; s->guest.cancel();
  const bool finish = s->finishWanted; const uint64_t finishID = s->finishRequest; s->finishWanted = false;
  if (!invalidated && s->current && !s->currentAccepted && !s->currentEmitted) {
    uint8_t b[160]; Writer w(b, sizeof b); w.header(cc("Demt"), FlagHostRequest, s->uuid, s->nextRequest++);
    w.s64(cc(",frm"), int64_t(s->currentToken)); w.s32(cc(",err"), kDecodeError); w.u32(cc(",inf"), 3);
    IOLockUnlock(s->lock); send(s->client, w, b); IOLockLock(s->lock);
  }
  if (s->tiles) for (unsigned i = 0; i < baldurvideo::stream::Credits; ++i)
    if (baldurvideo::stream::exitEmit(s->frames.frames[i], true, invalidated)) {
      uint8_t b[192]; Writer w(b, sizeof b);
      completionMessage(s, w, s->nextRequest++, int64_t(s->frames.frames[i].token), kDecodeError, 3, s->tile[i].canvas);
      IOLockUnlock(s->lock); send(s->client, w, b); IOLockLock(s->lock);
    }
  for (auto &f : s->frames.frames) if (f.phase != baldurvideo::stream::Phase::Free && f.completion.synchronous) {
    syncReply(s, f, kDecodeError); f.phase = baldurvideo::stream::Phase::Emitted;
  }
  for (unsigned i = 0; i < baldurvideo::stream::Credits; ++i) if (s->inputs[i].reply) {
    const uint64_t req = s->inputs[i].reply;
    s->inputs[i].reply = s->inputs[i].deadline = 0;
    const auto plan = baldurvideo::stream::heldCleanupPlan(invalidated, kDecodeError);
    uint8_t b[128]; Writer w(b, sizeof b); w.header(replyType(s), FlagReply, s->uuid, req);
    w.s32(cc(",err"), plan.error); w.u32(cc(",inf"), plan.info);
    IOLockUnlock(s->lock); const bool sent = send(s->client, w, b); IOLockLock(s->lock);
    baldurvideo::stream::completeHeldReply(s->frames.frames[i], plan, sent);
  }
  contract::RejectedFrame rejection;
  while (s->rejected.pop(rejection)) if (!invalidated) {
    uint8_t b[160]; Writer w(b, sizeof b); w.header(cc("Demt"), FlagHostRequest, s->uuid, s->nextRequest++);
    w.s64(cc(",frm"), rejection.token); w.s32(cc(",err"), kDecodeError); w.u32(cc(",inf"), 3);
    IOLockUnlock(s->lock); send(s->client, w, b); IOLockLock(s->lock);
  }
  if (!s->tiles) for (auto &f : s->frames.frames) if (baldurvideo::stream::exitEmit(f, false, invalidated)) {
    uint8_t b[160]; Writer w(b, sizeof b); w.header(cc("Demt"), FlagHostRequest, s->uuid, s->nextRequest++);
    w.s64(cc(",frm"), int64_t(f.token)); w.s32(cc(",err"), kDecodeError); w.u32(cc(",inf"), 3);
    IOLockUnlock(s->lock); send(s->client, w, b); IOLockLock(s->lock); f.phase = baldurvideo::stream::Phase::Emitted;
  }
  s->frames.cancel(); IOLockUnlock(s->lock);
  baldur_video_native_cancel(s->native);
  if (s->frame.hasFrame()) baldur_video_native_frame_release(s->native, &s->frame);
  s->closeError = baldur_video_native_close(s->native);
  releaseSurfaces(s);
  IOLog("BaldurVideoVT: surface final lookups %u refused %u\n", s->surfaceLookups, s->surfaceRefusals);
  s->zcReady = false; s->zcDbufPending = false; s->zcDbufToken = 0; s->zcDbufFrameIdx = -1;
  for (unsigned i = 0; i < baldurvideo::stream::Credits; ++i) s->frameDbufSent[i] = false;
  for (auto &in : s->inputs) if (in.bytes) { IOFreeData(in.bytes, in.allocBytes); in = {}; }
  if (finish) { Header h; h.type = s->finishType; h.request = finishID; memcpy(h.uuid, s->uuid, 16); status(s->client, h, kDecodeError); }
  const uint64_t sessionIrqs = baldur_video_native_irq_count() - irqStart;
  IOLog("BaldurVideoVT: worker close session %u status %d cancelled %u high-water %u copy=%llu(total=%lluus,max=%lluus) irqs=%llu wakeups=%llu zc=%llu/%llu(%s)\n",
        s->native, s->closeError, s->frames.cancelled, s->frames.highWater,
        (unsigned long long)s->copyFrames, (unsigned long long)s->copyTotalUs, (unsigned long long)s->copyMaxUs,
        (unsigned long long)sessionIrqs, (unsigned long long)s->workerWakeups,
        (unsigned long long)s->zcFrames, (unsigned long long)s->zcRefused, s->zcLastRefusal);
  IOLockLock(s->lock); s->native = 0; s->workerRunning = false; IOLockWakeup(s->lock, &s->workerRunning, false); IOLockUnlock(s->lock);
  thread_terminate(current_thread());
}

void teardown(Session *s) {
  IOLockLock(s->lock);
  s->invalidating = true;
  s->stopping = true;
  baldur_video_native_wake();
  while (s->starting) IOLockSleep(s->lock, &s->starting, THREAD_UNINT);
  while (s->workerRunning) IOLockSleep(s->lock, &s->workerRunning, THREAD_UNINT);
  while (s->tearingDown) IOLockSleep(s->lock, &s->tearingDown, THREAD_UNINT);
  s->tearingDown = true;
  const uint32_t native = s->native;
  s->native = 0;
  IOLockUnlock(s->lock);

  IOLockLock(s->fragLock);
  s->frag.reset([](void *p, uint32_t sz) { IOFreeData(p, sz); });
  IOLockUnlock(s->fragLock);

  if (native) {
    const int cerr = baldur_video_native_close(native);
    IOLockLock(s->lock);
    s->closeError = cerr;
    IOLockUnlock(s->lock);
  }
  releaseSurfaces(s);

  IOLockLock(s->lock);
  const int cerr = s->closeError;
  s->tearingDown = false;
  IOLockWakeup(s->lock, &s->tearingDown, false);
  IOLockUnlock(s->lock);
  IOLog("BaldurVideoVT: invalidate safe worker-joined 1 surfaces-released 1 close-status %d\n", cerr);
}

void destroy(Session *s) {
  if (!s) return;
  teardown(s);
  if (s->fragLock) IOLockFree(s->fragLock);
  if (s->lock) IOLockFree(s->lock);
  delete s;
}

Session *find(Client *c, const uint8_t uuid[16]) {
  for (Session *s : c->sessions) if (s && !memcmp(s->uuid, uuid, 16)) return s;
  return nullptr;
}

Session *retainSessionLocked(Client *c, const uint8_t uuid[16]) {
  Session *s = find(c, uuid);
  if (s) ++s->refs;
  return s;
}

void releaseSession(Client *c, Session *s) {
  if (!s) return;
  bool last = false;
  IOLockLock(c->lock);
  if (--s->refs == 0) last = true;
  IOLockUnlock(c->lock);
  if (last) destroy(s);
}

bool descriptor(Client *c, const Header &h, const uint8_t *m, uint32_t n, contract::FormatReport &r, baldurvideo::codec::Config *config) {
  const bool valid = contract::formatRequest(m, n, r, config);
  IOLog("BaldurVideoVT: format %c%c%c%c req %llu pid %d codec %08x %ux%u ext %u cfg %u decision %s\n",
        int(h.type >> 24), int((h.type >> 16) & 255), int((h.type >> 8) & 255), int(h.type & 255),
        (unsigned long long)h.request, c->pid, r.codec, r.width, r.height, r.extensionBytes, r.avcBytes, r.decision);
  return valid;
}

void attributes(Session *s, uint32_t codedW, uint32_t codedH) {
  Plist *p = new Plist(); if (!p) { failure(s, 10, kNoMemory); return; }
  uint8_t b[768];
  const int attrs = contract::pixelBufferAttributes(*p, s->config.s.width, s->config.s.height, codedW, codedH, s->config.pixelFormat(), s->config.depth);
  Writer w(b, sizeof b); w.header(cc("Dpba"), 0, s->uuid, 0); w.plist(cc(",pba"), *p, attrs); send(s->client, w, b); delete p;
  const auto a = baldurvideo::zerocopy::directAttributes(s->config.s.width, s->config.s.height, codedW, codedH, s->config.depth);
  s->dpbaExtRight = a.extendedPixelsRight;
  s->dpbaExtBottom = a.extendedPixelsBottom;
  IOLog("BaldurVideoVT: Dpba active %ux%u coded %ux%u codec %08x format %08x depth %u bprAlign %u planeAlign %u extBottom %u extRight %u\n",
        s->config.s.width, s->config.s.height, codedW, codedH, s->config.format(), s->config.pixelFormat(), s->config.depth,
        a.bytesPerRowAlignment, a.planeAlignment, a.extendedPixelsBottom, a.extendedPixelsRight);
}

int start(Session *s, const Header &h, const uint8_t *m, uint32_t n, bool tiles) {
  IOLockLock(s->lock);
  if (s->started || s->starting || s->stopping || s->invalidating) {
    IOLockUnlock(s->lock);
    return kBadState;
  }
  s->starting = true;
  IOLockUnlock(s->lock);

  auto finishStartFail = [&](int err, uint32_t closeId = 0) {
    if (closeId) {
      const int cerr = baldur_video_native_close(closeId);
      IOLockLock(s->lock);
      s->closeError = cerr;
      s->starting = false;
      IOLockWakeup(s->lock, &s->starting, false);
      IOLockUnlock(s->lock);
      return err;
    }
    IOLockLock(s->lock);
    s->starting = false;
    IOLockWakeup(s->lock, &s->starting, false);
    IOLockUnlock(s->lock);
    return err;
  };

  contract::FormatReport r;
  if (!descriptor(s->client, h, m, n, r, &s->config) || s->config.format() != s->selectedCodec) {
    return finishStartFail(kUnsupported);
  }
  uint32_t nativeId = 0;
  const int rc = baldur_video_native_open(&nativeId);
  if (rc) return finishStartFail(rc == -16 ? kNotAvailableNow : kDecodeError);
  if (const int prc = baldur_video_native_prepare(nativeId, &s->config)) {
    return finishStartFail(prc == -16 ? kNotAvailableNow : kDecodeError, nativeId);
  }

  // Allocate & build tile requirements only AFTER baldur_video_native_prepare() returns,
  // off the 16 KiB XNU kernel stack.
  constexpr uint32_t kReqBytes = contract::kTdsrMaxBytes;
  uint8_t *requirements = nullptr;
  uint32_t requirementsLen = 0;
  if (tiles) {
    Plist *p = new Plist();
    requirements = p ? static_cast<uint8_t *>(IOMallocData(kReqBytes)) : nullptr;
    if (!p || !requirements) {
      if (requirements) IOFreeData(requirements, kReqBytes);
      delete p;
      return finishStartFail(kNoMemory, nativeId);
    }
    Writer w(requirements, kReqBytes);
    w.header(cc("TDsr"), 0, s->uuid, 0);
    const int cba = contract::canvasAttributes(*p, s->config.pixelFormat());
    w.plist(cc(",cba"), *p, cba);
    p->reset();
    const int tdr = contract::tileRequirements(*p, *baldurvideo::caps::findById(s->config.codec()));
    w.plist(cc(",tdr"), *p, tdr);
    delete p;
    if (!w.ok()) {
      IOLog("BaldurVideoVT: dsts TDsr serialize overflow cap=%u codec=%08x\n", kReqBytes, s->config.format());
      IOFreeData(requirements, kReqBytes);
      return finishStartFail(kNoMemory, nativeId);
    }
    requirementsLen = w.size();
  }

  const auto initAttr = baldurvideo::zerocopy::directAttributes(s->config.s.width, s->config.s.height,
                                                                s->config.s.codedWidth, s->config.s.codedHeight, s->config.depth);
  IOLockLock(s->lock);
  if (s->stopping || s->invalidating) {
    IOLockUnlock(s->lock);
    if (requirements) IOFreeData(requirements, kReqBytes);
    return finishStartFail(kBadState, nativeId);
  }
  s->native = nativeId;
  s->dpbaExtRight = initAttr.extendedPixelsRight;
  s->dpbaExtBottom = initAttr.extendedPixelsBottom;
  s->tiles = tiles;
  s->started = true;
  s->workerRunning = true;
  IOLockUnlock(s->lock);

  thread_t t = nullptr;
  if (kernel_thread_start(worker, s, &t) != KERN_SUCCESS) {
    if (requirements) IOFreeData(requirements, kReqBytes);
    IOLockLock(s->lock);
    s->stopping = true;
    const uint32_t closeId = s->native;
    s->native = 0;
    IOLockUnlock(s->lock);
    int cerr = 0;
    if (closeId) {
      cerr = baldur_video_native_close(closeId);
    }
    IOLockLock(s->lock);
    if (closeId) s->closeError = cerr;
    s->workerRunning = false;
    s->starting = false;
    IOLockWakeup(s->lock, &s->workerRunning, false);
    IOLockWakeup(s->lock, &s->starting, false);
    IOLockUnlock(s->lock);
    return kNoMemory;
  }
  thread_deallocate(t);
  if (tiles) {
    const bool sent = sendRaw(s->client, requirements, requirementsLen);
    IOFreeData(requirements, kReqBytes);
    if (!sent) {
      failure(s, 21, kDecodeError);
      IOLockLock(s->lock);
      s->stopping = true;
      s->starting = false;
      IOLockWakeup(s->lock, &s->starting, false);
      IOLockUnlock(s->lock);
      baldur_video_native_wake();
      IOLog("BaldurVideoVT: dsts TDsr send failed session %u len=%u\n", nativeId, requirementsLen);
      return kDecodeError;
    }
  } else {
    attributes(s, s->config.s.codedWidth, s->config.s.codedHeight);
  }
  IOLockLock(s->lock);
  s->starting = false;
  IOLockWakeup(s->lock, &s->starting, false);
  IOLockUnlock(s->lock);
  IOLog("BaldurVideoVT: %s native session %u %ux%u codec %08x profile %u level %u depth %u\n", tiles ? "dsts tile" : "dsta",
        nativeId, s->config.s.width, s->config.s.height, s->config.format(), s->config.s.profile, s->config.s.level, s->config.depth);
  return 0;
}

int admit(Session *s, uint64_t request, contract::InputReport &r, baldurvideo::vtsurface::Caller &canvas) {
  IOLockLock(s->lock);
  if (!s->started || s->stopping || s->firstError || s->finishWanted || s->frames.pending == baldurvideo::stream::Credits ||
      s->frames.find(uint64_t(r.token))) {
    IOLockUnlock(s->lock); r.decision = "state-or-credit-or-duplicate"; return kBadState;
  }
  bool dropNoOutput = false;
  uint32_t hevcType = 0;
  int32_t hevcPoc = 0;
  auto nextHevcPoc = s->hevcPoc;
  uint64_t nextDecodeOrder = s->hevcDecodeOrder;
  if (s->config.isHevc()) {
    if (!r.picture.hasPoc) { IOLockUnlock(s->lock); r.decision = "hevc-poc-invalid"; return kBadData; }
    hevcType = r.picture.nalType;
    const bool irap = hevcType >= 16 && hevcType <= 21;
    const bool firstIrap = s->hevcAccess.phase() == baldurvideo::hevcra::Phase::WaitingFirstIrap;
    const bool resetMsb = irap && (firstIrap || hevcType != 21);
    bool pocOk = false;
    hevcPoc = nextHevcPoc.compute(r.picture.pocLsb, r.picture.pocBits, resetMsb, &pocOk);
    if (!pocOk) { IOLockUnlock(s->lock); r.decision = "hevc-poc-overflow"; return kBadData; }
    const uint64_t decodeOrder = nextDecodeOrder + 1;
    auto previewAccess = s->hevcAccess;
    const auto decision = previewAccess.admit({hevcType, hevcPoc, decodeOrder});
    if (decision == baldurvideo::hevcra::Decision::Reject) {
      IOLockUnlock(s->lock); r.decision = "hevc-random-access"; return kBadData;
    }
    nextHevcPoc.commit(hevcType, r.picture.temporalId, r.picture.pocLsb, hevcPoc);
    nextDecodeOrder = decodeOrder;
    dropNoOutput = (decision == baldurvideo::hevcra::Decision::DropNoOutput);
  }
  const bool first = !dropNoOutput && !s->nativeInputSubmitted;
  const uint32_t extra = first ? s->config.parameterBytes() : 0u;
  if (r.bytes > contract::kMaxAuBytes || extra > contract::kMaxAuBytes - r.bytes) {
    IOLockUnlock(s->lock); r.decision = "sample-too-large"; return kBadData;
  }
  uint8_t *input = nullptr; uint32_t allocSize = 0, normalized = 0;
  if (!dropNoOutput) {
    allocSize = r.bytes + extra;
    input = static_cast<uint8_t *>(IOMallocData(allocSize));
    if (!input) { IOLockUnlock(s->lock); r.decision = "no-memory"; return kNoMemory; }
    normalized = contract::normalize(r.data, r.bytes, input, allocSize, s->config, first);
    if (!normalized) { IOLockUnlock(s->lock); IOFreeData(input, allocSize); r.decision = "normalize-failed"; return kBadData; }
  }
  auto *record = s->frames.accept(uint64_t(r.token), r.flags, false);
  if (!record) { IOLockUnlock(s->lock); if (input) IOFreeData(input, allocSize); r.decision = "credit-or-duplicate"; return kBadState; }
  if (s->config.isHevc()) {
    (void)s->hevcAccess.admit({hevcType, hevcPoc, nextDecodeOrder});
    s->hevcPoc = nextHevcPoc;
    s->hevcDecodeOrder = nextDecodeOrder;
  }
  if (!dropNoOutput) s->nativeInputSubmitted = true;
  record->completion.begin(r.flags, request, nowMs());
  const unsigned index = unsigned(record - s->frames.frames);
  s->inputs[index] = {input, normalized, allocSize, 0, 0, dropNoOutput};
  s->frameDbufSent[index] = false;
  if (s->tiles) { s->tile[index].at = r.at; memcpy(s->tile[index].canvas, r.canvas, 16); s->tile[index].surface = canvas; canvas = {}; }
  baldur_vthost_frames_in = baldur_vthost_frames_in + 1;
  return 0;
}

int queue(Session *s, const uint8_t *m, uint32_t n, uint64_t request, contract::InputReport &r, bool tile, const uint32_t *ids, unsigned surfaces) {
  IOLockLock(s->lock);
  const bool ready = s->started && !s->stopping && !s->firstError;
  const bool sessionTiles = s->tiles;
  IOLockUnlock(s->lock);
  if (!ready) { r.decision = "not-started"; return kBadState; }
  if (tile != sessionTiles || !contract::inputRequest(m, n, r, &s->config, tile)) return kBadData;
  baldurvideo::vtsurface::Caller canvas;
  if (tile && (surfaces != 1 || !ids || !baldurvideo::vtsurface::resolve(s->client->task, ids[0], canvas) ||
               !contract::placement(canvas.layout, s->config.pixelFormat(), s->config.s.width, s->config.s.height, r.at))) {
    baldurvideo::vtsurface::release(canvas); r.decision = "tile-canvas"; return kBadData;
  }
  const int rc = admit(s, request, r, canvas);
  baldurvideo::vtsurface::release(canvas);
  if (!rc && tile && s->frames.accepted == 1) {
    const auto &v = s->tile[unsigned(s->frames.find(uint64_t(r.token)) - s->frames.frames)].surface.layout;
    IOLog("BaldurVideoVT: dtil first canvas session %u format %08x %llux%llu bytes %llu crop %ux%u at %u,%u\n",
          s->native, v.format, (unsigned long long)v.plane[0].width, (unsigned long long)v.plane[0].height,
          (unsigned long long)v.size, r.at.width, r.at.height, r.at.dx, r.at.dy);
  }
  return rc;
}

void inventory(Client *c, const Header &h) {
  constexpr uint32_t kInventoryBytes = 4096u;
  Plist *p = new Plist(); if (!p) { status(c, h, kNoMemory); return; }
  uint8_t *b = static_cast<uint8_t *>(IOMallocData(kInventoryBytes));
  if (!b) { delete p; status(c, h, kNoMemory); return; }
  int entries[baldurvideo::caps::kCodecCount] = {};
  const bool ready = baldur_video_native_ready();
  unsigned n = 0;
  if (h.type == cc("decs") && ready) {
    for (unsigned i = 0; i < baldurvideo::caps::kCodecCount; ++i)
      entries[n++] = contract::inventoryEntry(*p, baldurvideo::caps::kCodecs[i]);
  }
  // M13 is decode-only: encs returns an empty encoder inventory cleanly.
  const int list = p->array(entries, n);
  Writer w(b, kInventoryBytes);
  w.header(h.type, FlagReply, h.uuid, h.request);
  w.plist(h.type == cc("decs") ? cc(",dec") : cc(",enc"), *p, list);
  w.u32(cc(",ver"), 6);
  send(c, w, b);
  IOFreeData(b, kInventoryBytes);
  delete p;
  IOLog("BaldurVideoVT: inventory %c%c%c%c ver6 ready=%u count=%u (pid %d)\n",
        int(h.type >> 24), int((h.type >> 16) & 255), int((h.type >> 8) & 255), int(h.type & 255),
        unsigned(ready), n, c->pid);
}

void capabilities(Client *c, const Header &h, const uint8_t *m, uint32_t n) {
  int32_t codec = 0, version = 0;
  const baldurvideo::caps::CodecCaps *ccaps = paramS32(m, n, cc(",cod"), codec) ? baldurvideo::caps::findByFourcc(uint32_t(codec)) : nullptr;
  const bool supported = ccaps && paramS32(m, n, cc(",ver"), version) && version == 6 && baldur_video_native_ready();
  if (!supported) { status(c, h, kUnsupported); return; }
  constexpr uint32_t kCapabilitiesBytes = 2048u;
  Plist *p = new Plist(); if (!p) { status(c, h, kNoMemory); return; }
  uint8_t *b = static_cast<uint8_t *>(IOMallocData(kCapabilitiesBytes));
  if (!b) { delete p; status(c, h, kNoMemory); return; }
  const int root = contract::capabilities(*p, *ccaps);
  Writer w(b, kCapabilitiesBytes);
  w.header(h.type, FlagReply, h.uuid, h.request); w.s32(cc(",err"), 0); w.u32(cc(",ver"), 6); w.plist(cc(",dca"), *p, root);
  send(c, w, b);
  IOFreeData(b, kCapabilitiesBytes);
  delete p;
  IOLog("BaldurVideoVT: dcap codec %08x ver6 maxLevel %u maxBits %u (pid %d)\n",
        uint32_t(codec), ccaps->maxLevel, ccaps->maxBitDepth, c->pid);
}

void properties(Client *c, Session *s, const Header &h, bool value) {
  Plist *p = new Plist(); if (!p) { status(c, h, kNoMemory); return; }
  uint8_t b[512]; int root;
  if (value) {
    bool hardware = false;
    if (s) { IOLockLock(s->lock); hardware = s->started && !s->stopping; IOLockUnlock(s->lock); }
    root = p->boolean(hardware);
  } else {
    const int keys[] = {p->string("PropertyType"), p->string("ReadWriteStatus")};
    const int values[] = {p->string("Boolean"), p->string("ReadOnly")};
    const int name = p->string("UsingHardwareAcceleratedVideoDecoder"), type = p->dict(keys, values, 2);
    root = p->dict(&name, &type, 1);
  }
  Writer w(b, sizeof b); w.header(h.type, FlagReply, h.uuid, h.request); w.s32(cc(",err"), 0);
  w.plist(value ? cc(",val") : cc(",sup"), *p, root);
  send(c, w, b); delete p;
}
} // namespace

extern "C" {
bool baldur_vthost_available(void) { return baldur_video_native_ready(); }

void *baldur_vthost_client_open(void *transport, bool (*sendFn)(void *, const uint8_t *, uint32_t), task_t task, int pid) {
  Client *c = new Client(); if (!c) return nullptr;
  c->lock = IOLockAlloc(); if (!c->lock) { delete c; return nullptr; }
  c->transport = transport; c->send = sendFn; c->task = task; c->pid = pid;
  return c;
}

void baldur_vthost_client_close(void *host) {
  Client *c = static_cast<Client *>(host); if (!c) return;
  for (Session *&s : c->sessions) {
    Session *cur = s;
    s = nullptr;
    if (cur) releaseSession(c, cur);
  }
  IOLockFree(c->lock);
  delete c;
}

int baldur_vthost_message(void *host, const uint8_t *m, uint32_t n, const uint32_t *ids, unsigned surfaces) {
  Client *c = static_cast<Client *>(host); Header h;
  if (!c || !m || n > contract::kMaxMessageBytes || !header(m, n, h)) return -1;
  if (h.type == cc("dcan") && h.flags != FlagRequest && h.flags != 0) return -1;
  if (!contract::message(m, n)) return -1;
  if (isEncoderMessage(h.type)) {
    if (h.flags & FlagRequest) status(c, h, kUnsupported);
    return 0;
  }
  if (h.flags == FlagGuestReply) {
    IOLockLock(c->lock); Session *s = retainSessionLocked(c, h.uuid); IOLockUnlock(c->lock);
    if (!s) return -1;
    IOLockLock(s->lock); const bool expected = s->guest.matches(h.request, h.type) && !s->guest.expired(nowMs()) && !s->stopping; IOLockUnlock(s->lock);
    if (!expected) { releaseSession(c, s); return -1; }
    int32_t error = 0; paramS32(m, n, cc(",err"), error); Param uuid; bool hasSurface = false;
    if (h.type == cc("Dbuf") && !error) {
      hasSurface = surfaces == 1 && param(m, n, cc(",uui"), uuid) && uuid.type == cc("=uui") && uuid.size == 16;
      if (!hasSurface) error = kDecodeError;
    }
    bool woke = false;
    IOLockLock(s->lock);
    if (s->guest.matches(h.request, h.type) && !s->guest.expired(nowMs()) && !s->stopping) {
      s->replyError = error; s->replyHasSurface = hasSurface;
      if (hasSurface) { s->replySurfaceID = ids[0]; memcpy(s->replyUuid, uuid.value, 16); }
      s->guest.reply(h.request, h.type); woke = true;
    }
    IOLockUnlock(s->lock);
    if (woke) baldur_video_native_wake();
    releaseSession(c, s);
    return 0;
  }
  const bool sample = h.type == cc("dfrm") || h.type == cc("dtil");
  const bool fragment = (h.flags == FlagFragment && sample);
  if (!fragment && h.flags != FlagRequest && h.flags != 0) {
    if (sample)
      IOLog("BaldurVideoVT: dfrm rejected pid %d request %llu flags %u decision message-flags status %d\n", c->pid, (unsigned long long)h.request, h.flags, kBadData);
    return kBadData;
  }
  if (h.type == cc("decs") || h.type == cc("encs")) { inventory(c, h); return 0; }
  if (h.type == cc("dcap")) { capabilities(c, h, m, n); return 0; }
  if (h.type == cc("+dec")) {
    int32_t codec = 0;
    const baldurvideo::caps::CodecCaps *ccaps = paramS32(m, n, cc(",cod"), codec) ? baldurvideo::caps::findByFourcc(uint32_t(codec)) : nullptr;
    if (!ccaps) { status(c, h, kUnsupported); return 0; }
    Session *created = new Session();
    if (created) {
      created->lock = IOLockAlloc();
      created->fragLock = IOLockAlloc();
    }
    if (!created || !created->lock || !created->fragLock) {
      if (created) {
        if (created->fragLock) IOLockFree(created->fragLock);
        if (created->lock) IOLockFree(created->lock);
        delete created;
      }
      status(c, h, kNoMemory);
      return 0;
    }
    created->selectedCodec = uint32_t(codec);
    created->client = c;
    memcpy(created->uuid, h.uuid, 16);

    int err = 0;
    IOLockLock(c->lock);
    if (find(c, h.uuid)) {
      err = kUnsupported;
    } else {
      Session **slot = nullptr;
      for (Session *&e : c->sessions) if (!e) { slot = &e; break; }
      if (!slot) err = kNotAvailableNow;
      else *slot = created;
    }
    IOLockUnlock(c->lock);
    if (err) {
      IOLockFree(created->fragLock);
      IOLockFree(created->lock);
      delete created;
      status(c, h, err);
      return 0;
    }
    baldur_vthost_sessions = baldur_vthost_sessions + 1;
    Plist *p = new Plist();
    if (!p) status(c, h, kNoMemory);
    else {
      uint8_t b[320]; const int key = p->string("VTHostBuildVersion"), value = p->string("BaldurVideo native VPU4 AVC HEVC VP9 AV1");
      const int info = p->dict(&key, &value, 1);
      Writer w(b, sizeof b); w.header(h.type, FlagReply, h.uuid, h.request); w.s32(cc(",err"), 0); w.u32(cc(",ver"), 6); w.plist(cc(",hin"), *p, info);
      send(c, w, b); delete p;
    }
    IOLog("BaldurVideoVT: +dec selected %s codec %08x pid %d\n", ccaps->vtId, uint32_t(codec), c->pid);
    return 0;
  }
  if (h.type == cc("-dec")) {
    Session *removed = nullptr;
    IOLockLock(c->lock);
    for (Session *&e : c->sessions) {
      if (e && !memcmp(e->uuid, h.uuid, 16)) { removed = e; e = nullptr; break; }
    }
    IOLockUnlock(c->lock);
    if (!removed) {
      if (h.flags & FlagRequest) status(c, h, kBadState);
      return 0;
    }
    teardown(removed);
    releaseSession(c, removed);
    return 0;
  }

  IOLockLock(c->lock);
  Session *s = retainSessionLocked(c, h.uuid);
  IOLockUnlock(c->lock);
  if (!s) {
    if (sample) {
      IOLog("BaldurVideoVT: %c%c%c%c rejected pid %d request %llu decision unowned-session status %d\n",
            int(h.type >> 24), int((h.type >> 16) & 255), int((h.type >> 8) & 255), int(h.type & 255), c->pid, (unsigned long long)h.request, kBadState);
      return kBadState;
    }
    if (h.flags & FlagRequest) status(c, h, kBadState);
    return 0;
  }

  int result = 0;
  switch (h.type) {
    case cc("dsta"): case cc("dsts"): status(c, h, start(s, h, m, n, h.type == cc("dsts"))); break;
    case cc("dcan"): {
      baldurvideo::codec::Config *candidate = new baldurvideo::codec::Config();
      contract::FormatReport r; const bool valid = candidate && descriptor(c, h, m, n, r, candidate);
      IOLockLock(s->lock); const bool active = s->started && !s->stopping; IOLockUnlock(s->lock);
      const bool can = active && valid && s->config.sameFormat(*candidate); delete candidate;
      uint8_t b[128]; Writer w(b, sizeof b); w.header(h.type, FlagReply, h.uuid, h.request);
      w.s32(cc(",err"), 0); w.s32(cc(",can"), can ? 1 : 0);
      send(c, w, b);
      break;
    }
    case cc("dfrm"): case cc("dtil"): {
      auto allocFn = [](uint32_t sz) -> void * { return IOMallocData(sz); };
      auto freeFn = [](void *p, uint32_t sz) { IOFreeData(p, sz); };
      IOLockLock(s->fragLock);
      if (fragment) {
        IOLockLock(s->lock);
        const bool acceptFrag = s->started && !s->stopping && !s->firstError && !s->finishWanted;
        IOLockUnlock(s->lock);
        if (!acceptFrag) {
          s->frag.reset(freeFn);
          IOLockUnlock(s->fragLock);
          result = kBadState;
          break;
        }
        const int frc = s->frag.push(m, n, false, allocFn, freeFn);
        IOLockUnlock(s->fragLock);
        if (frc) result = frc;
        break;
      }
      const uint8_t *msg = m; uint32_t msgLen = n; bool usedFrag = false;
      if (s->frag.active()) {
        IOLockLock(s->lock);
        const bool acceptFrag = s->started && !s->stopping && !s->firstError && !s->finishWanted;
        IOLockUnlock(s->lock);
        if (!acceptFrag) {
          s->frag.reset(freeFn);
          IOLockUnlock(s->fragLock);
          result = kBadState;
          break;
        }
        const int frc = s->frag.push(m, n, true, allocFn, freeFn);
        if (frc) {
          IOLockUnlock(s->fragLock);
          result = frc;
          break;
        }
        msg = s->frag.buf; msgLen = s->frag.totalBytes(); usedFrag = true;
      }
      contract::InputReport r;
      const int error = queue(s, msg, msgLen, h.request, r, h.type == cc("dtil"), ids, surfaces);
      if (error) {
        if (usedFrag) s->frag.reset(freeFn);
        IOLockUnlock(s->fragLock);
        IOLog("BaldurVideoVT: %s rejected pid %d request %llu token %lld flags %u bytes %u decision %s status %d\n",
              s->tiles ? "dtil" : "dfrm", c->pid, (unsigned long long)h.request, (long long)r.token, r.flags, r.bytes, r.decision, error);
        result = error;
        break;
      }
      auto *f = s->frames.find(uint64_t(r.token));
      const bool synchronous = !(r.flags & 1);
      const bool deferred = synchronous || !s->frames.replyReady() || s->frames.nextAdmission() != f;
      bool sent = false;
      if (!synchronous) {
        if (deferred) {
          auto &in = s->inputs[unsigned(f - s->frames.frames)]; in.reply = h.request; in.deadline = nowMs() + 900;
        } else sent = answerAdmission(s, *f, h.request);
      }
      IOLockUnlock(s->lock);
      if (usedFrag) s->frag.reset(freeFn);
      IOLockUnlock(s->fragLock);
      baldur_video_native_wake();
      if (!deferred && !sent) result = kDecodeError;
      break;
    }
    case cc("dfin"): case cc("dtfi"): {
      IOLockLock(s->fragLock);
      s->frag.reset([](void *p, uint32_t sz) { IOFreeData(p, sz); });
      IOLockUnlock(s->fragLock);
      IOLockLock(s->lock);
      const auto decision = baldurvideo::stream::finishDecision(s->started, s->invalidating, s->firstError != 0,
        s->workerRunning, s->stopping, s->finishWanted);
      const bool schedule = decision == baldurvideo::stream::FinishDecision::Schedule;
      if (schedule) { s->finishWanted = true; s->finishRequest = h.request; s->finishType = h.type; }
      IOLockUnlock(s->lock);
      if (schedule) baldur_video_native_wake();
      if (!schedule) status(c, h, decision == baldurvideo::stream::FinishDecision::Failed ? kDecodeError : kBadState);
      break;
    }
    case cc("dinv"): {
      teardown(s);
      IOLockLock(s->lock); const int cerr = s->closeError; IOLockUnlock(s->lock);
      status(c, h, cerr ? kDecodeError : 0);
      break;
    }
    case cc("dsup"): properties(c, s, h, false); break;
    case cc("dcop"): {
      Param p; char key[96] = "";
      if (param(m, n, cc(",key"), p) && plistString(p.value, p.size, key, sizeof key) && !strcmp(key, "UsingHardwareAcceleratedVideoDecoder"))
        properties(c, s, h, true);
      else status(c, h, -12900);
      break;
    }
    case cc("dset"): case cc("dmul"): status(c, h, -12900); break;
    default:
      baldur_vthost_unknown = baldur_vthost_unknown + 1;
      baldur_vthost_last_unknown = h.type;
      if (h.flags & FlagRequest) status(c, h, -12900);
      break;
  }
  releaseSession(c, s);
  return result;
}

#ifdef KERNEL
IOService **baldur_video_surface_root_slot(void) {
  static IOService *gSurfaceRoot = nullptr;
  return &gSurfaceRoot;
}
#endif

void baldur_video_vt_release_surface_root(void) {
  baldurvideo::vtsurface::releaseSurfaceRoot();
}
}
