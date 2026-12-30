// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (SM8850P / Kaanapali) Iris VPU 4.0 HFI Gen2 Decode Session State Machine.
// Adapted from onepluspad-2pro-macos VideoSession.h with mandatory SM8850P VPU 4.0 fixes:
//   1. HFI_PROP_PIPE (0x0300010b) = caps::kNumVppPipes (2) in BOTH prepareInput() and Reconfigure.
//   2. Patch 0094 input EBD flag immunity: on VPU 4.0, returned Bitstream buffers echo stale
//      picture-state / readonly (0x10) / error (0x20000000) bits in v[10]; Bitstream completions
//      ignore echoed picture/readonly/error flags while keeping v[10] & 1 release-done checks.
//   3. Portable Owner interface (readWrapperIntrStatus() / checkSmmuFault()) for both kernel
//      (BaldurVideoBringup.cpp) and host ASan+UBSan tests.
#pragma once
#include <string.h>
#include "BaldurVideoOps.h"
#include "BaldurVideoSmmuPool.h"
#include "BaldurVideoHfi.h"
#include "BaldurVideoBuffers.h"
#include "BaldurVideoStreamState.h"
#include "BaldurVideoDiagnostics.h"

namespace baldurvideo {
namespace session {

constexpr uint32_t Open = 0x01000003u, Close = 0x01000004u, Start = 0x01000005u, Stop = 0x01000006u,
                   Drain = 0x01000007u, Resume = 0x01000008u, Buffers = 0x01000009u,
                   Subscribe = 0x0100000bu, Settings = 0x0100000cu;
constexpr uint32_t kDefaultSessionId = 0x56340001u, kDefaultTimestamp = 1000000u;

constexpr uint32_t kPscIds[13] = {
  0x0300015bu,                        // 0: HFI_PROP_DECODE_ORDER_OUTPUT
  0x03000103u,                        // 1: HFI_PROP_BITSTREAM_RESOLUTION
  0x03000105u,                        // 2: HFI_PROP_CROP_OFFSETS
  0x0300010fu,                        // 3: HFI_PROP_LUMA_CHROMA_BIT_DEPTH
  0x03000120u,                        // 4: HFI_PROP_CODED_FRAMES
  0x03000124u,                        // 5: HFI_PROP_BUFFER_FW_MIN_OUTPUT_COUNT
  0x03000128u,                        // 6: HFI_PROP_PIC_ORDER_CNT_TYPE
  0x03000107u,                        // 7: HFI_PROP_PROFILE
  0x03000108u,                        // 8: HFI_PROP_LEVEL
  0x03000155u,                        // 9: HFI_PROP_SIGNAL_COLOR_INFO
  0x03000109u,                        // 10: HFI_PROP_TIER
  hfi::kHfiPropAv1FilmGrainPresent,   // 11: HFI_PROP_AV1_FILM_GRAIN_PRESENT
  hfi::kHfiPropAv1SuperBlockEnabled,  // 12: HFI_PROP_AV1_SUPER_BLOCK_ENABLED
};

struct Psc {
  uint32_t resolution = 0x014000f0u, crop[2] = {0u, 0u}, depth = 0x00080008u, coded = 1u, n = 4u,
           poc = 0u, profile = 4u, level = 18u, color = 0x14000003u, tier = 0u,
           filmGrain = 0u, superBlock = 0u;
  uint32_t returned = 0u;

  uint32_t value(unsigned i) const {
    switch (i) {
    case 1u:  return resolution;
    case 2u:  return crop[0];
    case 3u:  return depth;
    case 4u:  return coded;
    case 5u:  return n;
    case 6u:  return poc;
    case 7u:  return profile;
    case 8u:  return level;
    case 9u:  return color;
    case 10u: return tier;
    case 11u: return filmGrain;
    case 12u: return superBlock;
    default:  return 0u;
    }
  }
};

enum Stage : unsigned {
  Prepared = 0,
  Opening = 1,
  Config = 2,
  Input = 3,
  FirstPsc = 4,
  Reconfigure = 5,
  Output = 6,
  Draining = 7,
  StopRaw = 8,
  StopInput = 9,
  Closing = 10,
  Finished = 11
};

struct Result {
  int error = 0, close = 0;
  unsigned stage = 0, failedStage = 0, psc = 0, etb = 0, ebd = 0, decoded = 0, releases = 0, rawReturns = 0;
  uint32_t rawIndex = ~0u, rawBytes = 0;
  uint32_t errorType = 0, errorFlags = 0, errorPort = 0, errorId = 0, errorHeader = 0;
  bool drainAck = false, last = false, stopRaw = false, stopInput = false, closed = false;
};

struct Observation {
  Result r;
  Psc psc;
  stream::Ledger ledger;
  uint32_t sid = 0, flags = 0, outputCount = 0, queued = 0, releasing = 0, readonly = 0;
  uint64_t token = 0, deadline = 0;
  int closeRc = 0, teardownRc = 0;
  bool dmaHeld = false;

  template <class Log>
  void print(Log &l, const char *which) const {
    l.note("VPU4 session %s sid=%08x phase=%u failed=%u err=%d ETB=%u EBD=%u PSC=%u dec=%u STOP=%u/%u CLOSE=%u",
           which, sid, r.stage, r.failedStage, r.error, r.etb, r.ebd, r.psc, r.decoded,
           unsigned(r.stopRaw), unsigned(r.stopInput), unsigned(r.closed));
  }
};

template <class Owner>
class Session {
 public:
  Owner *op = nullptr;
  Layout *lp = nullptr;
  Result r;
  Psc psc;
  bool openSent = false, inputStarted = false, rawStarted = false, drainSent = false, closeSent = false, cleanup = false;
  bool failClosedCleanup = false, recoverCleanup = false, coreFatal = false;
  int cleanupError = 0;
  uint32_t stopPending = 0, picture = 0, errorSerial = 0;
  bool frameError = false, batchNoOutput = false;
  uint64_t deadline = UINT64_MAX;
  uint32_t sessionId = kDefaultSessionId;
  uint64_t token = kDefaultTimestamp;
  const uint8_t *accessUnit = nullptr;
  uint32_t accessUnitBytes = 0;
  bool inputExpectNoShow = false;
  bool streaming = true;

  uint32_t expectedPoc = 2, expectedProfile = 0, expectedLevel = 4;
  uint32_t expectedDepth = 8, expectedTier = 0;
  uint32_t activeWidth = 320, activeHeight = 240;
  Psc initialPsc;

  stream::Ledger ledger;
  struct OutputFrame {
    uint64_t token = 0;
    unsigned index = 0;
    uint32_t bytes = 0;
    int zeroCopySlot = -1;
  };
  OutputFrame outputs[stream::Credits] = {};
  unsigned outputHead = 0, outputCount = 0;
  unsigned initialRawCount = 0;
  diagnostic::History *history = nullptr;
  void (*timeoutObserver)(void *, const Session &) = nullptr;
  void *observerContext = nullptr;
  int routedError = 0;

  Session() = default;
  explicit Session(Owner &owner, Layout &l) : op(&owner), lp(&l) {}
  void bind(Owner &owner, Layout &l) {
    op = &owner;
    lp = &l;
    deadline = UINT64_MAX;
    sessionId = kDefaultSessionId;
    token = kDefaultTimestamp;
    streaming = true;
    expectedPoc = 2;
    expectedProfile = 0;
    expectedLevel = 4;
    expectedDepth = 8;
    expectedTier = 0;
    activeWidth = 320;
    activeHeight = 240;
  }
  void detach() {
    if (op) {
      op->router.remove(this);
      op = nullptr;
    }
  }
  ~Session() { detach(); }
  Session(const Session &) = delete;
  Session &operator=(const Session &) = delete;

  Owner &ownerRef() { return *op; }
  const Owner &ownerRef() const { return *op; }
  Layout &layoutRef() { return *lp; }
  const Layout &layoutRef() const { return *lp; }

  static int routed(void *self, const uint32_t *b, uint32_t bytes) {
    auto &t = *static_cast<Session *>(self);
    const int rc = t.receive(b, bytes);
    if (rc && !t.routedError) t.routedError = rc;
    return rc;
  }

  // Per-codec input config params matching Linux sm8550_vdec_input_config_param*.
  unsigned pscCount() const {
    if (!lp->general || lp->codec == caps::CodecId::Avc) return 10u;
    if (lp->codec == caps::CodecId::Hevc) return 11u;
    if (lp->codec == caps::CodecId::Vp9) return 9u;
    return 13u; // Av1
  }

  bool pscField(unsigned i) const {
    if (!lp->general || lp->codec == caps::CodecId::Avc) return i < 10u;
    if (lp->codec == caps::CodecId::Hevc) return i < 11u && i != 4u && i != 6u;
    if (lp->codec == caps::CodecId::Vp9) return i < 9u && i != 4u && i != 6u;
    return i < 13u && i != 4u && i != 6u;
  }

  uint32_t pscId(unsigned i) const { return kPscIds[i]; }
  uint32_t rawStride() const { return lp->general ? lp->geo.stride : 384u; }
  uint32_t rawScanlines() const { return lp->general ? lp->geo.scanlines : 256u; }
  uint32_t rawPixelStride() const { return rawStride() / (expectedDepth == 10u ? 2u : 1u); }

  uint32_t hfiStageValue() const {
    const uint32_t w = lp->general ? lp->geo.width : 320u;
    const uint32_t h = lp->general ? lp->geo.height : 240u;
    const uint64_t mbs = ((uint64_t(w) + 15u) >> 4) * ((uint64_t(h) + 15u) >> 4);
    return (mbs < 3600ull && w < 1280u && h < 1280u) ? 1u : 2u;
  }

  unsigned dpbQueueCount() const {
    if (!lp->general) return psc.n;
    if (lp->codec == caps::CodecId::Av1) return lp->dpbCount;
    return psc.n < lp->dpbCount ? psc.n : lp->dpbCount;
  }

  unsigned rawQueueCount() const {
    if (!lp->general) return psc.n < 2u ? 2u : psc.n;
    unsigned n = psc.n < 2u ? 2u : psc.n;
    if ((lp->codec == caps::CodecId::Vp9 || lp->codec == caps::CodecId::Av1) && n > 4u)
      n = 4u;
    return n < lp->rawCount ? n : lp->rawCount;
  }

  unsigned scratchCountExpected(unsigned set) const {
    unsigned n = 0u;
    for (unsigned i = 0u; i < lp->scratchCount(); ++i)
      if (lp->find(scratchType[i], set)) ++n;
    return n;
  }

  bool pscGeometry() const {
    const uint32_t w = psc.resolution >> 16, h = psc.resolution & 65535u;
    const uint32_t left = psc.crop[0] >> 16, top = psc.crop[0] & 65535u;
    const uint32_t right = psc.crop[1] >> 16, bottom = psc.crop[1] & 65535u;
    if (!w || !h || ((w | h | left | top | right | bottom) & 1u) ||
        left + right >= w || top + bottom >= h ||
        w - left - right != activeWidth || h - top - bottom != activeHeight)
      return false;
    if (!lp->general) return psc.resolution == 0x014000f0u && !psc.crop[0] && !psc.crop[1];
    if ((psc.returned & 0x2au) != 0x2au) return false;
    CodecGeometry g;
    if (!g.configure(lp->codec, w, h, expectedDepth) || w > lp->geo.width || h > lp->geo.height ||
        g.raw > lp->rawBytes() || g.dpb > lp->dpbBytes())
      return false;
    for (unsigned i = 0u; i < lp->scratchCount(); ++i) {
      const Buffer *bp = lp->find(scratchType[i], 1u);
      const uint32_t need = g.scratchBytes(i, psc.n);
      if (need > (bp ? bp->capacity : 0u)) return false;
    }
    return true;
  }

  bool adoptPscGeometry() {
    if (!lp->general) return true;
    CodecGeometry g;
    if (!g.configure(lp->codec, psc.resolution >> 16, psc.resolution & 65535u, expectedDepth))
      return false;
    for (unsigned i = 0u; i < lp->used; ++i) {
      auto &b = lp->buf[i];
      const uint32_t size = b.type == Raw ? g.raw : b.type == Dpb ? g.dpb : b.size;
      if (size > b.capacity) return false;
    }
    lp->geo = g;
    for (unsigned i = 0u; i < lp->used; ++i) {
      auto &b = lp->buf[i];
      if (b.type == Raw) b.size = g.raw;
      else if (b.type == Dpb) b.size = g.dpb;
    }
    op->hw.note("VPU4 PSC codec=%u active=%ux%u coded=%ux%u crop=%08x/%08x depth=%u stride=%u scanlines=%u RAW=%u DPB=%u N=%u",
              unsigned(lp->codec), activeWidth, activeHeight, g.width, g.height,
              psc.crop[0], psc.crop[1], expectedDepth, g.stride, g.scanlines, g.raw, g.dpb, psc.n);
    return true;
  }

  Observation observation() const {
    Observation s;
    s.r = r; s.psc = psc; s.ledger = ledger; s.sid = sessionId; s.token = token;
    s.deadline = deadline; s.outputCount = outputCount;
    s.flags = unsigned(openSent) | (unsigned(inputStarted) << 1) | (unsigned(rawStarted) << 2) |
              (unsigned(drainSent) << 3) | (unsigned(closeSent) << 4) | (unsigned(cleanup) << 5);
    for (unsigned i = 0u; i < lp->used; ++i) {
      const auto &b = lp->buf[i];
      s.queued += b.queued;
      s.releasing += b.pendingRelease;
      s.readonly += b.readonly;
    }
    return s;
  }

  bool pscSupported() const {
    if (!lp->general)
      return pscGeometry() && psc.depth == 0x00080008u && psc.coded == 1u && psc.n && psc.n <= lp->maxN();
    const uint32_t required = (1u << 1) | (1u << 3) | (1u << 5);
    return (psc.returned & required) == required && pscGeometry() && psc.n && psc.n <= lp->maxN() &&
           psc.depth == ((expectedDepth << 16) | expectedDepth) &&
           (!(psc.returned & (1u << 4)) || psc.coded == 1u);
  }

  bool sessionRecoverable() const {
    return streaming && !coreFatal && !op->watchdogSeen && !op->rep.fsr &&
           r.error != kErrSysError && r.error != kErrWatchdog &&
           r.error != kErrFault && r.error != kErrHfiTimeout;
  }

  bool nativeInput(uint32_t sid, const uint8_t *bytes, uint32_t size, uint64_t callerToken, bool expectNoShow = false) {
    if (r.error || cleanup || r.etb || !sid || !bytes || !size || size > lp->inputBytes() ||
        (openSent && (sid != sessionId || !inputStarted || r.stage != Input)))
      return false;
    sessionId = sid;
    token = callerToken;
    accessUnit = bytes;
    accessUnitBytes = size;
    inputExpectNoShow = expectNoShow;
    return true;
  }

  void stage(Stage s) {
    r.stage = s;
    op->hw.stage(60 + int(s), "VPU4 decode session");
  }

  int fail(int code, uint32_t type = 0, uint32_t flags = 0, uint32_t port = 0, uint32_t id = 0, uint32_t header = 0) {
    ++errorSerial;
    if (code == kErrSysError || code == kErrWatchdog || code == kErrFault || code == kErrHfiTimeout)
      coreFatal = true;
    if (cleanup && !cleanupError)
      cleanupError = code;
    if (!r.error) {
      r.error = code;
      r.failedStage = r.stage;
      r.errorType = type;
      r.errorFlags = flags;
      r.errorPort = port;
      r.errorId = id;
      r.errorHeader = header;
      if (code == kErrHfiTimeout && streaming && !cleanup && timeoutObserver)
        timeoutObserver(observerContext, *this);
      op->hw.note("VPU4 first-error=%d stage=%u sid=%08x hdr=%u type=%08x flags=%08x port=%u pkt=%u",
                code, r.stage, sessionId, header, type, flags, port, id);
    }
    return code;
  }

  int tx(uint32_t type, uint32_t flags, uint32_t port, uint32_t payload,
         const uint32_t *data = nullptr, unsigned words = 0, bool systemOpen = false) {
    if (words > hfi::kBufferWords - 16u || op->ids.header == 0xffffffffu || op->ids.packet == 0xffffffffu) {
      coreFatal = true;
      return fail(kErrHfi);
    }
    hfi::begin(op->tx, systemOpen ? 0u : sessionId, op->ids);
    hfi::add(op->tx, type, flags, payload, data, words, op->ids, port);
    if (streaming && history) history->commands.add(op->tx, op->tx[0], op->hw.nowUs());
    const int rc = op->send(op->tx[0], "VPU4-session");
    if (rc) {
      coreFatal = true;
      return fail(rc, type, flags, port);
    }
    return 0;
  }

  int property(uint32_t id, uint32_t value, uint32_t port, uint32_t payload = 1u) {
    return tx(id, 0u, port, payload, &value, 1u);
  }

  int pair(uint32_t id, uint32_t a, uint32_t b, uint32_t port) {
    const uint32_t v[2] = {a, b};
    return tx(id, 0u, port, 13u, v, 2u);
  }

  int subscribe(unsigned port, bool properties) {
    uint32_t v[16] = {properties ? 2u : 1u};
    unsigned count = 1u;
    if (properties) {
      v[count++] = port == 1u ? hfi::kHfiPropNoOutput : 0x03000162u;
      if (port == 2u) {
        if (!lp->general || lp->codec == caps::CodecId::Avc) {
          v[count++] = 0x03000121u; // HFI_PROP_CABAC_SESSION
        } else if (lp->codec == caps::CodecId::Av1) {
          v[count++] = hfi::kHfiPropWorstCompressionRatio;
          v[count++] = hfi::kHfiPropWorstComplexityFactor;
        }
      }
    } else {
      for (unsigned i = 0u; i < pscCount(); ++i)
        if (pscField(i)) v[count++] = pscId(i);
    }
    return tx(Subscribe, 3u, port, 11u, v, count);
  }

  int buffer(Buffer &b, bool release = false, uint32_t dataSize = 0u) {
    const bool ext = b.extIova != 0u;
    const bool boundsOk = ext
      ? (b.type == Raw && b.extSlot >= 0 && b.extIova >= vsmmu::kZeroCopyBase && b.extIova < vsmmu::kZeroCopyEnd &&
         b.size && b.size <= vsmmu::kZeroCopyEnd - b.extIova && !dataSize)
      : (b.size && b.size <= b.capacity && b.capacity <= lp->arenaBytes() &&
         b.off <= lp->arenaBytes() - b.capacity && dataSize <= b.size);
    if (!boundsOk || (release ? (!b.queued || b.pendingRelease || b.readonly) : (b.queued || b.pendingRelease || b.readonly)))
      return fail(kErrHfi);
    uint32_t v[16] = {
      b.type, b.index, b.iova(), 0u, 0u, b.size, 0u, dataSize,
      dataSize ? uint32_t(token) : 0u, dataSize ? uint32_t(token >> 32) : 0u,
      release ? 0x201u : 0x200u,
      0u, 0u, 0u, 0u, 0u
    };
    if (release) {
      b.pendingRelease = true;
    } else {
      b.queued = true;
      b.released = false;
    }
    const int rc = tx(Buffers, release ? 3u : 1u, b.port, 5u, v, 16u);
    if (rc) {
      if (release) b.pendingRelease = false;
      else b.queued = false;
    }
    return rc;
  }

  bool validate(const uint32_t *b, uint32_t bytes) const {
    if (bytes < 64u || bytes > hfi::kHfiCorePacketBytes || (bytes & 3u) ||
        b[0] != bytes || !b[7] || b[7] > (bytes - 32u) / 32u)
      return false;
    uint32_t at = 32u;
    for (unsigned i = 0u; i < b[7]; ++i) {
      if (at > bytes || bytes - at < 32u) return false;
      const uint32_t *p = b + at / 4u;
      if (p[0] < 32u || (p[0] & 3u) || p[0] > bytes - at || p[4] > 2u) return false;
      unsigned need = 0u;
      switch (p[3]) {
      case 0u: break;
      case 1u: case 2u: case 8u: case 9u: case 10u: case 11u: case 12u: need = 4u; break;
      case 3u: case 4u: case 13u: need = 8u; break;
      case 5u: need = p[1] == Buffers ? 64u : 4u; break;
      case 6u: case 7u: need = 1u; break;
      default: return false;
      }
      if (p[0] - 32u < need) return false;
      if (p[1] == Buffers && (p[3] != 5u || p[0] < 96u)) return false;
      at += p[0];
    }
    return at == bytes;
  }

  int receive(const uint32_t *b, uint32_t bytes) {
    if (streaming && history) history->messages.add(b, bytes, op->hw.nowUs());
    const uint32_t before = errorSerial;
    if (!validate(b, bytes)) {
      coreFatal = true;
      return fail(kErrHfi);
    }
    for (unsigned at = 32u; at < bytes; at += b[at / 4u]) {
      const uint32_t *p = b + at / 4u;
      if ((p[2] & 8u) || (p[1] > 0x05000000u && p[1] < 0x05ffffffu)) {
        coreFatal = true;
        op->router.fatal = kErrSysError;
        return fail(kErrSysError, p[1], p[2], p[4], p[5], b[2]);
      }
    }
    if (!b[1]) {
      for (unsigned at = 32u; at < bytes; at += b[at / 4u]) {
        const uint32_t *p = b + at / 4u;
        if (p[2] & 4u) {
          coreFatal = true;
          return fail(kErrHfi, p[1], p[2], p[4], p[5], b[2]);
        }
      }
      return 0;
    }
    if (b[1] != sessionId || r.closed) {
      coreFatal = true;
      return fail(kErrHfi, 0u, b[1], 0u, 0u, b[2]);
    }
    bool hasPsc = false;
    for (unsigned at = 32u; at < bytes; at += b[at / 4u])
      if (b[at / 4u + 1u] == Settings && b[at / 4u + 4u] == 1u)
        hasPsc = true;
    if (hasPsc) {
      if (recoverCleanup) {
        hasPsc = false;
      } else if (r.psc || r.stage != FirstPsc) {
        return fail(kErrHfi, Settings);
      } else {
        psc = initialPsc;
        psc.poc = expectedPoc;
        psc.profile = expectedProfile;
        psc.level = expectedLevel;
        psc.tier = expectedTier;
        if (lp->general) {
          psc.crop[0] = 0u;
          psc.crop[1] = 0u;
        }
      }
    }
    picture = 0u;
    frameError = false;
    batchNoOutput = false;
    for (unsigned at = 32u; at < bytes; at += b[at / 4u]) {
      const uint32_t *p = b + at / 4u;
      if (p[1] > 0x04000000u && p[1] < 0x04ffffffu && !recoverCleanup)
        fail(kErrHfi, p[1], p[2], p[4], p[5], b[2]);
    }
    for (unsigned pass = 0u; pass < 4u; ++pass) {
      for (unsigned at = 32u; at < bytes; at += b[at / 4u]) {
        const uint32_t *p = b + at / 4u;
        const uint32_t type = p[1], flags = p[2], port = p[4];
        if (pass == 0u) {
          if ((flags & 4u) && (!recoverCleanup || type == Close))
            fail(kErrHfi, type, flags, port, p[5], b[2]);
          continue;
        }
        const bool kind = pass == 1u ? (type > 0x06000000u && type < 0x06ffffffu)
                        : pass == 2u ? (type > 0x03000000u && type < 0x03ffffffu)
                                     : (type > 0x01000000u && type < 0x01ffffffu);
        if (!kind) continue;
        if (pass == 1u) {
          if (recoverCleanup) continue;
          if (type == 0x06000001u || type == 0x06000002u || type == 0x06000004u) {
            frameError = true;
            fail(kErrHfi, type, flags, port, p[5], b[2]);
          }
          if (type == 0x06000006u) {
            if (!drainSent) fail(kErrHfi, type);
            else r.last = true;
          }
          if (type == 0x06000007u) fail(kErrHfi, type);
        } else if (pass == 2u) {
          if (flags & 2u) continue;
          if (type == hfi::kHfiPropNoOutput && port == 1u) {
            batchNoOutput = true;
            continue;
          }
          if (p[0] < 36u) {
            if (!recoverCleanup) fail(kErrHfi, type);
            continue;
          }
          if (hasPsc && port == 1u) {
            for (unsigned i = 1u; i < pscCount(); ++i) {
              if (pscField(i) && type == pscId(i)) {
                if (i == 2u && p[0] < 40u) {
                  fail(kErrHfi, type);
                  break;
                }
                psc.returned |= 1u << i;
                switch (i) {
                case 1u:  psc.resolution = p[8]; break;
                case 2u:  psc.crop[0] = p[8]; psc.crop[1] = p[9]; break;
                case 3u:  psc.depth = p[8]; break;
                case 4u:  psc.coded = p[8]; break;
                case 5u:  psc.n = p[8]; break;
                case 6u:  psc.poc = p[8]; break;
                case 7u:  psc.profile = p[8]; break;
                case 8u:  psc.level = p[8]; break;
                case 9u:  psc.color = p[8]; break;
                case 10u: psc.tier = p[8]; break;
                case 11u: psc.filmGrain = p[8]; break;
                case 12u: psc.superBlock = p[8]; break;
                }
              }
            }
          }
          if (type == 0x03000162u && port == 2u) picture = p[8];
        } else {
          if (r.error && !cleanup) continue;
          if (type == Settings) {
            if (recoverCleanup) continue;
            if (port != 1u || r.psc || !pscSupported()) {
              fail(kErrHfi, type, flags, port, p[5], b[2]);
              continue;
            }
            expectedPoc = psc.poc;
            expectedProfile = psc.profile;
            expectedLevel = psc.level;
            expectedTier = psc.tier;
            ++r.psc;
          } else if (type == Buffers) {
            completion(p, b[2]);
          } else if (type == Drain) {
            if (recoverCleanup) continue;
            if (!drainSent || port != 1u || !(flags & 1u))
              fail(kErrHfi, type, flags, port, p[5], b[2]);
            else
              r.drainAck = true;
          } else if (type == Stop) {
            if (recoverCleanup && stopPending == port && port && (flags & 4u)) {
              if (port == 2u) r.stopRaw = true;
              else r.stopInput = true;
              stopPending = 0u;
            } else if (stopPending != port || !port || !(flags & 1u)) {
              fail(kErrHfi, type, flags, port, p[5], b[2]);
            } else {
              if (port == 2u) r.stopRaw = true;
              else r.stopInput = true;
              stopPending = 0u;
            }
          } else if (type == Close) {
            if (!closeSent || port || !(flags & 1u) || (flags & 4u))
              fail(kErrHfi, type, flags, port, p[5], b[2]);
            else
              r.closed = true;
          }
        }
      }
    }
    return errorSerial != before ? (cleanup && cleanupError ? cleanupError : r.error) : 0;
  }

  void completion(const uint32_t *p, uint32_t header) {
    const uint32_t *v = p + 8;
    Buffer *b = lp->find(v[0], v[1]);
    if (!b || !b->queued || b->port != p[4] || v[2] != b->iova() || v[3] || v[4] ||
        v[5] > b->size || v[6] > b->size || v[7] > b->size - v[6]) {
      fail(kErrHfi, Buffers, p[2], p[4], p[5], header);
      return;
    }

    if (b->pendingRelease) {
      // Patch 0094: on VPU 4.0, Bitstream buffers may echo stale readonly/picture flags in v[10];
      // keep v[10] & 1 release-done verification while ignoring echoed 0x10 on Bitstream.
      const bool badFlags = !(v[10] & 1u) || (b->type != Bitstream && (v[10] & 0x10u));
      if (!recoverCleanup && badFlags) {
        fail(kErrHfi, Buffers);
        return;
      }
      b->pendingRelease = false;
      b->queued = false;
      b->released = true;
      b->readonly = false;
      ++r.releases;
      return;
    }

    // Keep v[10] & 1 release-done check for all buffer types.
    if (v[10] & 1u) {
      if (recoverCleanup) {
        b->queued = false;
        b->readonly = false;
        return;
      }
      fail(kErrHfi, Buffers);
      return;
    }

    // Patch 0094 (tb323fu-linux): On Iris VPU 4.0, returned decoder input (Bitstream) buffers echo
    // stale picture-state / error / readonly bits in v[10]. Do NOT treat echoed v[10] picture,
    // readonly (0x10), or error (0x20000000) flags on Bitstream EBD as session errors.
    if (b->type == Bitstream) {
      b->readonly = false;
      if (recoverCleanup) {
        b->queued = false;
        (void)ledger.ebd(b->index);
        batchNoOutput = false;
        return;
      }
      uint64_t ebdTok = 0;
      if (!ledger.ebd(b->index, &ebdTok)) {
        fail(kErrHfi, Buffers);
        return;
      }
      b->queued = false;
      ++r.ebd;
      if (batchNoOutput) {
        batchNoOutput = false;
        if (!cleanup && outputCount < stream::Credits && ledger.pictureNoOutput(ebdTok)) {
          outputs[(outputHead + outputCount) % stream::Credits] = {ebdTok, ~0u, 0u, -1};
          ++outputCount;
          ++r.decoded;
        }
      }
      deadline = op->hw.nowUs() + 5000000ull;
      return;
    }

    b->readonly = (v[10] & 0x10u) != 0u;
    if (b->type != Raw) {
      if (streaming && !cleanup) fail(kErrHfi, Buffers, p[2], p[4], p[5], header);
      return;
    }
    b->queued = false;
    ++r.rawReturns;
    if (recoverCleanup) return;
    if (v[10] & 0x20000000u) {
      fail(kErrHfi, Buffers);
      return;
    }
    if (v[10] & 0x10000000u) {
      if (!drainSent) {
        fail(kErrHfi, Buffers);
        return;
      }
      r.last = true;
    }
    const bool isAvc = !lp->general || lp->codec == caps::CodecId::Avc;
    const bool isVp9OrAv1 = lp->general && (lp->codec == caps::CodecId::Vp9 || lp->codec == caps::CodecId::Av1);
    const bool noShow = streaming && !isAvc && (picture & hfi::kHfiPictureNoshow);
    if (!v[7] && !noShow) {
      if (v[10] & 0x10000000u) return;
      if (streaming && !cleanup) {
        const uint64_t returnedToken = uint64_t(v[8]) | (uint64_t(v[9]) << 32);
        const auto *rec = ledger.find(returnedToken);
        if (!rawStarted || v[6] || b->readonly || frameError) {
          fail(kErrHfi, Buffers, p[2], p[4], p[5], header);
          return;
        }
        if (isVp9OrAv1 && rec && (rec->flags & stream::kFlagNoShow)) {
          if (outputCount == stream::Credits || !ledger.picture(returnedToken, b->index)) {
            fail(kErrHfi, Buffers, p[2], p[4], p[5], header);
            return;
          }
          outputs[(outputHead + outputCount) % stream::Credits] = {returnedToken, b->index, 0u, b->extSlot};
          ++outputCount;
          ++r.decoded;
          deadline = op->hw.nowUs() + 5000000ull;
          return;
        }
        if (!(r.drainAck && r.last) && buffer(*b)) return;
        deadline = op->hw.nowUs() + 5000000ull;
        return;
      }
      if (!cleanup) fail(kErrHfi, Buffers);
      return;
    }
    if (cleanup) return;
    const uint64_t returnedToken = uint64_t(v[8]) | (uint64_t(v[9]) << 32);
    if (isVp9OrAv1 && noShow) {
      const auto *rec = ledger.find(returnedToken);
      if (!rawStarted || v[6] || b->readonly || frameError || !rec) {
        fail(kErrHfi, Buffers, p[2], p[4], p[5], header);
        return;
      }
      if (rec->flags & stream::kFlagNoShow) {
        if (outputCount == stream::Credits || !ledger.picture(returnedToken, b->index)) {
          fail(kErrHfi, Buffers, p[2], p[4], p[5], header);
          return;
        }
        outputs[(outputHead + outputCount) % stream::Credits] = {returnedToken, b->index, 0u, b->extSlot};
        ++outputCount;
        ++r.decoded;
        deadline = op->hw.nowUs() + 5000000ull;
        return;
      }
      if (!(r.drainAck && r.last) && buffer(*b)) return;
      deadline = op->hw.nowUs() + 5000000ull;
      return;
    }
    const bool showExisting = isVp9OrAv1 && !picture && v[7] >= lp->rawBytes();
    const bool kind = (picture & (!isAvc ? (0x3fu | hfi::kHfiPictureNoshow | hfi::kHfiPictureS) : 15u)) ||
                      noShow || showExisting;
    if (!rawStarted || v[6] || (!noShow && v[7] < lp->rawBytes()) || b->readonly || frameError || !kind ||
        (isAvc && (picture & hfi::kHfiPictureNoshow)) ||
        outputCount == stream::Credits || !ledger.picture(returnedToken, b->index)) {
      fail(kErrHfi, Buffers, p[2], p[4], p[5], header);
      return;
    }
    outputs[(outputHead + outputCount) % stream::Credits] = {returnedToken, b->index, noShow ? 0u : v[7], b->extSlot};
    ++outputCount;
    ++r.decoded;
    deadline = op->hw.nowUs() + 5000000ull;
  }

  int pump() {
    int rc = routedError;
    routedError = 0;
    if (rc && failClosedCleanup) return rc;
    for (unsigned n = 0u; n < 64u; ++n) {
      uint32_t bytes = 0u;
      const int read = hfi::read(op->mem, hfi::kMsgq, op->rx, sizeof(op->rx), &bytes, [this] { op->hw.barrier(); });
      if (read == 1) break;
      if (read) {
        coreFatal = true;
        fail(kErrHfi);
        rc = kErrHfi;
        break;
      }
      op->packetTrace("RX", ++op->rxEvents, op->rx, bytes);
      if (bytes >= hfi::kHfiHeaderBytes && op->rx[1] && op->rx[1] != sessionId) {
        op->router.deliver(op->rx, bytes);
        continue;
      }
      const int got = receive(op->rx, bytes);
      if (got) {
        rc = got;
        if (failClosedCleanup) return rc;
      }
    }
    op->drainDebug();
    const uint32_t irq = op->readWrapperIntrStatus();
    ++op->watchdogSamples;
    op->watchdogSeen |= irq & (1u << 3);
    if (op->watchdogSeen) {
      rc = fail(kErrWatchdog);
      if (failClosedCleanup) return rc;
    }
    if (op->router.fatal) {
      coreFatal = true;
      rc = fail(op->router.fatal);
      if (failClosedCleanup) return rc;
    }
    const uint32_t faultBits = op->checkSmmuFault();
    op->rep.fsr |= faultBits;
    if (faultBits) rc = fail(kErrFault);
    if (streaming) {
      ledger.ack = r.drainAck;
      ledger.last = r.last;
      if (!ledger.pending && !ledger.draining && ledger.inputsEmpty()) deadline = UINT64_MAX;
    }
    if (op->hw.nowUs() >= deadline && !cleanup)
      rc = fail(kErrHfiTimeout);
    return rc;
  }

  template <class Done>
  int wait(Done done, unsigned ms = 1000u) {
    const uint64_t until = op->hw.nowUs() + uint64_t(ms) * 1000ull;
    for (;;) {
      const int rc = pump();
      if (rc && (!cleanup || failClosedCleanup)) return rc;
      const int err = recoverCleanup ? cleanupError : r.error;
      if (failClosedCleanup && err) return err;
      if (done()) return 0;
      if (op->hw.nowUs() >= until) return fail(kErrHfiTimeout);
      op->hw.sleepMs(1u);
    }
  }

  int consumed() {
    constexpr uint32_t h = hfi::qhdr(hfi::kCmdq), words = hfi::kHfiQueueBytes / 4u;
    const uint32_t target = op->mem.ld(h + hfi::kQWrite);
    return wait([this, target] {
      const uint32_t w = op->mem.ld(h + hfi::kQWrite), rd = op->mem.ld(h + hfi::kQRead);
      return (w + words - rd) % words <= (w + words - target) % words;
    });
  }

  int scratch(unsigned set, unsigned n) {
    if (!n || n > lp->maxN()) return fail(kErrHfi);
    if (lp->find(Comv, set) && property(0x03000193u, n, 1u))
      return r.error ? r.error : fail(kErrHfi);
    for (unsigned i = 0u; i < lp->scratchCount(); ++i) {
      Buffer *bp = lp->find(scratchType[i], set);
      if (!bp) continue;
      Buffer &b = *bp;
      b.size = lp->scratchSize(i, n, set);
      if (!b.size || b.size > b.capacity) return fail(kErrHfi);
      if (buffer(b)) return r.error;
    }
    return 0;
  }

  int prepareInput() {
    static_assert(caps::kNumVppPipes == 2u, "SM8850P Iris VPU 4.0 HFI_PROP_PIPE must be 2");
    if (r.error) return r.error;
    if (cleanup || openSent || inputStarted || r.etb) return kErrArgument;
    deadline = op->hw.nowUs() + 5000000ull;
    stage(Opening);
    const uint32_t sid = sessionId;
    if (!op->router.add(sid, this, &Session::routed)) return fail(kErrHfi);
    if (tx(Open, 3u, 0u, 1u, &sid, 1u, true)) return r.error;
    openSent = true;
    if (consumed()) return r.error;
    stage(Config);
    const caps::CodecCaps *ccaps = caps::findById(lp->codec);
    const uint32_t hfiCodec = (lp->general && ccaps) ? ccaps->hfiCodec : hfi::kHfiCodecDecodeAvc;
    if (property(0x03000100u, hfiCodec, 0u, 9u) || property(0x03000168u, 0u, 1u) ||
        (streaming && property(0x0300015bu, 1u, 1u)))
      return r.error;
    for (unsigned i = 1u; i < pscCount(); ++i) {
      if (!pscField(i)) continue;
      if (i == 2u) {
        const uint32_t c0 = lp->general ? 0u : psc.crop[0];
        const uint32_t c1 = lp->general ? 0u : psc.crop[1];
        if (pair(pscId(i), c0, c1, 1u)) return r.error;
      } else {
        const uint32_t payloadType = (i == 7u || i == 8u || i == 10u || i == 11u || i == 12u) ? 9u : i == 9u ? 10u : 1u;
        const uint32_t val = (i == 1u && lp->general) ? ((kDefaultWidth << 16) | kDefaultHeight) : psc.value(i);
        if (property(pscId(i), val, 1u, payloadType)) return r.error;
      }
    }
    if (lp->general && lp->codec == caps::CodecId::Av1) {
      if (property(hfi::kHfiPropAv1DrapConfig, 0u, 1u, 1u) || property(hfi::kHfiPropAv1OpPoint, 0u, 1u, 1u))
        return r.error;
    }
    const unsigned initScratchN = (lp->general && ccaps) ? ccaps->defaultMinOutput : 4u;
    if (property(0x03000107u, expectedProfile, 2u, 9u) ||
        property(0x03000108u, expectedLevel, 2u, 9u) ||
        property(0x03000169u, 1u, 1u) || property(0x03000123u, 64u, 1u) ||
        property(hfi::kHfiPropStage, hfiStageValue(), 0u) ||
        property(hfi::kHfiPropPipe, caps::kNumVppPipes, 0u) ||
        buffer(*lp->find(Persist, 0u)) || scratch(0u, initScratchN) ||
        subscribe(1u, false) || subscribe(1u, true))
      return r.error;
    stage(Input);
    inputStarted = true;
    if (tx(Start, 3u, 1u, 0u) || consumed()) return r.error;
    deadline = UINT64_MAX;
    return 0;
  }

  int transaction() {
    if (r.error) return r.error;
    if (cleanup || r.etb || rawStarted || !accessUnit || !accessUnitBytes) return kErrArgument;
    if (!inputStarted) {
      if (const int rc = prepareInput()) return rc;
    } else if (!openSent || r.stage != Input) {
      return kErrArgument;
    }
    deadline = op->hw.nowUs() + 5000000ull;
    Buffer &input = *lp->find(Bitstream, 0u);
    uint8_t *inputDst = const_cast<uint8_t *>(lp->bufferCpu(input));
    if (!inputDst) return fail(kErrHfi);
    memcpy(inputDst, accessUnit, accessUnitBytes);
    op->hw.barrier();
    if (!ledger.accept(token, inputExpectNoShow ? (1u | stream::kFlagNoShow) : 1u) ||
        !ledger.submit(token, 0u))
      return fail(kErrHfi);
    ++r.etb;
    stage(FirstPsc);
    if (buffer(input, false, accessUnitBytes) || wait([this] { return r.psc == 1u; }))
      return r.error;
    stage(Reconfigure);
    if (!adoptPscGeometry()) return fail(kErrHfi, Settings);
    if (property(0x03000184u, 1u, 2u) ||
        property(0x03000101u, expectedDepth == 10u ? 3u : 1u, 2u, 9u) ||
        pair(0x03000104u, (rawPixelStride() << 16) | rawScanlines(),
             (rawPixelStride() << 16) | ((rawScanlines() / 2u + 15u) & ~15u), 2u))
      return r.error;
    for (unsigned i = 0u; i < lp->scratchCount(); ++i)
      if (Buffer *bp = lp->find(scratchType[i], 0u))
        if (buffer(*bp, true)) return r.error;
    // Post-PSC scratch set 1 + HFI_PROP_PIPE = caps::kNumVppPipes (2 on VPU 4.0).
    if (scratch(1u, psc.n) ||
        property(hfi::kHfiPropStage, hfiStageValue(), 0u) ||
        property(hfi::kHfiPropPipe, caps::kNumVppPipes, 0u))
      return r.error;
    const uint32_t cause = Settings;
    if (tx(Resume, 3u, 1u, 1u, &cause, 1u) || subscribe(2u, false))
      return r.error;
    for (unsigned i = 1u; i < pscCount(); ++i) {
      if (!pscField(i)) continue;
      if (i == 2u) {
        if (pair(pscId(i), psc.crop[0], psc.crop[1], 2u)) return r.error;
      } else if (property(pscId(i), psc.value(i), 2u)) {
        return r.error;
      }
    }
    if (subscribe(2u, true)) return r.error;
    stage(Output);
    rawStarted = true;
    if (tx(Start, 3u, 2u, 0u) || consumed()) return r.error;
    const unsigned dpbCnt = dpbQueueCount();
    const unsigned rawCnt = rawQueueCount();
    const unsigned initRawCnt = initialRawCount < rawCnt ? initialRawCount : rawCnt;
    for (unsigned i = 0u; i < dpbCnt; ++i)
      if (buffer(*lp->find(Dpb, i))) return r.error;
    for (unsigned i = 0u; i < initRawCnt; ++i) {
      Buffer &b = *lp->find(Raw, i);
      op->hw.barrier();
      if (buffer(b)) return r.error;
    }
    accessUnit = nullptr;
    accessUnitBytes = 0u;
    return 0;
  }

  int streamSubmit(const uint8_t *bytes, uint32_t size, uint64_t t, bool expectNoShow = false) {
    if (!streaming || !rawStarted || cleanup || r.error || !bytes || !size || size > lp->inputBytes())
      return -22;
    if (ledger.paused) {
      const uint32_t cause = Drain;
      if (tx(Resume, 3u, 1u, 1u, &cause, 1u) || tx(Resume, 3u, 2u, 1u, &cause, 1u) || !ledger.resume())
        return fail(kErrHfi);
      drainSent = r.drainAck = r.last = false;
      stage(Output);
      for (unsigned i = 0u; i < rawQueueCount(); ++i) {
        auto &b = *lp->find(Raw, i);
        if (!b.queued && !ledger.rawHeld[i]) {
          b.extIova = 0u;
          b.extSlot = -1;
          b.size = lp->rawBytes();
          if (initialRawCount && buffer(b)) return r.error;
        }
      }
    }
    const int index = ledger.freeInput();
    if (index < 0 || ledger.pending == stream::Credits) return 1;
    if (!ledger.accept(t, expectNoShow ? (1u | stream::kFlagNoShow) : 1u) ||
        !ledger.submit(t, unsigned(index)))
      return fail(kErrHfi);
    Buffer &b = *lp->find(Bitstream, unsigned(index));
    if (b.queued || b.readonly || b.pendingRelease) return fail(kErrHfi);
    uint8_t *dst = const_cast<uint8_t *>(lp->bufferCpu(b));
    if (!dst) return fail(kErrHfi);
    memcpy(dst, bytes, size);
    op->hw.barrier();
    token = t;
    ++r.etb;
    deadline = op->hw.nowUs() + 5000000ull;
    return buffer(b, false, size);
  }

  bool popOutput(OutputFrame &f) {
    if (!outputCount) return false;
    f = outputs[outputHead];
    outputHead = (outputHead + 1u) % stream::Credits;
    --outputCount;
    return true;
  }

  int findFreeRaw() const {
    if (!streaming || cleanup || r.error) return -1;
    for (unsigned i = 0u; i < rawQueueCount(); ++i) {
      const Buffer *b = lp->find(Raw, i);
      if (b && !b->queued && !b->pendingRelease && !b->readonly && !ledger.rawHeld[i])
        return int(i);
    }
    return -1;
  }

  int requeueRaw(unsigned index, uint32_t extIova = 0u, int extSlot = -1) {
    if (!streaming || cleanup || r.error) return 0;
    Buffer *b = lp->find(Raw, index);
    if (!b || b->queued || b->readonly || b->pendingRelease || ledger.rawHeld[index])
      return fail(kErrHfi);
    b->extIova = extIova;
    b->extSlot = extIova ? extSlot : -1;
    b->size = lp->rawBytes();
    if (!(r.drainAck && r.last)) return buffer(*b);
    return 0;
  }

  int releaseOutput(unsigned index, uint64_t t, uint32_t extIova = 0u, int extSlot = -1, bool requeue = true) {
    if (!streaming || !ledger.release(index, t) || !ledger.retire(t)) return fail(kErrHfi);
    Buffer *b = lp->find(Raw, index);
    if (!b || b->queued || b->readonly || b->pendingRelease) return fail(kErrHfi);
    b->extIova = requeue ? extIova : 0u;
    b->extSlot = (requeue && extIova) ? extSlot : -1;
    b->size = lp->rawBytes();
    if (requeue && !cleanup && !r.error && !(r.drainAck && r.last)) return buffer(*b);
    return 0;
  }

  int beginDrain() {
    if (!streaming || r.error || cleanup) return -22;
    if (ledger.paused || ledger.draining) return 0;
    if (!ledger.beginDrain()) return fail(kErrHfi);
    stage(Draining);
    drainSent = true;
    r.drainAck = r.last = false;
    deadline = op->hw.nowUs() + 5000000ull;
    return tx(Drain, 7u, 1u, 0u);
  }

  int drainStatus() {
    if (r.error) return r.error;
    if (ledger.paused) return 1;
    if (!ledger.drainReady()) return 0;
    return ledger.pending ? 2 : (ledger.drained() ? 1 : 0);
  }

  int retireNoOutput(uint64_t t) {
    auto *f = ledger.find(t);
    if (!ledger.drainReady() || !f || f->phase != stream::Phase::Submitted) return -22;
    return ledger.retire(t) ? 0 : -22;
  }

  int shutdown(bool failClosed = false, bool recoverSession = false) {
    cleanup = true;
    failClosedCleanup = failClosed;
    recoverCleanup = failClosed && recoverSession;
    cleanupError = 0;
    auto abortCleanup = [this](int error) {
      r.close = error;
      stage(Finished);
      return error;
    };
    if (recoverCleanup) {
      if (!sessionRecoverable()) return abortCleanup(r.error ? r.error : kErrHfi);
    } else if (failClosed && r.error) {
      return abortCleanup(r.error);
    }
    int rc = 0;
    if (rawStarted && !r.stopRaw) {
      stage(StopRaw);
      stopPending = 2u;
      int got = tx(Stop, 7u, 2u, 0u);
      if (!got) got = wait([this] { return r.stopRaw; });
      if (got && !rc) rc = got;
      const int err = got ? got : (recoverCleanup ? cleanupError : r.error);
      if (failClosed && err) return abortCleanup(err);
    }
    if (inputStarted && !r.stopInput) {
      stage(StopInput);
      stopPending = 1u;
      int got = tx(Stop, 7u, 1u, 0u);
      if (!got) got = wait([this] { return r.stopInput; });
      if (got && !rc) rc = got;
      const int err = got ? got : (recoverCleanup ? cleanupError : r.error);
      if (failClosed && err) return abortCleanup(err);
    }
    if (openSent && !r.closed) {
      stage(Closing);
      closeSent = true;
      int got = tx(Close, 7u, 0u, 0u);
      if (!got) got = wait([this] { return r.closed; });
      if (got && !rc) rc = got;
      const int err = got ? got : (recoverCleanup ? cleanupError : r.error);
      if (failClosed && err) return abortCleanup(err);
    }
    const int late = pump();
    if (late && !rc) rc = late;
    if (recoverCleanup && cleanupError && !rc) rc = cleanupError;
    if (recoverCleanup && openSent && !r.closed && !rc) rc = kErrHfi;
    r.close = rc;
    const bool released = failClosed && !rc && (!openSent || r.closed);
    if (released && streaming) {
      outputHead = outputCount = 0u;
      for (unsigned i = 0u; i < lp->used; ++i) {
        Buffer &b = lp->buf[i];
        b.queued = b.readonly = b.pendingRelease = false;
        b.extIova = 0u;
        b.extSlot = -1;
      }
    }
    stage(Finished);
    return rc;
  }
};

} // namespace session
} // namespace baldurvideo
