// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (SM8850P / Kaanapali) Iris VPU 4.0 HFI Gen2 queues, packets, and session router.
// Derived from Linux iris_hfi_queue.c / iris_hfi_gen2_packet.c / iris_hfi_gen2_response.c
// with SM8850P UBWC 6.0 HBB=16 parameters from BaldurVideoHw.h.
#pragma once
#include <stdint.h>
#include "BaldurVideoHw.h"
#include "BaldurVideoLoad.h"

namespace baldurvideo {
namespace hfi {

constexpr uint32_t kHfiQueueBytes = BALDUR_HFI_QUEUE_BYTES;
constexpr uint32_t kQueueTableBytes = BALDUR_HFI_QTBL_BYTES;
constexpr uint32_t kSfrOffset = BALDUR_HFI_SFR_OFFSET;
constexpr uint32_t kSfrBytes = BALDUR_HFI_SFR_BYTES;
constexpr uint32_t kHfiHeaderBytes = BALDUR_HFI_HEADER_BYTES;
constexpr uint32_t kHfiPacketBytes = BALDUR_HFI_PACKET_BYTES;
constexpr uint32_t kHfiCorePacketBytes = BALDUR_HFI_CORE_PKT_BYTES;
constexpr uint32_t kIfaceqDefaultHeader = BALDUR_HFI_DFLT_QHDR;
constexpr uint32_t kHfiVersionChars = BALDUR_HFI_VERSION_CHARS;

// Session codec IDs, picture flags, and HFI Gen2 property IDs.
constexpr uint32_t kHfiCodecDecodeAvc  = 1u;
constexpr uint32_t kHfiCodecDecodeHevc = 3u;
constexpr uint32_t kHfiCodecDecodeVp9  = 5u;
constexpr uint32_t kHfiCodecDecodeAv1  = 7u;

constexpr uint32_t kHfiPictureNoshow = 0x00000040u;
constexpr uint32_t kHfiPictureS      = 0x00000080u;

constexpr uint32_t kHfiPropStage                 = 0x0300010au;
constexpr uint32_t kHfiPropPipe                  = 0x0300010bu;
constexpr uint32_t kHfiPropNoOutput              = 0x0300016au;
constexpr uint32_t kHfiPropWorstCompressionRatio = 0x03000174u;
constexpr uint32_t kHfiPropWorstComplexityFactor = 0x03000175u;
constexpr uint32_t kHfiPropAv1FilmGrainPresent   = 0x03000180u;
constexpr uint32_t kHfiPropAv1SuperBlockEnabled  = 0x03000181u;
constexpr uint32_t kHfiPropAv1OpPoint            = 0x03000182u;
constexpr uint32_t kHfiPropAv1DrapConfig         = 0x03000189u;

// Multi-session message router sharing the single HFI Gen2 message queue.
struct Router {
  struct Route {
    uint32_t sid = 0;
    void *session = nullptr;
    int (*receive)(void *, const uint32_t *, uint32_t) = nullptr;
  };
  Route routes[vload::kMaxSessions] = {};
  int fatal = 0;
  unsigned delivered = 0, dropped = 0;

  bool add(uint32_t sid, void *session, int (*receive)(void *, const uint32_t *, uint32_t)) {
    for (auto &r : routes) {
      if (!r.sid) {
        r = Route{sid, session, receive};
        return true;
      }
    }
    return false;
  }

  void remove(const void *session) {
    for (auto &r : routes)
      if (r.session == session) r = Route{};
  }

  void deliver(const uint32_t *message, uint32_t bytes) {
    for (auto &r : routes) {
      if (r.sid && r.sid == message[1]) {
        ++delivered;
        r.receive(r.session, message, bytes);
        return;
      }
    }
    ++dropped;
  }
};

// Queue table & ring header offsets.
constexpr uint32_t kTblVersion = 0u, kTblSize = 4u, kTblQhdr0Offset = 8u, kTblQhdrSize = 12u,
                   kTblNumQ = 16u, kTblNumActiveQ = 20u, kTblDeviceAddr = 24u, kTblName = 32u,
                   kTblQhdr = 288u, kQhdrBytes = 56u, kNumQ = BALDUR_HFI_QUEUE_COUNT;
static_assert(kTblQhdr + kNumQ * kQhdrBytes == kQueueTableBytes, "456 bytes");

constexpr uint32_t kQStatus = 0u, kQStart = 4u, kQType = 8u, kQSize = 12u, kQPktSize = 16u,
                   kQDrop = 20u, kQRxWm = 24u, kQTxWm = 28u, kQRxReq = 32u, kQTxReq = 36u,
                   kQRxIrq = 40u, kQTxIrq = 44u, kQRead = 48u, kQWrite = 52u;

enum Queue : unsigned { kCmdq = 0u, kMsgq = 1u, kDbgq = 2u };
constexpr uint32_t qhdr(unsigned q) { return kTblQhdr + kQhdrBytes * q; }
constexpr uint32_t qbase(unsigned q) { return kQueueTableBytes + q * kHfiQueueBytes; }
static_assert(qbase(3u) <= kSfrOffset, "SFR lies after the three queues");

struct Mem {
  volatile uint32_t *uc = nullptr;
  uint32_t iova = BALDUR_VIDEO_IOVA_BASE;
  uint32_t ld(uint32_t off) const { return uc[off / 4u]; }
  void st(uint32_t off, uint32_t v) { uc[off / 4u] = v; }
};

inline void initQueues(Mem &m) {
  m.st(kTblVersion, 0u);
  m.st(kTblSize, kQueueTableBytes);
  m.st(kTblQhdr0Offset, kTblQhdr);
  m.st(kTblQhdrSize, kQhdrBytes);
  m.st(kTblNumQ, kNumQ);
  m.st(kTblNumActiveQ, kNumQ);
  m.st(kTblDeviceAddr, 0u);
  m.st(kTblDeviceAddr + 4u, 0u);
  const char name[] = "iris-hfi-queues";
  for (uint32_t i = 0u; i < 256u; i += 4u) {
    uint32_t w = 0u;
    for (uint32_t b = 0u; b < 4u; ++b)
      w |= uint32_t(i + b < sizeof(name) ? uint8_t(name[i + b]) : 0u) << (8u * b);
    m.st(kTblName + i, w);
  }
  for (unsigned q = 0u; q < kNumQ; ++q) {
    const uint32_t h = qhdr(q);
    m.st(h + kQStatus, 1u);
    m.st(h + kQStart, m.iova + qbase(q));
    m.st(h + kQType, q | (kIfaceqDefaultHeader << 16));
    m.st(h + kQSize, kHfiQueueBytes / 4u);
    m.st(h + kQPktSize, 0u);
    m.st(h + kQDrop, 0u);
    m.st(h + kQRxWm, 1u);
    m.st(h + kQTxWm, 1u);
    m.st(h + kQRxReq, q == kDbgq ? 0u : 1u);
    m.st(h + kQTxReq, 0u);
    m.st(h + kQRxIrq, 0u);
    m.st(h + kQTxIrq, 0u);
    m.st(h + kQRead, 0u);
    m.st(h + kQWrite, 0u);
  }
  m.st(kSfrOffset, kSfrBytes);
}

template <class Barrier>
int write(Mem &m, unsigned q, const uint32_t *packet, uint32_t bytes, Barrier barrier) {
  const uint32_t h = qhdr(q);
  const uint32_t ww = m.ld(h + kQWrite);
  const uint32_t rw = m.ld(h + kQRead);
  if ((bytes & 3u) || !bytes || bytes > kHfiCorePacketBytes ||
      ww >= kHfiQueueBytes / 4u || rw >= kHfiQueueBytes / 4u)
    return -2;
  const uint32_t w = ww * 4u, r = rw * 4u;
  const uint32_t room = w < r ? (r - w) : (kHfiQueueBytes - (w - r));
  if (room <= bytes) return -1;
  m.st(h + kQTxReq, 0u);
  uint32_t at = w;
  for (uint32_t i = 0u; i < bytes / 4u; ++i) {
    m.st(qbase(q) + at, packet[i]);
    at = (at + 4u) % kHfiQueueBytes;
  }
  barrier();
  m.st(h + kQWrite, at / 4u);
  barrier();
  return 0;
}

template <class Barrier>
int read(Mem &m, unsigned q, uint32_t *out, uint32_t cap, uint32_t *bytes, Barrier barrier,
         const uint32_t *snapshotWrite = nullptr) {
  const uint32_t h = qhdr(q), readWord = m.ld(h + kQRead), rxReq = (q == kMsgq) ? 1u : 0u;
  const uint32_t writeWord = snapshotWrite ? *snapshotWrite : m.ld(h + kQWrite);
  *bytes = 0u;
  if (writeWord >= kHfiQueueBytes / 4u || readWord >= kHfiQueueBytes / 4u) return -3;
  const uint32_t r = readWord * 4u;
  uint32_t w = writeWord * 4u;
  if (r == w) {
    m.st(h + kQRxReq, rxReq);
    barrier();
    if (!rxReq || snapshotWrite) return 1;
    const uint32_t publishedWord = m.ld(h + kQWrite);
    if (publishedWord >= kHfiQueueBytes / 4u) return -3;
    w = publishedWord * 4u;
    if (r == w) return 1;
  }
  barrier();
  const uint32_t size = m.ld(qbase(q) + r);
  if (!size && !snapshotWrite) return -1;
  const uint32_t available = w >= r ? (w - r) : (kHfiQueueBytes - r + w);
  int rc = 0;
  uint32_t next = w;
  if (size && size <= kHfiCorePacketBytes && size <= cap && size <= available && !(size & 3u)) {
    uint32_t at = r;
    for (uint32_t i = 0u; i < size / 4u; ++i) {
      out[i] = m.ld(qbase(q) + at);
      at = (at + 4u) % kHfiQueueBytes;
    }
    next = at;
    *bytes = size;
  } else {
    rc = -2;
  }
  m.st(h + kQRxReq, rxReq);
  barrier();
  m.st(h + kQRead, next / 4u);
  barrier();
  return rc;
}

struct Ids {
  uint32_t header = 0, packet = 0;
};

constexpr uint32_t kBufferWords = kHfiCorePacketBytes / 4u;

inline uint32_t begin(uint32_t *buf, uint32_t session, Ids &ids) {
  for (unsigned i = 0u; i < 8u; ++i) buf[i] = 0u;
  buf[0] = kHfiHeaderBytes;
  buf[1] = session;
  buf[2] = ids.header++;
  return kHfiHeaderBytes;
}

inline void add(uint32_t *buf, uint32_t type, uint32_t flags, uint32_t payloadInfo,
                const uint32_t *payload, uint32_t words, Ids &ids, uint32_t port = BALDUR_HFI_PORT_NONE) {
  uint32_t *p = buf + buf[0] / 4u;
  const uint32_t size = kHfiPacketBytes + 4u * words;
  p[0] = size;
  p[1] = type;
  p[2] = flags;
  p[3] = payloadInfo;
  p[4] = port;
  p[5] = ids.packet++;
  p[6] = p[7] = 0u;
  for (uint32_t i = 0u; i < words; ++i) p[8u + i] = payload[i];
  buf[0] += size;
  buf[7] += 1u;
}

inline uint32_t sysInit(uint32_t *buf, Ids &ids) {
  begin(buf, 0u, ids);
  const uint32_t arch = BALDUR_HFI_ARCH_LX;
  add(buf, BALDUR_HFI_CMD_INIT,
      BALDUR_HFI_HOST_RESPONSE | BALDUR_HFI_HOST_INTR | BALDUR_HFI_HOST_NON_DISCARD,
      BALDUR_HFI_PAYLOAD_U32, &arch, 1u, ids);
  const struct { uint32_t type, value; } props[] = {
    {BALDUR_HFI_PROP_UBWC_MAX_CH, BALDUR_UBWC_MAX_CHANNELS},
    {BALDUR_HFI_PROP_UBWC_MAL,    BALDUR_UBWC_MAL_LENGTH},
    {BALDUR_HFI_PROP_UBWC_HBB,    BALDUR_UBWC_HBB},
    {BALDUR_HFI_PROP_UBWC_SWZL1,  BALDUR_UBWC_SWZL1},
    {BALDUR_HFI_PROP_UBWC_SWZL2,  BALDUR_UBWC_SWZL2},
    {BALDUR_HFI_PROP_UBWC_SWZL3,  BALDUR_UBWC_SWZL3},
    {BALDUR_HFI_PROP_UBWC_SPREAD, BALDUR_UBWC_BANK_SPREAD},
  };
  for (const auto &p : props)
    add(buf, p.type, 0u, BALDUR_HFI_PAYLOAD_U32, &p.value, 1u, ids);
  return buf[0];
}

inline uint32_t imageVersion(uint32_t *buf, Ids &ids) {
  begin(buf, 0u, ids);
  add(buf, BALDUR_HFI_PROP_IMAGE_VERSION,
      BALDUR_HFI_HOST_RESPONSE | BALDUR_HFI_HOST_INTR | BALDUR_HFI_HOST_GET_PROP,
      BALDUR_HFI_PAYLOAD_NONE, nullptr, 0u, ids);
  return buf[0];
}

inline uint32_t interframePowerCollapse(uint32_t *buf, Ids &ids) {
  begin(buf, 0u, ids);
  const uint32_t on = 1u;
  add(buf, BALDUR_HFI_PROP_INTRA_FRAME_PC, 0u, BALDUR_HFI_PAYLOAD_U32, &on, 1u, ids);
  return buf[0];
}

inline uint32_t pcPrep(uint32_t *buf, Ids &ids) {
  begin(buf, 0u, ids);
  add(buf, BALDUR_HFI_CMD_POWER_COLLAPSE, 0u, BALDUR_HFI_PAYLOAD_NONE, nullptr, 0u, ids);
  return buf[0];
}

struct Reply {
  unsigned headers = 0, packets = 0, sessionHeaders = 0, malformed = 0;
  bool initDone = false, initFailed = false, version = false, sysError = false;
  uint32_t errorType = 0, errorFlags = 0;
  char text[kHfiVersionChars] = {};
};

inline bool parse(const uint32_t *buf, uint32_t bytes, Reply &r) {
  ++r.headers;
  if (bytes < kHfiHeaderBytes + kHfiPacketBytes || buf[0] != bytes) {
    ++r.malformed;
    return false;
  }
  const uint32_t count = buf[7];
  if (!count || count > (bytes - kHfiHeaderBytes) / kHfiPacketBytes) {
    ++r.malformed;
    return false;
  }
  uint32_t at = kHfiHeaderBytes;
  for (uint32_t i = 0u; i < count; ++i) {
    if (at + kHfiPacketBytes > bytes) {
      ++r.malformed;
      return false;
    }
    const uint32_t size = buf[at / 4u];
    if (size < kHfiPacketBytes || (size & 3u) || at + size > bytes) {
      ++r.malformed;
      return false;
    }
    at += size;
  }
  if (at != bytes) {
    ++r.malformed;
    return false;
  }
  if (buf[1]) {
    ++r.sessionHeaders;
    return true;
  }
  at = kHfiHeaderBytes;
  for (uint32_t i = 0u; i < count; ++i) {
    const uint32_t *p = buf + at / 4u, size = p[0], type = p[1], flags = p[2];
    ++r.packets;
    if ((flags & BALDUR_HFI_FW_SYS_ERROR) ||
        (type > BALDUR_HFI_SYS_ERR_BEGIN && type < BALDUR_HFI_SYS_ERR_END)) {
      r.sysError = true;
      r.errorType = type;
      r.errorFlags = flags;
      return true;
    }
    if (type == BALDUR_HFI_PROP_IMAGE_VERSION) {
      const uint8_t *s = reinterpret_cast<const uint8_t *>(p + 8);
      const uint32_t have = size - kHfiPacketBytes;
      if (have >= kHfiVersionChars - 1u) {
        for (uint32_t c = 0u; c < kHfiVersionChars - 1u; ++c)
          r.text[c] = s[c] ? char(s[c]) : ' ';
        r.text[kHfiVersionChars - 1u] = 0;
        r.version = true;
      } else {
        ++r.malformed;
      }
    } else if (type == BALDUR_HFI_CMD_INIT) {
      if (flags & BALDUR_HFI_FW_SUCCESS) r.initDone = true;
      else r.initFailed = true;
    }
    at += size;
  }
  return true;
}

inline bool debugText(const uint32_t *buf, uint32_t bytes, char *line, uint32_t cap) {
  if (bytes < 17u || buf[0] < 17u || buf[0] > bytes || !cap) return false;
  const uint8_t *s = reinterpret_cast<const uint8_t *>(buf);
  uint32_t n = 0u;
  for (uint32_t i = 17u; i < buf[0] && n + 1u < cap; ++i) {
    const uint8_t c = s[i];
    if (!c) break;
    if (c == '\n' || c == '\r') continue;
    line[n++] = (c >= 0x20 && c < 0x7f) ? char(c) : '?';
  }
  line[n] = 0;
  return true;
}

inline void sfrText(const Mem &m, char *line, uint32_t cap) {
  uint32_t n = 0u;
  for (uint32_t i = 4u; i < kSfrBytes && n + 1u < cap; ++i) {
    const uint8_t c = uint8_t(m.ld(kSfrOffset + (i & ~3u)) >> (8u * (i & 3u)));
    if (!c) break;
    line[n++] = (c >= 0x20 && c < 0x7f) ? char(c) : '?';
  }
  if (cap) line[n] = 0;
}

} // namespace hfi
} // namespace baldurvideo
