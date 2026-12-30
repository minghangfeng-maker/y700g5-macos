// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (SM8850P / Kaanapali) Iris VPU 4.0 per-session arena buffer layout with 16 KiB guard gaps.
#pragma once
#include <stdint.h>
#include "BaldurVideoHw.h"
#include "BaldurVideoGeometry.h"

namespace baldurvideo {
namespace session {

constexpr uint32_t kArenaBase = BALDUR_VIDEO_ARENA_BASE;
constexpr uint32_t kIovaLimit = BALDUR_VIDEO_IOVA_LIMIT;
constexpr uint32_t kArenaBytes = uint32_t(kIovaLimit - kArenaBase);
constexpr uint32_t kAvcArenaBytes = 256u * 1024u * 1024u;
constexpr unsigned kArenaPages = kArenaBytes / 4096u, kMaxN = 64u, kSlots = 141u;
constexpr uint32_t kInputBytes = 8u << 20, kRawBytes = 147456u, kDpbBytes = 155648u, kUvOffset = 98304u;
constexpr uint32_t kDefaultWidth = 320u, kDefaultHeight = 240u;

enum BufferType : uint32_t {
  Bitstream = 1,
  Raw       = 2,
  Partial   = 5,
  Dpb       = 6,
  Bin       = 7,
  Line      = 8,
  Comv      = 10,
  NonComv   = 11,
  Persist   = 12,
};

constexpr uint32_t scratchType[5] = {Bin, Comv, NonComv, Line, Partial};

struct Buffer {
  uint32_t type = 0, index = 0, off = 0, capacity = 0, size = 0, port = 0;
  uint32_t extIova = 0;
  int extSlot = -1;
  uint32_t base = kArenaBase;
  volatile uint8_t *va = nullptr;
  bool queued = false, pendingRelease = false, readonly = false, released = false;
  uint32_t iova() const { return extIova ? extIova : base + off; }
};

struct Layout {
  Buffer buf[kSlots] = {};
  unsigned used = 0;
  uint32_t bytes = 0;
  bool general = false;
  caps::CodecId codec = caps::CodecId::Avc;
  unsigned dpbCount = kMaxN;
  unsigned rawCount = kMaxN;
  CodecGeometry geo;
  CodecGeometry initGeo;
  uint32_t iovaBase = kArenaBase;
  volatile uint8_t *cpu = nullptr;

  void place(uint32_t iova, volatile uint8_t *arena) {
    iovaBase = iova;
    cpu = arena;
    for (unsigned i = 0; i < used; ++i) {
      buf[i].base = iova;
      buf[i].va = arena ? (arena + buf[i].off) : nullptr;
    }
  }

  static constexpr bool bufferNeedsCpu(uint32_t type) {
    return type == Bitstream || type == Raw;
  }

  static constexpr uint32_t bufferMappedBytes(const Buffer &b) {
    return uint32_t((uint64_t(b.capacity) + 4095ull) & ~4095ull);
  }

  volatile uint8_t *bufferCpu(const Buffer &b) const {
    return b.va ? b.va : (cpu ? (cpu + b.off) : nullptr);
  }

  uint32_t mappedBytes() const {
    uint64_t total = 0;
    for (unsigned i = 0u; i < used; ++i) total += bufferMappedBytes(buf[i]);
    return total <= UINT32_MAX ? uint32_t(total) : 0u;
  }

  uint32_t arenaLimit() const { return kArenaBytes; }

  uint32_t arenaBytes() const {
    if (!general) return kAvcArenaBytes;
    const uint64_t span = (uint64_t(bytes) + 0x1fffffull) & ~0x1fffffull;
    return bytes && span <= kArenaBytes ? uint32_t(span) : 0u;
  }

  unsigned scratchCount() const { return 5u; }
  unsigned maxN() const { return general ? dpbCount : kMaxN; }

  uint32_t scratchSize(unsigned i, unsigned n, unsigned set = 1u) const {
    return set == 0u ? initGeo.scratchBytes(i, n) : geo.scratchBytes(i, n);
  }

  uint32_t rawBytes() const { return general ? geo.raw : kRawBytes; }
  uint32_t dpbBytes() const { return general ? geo.dpb : kDpbBytes; }
  uint32_t uvOffset() const { return general ? geo.uvOffset : kUvOffset; }
  uint32_t inputBytes() const { return general ? geo.input : kInputBytes; }
  uint32_t persistBytes() const {
    return general ? geo.persist : uint32_t(CodecGeometry::calcPersistBytes(caps::CodecId::Avc));
  }

  // Every buffer is 16 KiB aligned and followed by a 16 KiB unmapped SMMU guard gap.
  bool add(uint32_t type, unsigned index, uint32_t capacity, uint32_t port) {
    const uint64_t off = (uint64_t(bytes) + 16383ull) & ~16383ull;
    const uint64_t end = off + ((uint64_t(capacity) + 16383ull) & ~16383ull) + 16384ull;
    if (!capacity || used >= kSlots || end > arenaLimit())
      return false;
    Buffer &b = buf[used++];
    b = Buffer{};
    b.base = iovaBase;
    b.type = type;
    b.index = index;
    b.off = uint32_t(off);
    b.capacity = capacity;
    b.size = capacity;
    b.port = port;
    bytes = uint32_t(end);
    return true;
  }

  bool initCodec(caps::CodecId id, uint32_t codedWidth, uint32_t codedHeight, uint32_t depth, uint32_t minDpb = 0u) {
    used = bytes = 0u;
    general = false;
    codec = id;
    if (!geo.configure(id, codedWidth, codedHeight, depth) ||
        !initGeo.configure(id, kDefaultWidth, kDefaultHeight, depth)) {
      geo = CodecGeometry{};
      initGeo = CodecGeometry{};
      return false;
    }
    general = true;

    unsigned wantDpb = 16u, floorDpb = 4u, wantRaw = 4u, floorRaw = 4u;
    if (id == caps::CodecId::Av1) {
      wantDpb = 11u;
      floorDpb = 11u;
      floorRaw = 2u;
    } else if (id == caps::CodecId::Vp9) {
      wantDpb = 16u;
      floorDpb = 11u;
      floorRaw = 2u;
    } else if (minDpb) {
      const unsigned capped = minDpb > 16u ? 16u : minDpb;
      const unsigned target = capped + 4u;
      floorDpb = capped < 4u ? 4u : capped;
      wantDpb = target < 8u ? 8u : (target > 20u ? 20u : target);
    } else {
      wantDpb = 16u;
      floorDpb = 4u;
    }

    for (unsigned d = wantDpb; d >= floorDpb; --d) {
      for (unsigned r = wantRaw; r >= floorRaw; --r) {
        dpbCount = d;
        rawCount = r;
        if (populate()) return true;
      }
    }
    used = bytes = 0u;
    general = false;
    geo = CodecGeometry{};
    initGeo = CodecGeometry{};
    return false;
  }

  bool populate() {
    used = bytes = 0u;
    if (!add(Bitstream, 0u, inputBytes(), 1u) ||
        !add(Bitstream, 1u, inputBytes(), 1u) ||
        !add(Persist, 0u, persistBytes(), 0u))
      return false;
    const caps::CodecCaps *ccaps = caps::findById(codec);
    const unsigned initScratchN = (general && ccaps) ? ccaps->defaultMinOutput : (dpbCount > rawCount ? dpbCount : rawCount);
    const unsigned postScratchN = dpbCount > rawCount ? dpbCount : rawCount;
    for (unsigned set = 0u; set < 2u; ++set) {
      const unsigned n = set == 0u ? initScratchN : postScratchN;
      for (unsigned i = 0u; i < scratchCount(); ++i) {
        const uint32_t sz = scratchSize(i, n, set);
        if (!sz) continue;
        if (!add(scratchType[i], set, sz, 1u)) return false;
      }
    }
    const unsigned pairs = dpbCount < rawCount ? dpbCount : rawCount;
    for (unsigned i = 0u; i < pairs; ++i)
      if (!add(Dpb, i, dpbBytes(), 2u) || !add(Raw, i, rawBytes(), 2u)) return false;
    for (unsigned i = pairs; i < dpbCount; ++i)
      if (!add(Dpb, i, dpbBytes(), 2u)) return false;
    for (unsigned i = pairs; i < rawCount; ++i)
      if (!add(Raw, i, rawBytes(), 2u)) return false;
    return arenaBytes() != 0u;
  }

  Buffer *find(uint32_t type, uint32_t index) {
    for (unsigned i = 0u; i < used; ++i)
      if (buf[i].type == type && buf[i].index == index)
        return &buf[i];
    return nullptr;
  }

  const Buffer *find(uint32_t type, uint32_t index) const {
    for (unsigned i = 0u; i < used; ++i)
      if (buf[i].type == type && buf[i].index == index)
        return &buf[i];
    return nullptr;
  }

  bool mapped(unsigned page) const {
    if (page >= arenaBytes() / 4096u) return false;
    const uint32_t off = page * 4096u;
    for (unsigned i = 0u; i < used; ++i)
      if (off >= buf[i].off && off - buf[i].off < ((uint64_t(buf[i].capacity) + 4095ull) & ~4095ull))
        return true;
    return false;
  }
};

} // namespace session
} // namespace baldurvideo
