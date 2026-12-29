// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (SM8850P / Kaanapali) SMMU L1[1] zero-copy IOSurface IOVA slot cache.
// Portable across kernel and host tests.
//
// Lifetime invariant:
// A slot's SMMU L3 PTEs share the exact lifetime of its IOMemoryDescriptor::prepare().
// Unbind MUST run in strict order:
//   firmware no longer holds buffer (after FBD, or after STOP/CLOSE ack; never while inFlight)
//   -> vsmmu::Pool::unmap() -> dsb sy -> per-bank TLBIASID + TLBSYNC -> complete() / release().
#pragma once
#include <stdint.h>
#include "BaldurVideoSmmuPool.h"

namespace baldurvideo {
namespace zerocopy {

constexpr unsigned kMaxSlots = 64u;

struct Window {
  uint32_t base = vsmmu::kZeroCopyBase;
  uint32_t size = vsmmu::kZeroCopyBytes;
  uint32_t stride = 0;
  unsigned count = 0;

  uint32_t slotIova(unsigned slot) const { return base + slot * stride; }
  bool contains(uint32_t iova, uint32_t bytes) const {
    if (!count || !bytes || iova < base) return false;
    const uint64_t end = uint64_t(iova) + uint64_t(bytes);
    return end <= uint64_t(base) + uint64_t(count) * stride;
  }
};

inline Window deriveWindow(uint32_t bufferBytes, uint32_t base = vsmmu::kZeroCopyBase,
                           uint32_t size = vsmmu::kZeroCopyBytes) {
  Window w;
  w.base = base;
  w.size = size;
  const uint64_t stride = (uint64_t(bufferBytes) + 4095ull) & ~4095ull;
  if (!bufferBytes || !stride || stride > size) return w;
  const uint64_t n = uint64_t(size) / stride;
  w.stride = uint32_t(stride);
  w.count = n > kMaxSlots ? kMaxSlots : unsigned(n);
  return w;
}

struct Slot {
  const void *md = nullptr;
  uint64_t offset = 0;
  uint32_t iova = 0, bytes = 0;
  unsigned pages = 0;
  uint64_t lastUse = 0;
  bool active = false, inFlight = false;
  void *handle = nullptr;
};

enum class ReserveStatus : uint8_t { Free, Evict, Busy, Full, Invalid };

struct Reserve {
  ReserveStatus status = ReserveStatus::Invalid;
  int slot = -1;
  void *evictedHandle = nullptr;
  uint32_t evictedIova = 0;
  unsigned evictedPages = 0;
};

struct Slots {
  Window window;
  Slot entries[kMaxSlots] = {};
  uint64_t clock = 0, hits = 0, misses = 0, evictions = 0;
  uint64_t restored = 0, leaked = 0, tlbFailures = 0;

  unsigned activeCount() const {
    unsigned n = 0u;
    for (unsigned i = 0u; i < window.count && i < kMaxSlots; ++i)
      if (entries[i].active) ++n;
    return n;
  }

  bool anyInFlight() const {
    for (unsigned i = 0u; i < window.count && i < kMaxSlots; ++i)
      if (entries[i].active && entries[i].inFlight) return true;
    return false;
  }

  bool configure(uint32_t bufferBytes, uint32_t base = vsmmu::kZeroCopyBase,
                 uint32_t size = vsmmu::kZeroCopyBytes) {
    if (activeCount() != 0u) return false;
    window = deriveWindow(bufferBytes, base, size);
    clock = hits = misses = evictions = restored = leaked = tlbFailures = 0;
    for (auto &e : entries) e = Slot{};
    return window.count > 0u;
  }

  // Keyed strictly by retained IOMemoryDescriptor* (+ offset + bytes), never surfaceID or first-page PA.
  int tryHit(const void *md, uint64_t offset, uint32_t bytes, uint32_t *outIova) {
    if (outIova) *outIova = 0u;
    if (!md || !bytes || !window.count) return -1;
    for (unsigned i = 0u; i < window.count; ++i) {
      auto &e = entries[i];
      if (!e.active || e.md != md || e.offset != offset || e.bytes != bytes) continue;
      if (e.inFlight) return -2;
      e.inFlight = true;
      e.lastUse = ++clock;
      ++hits;
      if (outIova) *outIova = e.iova;
      return int(i);
    }
    return -1;
  }

  Reserve planBind(const void *md, uint32_t bytes) const {
    Reserve r;
    if (!md || !bytes || (bytes & 4095u) || !window.count || bytes > window.stride) return r;
    for (unsigned i = 0u; i < window.count; ++i) {
      const auto &e = entries[i];
      if (!e.active || e.md != md) continue;
      if (e.inFlight) { r.status = ReserveStatus::Busy; return r; }
      r.status = ReserveStatus::Evict;
      r.slot = int(i);
      r.evictedHandle = e.handle;
      r.evictedIova = e.iova;
      r.evictedPages = e.pages;
      return r;
    }
    for (unsigned i = 0u; i < window.count; ++i) {
      if (!entries[i].active) {
        r.status = ReserveStatus::Free;
        r.slot = int(i);
        return r;
      }
    }
    int victim = -1;
    uint64_t oldest = UINT64_MAX;
    for (unsigned i = 0u; i < window.count; ++i) {
      if (!entries[i].inFlight && entries[i].lastUse < oldest) {
        oldest = entries[i].lastUse;
        victim = int(i);
      }
    }
    if (victim < 0) { r.status = ReserveStatus::Full; return r; }
    r.status = ReserveStatus::Evict;
    r.slot = victim;
    r.evictedHandle = entries[victim].handle;
    r.evictedIova = entries[victim].iova;
    r.evictedPages = entries[victim].pages;
    return r;
  }

  void commit(unsigned slot, const void *md, uint64_t offset, uint32_t bytes,
              unsigned pages, void *handle) {
    if (slot >= window.count) return;
    auto &e = entries[slot];
    e.md = md;
    e.offset = offset;
    e.iova = window.slotIova(slot);
    e.bytes = bytes;
    e.pages = pages;
    e.lastUse = ++clock;
    e.active = true;
    e.inFlight = true;
    e.handle = handle;
    ++misses;
  }

  void clearSlot(unsigned slot) {
    if (slot < kMaxSlots) entries[slot] = Slot{};
  }

  bool releaseInFlight(unsigned slot) {
    if (slot >= window.count || !entries[slot].active || !entries[slot].inFlight) return false;
    entries[slot].inFlight = false;
    return true;
  }

  bool canUnbind(unsigned slot) const {
    return slot < window.count && entries[slot].active && !entries[slot].inFlight;
  }

  void markAllIdle() {
    for (unsigned i = 0u; i < window.count && i < kMaxSlots; ++i)
      entries[i].inFlight = false;
  }

  void reset() {
    if (activeCount() != 0u) return;
    window = Window{};
    clock = hits = misses = evictions = 0;
  }
};

struct DirectAttributes {
  uint32_t bytesPerRowAlignment = 0;
  uint32_t planeAlignment = 0;
  uint32_t extendedPixelsBottom = 0;
  uint32_t extendedPixelsRight = 0;
};

inline DirectAttributes directAttributes(uint32_t width, uint32_t height, uint32_t codedWidth,
                                         uint32_t codedHeight, uint32_t depth) {
  DirectAttributes a;
  const uint32_t bprAlign = depth == 10u ? 256u : 128u;
  const uint32_t sampleBytes = depth == 10u ? 2u : 1u;
  const uint32_t wantW = codedWidth > width ? codedWidth : width;
  const uint32_t wantH = codedHeight > height ? codedHeight : height;
  const uint32_t scanlines = (wantH + 31u) & ~31u;
  const uint32_t activeStride = (width * sampleBytes + bprAlign - 1u) & ~(bprAlign - 1u);
  const uint32_t codedStride = (wantW * sampleBytes + bprAlign - 1u) & ~(bprAlign - 1u);
  a.bytesPerRowAlignment = bprAlign;
  a.planeAlignment = 4096u;
  a.extendedPixelsBottom = scanlines > height ? (scanlines - height) : 0u;
  a.extendedPixelsRight = codedStride > activeStride ? (wantW - width) : 0u;
  return a;
}

struct DirectPlan {
  uint64_t offset = 0;
  uint32_t pages = 0;
  const char *refused = nullptr;
  bool ok() const { return !refused; }
};

} // namespace zerocopy
} // namespace baldurvideo
