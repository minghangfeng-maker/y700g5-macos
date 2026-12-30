// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (SM8850P / Kaanapali) Gunyah-safe Stage-1 VMSAv8-64 SMMU page-table pool
// and 2 MiB-granule IOVA space allocator covering [0x40000000, 0xe0000000):
//   L1[1]     [0x40000000, 0x80000000) — zero-copy IOSurface slots (1 GiB)
//   L1[2]     [0x80000000, 0x80400000) — HFI Gen2 queues + SFR UC region (4 MiB)
//   L1[2..3]  [0x80400000, 0xe0000000) — per-session arenas with 16 KiB guards (1532 MiB)
//
// Supports BOTH non-contiguous 4 KiB physical table pages (immune to XNU physical memory
// fragmentation) and contiguous backing (host tests). Zero static global arrays in __DATA.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "BaldurVideoHw.h"
#include "BaldurVideoBuffers.h"

namespace baldurvideo {
namespace vsmmu {

constexpr uint32_t kZeroCopyBase = BALDUR_VIDEO_ZEROCOPY_BASE;
constexpr uint32_t kZeroCopyEnd = BALDUR_VIDEO_ZEROCOPY_END;
constexpr uint32_t kZeroCopyBytes = BALDUR_VIDEO_ZEROCOPY_BYTES;
constexpr uint32_t kIovaBase = BALDUR_VIDEO_IOVA_BASE;
constexpr uint32_t kArenaBase = BALDUR_VIDEO_ARENA_BASE;
constexpr uint32_t kIovaLimit = BALDUR_VIDEO_IOVA_LIMIT;
constexpr uint32_t kUcRegionBytes = BALDUR_HFI_UC_DECLARED_BYTES;
constexpr unsigned kUcPages = BALDUR_HFI_UC_BACKED_BYTES / 4096u;
constexpr unsigned kUcWindowPages = kUcRegionBytes / 4096u;

static_assert(kZeroCopyBase > BALDUR_CP_REGION1_START + BALDUR_CP_REGION1_SIZE,
              "zero-copy window must lie strictly above secure TZ CP region");
static_assert(kZeroCopyBase + kZeroCopyBytes == kIovaBase &&
              kIovaBase + kUcRegionBytes == kArenaBase &&
              kArenaBase < kIovaLimit,
              "IOVA layout must be contiguous and below Iris dma_mask");

constexpr uint64_t kL1Span = 1ull << 30, kL2Span = 1ull << 21;
constexpr unsigned tablePagesForRange(uint64_t start, uint64_t end) {
  if (end <= start) return 1u;
  const uint64_t firstL1 = start >> 30, lastL1 = (end - 1u) >> 30;
  const uint64_t firstL2 = start >> 21, lastL2 = (end - 1u) >> 21;
  return unsigned(1u + (lastL1 - firstL1 + 1u) + (lastL2 - firstL2 + 1u));
}

constexpr unsigned kMinUcTablePages = tablePagesForRange(kIovaBase, uint64_t(kIovaBase) + kUcRegionBytes);
constexpr unsigned kMaxPoolTablePages = tablePagesForRange(kZeroCopyBase, kIovaLimit); // 1 + 3 + 1280 = 1284
static_assert(kMinUcTablePages == 4u && kMaxPoolTablePages == 1284u, "table page counts");

// Matches BaldurVideoBringup.cpp Stage-1 bank MAIR0=0xff (idx 0 = Normal WB-RWA) + ASID-tagged nG:
// UXN(54) | PXN(53) | nG(11) | AF(10) | SH=IS(9:8=3) | AP=RW(7:6=1) | AttrIdx=0 | Page(1:0=3)
constexpr uint64_t kOutMask = 0x0000fffffffff000ull;
constexpr uint64_t kDescTable = 3ull;
constexpr uint64_t kDescPage = 3ull;
constexpr uint64_t kLeafFlags = 0x0060000000000f43ull;
constexpr uint64_t kAfBit = 1ull << 10;

constexpr uint64_t tableDesc(uint64_t pa) { return (pa & kOutMask) | kDescTable; }
constexpr uint64_t pageDesc(uint64_t pa) { return (pa & kOutMask) | kLeafFlags; }

constexpr uint16_t kNoPage = 0xffffu;

// Dynamically heap-allocated page-table pool (placed inside heap-allocated VideoState in kernel,
// never as a static global in __DATA). O(1) map/unmap/walk for non-contiguous 4 KiB table pages.
struct Pool {
  uint64_t *pageVa[kMaxPoolTablePages] = {};
  uint64_t pagePa[kMaxPoolTablePages] = {};
  uint16_t l2Idx[4] = {kNoPage, kNoPage, kNoPage, kNoPage};
  uint16_t l3Idx[4][512] = {};
  uint64_t paLimit = 1ull << 40;
  unsigned pageCount = 0;
  unsigned usedPages = 0;

  void clearIndices() {
    for (unsigned i = 0; i < 4u; ++i) {
      l2Idx[i] = kNoPage;
      for (unsigned j = 0; j < 512u; ++j) l3Idx[i][j] = kNoPage;
    }
  }

  static constexpr bool validPa(uint64_t pa, uint64_t limit) {
    return pa != 0ull && (pa & 0xfffull) == 0ull && pa < limit && 4096ull <= (limit - pa);
  }

  bool validPa(uint64_t pa) const {
    return validPa(pa, paLimit);
  }

  uint64_t rootPa() const { return usedPages ? pagePa[0] : 0ull; }
  uint64_t *rootVa() const { return usedPages ? pageVa[0] : nullptr; }

  // Initialize pool from an array of (va, pa) 4 KiB page-table pages (need not be physically contiguous).
  bool initPages(uint64_t *const *vas, const uint64_t *pas, unsigned count, uint64_t limit) {
    clearIndices();
    pageCount = 0;
    usedPages = 0;
    paLimit = limit;
    if (!vas || !pas || count < kMinUcTablePages || count > kMaxPoolTablePages) return false;
    for (unsigned i = 0; i < count; ++i) {
      if (!vas[i] || !validPa(pas[i])) return false;
      pageVa[i] = vas[i];
      pagePa[i] = pas[i];
    }
    pageCount = count;
    return reset();
  }

  // Convenience initializer for contiguous page-table buffers (e.g., host tests or small UC pools).
  bool initContiguous(uint64_t *baseVa, uint64_t basePa, unsigned count, uint64_t limit) {
    clearIndices();
    pageCount = 0;
    usedPages = 0;
    paLimit = limit;
    if (!baseVa || count < kMinUcTablePages || count > kMaxPoolTablePages) return false;
    for (unsigned i = 0; i < count; ++i) {
      const uint64_t off = uint64_t(i) * 4096ull;
      if (basePa > UINT64_MAX - off) return false;
      const uint64_t pa = basePa + off;
      if (!validPa(pa)) return false;
      pageVa[i] = baseVa + uint64_t(i) * 512ull;
      pagePa[i] = pa;
    }
    pageCount = count;
    return reset();
  }

  bool reset() {
    if (!pageCount || !pageVa[0]) return false;
    clearIndices();
    for (unsigned i = 0; i < 512u; ++i) pageVa[0][i] = 0ull;
    usedPages = 1u;
    return true;
  }

  bool allocTable(uint16_t &outIdx) {
    if (usedPages >= pageCount) return false;
    const uint16_t idx = uint16_t(usedPages++);
    uint64_t *va = pageVa[idx];
    for (unsigned i = 0; i < 512u; ++i) va[i] = 0ull;
    outIdx = idx;
    return true;
  }

  template <class CleanFn>
  bool map(uint32_t iova, uint64_t pa, CleanFn &&clean) {
    if (!usedPages || (iova & 0xfffu) || !validPa(pa)) return false;
    const unsigned i1 = iova >> 30;
    const unsigned i2 = (iova >> 21) & 511u;
    const unsigned i3 = (iova >> 12) & 511u;
    if (i1 >= 4u) return false;

    uint16_t idx2 = l2Idx[i1];
    if (idx2 == kNoPage) {
      if (!allocTable(idx2)) return false;
      clean(pageVa[idx2], 4096u);
      l2Idx[i1] = idx2;
      pageVa[0][i1] = tableDesc(pagePa[idx2]);
      clean(&pageVa[0][i1], sizeof(uint64_t));
    }

    uint16_t idx3 = l3Idx[i1][i2];
    if (idx3 == kNoPage) {
      if (!allocTable(idx3)) return false;
      clean(pageVa[idx3], 4096u);
      l3Idx[i1][i2] = idx3;
      pageVa[idx2][i2] = tableDesc(pagePa[idx3]);
      clean(&pageVa[idx2][i2], sizeof(uint64_t));
    }

    pageVa[idx3][i3] = pageDesc(pa);
    clean(&pageVa[idx3][i3], sizeof(uint64_t));
    return true;
  }

  bool map(uint32_t iova, uint64_t pa) {
    return map(iova, pa, [](const void *, size_t) {});
  }

  template <class CleanFn>
  void unmap(uint32_t iova, unsigned count, CleanFn &&clean) {
    if (!usedPages || (iova & 0xfffu) || !count) return;
    uint64_t cur = iova;
    uint64_t end = uint64_t(iova) + uint64_t(count) * 4096ull;
    if (end > (1ull << 32)) end = 1ull << 32;
    while (cur < end) {
      const unsigned i1 = unsigned(cur >> 30);
      if (i1 >= 4u || l2Idx[i1] == kNoPage) {
        cur = (cur + kL1Span) & ~(kL1Span - 1u);
        continue;
      }
      const unsigned i2 = unsigned((cur >> 21) & 511u);
      const uint16_t idx3 = l3Idx[i1][i2];
      if (idx3 == kNoPage) {
        cur = (cur + kL2Span) & ~(kL2Span - 1u);
        continue;
      }
      uint64_t nextL2 = (cur + kL2Span) & ~(kL2Span - 1u);
      if (nextL2 > end) nextL2 = end;
      uint64_t *l3 = pageVa[idx3];
      const unsigned first = unsigned((cur >> 12) & 511u);
      unsigned n = 0;
      while (cur < nextL2) {
        l3[(cur >> 12) & 511u] = 0ull;
        cur += 4096ull;
        ++n;
      }
      if (n) clean(&l3[first], size_t(n) * sizeof(uint64_t));
    }
  }

  void unmap(uint32_t iova, unsigned count) {
    unmap(iova, count, [](const void *, size_t) {});
  }

  // Architectural VMSAv8-64 walk verifying every descriptor pointer against stored table PAs.
  uint64_t walk(uint32_t iova) const {
    if (!usedPages) return 0ull;
    const unsigned i1 = iova >> 30;
    const unsigned i2 = (iova >> 21) & 511u;
    const unsigned i3 = (iova >> 12) & 511u;
    if (i1 >= 4u) return 0ull;
    const uint64_t d1 = pageVa[0][i1];
    if ((d1 & 3ull) != kDescTable || l2Idx[i1] == kNoPage ||
        (d1 & kOutMask) != pagePa[l2Idx[i1]])
      return 0ull;
    const uint64_t d2 = pageVa[l2Idx[i1]][i2];
    if ((d2 & 3ull) != kDescTable || l3Idx[i1][i2] == kNoPage ||
        (d2 & kOutMask) != pagePa[l3Idx[i1][i2]])
      return 0ull;
    const uint64_t d3 = pageVa[l3Idx[i1][i2]][i3];
    if ((d3 & 3ull) != kDescPage || !(d3 & kAfBit)) return 0ull;
    return (d3 & kOutMask) | (iova & 0xfffu);
  }

  // Map the HFI UC region [0x80000000, 0x80400000): kUcPages backed pages + scratch alias for tail.
  template <class CleanFn>
  bool mapUcRegion(const uint64_t *ucPages, unsigned count, uint64_t scratchPa, CleanFn &&clean) {
    if (!ucPages || count != kUcPages || !validPa(scratchPa)) return false;
    for (unsigned i = 0; i < kUcWindowPages; ++i) {
      const uint64_t pa = (i < count) ? ucPages[i] : scratchPa;
      if (!map(kIovaBase + 4096u * i, pa, clean)) return false;
    }
    for (unsigned i = 0; i < kUcWindowPages; ++i) {
      const uint64_t want = (i < count) ? ucPages[i] : scratchPa;
      if (walk(kIovaBase + 4096u * i) != want) return false;
    }
    return true;
  }

  // Map a single page-aligned slice of a chunked session arena buffer and verify every PTE walk.
  template <class CleanFn>
  bool mapArenaSlice(uint32_t iova, const uint64_t *pages, unsigned pageCount, CleanFn &&clean) {
    if (!usedPages || !pages || !pageCount || (iova & 4095u) ||
        iova < kArenaBase || uint64_t(iova) + uint64_t(pageCount) * 4096ull > kIovaLimit)
      return false;
    for (unsigned i = 0u; i < pageCount; ++i)
      if (!validPa(pages[i])) return false;
    for (unsigned i = 0u; i < pageCount; ++i) {
      if (!map(iova + 4096u * i, pages[i], clean)) {
        unmap(iova, i, clean);
        return false;
      }
    }
    for (unsigned i = 0u; i < pageCount; ++i) {
      if (walk(iova + 4096u * i) != pages[i]) {
        unmap(iova, pageCount, clean);
        return false;
      }
    }
    return true;
  }

  bool mapArenaSlice(uint32_t iova, const uint64_t *pages, unsigned pageCount) {
    return mapArenaSlice(iova, pages, pageCount, [](const void *, size_t) {});
  }

  // Verify every mapped buffer page walks to a valid non-zero PA and every 16 KiB guard gap
  // and trailing rounding page in [iovaBase, iovaBase + backingBytes) walks to 0 (unmapped).
  bool verifyArenaGuards(const session::Layout &layout, uint32_t backingBytes = 0u) const {
    const uint32_t arenaBytes = layout.arenaBytes();
    if (!backingBytes) backingBytes = arenaBytes;
    if (!usedPages || !arenaBytes || layout.bytes > arenaBytes || arenaBytes > backingBytes ||
        (backingBytes & 4095u) || layout.iovaBase < kArenaBase || (layout.iovaBase & 4095u) ||
        uint64_t(layout.iovaBase) + backingBytes > kIovaLimit)
      return false;

    bool sorted = true;
    for (unsigned b = 1u; b < layout.used; ++b) {
      const uint64_t prevEnd = uint64_t(layout.buf[b - 1u].off) + session::Layout::bufferMappedBytes(layout.buf[b - 1u]);
      if (layout.buf[b].off < prevEnd) { sorted = false; break; }
    }
    const unsigned activePages = backingBytes / 4096u;
    const uint32_t base = layout.iovaBase;
    unsigned cursor = 0u;
    for (unsigned i = 0u; i < activePages; ++i) {
      bool isMapped = false;
      if (sorted) {
        const uint32_t off = i * 4096u;
        while (cursor < layout.used) {
          const uint32_t end = layout.buf[cursor].off + session::Layout::bufferMappedBytes(layout.buf[cursor]);
          if (off < end) break;
          ++cursor;
        }
        isMapped = (cursor < layout.used) && (off >= layout.buf[cursor].off);
      } else {
        isMapped = layout.mapped(i);
      }
      const uint64_t got = walk(base + 4096u * i);
      if (isMapped ? (got == 0ull) : (got != 0ull)) return false;
    }
    return true;
  }

  // Map a session arena with unmapped 16 KiB guard gaps preserved between every buffer.
  template <class CleanFn>
  bool buildArena(const session::Layout &layout, const uint64_t *pages, uint32_t backingBytes, CleanFn &&clean) {
    const uint32_t arenaBytes = layout.arenaBytes();
    if (!backingBytes) backingBytes = arenaBytes;
    if (!usedPages || !pages || !arenaBytes || layout.bytes > arenaBytes || arenaBytes > backingBytes ||
        (backingBytes & 4095u) || layout.iovaBase < kArenaBase || (layout.iovaBase & 4095u) ||
        uint64_t(layout.iovaBase) + backingBytes > kIovaLimit)
      return false;
    bool sorted = true;
    for (unsigned b = 1u; b < layout.used; ++b) {
      const uint64_t prevEnd = uint64_t(layout.buf[b - 1u].off) + session::Layout::bufferMappedBytes(layout.buf[b - 1u]);
      if (layout.buf[b].off < prevEnd) { sorted = false; break; }
    }
    const unsigned activePages = backingBytes / 4096u;
    const uint32_t base = layout.iovaBase;
    auto pageMapped = [&](unsigned i, unsigned &cursor) -> bool {
      if (!sorted) return layout.mapped(i);
      const uint32_t off = i * 4096u;
      while (cursor < layout.used) {
        const uint32_t end = layout.buf[cursor].off + session::Layout::bufferMappedBytes(layout.buf[cursor]);
        if (off < end) break;
        ++cursor;
      }
      return (cursor < layout.used) && (off >= layout.buf[cursor].off);
    };
    unsigned c0 = 0u;
    for (unsigned i = 0u; i < activePages; ++i)
      if (pageMapped(i, c0) && !validPa(pages[i])) return false;
    unmap(base, activePages, clean);
    unsigned c1 = 0u;
    for (unsigned i = 0u; i < activePages; ++i) {
      if (pageMapped(i, c1) && !map(base + 4096u * i, pages[i], clean)) {
        unmap(base, activePages, clean);
        return false;
      }
    }
    unsigned c2 = 0u;
    for (unsigned i = 0u; i < activePages; ++i) {
      const uint64_t got = walk(base + 4096u * i);
      const uint64_t want = pageMapped(i, c2) ? pages[i] : 0ull;
      if (got != want) {
        unmap(base, activePages, clean);
        return false;
      }
    }
    return true;
  }

  bool buildArena(const session::Layout &layout, const uint64_t *pages, uint32_t backingBytes = 0u) {
    return buildArena(layout, pages, backingBytes, [](const void *, size_t) {});
  }

  template <class CleanFn>
  void clearArena(const session::Layout &layout, uint32_t backingBytes, CleanFn &&clean) {
    unmap(layout.iovaBase, backingBytes / 4096u, clean);
  }

  void clearArena(const session::Layout &layout, uint32_t backingBytes) {
    unmap(layout.iovaBase, backingBytes / 4096u);
  }
};

// First-fit IOVA range allocator in 2 MiB granules (one L3 table span each).
template <uint32_t Base, uint32_t End>
struct IovaSpace {
  static constexpr uint32_t kGranule = 1u << 21;
  static constexpr unsigned kCount = (End - Base) / kGranule;
  static_assert(Base % kGranule == 0 && End % kGranule == 0, "whole 2 MiB granules");
  bool used[kCount] = {};

  uint32_t take(uint32_t bytes) {
    const unsigned need = unsigned((uint64_t(bytes) + kGranule - 1u) / kGranule);
    if (!need || need > kCount) return 0u;
    for (unsigned at = 0u, run = 0u; at < kCount; ++at) {
      run = used[at] ? 0u : run + 1u;
      if (run < need) continue;
      for (unsigned i = at + 1u - need; i <= at; ++i) used[i] = true;
      return Base + (at + 1u - need) * kGranule;
    }
    return 0u;
  }

  void give(uint32_t iova, uint32_t bytes) {
    if (iova < Base || iova >= End) return;
    const unsigned first = (iova - Base) / kGranule;
    const unsigned need = unsigned((uint64_t(bytes) + kGranule - 1u) / kGranule);
    for (unsigned i = first; i < first + need && i < kCount; ++i) used[i] = false;
  }
};

} // namespace vsmmu
} // namespace baldurvideo
