// SPDX-License-Identifier: BSD-2-Clause-Patent
// Segmented planar NV12/P010 frame and tile copy into caller IOSurface memory with PoC cache publish.
#pragma once
#include <stdint.h>
#include "BaldurVideoVTContract.h"

namespace baldurvideo { namespace vtsurface {
// Copy a crop of the active samples to a place in the destination through arbitrary destination segments
// (physical aperture runs from a prepared IOMemoryDescriptor) and clean+invalidate each written span
// before advancing, ending with one completion barrier. The caller has validated both.
template<class Window, class Publisher>
inline bool copyPlaced(const native::Layout &l, const uint8_t *src, const vtcontract::Surface &surface,
                       const vtcontract::Placement &at, Window &window, Publisher &publisher) {
  const uint64_t sampleBytes = l.bitdepth == 10 ? 2 : 1;
  uint64_t segStart = 0, segEnd = 0, dirtyStart = 0, dirtyEnd = 0;
  uint8_t *segVa = nullptr;
  auto flush = [&]() {
    if (dirtyStart < dirtyEnd) publisher.clean(segVa + dirtyStart, dirtyEnd - dirtyStart);
    dirtyStart = segEnd - segStart;
    dirtyEnd = 0;
  };
  auto copySpan = [&](uint64_t dstOff, const uint8_t *srcPtr, uint64_t rem) -> bool {
    while (rem) {
      if (dstOff < segStart || dstOff >= segEnd) {
        flush();
        uint8_t *va = nullptr;
        uint64_t segLen = 0;
        if (!window(dstOff, va, segLen) || !va || !segLen) return false;
        if (segLen > surface.size - dstOff) segLen = surface.size - dstOff;
        segStart = dstOff;
        segEnd = dstOff + segLen;
        segVa = va;
        dirtyStart = segLen;
        dirtyEnd = 0;
      }
      const uint64_t inSeg = dstOff - segStart;
      const uint64_t avail = segEnd - dstOff;
      const uint64_t take = rem < avail ? rem : avail;
      memcpy(segVa + inSeg, srcPtr, size_t(take));
      if (inSeg < dirtyStart) dirtyStart = inSeg;
      if (inSeg + take > dirtyEnd) dirtyEnd = inSeg + take;
      dstOff += take;
      srcPtr += take;
      rem -= take;
    }
    return true;
  };
  for (unsigned p = 0; p < 2; ++p) {
    const uint64_t rows = p ? (at.height + 1) / 2 : at.height;
    const uint64_t rowBytes = p ? (at.width + 1) / 2 * 2 * sampleBytes : at.width * sampleBytes;
    const uint64_t dstStride = surface.plane[p].stride;
    const uint64_t srcBase = (p ? l.uvOffset + uint64_t(at.y / 2) * l.stride : l.yOffset + uint64_t(at.y) * l.stride) + at.x * sampleBytes;
    const uint64_t dstBase = surface.plane[p].offset + (p ? at.dy / 2 : at.dy) * dstStride + at.dx * sampleBytes;
    if (l.stride == rowBytes && dstStride == rowBytes) {
      if (!copySpan(dstBase, src + srcBase, rows * rowBytes)) return false;
    } else {
      for (uint64_t y = 0; y < rows; ++y)
        if (!copySpan(dstBase + y * dstStride, src + srcBase + y * l.stride, rowBytes)) return false;
    }
    flush();
  }
  publisher.finish();
  return true;
}
// A whole decoded picture into a surface of its size.
template<class Window, class Publisher>
inline bool copyAndPublishSegments(const native::Layout &l, uint64_t length, const uint8_t *src,
                                   const vtcontract::Surface &surface, Window &window, Publisher &publisher) {
  if (!src || !vtcontract::layout(l, length) || !vtcontract::surface(surface, l.width, l.height, l.format)) return false;
  return copyPlaced(l, src, surface, vtcontract::Placement{0, 0, l.width, l.height, 0, 0}, window, publisher);
}
// A tile's crop into its place in the caller's canvas.
template<class Window, class Publisher>
inline bool copyTileAndPublishSegments(const native::Layout &l, uint64_t length, const uint8_t *src,
                                       const vtcontract::Surface &canvas, const vtcontract::Placement &at,
                                       Window &window, Publisher &publisher) {
  if (!src || !vtcontract::layout(l, length) || !vtcontract::placement(canvas, l.format, l.width, l.height, at)) return false;
  return copyPlaced(l, src, canvas, at, window, publisher);
}
} }
