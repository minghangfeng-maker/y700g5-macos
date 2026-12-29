// SPDX-License-Identifier: BSD-2-Clause-Patent
// Bounded AV1 Main (Profile 0, 8/10-bit 4:2:0) av1C configuration and OBU Temporal Unit
// validation/normalization for BALDUR (SM8850P) Iris VPU 4.0.
#pragma once
#include <stdint.h>
#include <string.h>
#include "../BaldurVideoCaps.h"

namespace baldurvideo { namespace av1 {

constexpr uint32_t MaxAu = 8u << 20;
constexpr uint32_t MaxConfigObus = 4096;

struct Config {
  uint8_t av1c[4] = {};
  uint8_t configObus[MaxConfigObus] = {};
  uint32_t configObusBytes = 0;
  uint32_t width = 0, height = 0;
  uint32_t codedWidth = 0, codedHeight = 0;
  uint32_t profile = 0, level = 0, tier = 0, bitDepth = 8;
  uint32_t color = 0x14000003u;
  uint32_t maxDpb = 11;
  bool reducedStill = false;

  bool valid() const { return av1c[0] == 0x81 && caps::dimensionsSupported(width, height); }
  bool same(const Config &c) const {
    return valid() && c.valid() && width == c.width && height == c.height &&
           !memcmp(av1c, c.av1c, 4) && configObusBytes == c.configObusBytes &&
           (!configObusBytes || !memcmp(configObus, c.configObus, configObusBytes));
  }
  uint32_t parameterBytes() const { return configObusBytes; }
  uint32_t hfiProfile() const { return 0u; } // V4L2_MPEG_VIDEO_AV1_PROFILE_MAIN
  uint32_t hfiLevel() const { return level; } // V4L2_MPEG_VIDEO_AV1_LEVEL_2_0..6_1 == seq_level_idx 0..17
  uint32_t hfiTier() const { return tier; }
};

// Best-effort AV1 Sequence Header OBU color_config() parser (AV1 Spec 5.5.1 / 5.5.2)
// to pack HFI_PROP_SIGNAL_COLOR_INFO (including bit 25 fullRange). Leaves colorOut
// unchanged on truncated/synthetic sequence headers.
inline void parseSeqHdrColor(const uint8_t *p, uint32_t n, uint32_t &colorOut) {
  if (!p || n < 4) return;
  uint32_t bitPos = 0;
  bool ok = true;
  auto readBits = [&](unsigned k) -> uint32_t {
    if (!ok) return 0;
    uint32_t v = 0;
    for (unsigned i = 0; i < k; ++i) {
      const uint32_t bi = bitPos >> 3;
      if (bi >= n) { ok = false; return 0; }
      v = (v << 1) | ((p[bi] >> (7u - (bitPos & 7u))) & 1u);
      ++bitPos;
    }
    return v;
  };
  auto skipUvlc = [&]() {
    unsigned zeros = 0;
    while (ok && !readBits(1)) {
      if (++zeros >= 32) { ok = false; return; }
    }
    if (ok && zeros > 0) readBits(zeros);
  };
  const uint32_t seqProfile = readBits(3);
  (void)readBits(1); // still_picture
  const bool reducedStill = readBits(1) != 0;
  if (reducedStill) {
    (void)readBits(5); // seq_level_idx[0]
  } else {
    const bool timingPresent = readBits(1) != 0;
    bool decModelPresent = false;
    uint32_t bdl = 0;
    if (timingPresent) {
      (void)readBits(32); (void)readBits(32);
      if (readBits(1)) skipUvlc();
      decModelPresent = readBits(1) != 0;
      if (decModelPresent) {
        bdl = readBits(5) + 1u;
        (void)readBits(32); (void)readBits(5); (void)readBits(5);
      }
    }
    const bool initDelayPresent = readBits(1) != 0;
    const uint32_t opCnt = readBits(5);
    for (uint32_t i = 0; i <= opCnt && ok; ++i) {
      (void)readBits(12);
      const uint32_t lvl = readBits(5);
      if (lvl > 7) (void)readBits(1);
      if (decModelPresent && readBits(1)) {
        (void)readBits(bdl); (void)readBits(bdl); (void)readBits(1);
      }
      if (initDelayPresent && readBits(1)) (void)readBits(4);
    }
  }
  const uint32_t wBits = readBits(4) + 1u;
  const uint32_t hBits = readBits(4) + 1u;
  (void)readBits(wBits);
  (void)readBits(hBits);
  if (!reducedStill && readBits(1)) {
    (void)readBits(4); (void)readBits(3);
  }
  (void)readBits(3); // sb128, filter_intra, intra_edge_filter
  if (!reducedStill) {
    (void)readBits(4); // interintra, masked, warped, dual_filter
    const bool orderHint = readBits(1) != 0;
    if (orderHint) (void)readBits(2);
    uint32_t forceScreen = 2;
    if (!readBits(1)) forceScreen = readBits(1);
    if (forceScreen > 0 && !readBits(1)) (void)readBits(1);
    if (orderHint) (void)readBits(3);
  }
  (void)readBits(3); // superres, cdef, restoration
  // color_config()
  const bool highBitDepth = readBits(1) != 0;
  if (seqProfile == 2 && highBitDepth) (void)readBits(1);
  const bool monoChrome = (seqProfile != 1) ? (readBits(1) != 0) : false;
  const bool colorDesc = readBits(1) != 0;
  uint32_t primaries = 2, transfer = 2, matrix = 2;
  if (colorDesc) {
    primaries = readBits(8);
    transfer = readBits(8);
    matrix = readBits(8);
  }
  // av1C already enforced 4:2:0 non-monochrome; ignore contradictory monochrome
  // or sRGB identity (1/13/0, which mandates 4:4:4 per AV1 Spec 5.5.2).
  if (!ok || monoChrome || (primaries == 1 && transfer == 13 && matrix == 0)) return;
  const bool fullRange = readBits(1) != 0;
  if (!ok) return;
  colorOut = (matrix & 0xffu) | ((transfer & 0xffu) << 8) | ((primaries & 0xffu) << 16) |
             (uint32_t(colorDesc) << 24) | (fullRange ? (1u << 25) : 0u) | (5u << 26) | (1u << 29);
}

struct ObuWalk {
  bool hasSeqHdr = false;
  bool hasFrame = false;
  bool hasKeyframe = false;
  bool showFrame = false;
  bool reducedStill = false;
  const uint8_t *seqHdr = nullptr;
  uint32_t seqHdrBytes = 0;
};

inline bool walkObus(const uint8_t *p, uint32_t n, ObuWalk *out = nullptr, bool initReducedStill = false) {
  if (!p || !n || n > MaxAu) return false;
  ObuWalk w;
  w.reducedStill = initReducedStill;
  uint32_t at = 0;
  while (at < n) {
    const uint8_t hdr = p[at++];
    if (hdr & 0x80u) return false; // obu_forbidden_bit must be 0
    const uint32_t type = (hdr >> 3) & 0x0fu;
    const bool ext = (hdr & 0x04u) != 0;
    const bool hasSize = (hdr & 0x02u) != 0;
    if (!hasSize) return false; // Iris stateful decoder consumes size-delimited OBUs
    if (ext) {
      if (at >= n) return false;
      ++at;
    }
    uint64_t obuSize = 0;
    unsigned shift = 0;
    bool done = false;
    for (unsigned i = 0; i < 8 && at < n; ++i) {
      const uint8_t byte = p[at++];
      obuSize |= uint64_t(byte & 0x7fu) << shift;
      if (!(byte & 0x80u)) { done = true; break; }
      shift += 7;
    }
    if (!done || obuSize > n - at) return false;
    if (type == 1u) {
      w.hasSeqHdr = true;
      w.seqHdr = p + at;
      w.seqHdrBytes = uint32_t(obuSize);
      if (obuSize > 0) w.reducedStill = (p[at] & 0x08u) != 0;
    } else if (type == 3u || type == 6u) {
      w.hasFrame = true;
      if (w.reducedStill) {
        w.hasKeyframe = true;
        w.showFrame = true;
      } else if (obuSize > 0) {
        const uint8_t b0 = p[at];
        if (b0 & 0x80u) {
          w.showFrame = true; // show_existing_frame == 1
        } else {
          if (!(b0 & 0x60u)) w.hasKeyframe = true; // frame_type == KEY_FRAME (0)
          if (b0 & 0x10u) w.showFrame = true;      // show_frame == 1
        }
      }
    }
    at += uint32_t(obuSize);
  }
  if (out) *out = w;
  return at == n;
}

// ISO BMFF AV1 Codec Configuration Box ('av1C'):
//   p[0]: marker(1)=1 | version(7)=1 -> 0x81
//   p[1]: seq_profile(3) | seq_level_idx_0(5)
//   p[2]: seq_tier_0(1) | high_bitdepth(1) | twelve_bit(1) | monochrome(1) | chroma_x(1) | chroma_y(1) | sample_pos(2)
//   p[3]: initial_presentation_delay flags & value
//   p[4..n): optional configOBUs
inline bool config(const uint8_t *p, uint32_t n, uint32_t width, uint32_t height, Config &c) {
  memset(static_cast<void *>(&c), 0, sizeof(c));
  c.color = 0x14000003u;
  if (!p || n < 4 || !caps::dimensionsSupported(width, height)) return false;
  if (p[0] != 0x81u) return false;
  const uint32_t profile = (p[1] >> 5) & 0x7u;
  const uint32_t level = p[1] & 0x1fu;
  const uint32_t tier = (p[2] >> 7) & 0x1u;
  const bool highBitDepth = (p[2] & 0x40u) != 0;
  const bool twelveBit = (p[2] & 0x20u) != 0;
  const bool monochrome = (p[2] & 0x10u) != 0;
  const bool subX = (p[2] & 0x08u) != 0;
  const bool subY = (p[2] & 0x04u) != 0;
  const uint32_t maxLevel = caps::findById(caps::CodecId::Av1)->maxLevel;
  // AV1 Spec 6.4.1: seq_level_idx == 31 denotes maximum parameters (unconstrained);
  // map to VPU maxLevel (Level 6.1) for HFI admission while keeping av1c[] verbatim.
  if (profile != 0 || (level > maxLevel && level != 31u)) return false;
  if (twelveBit || monochrome || !subX || !subY) return false; // 8/10-bit 4:2:0 only
  const uint32_t obuBytes = n - 4u;
  if (obuBytes > MaxConfigObus) return false;
  ObuWalk cw;
  if (obuBytes && !walkObus(p + 4, obuBytes, &cw)) return false;
  memcpy(c.av1c, p, 4);
  if (obuBytes) memcpy(c.configObus, p + 4, obuBytes);
  c.configObusBytes = obuBytes;
  c.width = width;
  c.height = height;
  c.codedWidth = caps::codedAlignUp(width, 16u);
  c.codedHeight = caps::codedAlignUp(height, 16u);
  c.profile = profile;
  c.level = (level == 31u) ? maxLevel : level;
  c.tier = tier;
  c.bitDepth = highBitDepth ? 10u : 8u;
  c.maxDpb = 11u;
  c.reducedStill = cw.reducedStill;
  if (cw.seqHdr && cw.seqHdrBytes) parseSeqHdrColor(cw.seqHdr, cw.seqHdrBytes, c.color);
  return true;
}

inline bool accessUnit(const uint8_t *p, uint32_t n, const Config &c, ObuWalk *walk = nullptr) {
  if (!c.valid()) return false;
  ObuWalk w;
  if (!walkObus(p, n, &w, c.reducedStill)) return false;
  if (walk) *walk = w;
  return w.hasFrame || w.hasSeqHdr;
}

inline bool normalized(const uint8_t *p, uint32_t n, const Config &c, ObuWalk *walk = nullptr) {
  return accessUnit(p, n, c, walk);
}

inline uint32_t normalize(const uint8_t *p, uint32_t n, uint8_t *out, uint32_t cap, const Config &c, bool prepend) {
  ObuWalk w;
  if (!out || !accessUnit(p, n, c, &w)) return 0;
  const uint32_t prefix = (prepend && !w.hasSeqHdr) ? c.configObusBytes : 0;
  if (n > cap || prefix > cap - n || prefix + n > MaxAu) return 0;
  if (prefix) memcpy(out, c.configObus, prefix);
  memcpy(out + prefix, p, n);
  return prefix + n;
}

} }
