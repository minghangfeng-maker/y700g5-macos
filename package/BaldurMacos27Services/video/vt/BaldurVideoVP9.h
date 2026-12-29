// SPDX-License-Identifier: BSD-2-Clause-Patent
// Bounded VP9 Profile 0/2 (8/10-bit 4:2:0) vpcC configuration, uncompressed frame
// header inspection, and Annex B superframe splitting for BALDUR (SM8850P) Iris VPU 4.0.
#pragma once
#include <stdint.h>
#include <string.h>
#include "../BaldurVideoCaps.h"

namespace baldurvideo { namespace vp9 {

constexpr uint32_t MaxAu = 8u << 20;
constexpr uint32_t MaxConfigBytes = 64;

struct Config {
  uint8_t raw[MaxConfigBytes] = {};
  uint32_t rawBytes = 0;
  uint32_t width = 0, height = 0;
  uint32_t codedWidth = 0, codedHeight = 0;
  uint32_t profile = 0, level = 0, bitDepth = 8;
  uint32_t color = 0x14000003; // unspecified video-signal, limited range
  uint32_t maxDpb = 11;

  bool valid() const { return rawBytes >= 12 && caps::dimensionsSupported(*caps::findById(caps::CodecId::Vp9), width, height); }
  bool same(const Config &c) const {
    return valid() && c.valid() && width == c.width && height == c.height &&
           rawBytes == c.rawBytes && !memcmp(raw, c.raw, rawBytes);
  }
  uint32_t hfiProfile() const { return profile == 2 ? 2u : 0u; } // V4L2_MPEG_VIDEO_VP9_PROFILE_{0,2}
  // V4L2_MPEG_VIDEO_VP9_LEVEL_* (1.0..6.0 -> 0..11).
  uint32_t hfiLevel() const {
    switch (level) {
    case 0:  return 11u; // Unspecified in vpcC: declare VPU max 6.0 so FW constrains by bitstream.
    case 10: return 0u;
    case 11: return 1u;
    case 20: return 2u;
    case 21: return 3u;
    case 30: return 4u;
    case 31: return 5u;
    case 40: return 6u;
    case 41: return 7u;
    case 50: return 8u;
    case 51: return 9u;
    case 52: return 10u;
    case 60: return 11u;
    default: return UINT32_MAX;
    }
  }
};

// ISO BMFF / WebM VP9 Codec Configuration Box ('vpcC') payload (version 1 FullBox).
// Layout: version(1)=1, flags(3)=0, profile(1), level(1),
//   (bitDepth<<4)|(chromaSubsampling<<1)|videoFullRangeFlag (1),
//   colourPrimaries(1), transferCharacteristics(1), matrixCoefficients(1),
//   codecInitializationDataSize(2, must be 0).
inline bool config(const uint8_t *p, uint32_t n, uint32_t width, uint32_t height, Config &c) {
  memset(static_cast<void *>(&c), 0, sizeof(c));
  c.color = 0x14000003u;
  if (!p || n < 12 || n > MaxConfigBytes || !caps::dimensionsSupported(*caps::findById(caps::CodecId::Vp9), width, height)) return false;
  if (p[0] != 1) return false; // only vpcC v1
  const uint32_t profile = p[4];
  const uint32_t level = p[5];
  const uint32_t bitDepth = p[6] >> 4;
  const uint32_t chroma = (p[6] >> 1) & 0x7u;
  const uint32_t fullRange = p[6] & 1u;
  const uint32_t initSize = (uint32_t(p[10]) << 8) | p[11];
  if ((profile != 0 && profile != 2) || (profile == 0 && bitDepth != 8) || (profile == 2 && bitDepth != 10))
    return false;
  if (chroma > 1 || initSize != 0 || n != 12) return false;
  c.width = width;
  c.height = height;
  c.codedWidth = caps::codedAlignUp(width, 16u);
  c.codedHeight = caps::codedAlignUp(height, 16u);
  c.profile = profile;
  c.level = level;
  c.bitDepth = bitDepth;
  c.maxDpb = 11;
  const uint32_t primaries = p[7], transfer = p[8], matrix = p[9];
  // HFI_PROP_SIGNAL_COLOR_INFO: [24]=descPresent, [25]=fullRange, [28:26]=videoFormat(5), [29]=sigPresent.
  c.color = matrix | (transfer << 8) | (primaries << 16) | (1u << 24) |
            (fullRange ? (1u << 25) : 0u) | (5u << 26) | (1u << 29);
  memcpy(c.raw, p, n);
  c.rawBytes = n;
  return c.hfiLevel() != UINT32_MAX;
}

struct Picture {
  bool keyframe = false;
  bool showFrame = false;
  bool showExisting = false;
};

// Parse the minimal VP9 uncompressed header bits needed to identify keyframe and show_frame.
inline bool parseFrameHeader(const uint8_t *p, uint32_t n, Picture &out) {
  out = Picture{};
  if (!p || !n) return false;
  uint32_t bitPos = 0;
  auto bit = [&]() -> int {
    const uint32_t byteIdx = bitPos >> 3;
    if (byteIdx >= n) return -1;
    const int v = (p[byteIdx] >> (7u - (bitPos & 7u))) & 1u;
    ++bitPos;
    return v;
  };
  auto bits = [&](unsigned k) -> int32_t {
    uint32_t v = 0;
    for (unsigned i = 0; i < k; ++i) {
      const int b = bit();
      if (b < 0) return -1;
      v = (v << 1) | uint32_t(b);
    }
    return int32_t(v);
  };
  if (bits(2) != 2) return false; // frame_marker == 2
  const int pLow = bit(), pHigh = bit();
  if (pLow < 0 || pHigh < 0) return false;
  const uint32_t profile = uint32_t(pLow | (pHigh << 1));
  if (profile == 3 && bit() < 0) return false;
  const int showExisting = bit();
  if (showExisting < 0) return false;
  if (showExisting) {
    out.showExisting = true;
    out.showFrame = true;
    return bits(3) >= 0; // frame_to_show_map_idx (1 byte total for Profile 0/2 per VP9 6.2)
  }
  if (n < 2) return false;
  const int frameType = bit(), showFrame = bit(), errResilient = bit();
  if (frameType < 0 || showFrame < 0 || errResilient < 0) return false;
  out.keyframe = (frameType == 0);
  out.showFrame = (showFrame != 0);
  if (out.keyframe) {
    if (bits(24) != 0x498342) return false; // VP9 keyframe sync code
  }
  (void)profile;
  return true;
}

// Whole AUs (including Annex B superframes) pass straight through to firmware
// matching Linux V4L2_PIX_FMT_VP9; validate leading or all superframe constituent headers
// so showFrame distinguishes standalone invisible alt-ref frames from superframes.
inline bool accessUnit(const uint8_t *p, uint32_t n, const Config &c, Picture *picture = nullptr) {
  if (!p || !n || n > MaxAu || !c.valid()) return false;
  Picture pic;
  const uint8_t marker = p[n - 1];
  if ((marker & 0xe0u) == 0xc0u) {
    const uint32_t bytesPerSize = ((marker >> 3) & 3u) + 1u;
    const uint32_t count = (marker & 7u) + 1u;
    const uint32_t indexSize = 2u + count * bytesPerSize;
    if (n > indexSize && p[n - indexSize] == marker) {
      const uint8_t *idx = p + (n - indexSize + 1u);
      uint32_t sizes[8] = {};
      uint64_t sum = 0;
      for (uint32_t i = 0; i < count; ++i) {
        uint32_t sz = 0;
        for (uint32_t b = 0; b < bytesPerSize; ++b) sz |= uint32_t(idx[i * bytesPerSize + b]) << (8u * b);
        sizes[i] = sz;
        sum += sz;
      }
      if (sum == uint64_t(n - indexSize)) {
        uint32_t off = 0;
        for (uint32_t i = 0; i < count; ++i) {
          Picture sub;
          if (!sizes[i] || !parseFrameHeader(p + off, sizes[i], sub)) return false;
          pic.keyframe = pic.keyframe || sub.keyframe;
          pic.showFrame = pic.showFrame || sub.showFrame;
          pic.showExisting = pic.showExisting || sub.showExisting;
          off += sizes[i];
        }
        if (picture) *picture = pic;
        return true;
      }
    }
  }
  if (!parseFrameHeader(p, n, pic)) return false;
  if (picture) *picture = pic;
  return true;
}

inline bool normalized(const uint8_t *p, uint32_t n, const Config &c, Picture *picture = nullptr) {
  return accessUnit(p, n, c, picture);
}

} }
