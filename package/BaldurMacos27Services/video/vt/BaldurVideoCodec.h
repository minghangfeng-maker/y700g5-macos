// SPDX-License-Identifier: BSD-2-Clause-Patent
// Unified codec-aware admission and normalization across BALDUR (SM8850P) Iris VPU 4.0
// codecs (avc1, hvc1, vp09, av01) backed by BaldurVideoCaps.h.
#pragma once
#include "../BaldurVideoCaps.h"
#include "BaldurVideoAVC.h"
#include "BaldurVideoHEVC.h"
#include "BaldurVideoVP9.h"
#include "BaldurVideoAV1.h"

namespace baldurvideo { namespace codec {

using caps::CodecId;
using caps::CodecCaps;

struct Config {
  avc::Config avc;
  hevc::Config hevc;
  vp9::Config vp9;
  av1::Config av1;
  avc::Sps s;
  CodecId kind = CodecId::Avc;
  uint32_t depth = 8;

  CodecId codec() const { return kind; }
  bool isAvc() const { return kind == CodecId::Avc; }
  bool isHevc() const { return kind == CodecId::Hevc; }
  bool isVp9() const { return kind == CodecId::Vp9; }
  bool isAv1() const { return kind == CodecId::Av1; }

  bool valid() const {
    switch (kind) {
    case CodecId::Avc:  return avc.valid();
    case CodecId::Hevc: return hevc.valid();
    case CodecId::Vp9:  return vp9.valid();
    case CodecId::Av1:  return av1.valid();
    default:            return false;
    }
  }
  bool same(const Config &c) const {
    if (kind != c.kind) return false;
    switch (kind) {
    case CodecId::Avc:  return avc.same(c.avc);
    case CodecId::Hevc: return hevc.same(c.hevc);
    case CodecId::Vp9:  return vp9.same(c.vp9);
    case CodecId::Av1:  return av1.same(c.av1);
    default:            return false;
    }
  }
  // Session reuse (dcan) also requires identical output color range/pixel format
  // when container colr nclx overrides an unspecified bitstream color range.
  bool sameFormat(const Config &c) const {
    return same(c) && pixelFormat() == c.pixelFormat() && s.color == c.s.color;
  }
  uint32_t parameterBytes() const {
    switch (kind) {
    case CodecId::Avc:  return avc.parameterBytes();
    case CodecId::Hevc: return hevc.parameterBytes();
    case CodecId::Vp9:  return 0u;
    case CodecId::Av1:  return av1.parameterBytes();
    default:            return 0u;
    }
  }
  uint32_t hfiProfile() const {
    switch (kind) {
    case CodecId::Avc:  return avc.hfiProfile();
    case CodecId::Hevc: return hevc.hfiProfile();
    case CodecId::Vp9:  return vp9.hfiProfile();
    case CodecId::Av1:  return av1.hfiProfile();
    default:            return 0u;
    }
  }
  uint32_t hfiLevel() const {
    switch (kind) {
    case CodecId::Avc:  return avc.hfiLevel();
    case CodecId::Hevc: return hevc.hfiLevel();
    case CodecId::Vp9:  return vp9.hfiLevel();
    case CodecId::Av1:  return av1.hfiLevel();
    default:            return 0u;
    }
  }
  uint32_t hfiTier() const {
    switch (kind) {
    case CodecId::Hevc: return hevc.hfiTier();
    case CodecId::Av1:  return av1.hfiTier();
    default:            return 0u;
    }
  }
  uint32_t hfiCodec() const {
    const CodecCaps *c = caps::findById(kind);
    return c ? c->hfiCodec : 0u;
  }
  uint32_t codecAlign() const {
    const CodecCaps *c = caps::findById(kind);
    return c ? c->codecAlign : 16u;
  }
  uint32_t format() const {
    const CodecCaps *c = caps::findById(kind);
    return c ? c->fourcc : 0u;
  }
  bool fullRange() const { return (s.color & (1u << 25)) != 0; }
  uint32_t pixelFormat() const {
    return depth == 10 ? (fullRange() ? 0x78663230u : 0x78343230u)
                       : (fullRange() ? 0x34323066u : 0x34323076u); // xf20 / x420 / 420f / 420v
  }
  uint32_t dpbFrames() const {
    if (kind == CodecId::Avc) return avc.dpbFrames;
    return s.maxDpb ? s.maxDpb : 1u;
  }
};

inline bool nativeAdmitted(const Config &c) {
  const CodecCaps *info = caps::findById(c.kind);
  return info && c.valid() &&
         caps::dimensionsSupported(*info, c.s.width, c.s.height) &&
         caps::codedDimensionsSupported(*info, c.s.codedWidth, c.s.codedHeight) &&
         caps::is10BitPixelFormatSupported(c.kind, c.depth) &&
         c.s.level <= info->maxLevel;
}

inline bool parseAvc(const uint8_t *p, uint32_t n, Config &c) {
  memset(static_cast<void *>(&c), 0, sizeof(c));
  c.kind = CodecId::Avc;
  c.depth = 8;
  if (!avc::config(p, n, c.avc)) return false;
  c.s = c.avc.s;
  return true;
}

inline bool parseHevc(const uint8_t *p, uint32_t n, Config &c) {
  memset(static_cast<void *>(&c), 0, sizeof(c));
  c.kind = CodecId::Hevc;
  c.depth = 8;
  if (!hevc::config(p, n, c.hevc)) return false;
  const hevc::Sps &s = c.hevc.s;
  c.depth = s.depth;
  c.s.id = s.id;
  c.s.width = s.width;
  c.s.height = s.height;
  c.s.codedWidth = s.codedWidth;
  c.s.codedHeight = s.codedHeight;
  c.s.left = s.left;
  c.s.top = s.top;
  c.s.right = s.right;
  c.s.bottom = s.bottom;
  c.s.profile = s.pt.profile;
  c.s.level = s.pt.level;
  c.s.color = s.color;
  c.s.maxReorder = c.hevc.maxReorder;
  c.s.maxDpb = c.hevc.maxDpb;
  c.s.refs = c.s.maxDpb ? c.s.maxDpb - 1u : 0u;
  c.s.pocType = 0;
  c.s.pocBits = s.pocBits;
  return true;
}

inline bool parseVp9(const uint8_t *p, uint32_t n, uint32_t width, uint32_t height, Config &c) {
  memset(static_cast<void *>(&c), 0, sizeof(c));
  c.kind = CodecId::Vp9;
  c.depth = 8;
  if (!vp9::config(p, n, width, height, c.vp9)) return false;
  c.depth = c.vp9.bitDepth;
  c.s.width = c.vp9.width;
  c.s.height = c.vp9.height;
  c.s.codedWidth = c.vp9.codedWidth;
  c.s.codedHeight = c.vp9.codedHeight;
  c.s.profile = c.vp9.profile;
  c.s.level = c.vp9.level;
  c.s.color = c.vp9.color;
  c.s.maxDpb = c.vp9.maxDpb;
  c.s.refs = c.vp9.maxDpb;
  return true;
}

inline bool parseAv1(const uint8_t *p, uint32_t n, uint32_t width, uint32_t height, Config &c) {
  memset(static_cast<void *>(&c), 0, sizeof(c));
  c.kind = CodecId::Av1;
  c.depth = 8;
  if (!av1::config(p, n, width, height, c.av1)) return false;
  c.depth = c.av1.bitDepth;
  c.s.width = c.av1.width;
  c.s.height = c.av1.height;
  c.s.codedWidth = c.av1.codedWidth;
  c.s.codedHeight = c.av1.codedHeight;
  c.s.profile = c.av1.profile;
  c.s.level = c.av1.level;
  c.s.color = c.av1.color;
  c.s.maxDpb = c.av1.maxDpb;
  c.s.refs = c.av1.maxDpb;
  return true;
}

inline bool parseConfig(uint32_t fourcc, const uint8_t *p, uint32_t n, uint32_t width, uint32_t height, Config &c) {
  const CodecCaps *info = caps::findByFourcc(fourcc);
  if (!info) return false;
  switch (info->id) {
  case CodecId::Avc:  return parseAvc(p, n, c);
  case CodecId::Hevc: return parseHevc(p, n, c);
  case CodecId::Vp9:  return parseVp9(p, n, width, height, c);
  case CodecId::Av1:  return parseAv1(p, n, width, height, c);
  default:            return false;
  }
}

struct Picture { bool idr = false, reference = false, showFrame = true, hasPoc = false; uint32_t nalType = 0, temporalId = 0, pocLsb = 0, pocBits = 0; };

inline bool accessUnit(const uint8_t *p, uint32_t n, const Config &c, Picture *picture = nullptr) {
  Picture out;
  switch (c.kind) {
  case CodecId::Hevc: {
    hevc::Picture v;
    if (!hevc::accessUnit(p, n, c.hevc, &v)) return false;
    out.idr = v.idr; out.reference = v.reference; out.hasPoc = v.hasPoc;
    out.nalType = v.nalType; out.temporalId = v.temporalId; out.pocLsb = v.pocLsb; out.pocBits = v.pocBits;
    break;
  }
  case CodecId::Avc: {
    avc::Picture v;
    if (!avc::accessUnit(p, n, c.avc, &v)) return false;
    out.idr = v.idr; out.reference = v.reference; out.nalType = v.idr ? 5 : 1;
    break;
  }
  case CodecId::Vp9: {
    vp9::Picture v;
    if (!vp9::accessUnit(p, n, c.vp9, &v)) return false;
    out.idr = v.keyframe; out.reference = true; out.showFrame = v.showFrame;
    break;
  }
  case CodecId::Av1: {
    av1::ObuWalk w;
    if (!av1::accessUnit(p, n, c.av1, &w)) return false;
    out.idr = w.hasKeyframe; out.reference = true; out.showFrame = !w.hasFrame || w.showFrame;
    break;
  }
  default:
    return false;
  }
  if (picture) *picture = out;
  return true;
}

inline bool normalized(const uint8_t *p, uint32_t n, const Config &c, Picture *picture = nullptr) {
  Picture out;
  switch (c.kind) {
  case CodecId::Hevc: {
    hevc::Picture v;
    if (!hevc::normalized(p, n, c.hevc, &v)) return false;
    out.idr = v.idr; out.reference = v.reference; out.hasPoc = v.hasPoc;
    out.nalType = v.nalType; out.temporalId = v.temporalId; out.pocLsb = v.pocLsb; out.pocBits = v.pocBits;
    break;
  }
  case CodecId::Avc: {
    avc::Picture v;
    if (!avc::normalized(p, n, c.avc, &v)) return false;
    out.idr = v.idr; out.reference = v.reference; out.nalType = v.idr ? 5 : 1;
    break;
  }
  case CodecId::Vp9: {
    vp9::Picture v;
    if (!vp9::normalized(p, n, c.vp9, &v)) return false;
    out.idr = v.keyframe; out.reference = true; out.showFrame = v.showFrame;
    break;
  }
  case CodecId::Av1: {
    av1::ObuWalk w;
    if (!av1::normalized(p, n, c.av1, &w)) return false;
    out.idr = w.hasKeyframe; out.reference = true; out.showFrame = !w.hasFrame || w.showFrame;
    break;
  }
  default:
    return false;
  }
  if (picture) *picture = out;
  return true;
}

inline uint32_t normalize(const uint8_t *p, uint32_t n, uint8_t *out, uint32_t cap, const Config &c, bool prepend) {
  switch (c.kind) {
  case CodecId::Hevc: return hevc::normalize(p, n, out, cap, c.hevc, prepend);
  case CodecId::Avc:  return avc::normalize(p, n, out, cap, c.avc, prepend);
  case CodecId::Vp9: {
    if (!out || !vp9::normalized(p, n, c.vp9) || n > cap) return 0;
    memcpy(out, p, n);
    return n;
  }
  case CodecId::Av1:  return av1::normalize(p, n, out, cap, c.av1, prepend);
  default:            return 0;
  }
}

} }
