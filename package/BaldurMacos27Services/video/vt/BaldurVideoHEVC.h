// SPDX-License-Identifier: BSD-2-Clause-Patent
// Independently implemented, bounded HEVC Main/Main10 hvc1 admission up to BALDUR (SM8850P)
// Iris VPU 4.0 limits. Parameter sets are immutable for a session. Initial IRAP (IDR/CRA/BLA)
// and leading picture classification follow H.265 POC derivation and hevcra::State.
#pragma once
#include <stdint.h>
#include <string.h>
#include "../BaldurVideoCaps.h"

namespace baldurvideo { namespace hevc {
// MaxParameterSets bounds the host's one copy of a record's sets, which the firmware takes in the first input: room for
// the largest set of each kind (MaxParameter) and many of the tens of bytes real sets take.
constexpr uint32_t MaxAu = 8u << 20, MaxParameter = 1024, MaxParameterSets = 4096, MaxDpb = 16;
struct Bits {
  const uint8_t *p; uint32_t n, byte = 0, bit = 0, zeros = 0; bool good = true;
  uint32_t read(unsigned count) {
    if (!good || count > 32) { good = false; return 0; }
    uint32_t value = 0;
    for (unsigned i = 0; i < count; ++i) {
      if (!bit && byte < n && zeros >= 2 && p[byte] == 3) { ++byte; zeros = 0; }
      if (byte >= n) { good = false; return 0; }
      value = (value << 1) | ((p[byte] >> (7 - bit)) & 1);
      if (++bit == 8) { zeros = p[byte] ? 0 : zeros + 1; ++byte; bit = 0; }
    }
    return value;
  }
  uint32_t ue(uint32_t maximum = 0xfffffffeu) {
    unsigned count = 0;
    while (good && !read(1)) if (++count > 31) { good = false; return 0; }
    if (!good) return 0;
    const uint32_t value = ((1u << count) - 1) + read(count);
    if (value > maximum) { good = false; return 0; }
    return value;
  }
  int32_t se(int32_t low = INT32_MIN + 1, int32_t high = INT32_MAX) {
    const uint32_t code = ue();
    const int32_t value = (code & 1) ? int32_t((code + 1) / 2) : -int32_t(code / 2);
    if (value < low || value > high) good = false;
    return value;
  }
  bool align() {
    if (!good || read(1) != 1) return false;
    while (bit) if (read(1)) return false;
    return good;
  }
  bool end() { return align() && byte == n; }
};
struct Nal { uint32_t type = 0, temporalId = 0; };
inline bool header(const uint8_t *p, uint32_t n, Nal &v) {
  if (!p || n < 2 || (p[0] & 0x81) || (p[1] & 0xf8) || !(p[1] & 7)) return false;
  v.type = (p[0] >> 1) & 63; v.temporalId = (p[1] & 7) - 1;
  if (v.type <= 34 && n < 3) return false;
  // Temporal layer bounds for parameter/delimiter NALUs.
  if (v.type >= 32 && v.type <= 37)
    if (v.temporalId) return false;
  return true;
}
inline bool ebsp(const uint8_t *p, uint32_t n) {
  Nal v; if (!header(p, n, v)) return false;
  unsigned zeros = 0;
  for (uint32_t i = 2; i < n; ++i) {
    if (zeros >= 2) {
      if (p[i] < 3) return false;
      if (p[i] == 3) {
        if (i + 1 == n || p[i + 1] > 3) return false;
        zeros = 0; continue;
      }
    }
    zeros = p[i] ? 0 : zeros + 1;
  }
  return true;
}
struct Ptl {
  uint32_t profile = 0, tier = 0, level = 0, compatibility = 0;
  uint64_t constraints = 0;
  bool same(const Ptl &p) const { return profile == p.profile && tier == p.tier && level == p.level &&
    compatibility == p.compatibility && constraints == p.constraints; }
};
inline uint32_t level(uint32_t value) {
  switch (value) {
    case 30: return 0; case 60: return 1; case 63: return 2; case 90: return 3; case 93: return 4;
    case 120: return 5; case 123: return 6; case 150: return 7; case 153: return 8; case 156: return 9;
    case 180: return 10; case 183: return 11; case 186: return 12; default: return UINT32_MAX;
  }
}
inline bool profile(Bits &b, Ptl &p) {
  const uint32_t space = b.read(2); p.tier = b.read(1); p.profile = b.read(5);
  p.compatibility = b.read(32); p.constraints = uint64_t(b.read(16)) << 32; p.constraints |= b.read(32);
  // No interlaced source or profile extension. Per H.265 7.3.3, the one-picture
  // constraint flag (bit 36) is defined for Main10 or Main10-compatible streams;
  // the final inbld flag (bit 0) is defined for all three profiles.
  const uint64_t reserved = (p.profile == 2 || (p.compatibility & (1u << 29))) ? 0x0feffffffffeull : 0x0ffffffffffeull;
  return b.good && !space && (p.profile == 1 || p.profile == 2 || p.profile == 3) && !(p.constraints & reserved) &&
    !(p.constraints & (1ull << 46));
}
inline bool ptl(Bits &b, uint32_t subLayers, Ptl &p) {
  if (subLayers < 1 || subLayers > 7 || !profile(b, p)) return false;
  p.level = b.read(8);
  if (level(p.level) == UINT32_MAX || (p.tier && p.level < 120)) return false;
  bool profiles[7] = {}, levels[7] = {};
  for (uint32_t i = 0; i + 1 < subLayers; ++i) { profiles[i] = b.read(1); levels[i] = b.read(1); }
  if (subLayers > 1) for (uint32_t i = subLayers - 1; i < 8; ++i) if (b.read(2)) return false;
  for (uint32_t i = 0; i + 1 < subLayers; ++i) {
    Ptl sub;
    if (profiles[i] && (!profile(b, sub) || sub.profile != p.profile || sub.tier > p.tier)) return false;
    if (levels[i]) { const uint32_t l = b.read(8); if (level(l) == UINT32_MAX || l > p.level) return false; }
  }
  return b.good;
}
inline bool ordering(Bits &b, uint32_t layers, uint32_t &dpb, uint32_t &reorder) {
  const bool all = b.read(1); uint32_t previousDpb = 0, previousReorder = 0;
  for (uint32_t i = all ? 0 : layers - 1; i < layers; ++i) {
    dpb = b.ue(MaxDpb - 1) + 1; reorder = b.ue(MaxDpb - 1); b.ue();
    if (!b.good || reorder >= dpb || dpb < previousDpb || reorder < previousReorder) return false;
    previousDpb = dpb; previousReorder = reorder;
  }
  return b.good;
}
inline bool subHrd(Bits &b, uint32_t count, bool subPic) {
  for (uint32_t i = 0; i <= count; ++i) {
    b.ue(); b.ue(); if (subPic) { b.ue(); b.ue(); } b.read(1);
  }
  return b.good;
}
inline bool hrd(Bits &b, uint32_t layers) {
  const bool nal = b.read(1), vcl = b.read(1); bool subPic = false;
  if (nal || vcl) {
    subPic = b.read(1);
    if (subPic) { b.read(8); b.read(5); b.read(1); b.read(5); }
    b.read(4); b.read(4); if (subPic) b.read(4);
    b.read(5); b.read(5); b.read(5);
  }
  for (uint32_t i = 0; i < layers; ++i) {
    const bool fixedGeneral = b.read(1); const bool fixed = fixedGeneral || b.read(1);
    bool lowDelay = false;
    if (fixed) b.ue(); else lowDelay = b.read(1);
    const uint32_t count = lowDelay ? 0 : b.ue(31);
    if (!b.good || (nal && !subHrd(b, count, subPic)) || (vcl && !subHrd(b, count, subPic))) return false;
  }
  return b.good;
}
struct Vps {
  uint32_t id = 0, subLayers = 0, maxDpb = 0, maxReorder = 0; bool nested = false; Ptl pt;
};
inline bool vps(const uint8_t *p, uint32_t n, Vps &v) {
  Nal h; if (n > MaxParameter || !ebsp(p, n) || !header(p, n, h) || h.type != 32) return false;
  Bits b{p + 2, n - 2}; v = Vps{}; v.id = b.read(4);
  if (b.read(2) != 3 || b.read(6)) return false; // one internal, available base layer
  v.subLayers = b.read(3) + 1; v.nested = b.read(1);
  if ((!v.nested && v.subLayers == 1) || b.read(16) != 0xffff || !ptl(b, v.subLayers, v.pt) ||
      !ordering(b, v.subLayers, v.maxDpb, v.maxReorder) || b.read(6) || b.ue() != 0) return false;
  if (b.read(1)) {
    if (!b.read(32) || !b.read(32)) return false;
    if (b.read(1)) b.ue();
    const uint32_t count = b.ue(1);
    if (!b.good) return false;
    for (uint32_t i = 0; i < count; ++i) if (b.ue() != 0 || !hrd(b, v.subLayers)) return false;
  }
  return !b.read(1) && b.end(); // multilayer extensions are not this contract
}
inline bool scaling(Bits &b) {
  for (unsigned size = 0; size < 4; ++size) for (unsigned matrix = 0; matrix < 6; matrix += size == 3 ? 3 : 1) {
    if (!b.read(1)) { if (b.ue() > matrix) return false; }
    else {
      if (size > 1) b.se(-7, 247);
      for (unsigned i = 0; i < (size ? 64u : 16u); ++i) b.se(-128, 127);
    }
    if (!b.good) return false;
  }
  return true;
}
struct Rps { int16_t delta[16] = {}; uint16_t used = 0; uint8_t count = 0, usedCount = 0; };
inline bool addRps(Rps &r, int32_t delta, bool used, uint32_t maximum) {
  if (!delta) return true;
  if (delta < -32767 || delta > 32767 || r.count >= maximum || r.count >= 16) return false;
  uint32_t at = 0;
  // Negative POCs nearest first, followed by positive POCs nearest first.
  while (at < r.count && ((r.delta[at] < 0 && delta > 0) ||
      ((r.delta[at] < 0) == (delta < 0) && (delta < 0 ? r.delta[at] > delta : r.delta[at] < delta)))) ++at;
  if (at < r.count && r.delta[at] == delta) return false;
  for (uint32_t j = r.count; j > at; --j) r.delta[j] = r.delta[j - 1];
  const uint16_t low = uint16_t((1u << at) - 1);
  r.used = uint16_t((r.used & low) | ((r.used & ~low) << 1) | (uint32_t(used) << at));
  r.delta[at] = int16_t(delta); ++r.count; if (used) ++r.usedCount;
  return true;
}
inline bool shortRps(Bits &b, uint32_t index, uint32_t stored, const Rps *sets, uint32_t maximum, Rps &r) {
  r = Rps{};
  if (index && b.read(1)) {
    const uint32_t back = index == stored ? b.ue(index - 1) + 1 : 1;
    if (!b.good || back > index) return false;
    const Rps &ref = sets[index - back];
    const bool negative = b.read(1); const int32_t distance = int32_t(b.ue(32766) + 1);
    const int32_t shift = negative ? -distance : distance;
    for (uint32_t j = 0; j <= ref.count; ++j) {
      const bool used = b.read(1); const bool keep = used || b.read(1);
      if (keep && !addRps(r, (j == ref.count ? 0 : ref.delta[j]) + shift, used, maximum)) return false;
    }
  } else {
    const uint32_t negative = b.ue(maximum), positive = b.ue(maximum);
    if (!b.good || negative + positive > maximum) return false;
    int32_t delta = 0;
    for (uint32_t j = 0; j < negative; ++j) { delta -= int32_t(b.ue(32766) + 1); const bool used = b.read(1); if (!addRps(r, delta, used, maximum)) return false; }
    delta = 0;
    for (uint32_t j = 0; j < positive; ++j) { delta += int32_t(b.ue(32766) + 1); const bool used = b.read(1); if (!addRps(r, delta, used, maximum)) return false; }
  }
  return b.good;
}
// What a PPS and a slice header read of their SPS.
struct SpsRef {
  uint32_t id = 0, depth = 0, pocBits = 0, codedWidth = 0, codedHeight = 0, minCbLog2 = 0, ctbLog2 = 0;
  uint32_t ctbWidth() const { return (codedWidth + (1u << ctbLog2) - 1) >> ctbLog2; }
  uint32_t ctbHeight() const { return (codedHeight + (1u << ctbLog2) - 1) >> ctbLog2; }
  uint32_t ctbs() const { return ctbWidth() * ctbHeight(); }
};
struct Sps : SpsRef {
  uint32_t vpsId = 0, subLayers = 0, maxDpb = 0, maxReorder = 0;
  uint32_t width = 0, height = 0, left = 0, top = 0, right = 0, bottom = 0;
  uint32_t color = 0x14000003, numRps = 0, numLongTerm = 0;
  uint32_t longTermPoc[16] = {}; uint16_t longTermUsed = 0;
  bool nested = false, sao = false, longTerm = false, temporalMvp = false; Ptl pt; Rps rps[64];
};
inline bool vui(Bits &b, Sps &s) {
  if (b.read(1)) { const uint32_t aspect = b.read(8); if (aspect == 255) { if (!b.read(16) || !b.read(16)) return false; } else if (aspect > 16) return false; }
  if (b.read(1)) b.read(1);
  if (b.read(1)) {
    const uint32_t format = b.read(3); if (format > 5) return false;
    const bool fullRange = b.read(1) != 0;
    const bool description = b.read(1); uint32_t primaries = 0, transfer = 0, matrix = 3;
    if (description) { primaries = b.read(8); transfer = b.read(8); matrix = b.read(8); }
    s.color = matrix | (transfer << 8) | (primaries << 16) | (uint32_t(description) << 24) |
              (uint32_t(fullRange) << 25) | (format << 26) | (1u << 29);
  }
  if (b.read(1)) { b.ue(5); b.ue(5); }
  b.read(1); if (b.read(1)) return false; // no field sequence
  b.read(1);
  if (b.read(1)) { // the default display window: presentation metadata a decoder need not apply (H.265 E.3.1)
    const uint32_t l = b.ue(caps::kMaxWidth), r = b.ue(caps::kMaxWidth), t = b.ue(caps::kMaxHeight), d = b.ue(caps::kMaxHeight);
    if (!b.good || (l + r) * 2 >= s.width || (t + d) * 2 >= s.height) return false;
  }
  if (b.read(1)) {
    if (!b.read(32) || !b.read(32)) return false;
    if (b.read(1)) b.ue();
    if (b.read(1) && !hrd(b, s.subLayers)) return false;
  }
  if (b.read(1)) { b.read(1); b.read(1); b.read(1); b.ue(4095); b.ue(16); b.ue(16); b.ue(15); b.ue(15); }
  return b.good;
}
inline bool sps(const uint8_t *p, uint32_t n, const Vps &v, Sps &s) {
  Nal h; if (n > MaxParameter || !ebsp(p, n) || !header(p, n, h) || h.type != 33) return false;
  Bits b{p + 2, n - 2}; memset(static_cast<void *>(&s), 0, sizeof(s)); s.color = 0x14000003;
  s.vpsId = b.read(4); s.subLayers = b.read(3) + 1; s.nested = b.read(1);
  if (s.vpsId != v.id || s.subLayers != v.subLayers || s.nested != v.nested || !ptl(b, s.subLayers, s.pt) || !s.pt.same(v.pt)) return false;
  s.id = b.ue(15); if (b.ue() != 1) return false; // 4:2:0, no separate color plane
  s.codedWidth = b.ue(caps::kMaxWidth); s.codedHeight = b.ue(caps::kMaxHeight);
  if (!b.good || !caps::codedDimensionsSupported(s.codedWidth, s.codedHeight)) return false;
  if (b.read(1)) { s.left = b.ue(caps::kMaxWidth) * 2; s.right = b.ue(caps::kMaxWidth) * 2; s.top = b.ue(caps::kMaxHeight) * 2; s.bottom = b.ue(caps::kMaxHeight) * 2; }
  if (!b.good || s.left + s.right >= s.codedWidth || s.top + s.bottom >= s.codedHeight) return false;
  s.width = s.codedWidth - s.left - s.right; s.height = s.codedHeight - s.top - s.bottom;
  if (!caps::dimensionsSupported(s.width, s.height)) return false;
  s.depth = b.ue(2) + 8; if ((s.depth != 8 && s.depth != 10) || b.ue() + 8 != s.depth || (s.pt.profile != 2 && s.depth != 8)) return false;
  s.pocBits = b.ue(12) + 4;
  if (!ordering(b, s.subLayers, s.maxDpb, s.maxReorder) || s.maxDpb > v.maxDpb || s.maxReorder > v.maxReorder) return false;
  s.minCbLog2 = b.ue(3) + 3; s.ctbLog2 = s.minCbLog2 + b.ue(3);
  const uint32_t minTransform = b.ue(3) + 2, maxTransform = minTransform + b.ue(3);
  if (!b.good || s.ctbLog2 > 6 || minTransform >= s.minCbLog2 || maxTransform > 5 || maxTransform > s.ctbLog2 ||
      (s.codedWidth & ((1u << s.minCbLog2) - 1)) || (s.codedHeight & ((1u << s.minCbLog2) - 1))) return false;
  b.ue(s.ctbLog2 - minTransform); b.ue(s.ctbLog2 - minTransform);
  if (b.read(1) && b.read(1) && !scaling(b)) return false;
  b.read(1); s.sao = b.read(1);
  if (b.read(1)) {
    if (b.read(4) + 1 > s.depth || b.read(4) + 1 > s.depth) return false;
    const uint32_t minPcm = b.ue(2) + 3, maxPcm = minPcm + b.ue(2);
    if (minPcm < s.minCbLog2 || maxPcm > s.ctbLog2 || maxPcm > 5) return false;
    b.read(1);
  }
  s.numRps = b.ue(64); if (!b.good) return false;
  for (uint32_t i = 0; i < s.numRps; ++i) if (!shortRps(b, i, s.numRps, s.rps, s.maxDpb - 1, s.rps[i])) return false;
  s.longTerm = b.read(1);
  if (s.longTerm) {
    s.numLongTerm = b.ue(s.maxDpb - 1); if (!b.good) return false;
    for (uint32_t i = 0; i < s.numLongTerm; ++i) { s.longTermPoc[i] = b.read(s.pocBits); if (b.read(1)) s.longTermUsed |= uint16_t(1u << i); }
  }
  s.temporalMvp = b.read(1); b.read(1);
  if (b.read(1) && !vui(b, s)) return false;
  if (b.read(1) && b.read(8)) return false; // no range, multilayer, 3D, SCC extensions
  return b.end();
}
struct Pps {
  uint32_t id = 0, spsId = 0, extraBits = 0, refsL0 = 0, refsL1 = 0, tileColumns = 1, tileRows = 1;
  int32_t qp = 0, cbQp = 0, crQp = 0;
  bool dependent = false, outputFlag = false, cabac = false, chromaQp = false, weighted = false, weightedBi = false;
  bool tiles = false, wpp = false, loopAcross = false, deblockOverride = false, deblockDisabled = false;
  bool listsMod = false, headerExtension = false;
};
inline bool pps(const uint8_t *p, uint32_t n, const SpsRef &s, Pps &v) {
  Nal h; if (n > MaxParameter || !ebsp(p, n) || !header(p, n, h) || h.type != 34) return false;
  Bits b{p + 2, n - 2}; v = Pps{}; v.id = b.ue(63); v.spsId = b.ue(15);
  if (v.spsId != s.id) return false;
  v.dependent = b.read(1); v.outputFlag = b.read(1); v.extraBits = b.read(3); b.read(1); v.cabac = b.read(1);
  v.refsL0 = b.ue(14) + 1; v.refsL1 = b.ue(14) + 1; v.qp = b.se(-26 - 6 * int32_t(s.depth - 8), 25);
  b.read(1); b.read(1); if (b.read(1)) b.ue(s.ctbLog2 - s.minCbLog2);
  v.cbQp = b.se(-12, 12); v.crQp = b.se(-12, 12); v.chromaQp = b.read(1);
  v.weighted = b.read(1); v.weightedBi = b.read(1); b.read(1); v.tiles = b.read(1); v.wpp = b.read(1);
  if (v.tiles) {
    v.tileColumns = b.ue(19) + 1; v.tileRows = b.ue(21) + 1;
    if (!b.good || v.tileColumns > s.ctbWidth() || v.tileRows > s.ctbHeight()) return false;
    if (!b.read(1)) {
      uint32_t width = 0, height = 0;
      for (uint32_t i = 1; i < v.tileColumns; ++i) width += b.ue(s.ctbWidth() - 1) + 1;
      for (uint32_t i = 1; i < v.tileRows; ++i) height += b.ue(s.ctbHeight() - 1) + 1;
      if (width >= s.ctbWidth() || height >= s.ctbHeight()) return false;
    }
    b.read(1);
  }
  v.loopAcross = b.read(1);
  if (b.read(1)) { v.deblockOverride = b.read(1); v.deblockDisabled = b.read(1); if (!v.deblockDisabled) { b.se(-6, 6); b.se(-6, 6); } }
  if (b.read(1) && !scaling(b)) return false;
  v.listsMod = b.read(1); b.ue(s.ctbLog2 - 2); v.headerExtension = b.read(1);
  if (b.read(1) && b.read(8)) return false;
  return b.end();
}
// What a slice header needs to reach slice_pic_order_cnt_lsb, by slice_pic_parameter_set_id.
struct SliceSyntax { uint8_t pocBits = 0, extraBits = 0; bool outputFlag = false, present = false; };
struct Config {
  uint8_t sets[MaxParameterSets] = {}; // every VPS, SPS, then PPS of the record, each behind a start code
  uint32_t setBytes = 0, maxDpb = 0, maxReorder = 0;
  Vps v; Sps s; Pps p; // the first SPS, its VPS and the first PPS: the session's format
  SliceSyntax slices[64];
  bool valid() const { return setBytes != 0; }
  bool same(const Config &c) const { return valid() && c.valid() && setBytes == c.setBytes && !memcmp(sets, c.sets, setBytes); }
  uint32_t parameterBytes() const { return setBytes; }
  uint32_t hfiProfile() const { return s.pt.profile == 2 ? 2u : s.pt.profile == 3 ? 1u : 0u; }
  uint32_t hfiLevel() const { return level(s.pt.level); }
  uint32_t hfiTier() const { return s.pt.tier; }
};
inline bool keep(Config &c, uint32_t &used, const uint8_t *p, uint32_t n) {
  if (n > MaxParameterSets - used || MaxParameterSets - used - n < 4) return false;
  uint8_t *at = c.sets + used;
  at[0] = at[1] = at[2] = 0; at[3] = 1; memcpy(at + 4, p, n); used += 4 + n;
  return true;
}
inline uint32_t be16(const uint8_t *p) { return uint32_t(p[0]) * 256 + p[1]; }
inline bool findVps(const uint8_t *p, uint32_t at, uint32_t count, uint32_t id, Vps &v) {
  for (uint32_t i = 0; i < count; at += 2 + be16(p + at), ++i)
    if (vps(p + at + 2, be16(p + at), v) && v.id == id) return true;
  return false;
}
// ISO/IEC 14496-15 8.3.3.1: every VPS, SPS and PPS goes to the firmware, which activates them by id per slice
// (H.265 7.4.2.4.2). The SPSs must share one picture geometry and depth: the session follows a single format.
inline bool config(const uint8_t *p, uint32_t n, Config &c) {
  // Clear the output in place: an aggregate assignment materializes another
  // complete parameter/RPS store on the 16 KiB kernel stack with some compilers.
  memset(static_cast<void *>(&c), 0, sizeof(c)); c.s.color = 0x14000003;
  if (!p || n < 23 || p[0] != 1 || (p[13] & 0xf0) != 0xf0 ||
      (p[15] & 0xfc) != 0xfc || (p[16] & 0xfc) != 0xfc || (p[17] & 0xf8) != 0xf8 ||
      (p[18] & 0xf8) != 0xf8 || (p[21] & 3) != 3 || p[22] < 3) return false;
  uint32_t at = 23, first[3] = {}, count[3] = {};
  for (uint32_t i = 0; i < p[22]; ++i) {
    if (n - at < 3 || (p[at] & 0x40)) return false;
    const uint32_t type = p[at] & 63, nals = be16(p + at + 1); at += 3;
    const bool set = type >= 32 && type <= 34;
    if (!nals || (set && count[type - 32])) return false;
    if (set) { first[type - 32] = at; count[type - 32] = nals; }
    for (uint32_t j = 0; j < nals; ++j) {
      if (n - at < 2) return false;
      const uint32_t bytes = be16(p + at); at += 2;
      if (!bytes || bytes > n - at || (set && (bytes < 3 || bytes > MaxParameter))) return false;
      at += bytes;
    }
  }
  if (at != n || !count[0] || !count[1] || !count[2] || count[0] > 16 || count[1] > 16 || count[2] > 64) return false;
  uint32_t ids = 0, used = 0;
  at = first[0];
  for (uint32_t i = 0; i < count[0]; ++i) {
    const uint32_t bytes = be16(p + at);
    if (!vps(p + at + 2, bytes, c.v) || (ids >> c.v.id & 1) || !keep(c, used, p + at + 2, bytes)) return false;
    ids |= 1u << c.v.id; at += 2 + bytes;
  }
  uint32_t spsAt[16] = {};
  at = first[1];
  for (uint32_t i = 0; i < count[1]; ++i) {
    const uint32_t bytes = be16(p + at);
    if (!keep(c, used, p + at + 2, bytes)) return false;
    spsAt[i] = at; at += 2 + bytes;
  }
  // Parsed last to first so the first SPS, the session's format, stays in c.s.
  SpsRef refs[16]; uint32_t shape[7] = {}, tier = 0, maxLevel = 0, subLayers = 0;
  bool nested = true;
  ids = 0;
  for (uint32_t i = count[1]; i--;) {
    const uint8_t *nal = p + spsAt[i] + 2; const uint32_t bytes = be16(p + spsAt[i]);
    if (!findVps(p, first[0], count[0], nal[2] >> 4, c.v) || !sps(nal, bytes, c.v, c.s) || (ids >> c.s.id & 1)) return false;
    const uint32_t mine[7] = {c.s.codedWidth, c.s.codedHeight, c.s.left, c.s.top, c.s.right, c.s.bottom, c.s.depth};
    if (i + 1 < count[1] && memcmp(mine, shape, sizeof(shape))) return false;
    memcpy(shape, mine, sizeof(shape));
    ids |= 1u << c.s.id; refs[i] = c.s;
    if (c.s.maxDpb > c.maxDpb) c.maxDpb = c.s.maxDpb;
    if (c.s.maxReorder > c.maxReorder) c.maxReorder = c.s.maxReorder;
    if (c.s.pt.tier > tier) tier = c.s.pt.tier;
    if (c.s.pt.level > maxLevel) maxLevel = c.s.pt.level;
    if (c.s.subLayers > subLayers) subLayers = c.s.subLayers;
    nested = nested && c.s.nested;
  }
  at = first[2];
  for (uint32_t i = 0; i < count[2]; ++i) {
    const uint8_t *nal = p + at + 2; const uint32_t bytes = be16(p + at);
    Bits b{nal + 2, bytes - 2}; b.ue(63); const uint32_t spsId = b.ue(15);
    if (!b.good || !(ids >> spsId & 1)) return false;
    uint32_t j = 0;
    while (j + 1 < count[1] && refs[j].id != spsId) ++j;
    Pps v;
    if (!pps(nal, bytes, refs[j], v) || c.slices[v.id].present || !keep(c, used, nal, bytes)) return false;
    c.slices[v.id] = SliceSyntax{uint8_t(refs[j].pocBits), uint8_t(v.extraBits), v.outputFlag, true};
    if (!i) c.p = v;
    at += 2 + bytes;
  }
  const uint32_t hvSubLayers = (p[21] >> 3) & 7u;
  const bool hvNested = (p[21] & 4u) != 0;
  if ((p[1] >> 6) || ((p[1] >> 5) & 1u) < tier || p[12] < maxLevel || (p[16] & 3) != 1 || uint32_t((p[17] & 7) + 8) != c.s.depth ||
      uint32_t((p[18] & 7) + 8) != c.s.depth || hvSubLayers > subLayers || (hvNested && !nested)) return false;
  c.setBytes = used;
  return true;
}
struct Picture {
  bool idr = false, reference = false, hasPoc = false;
  uint32_t nalType = 0, temporalId = 0, pocLsb = 0, pocBits = 0;
};
// Check for an unescaped 4-byte Annex-B start code inside a length-prefixed NALU.
inline bool hasStartCode4(const uint8_t *p, uint32_t n) {
  for (uint32_t i = 0; i + 4 <= n; ++i)
    if (!p[i] && !p[i + 1] && !p[i + 2] && p[i + 3] == 1) return true;
  return false;
}
// Parse H.265 7.3.6.1 slice_segment_header() through slice_pic_order_cnt_lsb
// for the first VCL NALU of a picture, with the syntax of the PPS it names.
inline bool parseFirstSlicePoc(const uint8_t *nal, uint32_t length, uint32_t nalType, const Config &c, Picture &picture) {
  picture.hasPoc = false; picture.pocLsb = 0;
  if (!nal || length < 3) return false;
  Bits b{nal + 2, length - 2};
  if (b.read(1) != 1) return false; // first_slice_segment_in_pic_flag
  if (nalType >= 16 && nalType <= 23) (void)b.read(1); // no_output_of_prior_pics_flag
  const uint32_t id = b.ue(63); // slice_pic_parameter_set_id
  if (!b.good || !c.slices[id].present) return false;
  const SliceSyntax &syntax = c.slices[id];
  for (uint32_t i = 0; i < syntax.extraBits; ++i) (void)b.read(1);
  const uint32_t sliceType = b.ue(2);
  if (!b.good || sliceType > 2) return false;
  if (syntax.outputFlag) (void)b.read(1);
  if (nalType != 19 && nalType != 20) picture.pocLsb = b.read(syntax.pocBits);
  picture.pocBits = syntax.pocBits;
  picture.hasPoc = b.good;
  return b.good;
}
// Derive full PicOrderCntVal (H.265 8.3.1) from slice_pic_order_cnt_lsb without
// mutating Tid0 reference state until the picture's admission is committed.
struct PocTracker {
  bool initialized = false;
  int64_t prevMsb = 0;
  uint32_t prevLsb = 0;

  void reset() { initialized = false; prevMsb = 0; prevLsb = 0; }

  int32_t compute(uint32_t pocLsb, uint32_t pocBits, bool resetMsb, bool *okOut = nullptr) const {
    if (okOut) *okOut = true;
    if (resetMsb || !initialized) return int32_t(pocLsb);
    const int64_t maxLsb = int64_t(1u) << pocBits;
    const uint32_t half = 1u << (pocBits - 1);
    int64_t msb = prevMsb;
    if (pocLsb < prevLsb && (prevLsb - pocLsb) >= half) msb += maxLsb;
    else if (pocLsb > prevLsb && (pocLsb - prevLsb) > half) msb -= maxLsb;
    const int64_t full = msb + int64_t(pocLsb);
    if (full < INT32_MIN || full > INT32_MAX) {
      if (okOut) *okOut = false;
      return 0;
    }
    return int32_t(full);
  }

  void commit(uint32_t nalType, uint32_t temporalId, uint32_t pocLsb, int32_t poc) {
    const bool leading = nalType >= 6 && nalType <= 9;
    const bool slnr = nalType < 16 && (nalType & 1) == 0;
    if (temporalId == 0 && !leading && !slnr) {
      prevMsb = int64_t(poc) - int64_t(pocLsb);
      prevLsb = pocLsb;
      initialized = true;
    }
  }
};
// Validate HVCC/Annex-B framing and NALU headers; pass in-band parameter sets
// and non-VCL NALUs straight through to the stateful VPU firmware.
inline bool walk(const uint8_t *p, uint32_t n, const Config &c, bool annexB, Picture *picture) {
  if (!p || !c.valid() || n < 6 || n > MaxAu) return false;
  uint32_t at = 0; bool have = false; Picture first;
  while (at != n) {
    if (n - at < 6) return false;
    uint32_t length;
    if (annexB) {
      if (p[at] || p[at + 1] || p[at + 2] || p[at + 3] != 1) return false;
      const uint32_t begin = at + 4; uint32_t end = begin;
      while (end + 4 <= n && (p[end] || p[end + 1] || p[end + 2] || p[end + 3] != 1)) ++end;
      if (end + 4 > n) end = n;
      length = end - begin;
    } else length = uint32_t(p[at]) << 24 | uint32_t(p[at + 1]) << 16 | uint32_t(p[at + 2]) << 8 | p[at + 3];
    at += 4; Nal h;
    if (length > n - at || !header(p + at, length, h) || (!annexB && hasStartCode4(p + at, length))) return false;
    if (h.type <= 31) {
      if (!((h.type <= 9) || (h.type >= 16 && h.type <= 21))) return false;
      if (!have) {
        first = Picture{h.type == 19 || h.type == 20, h.type >= 16 || (h.type & 1), false, h.type, h.temporalId, 0, 0};
        if (!parseFirstSlicePoc(p + at, length, h.type, c, first)) return false;
        have = true;
      }
    }
    at += length;
  }
  if (have && picture) *picture = first;
  return have;
}
inline bool accessUnit(const uint8_t *p, uint32_t n, const Config &c, Picture *picture = nullptr) { return walk(p, n, c, false, picture); }
inline bool normalized(const uint8_t *p, uint32_t n, const Config &c, Picture *picture = nullptr) { return walk(p, n, c, true, picture); }
inline uint32_t normalize(const uint8_t *p, uint32_t n, uint8_t *out, uint32_t cap, const Config &c, bool prepend) {
  if (!out || !accessUnit(p, n, c)) return 0;
  const uint32_t prefix = prepend ? c.parameterBytes() : 0;
  if (n > cap || prefix > cap - n || prefix + n > MaxAu) return 0;
  const uint8_t start[4] = {0, 0, 0, 1}; uint32_t at = prefix;
  if (prepend) memcpy(out, c.sets, c.setBytes);
  for (uint32_t in = 0; in < n;) {
    const uint32_t length = uint32_t(p[in]) << 24 | uint32_t(p[in + 1]) << 16 | uint32_t(p[in + 2]) << 8 | p[in + 3];
    memcpy(out + at, start, 4); memcpy(out + at + 4, p + in + 4, length); in += 4 + length; at += 4 + length;
  }
  return at;
}
} }
