// SPDX-License-Identifier: BSD-2-Clause-Patent
// Bounded progressive 8-bit 4:2:0 AVC admission up to BALDUR (SM8850P) Iris VPU 4.0 limits
// (8192x8192, 139264 MBs/frame, Level 6.2, High profile).
// Validates geometry, parameter sets, and picture identity before any caller bytes
// can reach the Iris DMA buffers.
#pragma once
#include <stdint.h>
#include <string.h>
#include "../BaldurVideoCaps.h"

namespace baldurvideo { namespace avc {
// MaxParameterSets bounds the host's one copy of a record's sets, which the firmware takes in the first input: room for
// the largest set of each kind (MaxParameter) and many of the tens of bytes real sets take.
constexpr uint32_t MaxAu = 8u << 20, MaxParameter = 512, MaxParameterSets = 4096;
struct Bits {
  const uint8_t *p; uint32_t n, byte = 0, bit = 0, zeros = 0; bool good = true;
  uint32_t read(unsigned count) {
    if (count > 32) { good = false; return 0; }
    uint32_t v = 0;
    for (unsigned i = 0; i < count; ++i) {
      if (!bit && byte < n && zeros >= 2 && p[byte] == 3) { ++byte; zeros = 0; }
      if (byte >= n) { good = false; return 0; }
      v = (v << 1) | ((p[byte] >> (7 - bit)) & 1);
      if (++bit == 8) { zeros = p[byte] ? 0 : zeros + 1; ++byte; bit = 0; }
    }
    return v;
  }
  uint32_t ue() {
    unsigned k = 0;
    while (good && !read(1)) if (++k > 20) { good = false; return 0; }
    return good ? (1u << k) - 1 + read(k) : 0;
  }
  int32_t se() { uint32_t v = ue(); return (v & 1) ? int32_t((v + 1) / 2) : -int32_t(v / 2); }
  bool end() {
    if (!good || read(1) != 1) return false;
    while (bit) if (read(1)) return false;
    return good && byte == n;
  }
};
// Validate EBSP separately: forbidden start codes and invalid emulation bytes
// cannot be hidden from the length-delimited AU walker.
inline bool ebsp(const uint8_t *p, uint32_t n) {
  if (!p || n < 2 || (p[0] & 0x80)) return false;
  unsigned zeros = 0;
  for (uint32_t i = 1; i < n; ++i) {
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
struct Sps {
  uint32_t id = 0, profile = 0, level = 0, constraints = 0, refs = 0, pocType = 0, frameBits = 0, pocBits = 0;
  uint32_t maxReorder = 0, maxDpb = 0;
  bool hasBitstreamRestriction = false;
  uint32_t codedWidth = 0, codedHeight = 0, width = 0, height = 0;
  uint32_t left = 0, top = 0, right = 0, bottom = 0;
  uint32_t color = 0x14000003; // unspecified video signal, limited-range
  uint32_t macroblocks() const { return (codedWidth / 16) * (codedHeight / 16); }
};
struct Pps { uint32_t id = 0, spsId = 0; bool bottomPoc = false, entropy = false; };
// Parameter-set scaling lists are syntax, not a host pixel operation. Parse
// them completely so transform8x8/scaling presence cannot shift picture fields.
inline bool scaling(Bits &b, unsigned count) {
  int last = 8, next = 8;
  for (unsigned i = 0; i < count; ++i) {
    if (next) { const int delta = b.se(); if (!b.good || delta < -128 || delta > 127) return false; next = (last + delta + 256) % 256; }
    if (next) last = next;
  }
  return b.good;
}
inline bool hrd(Bits &b) {
  const uint32_t count = b.ue(); if (!b.good || count > 31) return false;
  b.read(4); b.read(4);
  for (uint32_t i = 0; i <= count; ++i) { b.ue(); b.ue(); b.read(1); }
  b.read(5); b.read(5); b.read(5); b.read(5); return b.good;
}
inline bool sps(const uint8_t *p, uint32_t n, Sps &s) {
  if (n > MaxParameter || !ebsp(p, n) || (p[0] & 31) != 7) return false;
  Bits b{p + 1, n - 1}; s = Sps{};
  s.profile = b.read(8); s.constraints = b.read(8); s.level = b.read(8); s.id = b.ue();
  if ((s.profile != 66 && s.profile != 77 && s.profile != 100) || (s.constraints & 3) || !s.level ||
      s.level > caps::findById(caps::CodecId::Avc)->maxLevel || s.id > 31) return false;
  if (s.profile == 100) {
    if (b.ue() != 1 || b.ue() != 0 || b.ue() != 0 || b.read(1)) return false; // 8-bit 420, no transform bypass
    if (b.read(1)) for (unsigned i = 0; i < 8; ++i) if (b.read(1) && !scaling(b, i < 6 ? 16 : 64)) return false;
  }
  s.frameBits = b.ue() + 4; s.pocType = b.ue();
  if (s.frameBits > 16 || s.pocType > 2) return false;
  if (!s.pocType) { s.pocBits = b.ue() + 4; if (s.pocBits > 16) return false; }
  if (s.pocType == 1) { // H.264 7.3.2.1.1; the decoder derives the order (8.2.1.2), the host only skips the fields
    b.read(1); b.se(); b.se();
    const uint32_t cycle = b.ue();
    if (!b.good || cycle > 255) return false; // num_ref_frames_in_pic_order_cnt_cycle, 7.4.2.1.1
    for (uint32_t i = 0; i < cycle; ++i) b.se();
  }
  s.refs = b.ue();
  if (s.refs > 16) return false;
  b.read(1); // H.264 7.4.2.1.1 gaps_in_frame_num_value_allowed_flag
  const uint32_t mbw = b.ue() + 1, mbh = b.ue() + 1;
  if (!b.good || !mbw || !mbh || mbw > caps::kMaxWidth / 16u || mbh > caps::kMaxHeight / 16u ||
      uint64_t(mbw) * mbh > caps::kMaxMbpf || !b.read(1)) return false; // progressive only
  s.codedWidth = mbw * 16; s.codedHeight = mbh * 16;
  b.read(1); // direct_8x8_inference_flag
  if (b.read(1)) { s.left = b.ue()*2; s.right = b.ue()*2; s.top = b.ue()*2; s.bottom = b.ue()*2; }
  if (!b.good || s.left + s.right >= s.codedWidth || s.top + s.bottom >= s.codedHeight) return false;
  s.width = s.codedWidth - s.left - s.right; s.height = s.codedHeight - s.top - s.bottom;
  if (!caps::dimensionsSupported(s.width, s.height)) return false;
  s.maxReorder = s.pocType == 2 ? 0 : s.refs; s.maxDpb = s.refs; // only POC type 2 is output order (8.2.1.3)
  if (b.read(1)) {
    if (b.read(1)) { const uint32_t aspect = b.read(8); if (aspect == 255) { if (!b.read(16) || !b.read(16)) return false; } else if (aspect > 16) return false; }
    if (b.read(1)) b.read(1);
    if (b.read(1)) {
      const uint32_t format = b.read(3);
      const bool fullRange = b.read(1) != 0;
      const bool description = b.read(1); uint32_t primaries = 0, transfer = 0, matrix = 3;
      if (description) { primaries = b.read(8); transfer = b.read(8); matrix = b.read(8); }
      s.color = matrix | (transfer << 8) | (primaries << 16) | (uint32_t(description) << 24) |
                (uint32_t(fullRange) << 25) | (format << 26) | (1u << 29);
    }
    if (b.read(1)) { if (b.ue() > 5 || b.ue() > 5) return false; }
    if (b.read(1)) { uint32_t tick = b.read(32), scale = b.read(32); b.read(1); if (!tick || !scale) return false; }
    const bool nalHrd = b.read(1); if (nalHrd && !hrd(b)) return false;
    const bool vclHrd = b.read(1); if (vclHrd && !hrd(b)) return false;
    if (nalHrd || vclHrd) b.read(1);
    b.read(1);
    if (b.read(1)) {
      s.hasBitstreamRestriction = true;
      b.read(1);
      if (b.ue() > 16 || b.ue() > 16 || b.ue() > 16 || b.ue() > 16) return false;
      s.maxReorder = b.ue(); s.maxDpb = b.ue();
    }
  }
  return b.end() && s.maxReorder <= 16 && s.maxDpb >= s.refs && s.maxDpb <= 16 && s.maxReorder <= s.maxDpb;
}
// ITU-T H.264 Table A-1 MaxDpbMbs and Annex E.2.1 max_dec_frame_buffering upper bound.
inline uint32_t maxDpbMbs(uint32_t level, uint32_t constraints = 0) {
  if (level == 11 && (constraints & 0x10u)) return 396u; // Level 1b (constraint_set3_flag)
  switch (level) {
  case 10: return 396u;
  case 11: return 900u;
  case 12: case 13: case 20: return 2376u;
  case 21: return 4752u;
  case 22: case 30: return 8100u;
  case 31: return 18000u;
  case 32: return 20480u;
  case 40: case 41: return 32768u;
  case 42: return 34816u;
  case 50: return 110400u;
  case 51: case 52: return 184320u;
  default: return 696320u; // Level 6.0-6.2
  }
}
inline uint32_t maxDpbFrames(const Sps &s) {
  const uint32_t explicitDpb = s.maxDpb ? s.maxDpb : 1u;
  if (s.hasBitstreamRestriction) return explicitDpb;
  const uint64_t mbs = s.macroblocks();
  uint32_t limit = mbs ? uint32_t(maxDpbMbs(s.level, s.constraints) / mbs) : 16u;
  if (limit > 16u) limit = 16u;
  return limit > explicitDpb ? limit : explicitDpb;
}
inline bool pps(const uint8_t *p, uint32_t n, const Sps &s, Pps &v) {
  if (n > MaxParameter || !ebsp(p, n) || (p[0] & 31) != 8) return false;
  Bits b{p + 1, n - 1}; v = Pps{};
  v.id = b.ue(); v.spsId = b.ue(); v.entropy = b.read(1); v.bottomPoc = b.read(1);
  if (v.id > 255 || v.spsId != s.id || (s.profile == 66 && v.entropy) || b.ue() != 0) return false; // no FMO
  if (b.ue() > 31 || b.ue() > 31) return false;
  const bool weighted = b.read(1); const uint32_t bipred = b.read(2);
  if (bipred > 2 || (s.profile == 66 && (weighted || bipred))) return false;
  const int qp = b.se(), qs = b.se(), chroma = b.se();
  if (qp < -26 || qp > 25 || qs < -26 || qs > 25 || chroma < -12 || chroma > 12) return false;
  b.read(1); b.read(1); if (b.read(1)) return false; // no redundant picture slices
  Bits tail = b;
  if (tail.end()) return true;
  if (s.profile != 100) return false;
  const bool transform8 = b.read(1);
  if (b.read(1)) for (unsigned i = 0; i < (transform8 ? 8u : 6u); ++i)
    if (b.read(1) && !scaling(b, i < 6 ? 16 : 64)) return false;
  const int secondChroma = b.se();
  return secondChroma >= -12 && secondChroma <= 12 && b.end();
}
struct Config {
  uint8_t sets[MaxParameterSets] = {}; // every SPS, then every PPS, of the record, each behind a start code
  uint32_t setBytes = 0, dpbFrames = 0;
  Sps s; Pps p; // the first of each: the session's format
  uint32_t pocType = 0;
  // HFI Gen2 V4L2 profile enumeration: Baseline=0, Main=2, High=4.
  uint32_t hfiProfile() const { return s.profile == 100 ? 4 : s.profile == 77 ? 2 : 0; }
  uint32_t hfiLevel() const {
    switch (s.level) { case 10: return 0; case 11: return (s.constraints & 0x10) ? 1 : 2; case 12: return 3; case 13: return 4;
      case 20: return 5; case 21: return 6; case 22: return 7; case 30: return 8; case 31: return 9; case 32: return 10; case 40: return 11; case 41: return 12; case 42: return 13;
      case 50: return 14; case 51: return 15; case 52: return 16; case 60: return 17; case 61: return 18; case 62: return 19; default: return UINT32_MAX; }
  }
  bool valid() const { return setBytes != 0; }
  bool same(const Config &v) const { return valid() && v.valid() && setBytes == v.setBytes && !memcmp(sets, v.sets, setBytes); }
  uint32_t parameterBytes() const { return setBytes; }
};
inline bool keep(Config &c, uint32_t &used, const uint8_t *p, uint32_t n) {
  if (n > MaxParameterSets - used || MaxParameterSets - used - n < 4) return false;
  uint8_t *at = c.sets + used;
  at[0] = at[1] = at[2] = 0; at[3] = 1; memcpy(at + 4, p, n); used += 4 + n;
  return true;
}
// ISO/IEC 14496-15 5.3.3.1: every SPS and PPS goes to the firmware, which activates them by id per slice
// (H.264 7.4.1.2.1). They must share one picture geometry: the session follows a single resolution.
inline bool config(const uint8_t *p, uint32_t n, Config &c) {
  memset(static_cast<void *>(&c), 0, sizeof(c));
  if (!p || n < 7 || p[0] != 1 || p[4] != 0xff || (p[5] & 0xe0) != 0xe0 || !(p[5] & 31)) return false;
  const uint32_t spsCount = p[5] & 31;
  uint32_t at = 6, ids = 0, used = 0;
  uint8_t profiles[32] = {};
  for (uint32_t i = 0; i < spsCount; ++i) {
    if (n - at < 2) return false;
    const uint32_t bytes = uint32_t(p[at]) * 256 + p[at + 1]; at += 2;
    Sps s;
    if (!bytes || bytes > MaxParameter || bytes > n - at || !sps(p + at, bytes, s) || (ids >> s.id & 1) || !keep(c, used, p + at, bytes)) return false;
    if (!i) c.s = s;
    else if (s.codedWidth != c.s.codedWidth || s.codedHeight != c.s.codedHeight || s.left != c.s.left || s.right != c.s.right ||
             s.top != c.s.top || s.bottom != c.s.bottom) return false;
    const uint32_t dpb = maxDpbFrames(s);
    if (dpb > c.dpbFrames) c.dpbFrames = dpb;
    ids |= 1u << s.id; profiles[s.id] = uint8_t(s.profile); at += bytes;
  }
  if (n - at < 1 || !p[at]) return false;
  const uint32_t ppsCount = p[at++];
  uint32_t seen[8] = {};
  for (uint32_t i = 0; i < ppsCount; ++i) {
    if (n - at < 2) return false;
    const uint32_t bytes = uint32_t(p[at]) * 256 + p[at + 1]; at += 2;
    if (!bytes || bytes > MaxParameter || bytes > n - at) return false;
    Bits b{p + at + 1, bytes - 1}; b.ue(); const uint32_t spsId = b.ue();
    if (!b.good || spsId > 31 || !(ids >> spsId & 1)) return false;
    Sps s; Pps v;
    s.id = spsId; s.profile = profiles[spsId]; // all a PPS reads of its SPS
    if (!pps(p + at, bytes, s, v) || (seen[v.id / 32] >> (v.id % 32) & 1) || !keep(c, used, p + at, bytes)) return false;
    seen[v.id / 32] |= 1u << (v.id % 32);
    if (!i) c.p = v;
    at += bytes;
  }
  if (n != at && (c.s.profile != 100 || n != at + 4 || p[at] != 0xfd || p[at+1] != 0xf8 || p[at+2] != 0xf8 || p[at+3])) return false;
  if (p[1] != c.s.profile || p[2] != c.s.constraints || p[3] != c.s.level) return false;
  if (c.hfiLevel() == UINT32_MAX) return false;
  c.pocType = c.s.pocType; c.setBytes = used;
  return true;
}
struct Picture {
  bool idr = false, reference = false;
  uint32_t nalType = 0;
};
// Check for an unescaped 4-byte Annex-B start code inside a length-prefixed NALU.
inline bool hasStartCode4(const uint8_t *p, uint32_t n) {
  for (uint32_t i = 0; i + 4 <= n; ++i)
    if (!p[i] && !p[i + 1] && !p[i + 2] && p[i + 3] == 1) return true;
  return false;
}
// Validate AVCC framing and NALU headers; pass in-band parameter sets and
// non-VCL NALUs straight through to the stateful VPU firmware.
inline bool accessUnit(const uint8_t *p, uint32_t n, const Config &c, Picture *picture = nullptr) {
  if (!p || !c.valid() || n < 5 || n > MaxAu) return false;
  uint32_t at = 0; bool have = false;
  Picture first;
  while (at != n) {
    if (n - at < 4) return false;
    const uint32_t len = uint32_t(p[at]) << 24 | uint32_t(p[at+1]) << 16 | uint32_t(p[at+2]) << 8 | p[at+3]; at += 4;
    if (!len || len > n - at || (p[at] & 0x80) || hasStartCode4(p + at, len)) return false;
    const uint32_t kind = p[at] & 31;
    if (!kind) return false;
    if (kind == 1 || kind == 5) {
      if (len < 2) return false;
      if (!have) { first = Picture{kind == 5, (p[at] & 0x60) != 0, kind}; have = true; }
    }
    at += len;
  }
  if (have && picture) *picture = first;
  return have;
}
inline uint32_t normalize(const uint8_t *p, uint32_t n, uint8_t *out, uint32_t cap, const Config &c, bool prepend) {
  if (!out || !accessUnit(p, n, c)) return 0;
  const uint32_t prefix = prepend ? c.parameterBytes() : 0;
  if (n > cap || prefix > cap - n || prefix + n > MaxAu) return 0;
  const uint8_t start[4] = {0,0,0,1};
  if (prepend) memcpy(out, c.sets, c.setBytes);
  uint32_t at = prefix, in = 0;
  while (in < n) {
    const uint32_t len = uint32_t(p[in]) << 24 | uint32_t(p[in+1]) << 16 | uint32_t(p[in+2]) << 8 | p[in+3];
    memcpy(out + at, start, 4); memcpy(out + at + 4, p + in + 4, len); in += len + 4; at += len + 4;
  }
  return at;
}
inline bool normalized(const uint8_t *p, uint32_t n, const Config &c, Picture *picture = nullptr) {
  if (!p || !c.valid() || n < 5 || n > MaxAu) return false;
  uint32_t at = 0; bool have = false;
  Picture first;
  while (at != n) {
    if (n - at < 5 || p[at] || p[at+1] || p[at+2] || p[at+3] != 1) return false;
    const uint32_t begin = at + 4; uint32_t end = begin;
    while (end + 4 <= n && (p[end] || p[end+1] || p[end+2] || p[end+3] != 1)) ++end;
    if (end + 4 > n) end = n;
    const uint32_t len = end - begin;
    if (!len || (p[begin] & 0x80)) return false;
    const uint32_t kind = p[begin] & 31;
    if (!kind) return false;
    if (kind == 1 || kind == 5) {
      if (len < 2) return false;
      if (!have) { first = Picture{kind == 5, (p[begin] & 0x60) != 0, kind}; have = true; }
    }
    at = end;
  }
  if (have && picture) *picture = first;
  return have;
}
} }
