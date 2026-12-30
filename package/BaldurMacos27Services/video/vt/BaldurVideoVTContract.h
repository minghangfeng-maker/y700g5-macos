// SPDX-License-Identifier: BSD-2-Clause-Patent
// VideoToolbox paravirtualization protocol contract: inventory, capabilities,
// format/sample/tile validation, zero-copy layout admission, and message reassembly.
#pragma once
#include "BaldurVideoVTWire.h"
#include "../BaldurVideoNative.h"
#include "../BaldurVideoZeroCopy.h"
#include "BaldurVideoCodec.h"

namespace baldurvideo { namespace vtcontract {
constexpr uint32_t kMaxAuBytes = 8u << 20;
// Bound snapshots independently of the native AU limit. Rejected frames still
// need completion; a dfrm error reply alone does not retire a VT frame.
constexpr uint32_t kMaxMessageBytes = 16u << 20;
// Host->guest IOSharedDataQueue & diagnostic capture slot geometry shared across
// BaldurVideoVTParavirt.cpp, BaldurVideoVTHost.cpp, and host unit tests.
// Each capture slot is kCaptureSlotBytes (8192 B) with an 8-byte header (length + direction),
// leaving kCapturePayloadBytes (8184 B) of net payload without truncation.
constexpr uint32_t kHostQueueBytes = 256u * 1024u;
constexpr uint32_t kCaptureSlotBytes = 8192u;
constexpr uint32_t kCaptureHeaderBytes = 8u;
constexpr uint32_t kCapturePayloadBytes = kCaptureSlotBytes - kCaptureHeaderBytes;
// Maximum serialized dsts TDsr payload: aligned to kCapturePayloadBytes so every valid TDsr
// fits cleanly inside both a diagnostic capture slot (no truncation) and the host->guest queue.
constexpr uint32_t kTdsrMaxBytes = kCapturePayloadBytes;
static_assert(kTdsrMaxBytes == 8184u && kTdsrMaxBytes <= kCapturePayloadBytes && kTdsrMaxBytes < kHostQueueBytes,
              "TDsr payload limit must fit within diagnostic capture net capacity and host->guest queue");
constexpr uint32_t kMaxSurfaceBytes = 128u << 20; // supports up to 8K P010 IOSurface
// A tile session's canvas: up to the decoder's own picture side, as P010 with IOSurface row/plane padding.
constexpr uint32_t kMaxCanvasSide = caps::kMaxWidth, kMaxCanvasBytes = 256u << 20;
// A tile: its crop of the decoded picture (,tco ,tcd) and where it goes in the caller's canvas (,opb).
struct Placement { uint32_t x = 0, y = 0, width = 0, height = 0, dx = 0, dy = 0; };

// Authoritative VT capability/inventory metadata generated directly from BaldurVideoCaps.h.
inline int capabilities(vtwire::Plist &p, const caps::CodecCaps &caps) {
  int profileValues[4] = {}, perKeys[4] = {}, perValues[4] = {};
  const int keys[] = {p.string("VTIsHardwareAccelerated"), p.string("VTMaxDecodeLevel"), p.string("VTMaxPlaybackLevel")};
  const int values[] = {p.boolean(true), p.integer(caps.maxLevel), p.integer(caps.maxLevel)};
  const int support = p.dict(keys, values, 3);
  for (uint8_t i = 0; i < caps.profileCount && i < 4; ++i) {
    profileValues[i] = p.integer(caps.profiles[i]);
    perKeys[i] = p.string(caps.profileStrs[i]);
    perValues[i] = support;
  }
  const int profiles = p.array(profileValues, caps.profileCount);
  const int per = p.dict(perKeys, perValues, caps.profileCount);
  const int rootKeys[] = {p.string("VTSupportedProfiles"), p.string("VTPerProfileSupport")};
  const int rootValues[] = {profiles, per};
  return p.dict(rootKeys, rootValues, 2);
}
inline int capabilities(vtwire::Plist &p, codec::CodecId id) {
  const auto *c = caps::findById(id);
  return c ? capabilities(p, *c) : -1;
}
inline int capabilities(vtwire::Plist &p, bool hevc) {
  return capabilities(p, hevc ? codec::CodecId::Hevc : codec::CodecId::Avc);
}
inline int inventoryEntry(vtwire::Plist &p, const caps::CodecCaps &caps) {
  const int type = p.string(caps.fourccStr);
  const int keys[] = {p.string("VTCodecType"), p.string("CMClassImplementationName"), p.string("IsPreferredInternalPlugin"),
                      p.string("VTRating"), p.string("CMClassImplementationID"), p.string("VTDecoderCapabilities")};
  const int values[] = {p.array(&type, 1), p.string(caps.vtName), p.boolean(false), p.integer(400),
                        p.string(caps.vtId), capabilities(p, caps)};
  return p.dict(keys, values, 6);
}
inline int inventoryEntry(vtwire::Plist &p, codec::CodecId id) {
  const auto *c = caps::findById(id);
  return c ? inventoryEntry(p, *c) : -1;
}
inline int inventoryEntry(vtwire::Plist &p, bool hevc) {
  return inventoryEntry(p, hevc ? codec::CodecId::Hevc : codec::CodecId::Avc);
}
inline int pixelBufferAttributes(vtwire::Plist &p, uint32_t width, uint32_t height, uint32_t codedWidth,
                                 uint32_t codedHeight, uint32_t pixelFormat, uint32_t depth) {
  const int fmt = p.integer(pixelFormat);
  const zerocopy::DirectAttributes a = zerocopy::directAttributes(width, height, codedWidth, codedHeight, depth);
  int keys[8] = {p.string("Width"), p.string("Height"), p.string("PixelFormatType"),
                 p.string("BytesPerRowAlignment"), p.string("PlaneAlignment"), p.string("IOSurfaceProperties"), 0, 0};
  int values[8] = {p.integer(width), p.integer(height), p.array(&fmt, 1),
                   p.integer(a.bytesPerRowAlignment), p.integer(a.planeAlignment), p.dict(nullptr, nullptr, 0), 0, 0};
  unsigned count = 6;
  if (a.extendedPixelsBottom) { keys[count] = p.string("ExtendedPixelsBottom"); values[count] = p.integer(a.extendedPixelsBottom); ++count; }
  if (a.extendedPixelsRight) { keys[count] = p.string("ExtendedPixelsRight"); values[count] = p.integer(a.extendedPixelsRight); ++count; }
  return p.dict(keys, values, count);
}
inline int pixelBufferAttributes(vtwire::Plist &p, uint32_t width, uint32_t height, uint32_t pixelFormat, uint32_t depth) {
  return pixelBufferAttributes(p, width, height, width, height, pixelFormat, depth);
}
inline uint32_t completionInfo(uint32_t flags, bool image, int error) { return (flags & 1u) | ((image && !error) ? 0u : 2u); }
// TDsr's ,cba: the canvas the host writes a tile into is the decoder's own output format.
inline int canvasAttributes(vtwire::Plist &p, uint32_t pixelFormat) {
  const int fmt = p.integer(pixelFormat);
  const int keys[] = {p.string("PixelFormatType"), p.string("IOSurfaceProperties")};
  const int values[] = {p.array(&fmt, 1), p.dict(nullptr, nullptr, 0)};
  return p.dict(keys, values, 2);
}
// TDsr's ,tdr (kVTTileDecoderRequirement_* in VideoToolbox 26C5035r): tiles are pictures the decoder takes, placed at
// even offsets for 4:2:0 chroma, clipped by the host's copy, into a canvas within kMaxCanvasSide.
inline int tileRequirements(vtwire::Plist &p, const caps::CodecCaps &c) {
  const int keys[] = {p.string("TileWidthPixelAlignment"), p.string("TileHeightPixelAlignment"), p.string("TileByteAlignment"),
                      p.string("MinimumTileWidth"), p.string("MinimumTileHeight"), p.string("MaximumTileWidth"),
                      p.string("MaximumTileHeight"), p.string("MinimumDecodableWidth"), p.string("MinimumDecodableHeight"),
                      p.string("DecoderCanClipEdges"), p.string("MaximumCanvasWidth"), p.string("MaximumCanvasHeight"),
                      p.string("MaximumCanvasRowBytes")};
  const int values[] = {p.integer(2), p.integer(2), p.integer(1), p.integer(caps::kMinWidth), p.integer(caps::kMinHeight),
                        p.integer(c.maxWidth), p.integer(c.maxHeight), p.integer(caps::kMinWidth), p.integer(caps::kMinHeight),
                        p.boolean(true), p.integer(kMaxCanvasSide), p.integer(kMaxCanvasSide), p.integer(kMaxCanvasSide * 2)};
  return p.dict(keys, values, sizeof(keys) / sizeof(keys[0]));
}
inline bool atoms(const uint8_t *p, uint32_t n) {
  const uint8_t *at = p, *end = p + n;
  vtwire::Atom a;
  unsigned count = 0;
  while (at != end) if (++count > 128 || !vtwire::next(at, end, a)) return false;
  return true;
}
inline bool unique(const uint8_t *p, uint32_t n, uint32_t type, vtwire::Atom &result) {
  if (!atoms(p, n)) return false;
  const uint8_t *at = p, *end = p + n;
  vtwire::Atom a; bool found = false;
  while (vtwire::next(at, end, a)) if (a.type == type) {
    if (found) return false;
    found = true; result = a;
  }
  return found;
}
inline bool message(const uint8_t *p, uint32_t n) {
  if (!p || n < vtwire::HeaderBytes || n > kMaxMessageBytes || !atoms(p, n)) return false;
  const uint8_t *at = p + vtwire::HeaderBytes, *end = p + n;
  vtwire::Atom a;
  while (vtwire::next(at, end, a)) {
    if (a.type != vtwire::cc("para") || a.size < 8) return false;
    const uint8_t *q = p + vtwire::HeaderBytes;
    vtwire::Atom b;
    while (q < at - a.size - 8 && vtwire::next(q, end, b))
      if (vtwire::be32(b.body) == vtwire::be32(a.body)) return false;
  }
  return true;
}
inline uint32_t normalize(const uint8_t *p, uint32_t n, uint8_t *out, uint32_t cap, const codec::Config &cfg, bool prepend) {
  return codec::normalize(p, n, out, cap, cfg, prepend);
}
// Target version 6 indexed keys are stable table positions in macOS 27.3:
// SampleDescriptionExtensionAtoms=49, avcC=105, sinf=109, hvcC=112.
inline bool dictionaryEntry(const uint8_t *p, uint32_t n, uint16_t index, const char *name, vtwire::Atom &out, bool *present = nullptr) {
  if (!atoms(p, n)) return false;
  const uint8_t *at = p, *end = p + n; vtwire::Atom item; bool found = false;
  while (vtwire::next(at, end, item)) {
    if (item.type != vtwire::cc("keyv") || !atoms(item.body, item.size)) return false;
    const uint8_t *q = item.body, *e = q + item.size; vtwire::Atom key, value;
    if (!vtwire::next(q, e, key) || !vtwire::next(q, e, value) || q != e) return false;
    bool match = false;
    if (key.type == vtwire::cc("idxk")) {
      if (key.size != 2) return false;
      match = index != 0xffffu && (uint32_t(key.body[0]) | (uint32_t(key.body[1]) << 8)) == index;
    } else if (key.type == vtwire::cc("strk")) {
      char text[128];
      if (vtwire::plistString(key.body, key.size, text, sizeof text)) {
        match = !strcmp(text, name);
      } else {
        uint32_t len = key.size;
        if (len && !key.body[len - 1]) --len;
        if (len && len < sizeof text && !memchr(key.body, 0, len))
          match = (strlen(name) == len && !memcmp(key.body, name, len));
      }
    } else {
      return false;
    }
    if (match) { if (present) *present = true; if (found) return false; found = true; out = value; }
  }
  return found;
}
inline bool plistData(const uint8_t *p, uint32_t n, const uint8_t *&bytes, uint32_t &count) {
  if (!p || n < 41 || memcmp(p, "bplist00", 8)) return false;
  const uint8_t *t = p + n - 32; const unsigned os = t[6];
  if (!os || os > 8 || t[7] != 1 || vtwire::be64(t + 8) != 1 || vtwire::be64(t + 16) != 0) return false;
  const uint64_t table = vtwire::be64(t + 24); if (table < 9 || table > n - 32 || os > n - 32 - table) return false;
  uint64_t at = 0; for (unsigned i = 0; i < os; ++i) at = (at << 8) | p[table + i];
  if (at < 8 || at >= table || (p[at] & 0xf0) != 0x40) return false;
  uint64_t length = p[at++] & 15;
  if (length == 15) {
    if (at >= table || (p[at] & 0xf0) != 0x10 || (p[at] & 15) > 3) return false;
    const unsigned size = 1u << (p[at++] & 15); if (size > table - at) return false;
    length = 0; for (unsigned i = 0; i < size; ++i) length = (length << 8) | p[at++];
  }
  if (length > UINT32_MAX || length != table - at) return false;
  bytes = p + at; count = uint32_t(length); return true;
}
inline bool unwrapDatv(const uint8_t *p, uint32_t n, const uint8_t *&bytes, uint32_t &count) {
  if (!p || !n) return false;
  if (n >= 8 && !memcmp(p, "bplist00", 8)) return plistData(p, n, bytes, count);
  bytes = p; count = n; return true;
}
inline bool sampleFormat(const vtwire::Atom &fdsc, const codec::Config &cfg) {
  using namespace vtwire; Atom media, codec, dimensions, extensions, dictionary, description, configuration;
  auto le32 = [](const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; };
  const caps::CodecCaps *info = caps::findById(cfg.codec());
  if (!info || !unique(fdsc.body, fdsc.size, cc("mdia"), media) || media.size != 4 || le32(media.body) != cc("vide") ||
      !unique(fdsc.body, fdsc.size, cc("codc"), codec) || codec.size != 4 || le32(codec.body) != cfg.format() ||
      !unique(fdsc.body, fdsc.size, cc("vdim"), dimensions) || dimensions.size != 8 || le32(dimensions.body) != cfg.s.width || le32(dimensions.body + 4) != cfg.s.height ||
      !unique(fdsc.body, fdsc.size, cc("extn"), extensions) || !unique(extensions.body, extensions.size, cc("dict"), dictionary)) return false;
  Atom protection; bool protectedData = false;
  dictionaryEntry(dictionary.body, dictionary.size, 101, "CommonEncryptionProtected", protection, &protectedData);
  dictionaryEntry(dictionary.body, dictionary.size, 102, "CommonEncryptionTrackEncryptionBox", protection, &protectedData);
  dictionaryEntry(dictionary.body, dictionary.size, 103, "CommonEncryptionOriginalFormat", protection, &protectedData);
  if (protectedData || !dictionaryEntry(dictionary.body, dictionary.size, 49, "SampleDescriptionExtensionAtoms", description) || description.type != cc("dict"))
    return false;
  dictionaryEntry(description.body, description.size, 109, "sinf", protection, &protectedData);
  for (uint32_t i = 0; i < caps::kCodecCount; ++i) {
    if (caps::kCodecs[i].id == cfg.codec()) continue;
    const uint16_t otherIdx = caps::kCodecs[i].id == codec::CodecId::Avc ? 105 :
                              caps::kCodecs[i].id == codec::CodecId::Hevc ? 112 : 0xffffu;
    dictionaryEntry(description.body, description.size, otherIdx, caps::kCodecs[i].configAtomStr, protection, &protectedData);
  }
  if (protectedData) return false;
  const uint16_t primaryIdx = cfg.isAvc() ? 105 : cfg.isHevc() ? 112 : 0xffffu;
  if (dictionaryEntry(description.body, description.size, primaryIdx, info->configAtomStr, configuration) && configuration.type == cc("datv")) {
    const uint8_t *p = nullptr; uint32_t n = 0;
    if (!unwrapDatv(configuration.body, configuration.size, p, n)) return false;
    codec::Config *incoming = new codec::Config();
    if (!incoming) return false;
    const bool ok = codec::parseConfig(cfg.format(), p, n, cfg.s.width, cfg.s.height, *incoming) && cfg.same(*incoming);
    delete incoming;
    return ok;
  }
  if (cfg.isAvc() || cfg.isHevc()) return false;
  // For VP9/AV1, CoreMedia may use an indexed key ('idxk') rather than string key ('strk').
  if (!atoms(description.body, description.size)) return false;
  const uint8_t *at = description.body, *end = description.body + description.size;
  Atom item; bool matched = false;
  codec::Config *incoming = new codec::Config();
  if (!incoming) return false;
  while (vtwire::next(at, end, item)) {
    if (item.type != cc("keyv") || !atoms(item.body, item.size)) { delete incoming; return false; }
    const uint8_t *q = item.body, *e = q + item.size; Atom key, val;
    if (!vtwire::next(q, e, key) || !vtwire::next(q, e, val) || q != e) { delete incoming; return false; }
    if (key.type != cc("idxk") || key.size != 2 || val.type != cc("datv")) continue;
    const uint16_t idx = uint16_t(key.body[0]) | (uint16_t(key.body[1]) << 8);
    if (idx == 105 || idx == 109 || idx == 112) continue;
    const uint8_t *p = nullptr; uint32_t n = 0;
    if (unwrapDatv(val.body, val.size, p, n) &&
        codec::parseConfig(cfg.format(), p, n, cfg.s.width, cfg.s.height, *incoming) &&
        cfg.same(*incoming)) {
      if (matched) { delete incoming; return false; }
      matched = true;
    }
  }
  delete incoming;
  return matched;
}
struct InputReport {
  int64_t token = 0;
  bool hasToken = false, transportReject = false;
  uint32_t flags = 0;
  codec::Picture picture;
  uint32_t parameterType = 0, bytes = 0;
  const uint8_t *data = nullptr;
  Placement at;           // a dtil's
  uint8_t canvas[16] = {};
  const char *decision = "frame-parameter";
};
// A VTInt32Point or VTInt32Size parameter (=32p, =32s): two big-endian int32, here none negative.
inline bool paramPair(const uint8_t *m, uint32_t n, uint32_t key, uint32_t type, uint32_t &a, uint32_t &b) {
  vtwire::Param p;
  if (!vtwire::param(m, n, key, p) || p.type != type || p.size != 8 || (p.value[0] & 0x80) || (p.value[4] & 0x80)) return false;
  a = vtwire::be32(p.value); b = vtwire::be32(p.value + 4);
  return true;
}
// dfrm names its frame ,frm; dtil names its tile ,til and adds the crop (,tco ,tcd),
// the canvas's UUID (,uui) and the crop's place in it (,opb).
inline bool inputRequest(const uint8_t *m, uint32_t n, InputReport &r, const codec::Config *cfg, bool tile = false) {
  r = InputReport{};
  const uint32_t tokenKey = tile ? vtwire::cc(",til") : vtwire::cc(",frm");
  if (!cfg || !message(m, n) || !(r.hasToken = vtwire::paramS64(m, n, tokenKey, r.token))) return false;
  vtwire::Param p; vtwire::Atom sbuf, sdat;
  if (!vtwire::param(m, n, tokenKey, p) || p.type != vtwire::cc("=s64") || p.size != 8) { r.transportReject = true; return false; }
  if (tile) {
    r.decision = "tile-placement";
    if (!paramPair(m, n, vtwire::cc(",tco"), vtwire::cc("=32p"), r.at.x, r.at.y) ||
        !paramPair(m, n, vtwire::cc(",tcd"), vtwire::cc("=32s"), r.at.width, r.at.height) ||
        !paramPair(m, n, vtwire::cc(",opb"), vtwire::cc("=32p"), r.at.dx, r.at.dy) ||
        !vtwire::param(m, n, vtwire::cc(",uui"), p) || p.type != vtwire::cc("=uui") || p.size != 16 ||
        !r.at.width || !r.at.height || ((r.at.x | r.at.y | r.at.dx | r.at.dy) & 1) ||
        r.at.x > cfg->s.width || r.at.width > cfg->s.width - r.at.x ||
        r.at.y > cfg->s.height || r.at.height > cfg->s.height - r.at.y) return false;
    memcpy(r.canvas, p.value, 16);
  }
  r.decision = "decode-flags";
  if (vtwire::param(m, n, vtwire::cc(",dfl"), p)) {
    if ((p.type != vtwire::cc("=u32") && p.type != vtwire::cc("=s32")) || p.size != 4) { r.transportReject = true; return false; }
    r.flags = vtwire::be32(p.value);
  }
  r.decision = "sample-parameter";
  if (!vtwire::param(m, n, vtwire::cc(",sbf"), p)) return false;
  r.parameterType = p.type;
  if (p.type != vtwire::cc("=sbf")) return false;
  r.decision = "sbuf-layout";
  if (!unique(p.value, p.size, vtwire::cc("sbuf"), sbuf)) return false;
  r.decision = "sdat-layout";
  if (!unique(sbuf.body, sbuf.size, vtwire::cc("sdat"), sdat) || !sdat.size) return false;
  r.data = sdat.body; r.bytes = sdat.size; r.decision = "sample-not-qualified";
  vtwire::Atom atom;
  auto le32 = [](const uint8_t *q) { uint32_t v; memcpy(&v, q, 4); return v; };
  r.decision = "sample-count";
  if (vtwire::find(sbuf.body, sbuf.size, vtwire::cc("nsmp"), atom) &&
      (!unique(sbuf.body, sbuf.size, vtwire::cc("nsmp"), atom) || atom.size != 4 || le32(atom.body) != 1)) return false;
  r.decision = "sample-size";
  if (vtwire::find(sbuf.body, sbuf.size, vtwire::cc("ssiz"), atom)) {
    if (!unique(sbuf.body, sbuf.size, vtwire::cc("ssiz"), atom)) return false;
    if (atom.size) {
      if (atom.size != 4) return false;
      const uint32_t declared = le32(atom.body);
      if (!declared || declared > r.bytes) return false;
      r.bytes = declared;
    }
  }
  r.decision = "protected-sample";
  if (vtwire::find(sbuf.body, sbuf.size, vtwire::cc("crpt"), atom) ||
      vtwire::find(sbuf.body, sbuf.size, vtwire::cc("kdcr"), atom)) return false;
  r.decision = "sample-format-change";
  if (vtwire::find(sbuf.body, sbuf.size, vtwire::cc("fdsc"), atom) &&
      (!unique(sbuf.body, sbuf.size, vtwire::cc("fdsc"), atom) || !sampleFormat(atom, *cfg))) return false;
  r.decision = "sample-not-qualified";
  if (!codec::accessUnit(r.data, r.bytes, *cfg, &r.picture)) return false;
  r.decision = "accept"; return true;
}
struct FormatReport {
  uint32_t parameterType = 0, bytes = 0, declared = 0, codec = 0, width = 0, height = 0;
  uint32_t extensionBytes = 0, atomBytes = 0, avcBytes = 0;
  bool terminalZero = false;
  const char *decision = "missing-fds";
};
// QuickTime ImageDescription extensions alone may end in a zero u32.
inline bool imageExtensions(const uint8_t *p, uint32_t n, uint32_t &atomBytes, bool &terminalZero) {
  atomBytes = 0; terminalZero = false;
  if (!p) return false;
  const uint8_t *at = p, *end = p + n;
  vtwire::Atom a;
  unsigned count = 0;
  while (at != end) {
    if (end - at == 4 && !vtwire::be32(at)) { terminalZero = true; atomBytes = n - 4; return true; }
    if (++count > 128 || !vtwire::next(at, end, a)) return false;
  }
  atomBytes = n;
  return true;
}
inline bool formatParsed(const vtwire::ImageDescription &d, FormatReport *report, codec::Config &parsed) {
  using namespace vtwire;
  FormatReport local;
  FormatReport &r = report ? *report : local;
  r.codec = d.codec; r.width = d.width; r.height = d.height; r.extensionBytes = d.extensionsSize;
  r.avcBytes = 0;
  r.decision = "extension-layout";
  if (!imageExtensions(d.extensions, d.extensionsSize, r.atomBytes, r.terminalZero)) return false;
  r.decision = "codec";
  const caps::CodecCaps *info = caps::findByFourcc(d.codec);
  if (!info) return false;
  r.decision = "dimensions";
  if (!caps::dimensionsSupported(d.width, d.height)) return false;
  r.decision = info->id == codec::CodecId::Hevc ? "hvcC-missing-or-duplicate" :
               info->id == codec::CodecId::Avc ? "avcC-missing-or-duplicate" :
               info->id == codec::CodecId::Vp9 ? "vpcC-missing-or-duplicate" : "av1C-missing-or-duplicate";
  Atom parameter;
  if (!unique(d.extensions, r.atomBytes, info->configAtom, parameter)) return false;
  r.avcBytes = parameter.size;
  r.decision = info->id == codec::CodecId::Hevc ? "hvcC-configuration" :
               info->id == codec::CodecId::Avc ? "avcC-configuration" :
               info->id == codec::CodecId::Vp9 ? "vpcC-configuration" : "av1C-configuration";
  if (!codec::parseConfig(d.codec, parameter.body, parameter.size, d.width, d.height, parsed) ||
      d.width != parsed.s.width || d.height != parsed.s.height) return false;
  r.decision = "native-envelope";
  if (!codec::nativeAdmitted(parsed)) return false;
  Atom protectedAtom;
  r.decision = "protected-or-codec-mismatch";
  if (find(d.extensions, r.atomBytes, cc("sinf"), protectedAtom)) return false;
  for (uint32_t i = 0; i < caps::kCodecCount; ++i) {
    if (caps::kCodecs[i].id == info->id) continue;
    if (find(d.extensions, r.atomBytes, caps::kCodecs[i].configAtom, protectedAtom)) return false;
  }
  Atom colr;
  if (find(d.extensions, r.atomBytes, cc("colr"), colr)) {
    if (!unique(d.extensions, r.atomBytes, cc("colr"), colr) || colr.size < 10) return false;
    if (vtwire::be32(colr.body) == cc("nclx")) {
      if (colr.size != 11) return false;
      if ((colr.body[10] & 0x80u) && !(parsed.s.color & (1u << 29))) {
        const uint32_t prim16 = vtwire::be16(colr.body + 4);
        const uint32_t xfer16 = vtwire::be16(colr.body + 6);
        const uint32_t mat16 = vtwire::be16(colr.body + 8);
        const uint32_t prim = prim16 <= 255u ? prim16 : 2u;
        const uint32_t xfer = xfer16 <= 255u ? xfer16 : 2u;
        const uint32_t mat = mat16 <= 255u ? mat16 : 2u;
        parsed.s.color = mat | (xfer << 8) | (prim << 16) | (1u << 24) | (1u << 25) | (5u << 26) | (1u << 29);
      }
    }
  }
  r.decision = "accept";
  return true;
}
__attribute__((noinline)) inline bool formatUnstored(const vtwire::ImageDescription &d, FormatReport *report) {
  codec::Config *parsed = new codec::Config();
  if (!parsed) return false;
  const bool ok = formatParsed(d, report, *parsed);
  delete parsed;
  return ok;
}
inline bool format(const vtwire::ImageDescription &d, FormatReport *report = nullptr, codec::Config *config = nullptr) {
  return config ? formatParsed(d, report, *config) : formatUnstored(d, report);
}
inline bool formatRequest(const uint8_t *m, uint32_t n, FormatReport &r, codec::Config *config = nullptr) {
  using namespace vtwire;
  r = FormatReport{};
  r.decision = "message-layout";
  if (!message(m, n)) return false;
  Param p;
  r.decision = "missing-fds";
  if (!param(m, n, cc(",fds"), p)) return false;
  r.parameterType = p.type; r.bytes = p.size;
  if (p.size >= 4) r.declared = be32(p.value);
  r.decision = "fds-type";
  if (p.type != cc("=fds")) return false;
  ImageDescription d;
  r.decision = "image-description";
  if (!imageDescription(p.value, p.size, d)) return false;
  r.codec = d.codec; r.width = d.width; r.height = d.height; r.extensionBytes = d.extensionsSize;
  r.decision = "declared-size";
  if (r.declared != p.size) return false;
  return format(d, &r, config);
}
inline bool extent(uint64_t offset, uint64_t stride, uint64_t rows, uint64_t width, uint64_t size) {
  return rows && width && stride >= width && offset <= size && width <= size - offset && rows - 1 <= (size - offset - width) / stride;
}
inline bool layout(const native::Layout &l, uint64_t length) {
  const caps::CodecCaps *info = caps::findByFourcc(l.codec);
  if (!info || !caps::is10BitPixelFormatSupported(info->id, l.bitdepth) ||
      !caps::dimensionsSupported(l.width, l.height) ||
      !caps::codedDimensionsSupported(l.codedWidth, l.codedHeight)) return false;
  const bool ten = l.bitdepth == 10;
  const uint32_t sampleBytes = ten ? 2 : 1;
  const uint32_t expectedStride = ((l.codedWidth * sampleBytes + (ten ? 255 : 127)) & ~(ten ? 255u : 127u));
  return l.codedWidth >= l.width && l.codedHeight >= l.height &&
    !((l.codedWidth | l.codedHeight | l.cropLeft | l.cropTop) & 1) &&
    l.cropLeft <= l.codedWidth - l.width && l.cropTop <= l.codedHeight - l.height &&
    l.stride == expectedStride && l.scanlines == ((l.codedHeight + 31) & ~31u) &&
    uint64_t(l.yOffset) == uint64_t(l.cropTop) * l.stride + uint64_t(l.cropLeft) * sampleBytes &&
    uint64_t(l.uvOffset) == uint64_t(l.stride) * l.scanlines + uint64_t(l.cropTop / 2) * l.stride + uint64_t(l.cropLeft) * sampleBytes &&
    l.bytes <= length && l.bytes <= kMaxSurfaceBytes &&
    (ten ? (l.format == vtwire::cc("x420") || l.format == vtwire::cc("xf20"))
         : (l.format == vtwire::cc("420v") || l.format == vtwire::cc("420f"))) &&
    !(l.yOffset & (sampleBytes - 1)) && !(l.uvOffset & (sampleBytes - 1)) &&
    extent(l.yOffset, l.stride, l.height, uint64_t(l.width) * sampleBytes, l.bytes) &&
    extent(l.uvOffset, l.stride, l.height / 2, uint64_t(l.width) * sampleBytes, l.bytes) &&
    uint64_t(l.yOffset) + uint64_t(l.height - 1) * l.stride + uint64_t(l.width) * sampleBytes <= l.uvOffset;
}
struct Plane { uint64_t width = 0, height = 0, offset = 0, stride = 0; uint32_t nonlinear = 0; };
struct Surface {
  uint64_t size = 0; uint32_t id = 0, format = 0, planes = 0; Plane plane[2];
};
inline bool placement(const Surface &s, uint32_t format, uint32_t pictureWidth, uint32_t pictureHeight, const Placement &at) {
  const bool ten = format == vtwire::cc("x420") || format == vtwire::cc("xf20");
  const bool canvasTen = s.format == vtwire::cc("x420") || s.format == vtwire::cc("xf20");
  const bool canvasEight = s.format == vtwire::cc("420v") || s.format == vtwire::cc("420f");
  if ((!ten && format != vtwire::cc("420v") && format != vtwire::cc("420f")) || !(ten ? canvasTen : canvasEight) || s.planes != 2 ||
      !s.size || s.size > kMaxCanvasBytes || !at.width || !at.height || ((at.x | at.y | at.dx | at.dy) & 1) ||
      at.x > pictureWidth || at.width > pictureWidth - at.x || at.y > pictureHeight || at.height > pictureHeight - at.y)
    return false;
  const uint64_t bytes = ten ? 2 : 1, chromaWidth = (at.width + 1) / 2, chromaHeight = (at.height + 1) / 2;
  const Plane &luma = s.plane[0], &chroma = s.plane[1];
  return !luma.nonlinear && !chroma.nonlinear && luma.offset <= s.size && luma.stride <= s.size &&
    chroma.offset <= s.size && chroma.stride <= s.size && uint64_t(at.dx) + at.width <= luma.width &&
    uint64_t(at.dy) + at.height <= luma.height && at.dx / 2 + chromaWidth <= chroma.width &&
    at.dy / 2 + chromaHeight <= chroma.height && !((luma.offset | luma.stride | chroma.offset | chroma.stride) & (bytes - 1)) &&
    extent(luma.offset + at.dy * luma.stride + at.dx * bytes, luma.stride, at.height, at.width * bytes, s.size) &&
    extent(chroma.offset + at.dy / 2 * chroma.stride + at.dx * bytes, chroma.stride, chromaHeight, chromaWidth * 2 * bytes, s.size);
}
inline bool surface(const Surface &s, uint32_t width = 320, uint32_t height = 240, uint32_t format = vtwire::cc("420v")) {
  const bool ten = format == vtwire::cc("x420") || format == vtwire::cc("xf20");
  const uint64_t rowBytes = uint64_t(width) * (ten ? 2 : 1);
  const uint32_t maxPlaneW = width + 128u;
  const uint32_t maxPlaneH = (height + 95u) & ~31u;
  return (ten || format == vtwire::cc("420v") || format == vtwire::cc("420f")) && caps::dimensionsSupported(width, height) &&
    s.size && s.size <= kMaxSurfaceBytes && s.format == format && s.planes == 2 &&
    s.plane[0].width >= width && s.plane[0].width <= maxPlaneW && !(s.plane[0].width & 1u) &&
    s.plane[0].height >= height && s.plane[0].height <= maxPlaneH && !(s.plane[0].height & 1u) &&
    s.plane[1].width == s.plane[0].width / 2 && s.plane[1].height == s.plane[0].height / 2 &&
    !s.plane[0].nonlinear && !s.plane[1].nonlinear &&
    !(s.plane[0].offset & (ten ? 1u : 0u)) && !(s.plane[1].offset & (ten ? 1u : 0u)) &&
    !(s.plane[0].stride & (ten ? 1u : 0u)) && !(s.plane[1].stride & (ten ? 1u : 0u)) &&
    extent(s.plane[0].offset, s.plane[0].stride, height, rowBytes, s.size) && extent(s.plane[1].offset, s.plane[1].stride, height / 2, rowBytes, s.size) &&
    s.plane[1].offset >= s.plane[0].offset + uint64_t(height - 1) * s.plane[0].stride + rowBytes;
}
// Zero-copy admission: VPU writes linear NV12/P010 directly into IOSurface
// backing pages via SMMU L1[1] only when format, crop, stride, UV offset, and
// 4 KiB plane boundary match identically.
inline zerocopy::DirectPlan zeroCopyPlan(const native::Layout &l, const Surface &s, uint64_t allocOffset = 0,
                                         uint32_t maxSlotBytes = 0) {
  zerocopy::DirectPlan p;
  const bool fmtOk = l.format == vtwire::cc("420v") || l.format == vtwire::cc("420f") ||
                     l.format == vtwire::cc("x420") || l.format == vtwire::cc("xf20");
  if (!fmtOk || s.format != l.format || s.planes != 2 || s.plane[0].nonlinear || s.plane[1].nonlinear) {
    p.refused = "format";
    return p;
  }
  if (l.cropLeft != 0 || l.cropTop != 0 || l.yOffset != 0) {
    p.refused = "crop-origin";
    return p;
  }
  if (!l.bytes || (l.bytes & 4095u) || (maxSlotBytes && l.bytes > maxSlotBytes) || !layout(l, l.bytes) ||
      s.size > kMaxSurfaceBytes) {
    p.refused = "geometry";
    return p;
  }
  if (allocOffset & 4095ull) {
    p.refused = "alloc-offset-unaligned";
    return p;
  }
  const uint64_t p0Off = s.plane[0].offset;
  if (p0Off & 4095ull) {
    p.refused = "plane-0-not-on-4KiB";
    return p;
  }
  if (s.plane[0].stride != l.stride || s.plane[1].stride != l.stride) {
    p.refused = "stride";
    return p;
  }
  if (s.plane[1].offset < p0Off || (s.plane[1].offset - p0Off) != l.uvOffset) {
    p.refused = "uv-offset";
    return p;
  }
  const uint64_t picture = uint64_t(l.stride) * l.scanlines + uint64_t(l.stride) * (l.scanlines / 2u);
  if (s.size < p0Off || (s.size - p0Off) < picture) {
    p.refused = "short";
    return p;
  }
  if ((s.size - p0Off) / 4096ull < l.bytes / 4096u) {
    p.refused = "partial-last-frame";
    return p;
  }
  if (!surface(s, l.width, l.height, l.format)) {
    p.refused = "geometry";
    return p;
  }
  p.offset = allocOffset + p0Off;
  p.pages = l.bytes / 4096u;
  return p;
}
inline bool zeroCopyCompatible(const native::Layout &l, const Surface &s, uint64_t allocOffset = 0, uint32_t maxSlotBytes = 0) {
  return zeroCopyPlan(l, s, allocOffset, maxSlotBytes).ok();
}
struct RejectedFrame { int64_t token = 0; int error = 0; };
struct RejectedFrames {
  static constexpr unsigned Capacity = 8;
  RejectedFrame frames[Capacity];
  unsigned head = 0, count = 0;
  bool push(int64_t token, int error) {
    if (!error || count == Capacity) return false;
    frames[(head + count) % Capacity] = {token, error}; ++count; return true;
  }
  bool pop(RejectedFrame &frame) {
    if (!count) return false;
    frame = frames[head]; head = (head + 1) % Capacity; --count; return true;
  }
};
// Reassembles macOS 27.3 FlagFragment (0x10) guest dfrm/dtil messages whose
// serialized =sbf sample buffer exceeds the 2 MiB single-message limit.
struct FragmentAssembler {
  static constexpr uint32_t kMaxMetaBytes = 64u << 10;
  static constexpr uint32_t kMaxChunks = 16u;
  uint8_t *buf = nullptr;
  uint32_t cap = 0, sbfParaOff = 0, sbfLen = 0, chunks = 0;
  uint8_t uuid[16] = {};
  uint32_t type = 0;
  bool inProgress = false;

  bool active() const { return inProgress; }
  uint32_t totalBytes() const { return inProgress ? (sbfParaOff + 16u + sbfLen) : 0u; }

  template <class FreeFn>
  void reset(FreeFn &&freeFn) {
    if (buf) freeFn(buf, cap);
    buf = nullptr;
    cap = sbfParaOff = sbfLen = chunks = type = 0;
    memset(uuid, 0, sizeof uuid);
    inProgress = false;
  }

  template <class AllocFn, class FreeFn>
  bool reserve(uint32_t need, AllocFn &&allocFn, FreeFn &&freeFn) {
    if (need > kMaxMessageBytes) return false;
    if (need <= cap) return true;
    uint32_t next = cap ? cap : (need < (4u << 20) ? (need * 2u < 4096u ? 4096u : need * 2u) : (4u << 20));
    while (next < need) {
      if (next >= kMaxMessageBytes / 2u) { next = kMaxMessageBytes; break; }
      next <<= 1;
    }
    if (next > kMaxMessageBytes) next = kMaxMessageBytes;
    uint8_t *nb = static_cast<uint8_t *>(allocFn(next));
    if (!nb) return false;
    if (buf) {
      const uint32_t used = sbfParaOff + 16u + sbfLen;
      if (used) memcpy(nb, buf, used);
      freeFn(buf, cap);
    }
    buf = nb;
    cap = next;
    return true;
  }

  // Feed a chunk (isFinal == false for FlagFragment, true for final chunk).
  // Returns 0 on success, -12909 on protocol violation, -12904 on OOM.
  template <class AllocFn, class FreeFn>
  int push(const uint8_t *m, uint32_t n, bool isFinal, AllocFn &&allocFn, FreeFn &&freeFn) {
    vtwire::Header hdr;
    if (!m || n < vtwire::HeaderBytes || n > kMaxMessageBytes || !message(m, n) ||
        !vtwire::header(m, n, hdr) || (hdr.type != vtwire::cc("dfrm") && hdr.type != vtwire::cc("dtil")) ||
        (inProgress && hdr.type != type)) {
      reset(freeFn);
      return -12909;
    }
    if (!inProgress) {
      if (isFinal) return -12909;
      const uint8_t *at = m + vtwire::HeaderBytes, *end = m + n;
      vtwire::Atom a;
      uint32_t metaBytes = 0;
      const uint8_t *sbfPtr = nullptr;
      uint32_t sbfSlice = 0;
      while (vtwire::next(at, end, a)) {
        const uint32_t key = vtwire::be32(a.body);
        const uint32_t valType = vtwire::be32(a.body + 4);
        if (key == vtwire::cc(",sbf")) {
          if (valType != vtwire::cc("=sbf") || a.size <= 8u) { reset(freeFn); return -12909; }
          sbfPtr = a.body + 8;
          sbfSlice = a.size - 8u;
        } else {
          const uint32_t atomTotal = a.size + 8u;
          if (atomTotal > kMaxMetaBytes - metaBytes) { reset(freeFn); return -12909; }
          metaBytes += atomTotal;
        }
      }
      if (!metaBytes && !sbfSlice) { reset(freeFn); return -12909; }
      const uint32_t paraOff = vtwire::HeaderBytes + metaBytes;
      if (sbfSlice > kMaxMessageBytes - paraOff - 16u) { reset(freeFn); return -12909; }
      const uint32_t need = paraOff + 16u + sbfSlice;
      if (!reserve(need, allocFn, freeFn)) { reset(freeFn); return -12904; }
      memcpy(buf, m, vtwire::HeaderBytes);
      uint32_t dstOff = vtwire::HeaderBytes;
      at = m + vtwire::HeaderBytes;
      while (vtwire::next(at, end, a)) {
        if (vtwire::be32(a.body) == vtwire::cc(",sbf")) continue;
        const uint32_t atomTotal = a.size + 8u;
        memcpy(buf + dstOff, a.body - 8, atomTotal);
        dstOff += atomTotal;
      }
      sbfParaOff = paraOff;
      memset(buf + sbfParaOff, 0, 16u);
      if (sbfPtr && sbfSlice) memcpy(buf + sbfParaOff + 16u, sbfPtr, sbfSlice);
      sbfLen = sbfSlice;
      memcpy(uuid, hdr.uuid, 16u);
      type = hdr.type;
      chunks = 1;
      inProgress = true;
      return 0;
    }

    if (chunks >= kMaxChunks || memcmp(uuid, hdr.uuid, 16u) != 0) { reset(freeFn); return -12909; }
    const uint8_t *at = m + vtwire::HeaderBytes, *end = m + n;
    vtwire::Atom a;
    const uint8_t *sbfPtr = nullptr;
    uint32_t sbfSlice = 0;
    while (vtwire::next(at, end, a)) {
      if (vtwire::be32(a.body) != vtwire::cc(",sbf") ||
          vtwire::be32(a.body + 4) != vtwire::cc("=sbf") || a.size <= 8u) {
        reset(freeFn);
        return -12909;
      }
      sbfPtr = a.body + 8;
      sbfSlice = a.size - 8u;
    }
    if (!sbfPtr || !sbfSlice) {
      if (!isFinal || !sbfLen) { reset(freeFn); return -12909; }
    }
    const uint32_t prefix = sbfParaOff + 16u;
    if (sbfSlice) {
      if (sbfSlice > kMaxMessageBytes - prefix - sbfLen) { reset(freeFn); return -12909; }
      const uint32_t need = prefix + sbfLen + sbfSlice;
      if (!reserve(need, allocFn, freeFn)) { reset(freeFn); return -12904; }
      memcpy(buf + prefix + sbfLen, sbfPtr, sbfSlice);
      sbfLen += sbfSlice;
    }
    ++chunks;
    if (isFinal) {
      if (!sbfLen) { reset(freeFn); return -12909; }
      memcpy(buf, m, vtwire::HeaderBytes);
      vtwire::put32(buf + sbfParaOff + 0u, 16u + sbfLen);
      vtwire::put32(buf + sbfParaOff + 4u, vtwire::cc("para"));
      vtwire::put32(buf + sbfParaOff + 8u, vtwire::cc(",sbf"));
      vtwire::put32(buf + sbfParaOff + 12u, vtwire::cc("=sbf"));
      if (!message(buf, prefix + sbfLen)) { reset(freeFn); return -12909; }
    }
    return 0;
  }
};
} }
