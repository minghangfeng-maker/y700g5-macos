// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P / Kaanapali) Iris VPU 4.0 decoder capability table.
// Derived from Linux drivers/media/platform/qcom/iris/ (iris_platform_kaanapali.h,
// iris_platform_vpu3x.c, iris_platform_sm8550.h, iris_hfi_gen2.c, iris_vpu_buffer.c)
// and tb323fu-linux patches 0085, 0086, 0087, 0111.
// Shared contract between Track A (VPU 4.0 engine) and Track B (VideoToolbox bridge).
#pragma once
#include <stdint.h>

namespace baldurvideo {
namespace caps {

enum class CodecId : uint8_t { Avc = 1, Hevc = 2, Vp9 = 3, Av1 = 4 };

// Kaanapali (SM8850P / Iris VPU 4.0) core & instance capabilities:
//   tb323fu-linux patch 0086 (kaanapali_data):
//     inst_caps = &platform_inst_cap_sm8550
//     num_vpp_pipe = 2 (SM8850P VPU 4.0 has 2 VPP pipes, NOT 4!)
//     max_session_count = 16
//     max_core_mbpf = NUM_MBS_8K * 2
//     max_core_mbps = ((8192 * 4352) / 256) * 60
constexpr uint32_t kMinWidth = 96u;
constexpr uint32_t kMaxWidth = 8192u;
constexpr uint32_t kMinHeight = 96u;
constexpr uint32_t kMaxHeight = 8192u;
constexpr uint32_t kMaxMbpf = 139264u;       // (8192 * 4352) / 256 (NUM_MBS_8K)
constexpr uint32_t kMaxMacroblocksPerSecond = ((8192u * 4352u) / 256u) * 60u;
constexpr uint32_t kNumVppPipes = 2u;

constexpr uint32_t kCodecCount = 4u;

// Zero-copy linear pixel formats supported by Iris VPU 4.0 OPB:
// '420v' (NV12 video range), '420f' (NV12 full range),
// 'x420' (P010 video range), 'xf20' (P010 full range).
constexpr uint32_t kZeroCopyPixelFormats[4] = {
  0x34323076u, // '420v'
  0x34323066u, // '420f'
  0x78343230u, // 'x420'
  0x78663230u, // 'xf20'
};

struct CodecCaps {
  CodecId id;
  uint32_t fourcc;
  uint32_t configAtom;
  uint32_t hfiCodec;         // iris_hfi_gen2_defines.h
  uint32_t maxLevel;         // VT/bitstream level scale
  uint32_t maxBitDepth;
  uint32_t codecAlign;       // iris_hfi_gen2_command.c
  uint32_t defaultMinOutput; // output_min_count() in iris_vpu_buffer.c
  uint8_t profileCount;
  uint32_t profiles[4];
  const char *profileStrs[4];
  const char *fourccStr;
  const char *configAtomStr;
  const char *vtName;
  const char *vtId;
  const char *shortName;
  uint32_t maxWidth, maxHeight, maxMbpf;
  unsigned maxSessions;
};

// Single capability table driving VT inventory, dcap, admission, and VPU 4.0 buffer sizing.
constexpr CodecCaps kCodecs[kCodecCount] = {
  {
    CodecId::Avc,
    0x61766331u, // 'avc1'
    0x61766343u, // 'avcC'
    1u,          // HFI_CODEC_DECODE_AVC
    62u,         // H.264 Level 6.2
    8u,
    16u,
    4u,          // output_min_count() for AVC
    3u,
    {66u, 77u, 100u, 0u},
    {"66", "77", "100", ""},
    "avc1",
    "avcC",
    "BaldurVideo native AVC",
    "org.unixnu.baldur.video.decoder.avc",
    "avc",
    kMaxWidth, kMaxHeight, kMaxMbpf, 16u,
  },
  {
    CodecId::Hevc,
    0x68766331u, // 'hvc1'
    0x68766343u, // 'hvcC'
    3u,          // HFI_CODEC_DECODE_HEVC
    186u,        // HEVC Level 6.2
    10u,
    32u,
    4u,          // output_min_count() for HEVC
    3u,
    {1u, 2u, 3u, 0u},
    {"1", "2", "3", ""},
    "hvc1",
    "hvcC",
    "BaldurVideo native HEVC Main Main10",
    "org.unixnu.baldur.video.decoder.hevc",
    "hevc",
    kMaxWidth, kMaxHeight, kMaxMbpf, 16u,
  },
  {
    CodecId::Vp9,
    0x76703039u, // 'vp09'
    0x76706343u, // 'vpcC'
    5u,          // HFI_CODEC_DECODE_VP9
    52u,         // VP9 Level 5.2 (4096x2176)
    10u,
    16u,
    9u,          // output_min_count() for VP9
    2u,
    {0u, 2u, 0u, 0u},
    {"0", "2", "", ""},
    "vp09",
    "vpcC",
    "BaldurVideo native VP9",
    "org.unixnu.baldur.video.decoder.vp9",
    "vp9",
    4096u, 4096u, 36864u, 6u,
  },
  {
    CodecId::Av1,
    0x61763031u, // 'av01'
    0x61763143u, // 'av1C'
    7u,          // HFI_CODEC_DECODE_AV1
    17u,         // AV1 Level 6.1
    10u,
    16u,
    11u,         // output_min_count() for AV1
    1u,
    {0u, 0u, 0u, 0u},
    {"0", "", "", ""},
    "av01",
    "av1C",
    "BaldurVideo native AV1 Main",
    "org.unixnu.baldur.video.decoder.av1",
    "av1",
    kMaxWidth, kMaxHeight, kMaxMbpf, 16u,
  },
};

// Alias for callers referencing kDecoders / findDecoder alongside kCodecs / findById / findByFourcc.
static constexpr const CodecCaps (&kDecoders)[kCodecCount] = kCodecs;

inline const CodecCaps *findById(CodecId id) {
  for (uint32_t i = 0; i < kCodecCount; ++i)
    if (kCodecs[i].id == id) return &kCodecs[i];
  return nullptr;
}

inline const CodecCaps *findByFourcc(uint32_t fourcc) {
  for (uint32_t i = 0; i < kCodecCount; ++i)
    if (kCodecs[i].fourcc == fourcc) return &kCodecs[i];
  return nullptr;
}

inline const CodecCaps *findDecoder(uint32_t fourcc) {
  return findByFourcc(fourcc);
}

inline uint32_t codedAlignUp(uint32_t value, uint32_t align) {
  return (value + align - 1u) & ~(align - 1u);
}

inline bool dimensionsSupported(uint32_t width, uint32_t height) {
  if (width < kMinWidth || height < kMinHeight || width > kMaxWidth || height > kMaxHeight || ((width | height) & 1u))
    return false;
  const uint64_t mbw = (uint64_t(width) + 15u) / 16u;
  const uint64_t mbh = (uint64_t(height) + 15u) / 16u;
  return mbw * mbh <= kMaxMbpf;
}

inline bool codedDimensionsSupported(uint32_t width, uint32_t height) {
  if (!width || !height || width > kMaxWidth || height > kMaxHeight) return false;
  const uint64_t mbw = (uint64_t(width) + 15u) / 16u;
  const uint64_t mbh = (uint64_t(height) + 15u) / 16u;
  return mbw * mbh <= kMaxMbpf;
}

inline bool dimensionsSupported(const CodecCaps &c, uint32_t width, uint32_t height) {
  return dimensionsSupported(width, height) && width <= c.maxWidth && height <= c.maxHeight &&
         ((uint64_t(width) + 15u) / 16u) * ((uint64_t(height) + 15u) / 16u) <= c.maxMbpf;
}

inline bool codedDimensionsSupported(const CodecCaps &c, uint32_t width, uint32_t height) {
  return codedDimensionsSupported(width, height) && width <= c.maxWidth && height <= c.maxHeight &&
         ((uint64_t(width) + 15u) / 16u) * ((uint64_t(height) + 15u) / 16u) <= c.maxMbpf;
}

inline bool is10BitPixelFormatSupported(CodecId id, uint32_t bitDepth) {
  const CodecCaps *c = findById(id);
  return c && (bitDepth == 8u || (bitDepth == 10u && c->maxBitDepth >= 10u));
}

} // namespace caps
} // namespace baldurvideo
