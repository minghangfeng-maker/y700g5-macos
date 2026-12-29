// SPDX-License-Identifier: GPL-2.0-only
// BALDUR (SM8850P / Kaanapali) Iris VPU 4.0 decoder buffer sizing & geometry calculations
// (AVC, HEVC 8/10-bit, VP9 8/10-bit, AV1 8/10-bit).
// Ported directly from Linux mainline drivers/media/platform/qcom/iris/iris_vpu_buffer.{c,h}
// with Kaanapali VPU 4.0 patches (tb323fu-linux):
//   0085: AV1 VPU 4.0 persist (SIZE_AV1D_ARP=9728 + SIZE_AV1D_METADATA=512 per pic),
//         AV1 line buffer, BUF_PARTIAL enabled in vpu4x dispatch table
//   0086: Kaanapali platform data (num_vpp_pipe = 2)
//   0087: VPU 4.0 HEVC line buffer formula (hfi_vpu4x_buffer_line_h265d)
//   0111: 10-bit P010 doubled size_dpb_opb() for HEVC & VP9 VPU 4.0 line buffers
#pragma once
#include <stdint.h>
#include "BaldurVideoCaps.h"

namespace baldurvideo {
namespace session {

struct CodecGeometry {
  static constexpr unsigned ScratchSlots = 5u;
  static constexpr unsigned kNumVppPipes = caps::kNumVppPipes; // 2 VPP pipes on SM8850P VPU 4.0
  static_assert(kNumVppPipes == 2u, "VPU 4.0 geometry must use 2 VPP pipes");

  // Authoritative Linux iris_vpu_buffer.h VPU 4.0 constants
  static constexpr uint64_t kDmaAlign = 256u;
  static constexpr uint64_t kNumHwPicBuf = 32u;
  static constexpr uint64_t kHdr10HistExtradata = 4096u;
  static constexpr uint64_t kSizeArp = 9728u; // SIZE_H265D_ARP / SIZE_AV1D_ARP
  static constexpr uint64_t kFeLftCtrlLines = 4u;
  static constexpr uint64_t kFeLftDbDataLines = 2u;
  static constexpr uint64_t kFeLftLrDataLines = 4u;
  static constexpr uint64_t kFeTopCtrlLines = 3u;
  static constexpr uint64_t kFeTopDataLumaLines = 2u;
  static constexpr uint64_t kFeTopDataChromaLines = 3u;

  caps::CodecId codec = caps::CodecId::Avc;
  uint32_t width = 0, height = 0, bitDepth = 8;
  uint32_t stride = 0, scanlines = 0;
  uint32_t uvOffset = 0, raw = 0, dpb = 0, input = 0, persist = 0;
  uint32_t bin = 0, comvPerPicture = 0, comvFixed = 0, nonComv = 0, line = 0, partial = 0;

  static constexpr uint64_t align(uint64_t x, uint64_t n) { return ((x + n - 1u) / n) * n; }
  static constexpr uint64_t ceilDiv(uint64_t x, uint64_t n) { return (x + n - 1u) / n; }
  static constexpr uint64_t numLcu(uint64_t w, uint64_t h, uint64_t lcu) { return ceilDiv(w, lcu) * ceilDiv(h, lcu); }
  static constexpr uint64_t max64(uint64_t a, uint64_t b) { return a > b ? a : b; }
  static constexpr uint64_t min64(uint64_t a, uint64_t b) { return a < b ? a : b; }
  static constexpr uint64_t max3(uint64_t a, uint64_t b, uint64_t c) { return max64(a, max64(b, c)); }

  static constexpr uint64_t sizeVpssLb(uint64_t w, uint64_t h) {
    uint64_t top = align(align(w, 32u) / 32u * 256u, 256u) + 31u * 256u;
    if (top < 32u * align(h, 8u)) top = 32u * align(h, 8u);
    const uint64_t llb = align((align(h, 8u) / 2u) * 64u, 32u);
    return 2u * top + 2u * llb;
  }

  // Patch 0111: size_dpb_opb() doubled for 10-bit P010 output samples.
  static constexpr uint64_t sizeDpbOpb(uint64_t h, uint64_t lcuSize, bool tenBit) {
    const uint64_t maxTileHeight = ceilDiv(h, lcuSize) * lcuSize + 8u;
    uint64_t dpbOpb = 3u * ((maxTileHeight >> 3) * kDmaAlign);
    if (tenBit) dpbOpb *= 2u;
    return align(dpbOpb, kDmaAlign) * 2u; // 2 = luma + chroma planes
  }

  // Patch 0087 + Patch 0111: hfi_vpu4x_buffer_line_h265d().
  static constexpr uint64_t calcVpu4xLineHevc(uint64_t w, uint64_t h, bool isOpb,
                                              uint64_t pipes, bool tenBit) {
    const uint64_t lcuSize = 16u;
    const uint64_t lcuRows = ceilDiv(h, lcuSize);
    const uint64_t numLcuPerPipe = (lcuRows / pipes) + (lcuRows % pipes);

    uint64_t feLeftLb = align(kDmaAlign * numLcuPerPipe, kDmaAlign) * kFeLftCtrlLines;
    feLeftLb += align(kDmaAlign * 2u * numLcuPerPipe, kDmaAlign) * kFeLftDbDataLines;
    feLeftLb += align(kDmaAlign * numLcuPerPipe, kDmaAlign);
    feLeftLb += align(kDmaAlign * 2u * numLcuPerPipe, kDmaAlign);
    feLeftLb += align(kDmaAlign * 8u * numLcuPerPipe, kDmaAlign) * kFeLftLrDataLines;

    const uint64_t dpbObp = isOpb ? (sizeDpbOpb(h, lcuSize, tenBit) * pipes) : 0u;

    const uint64_t seLeftLb = max3(
      (align(h, 16u) >> 3) * 16u,
      (align(h, 32u) >> 3) * 16u,
      (align(h, 64u) >> 3) * 16u);

    const uint64_t vspLeftLb = align(ceilDiv(h, 64u) * 128u, kDmaAlign);

    const uint64_t lcuCols = ceilDiv(w, lcuSize);
    uint64_t topLb = align(kDmaAlign * lcuCols, kDmaAlign) * kFeTopCtrlLines;
    topLb += align(kDmaAlign * 2u * lcuCols, kDmaAlign) * kFeTopDataLumaLines;
    topLb += align(kDmaAlign * 2u * (lcuCols + 1u), kDmaAlign) * kFeTopDataChromaLines;
    topLb += align(align(w, 64u) * 2u, kDmaAlign);
    topLb += align(align(w, 64u) * 6u, kDmaAlign);
    topLb += ((w + 63u) >> 6) * 128u; // size_h265d_lb_vsp_top

    const uint64_t qpSize = ceilDiv(w, 64u) * ceilDiv(h, 64u) * 128u; // size_h265d_qp

    return ((align(dpbObp, kDmaAlign) + align(seLeftLb, kDmaAlign) +
             align(vspLeftLb, kDmaAlign)) * pipes) +
           align(feLeftLb, kDmaAlign) + align(topLb, kDmaAlign) + align(qpSize, kDmaAlign);
  }

  // Linux mainline hfi_vpu4x_buffer_line_vp9d() + Patch 0111 (10-bit size_dpb_opb).
  static constexpr uint64_t calcVpu4xLineVp9(uint64_t w, uint64_t h, bool isOpb,
                                             uint64_t pipes, bool tenBit) {
    const uint64_t lcuSize = 64u;
    const uint64_t w64 = align(align(w, 8u), 64u);
    const uint64_t vspTop = ((w64 >> 6) * 64u * 8u) + 256u;
    const uint64_t seTopCtrl = ((w + 15u) >> 4) * 64u;
    const uint64_t peTop = max3(ceilDiv(w, 16u) * 96u, ceilDiv(w, 32u) * 192u, ceilDiv(w, 64u) * 384u);

    uint64_t vp9TopLb = align(vspTop, kDmaAlign) + align(seTopCtrl, kDmaAlign) + peTop;
    vp9TopLb = align(vp9TopLb, kDmaAlign);
    vp9TopLb += align(kDmaAlign * ceilDiv(w, lcuSize), kDmaAlign) * kFeTopCtrlLines;
    vp9TopLb += align(kDmaAlign * 8u * ceilDiv(w, lcuSize), kDmaAlign) *
                (kFeTopDataLumaLines + kFeTopDataChromaLines);

    const uint64_t lcuRows = ceilDiv(h, lcuSize);
    const uint64_t numLcuPerPipe = (lcuRows / pipes) + (lcuRows % pipes);
    uint64_t vp9FeLeftLb = align(kDmaAlign * numLcuPerPipe, kDmaAlign) * kFeLftCtrlLines;
    vp9FeLeftLb += align(kDmaAlign * 8u * numLcuPerPipe, kDmaAlign) * kFeLftDbDataLines;
    vp9FeLeftLb += align(kDmaAlign * 3u * numLcuPerPipe, kDmaAlign);
    vp9FeLeftLb += align(kDmaAlign * 4u * numLcuPerPipe, kDmaAlign);
    vp9FeLeftLb += align(kDmaAlign * 24u * numLcuPerPipe, kDmaAlign) * kFeLftLrDataLines;
    vp9FeLeftLb *= pipes;

    const uint64_t seLeftCtrl = max3(((h + 15u) >> 4) * 16u, ((h + 31u) >> 5) * 16u, ((h + 63u) >> 6) * 16u);
    const uint64_t vp9SeLeftLb = align(seLeftCtrl, kDmaAlign);
    const uint64_t dpbOpb = sizeDpbOpb(h, lcuSize, tenBit);
    const uint64_t vp9dQp = align(ceilDiv(w, 64u) * ceilDiv(h, 64u) * 128u, kDmaAlign);

    const uint64_t lbSize = vp9TopLb + vp9FeLeftLb + (vp9SeLeftLb * pipes) + (dpbOpb * pipes) + vp9dQp;
    const uint64_t dpbObpSize = isOpb ? (sizeDpbOpb(h, lcuSize, tenBit) * pipes) : 0u;
    return lbSize + dpbObpSize;
  }

  // iris_dec_bitstream_buffer_size() floored to >= 8 MiB.
  static uint64_t calcInputBytes(caps::CodecId id, uint64_t w, uint64_t h) {
    const uint64_t mbs4k = ceilDiv(4096u, 16u) * ceilDiv(2304u, 16u); // 36864
    const uint64_t mbpf = ceilDiv(w, 16u) * ceilDiv(h, 16u);
    uint64_t baseMbs = mbs4k;
    uint64_t divFactor = 2u;
    if (mbpf > mbs4k) {
      divFactor = 4u;
      baseMbs = caps::kMaxMbpf;
    } else if (id == caps::CodecId::Vp9) {
      divFactor = 1u;
    }
    const uint64_t linuxSize = align((baseMbs * 256u * 3u / 2u) / divFactor, 4096u);
    constexpr uint64_t kFloorAu = 8u << 20;
    return linuxSize < kFloorAu ? kFloorAu : linuxSize;
  }

  // VPU 4.0 persistent buffer sizes (Linux mainline + patches 0085, 0087, 0111):
  //   AVC:  0x79a00  (498,176 B)    — hfi_buffer_persist_h264d() (SLIST + 66 DISPLAY + 32 SEI)
  //   HEVC: 0xb3100  (733,440 B)    — hfi_vpu4x_buffer_persist_h265d(0)
  //   VP9:  18,190,080 B            — max(vpu35, hfi_vpu4x_buffer_persist_vp9d())
  //   AV1:  2,021,376 B (0x1ed800)  — hfi_vpu4x_buffer_persist_av1d(0,0,0,0) w/ ARP 9728 + META 512
  static constexpr uint64_t calcPersistBytes(caps::CodecId id) {
    switch (id) {
    case caps::CodecId::Avc:
      return align(512u * (256u + 32u) + 3328u * 66u +
                   kNumHwPicBuf * 4096u, kDmaAlign); // 0x79a00 (498,176 B)
    case caps::CodecId::Hevc:
      return align(1024u * (80u + 20u) + 48u * 3072u + (128u * 32u + 1u) * 4u +
                   kNumHwPicBuf * (4096u + kSizeArp + 768u), kDmaAlign); // 0xb3100 (733,440 B)
    case caps::CodecId::Vp9: {
      const uint64_t vp9Comv = ((8192u + 63u) >> 6) * ((4320u + 63u) >> 6) * 8u * 8u * 2u * 8u;
      const uint64_t cceTileOffset = align(32u * 4u * 4u, 32u);
      const uint64_t vpu35 =
        align(36u * 3840u, kDmaAlign) + align(vp9Comv, kDmaAlign) +
        align(34u, kDmaAlign) + align(3u * 128u, kDmaAlign) +
        align(32u * cceTileOffset, kDmaAlign) + align(32u * 6144u, kDmaAlign) +
        kHdr10HistExtradata;
      const uint64_t vpu4x =
        align(36u * 3840u, kDmaAlign) + align(vp9Comv, kDmaAlign) * 2u +
        align(34u, kDmaAlign) + align(3u * 128u, kDmaAlign) +
        align(32u * cceTileOffset, kDmaAlign) + align(32u * 6400u, kDmaAlign) +
        kHdr10HistExtradata;
      return max64(vpu35, vpu4x);
    }
    case caps::CodecId::Av1: {
      // Patch 0085: hfi_vpu4x_buffer_persist_av1d(0, 0, 0, 0)
      const uint64_t seqHdr = 768u * 2u + 512u;
      const uint64_t perPic = 16u * (65536u + 3328u + kSizeArp + 512u);
      const uint64_t frameHdr = 16u * (1280u + 2u * 22784u);
      return align(seqHdr + perPic + frameHdr + kHdr10HistExtradata, kDmaAlign);
    }
    default:
      return 0u;
    }
  }

  static uint64_t calcAv1Ibc(uint64_t w, uint64_t h) {
    const uint64_t halfH = (h + 1u) >> 1;
    const uint64_t ibc8 =
      align(align(w, 128u) * align(h, 32u), 4096u) +
      align(align(w, 128u) * align(halfH, 32u), 4096u) +
      align(align(ceilDiv(w, 32u), 64u) * align(ceilDiv(h, 8u), 16u), 4096u) +
      align(align(ceilDiv((w + 1u) >> 1, 16u), 64u) * align(ceilDiv(halfH, 8u), 16u), 4096u);

    const uint64_t yStride10 = align(align(w, 192u) * 4u / 3u, 256u);
    const uint64_t ibc10 =
      align(yStride10 * align(h, 16u), 4096u) +
      align(yStride10 * align(halfH, 16u), 4096u) +
      align(align(ceilDiv(w, 48u), 64u) * align(ceilDiv(h, 4u), 16u), 4096u) +
      align(align(ceilDiv((w + 1u) >> 1, 24u), 64u) * align(ceilDiv(halfH, 4u), 16u), 4096u);

    return align(max64(ibc8, ibc10), kDmaAlign);
  }

  bool configure(caps::CodecId id, uint32_t w, uint32_t h, uint32_t depth = 8u) {
    *this = CodecGeometry{};
    if (!w || !h || (w & 1u) || (h & 1u) || !caps::codedDimensionsSupported(w, h) ||
        !caps::is10BitPixelFormatSupported(id, depth))
      return false;

    const bool tenBit = (depth == 10u);
    const uint64_t sw = align(uint64_t(w) * (tenBit ? 2u : 1u), tenBit ? 256u : 128u);
    const uint64_t sh = align(h, 32u);
    const uint64_t halfH = ceilDiv(h, 2u);
    const uint64_t ySize = sw * sh;
    const uint64_t rawSize = align(ySize + sw * align(halfH, 16u), 4096u);

    uint64_t dpbSize = 0;
    if (!tenBit) {
      dpbSize =
        align(align(ceilDiv(w, 32u), 64u) * align(ceilDiv(h, 8u), 16u), 4096u) +
        align(align(w, 128u) * align(h, 32u), 4096u) +
        align(align(ceilDiv((w + 1u) >> 1, 16u), 64u) * align(ceilDiv(halfH, 8u), 16u), 4096u) +
        align(align(w, 128u) * align(halfH, 32u), 4096u);
    } else {
      const uint64_t packedStride = align(uint64_t(w) * 4u / 3u, 256u);
      dpbSize =
        align(align(ceilDiv(w, 48u), 64u) * align(ceilDiv(h, 4u), 16u), 4096u) +
        align(packedStride * align(h, 16u), 4096u) +
        align(align(ceilDiv(ceilDiv(w, 2u), 24u), 64u) * align(ceilDiv(halfH, 4u), 16u), 4096u) +
        align(packedStride * align(halfH, 16u), 4096u);
    }

    const uint64_t inSize = calcInputBytes(id, w, h);
    const uint64_t persistSize = calcPersistBytes(id);
    const uint64_t nw = align(w, 16u), nh = align(h, 16u);
    const uint64_t thresholdYuv = (1280ull * 736ull * 3ull) >> 1;
    const uint64_t yuv16 = (nw * nh * 3ull) >> 1;
    const uint64_t binYuv = yuv16 <= thresholdYuv ? thresholdYuv : yuv16;

    uint64_t binSize = 0, comvUnit = 0, comvAdd = 0, nonComvSize = 0, lineSize = 0, partialSize = 0;
    if (id == caps::CodecId::Avc) {
      binSize = (align(binYuv / kNumVppPipes, kDmaAlign) +
                 align((binYuv * 3u) / kNumVppPipes, kDmaAlign)) * kNumVppPipes;
      const uint64_t mbw = ceilDiv(w, 16u), mbh = ceilDiv(h, 16u), halfRows = (mbh + 1u) >> 1;
      comvUnit = align(align(align(mbw << 7, 16u) * halfRows, 64u) << 1, 512u) +
                 align(align(align(mbw << 2, 16u) * halfRows, 64u) << 1, 512u) + 512u;
      comvAdd = 512u;
      const uint64_t slices = ceilDiv(sh, 16u) * 48u;
      const uint64_t cmds = min64(slices, 1800u);
      nonComvSize = align(cmds * 128u, kDmaAlign) + align(min64(cmds * 512u, 1u << 20), kDmaAlign) + 65536u;
      const uint64_t fe =
        align(640u * nw * 3u, kDmaAlign) + align(64u * mbw, kDmaAlign) +
        kNumVppPipes * align(64u * mbh, kDmaAlign) + align(16u * mbw, kDmaAlign) +
        kNumVppPipes * align(16u * mbh, kDmaAlign) + align(384u * mbw, kDmaAlign) +
        align(mbw << 7, kDmaAlign) + 2u * align(nh * 32u, kDmaAlign) +
        align(ceilDiv(w, 64u) * ceilDiv(h, 64u) * 128u, kDmaAlign);
      lineSize = align(align(fe, kDmaAlign) + sizeVpssLb(w, h), kDmaAlign);
    } else if (id == caps::CodecId::Hevc) {
      binSize = (align((binYuv * 2u) / kNumVppPipes, kDmaAlign) * 2u) * kNumVppPipes;
      comvUnit = align(ceilDiv(w, 16u) * ceilDiv(h, 16u) * 256u, 512u);
      comvAdd = 512u;
      const uint64_t cells = (align(w, 64u) / 16u) * (align(h, 64u) / 16u);
      const uint64_t cmds = min64(align(cells * 32u, kDmaAlign), 3601u);
      nonComvSize = align(cmds * 128u, kDmaAlign) + align(min64(align(cmds, 4u) * 512u, 1u << 20), kDmaAlign) +
                    align(32u * 20u * 22u * 4u, kDmaAlign) + align(4u * cells, kDmaAlign) +
                    align(32u * 2048u, kDmaAlign) + 4096u;
      // VPU 4.0 HEVC line buffer (patches 0087 + 0111, isOpb=true, pipes=2, tenBit).
      lineSize = calcVpu4xLineHevc(w, h, true, kNumVppPipes, tenBit);
    } else if (id == caps::CodecId::Vp9) {
      binSize = (align((binYuv * 1u / 2u * 2u) / kNumVppPipes, kDmaAlign) +
                 align((binYuv * 3u / 2u * 2u) / kNumVppPipes, kDmaAlign)) * kNumVppPipes;
      // VPU 4.0 VP9 line buffer (mainline + patch 0111, isOpb=true, pipes=2, tenBit).
      lineSize = calcVpu4xLineVp9(w, h, true, kNumVppPipes, tenBit);
    } else if (id == caps::CodecId::Av1) {
      binSize = (align((binYuv * 2u) / kNumVppPipes, kDmaAlign) * 2u) * kNumVppPipes;
      comvUnit = 2u * align(max64(numLcu(w, h, 64u) * 512u, numLcu(w, h, 128u) * 2816u), kDmaAlign);
      const uint64_t w128 = align(w, 128u), h128 = align(h, 128u);
      const uint64_t feTopData = w128 * 20u + (w128 / 2u) * 12u * 2u;
      const uint64_t feLeftData =
        32u * (h128 + (h128 / 64u) * 16u) + 16u * (h128 / 2u + (h128 / 64u) * 8u) * 2u +
        24u * (h128 + (h128 / 64u) * 16u) + 24u * (h128 / 2u + (h128 / 64u) * 12u) * 2u +
        24u * (h128 + (h128 / 64u) * 16u) + 16u * (h128 + (h128 / 64u) * 16u) +
        16u * (h128 / 2u + (h128 / 64u) * 12u) * 2u;
      const uint64_t feTopCtrl = 10u * ceilDiv(w, 64u) * 16u;
      const uint64_t feLeftCtrl = 16u * (h128 / 16u + h128 / 64u) + 3u * 16u * (h128 / 64u);
      const uint64_t seTopCtrl = ((uint64_t(w) + 7u) / 8u) * 16u;
      const uint64_t seLeftCtrl = max3(ceilDiv(h, 16u) * 16u, ceilDiv(h, 32u) * 16u, ceilDiv(h, 64u) * 16u);
      const uint64_t peTop = max3(ceilDiv(w, 16u) * 96u, ceilDiv(w, 32u) * 192u, ceilDiv(w, 64u) * 384u);
      const uint64_t vspTop = max64(ceilDiv(w, 64u) * 1280u, ceilDiv(w, 128u) * 2304u);
      const uint64_t reconMeta = (align(h, 8u) / 2u) * 64u;
      const uint64_t qp = ceilDiv(w, 64u) * ceilDiv(h, 64u) * 128u;
      const uint64_t opbwr8 = (ceilDiv(align(w, 128u), 32u) + 63u) * 256u;
      const uint64_t opbwr10 = (ceilDiv(align(w, 256u), 48u) + 63u) * 256u;
      uint64_t lineCore =
        align(feTopData, kDmaAlign) + align(feTopCtrl, kDmaAlign) +
        align(feLeftData, kDmaAlign) * kNumVppPipes + align(feLeftCtrl, kDmaAlign) * kNumVppPipes +
        align(seLeftCtrl, kDmaAlign) * kNumVppPipes + align(seTopCtrl, kDmaAlign) +
        align(peTop, kDmaAlign) + align(vspTop, kDmaAlign) +
        align(reconMeta, kDmaAlign) * 2u + align(qp, kDmaAlign);
      lineCore = align(lineCore + max64(opbwr8, opbwr10), kDmaAlign);
      lineSize = align((lineCore + sizeVpssLb(w, h)) * 2u, kDmaAlign);
    }

    // Patch 0085: keep BUF_PARTIAL (type 5) enabled for VPU 4.0 decoders (sized by hfi_buffer_ibc_av1d).
    partialSize = calcAv1Ibc(w, h);

    if (rawSize > UINT32_MAX || dpbSize > UINT32_MAX || inSize > UINT32_MAX ||
        persistSize > UINT32_MAX || binSize > UINT32_MAX ||
        comvUnit * 20u + comvAdd > UINT32_MAX || nonComvSize > UINT32_MAX ||
        lineSize > UINT32_MAX || partialSize > UINT32_MAX)
      return false;

    codec = id; width = w; height = h; bitDepth = depth;
    stride = uint32_t(sw); scanlines = uint32_t(sh);
    uvOffset = uint32_t(ySize); raw = uint32_t(rawSize); dpb = uint32_t(dpbSize);
    input = uint32_t(inSize); persist = uint32_t(persistSize);
    bin = uint32_t(binSize); comvPerPicture = uint32_t(comvUnit); comvFixed = uint32_t(comvAdd);
    nonComv = uint32_t(nonComvSize); line = uint32_t(lineSize); partial = uint32_t(partialSize);
    return true;
  }

  uint32_t scratchBytes(unsigned slot, unsigned n) const {
    if (!width || !n) return 0u;
    switch (slot) {
    case 0u: return bin;
    case 1u: return comvPerPicture ? (comvPerPicture * n + comvFixed) : 0u;
    case 2u: return nonComv;
    case 3u: return line;
    case 4u: return partial;
    default: return 0u;
    }
  }
};

} // namespace session
} // namespace baldurvideo
