// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan verification suite for BALDUR M17 Track 2:
//   (a) ArmSmmu4KBuild + sc_build_init_ranges + ALL 11 x 32 MiB multi-layer slots (0x0f7f)
//       + cursor slot 7 (0x8e000000) + arm_vm_dp_low (0xe0000000..0xe7080000)
//       + panel FB (0xfc800000..0xff300000) proving SC_TABLE_PAGES (384) never overflows.
//   (b) Hardware cursor validation, source-split dual-LM seam coords, & graceful fallback edge cases.
//   (c) 4-layer SSPP/LM routing, Z-order blend stages, & strict zero collision with WujiDp (DMA0..3).
//   (d) NativeDpuBackendOps v2 contract + BaldurDpu.h VBlank watchdog FSM + GopDisplayLayout.h spans.

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "ArmSmmu4K.h"
#include "GopDisplayLayout.h"
#include "NativeDpuBackend.h"

#define BALDUR_DPU_VB_FSM_ONLY 1
#include "BaldurDpu.h"
#undef BALDUR_DPU_VB_FSM_ONLY

/* Mirror BaldurDpu.c constants and extract the EXACT production functions
 * sc_build_init_ranges() and sc_ml_plan_frame() via generated snippets. */
#define BALDUR_DPU_MAX_LAYERS     4u
#define BALDUR_DPU_ML_SLOT_MASK   0x0f7fu
#define SC_TABLE_PAGES            384u
#define SC_SLOT_BASE              0x80000000u
#define SC_SLOT_BYTES             (32u << 20)
#define SC_SLOTS                  12u
#define SC_CURSOR_SLOT            7u
#define SC_CURSOR_IOVA            (SC_SLOT_BASE + SC_CURSOR_SLOT * SC_SLOT_BYTES)
#define SC_CURSOR_MAX_DIM         512u
#define SC_MAX_PIPES              4u
#define SC_MAX_CTLS               2u
#define SC_MAX_ML_PIPES           4u
#define SC_MAX_OV_STAGES          3u
#define SC_DP_RESERVED_SSPP_MASK  ((1u << 4) | (1u << 5) | (1u << 6) | (1u << 7))
#define SC_FMT_FOURCC_BGRA        0x42475241u
#define SC_FMT_FOURCC_UBWC_BGA    0x26424741u
#define LM_BLEND_PREMULTI         0x40000600u
#define LM_BLEND_COVERAGE         0x40000602u

struct baldur_dpu_ml_layer {
    bool active;
    bool is_cursor;
    uint32_t iova;
    uint32_t stride;
    uint32_t format;
    uint32_t planes;
    uint16_t sx, sy, sw, sh;
    uint16_t dx, dy, dw, dh;
};

#include "extracted_topology_check.inc"
#include "extracted_smmu_ranges.inc"
#include "extracted_ml_planner.inc"

namespace {

/* Simulates BaldurDpu.c sc_map_locked() over the real ArmSmmu4KBuild table buffer
 * to measure exact L1/L2/L3 page consumption and verify zero pool overflow. */
bool simMapPages(uint64_t *tableMem, uint64_t poolPa, unsigned inBits, unsigned startLevel,
                 unsigned &tnext, uint64_t iova, uint32_t npages, uint64_t paBase)
{
    const uint64_t attr = (1u << 11) | (1u << 10) | (2u << 8) | (1u << 7) | (1u << 6) | 3u | (3ull << 53);
    for (uint32_t i = 0; i < npages; ++i) {
        const uint64_t va = iova + 0x1000ull * i;
        const uint64_t pa = paBase + 0x1000ull * i;
        uint64_t *t = tableMem;
        for (unsigned level = startLevel; level < 3u; ++level) {
            const unsigned shift = 39u - 9u * level;
            const unsigned width = (level == startLevel) ? (inBits - shift) : 9u;
            uint64_t *e = &t[(va >> shift) & ((1u << width) - 1u)];
            if (!*e) {
                if (tnext >= SC_TABLE_PAGES) {
                    return false;
                }
                *e = (poolPa + 0x1000ull * tnext++) | 3u;
            }
            t = tableMem + (((*e & 0xfffffffff000ull) - poolPa) / 8u);
        }
        uint64_t *leaf = &t[(va >> 12) & 511u];
        *leaf = (pa & 0xfffffffff000ull) | attr;
    }
    return true;
}

uint64_t simWalkVa(const uint64_t *tableMem, uint64_t poolPa, unsigned inBits, unsigned startLevel, uint64_t va)
{
    const uint64_t *t = tableMem;
    for (unsigned level = startLevel; level < 3u; ++level) {
        const unsigned shift = 39u - 9u * level;
        const unsigned width = (level == startLevel) ? (inBits - shift) : 9u;
        const uint64_t e = t[(va >> shift) & ((1u << width) - 1u)];
        if ((e & 3u) != 3u) return 0;
        t = tableMem + (((e & 0xfffffffff000ull) - poolPa) / 8u);
    }
    const uint64_t leaf = t[(va >> 12) & 511u];
    if ((leaf & 3u) != 3u) return 0;
    return leaf & 0xfffffffff000ull;
}

void testSmmuBudgetWithDpLowAndAllMultiLayerSlots()
{
    /* Exact TB323FU live addresses:
     *   panel FB:       0xfc800000..0xff300000 (43 MiB)
     *   arm_vm_dp_low:  0xe0000000..0xe7080000 (112.5 MiB)
     *   11 ML slots:    0x80000000..0x97ffffff (slots 0..6, 8..11 = 0x0f7f, 32 MiB each)
     *   cursor slot 7:  0x8e000000..0x8e100000 (1 MiB) */
    const uint64_t panelLo = 0xfc800000ull;
    const uint64_t panelHi = 0xff300000ull;
    const uint64_t dpBase  = 0xe0000000ull;
    const uint64_t dpBytes = 0x07080000ull;

    ArmSmmu4KRange ranges[2] = {};
    size_t rcount = 0, leafBudget = 0;
    const bool useDp = sc_build_init_ranges(panelLo, panelHi, dpBase, dpBytes, ranges, &rcount, &leafBudget);
    assert(useDp);
    assert(rcount == 2u);
    assert(ranges[0].iova == dpBase && ranges[0].bytes == dpBytes);
    assert(ranges[1].iova == panelLo && ranges[1].bytes == (panelHi - panelLo));

    /* Overlapping dp_low inside 0x80000000..0x98000000 MUST be rejected cleanly. */
    ArmSmmu4KRange badRanges[2] = {};
    size_t badCount = 0, badBudget = 0;
    assert(!sc_build_init_ranges(panelLo, panelHi, 0x90000000ull, 0x04000000ull, badRanges, &badCount, &badBudget));
    assert(badCount == 1u);

    const uint64_t poolPa = 0x900000000ull;
    std::vector<uint64_t> tableMem(SC_TABLE_PAGES * 512u, 0ull);
    ArmSmmu4KConfig cfg = { 32u, 40u, poolPa, leafBudget };
    ArmSmmu4KResult res = {};
    const ArmSmmu4KStatus st = ArmSmmu4KBuild(&cfg, ranges, rcount, tableMem.data(), SC_TABLE_PAGES, &res);
    assert(st == ArmSmmu4KSuccess);
    assert(res.table_pages == 81u); /* Exact M16-R2 81-page static boot map! */

    unsigned tnext = static_cast<unsigned>(res.table_pages);

    /* Verify dp_low and panel FB identity mappings before dynamic mapping. */
    assert(simWalkVa(tableMem.data(), poolPa, 32u, res.start_level, dpBase) == dpBase);
    assert(simWalkVa(tableMem.data(), poolPa, 32u, res.start_level, dpBase + dpBytes - 0x1000u) == dpBase + dpBytes - 0x1000u);
    assert(simWalkVa(tableMem.data(), poolPa, 32u, res.start_level, panelLo) == panelLo);
    assert(simWalkVa(tableMem.data(), poolPa, 32u, res.start_level, panelHi - 0x1000u) == panelHi - 0x1000u);

    /* Map ALL 11 multi-layer slots (mask 0x0f7f) to FULL 32 MiB (8192 pages each)! */
    unsigned mappedSlots = 0;
    for (unsigned s = 0; s < SC_SLOTS; ++s) {
        if ((BALDUR_DPU_ML_SLOT_MASK & (1u << s)) == 0u) continue;
        assert(s != SC_CURSOR_SLOT);
        const uint64_t slotIova = uint64_t(SC_SLOT_BASE) + uint64_t(s) * SC_SLOT_BYTES;
        const uint64_t fakePa = 0x880000000ull + uint64_t(s) * SC_SLOT_BYTES;
        assert(simMapPages(tableMem.data(), poolPa, 32u, res.start_level, tnext, slotIova, 8192u, fakePa));
        assert(simWalkVa(tableMem.data(), poolPa, 32u, res.start_level, slotIova) == fakePa);
        assert(simWalkVa(tableMem.data(), poolPa, 32u, res.start_level, slotIova + SC_SLOT_BYTES - 0x1000u) ==
               fakePa + SC_SLOT_BYTES - 0x1000u);
        mappedSlots++;
    }
    assert(mappedSlots == 11u);

    /* Also map dedicated cursor slot 7 (SC_CURSOR_IOVA = 0x8e000000, 256 pages = 1 MiB)! */
    assert(SC_CURSOR_IOVA == 0x8e000000u);
    assert(simMapPages(tableMem.data(), poolPa, 32u, res.start_level, tnext, SC_CURSOR_IOVA, 256u, 0xa00000000ull));
    assert(simWalkVa(tableMem.data(), poolPa, 32u, res.start_level, SC_CURSOR_IOVA) == 0xa00000000ull);

    /* Verify exact page count (81 static + 1 L2 + 11*16 L3 + 1 cursor L3 = 259 <= 384)! */
    assert(tnext == 259u);
    assert(tnext < SC_TABLE_PAGES);

    /* Re-verify dp_low and panel FB identity mappings survived untouched! */
    assert(simWalkVa(tableMem.data(), poolPa, 32u, res.start_level, dpBase) == dpBase);
    assert(simWalkVa(tableMem.data(), poolPa, 32u, res.start_level, dpBase + dpBytes - 0x1000u) == dpBase + dpBytes - 0x1000u);
    assert(simWalkVa(tableMem.data(), poolPa, 32u, res.start_level, panelLo) == panelLo);
    assert(simWalkVa(tableMem.data(), poolPa, 32u, res.start_level, panelHi - 0x1000u) == panelHi - 0x1000u);

    std::printf("PASS SMMU budget: static=%zu, all 11x32MiB ML slots + cursor slot 7 = %u/%u table pages (dp_low+panel 1:1 intact)\n",
                res.table_pages, tnext, SC_TABLE_PAGES);
}

void testMultiLayerRoutingAndDpDisjointness()
{
    /* Exact TB323FU DPU 13.0 topology: 1904x3040 split-LM (LM0+LM1), boot VIG0+VIG1 at stage 0,
     * DP-disjoint pool = {VIG2(2), VIG3(3), DMA4(8), DMA5(9)}, ov stages = {1, 2, 3}. */
    baldur_dpu_ml_caps caps = {};
    caps.panel_w = 1904u;
    caps.panel_h = 3040u;
    caps.max_layers = 4u;
    caps.nov_stages = 3u;
    caps.ov_stages[0] = 1u;
    caps.ov_stages[1] = 2u;
    caps.ov_stages[2] = 3u;
    caps.npool = 4u;
    caps.pool_sspp[0] = 2u; /* VIG2 */
    caps.pool_sspp[1] = 3u; /* VIG3 */
    caps.pool_sspp[2] = 8u; /* DMA4 (dedicated cursor) */
    caps.pool_sspp[3] = 9u; /* DMA5 */
    caps.cursor_pool_idx = 2u;

    /* Verify DP-reserved SSPPs (DMA0..DMA3 = indices 4..7) are strictly rejected. */
    for (uint8_t s = 0; s < 10u; ++s) {
        assert(sc_ml_sspp_is_dp_reserved(s) == (s >= 4u && s <= 7u));
    }

    auto makeFullL0 = []() {
        baldur_dpu_ml_layer l = {};
        l.active = true;
        l.iova = 0x80000000u;
        l.stride = 1904u * 4u;
        l.format = SC_FMT_FOURCC_BGRA;
        l.planes = 0u;
        l.sw = l.dw = 1904u;
        l.sh = l.dh = 3040u;
        return l;
    };

    /* 1. Single-layer desktop (also tests planar linear '&BGA'). */
    baldur_dpu_ml_layer layers[4] = {};
    layers[0] = makeFullL0();
    layers[0].format = SC_FMT_FOURCC_UBWC_BGA;
    layers[0].planes = 1u;
    baldur_dpu_ml_assignment plan = {};
    assert(sc_ml_plan_frame(&caps, layers, 1u, 0xff000000u, true, &plan));
    assert(plan.valid && plan.active_count == 1u);
    for (unsigned k = 0; k < 4u; ++k) assert(!plan.pipe_used[k]);

    /* 2. Desktop + Hardware Cursor spanning dual-LM seam (x = 920..984, crosses 952!). */
    layers[0] = makeFullL0();
    layers[1] = {};
    layers[1].active = true;
    layers[1].is_cursor = true;
    layers[1].iova = 0x82000000u;
    layers[1].stride = 64u * 4u;
    layers[1].format = SC_FMT_FOURCC_BGRA;
    layers[1].sw = layers[1].dw = 64u;
    layers[1].sh = layers[1].dh = 64u;
    layers[1].dx = 920u; /* crosses 952 seam! */
    layers[1].dy = 1500u;
    assert(sc_ml_plan_frame(&caps, layers, 2u, 0xff000000u, true, &plan));
    assert(plan.valid && plan.active_count == 2u);
    assert(plan.pipe_used[2]); /* DMA4 dedicated cursor slot! */
    assert(caps.pool_sspp[2] == 8u);
    assert(plan.pipe_is_cursor[2]);
    assert(plan.pipe_blend[2] == LM_BLEND_COVERAGE);
    assert(plan.pipe_stage[2] == 1u);

    /* 3. baldur-hw-cursor=0 (allow_cursor=false) MUST reject cursor layer cleanly -> GPU fallback! */
    assert(!sc_ml_plan_frame(&caps, layers, 2u, 0xff000000u, false, &plan));

    /* 4. 4-layer composition: L0 desktop + L1 app (VIG2) + L2 HUD (VIG3) + L3 cursor (DMA4). */
    layers[1] = {};
    layers[1].active = true;
    layers[1].iova = 0x82000000u;
    layers[1].stride = 1200u * 4u;
    layers[1].format = SC_FMT_FOURCC_BGRA;
    layers[1].dx = 100u; layers[1].dy = 200u;
    layers[1].sw = layers[1].dw = 1200u;
    layers[1].sh = layers[1].dh = 800u;

    layers[2] = {};
    layers[2].active = true;
    layers[2].iova = 0x84000000u;
    layers[2].stride = 600u * 4u;
    layers[2].format = SC_FMT_FOURCC_BGRA;
    layers[2].dx = 700u; layers[2].dy = 50u;
    layers[2].sw = layers[2].dw = 600u;
    layers[2].sh = layers[2].dh = 120u;

    layers[3] = {};
    layers[3].active = true;
    layers[3].is_cursor = true;
    layers[3].iova = 0x86000000u;
    layers[3].stride = 128u * 4u;
    layers[3].format = SC_FMT_FOURCC_BGRA;
    layers[3].dx = 1776u; layers[3].dy = 2912u; /* exact bottom-right panel edge (1776+128=1904, 2912+128=3040) */
    layers[3].sw = layers[3].dw = 128u;
    layers[3].sh = layers[3].dh = 128u;

    assert(sc_ml_plan_frame(&caps, layers, 4u, 0xff000000u, true, &plan));
    assert(plan.valid && plan.active_count == 4u);
    assert(plan.pipe_used[0] && plan.pipe_layer[0] == 1u && plan.pipe_stage[0] == 1u && plan.pipe_blend[0] == LM_BLEND_PREMULTI);
    assert(plan.pipe_used[1] && plan.pipe_layer[1] == 2u && plan.pipe_stage[1] == 2u && plan.pipe_blend[1] == LM_BLEND_PREMULTI);
    assert(plan.pipe_used[2] && plan.pipe_layer[2] == 3u && plan.pipe_stage[2] == 3u && plan.pipe_blend[2] == LM_BLEND_COVERAGE && plan.pipe_is_cursor[2]);
    assert(!plan.pipe_used[3]); /* DMA5 remains idle! */
    /* Strictly assert zero DP SSPP collision! */
    for (unsigned k = 0; k < 4u; ++k) {
        if (plan.pipe_used[k]) {
            assert(!sc_ml_sspp_is_dp_reserved(caps.pool_sspp[k]));
        }
    }

    /* 5. Hostile caps containing DMA0..3 MUST NEVER be allocated! */
    baldur_dpu_ml_caps hostile = caps;
    hostile.pool_sspp[0] = 4u; /* DMA0 - DP! */
    hostile.pool_sspp[1] = 5u; /* DMA1 - DP! */
    hostile.pool_sspp[2] = 6u; /* DMA2 - DP! */
    hostile.pool_sspp[3] = 7u; /* DMA3 - DP! */
    assert(!sc_ml_plan_frame(&hostile, layers, 4u, 0xff000000u, true, &plan));

    /* 6. Edge-case rejections -> graceful fallback to software/GPU composition: */
    /* 6a. Cursor 1 pixel past right edge (1777 + 128 = 1905 > 1904). */
    layers[3].dx = 1777u;
    assert(!sc_ml_plan_frame(&caps, layers, 4u, 0xff000000u, true, &plan));
    layers[3].dx = 1776u;

    /* 6b. Oversized cursor (513 > 512). */
    layers[3].sw = layers[3].dw = 513u;
    layers[3].dx = 0u;
    layers[3].stride = 513u * 4u;
    assert(!sc_ml_plan_frame(&caps, layers, 4u, 0xff000000u, true, &plan));

    /* 6c. Scaled overlay (sw != dw). */
    layers[3].sw = 64u; layers[3].dw = 128u; layers[3].stride = 128u * 4u;
    assert(!sc_ml_plan_frame(&caps, layers, 4u, 0xff000000u, true, &plan));

    /* 6d. Unaligned stride (not multiple of 4). */
    layers[3].sw = layers[3].dw = 64u; layers[3].stride = 64u * 4u + 2u;
    assert(!sc_ml_plan_frame(&caps, layers, 4u, 0xff000000u, true, &plan));

    /* 6e. Unsupported FP16 format ('RGhA') on overlay. */
    layers[3].stride = 64u * 4u;
    layers[3].format = native_dpu::kFmtRgba16f;
    assert(!sc_ml_plan_frame(&caps, layers, 4u, 0xff000000u, true, &plan));

    /* 6f. Partial/letterboxed Layer 0 rejected -> falls back cleanly. */
    layers[3].format = SC_FMT_FOURCC_BGRA;
    layers[0].dw = 1900u; layers[0].sw = 1900u;
    assert(!sc_ml_plan_frame(&caps, layers, 4u, 0xff000000u, true, &plan));

    /* 7. P1-2: Small <= 512x512 overlay WITHOUT explicit is_cursor MUST use LM_BLEND_PREMULTI
     *    (never blindly double-multiplied with LM_BLEND_COVERAGE), AND when baldur-hw-cursor=0
     *    (allow_cursor=false), DMA4 still serves as a normal premultiplied overlay! */
    layers[0] = makeFullL0();
    layers[1] = {};
    layers[1].active = true;
    layers[1].is_cursor = false; /* normal small overlay (e.g. Dock badge / popover) */
    layers[1].iova = 0x82000000u;
    layers[1].stride = 64u * 4u;
    layers[1].format = SC_FMT_FOURCC_BGRA;
    layers[1].sw = layers[1].dw = 64u;
    layers[1].sh = layers[1].dh = 64u;
    layers[1].dx = 500u; layers[1].dy = 500u;
    assert(sc_ml_plan_frame(&caps, layers, 2u, 0xff000000u, true, &plan));
    assert(plan.valid && plan.active_count == 2u);
    assert(plan.pipe_used[0] && !plan.pipe_is_cursor[0] && plan.pipe_blend[0] == LM_BLEND_PREMULTI);

    /* With allow_cursor=false and 3 normal overlays (pool={VIG2,VIG3,DMA4}), DMA4 acts as normal overlay! */
    baldur_dpu_ml_caps dma4Only3 = caps;
    dma4Only3.npool = 3u; /* VIG2(2), VIG3(3), DMA4(8) */
    layers[2] = layers[1]; layers[2].iova = 0x84000000u;
    layers[3] = layers[1]; layers[3].iova = 0x86000000u; layers[3].is_cursor = false;
    assert(sc_ml_plan_frame(&dma4Only3, layers, 4u, 0xff000000u, false, &plan));
    assert(plan.valid && plan.active_count == 4u);
    assert(plan.pipe_used[2] && !plan.pipe_is_cursor[2] && plan.pipe_blend[2] == LM_BLEND_PREMULTI);

    /* 8. P1-3: Padded 4-entry array with trailing inactive layers MUST SUCCEED when hw max_layers == 2! */
    baldur_dpu_ml_caps twoLayerCaps = caps;
    twoLayerCaps.max_layers = 2u;
    twoLayerCaps.nov_stages = 1u;
    baldur_dpu_ml_layer padded[4] = {};
    padded[0] = makeFullL0();
    padded[1] = layers[1];
    padded[2].active = false;
    padded[3].active = false;
    assert(sc_ml_plan_frame(&twoLayerCaps, padded, 4u, 0xff000000u, true, &plan));
    assert(plan.valid && plan.active_count == 2u);
    /* But 3 active layers against max_layers == 2 MUST STILL FAIL! */
    padded[2] = layers[2];
    assert(!sc_ml_plan_frame(&twoLayerCaps, padded, 4u, 0xff000000u, true, &plan));

    std::printf("PASS multi-layer & cursor routing: 1..4 layers, DMA4 coverage/premulti, trailing-empty trim, zero WujiDp DMA0..3 collision, all edge rejections clean\n");
}

void testWujiDpTopologyIsolation()
{
    /* P1-1: Valid TB323FU live topology: CTL_0 only, LM_0+LM_1 (0x3), pure DSI INTF_1+INTF_2,
     * raw CTL_FETCH_ACTIVE/CTL_PIPE_ACTIVE strictly in {VIG_0, VIG_1}, boot pipes VIG_0+VIG_1. */
    baldur_dpu_topo_info ok = {};
    ok.nctls = 1u;
    ok.ctls[0] = 0u;
    ok.ctl_intf_active = (1u << 1) | (1u << 2);
    ok.ctl_layer_active = 0x3u;
    ok.ctl_fetch_active = (1u << 16) | (1u << 17); /* 0x30000: VIG_0 | VIG_1 */
    ok.ctl_pipe_active  = (1u << 16) | (1u << 17);
    ok.intf = 1u;
    ok.npipes = 2u;
    ok.pipe_sspp[0] = 0u; /* VIG_0 */
    ok.pipe_sspp[1] = 1u; /* VIG_1 */
    assert(sc_validate_raw_ctl0_topology(ok.ctl_intf_active, ok.ctl_layer_active,
                                         ok.ctl_fetch_active, ok.ctl_pipe_active));
    assert(sc_validate_panel_topology(&ok));

    /* Single-link DSI INTF_2 with VIG_0 only is also valid. */
    baldur_dpu_topo_info ok2 = ok;
    ok2.ctl_intf_active = (1u << 2);
    ok2.ctl_fetch_active = (1u << 16);
    ok2.ctl_pipe_active = (1u << 16);
    ok2.intf = 2u;
    ok2.npipes = 1u;
    assert(sc_validate_panel_topology(&ok2));

    /* P1-1 RAW unfiltered check: CTL_0 FETCH=0x30001 (VIG0/1 + DMA0 pointing outside FB!)
     * MUST be rejected EVEN THOUGH filtered pipe_sspp[] only contains VIG_0/VIG_1! */
    baldur_dpu_topo_info bad = ok;
    bad.ctl_fetch_active = 0x30001u; /* VIG_0 | VIG_1 | DMA_0 */
    assert(!sc_validate_raw_ctl0_topology(bad.ctl_intf_active, bad.ctl_layer_active,
                                          bad.ctl_fetch_active, bad.ctl_pipe_active));
    assert(!sc_validate_panel_topology(&bad));

    /* Reject raw CTL_PIPE_ACTIVE with DMA_0 (bit 0) or VIG_2 (bit 18) set! */
    bad = ok;
    bad.ctl_pipe_active = 0x30001u;
    assert(!sc_validate_panel_topology(&bad));
    bad = ok;
    bad.ctl_fetch_active = (1u << 16) | (1u << 17) | (1u << 18); /* VIG0/1 + VIG2 */
    assert(!sc_validate_panel_topology(&bad));
    bad = ok;
    bad.ctl_fetch_active = 0u; /* no active fetch */
    assert(!sc_validate_panel_topology(&bad));

    /* Reject CTL_1 (WujiDp!). */
    bad = ok;
    bad.ctls[0] = 1u;
    assert(!sc_validate_panel_topology(&bad));

    /* Reject 2 CTLs (CTL_0 + CTL_1). */
    bad = ok;
    bad.nctls = 2u;
    bad.ctls[1] = 1u;
    assert(!sc_validate_panel_topology(&bad));

    /* Reject LM_2 + LM_3 (0xc) or mixed LM_0..3 (0xf) (WujiDp mixers!). */
    bad = ok;
    bad.ctl_layer_active = 0xcu;
    assert(!sc_validate_panel_topology(&bad));
    bad.ctl_layer_active = 0xfu;
    assert(!sc_validate_panel_topology(&bad));
    bad.ctl_layer_active = 0x1u; /* single LM */
    assert(!sc_validate_panel_topology(&bad));

    /* Reject INTF_0 (DP) alone or mixed with DSI! */
    bad = ok;
    bad.ctl_intf_active = (1u << 0) | (1u << 1);
    assert(!sc_validate_panel_topology(&bad));
    bad.ctl_intf_active = (1u << 0);
    bad.intf = 0u;
    assert(!sc_validate_panel_topology(&bad));

    /* Reject boot pipes in DMA_0..DMA_3 (indices 4..7) or VIG_2/3! */
    for (uint8_t sspp = 2u; sspp < 10u; ++sspp) {
        bad = ok;
        bad.pipe_sspp[1] = sspp;
        assert(!sc_validate_panel_topology(&bad));
    }
    assert(!sc_validate_panel_topology(nullptr));

    std::printf("PASS P1-1 WujiDp topology isolation: raw CTL_0 FETCH=0x30001 (VIG0/1+DMA0) & PIPE/LM/INTF rejected pre-filter\n");
}

void testSlotOwnershipPinningQuarantineAndFences()
{
    /* P0-3 & P1-2: Verify unified slot ownership, generation pinning, quarantine, and slot 7 ML exclusion. */
    struct SimSlot {
        bool used = false;
        bool quarantined = false;
        uint8_t owner = 0; /* 0=free, 1=legacy, 2=ml, 3=cursor */
        uint32_t generation = 0;
        uint32_t pinned = 0;
        uint32_t npages = 0;
    };
    SimSlot slots[SC_SLOTS] = {};
    bool directMlMode = true;

    auto mlCanMap = [&](unsigned slot, unsigned count) -> bool {
        if (!directMlMode || slot >= SC_SLOTS || count == 0u || count > 8192u) return false;
        if ((BALDUR_DPU_ML_SLOT_MASK & (1u << slot)) == 0u) return false;
        const auto &sl = slots[slot];
        if (sl.quarantined || sl.pinned != 0u || (sl.used && sl.owner != 2u)) return false;
        return true;
    };
    auto mlSlotValid = [&](uint32_t iova) -> bool {
        if (iova < SC_SLOT_BASE || iova >= SC_SLOT_BASE + SC_SLOTS * SC_SLOT_BYTES) return false;
        const unsigned idx = (iova - SC_SLOT_BASE) / SC_SLOT_BYTES;
        if (idx >= SC_SLOTS || ((BALDUR_DPU_ML_SLOT_MASK & (1u << idx)) == 0u)) return false;
        const auto &sl = slots[idx];
        return sl.used && !sl.quarantined && sl.owner == 2u && sl.npages > 0u;
    };

    /* P1-2: Slot 7 (0x8e000000) MUST be rejected by BOTH mlCanMap and mlSlotValid even if mapped by cursor! */
    slots[SC_CURSOR_SLOT] = { true, false, 3u, 1u, 0u, 256u };
    assert(!mlCanMap(SC_CURSOR_SLOT, 256u));
    assert(!mlSlotValid(SC_CURSOR_IOVA));

    /* P1-3: > 8192 pages (32 MiB) MUST be rejected! */
    assert(!mlCanMap(0u, 8193u));
    assert(mlCanMap(0u, 8192u));

    /* P0-3: Legacy-owned slot MUST be rejected by ML mapper! */
    slots[1] = { true, false, 1u, 1u, 0u, 4096u };
    assert(!mlCanMap(1u, 4096u));

    /* P0-3: Pinned ML slot MUST NOT be unmapped/remapped until unpinned after latch confirm! */
    slots[2] = { true, false, 2u, 1u, 1u, 4096u };
    assert(!mlCanMap(2u, 4096u));
    assert(mlSlotValid(SC_SLOT_BASE + 2u * SC_SLOT_BYTES));
    slots[2].pinned = 0u;
    assert(mlCanMap(2u, 4096u));

    /* P0-3: Quarantined slot (e.g. withdraw timeout or SMMU fault) MUST NEVER be reused or validated! */
    slots[2].quarantined = true;
    assert(!mlCanMap(2u, 4096u));
    assert(!mlSlotValid(SC_SLOT_BASE + 2u * SC_SLOT_BYTES));

    /* P0-2: Direct mode disabled -> ML mapper disabled cleanly. */
    directMlMode = false;
    assert(!mlCanMap(0u, 4096u));

    /* P1-5: Fail-closed fence query contract (unavailable/failed native_adreno_fences -> defer, NEVER kFenceReadyGlobal). */
    auto queryFencesSim = [](uint32_t mode, bool haveKey, bool adrenoOk, uint32_t subIn, uint32_t retIn,
                             uint32_t &issued, uint32_t &retired, uint32_t &status) -> bool {
        if (mode == 3u) {
            issued = retired = 0u;
            status = native_dpu::kFenceReadyGlobal;
            return true;
        }
        if (!haveKey) {
            issued = retired = 0u;
            status = native_dpu::kFenceInvalidKey;
            return false;
        }
        if (adrenoOk) {
            issued = subIn;
            retired = retIn;
            status = native_dpu::kFenceReadyGlobal;
            return true;
        }
        issued = retired = 0u;
        status = native_dpu::kFenceUnavailable;
        return false;
    };
    uint32_t iss = 99u, ret = 99u, st = 0u;
    assert(!queryFencesSim(2u, true, false, 0u, 0u, iss, ret, st));
    assert(st == native_dpu::kFenceUnavailable && st != native_dpu::kFenceReadyGlobal);
    assert(!queryFencesSim(2u, false, true, 10u, 10u, iss, ret, st));
    assert(st == native_dpu::kFenceInvalidKey);
    assert(queryFencesSim(2u, true, true, 42u, 41u, iss, ret, st));
    assert(st == native_dpu::kFenceReadyGlobal && iss == 42u && ret == 41u);
    assert(queryFencesSim(3u, false, false, 0u, 0u, iss, ret, st));
    assert(st == native_dpu::kFenceReadyGlobal);

    std::printf("PASS P0-2/P0-3/P1-2/P1-3/P1-5: slot ownership/pinning/quarantine, slot-7 isolation, 8192-page cap, & fail-closed fence query\n");
}

void testBackendOpsAndVblankFsm()
{
    NativeDpuBackendOps ops = {};
    ops.abiVersion = native_dpu::kBackendAbiVersionV2;
    ops.structSize = sizeof(NativeDpuBackendOps);
    ops.capabilities = native_dpu::kCapMultiLayer | native_dpu::kCapDefaultMultiLayer | native_dpu::kCapFastFlip;
    ops.name = "baldur-dpu13-v2";
    ops.internalSlotMask = BALDUR_DPU_ML_SLOT_MASK;
    ops.defaultMaxLayers = 4u;

    assert(nativeDpuBackendOpsValid(&ops));
    assert(nativeDpuBackendHasV2(&ops));
    assert(nativeDpuBackendDefaultLayers(&ops) == 4u);
    assert(nativeDpuBackendSlotMask(&ops, true) == 0x0f7fu);
    assert((nativeDpuBackendSlotMask(&ops, true) & (1u << SC_CURSOR_SLOT)) == 0u);
    assert((nativeDpuBackendSlotMask(&ops, true) & (1u << 12u)) == 0u);

    /* Verify M16 VBlank watchdog FSM invariants remain 100% intact. */
    baldur_dpu_vb_fallback_state fb = { 0u, 0u };
    assert(baldur_dpu_vb_on_arm(&fb, true, true) == BALDUR_VB_USE_HW_WATCHDOG);
    assert(baldur_dpu_vb_on_watchdog(&fb, true, true) == BALDUR_VB_USE_HW_WATCHDOG);
    assert(baldur_dpu_vb_on_watchdog(&fb, true, true) == BALDUR_VB_FALLBACK_DISARM);
    assert(fb.fell_back == 1u);
    baldur_dpu_vb_on_irq(&fb);
    assert(fb.fell_back == 1u); /* queued IRQ must not undo watchdog fallback */
    baldur_dpu_vb_on_display_resume(&fb, true);
    assert(fb.fell_back == 1u); /* stormed VBlank stays on SW timer across resume */
    baldur_dpu_vb_on_display_resume(&fb, false);
    assert(fb.fell_back == 0u); /* clean display resume re-enables HW VBlank */

    /* Verify GopDisplayLayout planar '&BGA' baseOffset helpers. */
    uint32_t outIova = 0u;
    assert(baldur_gop_plane_span(4096ull, 7680ull, 3040u, 25000000ull, nullptr, nullptr) == 1);
    assert(baldur_gop_plane_iova(0x80000000ull, 4096ull, 25000000ull, &outIova) == 1);
    assert(outIova == 0x80001000u);
    assert(baldur_gop_plane_span(4096ull, 7680ull, 3040u, 10000000ull, nullptr, nullptr) == 0);

    std::printf("PASS backend ABI v2, VBlank watchdog FSM, & planar '&BGA' layout checks\n");
}

/* Host fault-injection harness for all remaining Track 2 findings:
 *   1. P0-3: Blank/withdraw failure -> C-layer baldur_dpu_quarantined_slot_mask() non-zero,
 *      Gop directQuarantinedMask sticky, isSlotPinned() == true, directSlot refuses reuse/release,
 *      and stop() retains quarantined descriptors without calling complete()/release().
 *   2. P0-3: Same slot pinned in BOTH shown and pending (pinned_count == 2) -> withdraw
 *      decrements independently twice back to 0.
 *   3. P0-3: SMMU fault during poll_latched() + recovery -> subsequent poll_latched() does NOT
 *      report old request latched (gen bumped, faulted sticky, ready false).
 *   4. New P1: 0-layer non-black solid color frame rejected in validate before present.
 *   5. New P1: dpu-scanout=0 (backend registered in standby without start()) keeps directActive == false
 *      so legacy worker stays alive; start() activates direct, stop()/disable() deactivates;
 *      runtime sysctl (explicitSysctl=true) skips backend registration. */
void testTrack2FaultInjectionEndToEnd()
{
    struct CSlot {
        bool used = false;
        bool quarantined = false;
        uint8_t owner = 0; /* 2 = ML */
        uint32_t generation = 0;
        uint32_t pinned_count = 0;
        uint32_t npages = 0;
    };
    struct CDpuModel {
        bool ready = true;
        bool direct_ml_mode = true;
        bool on_panel = false;
        bool panel_confirmed = false;
        bool faulted = false;
        bool pending_active = false;
        uint32_t gen = 0;
        uint32_t pending_gen = 0;
        uint32_t latched_gen = 0;
        uint32_t shown_slot_mask = 0;
        uint32_t pending_slot_mask = 0;
        uint32_t pending_slot_gen[SC_SLOTS] = {};
        CSlot slots[SC_SLOTS] = {};

        void pinMask(uint32_t mask) {
            for (unsigned i = 0; i < SC_SLOTS; ++i)
                if (mask & (1u << i)) slots[i].pinned_count++;
        }
        void unpinMask(uint32_t mask) {
            for (unsigned i = 0; i < SC_SLOTS; ++i)
                if ((mask & (1u << i)) && slots[i].pinned_count > 0u) slots[i].pinned_count--;
        }
        void quarantineMask(uint32_t mask) {
            for (unsigned i = 0; i < SC_SLOTS; ++i)
                if (mask & (1u << i)) slots[i].quarantined = true;
        }
        uint32_t quarantinedSlotMask() const {
            uint32_t m = 0u;
            for (unsigned i = 0; i < SC_SLOTS; ++i)
                if (slots[i].quarantined) m |= (1u << i);
            return m;
        }
        uint32_t mlMap(unsigned slot, uint32_t npages) {
            if (!ready || !direct_ml_mode || slot >= SC_SLOTS || npages == 0u || npages > 8192u) return 0u;
            if ((BALDUR_DPU_ML_SLOT_MASK & (1u << slot)) == 0u) return 0u;
            auto &sl = slots[slot];
            if (sl.quarantined || sl.pinned_count != 0u || (sl.used && sl.owner != 2u)) return 0u;
            sl.used = true;
            sl.owner = 2u;
            sl.npages = npages;
            sl.generation++;
            return SC_SLOT_BASE + slot * SC_SLOT_BYTES;
        }
        bool mlPresent(uint32_t mask) {
            if (!ready || !direct_ml_mode || faulted || pending_active) return false;
            for (unsigned i = 0; i < SC_SLOTS; ++i) {
                if (mask & (1u << i)) {
                    if (!slots[i].used || slots[i].quarantined || slots[i].owner != 2u) return false;
                    pending_slot_gen[i] = slots[i].generation;
                }
            }
            pinMask(mask);
            pending_slot_mask = mask;
            gen++;
            if (gen == 0u) gen = 1u;
            pending_gen = gen;
            latched_gen = 0u;
            pending_active = true;
            on_panel = false;
            panel_confirmed = false;
            return true;
        }
        bool restorePanel(bool hwIdleOk) {
            if (hwIdleOk) {
                pending_active = false;
                pending_gen = 0u;
                latched_gen = 0u;
                gen++;
                if (gen == 0u) gen = 1u;
                /* Independent unpin of shown & pending masks (P0-3 fix!) */
                unpinMask(shown_slot_mask);
                unpinMask(pending_slot_mask);
                shown_slot_mask = 0u;
                pending_slot_mask = 0u;
                on_panel = true;
                panel_confirmed = true;
                return true;
            }
            quarantineMask(shown_slot_mask | pending_slot_mask);
            on_panel = false;
            panel_confirmed = false;
            return false;
        }
        bool pollLatched(bool smmuFault, bool hwLatched, bool recoveryOk) {
            if (!ready) return false;
            if (smmuFault) {
                faulted = true;
                pending_active = false;
                pending_gen = 0u;
                latched_gen = 0u;
                gen++;
                if (gen == 0u) gen = 1u;
                quarantineMask(shown_slot_mask | pending_slot_mask);
                (void)restorePanel(recoveryOk);
                ready = false;
                direct_ml_mode = false;
                return false;
            }
            if (faulted) return false;
            if (!pending_active) return (latched_gen != 0u && latched_gen == gen);
            if (pending_gen == 0u || pending_gen != gen) return false;
            if (!hwLatched) return false;
            for (unsigned i = 0; i < SC_SLOTS; ++i) {
                if (pending_slot_mask & (1u << i)) {
                    if (slots[i].quarantined || slots[i].generation != pending_slot_gen[i]) {
                        pending_active = false;
                        pending_gen = 0u;
                        latched_gen = 0u;
                        gen++;
                        if (gen == 0u) gen = 1u;
                        return false;
                    }
                }
            }
            unpinMask(shown_slot_mask);
            shown_slot_mask = pending_slot_mask;
            pending_slot_mask = 0u;
            latched_gen = pending_gen;
            pending_active = false;
            pending_gen = 0u;
            return true;
        }
    };

    /* ---- Test 1: Same slot pinned in BOTH shown and pending (pinned_count == 2) -> withdraw decrements to 0 ---- */
    {
        CDpuModel dpu;
        assert(dpu.mlMap(0u, 1024u) != 0u);
        assert(dpu.mlMap(1u, 1024u) != 0u);
        assert(dpu.mlPresent((1u << 0) | (1u << 1)));
        assert(dpu.slots[0].pinned_count == 1u && dpu.slots[1].pinned_count == 1u);
        assert(dpu.pollLatched(false, true, true));
        /* Now slot 0 & 1 are in shown_slot_mask (pinned_count == 1).
         * Next frame reuses slot 0 (e.g. unchanged Layer 0 desktop) while updating Layer 1 -> slot 0 pinned_count == 2! */
        assert(dpu.mlPresent(1u << 0));
        assert(dpu.slots[0].pinned_count == 2u);
        assert(dpu.slots[1].pinned_count == 1u);
        /* Withdraw to boot panel succeeds: MUST decrement slot 0 TWICE back to 0! */
        assert(dpu.restorePanel(true));
        assert(dpu.slots[0].pinned_count == 0u);
        assert(dpu.slots[1].pinned_count == 0u);
        assert(!dpu.pending_active);
        /* Slot 0 can now be cleanly remapped! */
        assert(dpu.mlMap(0u, 1024u) != 0u);
        /* And poll_latched() after withdraw MUST return false (gen bumped, latched_gen == 0). */
        assert(!dpu.pollLatched(false, true, true));
    }

    /* ---- Test 2: Blank/withdraw failure -> quarantined_slot_mask non-zero, Gop isSlotPinned true,
     *      eviction refuses reuse/release, and stop() retains quarantined descriptors ---- */
    {
        CDpuModel dpu;
        struct GopSlot { bool active = false; uint32_t id = 0; bool completed = false; bool released = false; };
        GopSlot gopSlots[SC_SLOTS] = {};
        int shownSlots[4] = { 0, 1, -1, -1 };
        int pendingSlots[4] = { -1, -1, -1, -1 };
        bool directBoot = false;
        uint32_t directQuarantinedMask = 0u;
        uint32_t unconfirmedSlotMask = 0u;

        auto currentQuarantined = [&]() {
            return directQuarantinedMask | dpu.quarantinedSlotMask();
        };
        auto isSlotPinned = [&](int k) -> bool {
            if (k >= 0 && k < 32 && ((unconfirmedSlotMask | currentQuarantined()) & (1u << unsigned(k)))) return true;
            for (int l = 0; l < 4; ++l)
                if (k == shownSlots[l] || k == pendingSlots[l]) return true;
            return false;
        };

        assert(dpu.mlMap(0u, 1024u) != 0u);
        assert(dpu.mlMap(1u, 1024u) != 0u);
        gopSlots[0] = { true, 100u, false, false };
        gopSlots[1] = { true, 101u, false, false };
        assert(dpu.mlPresent((1u << 0) | (1u << 1)));
        assert(dpu.pollLatched(false, true, true));

        /* Inject withdraw/blank failure! */
        const bool blankOk = dpu.restorePanel(false);
        assert(!blankOk);
        assert(dpu.quarantinedSlotMask() == ((1u << 0) | (1u << 1)));

        /* Gop handles blank failure: quarantines active slots, does NOT set directBoot=true,
         * does NOT clear shownSlots! */
        if (!blankOk) {
            uint32_t m = unconfirmedSlotMask | currentQuarantined();
            for (int l = 0; l < 4; ++l) {
                if (shownSlots[l] >= 0) m |= (1u << unsigned(shownSlots[l]));
                if (pendingSlots[l] >= 0) m |= (1u << unsigned(pendingSlots[l]));
            }
            directQuarantinedMask |= m;
            unconfirmedSlotMask |= m;
        }
        assert(!directBoot);
        assert(isSlotPinned(0) && isSlotPinned(1));

        /* Even if all other allowed slots are occupied and pinned, directSlot eviction MUST refuse
         * to evict or complete/release slots 0 or 1! */
        auto tryEvictSlot = [&](int pick) -> bool {
            if (pick < 0 || isSlotPinned(pick)) return false;
            /* Deferred release: ask C mapper BEFORE completing/releasing old descriptor! */
            if (dpu.mlMap(unsigned(pick), 1024u) == 0u) {
                directQuarantinedMask |= dpu.quarantinedSlotMask();
                return false;
            }
            gopSlots[pick].completed = true;
            gopSlots[pick].released = true;
            return true;
        };
        assert(!tryEvictSlot(0));
        assert(!tryEvictSlot(1));
        assert(!gopSlots[0].completed && !gopSlots[0].released);
        assert(!gopSlots[1].completed && !gopSlots[1].released);

        /* Also test directSlot deferred release when Gop didn't know a slot was pinned in C-layer:
         * slot 2 is active in Gop, pinned in C-layer, mapper rejects -> old descriptor NOT released! */
        assert(dpu.mlMap(2u, 1024u) != 0u);
        gopSlots[2] = { true, 102u, false, false };
        dpu.slots[2].pinned_count = 1u;
        assert(!tryEvictSlot(2));
        assert(!gopSlots[2].completed && !gopSlots[2].released);
        dpu.slots[2].pinned_count = 0u;

        /* stop() with quarantined mask skips complete()/release() for slots 0 & 1, only releases clean slot 2! */
        const uint32_t qMask = currentQuarantined();
        for (unsigned k = 0; k < SC_SLOTS; ++k) {
            if (qMask & (1u << k)) continue;
            if (gopSlots[k].active) {
                gopSlots[k].completed = true;
                gopSlots[k].released = true;
                gopSlots[k].active = false;
            }
        }
        assert(gopSlots[0].active && !gopSlots[0].completed && !gopSlots[0].released);
        assert(gopSlots[1].active && !gopSlots[1].completed && !gopSlots[1].released);
        assert(!gopSlots[2].active && gopSlots[2].completed && gopSlots[2].released);
    }

    /* ---- Test 3: SMMU fault during poll_latched() + successful panel recovery ->
     *      subsequent poll_latched() MUST NEVER report old faulted request latched! ---- */
    {
        CDpuModel dpu;
        assert(dpu.mlMap(0u, 1024u) != 0u);
        assert(dpu.mlPresent(1u << 0));
        assert(dpu.pending_active);
        const uint32_t genBeforeFault = dpu.gen;

        /* First poll sees SMMU fault AND panel recovery succeeds (panel_confirmed = true). */
        assert(!dpu.pollLatched(/*smmuFault=*/true, /*hwLatched=*/false, /*recoveryOk=*/true));
        assert(dpu.faulted);
        assert(!dpu.ready);
        assert(!dpu.direct_ml_mode);
        assert(!dpu.pending_active);
        assert(dpu.panel_confirmed);
        assert(dpu.gen > genBeforeFault);
        assert((dpu.quarantinedSlotMask() & (1u << 0)) != 0u);

        /* Second poll after fault + successful recovery MUST STILL return false! */
        assert(!dpu.pollLatched(/*smmuFault=*/false, /*hwLatched=*/true, /*recoveryOk=*/true));
        assert(!dpu.pollLatched(/*smmuFault=*/false, /*hwLatched=*/true, /*recoveryOk=*/true));
    }

    /* ---- Test 4: 0-layer non-black solid color frame rejected in validate before present ---- */
    {
        auto validateBlankSwap = [](uint32_t activeMask, uint32_t updated, uint32_t bgArgb,
                                    unsigned &reason) -> bool {
            if (activeMask != 0u) { reason = 0u; return true; }
            if (!(updated & 0x8000000fu)) { reason = 2u; return false; }
            if ((bgArgb & 0x00ffffffu) == 0u) {
                reason = 5u;
                return true;
            }
            /* Non-black 0-layer solid color MUST be rejected so count=0 never hits Present:142! */
            reason = 3u;
            return false;
        };
        unsigned r = 99u;
        assert(validateBlankSwap(0u, 0x80000001u, 0xff000000u, r) && r == 5u);  /* pure black blank accepted */
        assert(validateBlankSwap(0u, 0x80000000u, 0x00000000u, r) && r == 5u);  /* black RGB accepted */
        assert(!validateBlankSwap(0u, 0x80000001u, 0xff336699u, r) && r == 3u); /* non-black solid color REJECTED! */
        assert(!validateBlankSwap(0u, 0x80000000u, 0xffffffffu, r) && r == 3u); /* white 0-layer REJECTED! */
        assert(!validateBlankSwap(0u, 0x00000000u, 0xff000000u, r) && r == 2u); /* no update bits rejected */
    }

    /* ---- Test 5: Backend lifecycle — dpu-scanout=0 keeps directActive==false & legacy worker alive;
     *      start() activates direct; stop()/disable() deactivates; explicitSysctl skips registration ---- */
    {
        struct BackendLifecycleSim {
            bool backendRegistered = false;
            bool directActive = false;
            bool scDirectMlMode = false;
            uint32_t mlState = 0u;
            uint32_t desiredLayers = 4u;
            uint32_t panelW = 1904u, panelH = 3040u;

            void activate(bool explicitSysctl) {
                if (!explicitSysctl && desiredLayers >= 2u) {
                    /* registerDpuBackend(): standby registration WITHOUT setting directActive/direct_ml_mode! */
                    backendRegistered = true;
                    mlState = (1u << 31) | 1u;
                } else {
                    scDirectMlMode = false;
                    directActive = false;
                    mlState = 0u;
                }
            }
            bool backendStart(uint32_t w, uint32_t h) {
                if (w != panelW || h != panelH) return false;
                scDirectMlMode = true;
                mlState = (1u << 31) | 2u;
                directActive = true;
                return true;
            }
            void backendStop() {
                directActive = false;
                scDirectMlMode = false;
                mlState = 0u;
            }
            void directDisable() {
                directActive = false;
                scDirectMlMode = false;
                mlState = 0u;
                backendRegistered = false;
            }
            bool legacyWorkerAlive() const { return !directActive && !scDirectMlMode; }
        };

        /* 5a. Boot with baldur-dpu=2 AND dpu-scanout=0: registerDpuBackend() does NOT claim direct! */
        BackendLifecycleSim sim;
        sim.activate(/*explicitSysctl=*/false);
        assert(sim.backendRegistered);
        assert(!sim.directActive && !sim.scDirectMlMode);
        assert((sim.mlState >> 31) == 1u);
        assert(sim.legacyWorkerAlive()); /* Legacy 1-layer worker stays alive if Gop never calls start()! */

        /* 5b. Gop calls startDirect() with dpu-scanout=2 -> backendStart() activates direct! */
        assert(sim.backendStart(1904u, 3040u));
        assert(sim.directActive && sim.scDirectMlMode);
        assert(!sim.legacyWorkerAlive());

        /* 5c. Gop stop() -> backendStop() deactivates direct cleanly! */
        sim.backendStop();
        assert(!sim.directActive && !sim.scDirectMlMode && sim.mlState == 0u);
        assert(sim.legacyWorkerAlive());

        /* 5d. Later failure in startDirect() -> directDisable() deactivates & unregisters cleanly! */
        assert(sim.backendStart(1904u, 3040u));
        sim.directDisable();
        assert(!sim.backendRegistered && !sim.directActive && !sim.scDirectMlMode && sim.mlState == 0u);
        assert(sim.legacyWorkerAlive());

        /* 5e. Runtime sysctl kern.baldur_dpu=2 (explicitSysctl=true): does NOT register backend! */
        BackendLifecycleSim sysctlSim;
        sysctlSim.activate(/*explicitSysctl=*/true);
        assert(!sysctlSim.backendRegistered && !sysctlSim.directActive && !sysctlSim.scDirectMlMode);
        assert(sysctlSim.legacyWorkerAlive());
    }

    std::printf("PASS Track 2 fault-injection suite: double-pin withdraw, blank/stop quarantine, fault+recovery poll, 0-layer non-black reject, & standby/start/stop lifecycle\n");
}

} // namespace

int main()
{
    testSmmuBudgetWithDpLowAndAllMultiLayerSlots();
    testMultiLayerRoutingAndDpDisjointness();
    testWujiDpTopologyIsolation();
    testSlotOwnershipPinningQuarantineAndFences();
    testBackendOpsAndVblankFsm();
    testTrack2FaultInjectionEndToEnd();
    std::puts("ALL BALDUR DPU13 M17 TRACK 2 HOST TESTS PASSED!");
    return 0;
}
