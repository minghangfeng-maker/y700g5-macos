/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BALDUR (Lenovo TB323FU, SM8850P / Kaanapali, DPU v13.0) display controller:
 * read-only survey and zero-copy hardware scanout over apps SMMU SID 0x800.
 *
 * Ported directly from UniXNU/wuji package/WujiDpu.c (itself derived from
 * UniXNU-pudding scripts/pudding_dpu.c and mainline Linux dpu1 dpu_13_0_kaanapali),
 * extended to support dual-DSI video mode (INTF_1 + INTF_2, 1 or 2 active CTLs).
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <machine/machine_routines.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include <arm/caches_internal.h>
#include "BaldurDpu.h"
#include "ArmSmmu4K.h"
#include "ArmSmmu4KContext.h"
#include "ArmSmmu4KProgram.h"
#include "ArmSmmu4KMmio.h"

extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, uint32_t);
extern void ml_io_unmap(vm_offset_t, vm_size_t);
extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);
extern void IOSleep(unsigned int milliseconds);
extern boolean_t preemption_enabled(void);
extern bool sm8850_apps_smmu_lock(void);
extern void sm8850_apps_smmu_unlock(void);
extern uint64_t arm_vm_dp_low(uint64_t *bytes);
extern int armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                             uint32_t *readback, uint64_t *router) __attribute__((weak_import));
extern int armcpu_spi_mask(uint32_t intid, bool masked) __attribute__((weak_import));

#define dpu_map(pa, len)  ml_io_map_unmappable((vm_offset_t)(pa), (vm_size_t)(len), VM_WIMG_IO)

/* SM8850P DPU v13.0 register map */
#define DPU_MDSS_PA       0x09800000u
#define DPU_MDSS_LEN      0x001c9000u
#define DPU_DSI0_PA       0x09ac0000u /* TB323FU Canoe v2 DTB: qcom,mdss_dsi_ctrl0@9ac0000 */
#define DPU_DSI1_PA       0x09ac3000u /* TB323FU Canoe v2 DTB: qcom,mdss_dsi_ctrl1@9ac3000 */
#define DPU_DSI_LEN       0x00001000u
#define DPU_MDSS_INTR_ST  0x0010u
#define DPU_MDSS_INTR_MDP (1u << 0)
#define DPU_MDP           0x1000u
#define DPU_MDP_INTR2_EN  (DPU_MDP + 0x008u)
#define DPU_MDP_INTR2_ST  (DPU_MDP + 0x00cu)
#define DPU_MDP_INTR2_CLR (DPU_MDP + 0x02cu)
#define DPU_MDP_INTR_EN   (DPU_MDP + 0x010u)
#define DPU_MDP_INTR_ST   (DPU_MDP + 0x014u)
#define DPU_MDP_INTR_CLR  (DPU_MDP + 0x018u)
#define DPU_MDP_HIST_EN   (DPU_MDP + 0x01cu)
#define DPU_MDP_HIST_ST   (DPU_MDP + 0x020u)
#define DPU_MDP_HIST_CLR  (DPU_MDP + 0x024u)
#define DPU_VSYNC_INTF1   (1u << 27)
#define DPU_VSYNC_INTF2   (1u << 29)
#define DPU_GIC_INTID     115u /* SM8850P Canoe DTB qcom,mdss_mdp@9800000: GIC_SPI 83 (32+83), level-high */
#define DPU_CTL(n)        (DPU_MDP + 0x1f000u + 0x1000u * (n))
#define DPU_LM(n)         (DPU_MDP + 0x103000u + 0x8000u * (n))
#define DPU_INTF(n)       (DPU_MDP + 0x18d000u + 0x1000u * (n))
#define DPU_REC0          0x1000u
#define DPU_REC1          0x3000u
#define DPU_SMMU_PA       0x15000000u
#define DPU_SID           0x800u

/* CTL */
#define CTL_FLUSH         0x18u
#define CTL_START         0x1cu
#define CTL_INTF_ACTIVE   0xf4u
#define CTL_FETCH_ACTIVE  0xfcu
#define CTL_PIPE_ACTIVE   0x12cu
#define CTL_LAYER_ACTIVE  0x130u
#define CTL_ACTIVE_BIT    (1u << 17)

/* LM (DPU v13.0: 11 blend stages at 0x40 + 0x30 * s; CanoeP v2 DTB qcom,sde-mixer-blend-op-off) */
#define LM_OP_MODE        0x00u
#define LM_OUT_SIZE       0x04u
#define LM_STAGE_OFF(s)   (0x40u + 0x30u * (s))
#define LM_BLEND_OP       0x00u
#define LM_FG_SRC_SEL     0x04u
#define LM_CONST_ALPHA    0x08u
#define LM_NO_SOURCE      0xc0c0u
#define LM_BLEND_OPAQUE   0x00000100u /* BG_ALPHA=FG_CONST(0) -> opaque base */
#define LM_BLEND_PREMULTI 0x40000600u /* FG_CONST(1.0) | BG_INV_FG_PIXEL | COLOR_OUT3 (premultiplied BGRA overlay) */
#define LM_BLEND_COVERAGE 0x40000602u /* FG_PIXEL | BG_INV_FG_PIXEL | COLOR_OUT3 (unpremultiplied BGRA cursor) */
#define LM_CONST_ALPHA_1  0x03ff0000u /* 10-bit fg=0x3ff, bg=0 */

/* MDSS top UBWC 6.0 configuration registers (read-only telemetry) */
#define MDSS_UBWC_STATIC  0x0144u
#define MDSS_UBWC_CTRL2   0x0150u
#define MDSS_UBWC_PREDICT 0x0154u

/* INTF */
#define INTF_TIMING_EN    0x000u
#define INTF_FRAME_COUNT  0x0acu
#define INTF_LINE_COUNT   0x0b0u
#define INTF_TEAR_CHECK   0x284u
#define INTF_TEAR_SYNC    0x288u
#define INTF_TEAR_LINE    0x2b0u
#define INTF_AUTOREFRESH  0x2b4u
#define AUTOREFRESH_EN    (1u << 31)

/* SMMU & scanout constants (TB323FU CanoeP v2 DTB: apps_smmu @ 0x15000000 size 0x100000) */
#define SC_SMMU_BYTES     0x100000u
#define SC_SMR_VALID      (1u << 31)
#define SC_FSR_FAULT      (0x1feu | (1u << 30) | (1u << 31))
/* 384 pages (1.5 MiB): 81 static boot pages (panel FB + arm_vm_dp_low 0xe0000000..0xe7080000) +
 * 1 L2 page for 0x80000000..0xbfffffff + up to 11*16=176 L3 pages (11 full 32 MiB multi-layer slots) +
 * 1 L3 page (slot 7 cursor 1 MiB) = 259 worst-case <= 384 (125 pages headroom). */
#define SC_TABLE_PAGES    384u
#define SC_SLOT_BASE      0x80000000u
#define SC_SLOT_BYTES     (32u << 20)
#define SC_SLOTS          12u         /* 0x80000000..0x97ffffff (100% disjoint from dp_low 0xe0000000 & panel 0xfc800000) */
#define SC_DESKTOP_SLOTS  7u          /* Slots 0..6 for legacy single-layer baldur_dpu_map */
#define SC_CURSOR_SLOT    7u          /* Slot 7 reserved for standalone SC_CURSOR_IOVA (0x8e000000) */
#define SC_CURSOR_IOVA    (SC_SLOT_BASE + SC_CURSOR_SLOT * SC_SLOT_BYTES) /* 0x8e000000 */
#define SC_CURSOR_MAX_DIM 512u
#define SC_CURSOR_MAX_PGS 256u        /* 512 * 512 * 4 = 1 MiB */
#define SC_MAX_PIPES      4u
#define SC_MAX_CTLS       2u
#define SC_MAX_SIDE_LMS   4u
#define SC_MAX_ML_PIPES   4u          /* DP-disjoint overlay/cursor pool: VIG2, VIG3, DMA4, DMA5 */
#define SC_MAX_OV_STAGES  3u          /* Up to 3 overlay/cursor blend stages above Layer 0 base stage */

/* External DP (WujiDpHw.h) owns DMA0..DMA3 (indices 4..7, fetch bits 0..3), CTL1, LM2..LM5, INTF0.
 * Internal panel multi-layer & cursor MUST NEVER allocate any DP-reserved SSPP or CTL1. */
#define SC_DP_RESERVED_SSPP_MASK  ((1u << 4) | (1u << 5) | (1u << 6) | (1u << 7))
#define SC_DP_RESERVED_CTL        1u
#define SC_FMT_FOURCC_BGRA        0x42475241u /* 'BGRA' */
#define SC_FMT_FOURCC_UBWC_BGA    0x26424741u /* '&BGA' linear planar */

/* SSPP v13.0 REC registers (offset from SSPP base + DPU_REC0 / DPU_REC1;
 * verified against Linux drivers/gpu/drm/msm/disp/dpu1/dpu_hw_sspp_v13.c). */
#define SC_SRC_FORMAT       0x00u
#define SC_SRC_UNPACK       0x04u
#define SC_OP_MODE          0x08u
#define SC_CONST_COLOR      0x0cu
#define SC_SRC_SIZE         0x14u
#define SC_SRC_XY           0x18u
#define SC_OUT_SIZE         0x1cu
#define SC_OUT_XY           0x20u
#define SC_SW_PIX_EXT_LR    0x24u
#define SC_SW_PIX_EXT_TB    0x28u
#define SC_ODX_EXT_LR       0x40u
#define SC_ODX_EXT_TB       0x44u
#define SC_SRC0_ADDR        0x4cu
#define SC_SRC1_ADDR        0x50u
#define SC_SRC2_ADDR        0x54u
#define SC_SRC3_ADDR        0x58u
#define SC_YSTRIDE0         0x5cu
#define SC_YSTRIDE1         0x60u
#define SC_CURRENT0         0x64u
#define SC_CURRENT2         0x6cu
#define SC_CDP_CNTL         0x78u
#define SC_UBWC_STATIC_CTRL 0x90u
#define SC_ACTIVE           0xc8u
#define SC_UBWC_ERR_STATUS  0xccu
#define SC_UBWC_ERR_CLR     0xd0u
#define SC_PIPE_FLUSH       0xd4u

/* DPU v13.0 pixel formats & unpack patterns */
#define SC_FMT_LINEAR_BGRA  0x000237ffu /* 8888, SRCC3_EN=1 (per-pixel alpha), 4 Bpp, tight, linear */
#define SC_UNPACK_BGRA      0x03020001u /* memory byte order B, G, R, A */
#define SC_OP_PE_OVERRIDE   (1u << 31)

static const uint8_t dpu_lm_flush_bit[8] = { 6u, 7u, 8u, 9u, 10u, 20u, 21u, 27u };

struct dpu_sspp_desc {
	char name[5];
	uint8_t flush_bit;
	uint8_t fetch_bit;
	uint8_t src_sel_byte; /* LM FG_SRC_SEL low byte for REC0: 0x40..0x43 (VIG0..3), 0x00..0x05 (DMA0..5) */
	uint32_t base;
};

static const struct dpu_sspp_desc dpu_sspp[] = {
	{ "vig0",  0u, 16u, 0x40u, 0x2b000u },
	{ "vig1",  1u, 17u, 0x41u, 0x34000u },
	{ "vig2",  2u, 18u, 0x42u, 0x3d000u },
	{ "vig3", 18u, 19u, 0x43u, 0x46000u },
	{ "dma0", 11u,  0u, 0x00u, 0x97000u },
	{ "dma1", 12u,  1u, 0x01u, 0xa0000u },
	{ "dma2", 24u,  2u, 0x02u, 0xa9000u },
	{ "dma3", 25u,  3u, 0x03u, 0xb2000u },
	{ "dma4", 13u,  4u, 0x04u, 0xbb000u },
	{ "dma5", 14u,  5u, 0x05u, 0xc4000u },
};
#define DPU_NSSPP (sizeof(dpu_sspp) / sizeof(dpu_sspp[0]))

volatile uint32_t baldur_dpu_ml_state = 0u;

static vm_offset_t dpu_va;

uint32_t
baldur_dpu_mode(void)
{
	uint32_t mode = 1u; /* Safe default: read-only DPU survey (opt in via baldur-dpu=2 or sysctl kern.baldur_dpu=2) */
	PE_parse_boot_argn("baldur-dpu", &mode, sizeof(mode));
	return mode;
}

static inline uint32_t
dpu_rd(uint32_t off)
{
	return *(volatile uint32_t *)(dpu_va + off);
}

static inline void
dpu_wr(uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(dpu_va + off) = v;
}

static bool
dpu_mapped(void)
{
	if (!dpu_va) {
		dpu_va = dpu_map(DPU_MDSS_PA, DPU_MDSS_LEN);
	}
	return dpu_va != 0;
}

void
baldur_dpu_probe(uint64_t fb)
{
	static bool probed = false;
	if (probed) {
		return;
	}
	probed = true;
	if (!dpu_mapped()) {
		printf("BALDUR DPU: MDSS map failed\n");
		return;
	}
	printf("BALDUR DPU: MDSS hw %08x DPU top %08x ubwc static=%08x ctrl2=%08x pred=%08x\n",
	       dpu_rd(0u), dpu_rd(DPU_MDP), dpu_rd(MDSS_UBWC_STATIC),
	       dpu_rd(MDSS_UBWC_CTRL2), dpu_rd(MDSS_UBWC_PREDICT));
	uint32_t intf_used = 0;
	for (unsigned n = 0; n < 6u; n++) {
		const uint32_t c = DPU_CTL(n);
		const uint32_t intf = dpu_rd(c + CTL_INTF_ACTIVE);
		const uint32_t fetch = dpu_rd(c + CTL_FETCH_ACTIVE);
		const uint32_t pipe = dpu_rd(c + 0x12cu);
		intf_used |= intf;
		if (intf == 0u && fetch == 0u && pipe == 0u) {
			continue;
		}
		printf("BALDUR DPU: ctl%u: fl %08x intf %08x fetch %08x pipe %08x merge3d %08x dsc %08x\n",
		       n, dpu_rd(c + CTL_FLUSH), intf, fetch, pipe, dpu_rd(c + 0xe4u), dpu_rd(c + 0xe8u));
	}
	uint64_t fetch_addr = 0;
	for (unsigned p = 0; p < DPU_NSSPP; p++) {
		const uint32_t b = DPU_MDP + dpu_sspp[p].base;
		for (unsigned r = 0; r < 2u; r++) {
			const uint32_t q = b + (r ? DPU_REC1 : DPU_REC0);
			const uint32_t size = dpu_rd(q + SC_SRC_SIZE);
			const uint32_t addr = dpu_rd(q + SC_SRC0_ADDR);
			const uint32_t cur = dpu_rd(q + SC_CURRENT0);
			if (size == 0u && addr == 0u && cur == 0u) {
				continue;
			}
			if (!fetch_addr && (cur || addr)) {
				fetch_addr = cur ? cur : addr;
			}
			printf("BALDUR DPU: %s r%u: fmt %08x src %08x xy %08x out %08x addr %08x str %08x cur %08x\n",
			       dpu_sspp[p].name, r, dpu_rd(q + 0x0u), size, dpu_rd(q + SC_SRC_XY),
			       dpu_rd(q + SC_OUT_SIZE), addr, dpu_rd(q + SC_YSTRIDE0), cur);
		}
	}
	for (unsigned n = 1u; n <= 2u; n++) {
		if (!(intf_used & (1u << n))) {
			continue;
		}
		const uint32_t i = DPU_INTF(n);
		printf("BALDUR DPU: intf%u: eng %08x frame %u line %u ar %08x\n",
		       n, dpu_rd(i + INTF_TIMING_EN), dpu_rd(i + INTF_FRAME_COUNT),
		       dpu_rd(i + INTF_LINE_COUNT), dpu_rd(i + INTF_AUTOREFRESH));
	}
	(void)fb;
	(void)fetch_addr;
}

/* ---------------- Zero-copy hardware scanout ---------------- */

struct sc_pipe {
	uint32_t rec;
	uint32_t orig_addr;
	uint32_t addr_off;
	uint32_t orig_stride;
	uint32_t orig_format;
	uint32_t orig_unpack;
	uint32_t orig_op_mode;
	uint32_t orig_src_xy;
	uint32_t orig_src2;
	uint32_t orig_ystride1;
	uint32_t orig_cdp_cntl;
	uint32_t orig_ubwc_static;
	uint16_t orig_x;
	uint16_t orig_y;
	uint8_t sspp;
	uint8_t ctl_idx;
};

enum sc_slot_owner {
	SC_SLOT_FREE = 0,
	SC_SLOT_LEGACY = 1,
	SC_SLOT_ML = 2,
	SC_SLOT_CURSOR = 3,
};

struct sc_slot_info {
	bool used;
	bool quarantined;
	uint8_t owner;          /* enum sc_slot_owner */
	uint32_t base;
	uint32_t npages;
	uint32_t generation;
	uint32_t pinned_count;  /* >0 while active/in-flight on any DPU pipe */
	uint64_t valid_bytes;
};

struct sc_cursor_side {
	uint8_t active;
	uint32_t ctl_id;
	uint8_t nlms;
	uint8_t lms[SC_MAX_SIDE_LMS];
	uint32_t sspp_idx;      /* 8 = DMA4 (left), 9 = DMA5 (right) */
	uint32_t src_sel;       /* 0xc004 (DMA4) or 0xc005 (DMA5) */
	uint32_t lm_flush_mask;
	uint32_t addr, stride;
	uint16_t sx, sy, ox, oy, w, h;
};

struct sc_cursor_state {
	bool capable;
	bool split_pair;        /* true: LM0(L, bit31=0) + LM1(R, bit31=1) share [0, panel_w) via side[0] */
	bool mapped;
	uint32_t mapped_pages;
	uint64_t mapped_bytes;
	uint32_t panel_w, panel_h, half_w;
	uint32_t stage;
	uint32_t qos_regs[5];   /* copied from active VIG0 +0x28..0x38 */
	uint32_t cdp_cntl;      /* copied from active VIG0 rec0 +0x78 (SC_CDP_CNTL) */
	struct sc_cursor_side side[2];
	uint64_t sets, hides;
};

struct sc_ml_hw_pipe {
	uint8_t sspp_idx;       /* 2=vig2, 3=vig3, 8=dma4, 9=dma5 (NEVER 4..7 dma0..3!) */
	uint8_t ctl_idx;        /* index into sc.ctls[] */
	uint8_t active;         /* staged in LM & CTL_FETCH/PIPE_ACTIVE */
	uint8_t pending_off;    /* detach flushed, cleared on latch confirm */
	uint8_t stage;          /* occupied LM blend stage (0xff = none) */
	uint8_t is_cursor;      /* currently displaying cursor layer */
	uint32_t blend_op;
	uint32_t expected_iova;
	uint32_t addr, stride;
	uint16_t sx, sy, ox, oy, w, h;
};

struct sc_ml_state {
	bool capable;
	bool split_pair;        /* true: 1 unified source-split LM domain [0, panel_w) */
	uint32_t panel_w, panel_h;
	uint32_t ctl_id;
	uint8_t ctl_idx;
	uint8_t nlms;
	uint8_t lms[SC_MAX_SIDE_LMS];
	uint32_t lm_flush_mask;
	uint8_t base_stage;
	uint8_t nov_stages;
	uint8_t ov_stages[SC_MAX_OV_STAGES];
	uint32_t max_layers;
	uint32_t cur_active_layers;
	uint8_t npool;          /* number of available DP-disjoint overlay/cursor pipes */
	uint8_t cursor_pool_idx;/* index into hw_pipes[] for DMA4 (0xff if unavailable) */
	struct sc_ml_hw_pipe hw_pipes[SC_MAX_ML_PIPES];
	uint32_t pending_flush[SC_MAX_CTLS];
	uint32_t pending_l0_iova;
	uint32_t pending_l0_stride;
	uint32_t shown_slot_mask;
	uint32_t pending_slot_mask;
	uint32_t pending_slot_gen[SC_SLOTS];
	uint32_t gen;
	uint32_t pending_gen;
	uint32_t latched_gen;
	uint64_t flip_start_abs;
	bool pending_active;
	bool faulted;
	uint64_t flips, fast_flips;
};

static struct {
	bool ready;
	bool direct_ml_mode;
	bool on_panel;
	bool panel_confirmed;
	bool kick;
	bool last_ubwc;
	vm_offset_t smmu;
	ArmSmmu4KMmio mmio;
	ArmSmmu4KIo io;
	ArmSmmu4KConfig tcfg;
	ArmSmmu4KResult tables;
	ArmSmmu4KContextConfig ctx;
	vm_offset_t tva;
	uint64_t tpa;
	uint64_t panel_lo, panel_hi;
	unsigned tnext, bank, smr;
	uint32_t panel_s2cr, cb_off;
	unsigned nctls;
	uint32_t ctls[SC_MAX_CTLS];
	uint32_t ctl_flush[SC_MAX_CTLS];
	uint32_t intf;
	unsigned npipes;
	struct sc_pipe pipes[SC_MAX_PIPES];
	struct sc_slot_info slots[SC_SLOTS];
	uint32_t legacy_shown_mask;
	uint32_t legacy_pending_mask;
	struct sc_cursor_state cur;
	struct sc_ml_state ml;
	int wait_sleep_chan;
	uint64_t shows, latches, latch_us, latch_max_us, timeouts, faults, maps, map_failures, ubwc_flips;
} sc;

/* BEGIN_BALDUR_DPU_TOPOLOGY_CHECK */
struct baldur_dpu_topo_info {
	uint32_t nctls;
	uint32_t ctls[SC_MAX_CTLS];
	uint32_t ctl_intf_active;   /* raw CTL_INTF_ACTIVE on CTL_0 */
	uint32_t ctl_layer_active;  /* raw CTL_LAYER_ACTIVE on CTL_0 */
	uint32_t ctl_fetch_active;  /* raw unfiltered CTL_FETCH_ACTIVE on CTL_0 */
	uint32_t ctl_pipe_active;   /* raw unfiltered CTL_PIPE_ACTIVE on CTL_0 */
	uint32_t intf;              /* selected primary DSI INTF (1 or 2) */
	uint32_t npipes;
	uint8_t pipe_sspp[SC_MAX_PIPES];
};

/* Raw, unfiltered CTL_0 topology check (runs BEFORE FB-address pipe filtering!).
 * Rejects takeover if ANY non-DSI/INTF_0 bit is set, LM mask != 0x3, or ANY pipe
 * outside {VIG_0 (bit 16), VIG_1 (bit 17)} is active in raw CTL_FETCH_ACTIVE or
 * CTL_PIPE_ACTIVE (e.g. DMA_0 in 0x30001 pointing outside the boot FB). */
static bool
sc_validate_raw_ctl0_topology(uint32_t ctl_intf_active, uint32_t ctl_layer_active,
                              uint32_t ctl_fetch_active, uint32_t ctl_pipe_active)
{
	const uint32_t dsi_mask = (1u << 1) | (1u << 2);
	const uint32_t vig01_mask = (1u << 16) | (1u << 17);
	if ((ctl_intf_active & dsi_mask) == 0u || (ctl_intf_active & ~dsi_mask) != 0u) {
		return false;
	}
	if (ctl_layer_active != 0x3u) {
		return false;
	}
	if ((ctl_fetch_active & vig01_mask) == 0u || (ctl_fetch_active & ~vig01_mask) != 0u) {
		return false;
	}
	if ((ctl_pipe_active & ~vig01_mask) != 0u) {
		return false;
	}
	return true;
}

/* Strict WujiDp topology isolation: internal panel takeover MUST own ONLY CTL_0,
 * LM_0 + LM_1 (mask == 0x3), pure DSI INTF (INTF_1 and/or INTF_2, never INTF_0),
 * raw CTL_FETCH_ACTIVE/CTL_PIPE_ACTIVE strictly in {VIG_0, VIG_1}, and discovered
 * boot pipes strictly in VIG_0/VIG_1 (explicitly rejecting DMA_0..DMA_3,
 * CTL_1, LM_2..LM_5 reserved for external DP). */
static bool
sc_validate_panel_topology(const struct baldur_dpu_topo_info *t)
{
	if (!t) {
		return false;
	}
	if (t->nctls != 1u || t->ctls[0] != 0u) {
		return false;
	}
	if (!sc_validate_raw_ctl0_topology(t->ctl_intf_active, t->ctl_layer_active,
	                                   t->ctl_fetch_active, t->ctl_pipe_active)) {
		return false;
	}
	if (t->intf != 1u && t->intf != 2u) {
		return false;
	}
	if (t->npipes == 0u || t->npipes > SC_MAX_PIPES) {
		return false;
	}
	for (uint32_t i = 0u; i < t->npipes; i++) {
		if (t->pipe_sspp[i] != 0u && t->pipe_sspp[i] != 1u) {
			return false;
		}
	}
	return true;
}
/* END_BALDUR_DPU_TOPOLOGY_CHECK */

/* BEGIN_BALDUR_DPU_ML_PLANNER */
struct baldur_dpu_ml_caps {
	uint32_t panel_w;
	uint32_t panel_h;
	uint32_t max_layers;
	uint8_t nov_stages;
	uint8_t ov_stages[SC_MAX_OV_STAGES];
	uint8_t npool;
	uint8_t pool_sspp[SC_MAX_ML_PIPES]; /* SSPP indices (NEVER 4..7 dma0..3) */
	uint8_t cursor_pool_idx;            /* pool slot of DMA4, or 0xff */
};

struct baldur_dpu_ml_assignment {
	bool valid;
	uint32_t active_count;
	bool pipe_used[SC_MAX_ML_PIPES];
	uint8_t pipe_layer[SC_MAX_ML_PIPES];
	uint8_t pipe_stage[SC_MAX_ML_PIPES];
	uint32_t pipe_blend[SC_MAX_ML_PIPES];
	bool pipe_is_cursor[SC_MAX_ML_PIPES];
};

static inline bool
sc_ml_format_supported(uint32_t fourcc, uint32_t planes)
{
	return (fourcc == SC_FMT_FOURCC_BGRA && planes == 0u) ||
	       (fourcc == SC_FMT_FOURCC_UBWC_BGA && planes <= 1u);
}

static inline bool
sc_ml_sspp_is_dp_reserved(uint8_t sspp_idx)
{
	return sspp_idx >= 10u || ((SC_DP_RESERVED_SSPP_MASK & (1u << sspp_idx)) != 0u);
}

static bool
sc_ml_plan_frame(const struct baldur_dpu_ml_caps *caps,
                 const struct baldur_dpu_ml_layer *layers, uint32_t count,
                 uint32_t background_argb, bool allow_cursor,
                 struct baldur_dpu_ml_assignment *out)
{
	(void)background_argb;
	if (!caps || !layers || !out || count == 0u || count > BALDUR_DPU_MAX_LAYERS ||
	    caps->max_layers == 0u || caps->panel_w == 0u || caps->panel_h == 0u) {
		return false;
	}
	/* Trim trailing empty/disabled layer slots (GopFramebuffer pads arrays to kMaxLayers=4). */
	uint32_t eff_count = count;
	while (eff_count > 0u && !layers[eff_count - 1u].active) {
		eff_count--;
	}
	if (eff_count == 0u) {
		return false;
	}
	memset(out, 0, sizeof(*out));

	/* Layer 0 MUST be active, linear BGRA/'&BGA', unscaled, full-panel (drives boot VIG0+VIG1). */
	const struct baldur_dpu_ml_layer *l0 = &layers[0];
	if (!l0->active || !sc_ml_format_supported(l0->format, l0->planes) ||
	    l0->sx != 0u || l0->sy != 0u || l0->dx != 0u || l0->dy != 0u ||
	    l0->sw != caps->panel_w || l0->sh != caps->panel_h ||
	    l0->dw != caps->panel_w || l0->dh != caps->panel_h ||
	    l0->stride < (uint32_t)caps->panel_w * 4u || l0->stride >= 0x10000u ||
	    (l0->stride & 3u) != 0u) {
		return false;
	}
	out->active_count = 1u;

	uint8_t ov_stage_cursor = 0u;
	bool used_pool[SC_MAX_ML_PIPES] = { false, false, false, false };

	for (uint32_t l = 1u; l < eff_count; l++) {
		const struct baldur_dpu_ml_layer *ly = &layers[l];
		if (!ly->active) {
			continue;
		}
		if (out->active_count >= caps->max_layers) {
			return false;
		}
		if (!sc_ml_format_supported(ly->format, ly->planes) ||
		    ly->sw == 0u || ly->sh == 0u || ly->dw == 0u || ly->dh == 0u ||
		    ly->sw != ly->dw || ly->sh != ly->dh ||
		    (uint32_t)ly->dx + (uint32_t)ly->dw > caps->panel_w ||
		    (uint32_t)ly->dy + (uint32_t)ly->dh > caps->panel_h ||
		    ly->stride < ((uint32_t)ly->sx + (uint32_t)ly->sw) * 4u ||
		    ly->stride >= 0x10000u || (ly->stride & 3u) != 0u) {
			return false;
		}
		if (ly->is_cursor) {
			if (!allow_cursor || ly->dw > SC_CURSOR_MAX_DIM || ly->dh > SC_CURSOR_MAX_DIM) {
				return false;
			}
		}
		if (ov_stage_cursor >= caps->nov_stages) {
			return false;
		}

		uint8_t pick = 0xffu;
		if (ly->is_cursor && caps->cursor_pool_idx < caps->npool &&
		    !used_pool[caps->cursor_pool_idx]) {
			pick = caps->cursor_pool_idx;
		} else {
			/* Prefer non-cursor SSPPs (VIG2, VIG3, DMA5) first so DMA4 stays free for cursor. */
			for (uint8_t k = 0u; k < caps->npool; k++) {
				if (used_pool[k] || k == caps->cursor_pool_idx) continue;
				if (sc_ml_sspp_is_dp_reserved(caps->pool_sspp[k])) continue;
				pick = k;
				break;
			}
			if (pick == 0xffu && caps->cursor_pool_idx < caps->npool &&
			    !used_pool[caps->cursor_pool_idx] &&
			    !sc_ml_sspp_is_dp_reserved(caps->pool_sspp[caps->cursor_pool_idx])) {
				pick = caps->cursor_pool_idx;
			}
		}
		if (pick == 0xffu || sc_ml_sspp_is_dp_reserved(caps->pool_sspp[pick])) {
			return false;
		}

		used_pool[pick] = true;
		out->pipe_used[pick] = true;
		out->pipe_layer[pick] = (uint8_t)l;
		out->pipe_stage[pick] = caps->ov_stages[ov_stage_cursor++];
		out->pipe_blend[pick] = ly->is_cursor ? LM_BLEND_COVERAGE : LM_BLEND_PREMULTI;
		out->pipe_is_cursor[pick] = ly->is_cursor;
		out->active_count++;
	}

	out->valid = true;
	return true;
}
/* END_BALDUR_DPU_ML_PLANNER */

/* BEGIN_BALDUR_DPU_SMMU_RANGES */
static bool
sc_build_init_ranges(uint64_t panel_lo, uint64_t panel_hi,
                     uint64_t dp_base, uint64_t dp_bytes,
                     ArmSmmu4KRange out[2], size_t *out_count,
                     size_t *out_leaf_budget)
{
	const ArmSmmu4KRange panel = {
		panel_lo, panel_lo, panel_hi - panel_lo, ArmSmmu4KRead, 0u, 2u
	};
	size_t leaves = (size_t)((panel_hi - panel_lo) / 0x1000u);
	bool use_dp = false;

	if (dp_base != 0u && dp_bytes != 0u &&
	    ((dp_base | dp_bytes) & 0xfffu) == 0u &&
	    dp_base < 0x100000000ull &&
	    dp_bytes <= 0x100000000ull - dp_base) {
		const uint64_t dp_end = dp_base + dp_bytes;
		const uint64_t slot_lo = SC_SLOT_BASE;
		const uint64_t slot_hi = SC_SLOT_BASE + (uint64_t)SC_SLOTS * SC_SLOT_BYTES;
		const bool disjoint_slots = (dp_end <= slot_lo || dp_base >= slot_hi);
		const bool disjoint_panel = (dp_end <= panel_lo || dp_base >= panel_hi);
		if (disjoint_slots && disjoint_panel) {
			use_dp = true;
		}
	}

	if (use_dp) {
		const ArmSmmu4KRange dp = {
			dp_base, dp_base, dp_bytes, ArmSmmu4KRead, 0u, 2u
		};
		leaves += (size_t)(dp_bytes / 0x1000u);
		if (dp_base < panel_lo) {
			out[0] = dp;
			out[1] = panel;
		} else {
			out[0] = panel;
			out[1] = dp;
		}
		*out_count = 2u;
	} else {
		out[0] = panel;
		*out_count = 1u;
	}
	*out_leaf_budget = leaves;
	return use_dp;
}
/* END_BALDUR_DPU_SMMU_RANGES */

static bool dpu_vb_wait_begin(uint32_t *out_seq, uint64_t *out_irqs);
static void dpu_vb_wait_end(void);
static bool dpu_vb_wait_sleep_step(uint32_t *io_seq, uint64_t *io_irqs, uint32_t timeout_us);

static inline uint32_t
sc_rd(uint32_t off)
{
	return *(volatile uint32_t *)(sc.smmu + off);
}

static inline void
sc_wr(uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(sc.smmu + off) = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static LCK_GRP_DECLARE(sc_pt_grp, "baldur-dpu-pt");
static LCK_MTX_DECLARE(sc_pt_mtx, &sc_pt_grp);
static LCK_MTX_DECLARE(sc_ctl_mtx, &sc_pt_grp);
static LCK_MTX_DECLARE(dpu_vb_reg_mtx, &sc_pt_grp);

/* Slot pin / unpin / quarantine helpers. Caller MUST hold sc_pt_mtx.
 * Global lock order when both locks are taken: sc_ctl_mtx BEFORE sc_pt_mtx. */
static void
sc_slot_pin_mask_locked(uint32_t mask)
{
	for (unsigned i = 0u; i < SC_SLOTS; i++) {
		if ((mask & (1u << i)) != 0u) {
			sc.slots[i].pinned_count++;
		}
	}
}

static void
sc_slot_unpin_mask_locked(uint32_t mask)
{
	for (unsigned i = 0u; i < SC_SLOTS; i++) {
		if ((mask & (1u << i)) != 0u && sc.slots[i].pinned_count > 0u) {
			sc.slots[i].pinned_count--;
		}
	}
}

static void
sc_slot_quarantine_mask_locked(uint32_t mask)
{
	for (unsigned i = 0u; i < SC_SLOTS; i++) {
		if ((mask & (1u << i)) != 0u) {
			sc.slots[i].quarantined = true;
		}
	}
}

/* Caller MUST hold sc_pt_mtx. */
static bool
sc_map_locked(uint64_t iova, const uint64_t *pages, uint32_t npages)
{
	const uint64_t pool = sc.tables.root_physical;
	const uint64_t out_limit = 1ull << sc.tcfg.output_bits;
	/* L3 valid page, AttrIndx=0 (MAIR0 0x44 NC), AP=RO, SH=OS, AF=1, nG=1, UXN+PXN */
	const uint64_t attr = (1u << 11) | (1u << 10) | (2u << 8) | (1u << 7) | (1u << 6) | 3u | (3ull << 53);
	const unsigned in = sc.tcfg.input_bits, start = sc.tables.start_level;
	for (uint32_t i = 0; i < npages; i++) {
		const uint64_t va = iova + 0x1000ull * i;
		const uint64_t page = pages[i];
		if ((page & 0xfffu) != 0u || page >= out_limit) {
			printf("BALDUR DPU: map bad pa %#llx (oas %u)\n", (unsigned long long)page, sc.tcfg.output_bits);
			return false;
		}
		uint64_t *t = (uint64_t *)sc.tva;
		for (unsigned level = start; level < 3u; level++) {
			const unsigned shift = 39u - 9u * level;
			const unsigned width = level == start ? in - shift : 9u;
			uint64_t *e = &t[(va >> shift) & ((1u << width) - 1u)];
			if (!*e) {
				if (sc.tnext >= SC_TABLE_PAGES) {
					printf("BALDUR DPU: table pool full at iova %#llx\n", (unsigned long long)va);
					return false;
				}
				*e = (pool + 0x1000ull * sc.tnext++) | 3u;
				clean_dcache64((addr64_t)(pool + ((vm_offset_t)e - sc.tva)), 8u, TRUE);
			}
			t = (uint64_t *)(sc.tva + ((*e & 0xfffffffff000ull) - pool));
		}
		uint64_t *leaf = &t[(va >> 12) & 511u];
		*leaf = (page & 0xfffffffff000ull) | attr;
		clean_dcache64((addr64_t)(pool + ((vm_offset_t)leaf - sc.tva)), 8u, TRUE);
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	ArmSmmu4KProgramResult r;
	return ArmSmmu4KInvalidateAllOwnedContext(&sc.io, sc.bank, &sc.ctx, 1000u, &r) == ArmSmmu4KSuccess;
}

/* Caller MUST hold sc_pt_mtx. */
static bool
sc_unmap_locked(uint64_t iova, uint32_t npages)
{
	const uint64_t pool = sc.tables.root_physical;
	const unsigned in = sc.tcfg.input_bits, start = sc.tables.start_level;
	for (uint32_t i = 0; i < npages; i++) {
		const uint64_t va = iova + 0x1000ull * i;
		uint64_t *t = (uint64_t *)sc.tva;
		for (unsigned level = start; level < 3u && t; level++) {
			const unsigned shift = 39u - 9u * level;
			const unsigned width = level == start ? in - shift : 9u;
			const uint64_t e = t[(va >> shift) & ((1u << width) - 1u)];
			t = e ? (uint64_t *)(sc.tva + ((e & 0xfffffffff000ull) - pool)) : NULL;
		}
		if (t) {
			t[(va >> 12) & 511u] = 0;
			clean_dcache64((addr64_t)(pool + ((vm_offset_t)&t[(va >> 12) & 511u] - sc.tva)), 8u, TRUE);
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	ArmSmmu4KProgramResult r;
	return ArmSmmu4KInvalidateAllOwnedContext(&sc.io, sc.bank, &sc.ctx, 1000u, &r) == ArmSmmu4KSuccess;
}

static bool
sc_flush_idle(void)
{
	for (unsigned i = 0; i < 250u; i++) {
		bool busy = false;
		for (unsigned c = 0; c < sc.nctls; c++) {
			const uint32_t mask = sc.ctl_flush[c] | sc.ml.pending_flush[c];
			if ((dpu_rd(DPU_CTL(sc.ctls[c]) + CTL_FLUSH) & mask) != 0u) {
				busy = true;
				break;
			}
		}
		if (!busy) {
			return true;
		}
		delay(100);
	}
	return false;
}

static void
sc_commit_extra(const uint32_t extra_ctl_flush[SC_MAX_CTLS])
{
	__asm__ volatile ("dsb sy" ::: "memory");
	for (unsigned c = 0; c < sc.nctls; c++) {
		const uint32_t m = sc.ctl_flush[c] | (extra_ctl_flush ? extra_ctl_flush[c] : 0u);
		dpu_wr(DPU_CTL(sc.ctls[c]) + CTL_FLUSH, m);
	}
	if (sc.kick) {
		__asm__ volatile ("dsb sy" ::: "memory");
		for (unsigned c = 0; c < sc.nctls; c++) {
			dpu_wr(DPU_CTL(sc.ctls[c]) + CTL_START, 1u);
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
sc_commit(void)
{
	sc_commit_extra(NULL);
}

static void sc_cursor_detach_hw_locked(bool flush_now, uint32_t extra_ctl_flush[SC_MAX_CTLS]);
static bool sc_cursor_wait_idle_locked(const uint32_t side_flush[2]);
static bool sc_ml_detach_all_locked(uint32_t extra_ctl_flush[SC_MAX_CTLS]);
static bool sc_pipes_at(uint32_t addr);

/* Caller MUST hold sc_ctl_mtx. Verify every detached ML pipe has CTL_FETCH_ACTIVE & CTL_PIPE_ACTIVE cleared. */
static bool
sc_ml_pipes_fetch_idle_locked(void)
{
	if (!sc.ml.capable || !dpu_va) {
		return true;
	}
	const uint32_t ctl = DPU_CTL(sc.ml.ctl_id);
	const uint32_t fetch = dpu_rd(ctl + CTL_FETCH_ACTIVE);
	const uint32_t pipe = dpu_rd(ctl + CTL_PIPE_ACTIVE);
	for (uint8_t k = 0u; k < sc.ml.npool; k++) {
		const struct sc_ml_hw_pipe *hp = &sc.ml.hw_pipes[k];
		if (!hp->active && !hp->pending_off) continue;
		const uint32_t fbit = 1u << dpu_sspp[hp->sspp_idx].fetch_bit;
		if ((fetch & fbit) != 0u || (pipe & fbit) != 0u) {
			return false;
		}
	}
	return true;
}

static bool
sc_restore_panel_pipes(void)
{
	lck_mtx_lock(&sc_ctl_mtx);
	uint32_t extra_flush[SC_MAX_CTLS] = { 0u, 0u };
	const bool had_cursor = sc.cur.capable && (sc.cur.side[0].active || sc.cur.side[1].active);
	if (had_cursor) {
		sc_cursor_detach_hw_locked(false, extra_flush);
	}
	const bool had_ml = sc_ml_detach_all_locked(extra_flush);
	for (unsigned p = 0; p < sc.npipes; p++) {
		const uint32_t rec = sc.pipes[p].rec;
		dpu_wr(rec + SC_SRC_FORMAT, sc.pipes[p].orig_format);
		dpu_wr(rec + SC_SRC_UNPACK, sc.pipes[p].orig_unpack);
		dpu_wr(rec + SC_OP_MODE, sc.pipes[p].orig_op_mode);
		dpu_wr(rec + SC_SRC_XY, sc.pipes[p].orig_src_xy);
		dpu_wr(rec + SC_SRC0_ADDR, sc.pipes[p].orig_addr);
		dpu_wr(rec + SC_SRC2_ADDR, sc.pipes[p].orig_src2);
		dpu_wr(rec + SC_YSTRIDE0, sc.pipes[p].orig_stride);
		dpu_wr(rec + SC_YSTRIDE1, sc.pipes[p].orig_ystride1);
		dpu_wr(rec + SC_CDP_CNTL, sc.pipes[p].orig_cdp_cntl);
		dpu_wr(rec + SC_UBWC_STATIC_CTRL, sc.pipes[p].orig_ubwc_static);
	}
	sc.last_ubwc = false;
	sc_commit_extra(extra_flush);

	bool cursor_ok = true;
	if (had_cursor) {
		uint32_t cur_masks[2] = {
			sc.cur.side[0].active ? ((1u << dpu_sspp[sc.cur.side[0].sspp_idx].flush_bit) | sc.cur.side[0].lm_flush_mask | CTL_ACTIVE_BIT) : 0u,
			sc.cur.side[1].active ? ((1u << dpu_sspp[sc.cur.side[1].sspp_idx].flush_bit) | sc.cur.side[1].lm_flush_mask | CTL_ACTIVE_BIT) : 0u,
		};
		cursor_ok = sc_cursor_wait_idle_locked(cur_masks);
		if (cursor_ok) {
			sc.cur.side[0].active = 0u;
			sc.cur.side[1].active = 0u;
		}
	}

	/* Wait up to 20 ms for ALL relevant CTL flushes (boot + ML overlays), boot pipe
	 * CURRENT0 == orig_addr, AND ML detached pipes fetch-idle! */
	bool all_idle = false;
	for (unsigned step = 0u; step < 200u; step++) {
		bool busy = false;
		for (unsigned c = 0u; c < sc.nctls; c++) {
			const uint32_t check_mask = sc.ctl_flush[c] | extra_flush[c] | sc.ml.pending_flush[c];
			if (check_mask && (dpu_rd(DPU_CTL(sc.ctls[c]) + CTL_FLUSH) & check_mask) != 0u) {
				busy = true;
				break;
			}
		}
		if (!busy && sc_pipes_at(0u) && (!had_ml || sc_ml_pipes_fetch_idle_locked())) {
			all_idle = true;
			break;
		}
		delay(100);
	}

	if (cursor_ok && all_idle) {
		for (unsigned k = 0u; k < sc.ml.npool; k++) {
			sc.ml.hw_pipes[k].active = 0u;
			sc.ml.hw_pipes[k].pending_off = 0u;
			sc.ml.hw_pipes[k].stage = 0xffu;
			sc.ml.hw_pipes[k].is_cursor = 0u;
			sc.ml.hw_pipes[k].blend_op = 0u;
			sc.ml.hw_pipes[k].expected_iova = 0u;
		}
		sc.ml.pending_active = false;
		sc.ml.pending_gen = 0u;
		sc.ml.latched_gen = 0u;
		sc.ml.gen++;
		if (sc.ml.gen == 0u) sc.ml.gen = 1u;
		sc.ml.pending_flush[0] = 0u;
		sc.ml.pending_flush[1] = 0u;
		sc.ml.cur_active_layers = 0u;
		/* Decrement shown and pending slot masks INDEPENDENTLY so a slot pinned in
		 * both (pinned_count == 2) cleanly decrements twice back to 0! */
		lck_mtx_lock(&sc_pt_mtx);
		sc_slot_unpin_mask_locked(sc.ml.shown_slot_mask);
		sc_slot_unpin_mask_locked(sc.ml.pending_slot_mask);
		sc_slot_unpin_mask_locked(sc.legacy_shown_mask);
		sc_slot_unpin_mask_locked(sc.legacy_pending_mask);
		sc.ml.shown_slot_mask = 0u;
		sc.ml.pending_slot_mask = 0u;
		sc.legacy_shown_mask = 0u;
		sc.legacy_pending_mask = 0u;
		lck_mtx_unlock(&sc_pt_mtx);
		sc.on_panel = true;
		sc.panel_confirmed = true;
		lck_mtx_unlock(&sc_ctl_mtx);
		return true;
	}

	/* Withdraw timed out: NEVER clear in-flight pipe/slot state or report panel_confirmed!
	 * Quarantine every in-flight slot so DMA can NEVER read freed/reused pages. */
	uint32_t qmask = sc.ml.shown_slot_mask | sc.ml.pending_slot_mask |
	                 sc.legacy_shown_mask | sc.legacy_pending_mask;
	if (had_cursor && !cursor_ok) {
		qmask |= (1u << SC_CURSOR_SLOT);
	}
	lck_mtx_lock(&sc_pt_mtx);
	sc_slot_quarantine_mask_locked(qmask);
	lck_mtx_unlock(&sc_pt_mtx);
	sc.on_panel = false;
	sc.panel_confirmed = false;
	printf("BALDUR DPU: panel withdraw timeout (cursor_ok=%u all_idle=%u) -> quarantined slots=0x%04x\n",
	       cursor_ok ? 1u : 0u, all_idle ? 1u : 0u, qmask);
	lck_mtx_unlock(&sc_ctl_mtx);
	return false;
}

/* Discover unused DP-disjoint SSPPs (VIG2, VIG3, DMA4, DMA5) and free LM blend stages
 * across the active panel mixers. Strictly excludes DMA0..DMA3 + CTL1 owned by WujiDp. */
static void
sc_ml_and_cursor_discover(uint32_t w, uint32_t h)
{
	memset(&sc.cur, 0, sizeof(sc.cur));
	memset(&sc.ml, 0, sizeof(sc.ml));
	if (w < 64u || h < 64u || (w & 1u) != 0u) {
		return;
	}

	/* Collect active SSPP fetch/pipe bits across ALL 6 CTLs to guarantee zero collision. */
	uint32_t busy_fetch = 0u;
	for (unsigned c = 0u; c < 6u; c++) {
		const uint32_t base = DPU_CTL(c);
		busy_fetch |= dpu_rd(base + CTL_FETCH_ACTIVE) | dpu_rd(base + CTL_PIPE_ACTIVE);
	}
	uint32_t boot_sspp_mask = 0u;
	for (unsigned p = 0u; p < sc.npipes; p++) {
		boot_sspp_mask |= (1u << sc.pipes[p].sspp);
	}

	/* Snapshot QoS and CDP_CNTL defaults from the first active panel SSPP pipe. */
	const uint32_t ref_sspp = DPU_MDP + dpu_sspp[sc.pipes[0].sspp].base;
	for (unsigned q = 0u; q < 5u; q++) {
		sc.cur.qos_regs[q] = dpu_rd(ref_sspp + 0x28u + q * 4u);
	}
	sc.cur.cdp_cntl = sc.pipes[0].orig_cdp_cntl;

	/* Strict WujiDp isolation: internal panel ML/cursor requires CTL_0 only, LM_0+LM_1 (mask 0x3) only,
	 * and boot pipes strictly in VIG_0/VIG_1 (never CTL_1, LM_2..LM_5, or DMA_0..DMA_3). */
	if (sc.nctls != 1u || sc.ctls[0] != 0u) {
		return;
	}
	for (unsigned p = 0u; p < sc.npipes; p++) {
		if (sc.pipes[p].sspp != 0u && sc.pipes[p].sspp != 1u) {
			return;
		}
	}

	/* Discover active panel LMs grouped by left (LM_OP_MODE bit 31 = 0) vs right (bit 31 = 1). */
	uint32_t left_w = 0u, right_w = 0u;
	uint8_t left_lms[SC_MAX_SIDE_LMS] = { 0 }, right_lms[SC_MAX_SIDE_LMS] = { 0 };
	uint8_t nleft = 0u, nright = 0u;
	uint32_t left_ctl = 0u, right_ctl = 0u;
	uint8_t left_ctl_idx = 0u;
	uint32_t left_flush = 0u, right_flush = 0u;

	for (unsigned ci = 0u; ci < sc.nctls; ci++) {
		const uint32_t ctl_id = sc.ctls[ci];
		if (ctl_id != 0u) {
			return; /* Internal panel must own CTL_0 only (CTL_1 is reserved for WujiDp) */
		}
		const uint32_t lmask = dpu_rd(DPU_CTL(ctl_id) + CTL_LAYER_ACTIVE);
		if (lmask != 0x3u) {
			return; /* Strictly LM_0 + LM_1 only (reject LM_2..LM_5 reserved for WujiDp) */
		}
		for (unsigned m = 0u; m < 2u; m++) {
			if (!(lmask & (1u << m))) continue;
			const uint32_t lm_base = DPU_LM(m);
			const uint32_t op = dpu_rd(lm_base + LM_OP_MODE);
			const uint32_t out_sz = dpu_rd(lm_base + LM_OUT_SIZE);
			const uint32_t out_w = out_sz & 0xffffu;
			const uint32_t out_h = out_sz >> 16;
			if (out_w == 0u || out_h != h) {
				return;
			}
			const bool is_right = (op & (1u << 31)) != 0u;
			if (!is_right) {
				if (nleft == 0u) {
					left_ctl = ctl_id;
					left_ctl_idx = (uint8_t)ci;
				} else if (left_ctl != ctl_id) {
					return;
				}
				if (nleft >= SC_MAX_SIDE_LMS) return;
				if (left_w && left_w != out_w) return;
				left_w = out_w;
				left_lms[nleft++] = (uint8_t)m;
				left_flush |= (1u << dpu_lm_flush_bit[m]);
			} else {
				if (nright == 0u) {
					right_ctl = ctl_id;
				} else if (right_ctl != ctl_id) {
					return;
				}
				if (nright >= SC_MAX_SIDE_LMS) return;
				if (right_w && right_w != out_w) return;
				right_w = out_w;
				right_lms[nright++] = (uint8_t)m;
				right_flush |= (1u << dpu_lm_flush_bit[m]);
			}
		}
	}
	if (nleft == 0u || nright == 0u || left_w == 0u || right_w == 0u || left_w + right_w != w) {
		return;
	}

	/* Check whether left + right form a single source-split pair on the same CTL
	 * (TB323FU live topology: LM0 bit31=0 952px + LM1 bit31=1 952px on CTL0 = 1904px).
	 * In a source-split pair, both mixers share ONE coordinate space [0, w) so a single
	 * SSPP (width <= 2560) staged in BOTH mixers renders seamlessly across the x=952 seam. */
	const bool is_split_pair = (nleft == 1u && nright == 1u && left_ctl == right_ctl && w <= 2560u);

	uint8_t all_lms[SC_MAX_SIDE_LMS] = { 0 };
	uint8_t nall_lms = 0u;
	for (unsigned i = 0u; i < nleft && nall_lms < SC_MAX_SIDE_LMS; i++) all_lms[nall_lms++] = left_lms[i];
	for (unsigned i = 0u; i < nright && nall_lms < SC_MAX_SIDE_LMS; i++) all_lms[nall_lms++] = right_lms[i];

	/* Discover highest occupied base stage (boot pipes) and strictly ascending free stages above it. */
	uint8_t base_stage = 0u;
	bool saw_base = false;
	for (uint32_t s = 0u; s < 11u; s++) {
		for (unsigned i = 0u; i < nall_lms; i++) {
			if (dpu_rd(DPU_LM(all_lms[i]) + LM_STAGE_OFF(s) + LM_FG_SRC_SEL) != LM_NO_SOURCE) {
				base_stage = (uint8_t)s;
				saw_base = true;
			}
		}
	}
	const uint32_t first_free = saw_base ? ((uint32_t)base_stage + 1u) : 1u;
	uint8_t free_stages[SC_MAX_OV_STAGES] = { 0 };
	uint8_t nfree = 0u;
	for (uint32_t s = first_free; s < 11u && nfree < SC_MAX_OV_STAGES; s++) {
		bool free_all = true;
		for (unsigned i = 0u; i < nall_lms; i++) {
			if (dpu_rd(DPU_LM(all_lms[i]) + LM_STAGE_OFF(s) + LM_FG_SRC_SEL) != LM_NO_SOURCE) {
				free_all = false;
				break;
			}
		}
		if (free_all) {
			free_stages[nfree++] = (uint8_t)s;
		}
	}
	if (nfree == 0u) {
		return;
	}

	/* Configure hardware cursor state (DMA4 for source-split pair; DMA4 + DMA5 for 2-link). */
	const bool dma4_free = !((busy_fetch & (1u << dpu_sspp[8].fetch_bit)) || (boot_sspp_mask & (1u << 8)));
	const bool dma5_free = !((busy_fetch & (1u << dpu_sspp[9].fetch_bit)) || (boot_sspp_mask & (1u << 9)));
	if (dma4_free && (is_split_pair || dma5_free)) {
		sc.cur.split_pair = is_split_pair;
		sc.cur.panel_w = w;
		sc.cur.panel_h = h;
		sc.cur.half_w = left_w;
		sc.cur.stage = free_stages[nfree - 1u]; /* highest free overlay stage */
		if (is_split_pair) {
			sc.cur.side[0].ctl_id = left_ctl;
			sc.cur.side[0].nlms = nall_lms;
			for (unsigned i = 0u; i < nall_lms; i++) sc.cur.side[0].lms[i] = all_lms[i];
			sc.cur.side[0].sspp_idx = 8u; /* DMA4 */
			sc.cur.side[0].src_sel = 0xc000u | dpu_sspp[8].src_sel_byte;
			sc.cur.side[0].lm_flush_mask = left_flush | right_flush;
			sc.cur.side[1].nlms = 0u;
		} else {
			sc.cur.side[0].ctl_id = left_ctl;
			sc.cur.side[0].nlms = nleft;
			for (unsigned i = 0u; i < nleft; i++) sc.cur.side[0].lms[i] = left_lms[i];
			sc.cur.side[0].sspp_idx = 8u; /* DMA4 */
			sc.cur.side[0].src_sel = 0xc000u | dpu_sspp[8].src_sel_byte;
			sc.cur.side[0].lm_flush_mask = left_flush;
			sc.cur.side[1].ctl_id = right_ctl;
			sc.cur.side[1].nlms = nright;
			for (unsigned i = 0u; i < nright; i++) sc.cur.side[1].lms[i] = right_lms[i];
			sc.cur.side[1].sspp_idx = 9u; /* DMA5 */
			sc.cur.side[1].src_sel = 0xc000u | dpu_sspp[9].src_sel_byte;
			sc.cur.side[1].lm_flush_mask = right_flush;
		}
		sc.cur.capable = true;
	}

	/* Configure DP-disjoint multi-layer composition pool for source-split panel.
	 * Candidate SSPPs: VIG2(2), VIG3(3), DMA4(8), DMA5(9). DMA0..DMA3(4..7) are NEVER touched! */
	if (is_split_pair) {
		static const uint8_t candidates[SC_MAX_ML_PIPES] = { 2u, 3u, 8u, 9u };
		sc.ml.split_pair = true;
		sc.ml.panel_w = w;
		sc.ml.panel_h = h;
		sc.ml.ctl_id = left_ctl;
		sc.ml.ctl_idx = left_ctl_idx;
		sc.ml.nlms = nall_lms;
		for (unsigned i = 0u; i < nall_lms; i++) sc.ml.lms[i] = all_lms[i];
		sc.ml.lm_flush_mask = left_flush | right_flush;
		sc.ml.base_stage = base_stage;
		sc.ml.nov_stages = nfree;
		for (unsigned i = 0u; i < nfree; i++) sc.ml.ov_stages[i] = free_stages[i];
		sc.ml.cursor_pool_idx = 0xffu;

		for (unsigned c = 0u; c < SC_MAX_ML_PIPES; c++) {
			const uint8_t idx = candidates[c];
			if (sc_ml_sspp_is_dp_reserved(idx)) continue;
			if ((boot_sspp_mask & (1u << idx)) != 0u) continue;
			if ((busy_fetch & (1u << dpu_sspp[idx].fetch_bit)) != 0u) continue;
			const uint8_t slot = sc.ml.npool++;
			sc.ml.hw_pipes[slot] = (struct sc_ml_hw_pipe){
				.sspp_idx = idx,
				.ctl_idx = left_ctl_idx,
				.active = 0u,
				.pending_off = 0u,
				.stage = 0xffu,
				.is_cursor = 0u,
				.blend_op = 0u,
				.expected_iova = 0u,
			};
			if (idx == 8u) {
				sc.ml.cursor_pool_idx = slot;
			}
		}
		const uint32_t ov_cap = (sc.ml.npool < sc.ml.nov_stages) ? sc.ml.npool : sc.ml.nov_stages;
		sc.ml.max_layers = 1u + ov_cap;
		if (sc.ml.max_layers > BALDUR_DPU_MAX_LAYERS) {
			sc.ml.max_layers = BALDUR_DPU_MAX_LAYERS;
		}
		sc.ml.capable = (sc.ml.max_layers >= 2u);
	}

	printf("BALDUR DPU: ml+cursor capable: split=%u ctl%u lms=%u(%u+%u=%ux%u) base_st=%u ov_st=%u(%u/%u/%u) "
	       "max_layers=%u cursor=%u pool=%u (DMA0..3 reserved for WujiDp)\n",
	       is_split_pair ? 1u : 0u, left_ctl, nall_lms, left_w, right_w, w, h,
	       base_stage, nfree,
	       nfree > 0u ? free_stages[0] : 0xffu,
	       nfree > 1u ? free_stages[1] : 0xffu,
	       nfree > 2u ? free_stages[2] : 0xffu,
	       sc.ml.max_layers, sc.cur.capable ? 1u : 0u, sc.ml.npool);
}

int
baldur_dpu_scanout_init(uint64_t fb_pa, uint64_t fb_bytes, uint32_t w, uint32_t h)
{
	if (sc.ready) {
		return 0;
	}
	if (!dpu_mapped()) {
		return ENOMEM;
	}
	if (!sc.smmu) {
		sc.smmu = dpu_map(DPU_SMMU_PA, SC_SMMU_BYTES);
	}
	if (!sc.smmu) {
		printf("BALDUR DPU: scanout SMMU map failed\n");
		return ENOMEM;
	}

	/* 1a. Validate RAW unfiltered CTL_0 topology BEFORE FB-address pipe filtering!
	 *     Reject takeover if ANY CTL != 0 drives DSI INTF_1/2, or if CTL_0 has any
	 *     non-DSI/INTF_0 bit, LM != 0x3, or ANY active fetch/pipe bit outside
	 *     {VIG_0, VIG_1} (e.g. DMA_0 in 0x30001 pointing outside the boot FB). */
	for (unsigned n = 1u; n < 6u; n++) {
		const uint32_t other_intf = dpu_rd(DPU_CTL(n) + CTL_INTF_ACTIVE);
		if ((other_intf & ((1u << 1) | (1u << 2))) != 0u) {
			printf("BALDUR DPU: scanout rejected: non-CTL_0 ctl%u drives DSI intf_act=%08x -> CPU copy\n",
			       n, other_intf);
			return ENODEV;
		}
	}
	const uint32_t raw_ctl0_intf  = dpu_rd(DPU_CTL(0) + CTL_INTF_ACTIVE);
	const uint32_t raw_ctl0_layer = dpu_rd(DPU_CTL(0) + CTL_LAYER_ACTIVE);
	const uint32_t raw_ctl0_fetch = dpu_rd(DPU_CTL(0) + CTL_FETCH_ACTIVE);
	const uint32_t raw_ctl0_pipe  = dpu_rd(DPU_CTL(0) + CTL_PIPE_ACTIVE);
	if (!sc_validate_raw_ctl0_topology(raw_ctl0_intf, raw_ctl0_layer,
	                                   raw_ctl0_fetch, raw_ctl0_pipe)) {
		printf("BALDUR DPU: scanout rejected by raw CTL_0 topology "
		       "(intf_act=%08x lm_act=%08x fetch=%08x pipe=%08x) -> CPU copy\n",
		       raw_ctl0_intf, raw_ctl0_layer, raw_ctl0_fetch, raw_ctl0_pipe);
		return ENODEV;
	}

	/* 1. Discover active CTL(s) driving DSI0 (INTF_1) and/or DSI1 (INTF_2). */
	sc.nctls = 0;
	sc.intf = 1u;
	sc.npipes = 0;
	const uint64_t min_fb_bytes = MAX(fb_bytes, (uint64_t)w * (uint64_t)h * 4ull);
	for (unsigned n = 0; n < 6u && sc.nctls < SC_MAX_CTLS; n++) {
		const uint32_t intf = dpu_rd(DPU_CTL(n) + CTL_INTF_ACTIVE);
		const uint32_t fetch = dpu_rd(DPU_CTL(n) + CTL_FETCH_ACTIVE);
		if (!(intf & ((1u << 1) | (1u << 2))) || fetch == 0u) {
			continue;
		}
		const unsigned cidx = sc.nctls;
		uint32_t fmask = CTL_ACTIVE_BIT;
		unsigned added = 0;
		for (unsigned p = 0; p < DPU_NSSPP && sc.npipes < SC_MAX_PIPES; p++) {
			if ((fetch & (1u << dpu_sspp[p].fetch_bit)) == 0u) {
				continue;
			}
			for (unsigned r = 0; r < 2u && sc.npipes < SC_MAX_PIPES; r++) {
				const uint32_t rec = DPU_MDP + dpu_sspp[p].base + (r ? DPU_REC1 : DPU_REC0);
				const uint32_t a = dpu_rd(rec + SC_SRC0_ADDR);
				const uint32_t cur = dpu_rd(rec + SC_CURRENT0);
				const uint32_t ref = a ? a : cur;
				const uint32_t st_reg = dpu_rd(rec + SC_YSTRIDE0);
				const uint32_t stride = st_reg & 0xffffu;
				if (r && dpu_rd(rec + SC_SRC_SIZE) == 0u) {
					continue;
				}
				if (ref < fb_pa || ref >= fb_pa + min_fb_bytes || stride < 4u) {
					continue;
				}
				const uint32_t aoff = (uint32_t)((uint64_t)ref - fb_pa);
				const uint32_t src_xy = dpu_rd(rec + SC_SRC_XY);
				const uint32_t ox = (aoff % stride) / 4u + (src_xy & 0xffffu);
				const uint32_t oy = (aoff / stride) + (src_xy >> 16);
				sc.pipes[sc.npipes++] = (struct sc_pipe){
					.rec = rec,
					.orig_addr = ref,
					.addr_off = aoff,
					.orig_stride = st_reg,
					.orig_format = dpu_rd(rec + SC_SRC_FORMAT),
					.orig_unpack = dpu_rd(rec + SC_SRC_UNPACK),
					.orig_op_mode = dpu_rd(rec + SC_OP_MODE),
					.orig_src_xy = src_xy,
					.orig_src2 = dpu_rd(rec + SC_SRC2_ADDR),
					.orig_ystride1 = dpu_rd(rec + SC_YSTRIDE1),
					.orig_cdp_cntl = dpu_rd(rec + SC_CDP_CNTL),
					.orig_ubwc_static = dpu_rd(rec + SC_UBWC_STATIC_CTRL),
					.orig_x = (uint16_t)ox,
					.orig_y = (uint16_t)oy,
					.sspp = (uint8_t)p,
					.ctl_idx = (uint8_t)cidx,
				};
				fmask |= 1u << dpu_sspp[p].flush_bit;
				added++;
			}
		}
		if (added > 0u) {
			sc.ctls[cidx] = n;
			sc.ctl_flush[cidx] = fmask;
			if (cidx == 0u) {
				sc.intf = (intf & (1u << 1)) ? 1u : 2u;
			}
			sc.nctls++;
		}
	}
	if (sc.nctls == 0u || sc.npipes == 0u) {
		printf("BALDUR DPU: scanout: no active DSI CTL/pipe reading fb %#llx\n",
		       (unsigned long long)fb_pa);
		return ENODEV;
	}

	/* 1b. Strict WujiDp topology isolation gate: verify CTL_0 only, LM_0+LM_1 (0x3) only,
	 *     pure DSI INTF (1 or 2, never INTF_0), and boot pipes strictly VIG_0/VIG_1. */
	struct baldur_dpu_topo_info topo = {};
	topo.nctls = sc.nctls;
	for (unsigned c = 0u; c < sc.nctls && c < SC_MAX_CTLS; c++) {
		topo.ctls[c] = sc.ctls[c];
	}
	topo.ctl_intf_active = raw_ctl0_intf;
	topo.ctl_layer_active = raw_ctl0_layer;
	topo.ctl_fetch_active = raw_ctl0_fetch;
	topo.ctl_pipe_active = raw_ctl0_pipe;
	topo.intf = sc.intf;
	topo.npipes = sc.npipes;
	for (unsigned p = 0u; p < sc.npipes && p < SC_MAX_PIPES; p++) {
		topo.pipe_sspp[p] = sc.pipes[p].sspp;
	}
	if (!sc_validate_panel_topology(&topo)) {
		printf("BALDUR DPU: scanout rejected by WujiDp topology isolation "
		       "(nctls=%u ctl0=%u intf_act=%08x lm_act=%08x fetch=%08x pipe=%08x intf=%u npipes=%u sspp0=%u sspp1=%u) -> CPU copy\n",
		       topo.nctls, topo.ctls[0], topo.ctl_intf_active, topo.ctl_layer_active,
		       topo.ctl_fetch_active, topo.ctl_pipe_active,
		       topo.intf, topo.npipes,
		       topo.npipes > 0u ? topo.pipe_sspp[0] : 0xffu,
		       topo.npipes > 1u ? topo.pipe_sspp[1] : 0xffu);
		return ENODEV;
	}

	/* 2. Preserve 1:1 mapping for every range any active pipe currently fetches,
	 *    plus the full 43 MiB boot framebuffer aperture (0xfc800000..0xff300000) so
	 *    external DP DMA_0 (WujiDp.cpp kTail) translates 1:1 alongside zero-copy scanout. */
	uint64_t lo = fb_pa, hi = fb_pa + min_fb_bytes;
	if (fb_pa == 0xfc800000ull && hi < 0xff300000ull) {
		hi = 0xff300000ull;
	}
	for (unsigned p = 0; p < DPU_NSSPP; p++) {
		for (unsigned r = 0; r < 2u; r++) {
			const uint32_t q = DPU_MDP + dpu_sspp[p].base + (r ? DPU_REC1 : DPU_REC0);
			const uint32_t ra = dpu_rd(q + SC_SRC0_ADDR);
			const uint32_t rs = dpu_rd(q + SC_YSTRIDE0) & 0xffffu;
			const uint32_t rh = dpu_rd(q + SC_SRC_SIZE) >> 16;
			if (ra != 0u && rs != 0u && rh != 0u && rh <= 4096u) {
				const uint64_t rend = (uint64_t)ra + (uint64_t)rs * (uint64_t)rh;
				if (rend <= 0x100000000ull && rend > (uint64_t)ra) {
					if (ra < lo && (lo - ra) <= (32ull << 20)) lo = ra;
					if (rend > hi && (rend - hi) <= (32ull << 20)) hi = rend;
				}
			}
		}
	}
	lo &= ~0xfffull;
	hi = (hi + 0xfffu) & ~0xfffull;
	if (hi > 0x100000000ull || (hi - lo) > (64ull << 20) ||
	    (hi > SC_SLOT_BASE && lo < SC_SLOT_BASE + (uint64_t)SC_SLOTS * SC_SLOT_BYTES)) {
		printf("BALDUR DPU: scanout: bad panel range %#llx..%#llx\n",
		       (unsigned long long)lo, (unsigned long long)hi);
		return ENODEV;
	}

	const uint32_t ar = dpu_rd(DPU_INTF(sc.intf) + INTF_AUTOREFRESH);
	const bool video = (dpu_rd(DPU_INTF(sc.intf) + INTF_TIMING_EN) & 1u) != 0u;
	sc.kick = !video && (ar & AUTOREFRESH_EN) == 0u;

	/* 3. Locate DPU SID 0x800 SMR/S2CR/bank on apps SMMU under shared sm8850_apps_smmu_lock(). */
	if (!sm8850_apps_smmu_lock()) {
		printf("BALDUR DPU: scanout: apps SMMU lock alloc failed\n");
		return ENOMEM;
	}
	const uint32_t id0 = sc_rd(0x20u), id1 = sc_rd(0x24u), id2 = sc_rd(0x28u), nsmr = id0 & 0xffu;
	const uint32_t nbanks = id1 & 0xffu, s2banks = (id1 >> 16) & 0xffu;
	const uint64_t page = (id1 & (1u << 31)) ? 0x10000ull : 0x1000ull;
	const uint64_t numpage = 1ull << (((id1 >> 28) & 7u) + 1u);
	if (!nbanks || nbanks > 128u || nsmr > 128u || (id1 & (1u << 31)) != 0u ||
	    numpage > 128ull || (numpage + nbanks) * page > SC_SMMU_BYTES) {
		sm8850_apps_smmu_unlock();
		printf("BALDUR DPU: scanout: unsupported SMMU geometry id0=%08x id1=%08x\n", id0, id1);
		return ENODEV;
	}
	uint8_t bank_refs[128] = { 0 };
	unsigned smr_matches = 0;
	sc.smr = ~0u;
	for (unsigned i = 0; i < nsmr; i++) {
		const uint32_t smr = sc_rd(0x800u + 4u * i), s2cr = sc_rd(0xc00u + 4u * i);
		if (!(smr & SC_SMR_VALID)) {
			continue;
		}
		if (((s2cr >> 16) & 3u) == 0u && (s2cr & 0xffu) < nbanks && (s2cr & 0xffu) < 128u) {
			if (bank_refs[s2cr & 0xffu] < 255u) bank_refs[s2cr & 0xffu]++;
		}
		if (((DPU_SID ^ smr) & ~(smr >> 16) & 0x7fffu) != 0u) {
			continue;
		}
		smr_matches++;
		if (sc.smr == ~0u) {
			sc.smr = i;
			sc.panel_s2cr = s2cr;
		}
	}
	if (smr_matches != 1u || sc.smr == ~0u || ((sc.panel_s2cr >> 16) & 3u) != 0u) {
		sm8850_apps_smmu_unlock();
		printf("BALDUR DPU: scanout: ambiguous/missing SMR for SID %#x (matches=%u smr=%u s2cr=%08x)\n",
		       DPU_SID, smr_matches, sc.smr, sc.panel_s2cr);
		return ENODEV;
	}
	sc.bank = sc.panel_s2cr & 0xffu;
	sc.cb_off = (uint32_t)(numpage * page + sc.bank * page);
	if (sc.bank < s2banks || sc.bank >= nbanks || sc.bank >= 128u ||
	    bank_refs[sc.bank] != 1u || sc.cb_off + 0x1000u > SC_SMMU_BYTES) {
		sm8850_apps_smmu_unlock();
		printf("BALDUR DPU: scanout: bank %u unusable (refs=%u s2=%u nb=%u)\n",
		       sc.bank, sc.bank < 128u ? bank_refs[sc.bank] : 0u, s2banks, nbanks);
		return ENODEV;
	}
	const uint32_t was_sctlr = sc_rd(sc.cb_off), was_actlr = sc_rd(sc.cb_off + 4u);
	const uint32_t was_cbar = sc_rd((uint32_t)(page + 4u * sc.bank));
	const uint32_t was_cba2r = sc_rd((uint32_t)(page + 0x800u + 4u * sc.bank));
	printf("BALDUR DPU: scanout SMMU bank %u: smr=%u s2cr=%08x cbar=%08x cba2r=%08x sctlr=%08x actlr=%08x\n",
	       sc.bank, sc.smr, sc.panel_s2cr, was_cbar, was_cba2r, was_sctlr, was_actlr);
	if (((was_cbar >> 16) & 3u) != 1u || (was_cba2r & 1u) == 0u) {
		sm8850_apps_smmu_unlock();
		printf("BALDUR DPU: scanout: bank %u not stage-1 AArch64 (cbar=%08x cba2r=%08x)\n",
		       sc.bank, was_cbar, was_cba2r);
		return ENODEV;
	}
	if (was_sctlr & 1u) {
		sm8850_apps_smmu_unlock();
		printf("BALDUR DPU: scanout: bank %u already translating (sctlr %08x)\n", sc.bank, was_sctlr);
		return ENODEV;
	}

	/* Never scan other unowned/Gunyah context banks! Reuse this bank's existing
	 * ASID if already non-zero, otherwise assign reserved DPU ASID 240 (192..255). */
	const uint32_t existing_asid = (sc_rd(sc.cb_off + 0x24u) >> 16) & 0xffu;
	const unsigned asid = (existing_asid >= 192u && existing_asid <= 255u) ? existing_asid : 240u;

	/* 4. Allocate 1 MiB contiguous page-table pool and identity-map panel framebuffer
	 *    plus XNU's wuji-dp-low=1 external DP scanout buffer (0xe0000000..0xe7080000)
	 *    when reserved, so external DP SSPP DMA_0 fetches translate 1:1 on the shared
	 *    DPU SMMU context bank without faulting. */
	if (!sc.tva && kmem_alloc_contig(kernel_map, &sc.tva, SC_TABLE_PAGES * 0x1000u, PAGE_MASK, 0, 0,
	    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		sc.tva = 0;
		sm8850_apps_smmu_unlock();
		printf("BALDUR DPU: scanout: table pool alloc failed\n");
		return ENOMEM;
	}
	sc.tpa = ptoa_64(pmap_find_phys(kernel_pmap, (addr64_t)sc.tva));
	static const uint8_t oas_bits[16] = { 32u, 36u, 40u, 42u, 44u, 48u };
	const unsigned oas = MIN(((id2 >> 4) & 15u) < 6u ? oas_bits[(id2 >> 4) & 15u] : 32u, 40u);
	uint64_t dp_low_bytes = 0u;
	const uint64_t dp_low_base = arm_vm_dp_low(&dp_low_bytes);
	ArmSmmu4KRange init_ranges[2];
	size_t init_count = 0u, init_leaves = 0u;
	const bool mapped_dp_low = sc_build_init_ranges(lo, hi, dp_low_base, dp_low_bytes,
	                                                init_ranges, &init_count, &init_leaves);
	if (dp_low_base != 0u && !mapped_dp_low) {
		printf("BALDUR DPU: scanout: skipped invalid dp_low %#llx+%#llx\n",
		       (unsigned long long)dp_low_base, (unsigned long long)dp_low_bytes);
	}
	sc.tcfg = (ArmSmmu4KConfig){ 32u, oas, sc.tpa, init_leaves };
	ArmSmmu4KStatus st = ArmSmmu4KBuild(&sc.tcfg, init_ranges, init_count, (uint64_t *)sc.tva, SC_TABLE_PAGES, &sc.tables);
	if (st != ArmSmmu4KSuccess) {
		sm8850_apps_smmu_unlock();
		printf("BALDUR DPU: scanout: ArmSmmu4KBuild failed (%d)\n", (int)st);
		return EINVAL;
	}
	sc.tnext = (unsigned)sc.tables.table_pages;
	sc.panel_lo = lo;
	sc.panel_hi = hi;
	clean_dcache64((addr64_t)sc.tpa, SC_TABLE_PAGES * 0x1000u, TRUE);
	sc.mmio.mapping = (volatile unsigned char *)sc.smmu;
	sc.mmio.bytes = SC_SMMU_BYTES;
	if (ArmSmmu4KBindMmio(&sc.mmio, &sc.io) != ArmSmmu4KSuccess) {
		sm8850_apps_smmu_unlock();
		return EIO;
	}
	printf("BALDUR DPU: scanout init: %u ctl(s) ctl0=%u intf%u %u rects flush=%08x mode=%u panel=%#llx..%#llx dp_low=%#llx..%#llx tables=%u/%u bank=%u asid=%u\n",
	       sc.nctls, sc.ctls[0], sc.intf, sc.npipes, sc.ctl_flush[0],
	       sc.kick ? 1u : (video ? 2u : 0u), (unsigned long long)lo, (unsigned long long)hi,
	       (unsigned long long)(mapped_dp_low ? dp_low_base : 0ull),
	       (unsigned long long)(mapped_dp_low ? (dp_low_base + dp_low_bytes) : 0ull),
	       sc.tnext, SC_TABLE_PAGES, sc.bank, asid);
	for (unsigned p = 0; p < sc.npipes; p++) {
		printf("BALDUR DPU: scanout rect %u: %s ctl=%u rec=%#x addr=%08x (+%u) stride=%08x\n",
		       p, dpu_sspp[sc.pipes[p].sspp].name, sc.ctls[sc.pipes[p].ctl_idx],
		       sc.pipes[p].rec, sc.pipes[p].orig_addr, sc.pipes[p].addr_off, sc.pipes[p].orig_stride);
	}

	/* 5. Enable translation and verify 100 ms with zero SMMU faults and live counters. */
	const uint32_t intf_base = DPU_INTF(sc.intf);
	const uint32_t f0 = dpu_rd(intf_base + INTF_FRAME_COUNT);
	const uint32_t l0 = dpu_rd(intf_base + INTF_LINE_COUNT);
	const uint32_t tear0 = dpu_rd(intf_base + INTF_TEAR_LINE);
	/* Preserve bootloader ACTLR (do not force CPRE bit 0 on MMU-500). */
	sc.ctx = (ArmSmmu4KContextConfig){
		.lower = &sc.tcfg,
		.upper = NULL,
		.lower_tables = &sc.tables,
		.upper_tables = NULL,
		.id0 = id0,
		.id2 = id2,
		.asid = asid,
		.coherent_walk = 0u,
		.stall_on_fault = 0u,
		.continue_after_fault = 0u,
	};
	ArmSmmu4KProgramResult prog;
	st = ArmSmmu4KProgramDisabledContext(&sc.io, sc.bank, &sc.ctx, 1000u, &prog);
	sm8850_apps_smmu_unlock();
	if (sc.kick) {
		for (unsigned c = 0; c < sc.nctls; c++) {
			dpu_wr(DPU_CTL(sc.ctls[c]) + CTL_START, 1u);
		}
	}
	IOSleep(100);
	const uint32_t fsr = sc_rd(sc.cb_off + 0x58u);
	const uint32_t f1 = dpu_rd(intf_base + INTF_FRAME_COUNT);
	const uint32_t l1 = dpu_rd(intf_base + INTF_LINE_COUNT);
	const uint32_t tear1 = dpu_rd(intf_base + INTF_TEAR_LINE);
	const bool alive = (f1 != f0) || (l1 != l0) || (tear1 != tear0) || sc.kick;
	printf("BALDUR DPU: bank %u 100ms: st=%d sctlr=%08x fsr=%08x f=%u->%u l=%u->%u\n",
	       sc.bank, (int)st, prog.readback.sctlr, fsr, f0, f1, l0, l1);
	if (st != ArmSmmu4KSuccess || (fsr & SC_FSR_FAULT) != 0u || !alive) {
		if (sm8850_apps_smmu_lock()) {
			sc_wr(sc.cb_off, was_sctlr);
			sc_wr(sc.cb_off + 4u, was_actlr);
			sc_wr((uint32_t)(page + 4u * sc.bank), was_cbar);
			sc_wr((uint32_t)(page + 0x800u + 4u * sc.bank), was_cba2r);
			if (fsr) {
				sc_wr(sc.cb_off + 0x58u, fsr);
			}
			sm8850_apps_smmu_unlock();
		}
		printf("BALDUR DPU: scanout rollback: bank %u restored (CPU copy stays)\n", sc.bank);
		return EIO;
	}
	sc.on_panel = true;
	sc.panel_confirmed = true;
	sc.last_ubwc = false;
	sc.direct_ml_mode = false;
	sc_ml_and_cursor_discover(w, h);
	__atomic_store_n(&sc.ready, true, __ATOMIC_RELEASE);
	/* Keep baldur_dpu_ml_state == 0 until BaldurDpuPresent explicitly enables direct ML mode
	 * (baldur-dpu-layers>=2, baldur-fullframe==0, baldur-rotate==0). */
	__atomic_store_n(&baldur_dpu_ml_state, 0u, __ATOMIC_RELEASE);
	printf("BALDUR DPU: scanout READY on bank %u (%u rects, %u ctls, layers=%u, cursor=%u)\n",
	       sc.bank, sc.npipes, sc.nctls, sc.ml.max_layers ? sc.ml.max_layers : 1u,
	       sc.cur.capable ? 1u : 0u);
	return 0;
}

uint32_t
baldur_dpu_map(const uint64_t *pages, uint32_t npages)
{
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&sc.direct_ml_mode, __ATOMIC_ACQUIRE) ||
	    !pages || npages == 0u || npages > SC_SLOT_BYTES / 0x1000u) {
		return 0;
	}
	lck_mtx_lock(&sc_pt_mtx);
	if (__atomic_load_n(&sc.direct_ml_mode, __ATOMIC_ACQUIRE)) {
		lck_mtx_unlock(&sc_pt_mtx);
		return 0;
	}
	for (unsigned i = 0; i < SC_DESKTOP_SLOTS; i++) {
		struct sc_slot_info *sl = &sc.slots[i];
		if (sl->used || sl->quarantined || sl->owner != SC_SLOT_FREE || sl->pinned_count != 0u) {
			continue;
		}
		const uint32_t iova = SC_SLOT_BASE + i * SC_SLOT_BYTES;
		sl->used = true;
		sl->owner = SC_SLOT_LEGACY;
		sl->base = iova;
		sl->npages = npages;
		sl->valid_bytes = (uint64_t)npages * 0x1000ull;
		sl->generation++;
		if (!sc_map_locked(iova, pages, npages)) {
			const bool cleaned = sc_unmap_locked(iova, npages);
			sl->used = false;
			sl->owner = SC_SLOT_FREE;
			sl->npages = 0u;
			sl->valid_bytes = 0u;
			if (!cleaned) {
				/* Never reuse a slot whose failed-map cleanup was not confirmed. */
				sl->quarantined = true;
			}
			sc.map_failures++;
			lck_mtx_unlock(&sc_pt_mtx);
			return 0;
		}
		sc.maps++;
		lck_mtx_unlock(&sc_pt_mtx);
		return iova;
	}
	sc.map_failures++;
	lck_mtx_unlock(&sc_pt_mtx);
	return 0;
}

static uint32_t
sc_pipe_addr(unsigned p, uint32_t base_addr, uint32_t new_stride)
{
	const uint32_t old_stride = sc.pipes[p].orig_stride & 0xffffu;
	if (!old_stride) return base_addr;
	const uint32_t row = sc.pipes[p].addr_off / old_stride;
	const uint32_t col = sc.pipes[p].addr_off % old_stride;
	const uint64_t off = (uint64_t)row * (uint64_t)new_stride + (uint64_t)col;
	if ((uint64_t)base_addr + off >= 0x100000000ull) return 0u;
	return (uint32_t)((uint64_t)base_addr + off);
}

static uint32_t sc_last_stride;

bool
baldur_dpu_unmap(uint32_t iova, uint32_t npages)
{
	if (!sc.smmu || !sc.tva || npages == 0u || iova < SC_SLOT_BASE ||
	    iova >= SC_SLOT_BASE + SC_DESKTOP_SLOTS * SC_SLOT_BYTES ||
	    ((iova - SC_SLOT_BASE) % SC_SLOT_BYTES) != 0u ||
	    __atomic_load_n(&sc.direct_ml_mode, __ATOMIC_ACQUIRE)) {
		return false;
	}
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) && !sc.panel_confirmed) {
		/* Never unmap or recycle a slot unless hardware is confirmed off all slots. */
		return false;
	}
	const unsigned idx = (iova - SC_SLOT_BASE) / SC_SLOT_BYTES;
	lck_mtx_lock(&sc_pt_mtx);
	struct sc_slot_info *sl = &sc.slots[idx];
	if (!sl->used || sl->quarantined || sl->owner != SC_SLOT_LEGACY ||
	    sl->pinned_count != 0u || sl->base != iova || sl->npages != npages) {
		lck_mtx_unlock(&sc_pt_mtx);
		return false;
	}
	if (!sc_unmap_locked(iova, npages)) {
		/* Quarantine IOVA slot on TLB invalidation failure so DMA can never alias freed pages. */
		sl->quarantined = true;
		lck_mtx_unlock(&sc_pt_mtx);
		return false;
	}
	sl->used = false;
	sl->owner = SC_SLOT_FREE;
	sl->npages = 0u;
	sl->valid_bytes = 0u;
	sl->generation++;
	lck_mtx_unlock(&sc_pt_mtx);
	return true;
}

bool
baldur_dpu_show(uint32_t addr, uint32_t stride)
{
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&sc.direct_ml_mode, __ATOMIC_ACQUIRE) ||
	    addr < SC_SLOT_BASE ||
	    addr >= SC_SLOT_BASE + SC_DESKTOP_SLOTS * SC_SLOT_BYTES ||
	    stride < 4u || stride >= 0x10000u) {
		return false;
	}
	const unsigned slot_idx = (addr - SC_SLOT_BASE) / SC_SLOT_BYTES;
	const uint32_t slot_bit = 1u << slot_idx;
	lck_mtx_lock(&sc_ctl_mtx);
	if (__atomic_load_n(&sc.direct_ml_mode, __ATOMIC_ACQUIRE) ||
	    sc.legacy_pending_mask != 0u || !sc_flush_idle()) {
		lck_mtx_unlock(&sc_ctl_mtx);
		return false;
	}
	lck_mtx_lock(&sc_pt_mtx);
	struct sc_slot_info *sl = &sc.slots[slot_idx];
	if (!sl->used || sl->quarantined || sl->owner != SC_SLOT_LEGACY ||
	    addr < sl->base || (uint64_t)(addr - sl->base) >= sl->valid_bytes) {
		lck_mtx_unlock(&sc_pt_mtx);
		lck_mtx_unlock(&sc_ctl_mtx);
		return false;
	}
	sl->pinned_count++;
	lck_mtx_unlock(&sc_pt_mtx);

	uint32_t addrs[SC_MAX_PIPES];
	for (unsigned p = 0; p < sc.npipes; p++) {
		addrs[p] = sc_pipe_addr(p, addr, stride);
		if (!addrs[p]) {
			lck_mtx_lock(&sc_pt_mtx);
			sc_slot_unpin_mask_locked(slot_bit);
			lck_mtx_unlock(&sc_pt_mtx);
			lck_mtx_unlock(&sc_ctl_mtx);
			return false;
		}
	}
	for (unsigned p = 0; p < sc.npipes; p++) {
		const uint32_t rec = sc.pipes[p].rec;
		if (sc.last_ubwc) {
			dpu_wr(rec + SC_SRC_FORMAT, sc.pipes[p].orig_format);
			dpu_wr(rec + SC_SRC_UNPACK, sc.pipes[p].orig_unpack);
			dpu_wr(rec + SC_OP_MODE, sc.pipes[p].orig_op_mode);
			dpu_wr(rec + SC_SRC_XY, sc.pipes[p].orig_src_xy);
			dpu_wr(rec + SC_SRC2_ADDR, sc.pipes[p].orig_src2);
			dpu_wr(rec + SC_YSTRIDE1, sc.pipes[p].orig_ystride1);
			dpu_wr(rec + SC_CDP_CNTL, sc.pipes[p].orig_cdp_cntl);
			dpu_wr(rec + SC_UBWC_STATIC_CTRL, sc.pipes[p].orig_ubwc_static);
		}
		dpu_wr(rec + SC_SRC0_ADDR, addrs[p]);
		dpu_wr(rec + SC_YSTRIDE0, (sc.pipes[p].orig_stride & ~0xffffu) | (stride & 0xffffu));
	}
	sc.last_ubwc = false;
	sc_last_stride = stride;
	sc.legacy_pending_mask = slot_bit;
	sc_commit();
	sc.on_panel = false;
	sc.panel_confirmed = false;
	sc.shows++;
	lck_mtx_unlock(&sc_ctl_mtx);
	return true;
}

bool
baldur_dpu_show_ubwc(uint32_t pixel_iova, uint32_t pixel_stride,
                     uint32_t meta_iova, uint32_t meta_stride)
{
	/* Fail-closed until DPU v13.0 UBWC OP_MODE + UBWC_STATIC_CTRL + CURRENT0/CURRENT2
	 * latch + UBWC_ERR_STATUS round-trip is hardware-verified on TB323FU. */
	(void)pixel_iova;
	(void)pixel_stride;
	(void)meta_iova;
	(void)meta_stride;
	return false;
}

bool
baldur_dpu_panel(void)
{
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) || (sc.on_panel && sc.panel_confirmed)) {
		return true;
	}
	return sc_restore_panel_pipes();
}

static bool
sc_pipes_at(uint32_t addr)
{
	for (unsigned c = 0; c < sc.nctls; c++) {
		if ((dpu_rd(DPU_CTL(sc.ctls[c]) + CTL_FLUSH) & sc.ctl_flush[c]) != 0u) {
			return false;
		}
	}
	for (unsigned p = 0; p < sc.npipes; p++) {
		uint32_t want;
		if (!addr) {
			want = sc.pipes[p].orig_addr;
		} else if (sc.last_ubwc) {
			want = addr;
		} else {
			want = sc_pipe_addr(p, addr, sc_last_stride);
		}
		if (!want || dpu_rd(sc.pipes[p].rec + SC_CURRENT0) != want) {
			return false;
		}
	}
	return true;
}

static bool
sc_confirm_panel_latched(void)
{
	if (sc_restore_panel_pipes()) {
		return true;
	}
	for (unsigned step = 0; step < 240u; step++) {
		lck_mtx_lock(&sc_ctl_mtx);
		bool fl_busy = false;
		for (unsigned c = 0u; c < sc.nctls; c++) {
			const uint32_t mask = sc.ctl_flush[c] | sc.ml.pending_flush[c];
			if ((dpu_rd(DPU_CTL(sc.ctls[c]) + CTL_FLUSH) & mask) != 0u) {
				fl_busy = true;
				break;
			}
		}
		const bool idle = !fl_busy && sc_pipes_at(0u) && sc_ml_pipes_fetch_idle_locked();
		if (idle) {
			for (unsigned k = 0u; k < sc.ml.npool; k++) {
				sc.ml.hw_pipes[k].active = 0u;
				sc.ml.hw_pipes[k].pending_off = 0u;
				sc.ml.hw_pipes[k].stage = 0xffu;
				sc.ml.hw_pipes[k].is_cursor = 0u;
				sc.ml.hw_pipes[k].blend_op = 0u;
				sc.ml.hw_pipes[k].expected_iova = 0u;
			}
			sc.ml.pending_active = false;
			sc.ml.pending_gen = 0u;
			sc.ml.latched_gen = 0u;
			sc.ml.gen++;
			if (sc.ml.gen == 0u) sc.ml.gen = 1u;
			sc.ml.pending_flush[0] = 0u;
			sc.ml.pending_flush[1] = 0u;
			sc.ml.cur_active_layers = 0u;
			sc.on_panel = true;
			sc.panel_confirmed = true;
			lck_mtx_unlock(&sc_ctl_mtx);
			return true;
		}
		lck_mtx_unlock(&sc_ctl_mtx);
		delay(step < 40u ? 50 : 250);
	}
	sc.panel_confirmed = false;
	return false;
}

bool
baldur_dpu_wait(uint32_t addr, uint32_t limit_ms)
{
	if (!sc.ready) {
		return addr == 0u && sc.panel_confirmed;
	}
	const uint64_t t0 = mach_absolute_time();
	uint64_t limit_ticks = 0;
	nanoseconds_to_absolutetime((uint64_t)limit_ms * 1000000ull, &limit_ticks);
	const uint64_t deadline = t0 + limit_ticks;
	const bool can_sleep = !ml_at_interrupt_context() && ml_get_interrupts_enabled() && preemption_enabled();

	uint32_t vb_seq = 0u;
	uint64_t vb_irqs = 0u;
	bool vb_armed = false;
	if (can_sleep) {
		vb_armed = dpu_vb_wait_begin(&vb_seq, &vb_irqs);
	}

	unsigned spin_steps = 0u;
	for (;;) {
		const uint32_t fsr = sc_rd(sc.cb_off + 0x58u);
		if (fsr & SC_FSR_FAULT) {
			if (vb_armed) {
				dpu_vb_wait_end();
			}
			sc.faults++;
			printf("BALDUR DPU: FAULT fsr=%08x far=%08x%08x fsynr0=%08x shows=%llu -> fallback CPU copy\n",
			       fsr, sc_rd(sc.cb_off + 0x64u), sc_rd(sc.cb_off + 0x60u),
			       sc_rd(sc.cb_off + 0x68u), (unsigned long long)sc.shows);
			sc_wr(sc.cb_off + 0x58u, fsr);
			lck_mtx_lock(&sc_ctl_mtx);
			sc.ml.faulted = true;
			sc.ml.pending_active = false;
			sc.ml.pending_gen = 0u;
			sc.ml.latched_gen = 0u;
			sc.ml.gen++;
			if (sc.ml.gen == 0u) sc.ml.gen = 1u;
			lck_mtx_lock(&sc_pt_mtx);
			sc_slot_quarantine_mask_locked(sc.legacy_shown_mask | sc.legacy_pending_mask |
			                               sc.ml.shown_slot_mask | sc.ml.pending_slot_mask);
			lck_mtx_unlock(&sc_pt_mtx);
			lck_mtx_unlock(&sc_ctl_mtx);
			(void)sc_confirm_panel_latched();
			__atomic_store_n(&sc.ready, false, __ATOMIC_RELEASE);
			__atomic_store_n(&sc.direct_ml_mode, false, __ATOMIC_RELEASE);
			__atomic_store_n(&baldur_dpu_ml_state, 0u, __ATOMIC_RELEASE);
			return false;
		}
		if (sc_pipes_at(addr)) {
			if (vb_armed) {
				dpu_vb_wait_end();
			}
			uint64_t ns = 0;
			absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
			const uint64_t us = ns / 1000u;
			sc.latches++;
			sc.latch_us += us;
			if (us > sc.latch_max_us) {
				sc.latch_max_us = us;
			}
			lck_mtx_lock(&sc_ctl_mtx);
			lck_mtx_lock(&sc_pt_mtx);
			if (addr == 0u) {
				sc_slot_unpin_mask_locked(sc.legacy_shown_mask);
				sc_slot_unpin_mask_locked(sc.legacy_pending_mask);
				sc.legacy_shown_mask = 0u;
				sc.legacy_pending_mask = 0u;
				sc.panel_confirmed = true;
			} else {
				sc_slot_unpin_mask_locked(sc.legacy_shown_mask);
				sc.legacy_shown_mask = sc.legacy_pending_mask;
				sc.legacy_pending_mask = 0u;
			}
			lck_mtx_unlock(&sc_pt_mtx);
			lck_mtx_unlock(&sc_ctl_mtx);
			return true;
		}
		const uint64_t now = mach_absolute_time();
		if (now >= deadline) {
			break;
		}
		if (vb_armed) {
			uint64_t rem_ns = 0;
			absolutetime_to_nanoseconds(deadline - now, &rem_ns);
			uint32_t step_us = (rem_ns > 2000000ull) ? 2000u : (uint32_t)(rem_ns / 1000ull);
			if (step_us < 100u) {
				step_us = 100u;
			}
			const uint32_t prev_seq = vb_seq;
			if (!dpu_vb_wait_sleep_step(&vb_seq, &vb_irqs, step_us)) {
				dpu_vb_wait_end();
				vb_armed = false;
				continue;
			}
			/* On VBlank wakeup, short micro-poll lets CTL_FLUSH drain within microseconds. */
			if (vb_seq != prev_seq) {
				for (unsigned u = 0u; u < 16u; u++) {
					if (sc_pipes_at(addr)) {
						break;
					}
					delay(25);
				}
			}
		} else if (can_sleep && spin_steps >= 8u) {
			/* Software-timer fallback: yield CPU in 500 us increments instead of busy-spinning. */
			uint64_t rem_ns = 0;
			absolutetime_to_nanoseconds(deadline - now, &rem_ns);
			uint32_t sleep_us = (rem_ns > 500000ull) ? 500u : (uint32_t)(rem_ns / 1000ull);
			if (sleep_us >= 100u) {
				(void)assert_wait_timeout((event_t)(uintptr_t)&sc.wait_sleep_chan,
				                          THREAD_UNINT, sleep_us, NSEC_PER_USEC);
				thread_block(THREAD_CONTINUE_NULL);
			} else {
				delay(50);
			}
		} else {
			delay(spin_steps < 40u ? 50 : 250);
			spin_steps++;
		}
	}
	if (vb_armed) {
		dpu_vb_wait_end();
	}
	sc.timeouts++;
	if (sc.timeouts <= 4u) {
		const uint32_t want0 = !addr ? sc.pipes[0].orig_addr :
		    (sc.last_ubwc ? addr : sc_pipe_addr(0u, addr, sc_last_stride));
		printf("BALDUR DPU: wait timeout #%llu want=%08x cur0=%08x fl0=%08x shows=%llu ubwc=%u\n",
		       (unsigned long long)sc.timeouts, want0, dpu_rd(sc.pipes[0].rec + SC_CURRENT0),
		       dpu_rd(DPU_CTL(sc.ctls[0]) + CTL_FLUSH), (unsigned long long)sc.shows,
		       sc.last_ubwc ? 1u : 0u);
	}
	if (addr != 0u && sc.shows <= 2u) {
		printf("BALDUR DPU: first flip did not latch -> scanout off\n");
		lck_mtx_lock(&sc_ctl_mtx);
		lck_mtx_lock(&sc_pt_mtx);
		sc_slot_quarantine_mask_locked(sc.legacy_shown_mask | sc.legacy_pending_mask);
		lck_mtx_unlock(&sc_pt_mtx);
		lck_mtx_unlock(&sc_ctl_mtx);
		(void)sc_confirm_panel_latched();
		__atomic_store_n(&sc.ready, false, __ATOMIC_RELEASE);
		__atomic_store_n(&sc.direct_ml_mode, false, __ATOMIC_RELEASE);
		__atomic_store_n(&baldur_dpu_ml_state, 0u, __ATOMIC_RELEASE);
	}
	return false;
}

bool
baldur_dpu_ready(void)
{
	return __atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE);
}

bool
baldur_dpu_on_panel(void)
{
	return !__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) || sc.on_panel;
}

bool
baldur_dpu_confirm_panel(void)
{
	if (!sc.smmu || !sc.npipes) return true;
	lck_mtx_lock(&sc_ctl_mtx);
	if (!sc.panel_confirmed) {
		bool fl_busy = false;
		for (unsigned c = 0u; c < sc.nctls; c++) {
			const uint32_t mask = sc.ctl_flush[c] | sc.ml.pending_flush[c];
			if ((dpu_rd(DPU_CTL(sc.ctls[c]) + CTL_FLUSH) & mask) != 0u) {
				fl_busy = true;
				break;
			}
		}
		if (!fl_busy && sc_pipes_at(0u) && sc_ml_pipes_fetch_idle_locked()) {
			sc.panel_confirmed = true;
		}
	}
	const bool confirmed = sc.panel_confirmed;
	lck_mtx_unlock(&sc_ctl_mtx);
	return confirmed;
}

bool
baldur_dpu_is_active_iova(uint32_t addr)
{
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) || addr < SC_SLOT_BASE ||
	    addr >= SC_SLOT_BASE + SC_DESKTOP_SLOTS * SC_SLOT_BYTES) {
		return false;
	}
	const unsigned idx = (addr - SC_SLOT_BASE) / SC_SLOT_BYTES;
	if (idx >= SC_DESKTOP_SLOTS) {
		return false;
	}
	lck_mtx_lock(&sc_pt_mtx);
	const struct sc_slot_info *sl = &sc.slots[idx];
	const bool active = sl->used && !sl->quarantined && sl->npages > 0u &&
	                    addr >= sl->base &&
	                    (uint64_t)(addr - sl->base) < sl->valid_bytes;
	lck_mtx_unlock(&sc_pt_mtx);
	return active;
}

void
baldur_dpu_counts(uint64_t out[8])
{
	out[0] = sc.shows;
	out[1] = sc.latches;
	out[2] = sc.latch_us;
	out[3] = sc.latch_max_us;
	out[4] = sc.timeouts;
	out[5] = sc.faults;
	out[6] = sc.maps;
	out[7] = sc.map_failures;
}

void
baldur_dpu_ext_counts(uint64_t *ubwc_flips, uint64_t *cursor_sets, uint64_t *cursor_hides,
                      bool *cursor_capable)
{
	if (ubwc_flips)     *ubwc_flips     = sc.ubwc_flips;
	if (cursor_sets)    *cursor_sets    = sc.cur.sets;
	if (cursor_hides)   *cursor_hides   = sc.cur.hides;
	if (cursor_capable) *cursor_capable = sc.cur.capable;
}

/* ---------------- DPU v13.0 Hardware Cursor Plane (DMA4 left + DMA5 right) ---------------- */

/* Caller MUST hold sc_ctl_mtx. */
static void
sc_cursor_flush_ctls_locked(const uint32_t side_flush[2])
{
	__asm__ volatile ("dsb sy" ::: "memory");
	uint32_t ctl_ids[2] = { sc.cur.side[0].ctl_id, sc.cur.side[1].ctl_id };
	if (ctl_ids[0] == ctl_ids[1]) {
		const uint32_t m = side_flush[0] | side_flush[1];
		if (m) {
			dpu_wr(DPU_CTL(ctl_ids[0]) + CTL_FLUSH, m);
			if (sc.kick) dpu_wr(DPU_CTL(ctl_ids[0]) + CTL_START, 1u);
		}
	} else {
		for (unsigned s = 0u; s < 2u; s++) {
			if (!side_flush[s]) continue;
			dpu_wr(DPU_CTL(ctl_ids[s]) + CTL_FLUSH, side_flush[s]);
			if (sc.kick) dpu_wr(DPU_CTL(ctl_ids[s]) + CTL_START, 1u);
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* Wait until all flushed cursor bits (including CTL_ACTIVE_BIT, DMA, LM) have drained. */
static bool
sc_cursor_wait_idle_locked(const uint32_t side_flush[2])
{
	if (!(side_flush[0] | side_flush[1])) {
		return true;
	}
	for (unsigned step = 0u; step < 200u; step++) {
		bool busy = false;
		for (unsigned s = 0u; s < 2u; s++) {
			if (!side_flush[s]) continue;
			const uint32_t ctl = DPU_CTL(sc.cur.side[s].ctl_id);
			if ((dpu_rd(ctl + CTL_FLUSH) & side_flush[s]) != 0u) {
				busy = true;
				break;
			}
		}
		if (!busy) {
			return true;
		}
		delay(100);
	}
	return false;
}

/* Caller MUST hold sc_ctl_mtx. Does NOT clear sd->active until hardware confirms idle. */
static void
sc_cursor_detach_hw_locked(bool flush_now, uint32_t extra_ctl_flush[SC_MAX_CTLS])
{
	if (!sc.cur.capable || !dpu_va) {
		return;
	}
	uint32_t side_flush[2] = { 0u, 0u };
	const uint32_t st_off = LM_STAGE_OFF(sc.cur.stage);
	for (unsigned s = 0u; s < 2u; s++) {
		struct sc_cursor_side *sd = &sc.cur.side[s];
		if (!sd->active) continue;
		const uint32_t ctl = DPU_CTL(sd->ctl_id);
		const uint32_t fbit = 1u << dpu_sspp[sd->sspp_idx].fetch_bit;
		for (unsigned i = 0u; i < sd->nlms; i++) {
			const uint32_t lm = DPU_LM(sd->lms[i]) + st_off;
			dpu_wr(lm + LM_FG_SRC_SEL, LM_NO_SOURCE);
			dpu_wr(lm + LM_BLEND_OP, 0u);
			dpu_wr(lm + LM_CONST_ALPHA, 0u);
		}
		dpu_wr(ctl + CTL_FETCH_ACTIVE, dpu_rd(ctl + CTL_FETCH_ACTIVE) & ~fbit);
		dpu_wr(ctl + CTL_PIPE_ACTIVE, dpu_rd(ctl + CTL_PIPE_ACTIVE) & ~fbit);
		side_flush[s] = (1u << dpu_sspp[sd->sspp_idx].flush_bit) | sd->lm_flush_mask | CTL_ACTIVE_BIT;
		if (extra_ctl_flush) {
			for (unsigned ci = 0u; ci < sc.nctls; ci++) {
				if (sc.ctls[ci] == sd->ctl_id) {
					extra_ctl_flush[ci] |= side_flush[s];
				}
			}
		}
	}
	if (flush_now && (side_flush[0] | side_flush[1])) {
		sc_cursor_flush_ctls_locked(side_flush);
	}
}

bool
baldur_dpu_cursor_capable(void)
{
	return __atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) && sc.cur.capable;
}

uint32_t
baldur_dpu_cursor_map(const uint64_t *pages, uint32_t npages, uint64_t valid_bytes)
{
	/* Strictly mutually exclusive with direct ML mode (which owns DMA4 for overlays/cursor). */
	if (!baldur_dpu_cursor_capable() ||
	    __atomic_load_n(&sc.direct_ml_mode, __ATOMIC_ACQUIRE) ||
	    !pages || npages == 0u || npages > SC_CURSOR_MAX_PGS ||
	    valid_bytes == 0u || valid_bytes > (uint64_t)npages * 0x1000ull) {
		return 0u;
	}
	if (sc.cur.mapped) {
		if (!baldur_dpu_cursor_unmap(sc.cur.mapped_pages)) {
			return 0u;
		}
	}
	lck_mtx_lock(&sc_pt_mtx);
	struct sc_slot_info *sl = &sc.slots[SC_CURSOR_SLOT];
	if (sl->used || sl->quarantined || sl->owner != SC_SLOT_FREE || sl->pinned_count != 0u) {
		lck_mtx_unlock(&sc_pt_mtx);
		return 0u;
	}
	sl->used = true;
	sl->owner = SC_SLOT_CURSOR;
	sl->base = SC_CURSOR_IOVA;
	sl->npages = npages;
	sl->valid_bytes = valid_bytes;
	sl->generation++;
	if (!sc_map_locked(SC_CURSOR_IOVA, pages, npages)) {
		const bool cleaned = sc_unmap_locked(SC_CURSOR_IOVA, npages);
		sl->used = false;
		sl->owner = SC_SLOT_FREE;
		sl->npages = 0u;
		sl->valid_bytes = 0u;
		if (!cleaned) {
			sl->quarantined = true;
		}
		sc.map_failures++;
		lck_mtx_unlock(&sc_pt_mtx);
		return 0u;
	}
	sc.cur.mapped = true;
	sc.cur.mapped_pages = npages;
	sc.cur.mapped_bytes = valid_bytes;
	sc.maps++;
	lck_mtx_unlock(&sc_pt_mtx);
	return SC_CURSOR_IOVA;
}

bool
baldur_dpu_cursor_unmap(uint32_t npages)
{
	if (!sc.cur.mapped || !sc.smmu || !sc.tva) {
		return true;
	}
	if (sc.cur.side[0].active || sc.cur.side[1].active) {
		if (!baldur_dpu_cursor_hide()) {
			/* Hardware did not confirm cursor fetch stop; retain pages & slot! */
			return false;
		}
	}
	lck_mtx_lock(&sc_pt_mtx);
	struct sc_slot_info *sl = &sc.slots[SC_CURSOR_SLOT];
	const uint32_t pgs = npages ? npages : sl->npages;
	if (!sl->used || sl->quarantined || sl->owner != SC_SLOT_CURSOR ||
	    sl->pinned_count != 0u || sl->npages != pgs || pgs == 0u) {
		lck_mtx_unlock(&sc_pt_mtx);
		return false;
	}
	if (!sc_unmap_locked(SC_CURSOR_IOVA, pgs)) {
		sl->quarantined = true;
		lck_mtx_unlock(&sc_pt_mtx);
		return false;
	}
	sl->used = false;
	sl->owner = SC_SLOT_FREE;
	sl->npages = 0u;
	sl->valid_bytes = 0u;
	sl->generation++;
	sc.cur.mapped = false;
	sc.cur.mapped_pages = 0u;
	sc.cur.mapped_bytes = 0u;
	lck_mtx_unlock(&sc_pt_mtx);
	return true;
}

bool
baldur_dpu_cursor_hide(void)
{
	if (!sc.cur.capable) {
		return true;
	}
	lck_mtx_lock(&sc_ctl_mtx);
	if (!sc.cur.side[0].active && !sc.cur.side[1].active) {
		lck_mtx_unlock(&sc_ctl_mtx);
		return true;
	}
	uint32_t side_flush[2] = {
		sc.cur.side[0].active ? ((1u << dpu_sspp[8].flush_bit) | sc.cur.side[0].lm_flush_mask | CTL_ACTIVE_BIT) : 0u,
		sc.cur.side[1].active ? ((1u << dpu_sspp[9].flush_bit) | sc.cur.side[1].lm_flush_mask | CTL_ACTIVE_BIT) : 0u,
	};
	sc_cursor_detach_hw_locked(true, NULL);
	const bool idle = sc_cursor_wait_idle_locked(side_flush);
	if (idle) {
		sc.cur.side[0].active = 0u;
		sc.cur.side[1].active = 0u;
		sc.cur.hides++;
	} else {
		lck_mtx_lock(&sc_pt_mtx);
		sc_slot_quarantine_mask_locked(1u << SC_CURSOR_SLOT);
		lck_mtx_unlock(&sc_pt_mtx);
	}
	lck_mtx_unlock(&sc_ctl_mtx);
	return idle;
}

bool
baldur_dpu_cursor_set(uint32_t iova, uint32_t stride, uint32_t surf_w, uint32_t surf_h,
                      int32_t panel_x, int32_t panel_y, uint32_t w, uint32_t h)
{
	if (!baldur_dpu_cursor_capable() ||
	    __atomic_load_n(&sc.direct_ml_mode, __ATOMIC_ACQUIRE) ||
	    !sc.cur.mapped || iova != SC_CURSOR_IOVA ||
	    surf_w == 0u || surf_h == 0u || surf_w > SC_CURSOR_MAX_DIM || surf_h > SC_CURSOR_MAX_DIM ||
	    w == 0u || h == 0u || w > surf_w || h > surf_h ||
	    stride < surf_w * 4u || (stride & 3u) != 0u || stride >= 0x10000u ||
	    (uint64_t)stride * (uint64_t)surf_h > sc.cur.mapped_bytes) {
		return false;
	}
	/* Clip cursor rect to active panel bounds and split cleanly across the dual-LM seam. */
	const int64_t raw_l = (int64_t)panel_x;
	const int64_t raw_t = (int64_t)panel_y;
	const int64_t raw_r = raw_l + (int64_t)w;
	const int64_t raw_b = raw_t + (int64_t)h;
	const int64_t l = raw_l < 0 ? 0 : raw_l;
	const int64_t t = raw_t < 0 ? 0 : raw_t;
	const int64_t r = raw_r > (int64_t)sc.cur.panel_w ? (int64_t)sc.cur.panel_w : raw_r;
	const int64_t b = raw_b > (int64_t)sc.cur.panel_h ? (int64_t)sc.cur.panel_h : raw_b;
	if (l >= r || t >= b) {
		return baldur_dpu_cursor_hide();
	}

	const int64_t seam = (int64_t)sc.cur.half_w;
	struct {
		bool want;
		uint16_t sx, sy, ox, oy, sw, sh;
	} plan[2] = {};
	const uint16_t sh = (uint16_t)(b - t);
	const uint16_t sy = (uint16_t)(t - raw_t);
	const uint16_t oy = (uint16_t)t;
	if (sc.cur.split_pair) {
		/* Source-split dual-LM pair (LM0 bit31=0 + LM1 bit31=1): one shared [0, panel_w)
		 * coordinate space driven by DMA4 across both mixers. */
		plan[0].want = true;
		plan[0].sx = (uint16_t)(l - raw_l);
		plan[0].sy = sy;
		plan[0].ox = (uint16_t)l;
		plan[0].oy = oy;
		plan[0].sw = (uint16_t)(r - l);
		plan[0].sh = sh;
	} else {
		if (l < seam) {
			const int64_t lr = r < seam ? r : seam;
			plan[0].want = true;
			plan[0].sx = (uint16_t)(l - raw_l);
			plan[0].sy = sy;
			plan[0].ox = (uint16_t)l;
			plan[0].oy = oy;
			plan[0].sw = (uint16_t)(lr - l);
			plan[0].sh = sh;
		}
		if (r > seam) {
			const int64_t rl = l > seam ? l : seam;
			plan[1].want = true;
			plan[1].sx = (uint16_t)(rl - raw_l);
			plan[1].sy = sy;
			plan[1].ox = (uint16_t)(rl - seam);
			plan[1].oy = oy;
			plan[1].sw = (uint16_t)(r - rl);
			plan[1].sh = sh;
		}
	}

	lck_mtx_lock(&sc_ctl_mtx);
	uint32_t side_flush[2] = { 0u, 0u };
	uint32_t deactivate_flush[2] = { 0u, 0u };
	const uint32_t st_off = LM_STAGE_OFF(sc.cur.stage);
	const unsigned nsides = sc.cur.split_pair ? 1u : 2u;
	for (unsigned s = 0u; s < nsides; s++) {
		struct sc_cursor_side *sd = &sc.cur.side[s];
		const uint32_t ctl = DPU_CTL(sd->ctl_id);
		const uint32_t sspp_base = DPU_MDP + dpu_sspp[sd->sspp_idx].base;
		const uint32_t rec = sspp_base + DPU_REC0;
		const uint32_t fbit = 1u << dpu_sspp[sd->sspp_idx].fetch_bit;
		const uint32_t pflush = 1u << dpu_sspp[sd->sspp_idx].flush_bit;

		if (plan[s].want) {
			const bool start = (sd->active == 0u);
			const uint32_t sz = ((uint32_t)plan[s].sh << 16) | (uint32_t)plan[s].sw;
			const uint32_t sxy = ((uint32_t)plan[s].sy << 16) | (uint32_t)plan[s].sx;
			const uint32_t oxy = ((uint32_t)plan[s].oy << 16) | (uint32_t)plan[s].ox;
			if (start) {
				dpu_wr(sspp_base + 0x10u, 0u);
				for (unsigned q = 0u; q < 5u; q++) {
					dpu_wr(sspp_base + 0x28u + q * 4u, sc.cur.qos_regs[q]);
				}
				dpu_wr(rec + SC_CDP_CNTL, sc.cur.cdp_cntl);
				dpu_wr(rec + SC_SRC_FORMAT, SC_FMT_LINEAR_BGRA);
				dpu_wr(rec + SC_SRC_UNPACK, SC_UNPACK_BGRA);
				dpu_wr(rec + SC_OP_MODE, SC_OP_PE_OVERRIDE);
				dpu_wr(rec + SC_CONST_COLOR, 0u);
				dpu_wr(rec + SC_SW_PIX_EXT_LR, 0u);
				dpu_wr(rec + SC_SW_PIX_EXT_TB, 0u);
				dpu_wr(rec + SC_ODX_EXT_LR, 0u);
				dpu_wr(rec + SC_ODX_EXT_TB, 0u);
				dpu_wr(rec + SC_SRC1_ADDR, 0u);
				dpu_wr(rec + SC_SRC2_ADDR, 0u);
				dpu_wr(rec + SC_SRC3_ADDR, 0u);
				dpu_wr(rec + SC_YSTRIDE1, 0u);
			}
			dpu_wr(rec + SC_SRC_SIZE, sz);
			dpu_wr(rec + SC_SRC_XY, sxy);
			dpu_wr(rec + SC_OUT_SIZE, sz);
			dpu_wr(rec + SC_OUT_XY, oxy);
			dpu_wr(rec + SC_SRC0_ADDR, iova);
			dpu_wr(rec + SC_YSTRIDE0, stride & 0xffffu);
			if (start) {
				for (unsigned i = 0u; i < sd->nlms; i++) {
					const uint32_t lm = DPU_LM(sd->lms[i]) + st_off;
					dpu_wr(lm + LM_CONST_ALPHA, LM_CONST_ALPHA_1);
					dpu_wr(lm + LM_BLEND_OP, LM_BLEND_COVERAGE);
					dpu_wr(lm + LM_FG_SRC_SEL, sd->src_sel);
				}
				dpu_wr(ctl + CTL_FETCH_ACTIVE, dpu_rd(ctl + CTL_FETCH_ACTIVE) | fbit);
				dpu_wr(ctl + CTL_PIPE_ACTIVE, dpu_rd(ctl + CTL_PIPE_ACTIVE) | fbit);
				side_flush[s] = pflush | sd->lm_flush_mask | CTL_ACTIVE_BIT;
			} else {
				side_flush[s] = pflush;
			}
			sd->active = 1u;
			sd->addr = iova;
			sd->stride = stride;
			sd->sx = plan[s].sx;
			sd->sy = plan[s].sy;
			sd->ox = plan[s].ox;
			sd->oy = plan[s].oy;
			sd->w = plan[s].sw;
			sd->h = plan[s].sh;
		} else if (sd->active) {
			for (unsigned i = 0u; i < sd->nlms; i++) {
				const uint32_t lm = DPU_LM(sd->lms[i]) + st_off;
				dpu_wr(lm + LM_FG_SRC_SEL, LM_NO_SOURCE);
				dpu_wr(lm + LM_BLEND_OP, 0u);
				dpu_wr(lm + LM_CONST_ALPHA, 0u);
			}
			dpu_wr(ctl + CTL_FETCH_ACTIVE, dpu_rd(ctl + CTL_FETCH_ACTIVE) & ~fbit);
			dpu_wr(ctl + CTL_PIPE_ACTIVE, dpu_rd(ctl + CTL_PIPE_ACTIVE) & ~fbit);
			side_flush[s] = pflush | sd->lm_flush_mask | CTL_ACTIVE_BIT;
			deactivate_flush[s] = side_flush[s];
		}
	}
	sc_cursor_flush_ctls_locked(side_flush);
	if ((deactivate_flush[0] | deactivate_flush[1]) &&
	    sc_cursor_wait_idle_locked(deactivate_flush)) {
		for (unsigned s = 0u; s < 2u; s++) {
			if (deactivate_flush[s]) sc.cur.side[s].active = 0u;
		}
	}
	sc.cur.sets++;
	lck_mtx_unlock(&sc_ctl_mtx);
	return true;
}

/* ---------------- DPU v13.0 Multi-Layer Hardware Composition & Slot Mapper ---------------- */

bool
baldur_dpu_set_direct_mode(bool enable)
{
	if (enable) {
		if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) || !sc.ml.capable) {
			return false;
		}
		/* Standalone cursor API and direct ML mode are strictly mutually exclusive. */
		if (sc.cur.mapped || sc.cur.side[0].active || sc.cur.side[1].active) {
			if (!baldur_dpu_cursor_unmap(sc.cur.mapped_pages)) {
				return false;
			}
		}
		lck_mtx_lock(&sc_ctl_mtx);
		lck_mtx_lock(&sc_pt_mtx);
		if (sc.legacy_shown_mask != 0u || sc.legacy_pending_mask != 0u) {
			lck_mtx_unlock(&sc_pt_mtx);
			lck_mtx_unlock(&sc_ctl_mtx);
			return false;
		}
		__atomic_store_n(&sc.direct_ml_mode, true, __ATOMIC_RELEASE);
		__atomic_store_n(&baldur_dpu_ml_state, (1u << 31) | 2u, __ATOMIC_RELEASE);
		lck_mtx_unlock(&sc_pt_mtx);
		lck_mtx_unlock(&sc_ctl_mtx);
		return true;
	}
	lck_mtx_lock(&sc_ctl_mtx);
	lck_mtx_lock(&sc_pt_mtx);
	__atomic_store_n(&baldur_dpu_ml_state, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&sc.direct_ml_mode, false, __ATOMIC_RELEASE);
	lck_mtx_unlock(&sc_pt_mtx);
	lck_mtx_unlock(&sc_ctl_mtx);
	return true;
}

bool
baldur_dpu_direct_mode_active(void)
{
	return __atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) &&
	       __atomic_load_n(&sc.direct_ml_mode, __ATOMIC_ACQUIRE);
}

/* Display-owned slot-addressed SMMU mapper exported to NativeLegacyDisplay::directSlot().
 * Strictly enforces BALDUR_DPU_ML_SLOT_MASK (slots 0..6, 8..11; never touches
 * slot 7 SC_CURSOR_IOVA or >=12 WB), rejects pinned/quarantined/legacy-owned slots,
 * and preserves arm_vm_dp_low identity range. */
uint32_t
baldur_dpu_ml_map(unsigned slot, const uint64_t *pages, unsigned count)
{
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) ||
	    !__atomic_load_n(&sc.direct_ml_mode, __ATOMIC_ACQUIRE) ||
	    !pages || count == 0u ||
	    count > SC_SLOT_BYTES / 0x1000u || slot >= SC_SLOTS ||
	    ((BALDUR_DPU_ML_SLOT_MASK & (1u << slot)) == 0u)) {
		return 0u;
	}
	const uint32_t iova = SC_SLOT_BASE + slot * SC_SLOT_BYTES;
	lck_mtx_lock(&sc_pt_mtx);
	if (!__atomic_load_n(&sc.direct_ml_mode, __ATOMIC_ACQUIRE)) {
		lck_mtx_unlock(&sc_pt_mtx);
		return 0u;
	}
	struct sc_slot_info *sl = &sc.slots[slot];
	/* Reject quarantined slots, slots still pinned by any active/pending DPU pipe,
	 * or slots owned by legacy/cursor allocators! */
	if (sl->quarantined || sl->pinned_count != 0u ||
	    (sl->used && sl->owner != SC_SLOT_ML)) {
		sc.map_failures++;
		lck_mtx_unlock(&sc_pt_mtx);
		return 0u;
	}
	if (sl->used && sl->npages > 0u) {
		if (!sc_unmap_locked(iova, sl->npages)) {
			sl->quarantined = true;
			sc.map_failures++;
			lck_mtx_unlock(&sc_pt_mtx);
			return 0u;
		}
		sl->used = false;
		sl->owner = SC_SLOT_FREE;
		sl->npages = 0u;
		sl->valid_bytes = 0u;
		sl->generation++;
	}
	sl->used = true;
	sl->owner = SC_SLOT_ML;
	sl->base = iova;
	sl->npages = count;
	sl->valid_bytes = (uint64_t)count * 0x1000ull;
	sl->generation++;
	if (!sc_map_locked(iova, pages, count)) {
		const bool cleaned = sc_unmap_locked(iova, count);
		sl->used = false;
		sl->owner = SC_SLOT_FREE;
		sl->npages = 0u;
		sl->valid_bytes = 0u;
		if (!cleaned) {
			sl->quarantined = true;
		}
		sc.map_failures++;
		lck_mtx_unlock(&sc_pt_mtx);
		return 0u;
	}
	sc.maps++;
	lck_mtx_unlock(&sc_pt_mtx);
	return iova;
}

bool
baldur_dpu_slot_valid_iova(uint32_t iova, uint64_t needed_bytes)
{
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) || needed_bytes == 0u ||
	    iova < SC_SLOT_BASE || iova >= SC_SLOT_BASE + SC_SLOTS * SC_SLOT_BYTES) {
		return false;
	}
	const unsigned idx = (iova - SC_SLOT_BASE) / SC_SLOT_BYTES;
	/* Strictly enforce BALDUR_DPU_ML_SLOT_MASK (0x0f7f): reject slot 7 (cursor) in ML! */
	if (idx >= SC_SLOTS || ((BALDUR_DPU_ML_SLOT_MASK & (1u << idx)) == 0u)) {
		return false;
	}
	lck_mtx_lock(&sc_pt_mtx);
	const struct sc_slot_info *sl = &sc.slots[idx];
	const uint64_t off = (uint64_t)(iova - sl->base);
	const bool ok = sl->used && !sl->quarantined && sl->owner == SC_SLOT_ML &&
	                sl->npages > 0u && iova >= sl->base && off < sl->valid_bytes &&
	                needed_bytes <= sl->valid_bytes - off;
	lck_mtx_unlock(&sc_pt_mtx);
	return ok;
}

uint32_t
baldur_dpu_quarantined_slot_mask(void)
{
	uint32_t mask = 0u;
	lck_mtx_lock(&sc_pt_mtx);
	for (unsigned i = 0u; i < SC_SLOTS; i++) {
		if (sc.slots[i].quarantined) {
			mask |= (1u << i);
		}
	}
	lck_mtx_unlock(&sc_pt_mtx);
	return mask;
}

static void
sc_ml_build_caps(struct baldur_dpu_ml_caps *caps)
{
	memset(caps, 0, sizeof(*caps));
	caps->panel_w = sc.ml.panel_w;
	caps->panel_h = sc.ml.panel_h;
	caps->max_layers = sc.ml.max_layers;
	caps->nov_stages = sc.ml.nov_stages;
	for (uint8_t i = 0u; i < sc.ml.nov_stages && i < SC_MAX_OV_STAGES; i++) {
		caps->ov_stages[i] = sc.ml.ov_stages[i];
	}
	caps->npool = sc.ml.npool;
	for (uint8_t k = 0u; k < sc.ml.npool && k < SC_MAX_ML_PIPES; k++) {
		caps->pool_sspp[k] = sc.ml.hw_pipes[k].sspp_idx;
	}
	caps->cursor_pool_idx = sc.ml.cursor_pool_idx;
}

/* Caller MUST hold sc_ctl_mtx. */
static bool
sc_ml_detach_all_locked(uint32_t extra_ctl_flush[SC_MAX_CTLS])
{
	if (!sc.ml.capable || !dpu_va) {
		return false;
	}
	bool detached = false;
	const uint32_t ctl = DPU_CTL(sc.ml.ctl_id);
	uint32_t flush = 0u;
	for (uint8_t k = 0u; k < sc.ml.npool; k++) {
		struct sc_ml_hw_pipe *hp = &sc.ml.hw_pipes[k];
		if (!hp->active && !hp->pending_off) continue;
		if (hp->stage < 11u) {
			const uint32_t st_off = LM_STAGE_OFF(hp->stage);
			for (uint8_t m = 0u; m < sc.ml.nlms; m++) {
				const uint32_t lm = DPU_LM(sc.ml.lms[m]) + st_off;
				dpu_wr(lm + LM_FG_SRC_SEL, LM_NO_SOURCE);
				dpu_wr(lm + LM_BLEND_OP, 0u);
				dpu_wr(lm + LM_CONST_ALPHA, 0u);
			}
		}
		const uint32_t fbit = 1u << dpu_sspp[hp->sspp_idx].fetch_bit;
		dpu_wr(ctl + CTL_FETCH_ACTIVE, dpu_rd(ctl + CTL_FETCH_ACTIVE) & ~fbit);
		dpu_wr(ctl + CTL_PIPE_ACTIVE, dpu_rd(ctl + CTL_PIPE_ACTIVE) & ~fbit);
		flush |= (1u << dpu_sspp[hp->sspp_idx].flush_bit) | sc.ml.lm_flush_mask | CTL_ACTIVE_BIT;
		if (hp->is_cursor) {
			sc.cur.hides++;
		}
		hp->pending_off = 1u;
		detached = true;
	}
	if (detached && extra_ctl_flush && sc.ml.ctl_idx < SC_MAX_CTLS) {
		extra_ctl_flush[sc.ml.ctl_idx] |= flush;
	}
	return detached;
}

bool
baldur_dpu_ml_capable(void)
{
	return __atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) && sc.ml.capable;
}

uint32_t
baldur_dpu_ml_max_layers(void)
{
	return baldur_dpu_ml_capable() ? sc.ml.max_layers : 1u;
}

bool
baldur_dpu_ml_can_scanout(const struct baldur_dpu_ml_layer *layers, uint32_t count,
                          uint32_t background_argb, bool allow_cursor)
{
	if (!baldur_dpu_ml_capable()) {
		return false;
	}
	struct baldur_dpu_ml_caps caps;
	struct baldur_dpu_ml_assignment plan;
	sc_ml_build_caps(&caps);
	return sc_ml_plan_frame(&caps, layers, count, background_argb, allow_cursor, &plan);
}

bool
baldur_dpu_ml_present(const struct baldur_dpu_ml_layer *layers, uint32_t count,
                      uint32_t background_argb, bool fast_flip, bool allow_cursor)
{
	if (!baldur_dpu_ml_capable() ||
	    !__atomic_load_n(&sc.direct_ml_mode, __ATOMIC_ACQUIRE) ||
	    !layers || count == 0u || count > BALDUR_DPU_MAX_LAYERS) {
		return false;
	}
	struct baldur_dpu_ml_caps caps;
	struct baldur_dpu_ml_assignment plan;
	sc_ml_build_caps(&caps);
	if (!sc_ml_plan_frame(&caps, layers, count, background_argb, allow_cursor, &plan)) {
		return false;
	}

	lck_mtx_lock(&sc_ctl_mtx);
	/* Reject if standalone cursor API still owns DMA4, if an SMMU fault occurred,
	 * if a previous ML commit has not yet confirmed latch, or if any CTL flush is still busy. */
	if (!__atomic_load_n(&sc.direct_ml_mode, __ATOMIC_ACQUIRE) ||
	    sc.ml.faulted ||
	    sc.cur.side[0].active || sc.cur.side[1].active ||
	    sc.ml.pending_active || !sc_flush_idle()) {
		lck_mtx_unlock(&sc_ctl_mtx);
		return false;
	}

	/* Atomically validate AND pin every active layer's SMMU slot & generation under
	 * sc_pt_mtx BEFORE touching any DPU register (prevents concurrent unmap/reuse and
	 * enforces BALDUR_DPU_ML_SLOT_MASK = 0x0f7f, strictly rejecting slot 7 cursor!). */
	uint32_t new_slot_mask = 0u;
	uint32_t new_slot_gen[SC_SLOTS] = { 0u };
	lck_mtx_lock(&sc_pt_mtx);
	for (uint32_t l = 0u; l < count; l++) {
		if (!layers[l].active) continue;
		const uint64_t rows = (uint64_t)layers[l].sy + (uint64_t)layers[l].sh;
		const uint64_t need = rows * (uint64_t)layers[l].stride;
		if ((layers[l].iova & 3u) != 0u || need == 0u) {
			lck_mtx_unlock(&sc_pt_mtx);
			lck_mtx_unlock(&sc_ctl_mtx);
			return false;
		}
		const bool boot_fb_ok = (l == 0u && plan.active_count == 1u &&
		                         sc.panel_hi > sc.panel_lo &&
		                         (uint64_t)layers[l].iova >= sc.panel_lo &&
		                         (uint64_t)layers[l].iova < sc.panel_hi &&
		                         need <= sc.panel_hi - (uint64_t)layers[l].iova);
		if (boot_fb_ok) {
			continue;
		}
		if (layers[l].iova < SC_SLOT_BASE ||
		    layers[l].iova >= SC_SLOT_BASE + SC_SLOTS * SC_SLOT_BYTES) {
			lck_mtx_unlock(&sc_pt_mtx);
			lck_mtx_unlock(&sc_ctl_mtx);
			return false;
		}
		const unsigned idx = (layers[l].iova - SC_SLOT_BASE) / SC_SLOT_BYTES;
		if (idx >= SC_SLOTS || ((BALDUR_DPU_ML_SLOT_MASK & (1u << idx)) == 0u)) {
			lck_mtx_unlock(&sc_pt_mtx);
			lck_mtx_unlock(&sc_ctl_mtx);
			return false;
		}
		const struct sc_slot_info *sl = &sc.slots[idx];
		const uint64_t off = (uint64_t)(layers[l].iova - sl->base);
		if (!sl->used || sl->quarantined || sl->owner != SC_SLOT_ML ||
		    sl->npages == 0u || layers[l].iova < sl->base ||
		    off >= sl->valid_bytes || need > sl->valid_bytes - off) {
			lck_mtx_unlock(&sc_pt_mtx);
			lck_mtx_unlock(&sc_ctl_mtx);
			return false;
		}
		new_slot_mask |= (1u << idx);
		new_slot_gen[idx] = sl->generation;
	}
	sc_slot_pin_mask_locked(new_slot_mask);
	lck_mtx_unlock(&sc_pt_mtx);

	/* Layer 0: compute boot pipe addresses (VIG0+VIG1). */
	const struct baldur_dpu_ml_layer *l0 = &layers[0];
	uint32_t l0_addrs[SC_MAX_PIPES];
	for (unsigned p = 0u; p < sc.npipes; p++) {
		l0_addrs[p] = sc_pipe_addr(p, l0->iova, l0->stride);
		if (!l0_addrs[p]) {
			lck_mtx_lock(&sc_pt_mtx);
			sc_slot_unpin_mask_locked(new_slot_mask);
			lck_mtx_unlock(&sc_pt_mtx);
			lck_mtx_unlock(&sc_ctl_mtx);
			return false;
		}
	}
	for (unsigned p = 0u; p < sc.npipes; p++) {
		const uint32_t rec = sc.pipes[p].rec;
		if (sc.last_ubwc) {
			dpu_wr(rec + SC_SRC_FORMAT, sc.pipes[p].orig_format);
			dpu_wr(rec + SC_SRC_UNPACK, sc.pipes[p].orig_unpack);
			dpu_wr(rec + SC_OP_MODE, sc.pipes[p].orig_op_mode);
			dpu_wr(rec + SC_SRC_XY, sc.pipes[p].orig_src_xy);
			dpu_wr(rec + SC_SRC2_ADDR, sc.pipes[p].orig_src2);
			dpu_wr(rec + SC_YSTRIDE1, sc.pipes[p].orig_ystride1);
			dpu_wr(rec + SC_CDP_CNTL, sc.pipes[p].orig_cdp_cntl);
			dpu_wr(rec + SC_UBWC_STATIC_CTRL, sc.pipes[p].orig_ubwc_static);
		}
		dpu_wr(rec + SC_SRC0_ADDR, l0_addrs[p]);
		dpu_wr(rec + SC_YSTRIDE0, (sc.pipes[p].orig_stride & ~0xffffu) | (l0->stride & 0xffffu));
	}
	sc.last_ubwc = false;
	sc_last_stride = l0->stride;

	/* Two-pass overlay/cursor programming so departing stages clear BEFORE arriving stages write. */
	uint32_t extra_flush[SC_MAX_CTLS] = { 0u, 0u };
	const uint32_t ctl = DPU_CTL(sc.ml.ctl_id);
	uint32_t ov_flush = 0u;
	bool stage_changed_any = false;

	/* Pass 1: detach pipes that are leaving or moving to a different blend stage. */
	for (uint8_t k = 0u; k < sc.ml.npool; k++) {
		struct sc_ml_hw_pipe *hp = &sc.ml.hw_pipes[k];
		if (!hp->active) continue;
		const bool staying = plan.pipe_used[k];
		const bool stage_moved = staying && (hp->stage != plan.pipe_stage[k]);
		if (!staying || stage_moved) {
			if (hp->stage < 11u) {
				const uint32_t st_off = LM_STAGE_OFF(hp->stage);
				for (uint8_t m = 0u; m < sc.ml.nlms; m++) {
					const uint32_t lm = DPU_LM(sc.ml.lms[m]) + st_off;
					dpu_wr(lm + LM_FG_SRC_SEL, LM_NO_SOURCE);
					dpu_wr(lm + LM_BLEND_OP, 0u);
					dpu_wr(lm + LM_CONST_ALPHA, 0u);
				}
			}
			const uint32_t fbit = 1u << dpu_sspp[hp->sspp_idx].fetch_bit;
			const uint32_t pflush = 1u << dpu_sspp[hp->sspp_idx].flush_bit;
			if (!staying) {
				dpu_wr(ctl + CTL_FETCH_ACTIVE, dpu_rd(ctl + CTL_FETCH_ACTIVE) & ~fbit);
				dpu_wr(ctl + CTL_PIPE_ACTIVE, dpu_rd(ctl + CTL_PIPE_ACTIVE) & ~fbit);
				if (hp->is_cursor) {
					sc.cur.hides++;
				}
				hp->pending_off = 1u;
				hp->expected_iova = 0u;
			}
			ov_flush |= pflush | sc.ml.lm_flush_mask | CTL_ACTIVE_BIT;
			stage_changed_any = true;
		}
	}

	/* Pass 2: program active overlay & cursor pipes. */
	for (uint8_t k = 0u; k < sc.ml.npool; k++) {
		if (!plan.pipe_used[k]) continue;
		struct sc_ml_hw_pipe *hp = &sc.ml.hw_pipes[k];
		const struct baldur_dpu_ml_layer *ly = &layers[plan.pipe_layer[k]];
		const uint32_t sspp_base = DPU_MDP + dpu_sspp[hp->sspp_idx].base;
		const uint32_t rec = sspp_base + DPU_REC0;
		const uint32_t fbit = 1u << dpu_sspp[hp->sspp_idx].fetch_bit;
		const uint32_t pflush = 1u << dpu_sspp[hp->sspp_idx].flush_bit;
		const bool starting = (hp->active == 0u) || (hp->pending_off != 0u);
		const bool need_lm = starting || (hp->stage != plan.pipe_stage[k]) ||
		                     (hp->blend_op != plan.pipe_blend[k]);
		const uint32_t sz = ((uint32_t)ly->sh << 16) | (uint32_t)ly->sw;
		const uint32_t sxy = ((uint32_t)ly->sy << 16) | (uint32_t)ly->sx;
		const uint32_t oxy = ((uint32_t)ly->dy << 16) | (uint32_t)ly->dx;

		if (starting) {
			dpu_wr(sspp_base + 0x10u, 0u);
			for (unsigned q = 0u; q < 5u; q++) {
				dpu_wr(sspp_base + 0x28u + q * 4u, sc.cur.qos_regs[q]);
			}
			dpu_wr(rec + SC_CDP_CNTL, sc.cur.cdp_cntl);
			dpu_wr(rec + SC_SRC_FORMAT, SC_FMT_LINEAR_BGRA);
			dpu_wr(rec + SC_SRC_UNPACK, SC_UNPACK_BGRA);
			dpu_wr(rec + SC_OP_MODE, SC_OP_PE_OVERRIDE);
			dpu_wr(rec + SC_CONST_COLOR, 0u);
			dpu_wr(rec + SC_SW_PIX_EXT_LR, 0u);
			dpu_wr(rec + SC_SW_PIX_EXT_TB, 0u);
			dpu_wr(rec + SC_ODX_EXT_LR, 0u);
			dpu_wr(rec + SC_ODX_EXT_TB, 0u);
			dpu_wr(rec + SC_SRC1_ADDR, 0u);
			dpu_wr(rec + SC_SRC2_ADDR, 0u);
			dpu_wr(rec + SC_SRC3_ADDR, 0u);
			dpu_wr(rec + SC_YSTRIDE1, 0u);
		}
		dpu_wr(rec + SC_SRC_SIZE, sz);
		dpu_wr(rec + SC_SRC_XY, sxy);
		dpu_wr(rec + SC_OUT_SIZE, sz);
		dpu_wr(rec + SC_OUT_XY, oxy);
		dpu_wr(rec + SC_SRC0_ADDR, ly->iova);
		dpu_wr(rec + SC_YSTRIDE0, ly->stride & 0xffffu);

		if (need_lm) {
			const uint32_t st_off = LM_STAGE_OFF(plan.pipe_stage[k]);
			const uint32_t src_sel = 0xc000u | dpu_sspp[hp->sspp_idx].src_sel_byte;
			for (uint8_t m = 0u; m < sc.ml.nlms; m++) {
				const uint32_t lm = DPU_LM(sc.ml.lms[m]) + st_off;
				dpu_wr(lm + LM_CONST_ALPHA, LM_CONST_ALPHA_1);
				dpu_wr(lm + LM_BLEND_OP, plan.pipe_blend[k]);
				dpu_wr(lm + LM_FG_SRC_SEL, src_sel);
			}
			dpu_wr(ctl + CTL_FETCH_ACTIVE, dpu_rd(ctl + CTL_FETCH_ACTIVE) | fbit);
			dpu_wr(ctl + CTL_PIPE_ACTIVE, dpu_rd(ctl + CTL_PIPE_ACTIVE) | fbit);
			ov_flush |= pflush | sc.ml.lm_flush_mask | CTL_ACTIVE_BIT;
			stage_changed_any = true;
		} else {
			ov_flush |= pflush;
		}

		hp->active = 1u;
		hp->pending_off = 0u;
		hp->stage = plan.pipe_stage[k];
		hp->blend_op = plan.pipe_blend[k];
		hp->is_cursor = plan.pipe_is_cursor[k] ? 1u : 0u;
		hp->expected_iova = ly->iova;
		hp->addr = ly->iova;
		hp->stride = ly->stride;
		hp->sx = ly->sx;
		hp->sy = ly->sy;
		hp->ox = ly->dx;
		hp->oy = ly->dy;
		hp->w = ly->dw;
		hp->h = ly->dh;
		if (plan.pipe_is_cursor[k]) {
			sc.cur.sets++;
		}
	}

	if (sc.ml.ctl_idx < SC_MAX_CTLS) {
		extra_flush[sc.ml.ctl_idx] |= ov_flush;
	}
	sc_commit_extra(extra_flush);
	for (unsigned c = 0u; c < sc.nctls; c++) {
		sc.ml.pending_flush[c] = sc.ctl_flush[c] | extra_flush[c];
	}
	sc.ml.pending_l0_iova = l0->iova;
	sc.ml.pending_l0_stride = l0->stride;
	sc.ml.pending_slot_mask = new_slot_mask;
	memcpy(sc.ml.pending_slot_gen, new_slot_gen, sizeof(sc.ml.pending_slot_gen));
	sc.ml.gen++;
	if (sc.ml.gen == 0u) sc.ml.gen = 1u;
	sc.ml.pending_gen = sc.ml.gen;
	sc.ml.latched_gen = 0u;
	sc.ml.flip_start_abs = mach_absolute_time();
	sc.ml.pending_active = true;
	sc.ml.cur_active_layers = plan.active_count;
	sc.on_panel = false;
	sc.panel_confirmed = false;
	sc.shows++;
	sc.ml.flips++;
	if (fast_flip && !stage_changed_any) {
		sc.ml.fast_flips++;
	}
	lck_mtx_unlock(&sc_ctl_mtx);
	return true;
}

bool
baldur_dpu_ml_poll_latched(void)
{
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE)) {
		/* Never falsely report latched after a fault or when scanout is inactive! */
		return false;
	}
	/* Check SMMU context fault first: quarantine ALL in-flight slots, clear pending state
	 * and bump ml_gen, roll back to boot FB, disable scanout, and ALWAYS return false
	 * (even on subsequent polls after recovery!). */
	const uint32_t fsr = sc_rd(sc.cb_off + 0x58u);
	if (fsr & SC_FSR_FAULT) {
		sc.faults++;
		printf("BALDUR DPU: ML FAULT fsr=%08x far=%08x%08x fsynr0=%08x shows=%llu -> quarantine & fallback CPU copy\n",
		       fsr, sc_rd(sc.cb_off + 0x64u), sc_rd(sc.cb_off + 0x60u),
		       sc_rd(sc.cb_off + 0x68u), (unsigned long long)sc.shows);
		sc_wr(sc.cb_off + 0x58u, fsr);
		lck_mtx_lock(&sc_ctl_mtx);
		sc.ml.faulted = true;
		sc.ml.pending_active = false;
		sc.ml.pending_gen = 0u;
		sc.ml.latched_gen = 0u;
		sc.ml.gen++;
		if (sc.ml.gen == 0u) sc.ml.gen = 1u;
		lck_mtx_lock(&sc_pt_mtx);
		sc_slot_quarantine_mask_locked(sc.ml.shown_slot_mask | sc.ml.pending_slot_mask |
		                               sc.legacy_shown_mask | sc.legacy_pending_mask);
		lck_mtx_unlock(&sc_pt_mtx);
		lck_mtx_unlock(&sc_ctl_mtx);
		(void)sc_confirm_panel_latched();
		__atomic_store_n(&sc.ready, false, __ATOMIC_RELEASE);
		__atomic_store_n(&sc.direct_ml_mode, false, __ATOMIC_RELEASE);
		__atomic_store_n(&baldur_dpu_ml_state, 0u, __ATOMIC_RELEASE);
		return false;
	}
	lck_mtx_lock(&sc_ctl_mtx);
	if (sc.ml.faulted) {
		lck_mtx_unlock(&sc_ctl_mtx);
		return false;
	}
	if (!sc.ml.pending_active) {
		const bool already = (sc.ml.latched_gen != 0u && sc.ml.latched_gen == sc.ml.gen);
		lck_mtx_unlock(&sc_ctl_mtx);
		return already;
	}
	if (sc.ml.pending_gen == 0u || sc.ml.pending_gen != sc.ml.gen) {
		lck_mtx_unlock(&sc_ctl_mtx);
		return false;
	}
	for (unsigned c = 0u; c < sc.nctls; c++) {
		if (sc.ml.pending_flush[c] &&
		    (dpu_rd(DPU_CTL(sc.ctls[c]) + CTL_FLUSH) & sc.ml.pending_flush[c]) != 0u) {
			lck_mtx_unlock(&sc_ctl_mtx);
			return false;
		}
	}
	for (unsigned p = 0u; p < sc.npipes; p++) {
		const uint32_t want = sc_pipe_addr(p, sc.ml.pending_l0_iova, sc.ml.pending_l0_stride);
		if (!want || dpu_rd(sc.pipes[p].rec + SC_CURRENT0) != want) {
			lck_mtx_unlock(&sc_ctl_mtx);
			return false;
		}
	}
	const uint32_t ml_ctl = DPU_CTL(sc.ml.ctl_id);
	const uint32_t fetch_act = dpu_rd(ml_ctl + CTL_FETCH_ACTIVE);
	const uint32_t pipe_act = dpu_rd(ml_ctl + CTL_PIPE_ACTIVE);
	for (uint8_t k = 0u; k < sc.ml.npool; k++) {
		const struct sc_ml_hw_pipe *hp = &sc.ml.hw_pipes[k];
		if (hp->pending_off) {
			const uint32_t fbit = 1u << dpu_sspp[hp->sspp_idx].fetch_bit;
			if ((fetch_act & fbit) != 0u || (pipe_act & fbit) != 0u) {
				lck_mtx_unlock(&sc_ctl_mtx);
				return false;
			}
		} else if (hp->active && hp->expected_iova) {
			const uint32_t rec = DPU_MDP + dpu_sspp[hp->sspp_idx].base + DPU_REC0;
			if (dpu_rd(rec + SC_CURRENT0) != hp->expected_iova) {
				lck_mtx_unlock(&sc_ctl_mtx);
				return false;
			}
		}
	}
	/* All flushed bits cleared, detached pipes confirmed fetch-idle, and all active pipes at target IOVAs.
	 * Validate pending slot generations under sc_pt_mtx, then release previous frame's slot pins
	 * and promote pending_slot_mask -> shown_slot_mask! */
	for (uint8_t k = 0u; k < sc.ml.npool; k++) {
		struct sc_ml_hw_pipe *hp = &sc.ml.hw_pipes[k];
		if (hp->pending_off) {
			hp->active = 0u;
			hp->pending_off = 0u;
			hp->stage = 0xffu;
			hp->is_cursor = 0u;
			hp->blend_op = 0u;
			hp->expected_iova = 0u;
		}
	}
	lck_mtx_lock(&sc_pt_mtx);
	bool slot_gen_ok = true;
	for (unsigned i = 0u; i < SC_SLOTS; i++) {
		if ((sc.ml.pending_slot_mask & (1u << i)) != 0u) {
			if (sc.slots[i].quarantined ||
			    sc.slots[i].generation != sc.ml.pending_slot_gen[i]) {
				slot_gen_ok = false;
				break;
			}
		}
	}
	if (!slot_gen_ok) {
		lck_mtx_unlock(&sc_pt_mtx);
		sc.ml.pending_active = false;
		sc.ml.pending_gen = 0u;
		sc.ml.latched_gen = 0u;
		sc.ml.gen++;
		if (sc.ml.gen == 0u) sc.ml.gen = 1u;
		lck_mtx_unlock(&sc_ctl_mtx);
		return false;
	}
	sc_slot_unpin_mask_locked(sc.ml.shown_slot_mask);
	sc.ml.shown_slot_mask = sc.ml.pending_slot_mask;
	sc.ml.pending_slot_mask = 0u;
	lck_mtx_unlock(&sc_pt_mtx);

	sc.ml.latched_gen = sc.ml.pending_gen;
	sc.ml.pending_active = false;
	sc.ml.pending_gen = 0u;
	sc.ml.pending_flush[0] = 0u;
	sc.ml.pending_flush[1] = 0u;
	uint64_t ns = 0u;
	absolutetime_to_nanoseconds(mach_absolute_time() - sc.ml.flip_start_abs, &ns);
	const uint64_t us = ns / 1000u;
	sc.latches++;
	sc.latch_us += us;
	if (us > sc.latch_max_us) {
		sc.latch_max_us = us;
	}
	lck_mtx_unlock(&sc_ctl_mtx);
	return true;
}

uint32_t
baldur_dpu_frame_counter(void)
{
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) || !dpu_va) {
		return 0u;
	}
	return dpu_rd(DPU_INTF(sc.intf) + INTF_FRAME_COUNT);
}

void
baldur_dpu_ml_counts(uint64_t *ml_flips, uint64_t *ml_fast_flips,
                     uint32_t *hw_max_layers, uint32_t *cur_active_layers)
{
	if (ml_flips)          *ml_flips          = sc.ml.flips;
	if (ml_fast_flips)     *ml_fast_flips     = sc.ml.fast_flips;
	if (hw_max_layers)     *hw_max_layers     = sc.ml.capable ? sc.ml.max_layers : 1u;
	if (cur_active_layers) *cur_active_layers = sc.ml.cur_active_layers;
}

/* ---------------- DPU v13.0 Hardware VSync (GIC SPI 83 / INTF_1 or INTF_2) ---------------- */

static struct {
	uint32_t spin;
	uint32_t in_cb;
	void (*cb)(void *);
	void *ctx;
	uint64_t last_abs;
	uint64_t irqs;
	uint32_t vsync_bit;
	uint32_t intf_idx;
	uint32_t client_armed;
	uint32_t wait_armed;
	uint32_t wait_seq;
	struct baldur_dpu_vb_wait_state wait_fb;
	uint32_t wait_fb_logged;
	uint32_t display_off;
	uint32_t armed;
	uint32_t stray;
	uint32_t burst_count;
	uint64_t burst_start;
	uint32_t storm;
	uint32_t attached;
	uint32_t sanitized;
	int32_t  reg_rc;
	uint32_t hw_init;
	uint32_t hw_post;
} dpu_vb;

static inline boolean_t
dpu_vb_irq_lock(void)
{
	const boolean_t prev_ie = ml_set_interrupts_enabled(FALSE);
	while (__atomic_exchange_n(&dpu_vb.spin, 1u, __ATOMIC_ACQUIRE) != 0u) {
		__asm__ volatile ("yield" ::: "memory");
	}
	return prev_ie;
}

static inline void
dpu_vb_irq_unlock(boolean_t prev_ie)
{
	__atomic_store_n(&dpu_vb.spin, 0u, __ATOMIC_RELEASE);
	ml_set_interrupts_enabled(prev_ie);
}

/* Synchronize MDP_INTR_EN and GIC SPI 83 mask with (client_armed, wait_armed, display_off, storm, cb).
 * Caller MUST hold dpu_vb_irq_lock(). */
static void
dpu_vb_sync_hw_locked(void)
{
	const uint32_t bit = dpu_vb.vsync_bit;
	if (!dpu_va || !bit || !dpu_vb.attached) {
		return;
	}
	const bool client_want = (dpu_vb.client_armed != 0u) && (dpu_vb.cb != NULL);
	const bool wait_want = (dpu_vb.wait_armed != 0u);
	const bool want = (client_want || wait_want) && (dpu_vb.display_off == 0u) &&
	                  (dpu_vb.storm == 0u);
	const uint32_t was_armed = dpu_vb.armed;
	const uint32_t en = dpu_rd(DPU_MDP_INTR_EN);
	if (want) {
		if (!was_armed) {
			dpu_wr(DPU_MDP_INTR_CLR, bit);
		}
		dpu_wr(DPU_MDP_INTR_EN, en | bit);
		__asm__ volatile ("dsb sy" ::: "memory");
		dpu_vb.armed = 1u;
		if (armcpu_spi_mask) {
			(void)armcpu_spi_mask(DPU_GIC_INTID, false);
		}
	} else {
		dpu_wr(DPU_MDP_INTR_EN, en & ~bit);
		__asm__ volatile ("dsb sy" ::: "memory");
		dpu_vb.armed = 0u;
		if (armcpu_spi_mask) {
			(void)armcpu_spi_mask(DPU_GIC_INTID, true);
		}
	}
}

static bool
dpu_vb_wait_begin(uint32_t *out_seq, uint64_t *out_irqs)
{
	const boolean_t prev_ie = dpu_vb_irq_lock();
	if (!dpu_vb.attached || dpu_vb.storm != 0u || dpu_vb.display_off != 0u || dpu_vb.wait_fb.fell_back) {
		dpu_vb_irq_unlock(prev_ie);
		return false;
	}
	dpu_vb.wait_armed = 1u;
	dpu_vb_sync_hw_locked();
	const uint32_t seq = __atomic_load_n(&dpu_vb.wait_seq, __ATOMIC_ACQUIRE);
	const uint64_t irqs = dpu_vb.irqs;
	const bool ok = (dpu_vb.armed != 0u);
	if (!ok) {
		dpu_vb.wait_armed = 0u;
	}
	dpu_vb_irq_unlock(prev_ie);
	if (ok) {
		if (out_seq) *out_seq = seq;
		if (out_irqs) *out_irqs = irqs;
	}
	return ok;
}

static void
dpu_vb_wait_end(void)
{
	const boolean_t prev_ie = dpu_vb_irq_lock();
	if (dpu_vb.wait_armed != 0u) {
		dpu_vb.wait_armed = 0u;
		dpu_vb_sync_hw_locked();
	}
	dpu_vb_irq_unlock(prev_ie);
}

static bool
dpu_vb_wait_sleep_step(uint32_t *io_seq, uint64_t *io_irqs, uint32_t timeout_us)
{
	const uint32_t seen = *io_seq;
	const uint64_t t_before = mach_absolute_time();
	(void)assert_wait_timeout((event_t)(uintptr_t)&dpu_vb.wait_seq,
	                          THREAD_UNINT, timeout_us, NSEC_PER_USEC);
	if (__atomic_load_n(&dpu_vb.wait_seq, __ATOMIC_ACQUIRE) != seen) {
		clear_wait(current_thread(), THREAD_AWAKENED);
	} else {
		thread_block(THREAD_CONTINUE_NULL);
	}
	uint64_t dt_ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time() - t_before, &dt_ns);

	const boolean_t prev_ie = dpu_vb_irq_lock();
	const uint32_t cur_seq = __atomic_load_n(&dpu_vb.wait_seq, __ATOMIC_ACQUIRE);
	const uint64_t cur_irqs = dpu_vb.irqs;
	const bool irq_adv = (cur_irqs != *io_irqs);
	const bool keep_hw = baldur_dpu_vb_wait_step(&dpu_vb.wait_fb, irq_adv, dt_ns,
	                                             dpu_vb.storm != 0u, dpu_vb.display_off != 0u);
	bool log_fb = false;
	uint32_t snap_storm = 0u, snap_stall = 0u;
	if (!keep_hw && dpu_vb.wait_fb.fell_back && !dpu_vb.wait_fb_logged) {
		dpu_vb.wait_fb_logged = 1u;
		snap_storm = dpu_vb.storm;
		snap_stall = dpu_vb.wait_fb.stall_ns / 1000000u;
		log_fb = true;
	}
	dpu_vb_irq_unlock(prev_ie);

	*io_seq = cur_seq;
	*io_irqs = cur_irqs;
	if (log_fb) {
		printf("BALDUR DPU: hw vblank wait fallback engaged (storm=%u stall_ms=%u irqs=%llu)\n",
		       snap_storm, snap_stall, (unsigned long long)cur_irqs);
	}
	return keep_hw;
}

/* One-shot boot sanitization of stale UEFI/ABL MDSS, MDP, INTF, and DSI0/DSI1
 * interrupt latches on shared level-high GIC SPI 83 before first attach. */
static void
dpu_vblank_sanitize_mdss_once(uint32_t *out_init_hw, uint32_t *out_post_hw)
{
	const uint32_t init_hw = dpu_rd(DPU_MDSS_INTR_ST);
	if (out_init_hw) *out_init_hw = init_hw;

	dpu_wr(DPU_MDP_INTR_EN, 0u);
	dpu_wr(DPU_MDP_INTR2_EN, 0u);
	dpu_wr(DPU_MDP_HIST_EN, 0u);
	for (uint32_t i = 0u; i < 4u; i++) {
		dpu_wr(0x18e000u + i * 0x1000u + 0x1c0u, 0u);
	}
	dpu_wr(0x18f800u, 0u);
	dpu_wr(0x190800u, 0u);

	dpu_wr(DPU_MDP_INTR_CLR, 0xffffffffu);
	dpu_wr(DPU_MDP_INTR2_CLR, 0xffffffffu);
	dpu_wr(DPU_MDP_HIST_CLR, 0xffffffffu);
	for (uint32_t i = 0u; i < 4u; i++) {
		dpu_wr(0x18e000u + i * 0x1000u + 0x1c8u, 0xffffffffu);
	}
	dpu_wr(0x18f808u, 0xffffffffu);
	dpu_wr(0x190808u, 0xffffffffu);
	__asm__ volatile ("dsb sy" ::: "memory");

	static const uint64_t dsi_pa[2] = { DPU_DSI0_PA, DPU_DSI1_PA };
	for (unsigned i = 0u; i < 2u; i++) {
		if ((init_hw & (1u << (4u + i))) == 0u) continue;
		vm_offset_t dsi_va = dpu_map(dsi_pa[i], DPU_DSI_LEN);
		if (dsi_va != 0u) {
			*(volatile uint32_t *)(dsi_va + 0x10cu) = 0xffffffffu;
			*(volatile uint32_t *)(dsi_va + 0x110u) = 0x51115501u;
			*(volatile uint32_t *)(dsi_va + 0x110u) = 0u;
			__asm__ volatile ("dsb sy" ::: "memory");
			ml_io_unmap(dsi_va, DPU_DSI_LEN);
		}
	}

	const uint32_t post_hw = dpu_rd(DPU_MDSS_INTR_ST);
	if (out_post_hw) *out_post_hw = post_hw;
}

static void
dpu_vblank_irq(void *ctx)
{
	(void)ctx;
	const boolean_t prev_ie = dpu_vb_irq_lock();
	const uint32_t bit = dpu_vb.vsync_bit;
	if (!dpu_va || !bit) {
		if (armcpu_spi_mask) {
			(void)armcpu_spi_mask(DPU_GIC_INTID, true);
		}
		dpu_vb_irq_unlock(prev_ie);
		return;
	}
	if (dpu_vb.storm != 0u) {
		dpu_wr(DPU_MDP_INTR_EN, dpu_rd(DPU_MDP_INTR_EN) & ~bit);
		__asm__ volatile ("dsb sy" ::: "memory");
		dpu_vb.armed = 0u;
		if (armcpu_spi_mask) {
			(void)armcpu_spi_mask(DPU_GIC_INTID, true);
		}
		dpu_vb_irq_unlock(prev_ie);
		return;
	}

	const uint32_t hw = dpu_rd(DPU_MDSS_INTR_ST);
	const uint32_t en = dpu_rd(DPU_MDP_INTR_EN);
	const uint32_t st = dpu_rd(DPU_MDP_INTR_ST);
	/* Only inspect and clear our own VSYNC bit; never clear foreign MDP/INTR2/HIST bits at runtime. */
	/* Even a stuck, enabled VSYNC bit must trip the fuse. 64 entries in
	 * 50 ms leaves ample margin above the fastest supported panel. */
	const uint64_t ts = mach_absolute_time();
	uint64_t elapsed_ns = 0;
	absolutetime_to_nanoseconds(ts - dpu_vb.burst_start, &elapsed_ns);
	if (!dpu_vb.burst_count || elapsed_ns >= 50000000ull) {
		dpu_vb.burst_start = ts;
		dpu_vb.burst_count = 0u;
	}
	const bool flood = ++dpu_vb.burst_count >= 64u;
	if (flood || !(hw & DPU_MDSS_INTR_MDP) || !(st & en & bit)) {
		bool wake_storm = false;
		if (flood || ++dpu_vb.stray >= 64u) {
			dpu_wr(DPU_MDP_INTR_EN, en & ~bit);
			__asm__ volatile ("dsb sy" ::: "memory");
			dpu_vb.armed = 0u;
			dpu_vb.storm = 1u;
			if (armcpu_spi_mask) {
				(void)armcpu_spi_mask(DPU_GIC_INTID, true);
			}
			if (dpu_vb.wait_armed != 0u) {
				__atomic_add_fetch(&dpu_vb.wait_seq, 1u, __ATOMIC_RELEASE);
				wake_storm = true;
			}
		}
		dpu_vb_irq_unlock(prev_ie);
		if (wake_storm) {
			thread_wakeup((event_t)(uintptr_t)&dpu_vb.wait_seq);
		}
		return;
	}

	dpu_wr(DPU_MDP_INTR_CLR, bit);
	__asm__ volatile ("dsb sy" ::: "memory");

	/* Progress between short waits also breaks a continuous stall. */
	if (!dpu_vb.wait_fb.fell_back) dpu_vb.wait_fb.stall_ns = 0u;
	__atomic_store_n(&dpu_vb.last_abs, ts, __ATOMIC_RELEASE);
	dpu_vb.irqs++;
	dpu_vb.stray = 0u;
	const bool wake_waiter = (dpu_vb.wait_armed != 0u);
	if (wake_waiter) {
		__atomic_add_fetch(&dpu_vb.wait_seq, 1u, __ATOMIC_RELEASE);
	}

	void (*cb)(void *) = NULL;
	void *cb_ctx = NULL;
	if (dpu_vb.client_armed != 0u && dpu_vb.armed != 0u && dpu_vb.cb != NULL) {
		cb = dpu_vb.cb;
		cb_ctx = dpu_vb.ctx;
		__atomic_fetch_add(&dpu_vb.in_cb, 1u, __ATOMIC_ACQ_REL);
	}
	dpu_vb_irq_unlock(prev_ie);

	if (wake_waiter) {
		thread_wakeup((event_t)(uintptr_t)&dpu_vb.wait_seq);
	}
	if (cb) {
		cb(cb_ctx);
		__atomic_fetch_sub(&dpu_vb.in_cb, 1u, __ATOMIC_RELEASE);
	}
}

int
sheng_dpu_vblank_register(void (*cb)(void *), void *ctx)
{
	lck_mtx_lock(&dpu_vb_reg_mtx);
	if (!cb) {
		const boolean_t prev_ie = dpu_vb_irq_lock();
		dpu_vb.client_armed = 0u;
		dpu_vb.cb = NULL;
		dpu_vb.ctx = NULL;
		dpu_vb_sync_hw_locked();
		dpu_vb_irq_unlock(prev_ie);
		/* Wait for any in-flight ISR callback to finish before caller frees ctx/event source. */
		while (__atomic_load_n(&dpu_vb.in_cb, __ATOMIC_ACQUIRE) != 0u) {
			__asm__ volatile ("yield" ::: "memory");
		}
		lck_mtx_unlock(&dpu_vb_reg_mtx);
		return 0;
	}
	uint32_t enable = 1u;
	PE_parse_boot_argn("baldur-hw-vblank", &enable, sizeof(enable));
	if (!enable) {
		const boolean_t prev_ie = dpu_vb_irq_lock();
		dpu_vb.reg_rc = -2;
		dpu_vb_irq_unlock(prev_ie);
		lck_mtx_unlock(&dpu_vb_reg_mtx);
		printf("BALDUR DPU: hw vblank disabled by baldur-hw-vblank=0\n");
		return -1;
	}
	if (!armcpu_spi_attach || !dpu_mapped()) {
		const boolean_t prev_ie = dpu_vb_irq_lock();
		dpu_vb.reg_rc = -3;
		dpu_vb_irq_unlock(prev_ie);
		lck_mtx_unlock(&dpu_vb_reg_mtx);
		printf("BALDUR DPU: hw vblank unavailable (spi=%d map=%d)\n",
		       armcpu_spi_attach != NULL, dpu_va != 0);
		return -1;
	}
	/* Dynamically select the active primary DSI timing interface (INTF_1 or INTF_2). */
	const uint32_t eng1 = dpu_rd(DPU_INTF(1u) + INTF_TIMING_EN);
	const uint32_t eng2 = dpu_rd(DPU_INTF(2u) + INTF_TIMING_EN);
	uint32_t bit = 0u;
	uint32_t intf_idx = 0u;
	if (eng1 & 1u) {
		bit = DPU_VSYNC_INTF1;
		intf_idx = 1u;
	} else if (eng2 & 1u) {
		bit = DPU_VSYNC_INTF2;
		intf_idx = 2u;
	} else {
		const boolean_t prev_ie = dpu_vb_irq_lock();
		dpu_vb.reg_rc = -4;
		dpu_vb_irq_unlock(prev_ie);
		lck_mtx_unlock(&dpu_vb_reg_mtx);
		printf("BALDUR DPU: hw vblank skipped (INTF_1=%#x INTF_2=%#x timing off)\n", eng1, eng2);
		return -1;
	}

	/* Sanitize stale UEFI/ABL interrupts ONLY once before initial attach so later
	 * re-registrations never clobber DP or other runtime MDP interrupt consumers. */
	uint32_t hw_init = 0u, hw_post = 0u;
	if (!dpu_vb.sanitized) {
		dpu_vblank_sanitize_mdss_once(&hw_init, &hw_post);
		const boolean_t prev_ie = dpu_vb_irq_lock();
		dpu_vb.hw_init = hw_init;
		dpu_vb.hw_post = hw_post;
		dpu_vb.sanitized = 1u;
		dpu_vb_irq_unlock(prev_ie);
	} else {
		hw_init = dpu_vb.hw_init;
		hw_post = dpu_rd(DPU_MDSS_INTR_ST);
		const boolean_t prev_ie = dpu_vb_irq_lock();
		dpu_vb.hw_post = hw_post;
		dpu_vb_irq_unlock(prev_ie);
	}
	if ((hw_post & ~DPU_MDSS_INTR_MDP) != 0u) {
		const boolean_t prev_ie = dpu_vb_irq_lock();
		dpu_vb.reg_rc = -5;
		dpu_vb_irq_unlock(prev_ie);
		lck_mtx_unlock(&dpu_vb_reg_mtx);
		printf("BALDUR DPU: hw vblank skipped (non-MDP MDSS intr persisted hw=%#x->%#x)\n",
		       hw_init, hw_post);
		return -1;
	}

	/* Quiesce any prior callback before swapping (cb, ctx) atomically under the IRQ lock. */
	boolean_t prev_ie = dpu_vb_irq_lock();
	dpu_vb.client_armed = 0u;
	dpu_vb.cb = NULL;
	dpu_vb.ctx = NULL;
	dpu_vb_sync_hw_locked();
	dpu_vb_irq_unlock(prev_ie);
	while (__atomic_load_n(&dpu_vb.in_cb, __ATOMIC_ACQUIRE) != 0u) {
		__asm__ volatile ("yield" ::: "memory");
	}

	prev_ie = dpu_vb_irq_lock();
	dpu_vb.vsync_bit = bit;
	dpu_vb.intf_idx = intf_idx;
	dpu_vb.ctx = ctx;
	dpu_vb.cb = cb;
	dpu_vb.armed = 0u;
	dpu_vb.storm = 0u;
	dpu_vb.burst_count = 0u;
	dpu_vb.stray = 0u;
	dpu_wr(DPU_MDP_INTR_EN, dpu_rd(DPU_MDP_INTR_EN) & ~bit);
	dpu_wr(DPU_MDP_INTR_CLR, bit);
	__asm__ volatile ("dsb sy" ::: "memory");
	const bool already_attached = (dpu_vb.attached != 0u);
	dpu_vb_irq_unlock(prev_ie);

	if (!already_attached) {
		uint32_t rb = 0u;
		uint64_t router = 0u;
		const int rc = armcpu_spi_attach(DPU_GIC_INTID, false, dpu_vblank_irq, NULL, &rb, &router);
		if (rc != 0) {
			prev_ie = dpu_vb_irq_lock();
			dpu_vb.cb = NULL;
			dpu_vb.ctx = NULL;
			dpu_vb.reg_rc = -6;
			dpu_vb_irq_unlock(prev_ie);
			lck_mtx_unlock(&dpu_vb_reg_mtx);
			printf("BALDUR DPU: hw vblank GIC SPI 83 attach failed rc=%#x\n", (unsigned)rc);
			return -1;
		}
		prev_ie = dpu_vb_irq_lock();
		dpu_vb.attached = 1u;
		dpu_vb.reg_rc = 1;
		dpu_vb_sync_hw_locked();
		dpu_vb_irq_unlock(prev_ie);
		printf("BALDUR DPU: hw vblank GIC SPI 83 (INTID %u, INTF_%u_VSYNC eng=%#x/%#x hw=%#x->%#x) attached rb=%#x router=%#llx\n",
		       DPU_GIC_INTID, intf_idx, eng1, eng2, hw_init, hw_post, rb, (unsigned long long)router);
	} else {
		prev_ie = dpu_vb_irq_lock();
		dpu_vb.reg_rc = 1;
		dpu_vb_sync_hw_locked();
		dpu_vb_irq_unlock(prev_ie);
	}
	lck_mtx_unlock(&dpu_vb_reg_mtx);
	return 0;
}

void
sheng_dpu_vblank_arm(bool enable)
{
	const boolean_t prev_ie = dpu_vb_irq_lock();
	dpu_vb.client_armed = enable ? 1u : 0u;
	dpu_vb_sync_hw_locked();
	dpu_vb_irq_unlock(prev_ie);
}

void
baldur_dpu_vblank_suspend(bool off)
{
	const boolean_t prev_ie = dpu_vb_irq_lock();
	dpu_vb.display_off = off ? 1u : 0u;
	if (!off && dpu_vb.storm == 0u) {
		dpu_vb.wait_fb.stall_ns = 0u;
		dpu_vb.wait_fb.fell_back = 0u;
		dpu_vb.wait_fb_logged = 0u;
	}
	const bool wake_waiter = off && (dpu_vb.wait_armed != 0u);
	if (wake_waiter) {
		__atomic_add_fetch(&dpu_vb.wait_seq, 1u, __ATOMIC_RELEASE);
	}
	dpu_vb_sync_hw_locked();
	dpu_vb_irq_unlock(prev_ie);
	if (wake_waiter) {
		thread_wakeup((event_t)(uintptr_t)&dpu_vb.wait_seq);
	}
}

bool
baldur_dpu_vblank_healthy(void)
{
	const boolean_t prev_ie = dpu_vb_irq_lock();
	const bool ok = (dpu_vb.attached != 0u) && (dpu_vb.storm == 0u) && (dpu_vb.display_off == 0u);
	dpu_vb_irq_unlock(prev_ie);
	return ok;
}

bool
baldur_dpu_vblank_stormed(void)
{
	const boolean_t prev_ie = dpu_vb_irq_lock();
	const bool stormed = (dpu_vb.storm != 0u);
	dpu_vb_irq_unlock(prev_ie);
	return stormed;
}

uint32_t
baldur_dpu_vblank_wait_fallback(void)
{
	const boolean_t prev_ie = dpu_vb_irq_lock();
	const uint32_t fb = dpu_vb.wait_fb.fell_back ? 1u : 0u;
	dpu_vb_irq_unlock(prev_ie);
	return fb;
}

uint64_t
sheng_dpu_vblank_last_abs(void)
{
	return __atomic_load_n(&dpu_vb.last_abs, __ATOMIC_ACQUIRE);
}

void
baldur_dpu_vblank_stats(uint64_t *irqs, uint32_t *armed, uint32_t *stray, uint32_t *storm)
{
	const boolean_t prev_ie = dpu_vb_irq_lock();
	if (irqs) *irqs = dpu_vb.irqs;
	if (armed) *armed = dpu_vb.armed;
	if (stray) *stray = dpu_vb.stray;
	if (storm) *storm = dpu_vb.storm;
	dpu_vb_irq_unlock(prev_ie);
}

void
baldur_dpu_vblank_diag(int32_t *rc, uint32_t *hw_init, uint32_t *hw_post, uint32_t *intf_idx)
{
	const boolean_t prev_ie = dpu_vb_irq_lock();
	if (rc) *rc = dpu_vb.reg_rc;
	if (hw_init) *hw_init = dpu_vb.hw_init;
	if (hw_post) *hw_post = dpu_vb.hw_post;
	if (intf_idx) *intf_idx = dpu_vb.intf_idx;
	dpu_vb_irq_unlock(prev_ie);
}
