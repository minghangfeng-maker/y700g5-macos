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
#define SC_TABLE_PAGES    256u
#define SC_SLOT_BASE      0x80000000u
#define SC_SLOT_BYTES     (32u << 20)
#define SC_SLOTS          8u
#define SC_DESKTOP_SLOTS  7u          /* Slots 0..6 for desktop scanout; slot 7 reserved for HW cursor */
#define SC_CURSOR_SLOT    7u
#define SC_CURSOR_IOVA    (SC_SLOT_BASE + SC_CURSOR_SLOT * SC_SLOT_BYTES) /* 0x8e000000 */
#define SC_CURSOR_MAX_DIM 512u
#define SC_CURSOR_MAX_PGS 256u        /* 512 * 512 * 4 = 1 MiB */
#define SC_MAX_PIPES      4u
#define SC_MAX_CTLS       2u
#define SC_MAX_SIDE_LMS   4u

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
	uint32_t base;
};

static const struct dpu_sspp_desc dpu_sspp[] = {
	{ "vig0",  0u, 16u, 0x2b000u },
	{ "vig1",  1u, 17u, 0x34000u },
	{ "vig2",  2u, 18u, 0x3d000u },
	{ "vig3", 18u, 19u, 0x46000u },
	{ "dma0", 11u,  0u, 0x97000u },
	{ "dma1", 12u,  1u, 0xa0000u },
	{ "dma2", 24u,  2u, 0xa9000u },
	{ "dma3", 25u,  3u, 0xb2000u },
	{ "dma4", 13u,  4u, 0xbb000u },
	{ "dma5", 14u,  5u, 0xc4000u },
};
#define DPU_NSSPP (sizeof(dpu_sspp) / sizeof(dpu_sspp[0]))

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

struct sc_slot_info {
	bool used;
	bool quarantined;
	uint32_t base;
	uint32_t npages;
	uint32_t generation;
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

static struct {
	bool ready;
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
	unsigned tnext, bank, smr;
	uint32_t panel_s2cr, cb_off;
	unsigned nctls;
	uint32_t ctls[SC_MAX_CTLS];
	uint32_t ctl_flush[SC_MAX_CTLS];
	uint32_t intf;
	unsigned npipes;
	struct sc_pipe pipes[SC_MAX_PIPES];
	struct sc_slot_info slots[SC_SLOTS];
	struct sc_cursor_state cur;
	int wait_sleep_chan;
	uint64_t shows, latches, latch_us, latch_max_us, timeouts, faults, maps, map_failures, ubwc_flips;
} sc;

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
			if ((dpu_rd(DPU_CTL(sc.ctls[c]) + CTL_FLUSH) & sc.ctl_flush[c]) != 0u) {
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

static void
sc_restore_panel_pipes(void)
{
	lck_mtx_lock(&sc_ctl_mtx);
	uint32_t extra_flush[SC_MAX_CTLS] = { 0u, 0u };
	const bool had_cursor = sc.cur.capable && (sc.cur.side[0].active || sc.cur.side[1].active);
	if (had_cursor) {
		sc_cursor_detach_hw_locked(false, extra_flush);
	}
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
	if (had_cursor) {
		uint32_t cur_masks[2] = {
			sc.cur.side[0].active ? ((1u << dpu_sspp[8].flush_bit) | sc.cur.side[0].lm_flush_mask | CTL_ACTIVE_BIT) : 0u,
			sc.cur.side[1].active ? ((1u << dpu_sspp[9].flush_bit) | sc.cur.side[1].lm_flush_mask | CTL_ACTIVE_BIT) : 0u,
		};
		if (sc_cursor_wait_idle_locked(cur_masks)) {
			sc.cur.side[0].active = 0u;
			sc.cur.side[1].active = 0u;
		}
	}
	sc.on_panel = true;
	lck_mtx_unlock(&sc_ctl_mtx);
}

/* Discover unused DMA4/DMA5 and free LM blend stage across active dual-LM panel split. */
static void
sc_cursor_discover(uint32_t w, uint32_t h)
{
	memset(&sc.cur, 0, sizeof(sc.cur));
	if (w < 64u || h < 64u || (w & 1u) != 0u) {
		return;
	}
	/* Ensure DMA4 (bit 4) and DMA5 (bit 5) are completely idle on ALL 6 CTLs. */
	const uint32_t cur_bits = (1u << dpu_sspp[8].fetch_bit) | (1u << dpu_sspp[9].fetch_bit);
	for (unsigned c = 0u; c < 6u; c++) {
		const uint32_t base = DPU_CTL(c);
		if ((dpu_rd(base + CTL_FETCH_ACTIVE) | dpu_rd(base + CTL_PIPE_ACTIVE)) & cur_bits) {
			return;
		}
	}
	sc.cur.side[0].sspp_idx = 8u; /* DMA4 */
	sc.cur.side[0].src_sel  = 0xc004u;
	sc.cur.side[1].sspp_idx = 9u; /* DMA5 */
	sc.cur.side[1].src_sel  = 0xc005u;

	uint32_t left_w = 0u, right_w = 0u;
	for (unsigned ci = 0u; ci < sc.nctls; ci++) {
		const uint32_t ctl_id = sc.ctls[ci];
		const uint32_t lmask = dpu_rd(DPU_CTL(ctl_id) + CTL_LAYER_ACTIVE);
		for (unsigned m = 0u; m < 8u; m++) {
			if (!(lmask & (1u << m))) continue;
			const uint32_t lm_base = DPU_LM(m);
			const uint32_t op = dpu_rd(lm_base + LM_OP_MODE);
			const uint32_t out_sz = dpu_rd(lm_base + LM_OUT_SIZE);
			const uint32_t out_w = out_sz & 0xffffu;
			const uint32_t out_h = out_sz >> 16;
			if (out_w == 0u || out_h != h) {
				return; /* Unexpected mixer height or zero width */
			}
			const unsigned side = (op & (1u << 31)) ? 1u : 0u;
			struct sc_cursor_side *sd = &sc.cur.side[side];
			if (sd->nlms == 0u) {
				sd->ctl_id = ctl_id;
			} else if (sd->ctl_id != ctl_id) {
				return; /* Split side spans multiple CTLs — unsupported */
			}
			if (sd->nlms >= SC_MAX_SIDE_LMS) {
				return; /* Exceeds supported LM capacity — never silently drop LMs */
			}
			sd->lms[sd->nlms++] = (uint8_t)m;
			sd->lm_flush_mask |= (1u << dpu_lm_flush_bit[m]);
			if (side == 0u) {
				if (left_w && left_w != out_w) return;
				left_w = out_w;
			} else {
				if (right_w && right_w != out_w) return;
				right_w = out_w;
			}
		}
	}
	/* Strictly verify both left and right LM widths cover the full panel width. */
	if (sc.cur.side[0].nlms == 0u || sc.cur.side[1].nlms == 0u ||
	    left_w == 0u || right_w == 0u || left_w + right_w != w) {
		return;
	}

	/* Find a blend stage (prefer 6..10, above base desktop pipe) free on every panel LM. */
	uint32_t chosen_stage = 0xffu;
	for (uint32_t s = 6u; s < 11u; s++) {
		bool free_all = true;
		for (unsigned side = 0u; side < 2u && free_all; side++) {
			for (unsigned i = 0u; i < sc.cur.side[side].nlms; i++) {
				const uint32_t lm = DPU_LM(sc.cur.side[side].lms[i]);
				if (dpu_rd(lm + LM_STAGE_OFF(s) + LM_FG_SRC_SEL) != LM_NO_SOURCE) {
					free_all = false;
					break;
				}
			}
		}
		if (free_all) {
			chosen_stage = s;
			break;
		}
	}
	if (chosen_stage == 0xffu) {
		return;
	}

	/* Snapshot QoS and CDP_CNTL defaults from the first active panel SSPP pipe. */
	const uint32_t ref_sspp = DPU_MDP + dpu_sspp[sc.pipes[0].sspp].base;
	for (unsigned q = 0u; q < 5u; q++) {
		sc.cur.qos_regs[q] = dpu_rd(ref_sspp + 0x28u + q * 4u);
	}
	sc.cur.cdp_cntl = sc.pipes[0].orig_cdp_cntl;
	sc.cur.panel_w = w;
	sc.cur.panel_h = h;
	sc.cur.half_w = left_w;
	sc.cur.stage = chosen_stage;
	sc.cur.capable = true;
	printf("BALDUR DPU: hw cursor capable: DMA4(L %u lm w=%u, ctl%u) + DMA5(R %u lm w=%u, ctl%u) stage=%u\n",
	       sc.cur.side[0].nlms, left_w, sc.cur.side[0].ctl_id,
	       sc.cur.side[1].nlms, right_w, sc.cur.side[1].ctl_id,
	       sc.cur.stage);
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
	sc_cursor_discover(w, h);
	__atomic_store_n(&sc.ready, true, __ATOMIC_RELEASE);
	printf("BALDUR DPU: scanout READY on bank %u (%u rects, %u ctls, cursor=%u)\n",
	       sc.bank, sc.npipes, sc.nctls, sc.cur.capable ? 1u : 0u);
	return 0;
}

uint32_t
baldur_dpu_map(const uint64_t *pages, uint32_t npages)
{
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) || !pages || npages == 0u ||
	    npages > SC_SLOT_BYTES / 0x1000u) {
		return 0;
	}
	lck_mtx_lock(&sc_pt_mtx);
	for (unsigned i = 0; i < SC_DESKTOP_SLOTS; i++) {
		struct sc_slot_info *sl = &sc.slots[i];
		if (sl->used || sl->quarantined) {
			continue;
		}
		const uint32_t iova = SC_SLOT_BASE + i * SC_SLOT_BYTES;
		sl->used = true;
		sl->base = iova;
		sl->npages = npages;
		sl->valid_bytes = (uint64_t)npages * 0x1000ull;
		sl->generation++;
		if (!sc_map_locked(iova, pages, npages)) {
			const bool cleaned = sc_unmap_locked(iova, npages);
			sl->used = false;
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
	    ((iova - SC_SLOT_BASE) % SC_SLOT_BYTES) != 0u) {
		return false;
	}
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) && !sc.panel_confirmed) {
		/* Never unmap or recycle a slot unless hardware is confirmed off all slots. */
		return false;
	}
	const unsigned idx = (iova - SC_SLOT_BASE) / SC_SLOT_BYTES;
	lck_mtx_lock(&sc_pt_mtx);
	struct sc_slot_info *sl = &sc.slots[idx];
	if (!sl->used || sl->quarantined || sl->base != iova || sl->npages != npages) {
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
	sl->npages = 0u;
	sl->valid_bytes = 0u;
	sl->generation++;
	lck_mtx_unlock(&sc_pt_mtx);
	return true;
}

bool
baldur_dpu_show(uint32_t addr, uint32_t stride)
{
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) || addr < SC_SLOT_BASE ||
	    addr >= SC_SLOT_BASE + SC_DESKTOP_SLOTS * SC_SLOT_BYTES ||
	    stride < 4u || stride >= 0x10000u) {
		return false;
	}
	lck_mtx_lock(&sc_ctl_mtx);
	if (!sc_flush_idle()) {
		lck_mtx_unlock(&sc_ctl_mtx);
		return false;
	}
	uint32_t addrs[SC_MAX_PIPES];
	for (unsigned p = 0; p < sc.npipes; p++) {
		addrs[p] = sc_pipe_addr(p, addr, stride);
		if (!addrs[p]) {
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
	if (!__atomic_load_n(&sc.ready, __ATOMIC_ACQUIRE) || sc.on_panel) {
		return true;
	}
	if (!sc_flush_idle()) {
		return false;
	}
	sc_restore_panel_pipes();
	return true;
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
	sc_restore_panel_pipes();
	for (unsigned step = 0; step < 240u; step++) {
		if (sc_pipes_at(0u)) {
			sc.panel_confirmed = true;
			return true;
		}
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
			(void)sc_confirm_panel_latched();
			__atomic_store_n(&sc.ready, false, __ATOMIC_RELEASE);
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
			if (addr == 0u) {
				sc.panel_confirmed = true;
			}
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
		(void)sc_confirm_panel_latched();
		__atomic_store_n(&sc.ready, false, __ATOMIC_RELEASE);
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
	if (!sc.panel_confirmed && sc_pipes_at(0u)) {
		sc.panel_confirmed = true;
	}
	return sc.panel_confirmed;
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
	if (!baldur_dpu_cursor_capable() || !pages || npages == 0u || npages > SC_CURSOR_MAX_PGS ||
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
	if (sl->used || sl->quarantined) {
		lck_mtx_unlock(&sc_pt_mtx);
		return 0u;
	}
	sl->used = true;
	sl->base = SC_CURSOR_IOVA;
	sl->npages = npages;
	sl->valid_bytes = valid_bytes;
	sl->generation++;
	if (!sc_map_locked(SC_CURSOR_IOVA, pages, npages)) {
		const bool cleaned = sc_unmap_locked(SC_CURSOR_IOVA, npages);
		sl->used = false;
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
	if (!sl->used || sl->quarantined || sl->npages != pgs || pgs == 0u) {
		lck_mtx_unlock(&sc_pt_mtx);
		return false;
	}
	if (!sc_unmap_locked(SC_CURSOR_IOVA, pgs)) {
		sl->quarantined = true;
		lck_mtx_unlock(&sc_pt_mtx);
		return false;
	}
	sl->used = false;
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
	}
	lck_mtx_unlock(&sc_ctl_mtx);
	return idle;
}

bool
baldur_dpu_cursor_set(uint32_t iova, uint32_t stride, uint32_t surf_w, uint32_t surf_h,
                      int32_t panel_x, int32_t panel_y, uint32_t w, uint32_t h)
{
	if (!baldur_dpu_cursor_capable() || !sc.cur.mapped || iova != SC_CURSOR_IOVA ||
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

	lck_mtx_lock(&sc_ctl_mtx);
	uint32_t side_flush[2] = { 0u, 0u };
	uint32_t deactivate_flush[2] = { 0u, 0u };
	const uint32_t st_off = LM_STAGE_OFF(sc.cur.stage);
	for (unsigned s = 0u; s < 2u; s++) {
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
