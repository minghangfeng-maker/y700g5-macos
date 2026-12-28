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
extern bool sm8850_apps_smmu_lock(void);
extern void sm8850_apps_smmu_unlock(void);

#define dpu_map(pa, len)  ml_io_map_unmappable((vm_offset_t)(pa), (vm_size_t)(len), VM_WIMG_IO)

/* SM8850P DPU v13.0 register map */
#define DPU_MDSS_PA       0x09800000u
#define DPU_MDSS_LEN      0x001c9000u
#define DPU_MDP           0x1000u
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
#define CTL_ACTIVE_BIT    (1u << 17)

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
#define SC_ACTLR          0x1u
#define SC_TABLE_PAGES    256u
#define SC_SLOT_BASE      0x80000000u
#define SC_SLOT_BYTES     (32u << 20)
#define SC_SLOTS          8u
#define SC_MAX_PIPES      4u
#define SC_MAX_CTLS       2u

/* SSPP v13 REC registers */
#define SC_OP_MODE        0x08u
#define SC_SRC_SIZE       0x14u
#define SC_SRC_XY         0x18u
#define SC_OUT_SIZE       0x1cu
#define SC_OUT_XY         0x20u
#define SC_SRC0_ADDR      0x4cu
#define SC_SRC1_ADDR      0x50u
#define SC_YSTRIDE0       0x5cu
#define SC_CURRENT0       0x64u
#define SC_ACTIVE         0xc8u
#define SC_PIPE_FLUSH     0xd4u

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
	uint32_t mode = 2u; /* Default ON: survey + zero-copy scanout (safe auto-fallback) */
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

static inline uint32_t
io_rd(vm_offset_t va, uint32_t off)
{
	return *(volatile uint32_t *)(va + off);
}

static bool
dpu_mapped(void)
{
	if (!dpu_va) {
		dpu_va = dpu_map(DPU_MDSS_PA, DPU_MDSS_LEN);
	}
	return dpu_va != 0;
}

static uint64_t
phys_rd64(uint64_t pa)
{
	vm_offset_t va = dpu_map(pa & ~0xfffull, 0x1000u);
	if (!va) {
		return 0;
	}
	const uint64_t v = *(volatile uint64_t *)(va + (pa & 0xff8u));
	ml_io_unmap(va & ~(vm_offset_t)PAGE_MASK, PAGE_SIZE);
	return v;
}

static uint64_t
dpu_walk(uint64_t ttbr, uint32_t tcr, uint64_t iova)
{
	const unsigned t0sz = tcr & 0x3fu, bits = 64u - t0sz;
	unsigned level = bits > 39u ? 0u : bits > 30u ? 1u : 2u;
	uint64_t table = ttbr & 0x0000fffffffff000ull;
	if (((tcr >> 14) & 3u) != 0u) {
		return ~0ull;
	}
	for (; level <= 3u; level++) {
		const unsigned shift = 12u + 9u * (3u - level);
		const uint64_t d = phys_rd64(table + 8u * ((iova >> shift) & 0x1ffu));
		if ((d & 1u) == 0u) {
			return ~0ull;
		}
		if (level < 3u && (d & 2u) == 0u) {
			return (d & 0x0000fffffffff000ull & ~((1ull << shift) - 1ull)) |
			       (iova & ((1ull << shift) - 1ull));
		}
		if (level == 3u) {
			return (d & 0x0000fffffffff000ull) | (iova & 0xfffu);
		}
		table = d & 0x0000fffffffff000ull;
	}
	return ~0ull;
}

static void
dpu_smmu_dump(uint64_t fetch, uint64_t fb)
{
	vm_offset_t smmu = dpu_map(DPU_SMMU_PA, SC_SMMU_BYTES);
	if (!smmu) {
		printf("BALDUR DPU: apps SMMU not mapped\n");
		return;
	}
	const uint32_t id0 = io_rd(smmu, 0x20u), id1 = io_rd(smmu, 0x24u), nsmr = id0 & 0xffu;
	const uint32_t s2banks = (id1 >> 16) & 0xffu, nbanks = id1 & 0xffu;
	const uint64_t page = (id1 & (1u << 31)) ? 0x10000ull : 0x1000ull;
	const uint64_t numpage = 1ull << (((id1 >> 28) & 7u) + 1u);
	printf("BALDUR DPU: SMMU id0=%08x id1=%08x nsmr=%u nbanks=%u s2banks=%u\n",
	       id0, id1, nsmr, nbanks, s2banks);
	bool any = false;
	for (unsigned i = 0; i < nsmr; i++) {
		const uint32_t smr = io_rd(smmu, 0x800u + 4u * i);
		if (!(smr & SC_SMR_VALID) || ((DPU_SID ^ smr) & ~(smr >> 16) & 0x7fffu) != 0u) {
			continue;
		}
		any = true;
		const uint32_t s2cr = io_rd(smmu, 0xc00u + 4u * i);
		const uint32_t type = (s2cr >> 16) & 3u, cb = s2cr & 0xffu;
		printf("BALDUR DPU: SMMU SMR %u %08x (id %#x mask %#x) S2CR %08x (type %u bank %u)\n",
		       i, smr, smr & 0x7fffu, (smr >> 16) & 0x7fffu, s2cr, type, cb);
		const uint64_t cb_off = numpage * page + cb * page;
		if (type != 0u || cb < s2banks || cb >= nbanks || cb_off + 0x1000u > SC_SMMU_BYTES) {
			continue;
		}
		const uint32_t cbar = io_rd(smmu, (uint32_t)(page + 4u * cb));
		const uint32_t cba2r = io_rd(smmu, (uint32_t)(page + 0x800u + 4u * cb));
		const uint32_t sctlr = io_rd(smmu, (uint32_t)cb_off);
		const uint32_t tcr = io_rd(smmu, (uint32_t)cb_off + 0x30u);
		const uint64_t ttbr0 = io_rd(smmu, (uint32_t)cb_off + 0x20u) |
		                       ((uint64_t)io_rd(smmu, (uint32_t)cb_off + 0x24u) << 32);
		printf("BALDUR DPU: SMMU bank %u: cbar %08x cba2r %08x sctlr %08x actlr %08x tcr %08x ttbr0 %#llx fsr %08x\n",
		       cb, cbar, cba2r, sctlr, io_rd(smmu, (uint32_t)cb_off + 4u), tcr,
		       (unsigned long long)ttbr0, io_rd(smmu, (uint32_t)cb_off + 0x58u));
		if ((sctlr & 1u) && fetch) {
			const uint64_t pa = dpu_walk(ttbr0, tcr, fetch);
			printf("BALDUR DPU: SMMU walk %#llx -> %#llx (fb %#llx)\n",
			       (unsigned long long)fetch, (unsigned long long)pa, (unsigned long long)fb);
		}
	}
	if (!any) {
		printf("BALDUR DPU: no SMMU SMR match for SID %#x (of %u)\n", DPU_SID, nsmr);
	}
	ml_io_unmap(smmu, SC_SMMU_BYTES);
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
	printf("BALDUR DPU: MDSS hw %08x DPU top %08x\n", dpu_rd(0u), dpu_rd(DPU_MDP));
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
	if (baldur_dpu_mode() >= 2u) {
		dpu_smmu_dump(fetch_addr, fb);
	}
}

/* ---------------- Zero-copy hardware scanout ---------------- */

struct sc_pipe {
	uint32_t rec;
	uint32_t orig_addr;
	uint32_t addr_off;
	uint32_t orig_stride;
	uint8_t sspp;
	uint8_t ctl_idx;
};

static struct {
	bool ready;
	bool on_panel;
	bool panel_confirmed;
	bool kick;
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
	bool slot_used[SC_SLOTS];
	uint64_t shows, latches, latch_us, latch_max_us, timeouts, faults, maps, map_failures;
} sc;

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

static bool
sc_map(uint64_t iova, const uint64_t *pages, uint32_t npages)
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

static void
sc_unmap(uint64_t iova, uint32_t npages)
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
	(void)ArmSmmu4KInvalidateAllOwnedContext(&sc.io, sc.bank, &sc.ctx, 1000u, &r);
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
sc_commit(void)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	for (unsigned c = 0; c < sc.nctls; c++) {
		dpu_wr(DPU_CTL(sc.ctls[c]) + CTL_FLUSH, sc.ctl_flush[c]);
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
sc_restore_panel_pipes(void)
{
	for (unsigned p = 0; p < sc.npipes; p++) {
		dpu_wr(sc.pipes[p].rec + SC_SRC0_ADDR, sc.pipes[p].orig_addr);
		dpu_wr(sc.pipes[p].rec + SC_YSTRIDE0, sc.pipes[p].orig_stride);
	}
	sc_commit();
	sc.on_panel = true;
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
				sc.pipes[sc.npipes++] = (struct sc_pipe){
					rec, ref, (uint32_t)((uint64_t)ref - fb_pa), st_reg, (uint8_t)p, (uint8_t)cidx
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
	bool bank_used[128] = { false };
	uint8_t bank_refs[128] = { 0 };
	unsigned smr_matches = 0;
	sc.smr = ~0u;
	for (unsigned i = 0; i < nsmr; i++) {
		const uint32_t smr = sc_rd(0x800u + 4u * i), s2cr = sc_rd(0xc00u + 4u * i);
		if (!(smr & SC_SMR_VALID)) {
			continue;
		}
		if (((s2cr >> 16) & 3u) == 0u && (s2cr & 0xffu) < nbanks && (s2cr & 0xffu) < 128u) {
			bank_used[s2cr & 0xffu] = true;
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
	if (was_sctlr & 1u) {
		sm8850_apps_smmu_unlock();
		printf("BALDUR DPU: scanout: bank %u already translating (sctlr %08x)\n", sc.bank, was_sctlr);
		return ENODEV;
	}

	/* Pick an unused ASID starting at 192..255 (disjoint from Wi-Fi/USB defaults),
	 * falling back to 1..191 only if exhausted. Protected by sm8850_apps_smmu_lock(). */
	uint64_t asid_used[4] = { 0, 0, 0, 0 };
	for (unsigned b = s2banks; b < nbanks && b < 128u; b++) {
		const uint64_t off = numpage * page + b * page;
		if (b == sc.bank || !bank_used[b] || off + 0x1000u > SC_SMMU_BYTES) {
			continue;
		}
		if (!(sc_rd((uint32_t)off) & 1u)) {
			continue;
		}
		const uint32_t used = sc_rd((uint32_t)off + 0x24u) >> 16;
		if (used < 256u) {
			asid_used[used / 64u] |= 1ull << (used % 64u);
		}
	}
	unsigned asid = 256u;
	for (unsigned cand = 192u; cand < 256u; cand++) {
		if (!((asid_used[cand / 64u] >> (cand % 64u)) & 1u)) {
			asid = cand;
			break;
		}
	}
	if (asid == 256u) {
		for (unsigned cand = 1u; cand < 192u; cand++) {
			if (!((asid_used[cand / 64u] >> (cand % 64u)) & 1u)) {
				asid = cand;
				break;
			}
		}
	}
	if (asid == 256u) {
		sm8850_apps_smmu_unlock();
		printf("BALDUR DPU: scanout: no free ASID\n");
		return EBUSY;
	}

	/* 4. Allocate 1 MiB contiguous page-table pool and identity-map panel framebuffer. */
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
	sc.tcfg = (ArmSmmu4KConfig){ 32u, oas, sc.tpa, (size_t)((hi - lo) / 0x1000u) };
	const ArmSmmu4KRange panel = { lo, lo, hi - lo, ArmSmmu4KRead, 0u, 2u };
	ArmSmmu4KStatus st = ArmSmmu4KBuild(&sc.tcfg, &panel, 1u, (uint64_t *)sc.tva, SC_TABLE_PAGES, &sc.tables);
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
	printf("BALDUR DPU: scanout init: %u ctl(s) ctl0=%u intf%u %u rects flush=%08x mode=%u panel=%#llx..%#llx bank=%u asid=%u\n",
	       sc.nctls, sc.ctls[0], sc.intf, sc.npipes, sc.ctl_flush[0],
	       sc.kick ? 1u : (video ? 2u : 0u), (unsigned long long)lo, (unsigned long long)hi, sc.bank, asid);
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
	sc_wr(sc.cb_off + 4u, SC_ACTLR);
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
	sc.ready = true;
	printf("BALDUR DPU: scanout READY on bank %u (%u rects, %u ctls)\n", sc.bank, sc.npipes, sc.nctls);
	return 0;
}

uint32_t
baldur_dpu_map(const uint64_t *pages, uint32_t npages)
{
	if (!sc.ready || !pages || npages == 0u || npages > SC_SLOT_BYTES / 0x1000u) {
		return 0;
	}
	for (unsigned i = 0; i < SC_SLOTS; i++) {
		if (!sc.slot_used[i]) {
			const uint32_t iova = SC_SLOT_BASE + i * SC_SLOT_BYTES;
			if (!sc_map(iova, pages, npages)) {
				sc_unmap(iova, npages);
				sc.map_failures++;
				return 0;
			}
			sc.slot_used[i] = true;
			sc.maps++;
			return iova;
		}
	}
	sc.map_failures++;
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

void
baldur_dpu_unmap(uint32_t iova, uint32_t npages)
{
	if (!sc.smmu || !sc.tva || iova < SC_SLOT_BASE || iova >= SC_SLOT_BASE + SC_SLOTS * SC_SLOT_BYTES) {
		return;
	}
	if (!sc.ready && !sc.panel_confirmed) {
		/* Never unmap or recycle a slot unless hardware is confirmed off all slots. */
		return;
	}
	sc_unmap(iova, npages);
	sc.slot_used[(iova - SC_SLOT_BASE) / SC_SLOT_BYTES] = false;
}

bool
baldur_dpu_show(uint32_t addr, uint32_t stride)
{
	if (!sc.ready || addr < SC_SLOT_BASE || stride < 4u || stride >= 0x10000u || !sc_flush_idle()) {
		return false;
	}
	uint32_t addrs[SC_MAX_PIPES];
	for (unsigned p = 0; p < sc.npipes; p++) {
		addrs[p] = sc_pipe_addr(p, addr, stride);
		if (!addrs[p]) return false;
	}
	for (unsigned p = 0; p < sc.npipes; p++) {
		dpu_wr(sc.pipes[p].rec + SC_SRC0_ADDR, addrs[p]);
		dpu_wr(sc.pipes[p].rec + SC_YSTRIDE0, (sc.pipes[p].orig_stride & ~0xffffu) | (stride & 0xffffu));
	}
	sc_last_stride = stride;
	sc_commit();
	sc.on_panel = false;
	sc.panel_confirmed = false;
	sc.shows++;
	return true;
}

bool
baldur_dpu_panel(void)
{
	if (!sc.ready || sc.on_panel) {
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
		const uint32_t want = addr ? sc_pipe_addr(p, addr, sc_last_stride) : sc.pipes[p].orig_addr;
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
	for (unsigned step = 0; step < 40u + 4u * limit_ms; step++) {
		const uint32_t fsr = sc_rd(sc.cb_off + 0x58u);
		if (fsr & SC_FSR_FAULT) {
			sc.faults++;
			printf("BALDUR DPU: FAULT fsr=%08x far=%08x%08x fsynr0=%08x shows=%llu -> fallback CPU copy\n",
			       fsr, sc_rd(sc.cb_off + 0x64u), sc_rd(sc.cb_off + 0x60u),
			       sc_rd(sc.cb_off + 0x68u), (unsigned long long)sc.shows);
			sc_wr(sc.cb_off + 0x58u, fsr);
			(void)sc_confirm_panel_latched();
			sc.ready = false;
			return false;
		}
		if (sc_pipes_at(addr)) {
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
		delay(step < 40u ? 50 : 250);
	}
	sc.timeouts++;
	if (sc.timeouts <= 4u) {
		const uint32_t want0 = addr ? sc_pipe_addr(0u, addr, sc_last_stride) : sc.pipes[0].orig_addr;
		printf("BALDUR DPU: wait timeout #%llu want=%08x cur0=%08x fl0=%08x shows=%llu\n",
		       (unsigned long long)sc.timeouts, want0, dpu_rd(sc.pipes[0].rec + SC_CURRENT0),
		       dpu_rd(DPU_CTL(sc.ctls[0]) + CTL_FLUSH), (unsigned long long)sc.shows);
	}
	if (addr != 0u && sc.shows <= 2u) {
		printf("BALDUR DPU: first flip did not latch -> scanout off\n");
		(void)sc_confirm_panel_latched();
		sc.ready = false;
	}
	return false;
}

bool
baldur_dpu_ready(void)
{
	return sc.ready;
}

bool
baldur_dpu_on_panel(void)
{
	return !sc.ready || sc.on_panel;
}

bool
baldur_dpu_confirm_panel(void)
{
	if (!sc.smmu || !sc.npipes) return true;
	return sc.panel_confirmed || sc_pipes_at(0u);
}

bool
baldur_dpu_is_active_iova(uint32_t addr)
{
	if (!sc.ready || addr < SC_SLOT_BASE || addr >= SC_SLOT_BASE + SC_SLOTS * SC_SLOT_BYTES) {
		return false;
	}
	const unsigned idx = (addr - SC_SLOT_BASE) / SC_SLOT_BYTES;
	return idx < SC_SLOTS && sc.slot_used[idx];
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
