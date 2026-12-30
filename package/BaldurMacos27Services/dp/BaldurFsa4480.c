/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BALDUR (Lenovo TB323FU, SM8850P / Kaanapali) FSA4480 USB-C SBU/AUX switch
 * over native QUPv3 GENI I2C5 (0x00a94000).
 *
 * Verified against TB323FU stock CanoeP v2 DTB (@0xce1281), mainline kaanapali,
 * and SM8850 Qualcomm GPI ABI (msm_gpi.h / i2c-msm-geni.c):
 *   - Controller: i2c5 = QUPv3 wrapper 1 SE5 @ 0x00a94000 (0x4000 bytes, qcom,shared)
 *   - GPI DMA:    qcom,gpi-dma@0x00a00000 (ee-offset 0x10000, gpii-mask 0x1f,
 *                 APPS SMMU SID 0xb6, dynamic idle GPII in 0..4, SE 5, proto 3 I2C)
 *   - GCC vote:   0x00152008 bits 18..21 (wrapper 1 shared with SE4 audio) | BIT(27) (SE5)
 *   - GCC branch: 0x00118508 (gcc_qupv3_wrap1_s5_clk), wrapper branches 0x00123140..0x0012315c
 *   - GCC RCG:    0x00118518 (gcc_qupv3_wrap1_s5_clk_src cmd_rcgr)
 *   - TLMM pins:  GPIO 52 (SDA) and GPIO 53 (SCL), function 1 (qup1_se5), pull-up, 2 mA
 *   - Chip:       fsa4480_i2c@43 ONLY (UCSI connector port 0 / DP Alt-Mode main port;
 *                 never touches fsa4480_sub_i2c@42 on port 1 or touchscreen GPIO 66).
 *
 * Transport selection:
 *   - If SE5 reports GENI_IF_DISABLE_RO=0: native GENI I2C FIFO path.
 *   - If SE5 reports GENI_IF_DISABLE_RO=1 (GSI-only on TB323FU):
 *       * baldur-fsa-bb=2 (default auto): try native QUP1 shared-SE5 GPI DMA I2C
 *         (LOCK 0x30 / CONFIG0 / GO / DMA_IMMEDIATE 0x11 / UNLOCK 0x31) first; on
 *         early refusal before SE5/GPI HW mutation (e.g., foreign SMMU CB on SID 0xb6),
 *         fall back to TLMM GPIO 52/53 open-drain bit-bang.
 *       * baldur-fsa-bb=1: force TLMM GPIO 52/53 open-drain bit-bang directly.
 *       * baldur-fsa-bb=0: native GPI DMA only (fail closed, no bit-bang fallback).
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
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include "BaldurFsa4480.h"
#include "GeniI2c.h"
#include "WujiAudio.h"
#include "Sm8850Platform/Sm8850GeniUart.h"

extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);
extern void ml_io_unmap(vm_offset_t, vm_size_t);
extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);

_Static_assert(GENI_SE_IRQ_EN == 0xe1cu, "GENI_SE_IRQ_EN must be 0xe1c, not GENI_M_CMD0 (0x600)");

#define FSA_MAP(pa, len)  ml_io_map_unmappable((vm_offset_t)(pa), (vm_size_t)(len), VM_WIMG_IO)

/* QUPv3 wrapper 1 SE5 (i2c5) clocks & MMIO */
#define FSA_GCC_VOTE_PA   0x00152000u
#define FSA_GCC_VOTE_OFF  0x008u
#define FSA_WRAP_BITS     (0xfu << 18)
#define FSA_SE5_VOTE_BIT  (1u << 27)
#define FSA_VOTE_BITS     (FSA_WRAP_BITS | FSA_SE5_VOTE_BIT)
#define FSA_GCC_BR_PA     0x00123000u
#define FSA_GCC_SE_PA     0x00118000u
#define FSA_SE5_CBCR      0x508u
#define FSA_SE5_RCG       0x518u
#define FSA_RCG_CFG       0x4u
#define FSA_RCG_DFSR      0x14u
#define FSA_RCG_PERF(l)   (0x1cu + 4u * (l))
#define FSA_SE_PA         0x00a94000u
#define FSA_SE_LEN        0x4000u
#define FSA_SDA_GPIO      52u
#define FSA_SCL_GPIO      53u

/* GENI I2C 400 kHz from 19.2 MHz TCXO (matching Linux geni_i2c_clk_map_19p2mhz) */
#define FSA_CLK_CFG       ((2u << 4) | 1u)
#define FSA_SCL_COUNTERS  ((5u << 20) | (11u << 10) | 22u)
#define FSA_FORCE_DEFAULT 0x20u
#define FSA_OUTPUT_CTRL   0x24u
#define FSA_CGC_CTRL      0x28u
#define FSA_GENI_STATUS   0x40u
#define FSA_CLK_SEL       0x7cu
#define FSA_S_IRQ_EN      0x644u
#define FSA_S_IRQ_CLEAR   0x648u
#define FSA_DMA_TX_CLR    0xc44u
#define FSA_DMA_RX_CLR    0xd44u
#define FSA_GSI_EVENT_EN  0xe18u
#define FSA_DMA_GEN_CFG   0xe30u

/* GENI M_IRQ error bits in QUP_NOTIF_EV_TYPE (0x31) dword[0]:
 * GP1 (NACK) = bit10, GP3 (ARB_LOST) = bit12, GP4 (BUS_ERR) = bit13,
 * plus CMD_OVERRUN (1), ILLEGAL_CMD (2), CMD_FAILURE (3), DMA errors. */
#define FSA_QUP_I2C_ERR_MASK (0x00003400u | 0x0000000eu)

/* QUP1 GPI DMA (Canoe DTB qcom,gpi-dma@a00000: ee-offset 0x10000, gpii-mask 0x1f, SID 0xb6) */
#define FSA_GPI_MASK      0x1fu
#define FSA_GPI_COUNT     5u
#define FSA_GPI_PA(n)     (0x00a00000u - 0x10000u + 0x20000u + 0x4000u * (uint32_t)(n))
#define FSA_GPI_LEN       0x4000u
#define FSA_SMMU_PA       0x15000000u
#define FSA_SMMU_LEN      0x1000u
#define FSA_GPI_SMMU_SID  0xb6u
#define FSA_GPI_DMA_BYTES 0x3000u
#define FSA_GPI_EV_OFF    0x0000u
#define FSA_GPI_TX_OFF    0x1000u
#define FSA_GPI_RX_OFF    0x1400u
#define FSA_GPI_TXB_OFF   0x2000u
#define FSA_GPI_RXB_OFF   0x2800u
#define FSA_GPI_BUF_MAX   0x400u
#define FSA_GPI_RING_LEN  64u
#define FSA_GPI_EV_LEN    256u
#define FSA_GPI_CH0       0x0000u
#define FSA_GPI_CH1       0x0080u
#define FSA_GPI_EV        0x1000u
#define FSA_GPI_CH_DB0    0x2000u
#define FSA_GPI_CH_DB1    0x2008u
#define FSA_GPI_EV_DB     0x2100u
#define FSA_GPI_GPII_OFF  0x3000u
/* GPII_n_CH_k_SCRATCH_0: pair[20:16] | proto[7:4] (3=I2C) | seid[2:0] (5=SE5) */
#define FSA_GPI_SCRATCH_TX ((1u << 16) | (3u << 4) | 5u)
#define FSA_GPI_SCRATCH_RX ((0u << 16) | (3u << 4) | 5u)
/* I2C CONFIG0 WD0: t_low=11 | t_high=5<<8 | t_cycle=22<<16 | tx_pack<<24 | rx_pack<<25 */
#define FSA_GPI_I2C_C0_D0  (11u | (5u << 8) | (22u << 16) | (1u << 24) | (1u << 25))
/* SM8850 GSI TRE dword[3] flags (msm_gpi.h): type[23:16] | link_rx[11] | bei[10] | ieot[9] | ieob[8] | chain[0] */
#define FSA_TRE_LOCK_CHAIN     0x00300001u
#define FSA_TRE_UNLOCK_IEOB    0x00310100u
#define FSA_TRE_CONFIG0_CHAIN  0x00220001u
#define FSA_TRE_GO_CHAIN       0x00200001u
#define FSA_TRE_GO_READ_LINK   0x00200801u
#define FSA_TRE_DMA_IEOT       0x00100200u
#define FSA_TRE_DMA_BEI_CHAIN  0x00100401u
#define FSA_TRE_IMM_IEOT       0x00110200u
#define FSA_TRE_IMM_BEI_CHAIN  0x00110401u

/* Opt-in TLMM GPIO 52/53 fallback (baldur-fsa-bb=1, default 0) */
#define FSA_TLMM_PA       0x0f100000u
#define FSA_TLMM_LEN      0x00036000u
#define FSA_PIN_OFF(p)    ((uint32_t)(p) * 0x1000u)
#define FSA_CTL_OFF       0x0u
#define FSA_IO_OFF        0x4u
#define FSA_CTL_PULL_UP   3u
#define FSA_CTL_OE        (1u << 9)
#define FSA_CTL_EGPIO_PR  (1u << 11)
#define FSA_CTL_EGPIO_EN  (1u << 12)

/* FSA4480 main DP-port address & register map (Linux drivers/usb/typec/mux/fsa4480.c) */
#define FSA_MAIN_ADDR     0x43u
#define FSA_REG_DEV_ID    0x00u
#define FSA_REG_SW_EN     0x04u
#define FSA_REG_SW_SEL    0x05u
#define FSA_EN_DEV        0x80u
#define FSA_EN_SBU        0x60u
#define FSA_EN_USB        0x18u
#define FSA_SEL_SBU_REV   0x60u
#define FSA_SEL_USB       0x18u

enum fsa_transport {
	FSA_XPORT_FIFO = 0,
	FSA_XPORT_GPI  = 1,
	FSA_XPORT_BB   = 2,
};

static struct {
	IOLock *lock;
	GeniI2c bus;
	vm_offset_t vote;
	vm_offset_t gcc18;
	vm_offset_t se;
	vm_offset_t gpi;
	vm_offset_t tlmm;
	vm_offset_t gpi_dma_va;
	uint64_t gpi_dma_pa;
	uint32_t gpi_id;
	bool gpi_owned;
	bool gpi_dma_failed;
	uint32_t gpi_wp[2];
	uint32_t gpi_ev_rp;
	uint32_t gpi_dfs_level;
	bool gpi_dead;
	enum fsa_transport xport;
	bool open;
	uint8_t addr;
	uint8_t dev_id;
	uint8_t cur_en;
	uint8_t cur_sel;
} g_fsa;

static inline uint32_t
fsa_rd(vm_offset_t b, uint32_t o)
{
	uint32_t v = *(volatile uint32_t *)(b + o);
	__asm__ volatile ("dsb ld" ::: "memory");
	return v;
}

static inline void
fsa_wr(vm_offset_t b, uint32_t o, uint32_t v)
{
	__asm__ volatile ("dsb st" ::: "memory");
	*(volatile uint32_t *)(b + o) = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static inline void
fsa_dcache_clean(vm_offset_t va, size_t len)
{
	uintptr_t p = (uintptr_t)va & ~(uintptr_t)63u;
	const uintptr_t end = (uintptr_t)va + len;
	for (; p < end; p += 64u) {
		__asm__ volatile ("dc cvac, %0" :: "r"(p) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static inline void
fsa_dcache_flush(vm_offset_t va, size_t len)
{
	uintptr_t p = (uintptr_t)va & ~(uintptr_t)63u;
	const uintptr_t end = (uintptr_t)va + len;
	for (; p < end; p += 64u) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint32_t
fsa_geni_rd(void *ctx, uint32_t reg)
{
	return fsa_rd((vm_offset_t)ctx, reg);
}

static void
fsa_geni_wr(void *ctx, uint32_t reg, uint32_t val)
{
	fsa_wr((vm_offset_t)ctx, reg, val);
}

static int
fsa_ensure_lock(void)
{
	if (!__atomic_load_n(&g_fsa.lock, __ATOMIC_ACQUIRE)) {
		IOLock *l = IOLockAlloc();
		IOLock *expected = NULL;
		if (l && !__atomic_compare_exchange_n(&g_fsa.lock, &expected, l, false,
		                                      __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
			IOLockFree(l);
		}
	}
	return g_fsa.lock ? 0 : ENOMEM;
}

static bool
fsa_branch_on(vm_offset_t page, uint32_t off)
{
	for (unsigned t = 0; t < 10000u && (fsa_rd(page, off) & 0x80000000u); t++) {
		delay(1);
	}
	return (fsa_rd(page, off) & 0x80000000u) == 0u;
}

static bool
fsa_branches_on(void)
{
	static const uint32_t br[4] = { 0x15cu, 0x148u, 0x140u, 0x144u };
	vm_offset_t b = FSA_MAP(FSA_GCC_BR_PA, 0x1000u);
	if (!b) return false;
	bool on = true;
	for (unsigned i = 0; i < 4u && on; i++) {
		on = fsa_branch_on(b, br[i]);
	}
	ml_io_unmap(b, 0x1000u);
	if (!on) return false;
	if (!g_fsa.gcc18 && !(g_fsa.gcc18 = FSA_MAP(FSA_GCC_SE_PA, 0x1000u))) {
		return false;
	}
	return fsa_branch_on(g_fsa.gcc18, FSA_SE5_CBCR);
}

static bool
fsa_rcg_is_xo(uint32_t cfg)
{
	return (cfg & 0x3700u) == 0u && (cfg & 0x1fu) <= 1u;
}

static int
fsa_se5_xo_level(uint32_t *cfg, uint32_t *dfsr)
{
	const vm_offset_t g = g_fsa.gcc18;
	*cfg = fsa_rd(g, FSA_SE5_RCG + FSA_RCG_CFG);
	*dfsr = fsa_rd(g, FSA_SE5_RCG + FSA_RCG_DFSR);
	if (!(*dfsr & 1u)) {
		return fsa_rcg_is_xo(*cfg) ? 0 : -1;
	}
	for (int l = 0; l < 8; l++) {
		if (fsa_rcg_is_xo(fsa_rd(g, FSA_SE5_RCG + FSA_RCG_PERF((unsigned)l)))) {
			return l;
		}
	}
	return -1;
}

static bool
fsa_se5_rcg_to_xo(void)
{
	const vm_offset_t g = g_fsa.gcc18;
	const uint32_t r = FSA_SE5_RCG;
	fsa_wr(g, r + FSA_RCG_CFG, (fsa_rd(g, r + FSA_RCG_CFG) & ~(0x371fu | (1u << 20))) | 1u);
	fsa_wr(g, r, fsa_rd(g, r) | 1u);
	for (unsigned t = 0; t < 5000u && (fsa_rd(g, r) & 1u); t++) {
		delay(1);
	}
	const uint32_t cmd = fsa_rd(g, r), cfg = fsa_rd(g, r + FSA_RCG_CFG);
	return !(cmd & 1u) && fsa_rcg_is_xo(cfg);
}

static void
fsa_se5_io_init(vm_offset_t se)
{
	fsa_wr(se, FSA_CGC_CTRL, fsa_rd(se, FSA_CGC_CTRL) | 0x7fu);
	fsa_wr(se, FSA_DMA_GEN_CFG, fsa_rd(se, FSA_DMA_GEN_CFG) | 0xfu);
	fsa_wr(se, FSA_OUTPUT_CTRL, 0x7fu);
	fsa_wr(se, FSA_FORCE_DEFAULT, 1u);
}

static void
fsa_release_se5_vote(void)
{
	/* Never clear shared wrapper 1 bus bits (18..21) that WujiAudioI2c (SE4) may hold;
	 * only release SE5's dedicated vote bit (27). */
	if (g_fsa.vote) {
		(void)sm8850_gcc_update32((volatile uint32_t *)(g_fsa.vote + FSA_GCC_VOTE_OFF),
		                          FSA_SE5_VOTE_BIT, 0u);
	}
}

/* ---- Native QUP1 SE5 shared-bus GPI DMA I2C (gpi-dma@0x00a00000, SID 0xb6) ---- */

static inline uint32_t
fsa_gpi_state(vm_offset_t gpi, uint32_t ctx_off)
{
	return (fsa_rd(gpi, ctx_off) >> 20) & 0xfu;
}

static bool
fsa_gpi_cmd(uint32_t reg_off, uint32_t cmd_val, uint32_t ctx_off, uint32_t want_state)
{
	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + reg_off, cmd_val);
	uint64_t ticks = 0;
	nanoseconds_to_absolutetime(50000000ULL, &ticks); /* 50 ms */
	const uint64_t deadline = mach_absolute_time() + ticks;
	for (;;) {
		const uint32_t st = fsa_gpi_state(g_fsa.gpi, ctx_off);
		if (st == want_state) {
			fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0xa0u, fsa_rd(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x90u));
			fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0xa4u, fsa_rd(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x94u));
			return true;
		}
		if (st == 0xfu || mach_absolute_time() >= deadline) {
			break;
		}
		delay(5);
	}
	printf("BALDUR FSA4480: GPII %u cmd %#x -> state %u (want %u) errlog=%#x\n",
	       g_fsa.gpi_id, cmd_val, fsa_gpi_state(g_fsa.gpi, ctx_off), want_state,
	       fsa_rd(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x200u));
	return false;
}

static bool
fsa_gpi_teardown_owned(void)
{
	if (!g_fsa.gpi || !g_fsa.gpi_owned) {
		return false;
	}
	bool ok = true;
	for (unsigned k = 0; k < 2u; k++) {
		const uint32_t ch = k ? FSA_GPI_CH1 : FSA_GPI_CH0;
		const uint32_t st = fsa_gpi_state(g_fsa.gpi, ch);
		if (st == 2u && !fsa_gpi_cmd(0x08u, (2u << 24) | k, ch, 3u)) {
			ok = false;
		}
		if (fsa_gpi_state(g_fsa.gpi, ch) != 0u) {
			if (!fsa_gpi_cmd(0x08u, (9u << 24) | k, ch, 1u)) {
				ok = false;
			}
			if (!fsa_gpi_cmd(0x08u, (10u << 24) | k, ch, 0u)) {
				ok = false;
			}
		}
	}
	if (fsa_gpi_state(g_fsa.gpi, FSA_GPI_EV) != 0u) {
		if (!fsa_gpi_cmd(0x10u, 9u << 24, FSA_GPI_EV, 1u)) {
			ok = false;
		}
		if (!fsa_gpi_cmd(0x10u, 10u << 24, FSA_GPI_EV, 0u)) {
			ok = false;
		}
	}
	return ok;
}

static bool
fsa_gpi_acquire_idle(void)
{
	if (g_fsa.gpi && g_fsa.gpi_owned) {
		return true;
	}
	/* Scan qcom,gpii-mask (0x1f -> GPII 0..4) for a completely idle instance;
	 * never reset an unknown active GPII belonging to another subsystem. */
	for (uint32_t n = 0; n < FSA_GPI_COUNT; n++) {
		if (!(FSA_GPI_MASK & (1u << n))) {
			continue;
		}
		vm_offset_t cand = FSA_MAP(FSA_GPI_PA(n), FSA_GPI_LEN);
		if (!cand) {
			continue;
		}
		const uint32_t s0 = fsa_gpi_state(cand, FSA_GPI_CH0);
		const uint32_t s1 = fsa_gpi_state(cand, FSA_GPI_CH1);
		const uint32_t se = fsa_gpi_state(cand, FSA_GPI_EV);
		if (s0 == 0u && s1 == 0u && se == 0u) {
			g_fsa.gpi = cand;
			g_fsa.gpi_id = n;
			g_fsa.gpi_owned = true;
			return true;
		}
		ml_io_unmap(cand, FSA_GPI_LEN);
	}
	printf("BALDUR FSA4480: no idle QUP1 GPII available in mask %#x\n", FSA_GPI_MASK);
	return false;
}

static bool
fsa_gpi_smmu_setup(void)
{
	if (!sm8850_apps_smmu_lock()) {
		printf("BALDUR FSA4480: apps SMMU lock unavailable\n");
		return false;
	}
	vm_offset_t smmu = FSA_MAP(FSA_SMMU_PA, FSA_SMMU_LEN);
	if (!smmu) {
		sm8850_apps_smmu_unlock();
		return false;
	}
	const uint32_t cr0 = fsa_rd(smmu, 0x00u);
	const uint32_t id0 = fsa_rd(smmu, 0x20u);
	const uint32_t nsmr = id0 & 0xffu;
	const bool exids = ((cr0 >> 3) & 1u) != 0u;
	const uint32_t sid_mask = exids ? 0xffffu : 0x7fffu;

	uint32_t ufs_s2cr = 0u;
	bool found_ufs = false;
	uint32_t free_idx = 0xffffffffu;
	bool matched_gpi = false;
	uint32_t matched_s2cr = 0u;

	for (uint32_t i = 0; i < nsmr; i++) {
		const uint32_t smr = fsa_rd(smmu, 0x800u + 4u * i);
		const uint32_t s2cr = fsa_rd(smmu, 0xc00u + 4u * i);
		const bool valid = exids ? (((s2cr >> 10) & 1u) != 0u) : ((smr & 0x80000000u) != 0u);
		if (!valid) {
			if (free_idx == 0xffffffffu) free_idx = i;
			continue;
		}
		const uint32_t mask = (smr >> 16) & sid_mask;
		if (!found_ufs && (((0x60u ^ smr) & ~mask & sid_mask) == 0u)) {
			ufs_s2cr = s2cr;
			found_ufs = true;
		}
		if (((FSA_GPI_SMMU_SID ^ smr) & ~mask & sid_mask) == 0u) {
			matched_gpi = true;
			matched_s2cr = s2cr;
		}
	}

	bool ok = true;
	if (!found_ufs || ((ufs_s2cr >> 16) & 3u) != 0u) {
		printf("BALDUR FSA4480: apps SMMU UFS reference bank unavailable (found=%u s2cr=%#x)\n",
		       found_ufs ? 1u : 0u, ufs_s2cr);
		ok = false;
	} else if (matched_gpi) {
		/* Verify existing SID 0xb6 mapping uses the same bypass/identity S2CR domain. */
		if (((matched_s2cr >> 16) & 3u) != 0u || ((matched_s2cr & 0xffu) != (ufs_s2cr & 0xffu))) {
			printf("BALDUR FSA4480: apps SMMU SID %#x has incompatible S2CR %#x (want cb %u)\n",
			       FSA_GPI_SMMU_SID, matched_s2cr, ufs_s2cr & 0xffu);
			ok = false;
		} else {
			printf("BALDUR FSA4480: apps SMMU SID %#x verified (S2CR %#x)\n",
			       FSA_GPI_SMMU_SID, matched_s2cr);
		}
	} else if (free_idx == 0xffffffffu) {
		printf("BALDUR FSA4480: apps SMMU SMR table full\n");
		ok = false;
	} else {
		if (exids) {
			fsa_wr(smmu, 0x800u + 4u * free_idx, FSA_GPI_SMMU_SID);
			fsa_wr(smmu, 0xc00u + 4u * free_idx, ufs_s2cr | (1u << 10));
		} else {
			fsa_wr(smmu, 0xc00u + 4u * free_idx, ufs_s2cr);
			fsa_wr(smmu, 0x800u + 4u * free_idx, 0x80000000u | FSA_GPI_SMMU_SID);
		}
		printf("BALDUR FSA4480: apps SMMU SMR %u = sid %#x -> S2CR %#x\n",
		       free_idx, FSA_GPI_SMMU_SID, fsa_rd(smmu, 0xc00u + 4u * free_idx));
	}
	ml_io_unmap(smmu, FSA_SMMU_LEN);
	sm8850_apps_smmu_unlock();
	return ok;
}

static bool
fsa_gpi_init_rings(void)
{
	if (!g_fsa.gpi || !g_fsa.gpi_owned || !g_fsa.gpi_dma_va || !g_fsa.gpi_dma_pa) {
		return false;
	}
	if (!fsa_gpi_teardown_owned()) {
		printf("BALDUR FSA4480: GPII %u teardown incomplete; isolating\n", g_fsa.gpi_id);
		return false;
	}

	bzero((void *)g_fsa.gpi_dma_va, FSA_GPI_DMA_BYTES);
	fsa_dcache_flush(g_fsa.gpi_dma_va, FSA_GPI_DMA_BYTES);

	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x88u, 0x4fu);
	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0xb8u, 1u);
	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x98u, 3u);
	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x9cu, 1u);
	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x108u, 1u);
	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x120u, 0xfu);
	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x188u, 0u);
	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x18cu, 0u);
	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x400u, 0u);
	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x404u, 0u);
	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x180u, 1u);
	fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x200u, 0u);

	if (!fsa_gpi_cmd(0x10u, 0u, FSA_GPI_EV, 1u)) {
		return false;
	}
	const uint64_t ev_pa = g_fsa.gpi_dma_pa + FSA_GPI_EV_OFF;
	const uint64_t ev_db_pa = ev_pa + FSA_GPI_EV_LEN * 16u - 16u;
	fsa_wr(g_fsa.gpi, FSA_GPI_EV + 0x00u, 0x10010002u);
	fsa_wr(g_fsa.gpi, FSA_GPI_EV + 0x04u, FSA_GPI_EV_LEN * 16u);
	fsa_wr(g_fsa.gpi, FSA_GPI_EV + 0x08u, (uint32_t)ev_pa);
	fsa_wr(g_fsa.gpi, FSA_GPI_EV + 0x0cu, (uint32_t)(ev_pa >> 32));
	fsa_wr(g_fsa.gpi, FSA_GPI_EV_DB + 4u, (uint32_t)(ev_db_pa >> 32));
	for (uint32_t o = 0x20u; o <= 0x34u; o += 4u) {
		fsa_wr(g_fsa.gpi, FSA_GPI_EV + o, 0u);
	}
	g_fsa.gpi_ev_rp = 0u;
	fsa_wr(g_fsa.gpi, FSA_GPI_EV_DB, (uint32_t)ev_db_pa);

	for (unsigned k = 0; k < 2u; k++) {
		const uint32_t ch = k ? FSA_GPI_CH1 : FSA_GPI_CH0;
		const uint32_t ch_db = k ? FSA_GPI_CH_DB1 : FSA_GPI_CH_DB0;
		const uint64_t ring_pa = g_fsa.gpi_dma_pa + (k ? FSA_GPI_RX_OFF : FSA_GPI_TX_OFF);
		if (!fsa_gpi_cmd(0x08u, k, ch, 1u)) {
			(void)fsa_gpi_teardown_owned();
			return false;
		}
		fsa_wr(g_fsa.gpi, ch + 0x00u, k ? 0x10000002u : 0x1000000au);
		fsa_wr(g_fsa.gpi, ch + 0x04u, FSA_GPI_RING_LEN * 16u);
		fsa_wr(g_fsa.gpi, ch + 0x08u, (uint32_t)ring_pa);
		fsa_wr(g_fsa.gpi, ch + 0x0cu, (uint32_t)(ring_pa >> 32));
		fsa_wr(g_fsa.gpi, ch_db + 4u, (uint32_t)(ring_pa >> 32));
		fsa_wr(g_fsa.gpi, ch + 0x60u, k ? FSA_GPI_SCRATCH_RX : FSA_GPI_SCRATCH_TX);
		fsa_wr(g_fsa.gpi, ch + 0x64u, 0u);
		fsa_wr(g_fsa.gpi, ch + 0x68u, 0u);
		fsa_wr(g_fsa.gpi, ch + 0x6cu, 0u);
		fsa_wr(g_fsa.gpi, ch + 0x5cu, 1u);
		g_fsa.gpi_wp[k] = 0u;
	}
	for (unsigned k = 0; k < 2u; k++) {
		const uint32_t ch = k ? FSA_GPI_CH1 : FSA_GPI_CH0;
		if (!fsa_gpi_cmd(0x08u, (1u << 24) | k, ch, 2u)) {
			(void)fsa_gpi_teardown_owned();
			return false;
		}
	}
	return true;
}

static bool
fsa_gpi_alloc_dma(void)
{
	if (g_fsa.gpi_dma_va && g_fsa.gpi_dma_pa) {
		return true;
	}
	if (g_fsa.gpi_dma_failed) {
		return false;
	}
	vm_offset_t va = 0;
	const ppnum_t max_pnum = (ppnum_t)((1ull << 36) >> PAGE_SHIFT);
	if (kmem_alloc_contig(kernel_map, &va, FSA_GPI_DMA_BYTES, PAGE_MASK, max_pnum, 0,
	                      KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		g_fsa.gpi_dma_failed = true;
		printf("BALDUR FSA4480: GPI DMA contig alloc failed\n");
		return false;
	}
	const uint64_t first_pa = ptoa_64(pmap_find_phys(kernel_pmap, (addr64_t)va));
	const uint64_t last_pa = ptoa_64(pmap_find_phys(kernel_pmap,
	    (addr64_t)(va + FSA_GPI_DMA_BYTES - 4096u)));
	const uint64_t end_pa = first_pa + FSA_GPI_DMA_BYTES - 1ull;
	/* Require 4K alignment, physical contiguity, <=36-bit PA, and no 4 GiB upper-word wrap. */
	if (!first_pa || (first_pa & 4095ull) || last_pa != first_pa + FSA_GPI_DMA_BYTES - 4096u ||
	    (first_pa + FSA_GPI_DMA_BYTES) > (1ull << 36) || (end_pa >> 32) != (first_pa >> 32)) {
		g_fsa.gpi_dma_failed = true;
		printf("BALDUR FSA4480: GPI DMA bad PA range %#llx..%#llx\n",
		       (unsigned long long)first_pa, (unsigned long long)last_pa);
		return false;
	}
	/* Publish VA and PA together only after full validation. */
	g_fsa.gpi_dma_va = va;
	g_fsa.gpi_dma_pa = first_pa;
	return true;
}

static void
fsa_gpi_release_early(void)
{
	if (g_fsa.gpi) {
		ml_io_unmap(g_fsa.gpi, FSA_GPI_LEN);
		g_fsa.gpi = 0;
	}
	g_fsa.gpi_id = 0u;
	g_fsa.gpi_owned = false;
}

static bool
fsa_gpi_setup(int xo_level, bool *out_hw_touched)
{
	if (out_hw_touched) {
		*out_hw_touched = false;
	}
	if (g_fsa.gpi_dead) {
		return false;
	}
	if (xo_level < 0) {
		printf("BALDUR FSA4480: SE5 XO clock level unavailable (lvl=%d)\n", xo_level);
		return false;
	}
	if (!fsa_gpi_acquire_idle()) {
		return false;
	}
	if (!fsa_gpi_smmu_setup()) {
		fsa_gpi_release_early();
		return false;
	}
	if (!fsa_gpi_alloc_dma()) {
		fsa_gpi_release_early();
		return false;
	}

	/* From here on SE5/GPII hardware registers are mutated; any failure must
	 * isolate the instance rather than silently falling back to GPIO bit-bang. */
	if (out_hw_touched) {
		*out_hw_touched = true;
	}
	/* Configure SE5 for GENI_GPI_DMA mode (matches Linux geni_se_select_gpi_mode). */
	const vm_offset_t se = g_fsa.se;
	fsa_wr(se, FSA_GSI_EVENT_EN, 0u);
	fsa_wr(se, GENI_M_IRQ_CLEAR, 0xffffffffu);
	fsa_wr(se, FSA_S_IRQ_CLEAR, 0xffffffffu);
	fsa_wr(se, FSA_DMA_TX_CLR, 0xffffffffu);
	fsa_wr(se, FSA_DMA_RX_CLR, 0xffffffffu);
	fsa_se5_io_init(se);
	fsa_wr(se, GENI_SE_IRQ_EN, 0u);
	fsa_wr(se, GENI_M_IRQ_EN, fsa_rd(se, GENI_M_IRQ_EN) & ~((1u << 0) | (1u << 26) | (1u << 27) | (1u << 30)));
	fsa_wr(se, FSA_S_IRQ_EN, fsa_rd(se, FSA_S_IRQ_EN) & ~1u);
	fsa_wr(se, GENI_DMA_MODE, 1u);
	fsa_wr(se, FSA_GSI_EVENT_EN, fsa_rd(se, FSA_GSI_EVENT_EN) | 0xfu);

	g_fsa.gpi_dfs_level = (uint32_t)xo_level & 7u;
	g_fsa.gpi_dead = false;
	if (!fsa_gpi_init_rings()) {
		g_fsa.gpi_dead = true;
		printf("BALDUR FSA4480: GPII %u ring init failed after SE5 config; isolating\n",
		       g_fsa.gpi_id);
		return false;
	}
	printf("BALDUR FSA4480: native QUP1 SE5 shared GPI DMA active (GPII=%u dma=%#llx dfs=%u)\n",
	       g_fsa.gpi_id, (unsigned long long)g_fsa.gpi_dma_pa, g_fsa.gpi_dfs_level);
	return true;
}

static void
fsa_gpi_push_tre(unsigned k, uint32_t d0, uint32_t d1, uint32_t d2, uint32_t d3)
{
	const uint32_t ring_off = k ? FSA_GPI_RX_OFF : FSA_GPI_TX_OFF;
	const uint32_t off = ring_off + 16u * g_fsa.gpi_wp[k];
	volatile uint32_t *t = (volatile uint32_t *)(g_fsa.gpi_dma_va + off);
	t[0] = d0;
	t[1] = d1;
	t[2] = d2;
	t[3] = d3;
	fsa_dcache_clean(g_fsa.gpi_dma_va + off, 16u);
	g_fsa.gpi_wp[k] = (g_fsa.gpi_wp[k] + 1u) % FSA_GPI_RING_LEN;
}

static void
fsa_gpi_ring_db(unsigned k)
{
	const uint32_t ring_off = k ? FSA_GPI_RX_OFF : FSA_GPI_TX_OFF;
	const uint32_t ch_db = k ? FSA_GPI_CH_DB1 : FSA_GPI_CH_DB0;
	const uint64_t wp_pa = g_fsa.gpi_dma_pa + ring_off + 16u * g_fsa.gpi_wp[k];
	fsa_wr(g_fsa.gpi, ch_db, (uint32_t)wp_pa);
}

/* want_ch0_code: 0=none, 2=EOT, 4=EOB; want_ch1_eot: true if waiting RX DMA EOT. */
static int
fsa_gpi_wait(uint32_t want_ch0_code, bool want_ch1_eot, uint32_t timeout_ms)
{
	bool got_ch0 = (want_ch0_code == 0u);
	bool got_ch1 = !want_ch1_eot;
	uint32_t qup_err = 0u;
	const uint32_t ev_base_lo = (uint32_t)(g_fsa.gpi_dma_pa + FSA_GPI_EV_OFF);
	const uint32_t ev_ring_bytes = 16u * FSA_GPI_EV_LEN;
	uint64_t ticks = 0;
	nanoseconds_to_absolutetime((uint64_t)timeout_ms * 1000000ULL, &ticks);
	const uint64_t deadline = mach_absolute_time() + ticks;

	for (;;) {
		const uint32_t hw = fsa_rd(g_fsa.gpi, FSA_GPI_EV + 0x10u);
		const uint32_t rel = hw - ev_base_lo;
		if (rel >= ev_ring_bytes || (rel & 15u) != 0u) {
			printf("BALDUR FSA4480: GPI bad ev rp hw=%#x base=%#x\n", hw, ev_base_lo);
			return EIO;
		}
		bool bad = false;
		unsigned drained = 0u;
		while (rel != 16u * g_fsa.gpi_ev_rp && drained < FSA_GPI_EV_LEN) {
			drained++;
			const uint32_t off = FSA_GPI_EV_OFF + 16u * g_fsa.gpi_ev_rp;
			fsa_dcache_flush(g_fsa.gpi_dma_va + off, 16u);
			volatile uint32_t *e = (volatile uint32_t *)(g_fsa.gpi_dma_va + off);
			const uint32_t d0 = e[0], d2 = e[2], d3 = e[3];
			g_fsa.gpi_ev_rp = (g_fsa.gpi_ev_rp + 1u) % FSA_GPI_EV_LEN;
			const uint32_t code = d2 >> 24;
			const uint32_t status = d3 & 0xffffu;
			const uint32_t type = (d3 >> 16) & 0xffu;
			const uint32_t ch = d3 >> 24;
			if (type == 0x31u) {
				/* QUP_NOTIF_EV_TYPE: d0 holds GENI M_IRQ_STATUS (GP1 NACK / GP3 ARB / GP4 BUS_ERR). */
				if (d0 & FSA_QUP_I2C_ERR_MASK) {
					qup_err = d0;
					bad = true;
				}
			} else if (code == 16u || type == 0xffu || ch >= 2u) {
				printf("BALDUR FSA4480: GPI bad ev type=%#x code=%u ch=%u st=%#x d0=%#x d2=%#x\n",
				       type, code, ch, status, d0, d2);
				bad = true;
			} else if (type == 0x22u || type == 0x30u) {
				if (ch == 0u && want_ch0_code && code == want_ch0_code) {
					got_ch0 = true;
				} else if (ch == 1u && want_ch1_eot && code == 2u) {
					got_ch1 = true;
				}
			}
		}
		if (drained > 0u) {
			const uint32_t recycle_idx = (g_fsa.gpi_ev_rp + FSA_GPI_EV_LEN - 1u) % FSA_GPI_EV_LEN;
			fsa_wr(g_fsa.gpi, FSA_GPI_EV_DB, ev_base_lo + 16u * recycle_idx);
			fsa_wr(g_fsa.gpi, FSA_GPI_GPII_OFF + 0xc0u, 1u);
		}
		if (bad) {
			if (qup_err) {
				printf("BALDUR FSA4480: GPI I2C bus error m_irq=%#x\n", qup_err);
			}
			return EIO;
		}
		if (got_ch0 && got_ch1) {
			return 0;
		}
		if (mach_absolute_time() >= deadline) {
			break;
		}
		delay(5);
	}
	printf("BALDUR FSA4480: GPI timeout ch0=%u/%u ch1=%u/%u ch0_st=%#x ch1_st=%#x err=%#x\n",
	       got_ch0 ? 1u : 0u, want_ch0_code, got_ch1 ? 1u : 0u, want_ch1_eot ? 1u : 0u,
	       fsa_rd(g_fsa.gpi, FSA_GPI_CH0), fsa_rd(g_fsa.gpi, FSA_GPI_CH1),
	       fsa_rd(g_fsa.gpi, FSA_GPI_GPII_OFF + 0x200u));
	return ETIMEDOUT;
}

static void
fsa_gpi_release_bus_on_error(void)
{
	/* Best-effort UNLOCK TRE (0x31) so shared SE5 is never left locked on error. */
	fsa_gpi_push_tre(0u, 0u, 0u, 0u, FSA_TRE_UNLOCK_IEOB);
	fsa_gpi_ring_db(0u);
	(void)fsa_gpi_wait(4u, false, 20u);
}

static void
fsa_gpi_push_tx_payload(const uint8_t *w, unsigned nw, bool chain_unlock)
{
	if (nw <= 8u) {
		uint8_t pad[8] = { 0 };
		memcpy(pad, w, nw);
		const uint32_t d0 = (uint32_t)pad[0] | ((uint32_t)pad[1] << 8) |
		                    ((uint32_t)pad[2] << 16) | ((uint32_t)pad[3] << 24);
		const uint32_t d1 = (uint32_t)pad[4] | ((uint32_t)pad[5] << 8) |
		                    ((uint32_t)pad[6] << 16) | ((uint32_t)pad[7] << 24);
		fsa_gpi_push_tre(0u, d0, d1, nw & 0xfu,
		                 chain_unlock ? FSA_TRE_IMM_BEI_CHAIN : FSA_TRE_IMM_IEOT);
	} else {
		uint8_t *txb = (uint8_t *)(g_fsa.gpi_dma_va + FSA_GPI_TXB_OFF);
		const uint64_t tx_pa = g_fsa.gpi_dma_pa + FSA_GPI_TXB_OFF;
		memcpy(txb, w, nw);
		fsa_dcache_clean(g_fsa.gpi_dma_va + FSA_GPI_TXB_OFF, nw);
		fsa_gpi_push_tre(0u, (uint32_t)tx_pa, (uint32_t)(tx_pa >> 32), nw,
		                 chain_unlock ? FSA_TRE_DMA_BEI_CHAIN : FSA_TRE_DMA_IEOT);
	}
}

static int
fsa_gpi_xfer(uint8_t addr, const uint8_t *w, unsigned nw, uint8_t *r, unsigned nr)
{
	if (g_fsa.gpi_dead || !nw || nw > FSA_GPI_BUF_MAX || nr > FSA_GPI_BUF_MAX) {
		return g_fsa.gpi_dead ? EIO : EINVAL;
	}

	/* Shared SE5 transaction wrapped in SM8850 GSI LOCK (0x30) .. UNLOCK (0x31). */
	if (nr == 0u) {
		/* Write-only: LOCK -> CONFIG0 -> GO(WRITE) -> IMM/DMA(TX, BEI|CHAIN) -> UNLOCK(IEOB) */
		fsa_gpi_push_tre(0u, 0u, 0u, 0u, FSA_TRE_LOCK_CHAIN);
		fsa_gpi_push_tre(0u, FSA_GPI_I2C_C0_D0, 0u, (g_fsa.gpi_dfs_level << 16) | 2u,
		                 FSA_TRE_CONFIG0_CHAIN);
		fsa_gpi_push_tre(0u, 1u | ((uint32_t)addr << 8), 0u, 0u, FSA_TRE_GO_CHAIN);
		fsa_gpi_push_tx_payload(w, nw, true);
		fsa_gpi_push_tre(0u, 0u, 0u, 0u, FSA_TRE_UNLOCK_IEOB);
		fsa_gpi_ring_db(0u);
		int rc = fsa_gpi_wait(4u, false, 100u);
		if (rc != 0) {
			fsa_gpi_release_bus_on_error();
			if (!fsa_gpi_init_rings()) {
				g_fsa.gpi_dead = true;
				g_fsa.open = false;
			}
		}
		return rc;
	}

	/* Combined Write+Read (repeated start while bus stays LOCKED across both phases):
	 * Phase 1: LOCK -> CONFIG0 -> GO(WRITE, stretch=1) -> IMM/DMA(TX, IEOT) */
	fsa_gpi_push_tre(0u, 0u, 0u, 0u, FSA_TRE_LOCK_CHAIN);
	fsa_gpi_push_tre(0u, FSA_GPI_I2C_C0_D0, 0u, (g_fsa.gpi_dfs_level << 16) | 2u,
	                 FSA_TRE_CONFIG0_CHAIN);
	fsa_gpi_push_tre(0u, 1u | ((uint32_t)addr << 8) | (1u << 26), 0u, 0u, FSA_TRE_GO_CHAIN);
	fsa_gpi_push_tx_payload(w, nw, false);
	fsa_gpi_ring_db(0u);
	int rc = fsa_gpi_wait(2u, false, 100u);
	if (rc != 0) {
		fsa_gpi_release_bus_on_error();
		if (!fsa_gpi_init_rings()) {
			g_fsa.gpi_dead = true;
			g_fsa.open = false;
		}
		return rc;
	}

	/* Phase 2: CH1 DMA(RX, IEOT) + CH0 GO(READ, LINK|CHAIN) -> UNLOCK(IEOB) */
	uint8_t *rxb = (uint8_t *)(g_fsa.gpi_dma_va + FSA_GPI_RXB_OFF);
	const uint64_t rx_pa = g_fsa.gpi_dma_pa + FSA_GPI_RXB_OFF;
	fsa_dcache_flush(g_fsa.gpi_dma_va + FSA_GPI_RXB_OFF, nr);
	fsa_gpi_push_tre(1u, (uint32_t)rx_pa, (uint32_t)(rx_pa >> 32), nr, FSA_TRE_DMA_IEOT);
	fsa_gpi_push_tre(0u, 2u | ((uint32_t)addr << 8), 0u, nr, FSA_TRE_GO_READ_LINK);
	fsa_gpi_push_tre(0u, 0u, 0u, 0u, FSA_TRE_UNLOCK_IEOB);
	fsa_gpi_ring_db(1u);
	fsa_gpi_ring_db(0u);
	rc = fsa_gpi_wait(4u, true, 100u);
	if (rc != 0) {
		fsa_gpi_release_bus_on_error();
		if (!fsa_gpi_init_rings()) {
			g_fsa.gpi_dead = true;
			g_fsa.open = false;
		}
		return rc;
	}
	fsa_dcache_flush(g_fsa.gpi_dma_va + FSA_GPI_RXB_OFF, nr);
	memcpy(r, rxb, nr);
	return 0;
}

/* ---- TLMM GPIO 52/53 open-drain bit-bang fallback (baldur-fsa-bb=1 forced, 2 auto) ---- */

static inline volatile uint32_t *bb_ctl(uint32_t p) { return (volatile uint32_t *)(g_fsa.tlmm + FSA_PIN_OFF(p) + FSA_CTL_OFF); }
static inline volatile uint32_t *bb_io(uint32_t p)  { return (volatile uint32_t *)(g_fsa.tlmm + FSA_PIN_OFF(p) + FSA_IO_OFF); }
static inline void bb_bar(void) { __asm__ volatile ("dsb sy" ::: "memory"); }
static inline void bb_qwait(void) { delay(3); }
static inline void bb_drive(uint32_t p, bool hi) {
	volatile uint32_t *c = bb_ctl(p);
	uint32_t v = *c;
	*c = hi ? (v & ~FSA_CTL_OE) : (v | FSA_CTL_OE);
	(void)*c;
}
static inline bool bb_read(uint32_t p) { return (*bb_io(p) & 1u) != 0u; }
static bool bb_scl_high(void) {
	bb_drive(FSA_SCL_GPIO, true);
	for (unsigned i = 0; i < 200u; i++) {
		if (bb_read(FSA_SCL_GPIO)) { bb_qwait(); return true; }
		delay(5);
	}
	return false;
}
static void bb_acquire(uint32_t saved_ctl[2], uint32_t saved_io[2]) {
	const uint32_t pins[2] = { FSA_SDA_GPIO, FSA_SCL_GPIO };
	for (unsigned i = 0; i < 2u; i++) {
		saved_ctl[i] = *bb_ctl(pins[i]);
		saved_io[i] = *bb_io(pins[i]);
		*bb_io(pins[i]) = 0u;
		uint32_t v = (saved_ctl[i] & ~0x3ffu) | FSA_CTL_PULL_UP;
		if (v & FSA_CTL_EGPIO_PR) v |= FSA_CTL_EGPIO_EN;
		*bb_ctl(pins[i]) = v;
	}
	bb_bar();
	bb_qwait();
	if (!bb_read(FSA_SDA_GPIO)) {
		for (unsigned c = 0; c < 9u && !bb_read(FSA_SDA_GPIO); c++) {
			bb_drive(FSA_SCL_GPIO, false); bb_qwait();
			(void)bb_scl_high();
		}
		bb_drive(FSA_SDA_GPIO, false); bb_qwait();
		(void)bb_scl_high();
		bb_drive(FSA_SDA_GPIO, true); bb_qwait();
	}
}
static void bb_release(const uint32_t saved_ctl[2], const uint32_t saved_io[2]) {
	bb_drive(FSA_SDA_GPIO, true);
	bb_drive(FSA_SCL_GPIO, true);
	bb_qwait();
	*bb_io(FSA_SDA_GPIO) = saved_io[0];
	*bb_io(FSA_SCL_GPIO) = saved_io[1];
	*bb_ctl(FSA_SDA_GPIO) = saved_ctl[0];
	*bb_ctl(FSA_SCL_GPIO) = saved_ctl[1];
	bb_bar();
}
static bool bb_start(void) {
	bb_drive(FSA_SDA_GPIO, true);
	if (!bb_scl_high()) return false;
	bb_drive(FSA_SDA_GPIO, false); bb_qwait();
	bb_drive(FSA_SCL_GPIO, false); bb_qwait();
	return true;
}
static void bb_stop(void) {
	bb_drive(FSA_SDA_GPIO, false); bb_qwait();
	(void)bb_scl_high();
	bb_drive(FSA_SDA_GPIO, true); bb_qwait();
}
static bool bb_out(uint8_t byte) {
	for (int b = 7; b >= 0; --b) {
		bb_drive(FSA_SDA_GPIO, ((byte >> b) & 1u) != 0u);
		bb_qwait();
		if (!bb_scl_high()) return false;
		bb_drive(FSA_SCL_GPIO, false); bb_qwait();
	}
	bb_drive(FSA_SDA_GPIO, true); bb_qwait();
	if (!bb_scl_high()) return false;
	const bool ack = !bb_read(FSA_SDA_GPIO);
	bb_drive(FSA_SCL_GPIO, false); bb_qwait();
	return ack;
}
static bool bb_in(bool ack, uint8_t *out) {
	uint8_t byte = 0;
	bb_drive(FSA_SDA_GPIO, true);
	for (int b = 7; b >= 0; --b) {
		bb_qwait();
		if (!bb_scl_high()) return false;
		byte = (uint8_t)((byte << 1) | (bb_read(FSA_SDA_GPIO) ? 1u : 0u));
		bb_drive(FSA_SCL_GPIO, false); bb_qwait();
	}
	bb_drive(FSA_SDA_GPIO, !ack); bb_qwait();
	if (!bb_scl_high()) return false;
	bb_drive(FSA_SCL_GPIO, false); bb_qwait();
	bb_drive(FSA_SDA_GPIO, true);
	*out = byte;
	return true;
}
static int fsa_bb_xfer(uint8_t addr, const uint8_t *w, unsigned nw, uint8_t *r, unsigned nr) {
	if (!g_fsa.tlmm) return ENODEV;
	uint32_t saved_ctl[2] = { 0, 0 }, saved_io[2] = { 0, 0 };
	bb_acquire(saved_ctl, saved_io);
	bool ok = bb_start() && bb_out((uint8_t)(addr << 1));
	for (unsigned i = 0; ok && i < nw; i++) ok = bb_out(w[i]);
	if (ok && nr) {
		ok = bb_start() && bb_out((uint8_t)((addr << 1) | 1u));
		for (unsigned i = 0; ok && i < nr; i++) ok = bb_in(i + 1u < nr, &r[i]);
	}
	bb_stop();
	bb_release(saved_ctl, saved_io);
	return ok ? 0 : EIO;
}

static int
fsa_open_bus(void)
{
	if (g_fsa.open) {
		return 0;
	}
	/* 1. Ensure GPIO 52 (SDA) and GPIO 53 (SCL) are muxed to qup1_se5 (func 1). */
	const uint32_t sda = wuji_audio_gpio_read(FSA_SDA_GPIO, NULL);
	const uint32_t scl = wuji_audio_gpio_read(FSA_SCL_GPIO, NULL);
	if (((sda >> 2) & 0xfu) == 0u) wuji_audio_gpio(FSA_SDA_GPIO, 1, 3, 2, -1);
	if (((scl >> 2) & 0xfu) == 0u) wuji_audio_gpio(FSA_SCL_GPIO, 1, 3, 2, -1);

	/* 2. Vote wrapper 1 bus + SE5 branch via formal Sm8850Gcc mapped register API. */
	if (!g_fsa.vote && !(g_fsa.vote = FSA_MAP(FSA_GCC_VOTE_PA, 0x1000u))) {
		return ENOMEM;
	}
	if (!sm8850_gcc_update32((volatile uint32_t *)(g_fsa.vote + FSA_GCC_VOTE_OFF), 0u, FSA_VOTE_BITS)) {
		printf("BALDUR FSA4480: GCC vote failed (%#x)\n", fsa_rd(g_fsa.vote, FSA_GCC_VOTE_OFF));
		return EIO;
	}
	if (!fsa_branches_on()) {
		printf("BALDUR FSA4480: GCC wrapper1/SE5 branches stayed off\n");
		fsa_release_se5_vote();
		return EIO;
	}

	/* 3. Inspect SE5 firmware, busy status, and FIFO vs GSI capability. */
	uint32_t cfg = 0, dfsr = 0;
	int level = fsa_se5_xo_level(&cfg, &dfsr);
	if (!g_fsa.se && !(g_fsa.se = FSA_MAP(FSA_SE_PA, FSA_SE_LEN))) {
		fsa_release_se5_vote();
		return ENOMEM;
	}
	const vm_offset_t se = g_fsa.se;
	const uint32_t fw = fsa_rd(se, GENI_FW_REVISION);
	const uint32_t ifdis = fsa_rd(se, GENI_IF_DISABLE);
	const uint32_t status = fsa_rd(se, FSA_GENI_STATUS);
	printf("BALDUR FSA4480: SE5 fw=%#x if_dis=%#x st=%#x dma=%#x gsi=%#x clk=%#x scl=%#x rcg=%#x/%#x lvl=%d\n",
	       fw, ifdis, status, fsa_rd(se, GENI_DMA_MODE), fsa_rd(se, FSA_GSI_EVENT_EN),
	       fsa_rd(se, GENI_CLK_CFG), fsa_rd(se, GENI_SCL_COUNTERS), cfg, dfsr, level);

	int err = 0;
	if (((fw >> 8) & 0xffu) != GENI_PROTO_I2C) {
		err = ENODEV;
	} else if (status & 1u) {
		err = EBUSY;
	} else if (ifdis & 1u) {
		/* baldur-fsa-bb: 0=GPI only (fail closed), 1=force TLMM bit-bang, 2=auto (default: GPI then bit-bang on early refusal). */
		uint32_t bb_mode = 2u;
		PE_parse_boot_argn("baldur-fsa-bb", &bb_mode, sizeof(bb_mode));
		if (bb_mode > 2u) {
			printf("BALDUR FSA4480: invalid baldur-fsa-bb=%u; clamping to 2 (auto)\n", bb_mode);
			bb_mode = 2u;
		}
		bool want_bb = (bb_mode == 1u);
		if (!want_bb) {
			if (level < 0 && !(dfsr & 1u) && fsa_se5_rcg_to_xo()) {
				level = 0;
			}
			bool gpi_hw_touched = false;
			if (level >= 0 && fsa_gpi_setup(level, &gpi_hw_touched)) {
				g_fsa.xport = FSA_XPORT_GPI;
				g_fsa.open = true;
				return 0;
			}
			if (bb_mode == 2u && !gpi_hw_touched && !g_fsa.gpi_dead) {
				want_bb = true;
			} else {
				err = EIO;
			}
		}
		if (want_bb) {
			if (!g_fsa.tlmm) {
				g_fsa.tlmm = FSA_MAP(FSA_TLMM_PA, FSA_TLMM_LEN);
			}
			if (g_fsa.tlmm) {
				fsa_release_se5_vote();
				g_fsa.xport = FSA_XPORT_BB;
				g_fsa.open = true;
				printf("BALDUR FSA4480: SE5 is GSI-only (if_dis=1); using %s TLMM GPIO 52/53 bit-bang fallback\n",
				       bb_mode == 1u ? "forced" : "auto");
				return 0;
			}
			err = ENOMEM;
		}
	} else {
		const uint32_t clk = fsa_rd(se, GENI_CLK_CFG);
		const uint32_t scl_cnt = fsa_rd(se, GENI_SCL_COUNTERS);
		if (!((clk & 1u) && scl_cnt)) {
			if (level < 0 && !(dfsr & 1u) && fsa_se5_rcg_to_xo()) {
				level = 0;
			}
			if (level < 0) {
				err = EIO;
			} else {
				fsa_se5_io_init(se);
				fsa_wr(se, FSA_GSI_EVENT_EN, 0u);
				fsa_wr(se, FSA_CLK_SEL, (uint32_t)level);
				fsa_wr(se, GENI_CLK_CFG, FSA_CLK_CFG);
				fsa_wr(se, GENI_SCL_COUNTERS, FSA_SCL_COUNTERS);
			}
		} else if (fsa_rd(se, FSA_GSI_EVENT_EN) & 0xfu) {
			fsa_wr(se, FSA_GSI_EVENT_EN, 0u);
		}
	}

	uint32_t gcfg = 0;
	if (!err) {
		const GeniIo gio = { fsa_geni_rd, fsa_geni_wr, (void *)se };
		if (geni_i2c_prepare(&g_fsa.bus, &gio, 0u, &gcfg) != 0) {
			err = EIO;
		}
	}
	if (err) {
		printf("BALDUR FSA4480: SE5 unavailable (rc=%d gcfg=%#x)\n", err, gcfg);
		fsa_release_se5_vote();
		return err;
	}
	g_fsa.xport = FSA_XPORT_FIFO;
	g_fsa.open = true;
	return 0;
}

static int
fsa_geni_xfer(uint8_t addr, const uint8_t *w, unsigned nw, uint8_t *r, unsigned nr)
{
	GeniI2c *g = &g_fsa.bus;
	g->address = addr;
	if (nr ? geni_i2c_start_read_bytes(g, w, nw, nr) : geni_i2c_start_write_bytes(g, w, nw)) {
		return EBUSY;
	}
	int res = GeniPending;
	for (unsigned stage = 0; stage < 3u && res == GeniPending; stage++) {
		for (unsigned i = 0; i < 1000u && res == GeniPending; i++) {
			res = geni_i2c_poll(g);
			if (res == GeniPending) {
				delay(20);
			}
		}
		if (res == GeniPending) {
			res = geni_i2c_timeout(g);
		}
	}
	if (res == GeniDone) {
		for (unsigned i = 0; i < nr; i++) {
			r[i] = (uint8_t)(g->rx >> (8u * i));
		}
		return 0;
	}
	uint32_t late = fsa_rd(g_fsa.se, GENI_M_IRQ_STATUS);
	for (unsigned t = 0; t < 50u && !((late | g->error_status) & GENI_M_CMD_DONE); t++) {
		delay(20);
		late |= fsa_rd(g_fsa.se, GENI_M_IRQ_STATUS);
	}
	fsa_wr(g_fsa.se, GENI_M_IRQ_CLEAR, 0xffffffffu);
	printf("BALDUR FSA4480: geni-i2c5@0x%02x xfer failed: err=%u irq=%#x late=%#x\n",
	       addr, g->error, g->error_status, late);
	return (g->error == GeniErrTimeout) ? ETIMEDOUT : EIO;
}

static int
fsa_xfer(uint8_t addr, const uint8_t *w, unsigned nw, uint8_t *r, unsigned nr)
{
	switch (g_fsa.xport) {
	case FSA_XPORT_GPI:  return fsa_gpi_xfer(addr, w, nw, r, nr);
	case FSA_XPORT_BB:   return fsa_bb_xfer(addr, w, nw, r, nr);
	default:             return fsa_geni_xfer(addr, w, nw, r, nr);
	}
}

static int
fsa_read_reg(uint8_t addr, uint8_t reg, uint8_t *val)
{
	uint8_t out = 0;
	int rc = fsa_xfer(addr, &reg, 1u, &out, 1u);
	if (rc == 0 && val) *val = out;
	return rc;
}

static int
fsa_write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
	const uint8_t buf[2] = { reg, val };
	return fsa_xfer(addr, buf, 2u, NULL, 0u);
}

int
baldur_fsa4480_probe(uint8_t *out_id, uint8_t *out_en, uint8_t *out_sel)
{
	int rc = fsa_ensure_lock();
	if (rc != 0) return rc;
	IOLockLock(g_fsa.lock);
	rc = fsa_open_bus();
	if (rc != 0) {
		IOLockUnlock(g_fsa.lock);
		return rc;
	}
	uint8_t id = 0, en = 0, sel = 0;
	/* Only probe main DP-port switch @ 0x43 (never touch secondary port @ 0x42). */
	if (fsa_read_reg(FSA_MAIN_ADDR, FSA_REG_DEV_ID, &id) == 0 &&
	    fsa_read_reg(FSA_MAIN_ADDR, FSA_REG_SW_EN, &en) == 0 &&
	    fsa_read_reg(FSA_MAIN_ADDR, FSA_REG_SW_SEL, &sel) == 0) {
		g_fsa.addr = FSA_MAIN_ADDR;
		g_fsa.dev_id = id;
		g_fsa.cur_en = en;
		g_fsa.cur_sel = sel;
		if (out_id) *out_id = id;
		if (out_en) *out_en = en;
		if (out_sel) *out_sel = sel;
		const char *mode = (g_fsa.xport == FSA_XPORT_GPI) ? "gpi-i2c5"
		                 : (g_fsa.xport == FSA_XPORT_BB)  ? "bb-gpio52/53"
		                                                  : "fifo-i2c5";
		printf("BALDUR FSA4480: %s@0x%02x id=0x%02x en=0x%02x sel=0x%02x\n",
		       mode, FSA_MAIN_ADDR, id, en, sel);
		rc = 0;
	} else {
		printf("BALDUR FSA4480: probe failed on i2c5@0x%02x (xport=%d)\n",
		       FSA_MAIN_ADDR, (int)g_fsa.xport);
		rc = ENODEV;
	}
	IOLockUnlock(g_fsa.lock);
	return rc;
}

int
baldur_fsa4480_set_sbu(bool enable, bool reverse)
{
	uint32_t swap = 0u;
	PE_parse_boot_argn("baldur-dp-sbu-swap", &swap, sizeof(swap));
	if (swap) reverse = !reverse;

	if (!g_fsa.addr) {
		int prc = baldur_fsa4480_probe(NULL, NULL, NULL);
		if (prc != 0) return prc;
	}
	int rc = fsa_ensure_lock();
	if (rc != 0) return rc;
	IOLockLock(g_fsa.lock);
	rc = fsa_open_bus();
	if (rc != 0) {
		IOLockUnlock(g_fsa.lock);
		return rc;
	}

	const uint8_t base_en = FSA_EN_DEV | FSA_EN_USB;
	const uint8_t target_en = enable ? (base_en | FSA_EN_SBU) : base_en;
	const uint8_t target_sel = FSA_SEL_USB | (reverse ? FSA_SEL_SBU_REV : 0u);

	/* Disable SBU before changing select mux (>= 35 us settle, Linux fsa4480.c). */
	if (g_fsa.cur_en & FSA_EN_SBU) {
		rc = fsa_write_reg(g_fsa.addr, FSA_REG_SW_EN, (uint8_t)(g_fsa.cur_en & ~FSA_EN_SBU));
		if (rc == 0) {
			g_fsa.cur_en &= ~FSA_EN_SBU;
			delay(50);
		}
	}
	if (rc == 0) {
		rc = fsa_write_reg(g_fsa.addr, FSA_REG_SW_SEL, target_sel);
	}
	if (rc == 0) {
		rc = fsa_write_reg(g_fsa.addr, FSA_REG_SW_EN, target_en);
		if (rc == 0 && (target_en & FSA_EN_SBU)) {
			delay(50);
		}
	}
	/* Readback-verify hardware state. */
	if (rc == 0) {
		uint8_t rb_en = 0, rb_sel = 0;
		if (fsa_read_reg(g_fsa.addr, FSA_REG_SW_EN, &rb_en) == 0 &&
		    fsa_read_reg(g_fsa.addr, FSA_REG_SW_SEL, &rb_sel) == 0) {
			g_fsa.cur_en = rb_en;
			g_fsa.cur_sel = rb_sel;
			if (rb_en != target_en || rb_sel != target_sel) {
				rc = EIO;
			}
		} else {
			rc = EIO;
		}
	}
	printf("BALDUR FSA4480: set_sbu(en=%u rev=%u swap=%u) -> rc=%d (en=0x%02x sel=0x%02x)\n",
	       enable ? 1u : 0u, reverse ? 1u : 0u, swap ? 1u : 0u, rc, g_fsa.cur_en, g_fsa.cur_sel);
	IOLockUnlock(g_fsa.lock);
	return rc;
}

uint32_t
baldur_fsa4480_status(void)
{
	return ((uint32_t)g_fsa.addr << 16) | ((uint32_t)g_fsa.cur_en << 8) | (uint32_t)g_fsa.cur_sel;
}
