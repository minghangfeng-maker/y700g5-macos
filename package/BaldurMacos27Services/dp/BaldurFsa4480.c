/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BALDUR (Lenovo TB323FU, SM8850P / Kaanapali) FSA4480 USB-C SBU/AUX switch
 * over native QUPv3 GENI I2C5 (0x00a94000).
 *
 * Verified against TB323FU stock CanoeP v2 DTB & mainline kaanapali:
 *   - Controller: i2c5 = QUPv3 wrapper 1 SE5 @ 0x00a94000 (0x4000 bytes)
 *   - GCC vote:   0x00152008 bits 18..21 (wrapper 1 core/m_axi/s_ahb) | BIT(27) (SE5)
 *   - GCC branch: 0x00118508 (gcc_qupv3_wrap1_s5_clk), wrapper branches 0x00123140..0x0012315c
 *   - GCC RCG:    0x00118518 (gcc_qupv3_wrap1_s5_clk_src cmd_rcgr)
 *   - TLMM pins:  GPIO 52 (SDA) and GPIO 53 (SCL), function 1 (qup1_se5), pull-up, 2 mA
 *   - Chip:       fsa4480_i2c@43 ONLY (UCSI connector port 0 / DP Alt-Mode main port;
 *                 never touches fsa4480_sub_i2c@42 on port 1 or touchscreen GPIO 66).
 *
 * Bus setup mirrors WujiAudioI2c.c (proven SM8850P wrapper 1 GENI I2C FIFO path),
 * using the formal Sm8850GeniUart.h sm8850_gcc_update32(volatile uint32_t *, clear, set).
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <machine/machine_routines.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include "BaldurFsa4480.h"
#include "GeniI2c.h"
#include "WujiAudio.h"
#include "Sm8850Platform/Sm8850GeniUart.h"

extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);
extern void ml_io_unmap(vm_offset_t, vm_size_t);

#define FSA_MAP(pa, len)  ml_io_map_unmappable((vm_offset_t)(pa), (vm_size_t)(len), VM_WIMG_IO)

/* QUPv3 wrapper 1 SE5 (i2c5) clocks & MMIO */
#define FSA_GCC_VOTE_PA   0x00152000u
#define FSA_GCC_VOTE_OFF  0x008u
#define FSA_VOTE_BITS     ((0xfu << 18) | (1u << 27))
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

/* GENI I2C 400 kHz from 19.2 MHz TCXO (matching WujiAudioI2c.c) */
#define FSA_CLK_CFG       ((2u << 4) | 1u)
#define FSA_SCL_COUNTERS  ((5u << 20) | (11u << 10) | 22u)
#define FSA_FORCE_DEFAULT 0x20u
#define FSA_OUTPUT_CTRL   0x24u
#define FSA_CGC_CTRL      0x28u
#define FSA_GENI_STATUS   0x40u
#define FSA_CLK_SEL       0x7cu
#define FSA_GSI_EVENT_EN  0xe18u
#define FSA_DMA_GEN_CFG   0xe30u

/* Opt-in TLMM GPIO 52/53 fallback (baldur-fsa-bb=1, default 0) used ONLY when SE5
 * hardware reports GENI_IF_DISABLE_RO=1 (GSI-only mode, pending M7.13 GPI DMA I2C). */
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

static struct {
	IOLock *lock;
	GeniI2c bus;
	vm_offset_t vote;
	vm_offset_t gcc18;
	vm_offset_t se;
	vm_offset_t tlmm;
	uint32_t vote_before;
	bool open;
	bool use_bb;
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
fsa_release_vote(void)
{
	if (g_fsa.vote) {
		const uint32_t added = FSA_VOTE_BITS & ~g_fsa.vote_before;
		if (added) {
			(void)sm8850_gcc_update32((volatile uint32_t *)(g_fsa.vote + FSA_GCC_VOTE_OFF), added, 0u);
		}
	}
}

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
	/* 9-clock bus recovery if a slave held SDA low. */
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
	g_fsa.vote_before = fsa_rd(g_fsa.vote, FSA_GCC_VOTE_OFF);
	if (!sm8850_gcc_update32((volatile uint32_t *)(g_fsa.vote + FSA_GCC_VOTE_OFF), 0u, FSA_VOTE_BITS)) {
		printf("BALDUR FSA4480: GCC vote failed (%#x)\n", fsa_rd(g_fsa.vote, FSA_GCC_VOTE_OFF));
		return EIO;
	}
	if (!fsa_branches_on()) {
		printf("BALDUR FSA4480: GCC wrapper1/SE5 branches stayed off\n");
		fsa_release_vote();
		return EIO;
	}

	/* 3. Inspect SE5 firmware, busy status, and FIFO capability before touching any SE register. */
	uint32_t cfg = 0, dfsr = 0;
	int level = fsa_se5_xo_level(&cfg, &dfsr);
	if (!g_fsa.se && !(g_fsa.se = FSA_MAP(FSA_SE_PA, FSA_SE_LEN))) {
		fsa_release_vote();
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
		uint32_t allow_bb = 0u;
		PE_parse_boot_argn("baldur-fsa-bb", &allow_bb, sizeof(allow_bb));
		if (allow_bb == 1u) {
			if (!g_fsa.tlmm) {
				g_fsa.tlmm = FSA_MAP(FSA_TLMM_PA, FSA_TLMM_LEN);
			}
			if (g_fsa.tlmm) {
				fsa_release_vote();
				g_fsa.use_bb = true;
				g_fsa.open = true;
				printf("BALDUR FSA4480: SE5 is GSI-only (if_dis=1); using opt-in baldur-fsa-bb=1 GPIO 52/53 fallback\n");
				return 0;
			}
			err = ENOMEM;
		} else {
			err = ENOTSUP;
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
		fsa_release_vote();
		return err;
	}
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
fsa_read_reg(uint8_t addr, uint8_t reg, uint8_t *val)
{
	uint8_t out = 0;
	int rc = g_fsa.use_bb ? fsa_bb_xfer(addr, &reg, 1u, &out, 1u)
	                      : fsa_geni_xfer(addr, &reg, 1u, &out, 1u);
	if (rc == 0 && val) *val = out;
	return rc;
}

static int
fsa_write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
	const uint8_t buf[2] = { reg, val };
	return g_fsa.use_bb ? fsa_bb_xfer(addr, buf, 2u, NULL, 0u)
	                    : fsa_geni_xfer(addr, buf, 2u, NULL, 0u);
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
		printf("BALDUR FSA4480: geni-i2c5@0x%02x id=0x%02x en=0x%02x sel=0x%02x\n",
		       FSA_MAIN_ADDR, id, en, sel);
		rc = 0;
	} else {
		printf("BALDUR FSA4480: probe failed on geni-i2c5@0x%02x\n", FSA_MAIN_ADDR);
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
