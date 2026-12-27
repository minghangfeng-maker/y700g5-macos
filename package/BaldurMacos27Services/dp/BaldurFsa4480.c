/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BALDUR (Lenovo TB323FU, SM8850P / Kaanapali) FSA4480 USB-C SBU/AUX switch over GENI I2C5.
 *
 * Verified hardware parameters (mainline Linux kaanapali.dtsi / gcc-kaanapali.c / pinctrl-kaanapali.c):
 *   - Controller: i2c5 = QUPv3 wrapper 1 SE5 @ 0x00a94000 (0x4000 bytes)
 *   - GCC vote:   0x00152008 bits 18..21 (wrapper 1 core/m_axi/s_ahb) | BIT(27) (gcc_qupv3_wrap1_s5_clk)
 *   - GCC branch: 0x00118508 (gcc_qupv3_wrap1_s5_clk halt_reg), wrapper branches 0x00123140..0x0012315c
 *   - GCC RCG:    0x00118518 (gcc_qupv3_wrap1_s5_clk_src cmd_rcgr)
 *   - TLMM pins:  GPIO 52 (SDA) and GPIO 53 (SCL), function 1 (qup1_se5), pull-up, 2 mA
 *   - Chip:       FSA4480 @ 7-bit I2C addr 0x43 (fallback 0x42)
 *   - Registers:  0x00 DEVICE_ID, 0x04 SWITCH_ENABLE (0x80 DEV | 0x60 SBU | 0x18 USB),
 *                 0x05 SWITCH_SELECT (0x60 SBU_REV | 0x18 USB)
 *
 * NEVER touches TLMM GPIO 66 (which is NT36536 touchscreen RESET on TB323FU).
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

extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);
extern void ml_io_unmap(vm_offset_t, vm_size_t);
extern int sm8850_gcc_update32(uint32_t offset, uint32_t mask, uint32_t value);

#define FSA_MAP(pa, len) ml_io_map_unmappable((vm_offset_t)(pa), (vm_size_t)(len), VM_WIMG_IO)

/* QUPv3 wrapper 1 SE5 (i2c5) clocks & MMIO */
#define FSA_GCC_VOTE_OFF  0x52008u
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

/* GENI I2C 400 kHz from 19.2 MHz TCXO */
#define FSA_CLK_CFG       ((2u << 4) | 1u)
#define FSA_SCL_COUNTERS  ((5u << 20) | (11u << 10) | 22u)
#define FSA_GENI_STATUS   0x40u
#define FSA_CLK_SEL       0x7cu
#define FSA_GSI_EVENT_EN  0xe18u

/* FSA4480 register map (Linux drivers/usb/typec/mux/fsa4480.c) */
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
	vm_offset_t se;
	bool open;
	uint8_t addr;
	uint8_t dev_id;
	uint8_t cur_en;
	uint8_t cur_sel;
} g_fsa;

static uint32_t
fsa_rd(vm_offset_t b, uint32_t o)
{
	uint32_t v = *(volatile uint32_t *)(b + o);
	__asm__ volatile ("dmb oshld" ::: "memory");
	return v;
}

static void
fsa_wr(vm_offset_t b, uint32_t o, uint32_t v)
{
	__asm__ volatile ("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(b + o) = v;
	__asm__ volatile ("dsb osh" ::: "memory");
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

static bool
wait_clk_on(vm_offset_t base, uint32_t off)
{
	for (unsigned i = 0; i < 500u; i++) {
		if ((fsa_rd(base, off) & (1u << 31)) == 0u) {
			return true;
		}
		delay(20);
	}
	return false;
}

static int
fsa_open_bus(void)
{
	if (g_fsa.open) {
		return 0;
	}
	/* 1. Mux GPIO 52 (SDA) and GPIO 53 (SCL) to qup1_se5 (func 1) if still GPIO. */
	if (((wuji_audio_gpio_read(FSA_SDA_GPIO, NULL) >> 2) & 0xfu) == 0u) {
		wuji_audio_gpio(FSA_SDA_GPIO, 1u, 3u, 2u, -1);
	}
	if (((wuji_audio_gpio_read(FSA_SCL_GPIO, NULL) >> 2) & 0xfu) == 0u) {
		wuji_audio_gpio(FSA_SCL_GPIO, 1u, 3u, 2u, -1);
	}

	/* 2. Vote wrapper 1 core/m_axi/s_ahb and SE5 branch clock. */
	if (sm8850_gcc_update32(FSA_GCC_VOTE_OFF, FSA_VOTE_BITS, FSA_VOTE_BITS) != 0) {
		printf("BALDUR FSA4480: GCC vote failed\n");
		return EIO;
	}

	/* 3. Confirm wrapper 1 and SE5 branches are running before touching 0xa94000. */
	vm_offset_t br = FSA_MAP(FSA_GCC_BR_PA, 0x1000u);
	vm_offset_t seclk = FSA_MAP(FSA_GCC_SE_PA, 0x1000u);
	if (!br || !seclk) {
		if (br) ml_io_unmap(br, 0x1000u);
		if (seclk) ml_io_unmap(seclk, 0x1000u);
		return ENOMEM;
	}
	static const uint32_t wrap_offs[4] = { 0x15cu, 0x148u, 0x140u, 0x144u };
	bool clk_ok = true;
	for (unsigned i = 0; i < 4u; i++) {
		if (!wait_clk_on(br, wrap_offs[i])) {
			clk_ok = false;
			break;
		}
	}
	if (clk_ok && !wait_clk_on(seclk, FSA_SE5_CBCR)) {
		clk_ok = false;
	}
	uint32_t dfs_level = 0u;
	if (clk_ok) {
		const uint32_t dfsr = fsa_rd(seclk, FSA_SE5_RCG + FSA_RCG_DFSR);
		if (dfsr & 1u) {
			for (unsigned l = 0; l < 8u; l++) {
				const uint32_t p = fsa_rd(seclk, FSA_SE5_RCG + FSA_RCG_PERF(l));
				if (((p >> 8) & 7u) == 0u && (p & 0x1fu) <= 1u) {
					dfs_level = l;
					break;
				}
			}
		} else {
			const uint32_t cfg = fsa_rd(seclk, FSA_SE5_RCG + FSA_RCG_CFG);
			if (((cfg >> 8) & 7u) != 0u || (cfg & 0x1fu) > 1u) {
				fsa_wr(seclk, FSA_SE5_RCG + FSA_RCG_CFG, 0u);
				fsa_wr(seclk, FSA_SE5_RCG, fsa_rd(seclk, FSA_SE5_RCG) | 1u);
				for (unsigned i = 0; i < 200u && (fsa_rd(seclk, FSA_SE5_RCG) & 1u); i++) {
					delay(10);
				}
			}
		}
	}
	ml_io_unmap(br, 0x1000u);
	ml_io_unmap(seclk, 0x1000u);
	if (!clk_ok) {
		printf("BALDUR FSA4480: QUP1 SE5 clocks stayed off\n");
		return EIO;
	}

	/* 4. Map QUP1 SE5 (0x00a94000) and prepare GENI I2C FIFO engine. */
	g_fsa.se = FSA_MAP(FSA_SE_PA, FSA_SE_LEN);
	if (!g_fsa.se) {
		return ENOMEM;
	}
	fsa_wr(g_fsa.se, FSA_GSI_EVENT_EN, 0u);
	if ((fsa_rd(g_fsa.se, GENI_CLK_CFG) & 1u) == 0u) {
		fsa_wr(g_fsa.se, FSA_CLK_SEL, dfs_level & 7u);
		fsa_wr(g_fsa.se, GENI_CLK_CFG, FSA_CLK_CFG);
	}
	if (fsa_rd(g_fsa.se, GENI_SCL_COUNTERS) == 0u) {
		fsa_wr(g_fsa.se, GENI_SCL_COUNTERS, FSA_SCL_COUNTERS);
	}
	const GeniIo io = { fsa_geni_rd, fsa_geni_wr, (void *)g_fsa.se };
	uint32_t cfg = 0;
	if (geni_i2c_prepare(&g_fsa.bus, &io, 0x43u, &cfg) != 0) {
		printf("BALDUR FSA4480: geni_i2c_prepare failed (clk=%#x scl=%#x st=%#x)\n",
		       fsa_rd(g_fsa.se, GENI_CLK_CFG),
		       fsa_rd(g_fsa.se, GENI_SCL_COUNTERS),
		       fsa_rd(g_fsa.se, FSA_GENI_STATUS));
		ml_io_unmap(g_fsa.se, FSA_SE_LEN);
		g_fsa.se = 0;
		return EIO;
	}
	g_fsa.open = true;
	return 0;
}

static int
fsa_poll_finish(void)
{
	int res = GeniPending;
	for (unsigned stage = 0; stage < 3u && res == GeniPending; stage++) {
		for (unsigned step = 0; step < 1000u && res == GeniPending; step++) {
			delay(20);
			res = geni_i2c_poll(&g_fsa.bus);
		}
		if (res == GeniPending) {
			res = geni_i2c_timeout(&g_fsa.bus);
		}
	}
	if (res == GeniDone) {
		return 0;
	}
	/* Drain late CMD_DONE/FAILURE cleanly so next transfer starts idle. */
	for (unsigned k = 0; k < 50u; k++) {
		if ((fsa_rd(g_fsa.se, FSA_GENI_STATUS) & 1u) == 0u) break;
		delay(20);
	}
	const uint32_t irq = fsa_rd(g_fsa.se, GENI_M_IRQ_STATUS);
	if (irq) fsa_wr(g_fsa.se, GENI_M_IRQ_CLEAR, irq);
	return EIO;
}

static int
fsa_read_reg(uint8_t addr, uint8_t reg, uint8_t *val)
{
	g_fsa.bus.address = addr;
	if (geni_i2c_start_read(&g_fsa.bus, reg) != 0) {
		return EBUSY;
	}
	int rc = fsa_poll_finish();
	if (rc == 0 && val) {
		*val = g_fsa.bus.data;
	}
	return rc;
}

static int
fsa_write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
	g_fsa.bus.address = addr;
	if (geni_i2c_start_write(&g_fsa.bus, reg, val) != 0) {
		return EBUSY;
	}
	return fsa_poll_finish();
}

static void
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
}

int
baldur_fsa4480_probe(uint8_t *out_id, uint8_t *out_en, uint8_t *out_sel)
{
	fsa_ensure_lock();
	if (!g_fsa.lock) return ENOMEM;
	IOLockLock(g_fsa.lock);
	int rc = fsa_open_bus();
	if (rc == 0) {
		static const uint8_t addrs[2] = { 0x43u, 0x42u };
		rc = ENODEV;
		for (unsigned i = 0; i < 2u; i++) {
			const uint8_t a = g_fsa.addr ? g_fsa.addr : addrs[i];
			uint8_t id = 0, en = 0, sel = 0;
			if (fsa_read_reg(a, FSA_REG_DEV_ID, &id) == 0 &&
			    fsa_read_reg(a, FSA_REG_SW_EN, &en) == 0 &&
			    fsa_read_reg(a, FSA_REG_SW_SEL, &sel) == 0) {
				g_fsa.addr = a;
				g_fsa.dev_id = id;
				g_fsa.cur_en = en;
				g_fsa.cur_sel = sel;
				if (out_id) *out_id = id;
				if (out_en) *out_en = en;
				if (out_sel) *out_sel = sel;
				rc = 0;
				printf("BALDUR FSA4480: i2c5@0x%02x id=0x%02x en=0x%02x sel=0x%02x\n",
				       a, id, en, sel);
				break;
			}
			if (g_fsa.addr) break;
		}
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
	fsa_ensure_lock();
	IOLockLock(g_fsa.lock);

	const uint8_t base_en = FSA_EN_DEV | FSA_EN_USB;
	const uint8_t target_en = enable ? (base_en | FSA_EN_SBU) : base_en;
	const uint8_t target_sel = FSA_SEL_USB | (reverse ? FSA_SEL_SBU_REV : 0u);
	int rc = 0;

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
		if (rc == 0) g_fsa.cur_sel = target_sel;
	}
	if (rc == 0) {
		rc = fsa_write_reg(g_fsa.addr, FSA_REG_SW_EN, target_en);
		if (rc == 0) {
			g_fsa.cur_en = target_en;
			if (target_en & FSA_EN_SBU) delay(50);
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
