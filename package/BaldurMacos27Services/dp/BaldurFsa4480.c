/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BALDUR (Lenovo TB323FU, SM8850P / Kaanapali) FSA4480 USB-C SBU/AUX switch.
 *
 * Verified against TB323FU stock vendor_boot DTB (Canoe v2 / QUP1 SE5 i2c@a94000):
 *   - FSA4480 main @ 7-bit I2C addr 0x43, sub @ 0x42
 *   - Bus pins: TLMM GPIO 52 (SDA, qup1_se5_l0) and GPIO 53 (SCL, qup1_se5_l1)
 *   - QUP1 SE5 (0x00a94000) is marked qcom,shared + ac_fw_config_0 (acvmid=0x3c),
 *     so direct HLOS MMIO to 0x00a94000 triggers an XPU bus stall/violation.
 *   - Instead, drive GPIO 52 / GPIO 53 directly via TLMM open-drain bit-bang I2C
 *     (matching BaldurBacklight.cpp on GPIO 110/111), saving and restoring the
 *     original TLMM pinmux around every transaction.
 *
 * NEVER touches TLMM GPIO 66 (NT36536 touchscreen RESET on TB323FU).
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

extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);

/* TLMM GPIO 52 (SDA) and GPIO 53 (SCL) */
#define FSA_TLMM_BASE     0x0f100000ull
#define FSA_PIN_SDA       52u
#define FSA_PIN_SCL       53u
#define FSA_TLMM_PA       (FSA_TLMM_BASE + (uint64_t)FSA_PIN_SDA * 0x1000ull)
#define FSA_TLMM_LEN      0x2000u
#define FSA_PIN_OFF(p)    (((p) - FSA_PIN_SDA) * 0x1000u)
#define FSA_CTL_OFF       0x0u
#define FSA_IO_OFF        0x4u
#define FSA_CTL_PULL_UP   3u
#define FSA_CTL_OE        (1u << 9)
#define FSA_CTL_EGPIO_PR  (1u << 11)
#define FSA_CTL_EGPIO_EN  (1u << 12)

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
	vm_offset_t tlmm;
	uint8_t addr;
	uint8_t dev_id;
	uint8_t cur_en;
	uint8_t cur_sel;
} g_fsa;

static inline volatile uint32_t *
pin_ctl(uint32_t pin)
{
	return (volatile uint32_t *)(g_fsa.tlmm + FSA_PIN_OFF(pin) + FSA_CTL_OFF);
}

static inline volatile uint32_t *
pin_io(uint32_t pin)
{
	return (volatile uint32_t *)(g_fsa.tlmm + FSA_PIN_OFF(pin) + FSA_IO_OFF);
}

static inline void
fsa_bar(void)
{
	__asm__ volatile ("dsb sy" ::: "memory");
}

static inline void
qwait(void)
{
	delay(3); /* ~80 kHz open-drain I2C */
}

static inline void
drive_line(uint32_t pin, bool high)
{
	volatile uint32_t *ctl = pin_ctl(pin);
	uint32_t v = *ctl;
	*ctl = high ? (v & ~FSA_CTL_OE) : (v | FSA_CTL_OE);
	(void)*ctl;
}

static inline bool
read_line(uint32_t pin)
{
	return (*pin_io(pin) & 1u) != 0u;
}

static bool
scl_high(void)
{
	drive_line(FSA_PIN_SCL, true);
	for (unsigned i = 0; i < 200u; i++) {
		if (read_line(FSA_PIN_SCL)) {
			qwait();
			return true;
		}
		delay(5);
	}
	return false;
}

static void
bus_acquire_pins(uint32_t saved[2])
{
	const uint32_t pins[2] = { FSA_PIN_SDA, FSA_PIN_SCL };
	for (unsigned i = 0; i < 2u; i++) {
		uint32_t cur = *pin_ctl(pins[i]);
		saved[i] = cur;
		*pin_io(pins[i]) = 0u;
		uint32_t v = (cur & ~0x3ffu) | FSA_CTL_PULL_UP;
		if (v & FSA_CTL_EGPIO_PR) v |= FSA_CTL_EGPIO_EN;
		*pin_ctl(pins[i]) = v;
	}
	fsa_bar();
	qwait();
	/* 9-clock I2C bus recovery if a slave or prior interrupted transaction holds SDA low. */
	if (!read_line(FSA_PIN_SDA)) {
		for (unsigned k = 0; k < 9u && !read_line(FSA_PIN_SDA); k++) {
			drive_line(FSA_PIN_SCL, false);
			qwait();
			(void)scl_high();
		}
		drive_line(FSA_PIN_SDA, false);
		qwait();
		(void)scl_high();
		drive_line(FSA_PIN_SDA, true);
		qwait();
	}
}

static void
bus_release_pins(const uint32_t saved[2])
{
	drive_line(FSA_PIN_SDA, true);
	drive_line(FSA_PIN_SCL, true);
	qwait();
	*pin_ctl(FSA_PIN_SDA) = saved[0];
	*pin_ctl(FSA_PIN_SCL) = saved[1];
	fsa_bar();
}

static bool
i2c_start(void)
{
	drive_line(FSA_PIN_SDA, true);
	if (!scl_high()) return false;
	drive_line(FSA_PIN_SDA, false);
	qwait();
	drive_line(FSA_PIN_SCL, false);
	qwait();
	return true;
}

static void
i2c_stop(void)
{
	drive_line(FSA_PIN_SDA, false);
	qwait();
	(void)scl_high();
	drive_line(FSA_PIN_SDA, true);
	qwait();
}

static bool
i2c_out(uint8_t byte)
{
	for (int bit = 7; bit >= 0; --bit) {
		drive_line(FSA_PIN_SDA, ((byte >> bit) & 1u) != 0u);
		qwait();
		if (!scl_high()) return false;
		drive_line(FSA_PIN_SCL, false);
		qwait();
	}
	drive_line(FSA_PIN_SDA, true);
	qwait();
	if (!scl_high()) return false;
	const bool ack = !read_line(FSA_PIN_SDA);
	drive_line(FSA_PIN_SCL, false);
	qwait();
	return ack;
}

static bool
i2c_in(bool ack, uint8_t *out)
{
	uint8_t byte = 0;
	drive_line(FSA_PIN_SDA, true);
	for (int bit = 7; bit >= 0; --bit) {
		qwait();
		if (!scl_high()) return false;
		byte = (uint8_t)((byte << 1) | (read_line(FSA_PIN_SDA) ? 1u : 0u));
		drive_line(FSA_PIN_SCL, false);
		qwait();
	}
	drive_line(FSA_PIN_SDA, !ack);
	qwait();
	if (!scl_high()) return false;
	drive_line(FSA_PIN_SCL, false);
	qwait();
	drive_line(FSA_PIN_SDA, true);
	if (out) *out = byte;
	return true;
}

static int
fsa_ensure_init(void)
{
	if (!__atomic_load_n(&g_fsa.lock, __ATOMIC_ACQUIRE)) {
		IOLock *l = IOLockAlloc();
		IOLock *expected = NULL;
		if (l && !__atomic_compare_exchange_n(&g_fsa.lock, &expected, l, false,
		                                      __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
			IOLockFree(l);
		}
	}
	if (!g_fsa.lock) return ENOMEM;
	IOLockLock(g_fsa.lock);
	if (!g_fsa.tlmm) {
		g_fsa.tlmm = ml_io_map_unmappable((vm_offset_t)FSA_TLMM_PA, FSA_TLMM_LEN, VM_WIMG_IO);
	}
	const bool ok = (g_fsa.tlmm != 0);
	IOLockUnlock(g_fsa.lock);
	return ok ? 0 : ENOMEM;
}

static int
fsa_read_reg(uint8_t addr, uint8_t reg, uint8_t *val)
{
	bool ok = i2c_start() && i2c_out((uint8_t)(addr << 1)) && i2c_out(reg);
	if (ok) {
		ok = i2c_start() && i2c_out((uint8_t)((addr << 1) | 1u)) && i2c_in(false, val);
	}
	i2c_stop();
	return ok ? 0 : EIO;
}

static int
fsa_write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
	bool ok = i2c_start() && i2c_out((uint8_t)(addr << 1)) && i2c_out(reg) && i2c_out(val);
	i2c_stop();
	return ok ? 0 : EIO;
}

int
baldur_fsa4480_probe(uint8_t *out_id, uint8_t *out_en, uint8_t *out_sel)
{
	int rc = fsa_ensure_init();
	if (rc != 0) return rc;
	IOLockLock(g_fsa.lock);
	uint32_t saved[2];
	bus_acquire_pins(saved);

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
			printf("BALDUR FSA4480: gpio52/53@0x%02x id=0x%02x en=0x%02x sel=0x%02x\n",
			       a, id, en, sel);
			break;
		}
		if (g_fsa.addr) break;
	}
	if (rc != 0) {
		printf("BALDUR FSA4480: probe failed on gpio52/53 (saved=%#x/%#x rc=%d)\n",
		       saved[0], saved[1], rc);
	}
	bus_release_pins(saved);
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
	int rc = fsa_ensure_init();
	if (rc != 0) return rc;
	IOLockLock(g_fsa.lock);
	uint32_t saved[2];
	bus_acquire_pins(saved);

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
	bus_release_pins(saved);
	IOLockUnlock(g_fsa.lock);
	return rc;
}

uint32_t
baldur_fsa4480_status(void)
{
	return ((uint32_t)g_fsa.addr << 16) | ((uint32_t)g_fsa.cur_en << 8) | (uint32_t)g_fsa.cur_sel;
}
