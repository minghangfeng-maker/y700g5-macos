/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P)
 * Stage 0 pre-OS boot selector for boot_a (with or without an Android v4 kernel).
 *
 * Hardware verified for TB323FU SM8850P (qcom,canoe-spmi-pmic-arb v8):
 *   - SPMI v8 arbiter:
 *       core        = 0x0C400000 (VERSION +0x00 >= 0x80000000, FEATURES0 +0x04 bus0_count = val & 0x1FFF)
 *       chnl_map    = 0x0C403000 (entry = rd32(chnl_map + 4*apid), PPID = entry & 0x1FFF)
 *       chnl_owner0 = 0x0C42A000 (owner = rd32(chnl_owner0 + 4*apid) & 7, 0 = EE 0 HLOS)
 *       obsrvr      = 0x0C4C0000 (stride 0x20)
 *       chnls       = 0x0C900000 (stride 0x200)
 *   - PMIC SDAM2 (pmk8850@0/sdam@7100, PPID 0x071, PERPH_TYPE 0x04 == 0x2E):
 *       0x68..0x6F: one-shot target + 3 boot-guard pairs (NEVER 0x50!)
 *       0x70..0x71: 2-byte boot-stage marker
 *   - Hardware buttons (15 ms debounce):
 *       Power    : PMK8850 PON (PPID 0x013), INT_RT_STS (0x10) bit 7 (0x80), active-high
 *       Vol Down : PMK8850 PON (PPID 0x013), INT_RT_STS (0x10) bit 6 (0x40), active-high
 *       Vol Up   : SoC TLMM GPIO 101 at 0x0F165000 (+0x00 CFG, +0x04 IN_OUT bit 0), active-low
 *   - Same-boot DRAM handoff mailbox: 0xC68FF000 (+0x40 = 0xC68FF040, 64B, CRC-32).
 *
 * Built as a single translation unit in .text with -mcmodel=tiny, strict alignment,
 * general registers only, and zero relocations.
 */
#include "handoff.h"
#include "stage0_fdt.h"

typedef char stage0_meta_off16[(__builtin_offsetof(struct stage0_meta, stage0_offset) == 16u) ? 1 : -1];
typedef char stage0_meta_off24[(__builtin_offsetof(struct stage0_meta, orig_code1) == 24u) ? 1 : -1];
typedef char stage0_meta_off32[(__builtin_offsetof(struct stage0_meta, uefi_offset) == 32u) ? 1 : -1];
typedef char stage0_meta_off136[(__builtin_offsetof(struct stage0_meta, spmi_chnl_map) == 136u) ? 1 : -1];
typedef char stage0_meta_off140[(__builtin_offsetof(struct stage0_meta, tlmm_vol_up_base) == 140u) ? 1 : -1];

#ifndef STAGE0_HOST_TEST

/* ---- Entry and PC-relative metadata/stack in .text ---- */
__asm__(
	".section .text,\"ax\",%progbits\n"
	"_start:\n"
	"	mov	x19, x0\n"		/* FDT physical address */
	"	mov	x20, x1\n"
	"	mov	x21, x2\n"
	"	mov	x22, x3\n"
	"	mov	x23, sp\n"
	"	mrs	x24, daif\n"
	"	msr	daifset, #15\n"
	"	adr	x25, _start\n"
	"	adr	x26, stage0_meta\n"
	"	ldr	x9, [x26, #16]\n"	/* stage0_offset */
	"	sub	x25, x25, x9\n"		/* arm64 Image base */
	"	adr	x9, stage0_stack_end\n"
	"	mov	sp, x9\n"
	"	mov	x0, x19\n"
	"	mov	x1, x26\n"
	"	bl	stage0_main\n"		/* 0 = Android kernel, 1 = BootShim/UEFI */
	"	cbz	w0, .Landroid\n"
	".Luefi:\n"
	"	ldr	x9, [x26, #32]\n"	/* uefi_offset */
	"	add	x9, x25, x9\n"
	"	b	.Ljump\n"
	".Landroid:\n"
	"	ldr	w8, [x26, #24]\n"	/* orig_code1: b primary_entry */
	"	cbz	w8, .Luefi\n"
	"	sbfx	x8, x8, #0, #26\n"
	"	add	x9, x25, #4\n"
	"	add	x9, x9, x8, lsl #2\n"
	".Ljump:\n"
	"	mov	sp, x23\n"
	"	mov	x0, x19\n"
	"	mov	x1, x20\n"
	"	mov	x2, x21\n"
	"	mov	x3, x22\n"
	"	msr	daif, x24\n"
	"	ic	iallu\n"
	"	dsb	nsh\n"
	"	isb\n"
	"	br	x9\n"
	"	.balign 16\n"
	"stage0_meta:\n"
	"	.ascii	\"STAGE0-META-V1\\0\\0\"\n"
	"	.zero	256\n"			/* 16 + 256 = 272 bytes (STAGE0_META_BYTES) */
	"	.balign 16\n"
	"stage0_stack:\n"
	"	.zero	8192\n"
	"stage0_stack_end:\n"
	".previous\n");

/* ---- MMIO & architected counter ---- */

static inline stage0_u32 rd32(stage0_u64 addr)
{
	return *(volatile stage0_u32 *)addr;
}

static inline void wr32(stage0_u64 addr, stage0_u32 val)
{
	*(volatile stage0_u32 *)addr = val;
}

static inline void cache_clean_inval(stage0_u64 base, stage0_u64 bytes)
{
	stage0_u64 ctr, line, addr, end;

	if (!base || !bytes)
		return;
	__asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
	line = 4ULL << ((ctr >> 16) & 0xFu);
	addr = base & ~(line - 1ULL);
	end = base + bytes;
	for (; addr < end; addr += line)
		__asm__ volatile("dc civac, %0" :: "r"(addr) : "memory");
	stage0_mb();
}

static stage0_u64 read_ticks(void)
{
	stage0_u64 t;

	__asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t));
	return t;
}

static void wait_us(stage0_u32 us)
{
	stage0_u64 freq, span, start;

	__asm__ volatile("mrs %0, cntfrq_el0" : "=r"(freq));
	if (!freq)
		return;
	span = (freq / 1000000ULL) * (stage0_u64)us + 1ULL;
	start = read_ticks();
	while ((read_ticks() - start) < span)
		;
}

static int check_el1_mmu_off(void)
{
	stage0_u64 el, sctlr;

	__asm__ volatile("mrs %0, CurrentEL" : "=r"(el));
	if (el != 4ULL)
		return 0;
	__asm__ volatile("mrs %0, sctlr_el1" : "=r"(sctlr));
	return (sctlr & 1ULL) == 0ULL;
}

static inline volatile void *mailbox_ptr(stage0_u64 mailbox_base)
{
	return (volatile void *)mailbox_base;
}

#endif /* !STAGE0_HOST_TEST */

/* ---- Qualcomm SPMI PMIC Arbiter v8 (SM8850P / qcom,canoe-spmi-pmic-arb) ---- */

#define PMIC_ARB_VERSION          0x0000UL
#define PMIC_ARB_FEATURES0        0x0004UL
#define PMIC_ARB_V8_MIN_VER       0x80000000u
#define PMIC_ARB_V8_MAX_PERIPHS   8192u
#define PMIC_ARB_TIMEOUT_US       1000u
#define PMIC_ARB_CMD              0x00UL
#define PMIC_ARB_STATUS           0x08UL
#define PMIC_ARB_WDATA0           0x10UL
#define PMIC_ARB_RDATA0           0x18UL
#define PMIC_ARB_STATUS_DONE      0x01u
#define PMIC_ARB_STATUS_ERRORS    0x0Eu
#define SPMI_CMD_EXT_WRITEL       0u
#define SPMI_CMD_EXT_READL        1u
#define SPMI_V8_OBSV_STRIDE       0x20UL
#define SPMI_V8_CHNL_STRIDE       0x200UL
#define PMIC_PERPH_TYPE           0x04u
#define PMIC_SDAM_TYPE_VAL        0x2Eu
#define PMIC_INT_RT_STS           0x10u

static inline stage0_u64 spmi_map_base(const struct stage0_meta *m)
{
	return m->spmi_chnl_map ? (stage0_u64)m->spmi_chnl_map : (m->spmi_core + 0x3000UL);
}

static int spmi_ready(const struct stage0_meta *m)
{
	stage0_u32 ver, count;

	if (!m->spmi_core || !m->spmi_cnfg || !m->spmi_obsv)
		return 0;
	ver = rd32(m->spmi_core + PMIC_ARB_VERSION);
	count = rd32(m->spmi_core + PMIC_ARB_FEATURES0) & 0x1FFFu;
	return ver >= PMIC_ARB_V8_MIN_VER && count > 0u && count <= PMIC_ARB_V8_MAX_PERIPHS;
}

/* SM8850P v8: APID map at chnl_map (0x0C403000), PPID = entry & 0x1FFF, owner at chnl_owner0 (0x0C42A000). */
static int spmi_find(const struct stage0_meta *m, stage0_u16 ppid)
{
	int apid = -1;
	stage0_u32 best_owner = 0xFFu;
	stage0_u64 map_base = spmi_map_base(m);
	stage0_u32 count, i;

	if (!ppid)
		return -1;
	count = rd32(m->spmi_core + PMIC_ARB_FEATURES0) & 0x1FFFu;
	for (i = 0u; i < count; ++i) {
		stage0_u32 entry = rd32(map_base + 4UL * i);
		stage0_u32 owner;

		if (!entry || (entry & 0x1FFFu) != ppid)
			continue;
		owner = rd32(m->spmi_cnfg + 4UL * i) & 0x7u;
		if (apid < 0 || (owner == 0u && best_owner != 0u)) {
			apid = (int)i;
			best_owner = owner;
		}
	}
	return apid;
}

static int spmi_find_ee0(const struct stage0_meta *m, stage0_u16 ppid)
{
	stage0_u64 map_base = spmi_map_base(m);
	stage0_u32 count, i;

	if (!ppid)
		return -1;
	count = rd32(m->spmi_core + PMIC_ARB_FEATURES0) & 0x1FFFu;
	for (i = 0u; i < count; ++i) {
		stage0_u32 entry = rd32(map_base + 4UL * i);

		if (!entry || (entry & 0x1FFFu) != ppid)
			continue;
		if ((rd32(m->spmi_cnfg + 4UL * i) & 0x7u) == 0u)
			return (int)i;
	}
	return -1;
}

static int spmi_wait_done(stage0_u64 ch_base)
{
	stage0_u32 left = PMIC_ARB_TIMEOUT_US;

	for (;;) {
		stage0_u32 st = rd32(ch_base + PMIC_ARB_STATUS);

		if (st & PMIC_ARB_STATUS_DONE)
			return (st & PMIC_ARB_STATUS_ERRORS) ? -1 : 0;
		if (!left--)
			return -2;
		wait_us(1u);
	}
}

/* Observer channel read (v8 EE 0: obsrvr + 0x20 * apid). */
static int spmi_read8(const struct stage0_meta *m, int apid, stage0_u8 reg, stage0_u8 *val)
{
	stage0_u64 ch;
	int rc;

	if (apid < 0)
		return -1;
	ch = m->spmi_obsv + SPMI_V8_OBSV_STRIDE * (stage0_u32)apid;
	wr32(ch + PMIC_ARB_CMD, (SPMI_CMD_EXT_READL << 27) | ((stage0_u32)reg << 4));
	stage0_mb();
	rc = spmi_wait_done(ch);
	if (!rc)
		*val = (stage0_u8)rd32(ch + PMIC_ARB_RDATA0);
	return rc;
}

/* EE 0 write-window read (v8: chnls + 0x200 * apid) for dual-window SDAM verification. */
static int spmi_chnl_read8(const struct stage0_meta *m, int apid, stage0_u8 reg, stage0_u8 *val)
{
	stage0_u64 ch;
	int rc;

	if (apid < 0 || !m->spmi_chnl)
		return -1;
	ch = m->spmi_chnl + SPMI_V8_CHNL_STRIDE * (stage0_u32)apid;
	wr32(ch + PMIC_ARB_CMD, (SPMI_CMD_EXT_READL << 27) | ((stage0_u32)reg << 4));
	stage0_mb();
	rc = spmi_wait_done(ch);
	if (!rc)
		*val = (stage0_u8)rd32(ch + PMIC_ARB_RDATA0);
	return rc;
}

/* EE 0 write channel (v8: chnls + 0x200 * apid) with read-back verification. */
static int spmi_write8(const struct stage0_meta *m, int apid, stage0_u8 reg, stage0_u8 val)
{
	stage0_u64 ch;
	stage0_u8 rb = (stage0_u8)~val;
	int rc;

	if (apid < 0 || !m->spmi_chnl)
		return -1;
	ch = m->spmi_chnl + SPMI_V8_CHNL_STRIDE * (stage0_u32)apid;
	wr32(ch + PMIC_ARB_WDATA0, (stage0_u32)val);
	wr32(ch + PMIC_ARB_CMD, (SPMI_CMD_EXT_WRITEL << 27) | ((stage0_u32)reg << 4));
	stage0_mb();
	rc = spmi_wait_done(ch);
	if (rc)
		return rc;
	rc = spmi_read8(m, apid, reg, &rb);
	if (rc)
		return rc;
	return rb == val ? 0 : -1;
}

struct s0_sdam_ctx {
	const struct stage0_meta *m;
	int apid;
};

static int s0_sdam_read8(void *ctx, stage0_u8 reg, stage0_u8 *val)
{
	const struct s0_sdam_ctx *c = (const struct s0_sdam_ctx *)ctx;

	return spmi_read8(c->m, c->apid, reg, val);
}

static int s0_sdam_write8(void *ctx, stage0_u8 reg, stage0_u8 val)
{
	const struct s0_sdam_ctx *c = (const struct s0_sdam_ctx *)ctx;

	return spmi_write8(c->m, c->apid, reg, val);
}

/* ---- Buttons: PMK8850 PON (Power/VolDown active-high) + SoC TLMM GPIO 101 (VolUp active-low) ---- */

static unsigned sample_keys(const struct stage0_meta *m, int pon_apid, int gpio_apid)
{
	stage0_u8 pon = 0u, gpio = 0xFFu;
	unsigned keys = 0u;

	if (pon_apid >= 0 && !spmi_read8(m, pon_apid, PMIC_INT_RT_STS, &pon)) {
		if (m->pon_power_bit && (pon & m->pon_power_bit))
			keys |= STAGE0_KEY_POWER;
		if (m->pon_vol_up_bit && (pon & m->pon_vol_up_bit))
			keys |= STAGE0_KEY_VOL_UP;
		if (m->pon_vol_down_bit && (pon & m->pon_vol_down_bit))
			keys |= STAGE0_KEY_VOL_DOWN;
	}
	if (gpio_apid >= 0 && !spmi_read8(m, gpio_apid, PMIC_INT_RT_STS, &gpio)) {
		if (m->gpio_vol_up_bit && !(gpio & m->gpio_vol_up_bit))
			keys |= STAGE0_KEY_VOL_UP;
		if (m->gpio_vol_down_bit && !(gpio & m->gpio_vol_down_bit))
			keys |= STAGE0_KEY_VOL_DOWN;
	}
	/* TB323FU Vol Up: SoC TLMM GPIO 101 at 0x0F165000 (+0x00 CFG, +0x04 IN_OUT bit 0 active-low). */
	if (m->tlmm_vol_up_base) {
		stage0_u32 cfg = rd32((stage0_u64)m->tlmm_vol_up_base);

		/* Verify plain GPIO input mode: FUNC_SEL[5:2] == 0 and OE[9] == 0. */
		if ((cfg & 0x3Cu) == 0u && (cfg & 0x200u) == 0u) {
			stage0_u32 io = rd32((stage0_u64)m->tlmm_vol_up_base + 4UL);

			if ((io & 1u) == 0u)
				keys |= STAGE0_KEY_VOL_UP;
		}
	}
	return keys;
}

/*
 * Normal boot adds zero wait when no volume key is held on the initial read.
 * When a volume key reads asserted, confirm across a 15 ms debounce interval
 * (three follow-up samples 5000 us apart).
 */
static unsigned read_keys(const struct stage0_meta *m, int pon_apid, int gpio_apid)
{
	unsigned keys = sample_keys(m, pon_apid, gpio_apid);
	unsigned i;

	if (!(keys & STAGE0_KEY_VOL_MASK))
		return keys;
	for (i = 0u; i < 3u; ++i) {
		wait_us(5000u);
		keys &= sample_keys(m, pon_apid, gpio_apid);
		if (!(keys & STAGE0_KEY_VOL_MASK))
			break;
	}
	return keys;
}

/* ---- Stage 0 entry logic ---- */

static __attribute__((used, noinline)) int stage0_main(const void *fdt, const struct stage0_meta *m)
{
	struct stage0_in in;
	struct stage0_out out;
	struct stage0_guard guard;
	struct s0_sdam_ctx sdam_ctx;
	struct stage0_sdam_io sdam_io;
	int sdam = -1;
	int clear_ok = 0;
	stage0_u32 hf_flags;

	in.can_run = check_el1_mmu_off();
	in.have_android = (m->have_android != 0u && m->orig_code1 != 0u);
	in.have_uefi = (m->uefi_offset != 0ULL && m->uefi_size != 0ULL);
	in.boot_mode = STAGE0_MODE_NORMAL;
	in.request_target = STAGE0_ID_NONE;
	in.keys = 0u;
	stage0_guard_zero(&guard);

	sdam_ctx.m = m;
	sdam_ctx.apid = -1;
	sdam_io.read8 = s0_sdam_read8;
	sdam_io.write8 = s0_sdam_write8;
	sdam_io.ctx = &sdam_ctx;
	sdam_io.base = m->sdam_offset;

	if (in.can_run) {
		in.boot_mode = stage0_fdt_bootmode(
			(const stage0_u8 *)fdt, STAGE0_FDT_MAX,
			m->charger_args, STAGE0_BOOTARG_CAP,
			m->recovery_args, STAGE0_BOOTARG_CAP);
	}
	if (in.can_run && !(in.boot_mode != STAGE0_MODE_NORMAL && in.have_android)) {
		int pon = -1;
		int gpio = -1;

		if (spmi_ready(m)) {
			pon = spmi_find(m, m->pon_ppid);
			gpio = spmi_find(m, m->gpio_ppid);
			sdam = spmi_find_ee0(m, m->sdam_ppid);
			/*
			 * Dual-window SDAM2 check: verify PERPH_TYPE (0x04) == 0x2E and
			 * SDAM_SIZE (0x44) >= 2 (>= 64 B payload covering 0x40..0x7F,
			 * i.e. 0x40 + size_reg * 32 >= 0x72) on BOTH OBSRVR and CHNLS
			 * write windows before enabling any SDAM access or writes.
			 */
			if (sdam >= 0) {
				stage0_u8 obs_type = 0u, chn_type = 0u;
				stage0_u8 obs_size = 0u, chn_size = 0u;
				unsigned req_end = (unsigned)BALDUR_SDAM_STAGE_OFFSET + STAGE0_SDAM_STAGE_BYTES;

				if (m->sdam_offset &&
				    ((unsigned)m->sdam_offset + STAGE0_SDAM_BYTES) > req_end)
					req_end = (unsigned)m->sdam_offset + STAGE0_SDAM_BYTES;
				if (m->sdam_stage_offset &&
				    ((unsigned)m->sdam_stage_offset + STAGE0_SDAM_STAGE_BYTES) > req_end)
					req_end = (unsigned)m->sdam_stage_offset + STAGE0_SDAM_STAGE_BYTES;

				if (spmi_read8(m, sdam, PMIC_PERPH_TYPE, &obs_type) != 0 ||
				    spmi_chnl_read8(m, sdam, PMIC_PERPH_TYPE, &chn_type) != 0 ||
				    obs_type != PMIC_SDAM_TYPE_VAL ||
				    chn_type != PMIC_SDAM_TYPE_VAL ||
				    spmi_read8(m, sdam, BALDUR_SDAM_SIZE_REG, &obs_size) != 0 ||
				    spmi_chnl_read8(m, sdam, BALDUR_SDAM_SIZE_REG, &chn_size) != 0 ||
				    obs_size != chn_size ||
				    chn_size < BALDUR_SDAM_MIN_SIZE_REG ||
				    (STAGE0_SDAM_MIN_OFFSET + (unsigned)chn_size * 32u) < req_end)
					sdam = -1;
			}
			sdam_ctx.apid = sdam;
			if (sdam >= 0 && m->sdam_stage_offset)
				(void)stage0_sdam_stage_write(&sdam_io, m->sdam_stage_offset, STAGE0_BOOT_STAGE_STAGE0);
			if (sdam >= 0 && m->sdam_offset) {
				(void)stage0_sdam_request_read(&sdam_io, &in.request_target);
				(void)stage0_sdam_guard_read(&sdam_io, &guard);
			}
		}
		/* Poll TLMM GPIO 101 even if SPMI is unavailable, plus PON/GPIO when SPMI is ready. */
		in.keys = read_keys(m, pon, gpio);
	}

	stage0_decide(&in, &out);
	if (out.clear_request && sdam >= 0 && m->sdam_offset)
		clear_ok = stage0_sdam_request_clear(&sdam_io);
	hf_flags = stage0_finalize_decision(&in, &out, clear_ok);

	if (out.dest == STAGE0_DEST_UEFI) {
		cache_clean_inval(m->splash_base, m->splash_size);
		if (m->mailbox_base) {
			cache_clean_inval(m->mailbox_base, STAGE0_MAILBOX_USED);
			stage0_emit_handoff(mailbox_ptr(m->mailbox_base), &in, &out, hf_flags, &guard);
			cache_clean_inval(m->mailbox_base + STAGE0_HANDOFF_OFFSET, STAGE0_RECORD_BYTES);
		}
		return 1;
	}
	return 0;
}
