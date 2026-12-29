/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host unit tests for TB323FU SM8850P Stage 0:
 *   - FDT /chosen/bootargs classification (normal, charger, recovery, malformed)
 *   - PMIC SDAM2 pair encoding/decoding, guard counters, boot-stage marker, 0x50 exclusion
 *   - DRAM mailbox record seal, CRC-32 validation, tamper rejection, consume-and-clear
 *   - Pure decision state machine (stage0_decide + stage0_finalize_decision)
 *   - Full end-to-end stage0_main() execution against a mock SM8850P SPMI v8 + TLMM GPIO 101 bus
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define STAGE0_HOST_TEST 1
#include "handoff.h"

/* ---- Mock SM8850P hardware state for stage0_main() ---- */

struct mock_hw {
	int el1_mmu_off;
	uint32_t spmi_version;
	uint32_t spmi_count;
	uint32_t spmi_map[64];
	uint32_t spmi_owner[64];
	uint8_t  pon_regs[256];
	uint8_t  sdam_regs[256];
	int      sdam_write_fail;
	int      sdam_readback_corrupt;
	int      chnl_perph_type_override;
	uint32_t last_obsv_rdata[64];
	uint32_t last_obsv_status[64];
	uint32_t last_chnl_wdata[64];
	uint32_t last_chnl_rdata[64];
	uint32_t last_chnl_status[64];
	uint32_t tlmm_cfg;
	uint32_t tlmm_io;
	uint32_t tlmm_io_seq[8];
	unsigned tlmm_io_reads;
	unsigned wait_us_calls;
	unsigned wait_us_total;
	unsigned cache_flushes;
	uint8_t  mailbox[STAGE0_MAILBOX_BYTES];
};

static struct mock_hw g_hw;

static stage0_u32 rd32(stage0_u64 addr)
{
	if (addr == BALDUR_SPMI_CORE_BASE + 0x00UL)
		return g_hw.spmi_version;
	if (addr == BALDUR_SPMI_CORE_BASE + 0x04UL)
		return g_hw.spmi_count;
	if (addr >= BALDUR_SPMI_CHNL_MAP_BASE && addr < BALDUR_SPMI_CHNL_MAP_BASE + 64UL * 4UL)
		return g_hw.spmi_map[(addr - BALDUR_SPMI_CHNL_MAP_BASE) / 4UL];
	if (addr >= BALDUR_SPMI_CHNL_OWNER_BASE && addr < BALDUR_SPMI_CHNL_OWNER_BASE + 64UL * 4UL)
		return g_hw.spmi_owner[(addr - BALDUR_SPMI_CHNL_OWNER_BASE) / 4UL];
	if (addr >= BALDUR_SPMI_OBSRVR_BASE && addr < BALDUR_SPMI_OBSRVR_BASE + 64UL * 0x20UL) {
		uint64_t rel = addr - BALDUR_SPMI_OBSRVR_BASE;
		unsigned apid = (unsigned)(rel / 0x20UL);
		unsigned off = (unsigned)(rel % 0x20UL);
		if (off == 0x08u)
			return g_hw.last_obsv_status[apid];
		if (off == 0x18u)
			return g_hw.last_obsv_rdata[apid];
		return 0u;
	}
	if (addr >= BALDUR_SPMI_CHNLS_BASE && addr < BALDUR_SPMI_CHNLS_BASE + 64UL * 0x200UL) {
		uint64_t rel = addr - BALDUR_SPMI_CHNLS_BASE;
		unsigned apid = (unsigned)(rel / 0x200UL);
		unsigned off = (unsigned)(rel % 0x200UL);
		if (off == 0x08u)
			return g_hw.last_chnl_status[apid];
		if (off == 0x18u)
			return g_hw.last_chnl_rdata[apid];
		return 0u;
	}
	if (addr == BALDUR_TLMM_VOL_UP_BASE)
		return g_hw.tlmm_cfg;
	if (addr == BALDUR_TLMM_VOL_UP_BASE + 4UL) {
		unsigned idx = g_hw.tlmm_io_reads++;
		if (idx < 8u && g_hw.tlmm_io_seq[idx] != 0xFFFFFFFFu)
			return g_hw.tlmm_io_seq[idx];
		return g_hw.tlmm_io;
	}
	assert(0 && "unexpected rd32 address");
	return 0u;
}

static void wr32(stage0_u64 addr, stage0_u32 val)
{
	if (addr >= BALDUR_SPMI_OBSRVR_BASE && addr < BALDUR_SPMI_OBSRVR_BASE + 64UL * 0x20UL) {
		uint64_t rel = addr - BALDUR_SPMI_OBSRVR_BASE;
		unsigned apid = (unsigned)(rel / 0x20UL);
		unsigned off = (unsigned)(rel % 0x20UL);
		assert(off == 0x00u);
		unsigned op = (val >> 27) & 0x1Fu;
		unsigned reg = (val >> 4) & 0xFFu;
		assert(op == 1u); /* EXT_READL */
		uint32_t ppid = g_hw.spmi_map[apid] & 0x1FFFu;
		if (ppid == BALDUR_PON_PPID) {
			g_hw.last_obsv_rdata[apid] = g_hw.pon_regs[reg];
			g_hw.last_obsv_status[apid] = 1u;
		} else if (ppid == BALDUR_SDAM_PPID) {
			g_hw.last_obsv_rdata[apid] = g_hw.sdam_regs[reg];
			g_hw.last_obsv_status[apid] = 1u;
		} else {
			g_hw.last_obsv_status[apid] = 0x03u; /* DONE | ERR */
		}
		return;
	}
	if (addr >= BALDUR_SPMI_CHNLS_BASE && addr < BALDUR_SPMI_CHNLS_BASE + 64UL * 0x200UL) {
		uint64_t rel = addr - BALDUR_SPMI_CHNLS_BASE;
		unsigned apid = (unsigned)(rel / 0x200UL);
		unsigned off = (unsigned)(rel % 0x200UL);
		if (off == 0x10u) {
			g_hw.last_chnl_wdata[apid] = val;
			return;
		}
		assert(off == 0x00u);
		unsigned op = (val >> 27) & 0x1Fu;
		unsigned reg = (val >> 4) & 0xFFu;
		uint32_t ppid = g_hw.spmi_map[apid] & 0x1FFFu;
		if (op == 1u) { /* EXT_READL on CHNLS write window */
			if (ppid == BALDUR_SDAM_PPID && (g_hw.spmi_owner[apid] & 7u) == 0u) {
				if (reg == BALDUR_SDAM_PERPH_TYPE_REG && g_hw.chnl_perph_type_override >= 0)
					g_hw.last_chnl_rdata[apid] = (uint32_t)g_hw.chnl_perph_type_override;
				else
					g_hw.last_chnl_rdata[apid] = g_hw.sdam_regs[reg];
				g_hw.last_chnl_status[apid] = 1u;
			} else {
				g_hw.last_chnl_status[apid] = 0x03u;
			}
			return;
		}
		assert(op == 0u); /* EXT_WRITEL */
		assert(!stage0_sdam_byte_reserved((stage0_u8)reg)); /* MUST NEVER touch reserved Canoe DT SDAM2 cells */
		if (ppid == BALDUR_SDAM_PPID && (g_hw.spmi_owner[apid] & 7u) == 0u) {
			if (g_hw.sdam_write_fail) {
				g_hw.last_chnl_status[apid] = 0x05u; /* DONE | ERR */
			} else {
				if (!g_hw.sdam_readback_corrupt)
					g_hw.sdam_regs[reg] = (uint8_t)g_hw.last_chnl_wdata[apid];
				g_hw.last_chnl_status[apid] = 1u;
			}
		} else {
			g_hw.last_chnl_status[apid] = 0x03u;
		}
		return;
	}
	assert(0 && "unexpected wr32 address");
}

static void cache_clean_inval(stage0_u64 base, stage0_u64 bytes)
{
	if (base && bytes)
		g_hw.cache_flushes++;
}

static void wait_us(stage0_u32 us)
{
	g_hw.wait_us_calls++;
	g_hw.wait_us_total += us;
}

static int check_el1_mmu_off(void)
{
	return g_hw.el1_mmu_off;
}

static volatile void *mailbox_ptr(stage0_u64 mailbox_base)
{
	assert(mailbox_base == BALDUR_STAGE0_MAILBOX_BASE);
	return (volatile void *)g_hw.mailbox;
}

#include "stage0.c"

/* ---- FDT builder helper ---- */

static void put_be32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v >> 24);
	p[1] = (uint8_t)(v >> 16);
	p[2] = (uint8_t)(v >> 8);
	p[3] = (uint8_t)v;
}

static unsigned build_fdt(uint8_t *buf, unsigned cap, const char *bootargs)
{
	uint8_t st[512];
	unsigned sp = 0;
	const char strings[] = "bootargs";
	unsigned slen = (unsigned)sizeof(strings);

	memset(buf, 0, cap);
	memset(st, 0, sizeof(st));

	/* FDT_BEGIN_NODE "" */
	put_be32(st + sp, 1u); sp += 4u;
	st[sp++] = '\0';
	sp = (sp + 3u) & ~3u;

	if (bootargs != NULL) {
		unsigned blen = (unsigned)strlen(bootargs) + 1u;
		/* FDT_BEGIN_NODE "chosen" */
		put_be32(st + sp, 1u); sp += 4u;
		memcpy(st + sp, "chosen", 7u); sp += 7u;
		sp = (sp + 3u) & ~3u;
		/* FDT_PROP bootargs */
		put_be32(st + sp, 3u); sp += 4u;
		put_be32(st + sp, blen); sp += 4u;
		put_be32(st + sp, 0u); sp += 4u;
		memcpy(st + sp, bootargs, blen); sp += blen;
		sp = (sp + 3u) & ~3u;
		/* FDT_END_NODE chosen */
		put_be32(st + sp, 2u); sp += 4u;
	}

	/* FDT_END_NODE root */
	put_be32(st + sp, 2u); sp += 4u;
	/* FDT_END */
	put_be32(st + sp, 9u); sp += 4u;

	unsigned off_rsv = 40u;
	unsigned off_struct = 56u;
	unsigned off_strings = off_struct + sp;
	unsigned total = off_strings + slen;
	assert(total <= cap);

	put_be32(buf + 0, 0xd00dfeedu);
	put_be32(buf + 4, total);
	put_be32(buf + 8, off_struct);
	put_be32(buf + 12, off_strings);
	put_be32(buf + 16, off_rsv);
	put_be32(buf + 20, 17u);
	put_be32(buf + 24, 16u);
	put_be32(buf + 28, 0u);
	put_be32(buf + 32, slen);
	put_be32(buf + 36, sp);
	memcpy(buf + off_struct, st, sp);
	memcpy(buf + off_strings, strings, slen);
	return total;
}

static void init_tb323fu_hw(struct stage0_meta *m)
{
	memset(&g_hw, 0, sizeof(g_hw));
	for (unsigned i = 0; i < 8u; ++i)
		g_hw.tlmm_io_seq[i] = 0xFFFFFFFFu;
	g_hw.el1_mmu_off = 1;
	g_hw.spmi_version = 0x80000000u; /* SM8850P SPMI v8 */
	g_hw.spmi_count = 32u;
	/* APID 5: PON (PPID 0x013, owner EE 0) */
	g_hw.spmi_map[5] = BALDUR_PON_PPID | (1u << 16);
	g_hw.spmi_owner[5] = 0u;
	/* APID 11: SDAM2 owned by foreign EE 2 (must be skipped!) */
	g_hw.spmi_map[11] = BALDUR_SDAM_PPID;
	g_hw.spmi_owner[11] = 2u;
	/* APID 12: SDAM2 owned by EE 0 HLOS */
	g_hw.spmi_map[12] = BALDUR_SDAM_PPID;
	g_hw.spmi_owner[12] = 0u;
	g_hw.chnl_perph_type_override = -1;
	g_hw.sdam_regs[BALDUR_SDAM_PERPH_TYPE_REG] = BALDUR_SDAM_PERPH_TYPE_VAL;
	g_hw.sdam_regs[BALDUR_SDAM_SIZE_REG] = 4u; /* 128 B payload (0x40..0xBF) */
	/* TLMM GPIO 101 configured as plain GPIO input with pull-up, released (level 1). */
	g_hw.tlmm_cfg = (1u << 6) | 3u;
	g_hw.tlmm_io = 1u;

	memset(m, 0, sizeof(*m));
	memcpy(m->magic, "STAGE0-META-V1\0\0", 16u);
	m->stage0_offset = 0x26D0000ULL;
	m->orig_code1 = 0x147DFC19u;
	m->have_android = 1u;
	m->uefi_offset = 0x2800000ULL;
	m->uefi_size = 0x301000ULL;
	m->orig_image_size = 0x26D0000ULL;
	m->orig_kernel_size = 0x261AA00ULL;
	m->spmi_core = BALDUR_SPMI_CORE_BASE;
	m->spmi_cnfg = BALDUR_SPMI_CHNL_OWNER_BASE;
	m->spmi_obsv = BALDUR_SPMI_OBSRVR_BASE;
	m->spmi_chnl = BALDUR_SPMI_CHNLS_BASE;
	m->spmi_chnl_map = (stage0_u32)BALDUR_SPMI_CHNL_MAP_BASE;
	m->mailbox_base = BALDUR_STAGE0_MAILBOX_BASE;
	m->splash_base = BALDUR_SPLASH_BASE;
	m->splash_size = BALDUR_SPLASH_SIZE;
	m->pon_ppid = BALDUR_PON_PPID;
	m->sdam_ppid = BALDUR_SDAM_PPID;
	m->sdam_offset = BALDUR_SDAM_OFFSET;
	m->sdam_stage_offset = BALDUR_SDAM_STAGE_OFFSET;
	m->pon_power_bit = BALDUR_PON_POWER_BIT;
	m->pon_vol_down_bit = BALDUR_PON_VOL_DOWN_BIT;
	m->tlmm_vol_up_base = (stage0_u32)BALDUR_TLMM_VOL_UP_BASE;
	strcpy(m->charger_args, "androidboot.mode=charger");
	strcpy(m->recovery_args, "androidboot.mode=recovery");
}

static void test_fdt_classification(void)
{
	uint8_t fdt[1024];
	const char charger[] = "androidboot.mode=charger";
	const char recovery[] = "androidboot.mode=recovery";
	unsigned len;

	len = build_fdt(fdt, sizeof(fdt), "console=ttyMSM0 androidboot.slot_suffix=_a");
	assert(stage0_fdt_bootmode(fdt, len, charger, sizeof(charger), recovery, sizeof(recovery)) == STAGE0_MODE_NORMAL);

	len = build_fdt(fdt, sizeof(fdt), "foo androidboot.mode=charger bar");
	assert(stage0_fdt_bootmode(fdt, len, charger, sizeof(charger), recovery, sizeof(recovery)) == STAGE0_MODE_CHARGER);

	len = build_fdt(fdt, sizeof(fdt), "androidboot.mode=recovery");
	assert(stage0_fdt_bootmode(fdt, len, charger, sizeof(charger), recovery, sizeof(recovery)) == STAGE0_MODE_RECOVERY);

	/* Substring token must NOT falsely match */
	len = build_fdt(fdt, sizeof(fdt), "androidboot.mode=charger2");
	assert(stage0_fdt_bootmode(fdt, len, charger, sizeof(charger), recovery, sizeof(recovery)) == STAGE0_MODE_NORMAL);

	/* Missing /chosen is still valid FDT -> NORMAL */
	len = build_fdt(fdt, sizeof(fdt), NULL);
	assert(stage0_fdt_bootmode(fdt, len, charger, sizeof(charger), recovery, sizeof(recovery)) == STAGE0_MODE_NORMAL);

	/* Bad magic / NULL / truncated -> INVALID */
	assert(stage0_fdt_bootmode(NULL, 100u, charger, sizeof(charger), recovery, sizeof(recovery)) == STAGE0_MODE_INVALID);
	fdt[0] = 0u;
	assert(stage0_fdt_bootmode(fdt, len, charger, sizeof(charger), recovery, sizeof(recovery)) == STAGE0_MODE_INVALID);
}

static void test_sdam_and_handoff(void)
{
	struct stage0_meta m;
	struct s0_sdam_ctx ctx;
	struct stage0_sdam_io io;
	struct stage0_guard g;
	struct stage0_record rec;
	unsigned target = 0u;
	stage0_u8 cur = 0u, prev = 0u;

	init_tb323fu_hw(&m);
	ctx.m = &m;
	ctx.apid = 12;
	io.read8 = s0_sdam_read8;
	io.write8 = s0_sdam_write8;
	io.ctx = &ctx;

	/* Complete stock Canoe DT SDAM2 reserved-cell exclusion */
	static const stage0_u8 reserved_cells[] = {
		0x40u, 0x41u, 0x42u, 0x43u, 0x44u,
		0x48u, 0x49u, 0x4Eu, 0x50u,
		0x58u, 0x59u, 0x5Au, 0x5Bu, 0x5Cu, 0x5Du, 0x5Eu, 0x5Fu,
		0x60u, 0x61u, 0x62u, 0x63u, 0x64u, 0x65u, 0x66u, 0x67u,
		0x76u, 0x77u, 0x78u, 0x79u, 0x7Au, 0x7Bu, 0x7Cu, 0x7Du,
		0x9Au, 0x9Cu, 0x9Fu, 0xA2u,
		0xBCu, 0xBDu, 0xBEu, 0xBFu
	};
	for (unsigned i = 0u; i < (unsigned)(sizeof(reserved_cells) / sizeof(reserved_cells[0])); ++i) {
		stage0_u8 cell = reserved_cells[i];

		assert(stage0_sdam_byte_reserved(cell));
		assert(!stage0_sdam_stage_valid_offset(cell));
		if (cell > 0u)
			assert(!stage0_sdam_stage_valid_offset((stage0_u8)(cell - 1u)));
		io.base = cell;
		assert(!stage0_sdam_io_valid(&io));
		if (cell >= 7u) {
			io.base = (stage0_u8)(cell - 7u);
			assert(!stage0_sdam_io_valid(&io));
		}
	}
	/* Safe TB323FU bytes 0x68..0x71 must all be permitted */
	for (stage0_u8 r = 0x68u; r <= 0x71u; ++r)
		assert(!stage0_sdam_byte_reserved(r));

	/* Safe TB323FU offset 0x68..0x6F and stage 0x70..0x71 */
	io.base = BALDUR_SDAM_OFFSET;
	assert(stage0_sdam_io_valid(&io));
	assert(stage0_sdam_stage_valid_offset(BALDUR_SDAM_STAGE_OFFSET));

	assert(stage0_sdam_request_write(&io, STAGE0_ID_ANDROID) == 0);
	assert(g_hw.sdam_regs[0x68] == STAGE0_ID_ANDROID);
	assert(g_hw.sdam_regs[0x69] == (uint8_t)~STAGE0_ID_ANDROID);
	assert(stage0_sdam_request_read(&io, &target) == 1 && target == STAGE0_ID_ANDROID);

	/* Corrupt complement byte -> ignored */
	g_hw.sdam_regs[0x69] ^= 0x01u;
	assert(stage0_sdam_request_read(&io, &target) == 0 && target == STAGE0_ID_NONE);

	/* Clear restores 0,0 */
	assert(stage0_sdam_request_clear(&io) == 1);
	assert(g_hw.sdam_regs[0x68] == 0u && g_hw.sdam_regs[0x69] == 0u);

	/* Guard counters */
	stage0_guard_zero(&g);
	g.launcher = 1u;
	g.boot_bin = 2u;
	g.macos = 3u;
	g.linux_os = 4u;
	assert(stage0_sdam_guard_write(&io, &g) == 0);
	stage0_guard_zero(&g);
	assert(stage0_sdam_guard_read(&io, &g) == 1);
	assert(g.launcher == 1u && g.boot_bin == 2u && g.macos == 3u && g.linux_os == 4u);
	assert(stage0_sdam_guard_clear(&io) == 0);
	assert(stage0_sdam_guard_read(&io, &g) == 0);

	/* Boot stage rotation */
	assert(stage0_sdam_stage_write(&io, BALDUR_SDAM_STAGE_OFFSET, STAGE0_BOOT_STAGE_STAGE0) == 0);
	assert(stage0_sdam_stage_write(&io, BALDUR_SDAM_STAGE_OFFSET, STAGE0_BOOT_STAGE_UEFI) == 0);
	assert(stage0_sdam_stage_read(&io, BALDUR_SDAM_STAGE_OFFSET, &cur, &prev) == 0);
	assert(cur == STAGE0_BOOT_STAGE_UEFI && prev == STAGE0_BOOT_STAGE_NONE);
	assert(stage0_sdam_stage_write(&io, BALDUR_SDAM_STAGE_OFFSET, STAGE0_BOOT_STAGE_STAGE0) == 0);
	assert(stage0_sdam_stage_read(&io, BALDUR_SDAM_STAGE_OFFSET, &cur, &prev) == 0);
	assert(cur == STAGE0_BOOT_STAGE_STAGE0 && prev == STAGE0_BOOT_STAGE_UEFI);

	/* Foreign stage byte refuses overwrite */
	g_hw.sdam_regs[BALDUR_SDAM_STAGE_OFFSET] = 0x5Au;
	assert(stage0_sdam_stage_write(&io, BALDUR_SDAM_STAGE_OFFSET, STAGE0_BOOT_STAGE_STAGE0) != 0);

	/* Mailbox write, consume, second consume fails, tamper detection */
	stage0_record_zero(&rec);
	rec.flags = STAGE0_HF_FORCE_MENU | STAGE0_HF_HAVE_ANDROID;
	rec.target = STAGE0_ID_MENU;
	rec.keys = STAGE0_KEY_VOL_UP;
	stage0_handoff_write(g_hw.mailbox, &rec);

	struct stage0_record out;
	assert(stage0_handoff_consume(g_hw.mailbox, &out) == 1);
	assert(out.flags == (STAGE0_HF_FORCE_MENU | STAGE0_HF_HAVE_ANDROID));
	assert(out.target == STAGE0_ID_MENU && out.keys == STAGE0_KEY_VOL_UP);
	/* Second consume must fail (magic was cleared) */
	assert(stage0_handoff_consume(g_hw.mailbox, &out) == 0);

	/* Tampered payload fails CRC */
	stage0_handoff_write(g_hw.mailbox, &rec);
	g_hw.mailbox[STAGE0_HANDOFF_OFFSET + 24] ^= 0x01u;
	assert(stage0_handoff_consume(g_hw.mailbox, &out) == 0);
}

static void test_stage0_main_scenarios(void)
{
	uint8_t fdt[1024];
	struct stage0_meta m;
	struct stage0_record rec;
	int dest;

	/* 1. Default normal boot -> UEFI (macOS), 0 ms debounce wait, handoff written */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	dest = stage0_main(fdt, &m);
	assert(dest == 1);
	assert(g_hw.wait_us_calls == 0u);
	assert(g_hw.sdam_regs[BALDUR_SDAM_STAGE_OFFSET] == STAGE0_BOOT_STAGE_STAGE0);
	assert(stage0_handoff_consume(g_hw.mailbox, &rec) == 1);
	assert(rec.target == STAGE0_ID_NONE);
	assert(rec.flags == STAGE0_HF_HAVE_ANDROID);
	assert(rec.keys == 0u);

	/* 2. Charger mode -> immediate pass-through to Android without touching SDAM or mailbox */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.mode=charger");
	dest = stage0_main(fdt, &m);
	assert(dest == 0);
	assert(g_hw.sdam_regs[BALDUR_SDAM_STAGE_OFFSET] == 0u);
	assert(stage0_handoff_consume(g_hw.mailbox, &rec) == 0);

	/* 3. Recovery mode -> immediate pass-through to Android */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.mode=recovery");
	dest = stage0_main(fdt, &m);
	assert(dest == 0);
	assert(g_hw.sdam_regs[BALDUR_SDAM_STAGE_OFFSET] == 0u);

	/* 4. Invalid FDT -> immediate pass-through to Android */
	init_tb323fu_hw(&m);
	memset(fdt, 0, sizeof(fdt));
	dest = stage0_main(fdt, &m);
	assert(dest == 0);
	assert(g_hw.sdam_regs[BALDUR_SDAM_STAGE_OFFSET] == 0u);

	/* 5. SDAM2 one-shot Android -> clears 0x68..0x69 and jumps to Android */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	g_hw.sdam_regs[0x68] = STAGE0_ID_ANDROID;
	g_hw.sdam_regs[0x69] = (uint8_t)~STAGE0_ID_ANDROID;
	dest = stage0_main(fdt, &m);
	assert(dest == 0);
	assert(g_hw.sdam_regs[0x68] == 0u && g_hw.sdam_regs[0x69] == 0u);

	/* 6. SDAM2 one-shot Android clear failure -> falls back safely to UEFI with CLEAR_ERR */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	g_hw.sdam_regs[0x68] = STAGE0_ID_ANDROID;
	g_hw.sdam_regs[0x69] = (uint8_t)~STAGE0_ID_ANDROID;
	g_hw.sdam_write_fail = 1;
	dest = stage0_main(fdt, &m);
	assert(dest == 1);
	assert(stage0_handoff_consume(g_hw.mailbox, &rec) == 1);
	assert((rec.flags & STAGE0_HF_REQ_CLEAR_ERR) != 0u);
	assert(rec.request_target == STAGE0_ID_ANDROID);
	assert(rec.target == STAGE0_ID_NONE);

	/* 7. SDAM2 one-shot Menu -> UEFI with STAGE0_HF_FORCE_MENU | STAGE0_HF_REQ_CLEARED */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	g_hw.sdam_regs[0x68] = STAGE0_ID_MENU;
	g_hw.sdam_regs[0x69] = (uint8_t)~STAGE0_ID_MENU;
	dest = stage0_main(fdt, &m);
	assert(dest == 1);
	assert(g_hw.sdam_regs[0x68] == 0u && g_hw.sdam_regs[0x69] == 0u);
	assert(stage0_handoff_consume(g_hw.mailbox, &rec) == 1);
	assert(rec.target == STAGE0_ID_MENU);
	assert((rec.flags & (STAGE0_HF_FORCE_MENU | STAGE0_HF_REQ_CLEARED)) ==
	       (STAGE0_HF_FORCE_MENU | STAGE0_HF_REQ_CLEARED));

	/* 8. TLMM GPIO 101 Vol Up held (active-low = 0) across 15 ms debounce -> FORCE_MENU */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	g_hw.tlmm_io = 0u; /* pressed */
	dest = stage0_main(fdt, &m);
	assert(dest == 1);
	assert(g_hw.wait_us_total == 15000u);
	assert(stage0_handoff_consume(g_hw.mailbox, &rec) == 1);
	assert(rec.keys == STAGE0_KEY_VOL_UP);
	assert((rec.flags & STAGE0_HF_FORCE_MENU) != 0u);

	/* 9. TLMM GPIO 101 bounce (pressed initially, released on sample 2) -> NO FORCE_MENU */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	g_hw.tlmm_io_seq[0] = 0u;
	g_hw.tlmm_io_seq[1] = 1u;
	dest = stage0_main(fdt, &m);
	assert(dest == 1);
	assert(stage0_handoff_consume(g_hw.mailbox, &rec) == 1);
	assert((rec.flags & STAGE0_HF_FORCE_MENU) == 0u);

	/* 10. TLMM GPIO 101 in non-input mode (OE=1) -> ignored even if IN_OUT bit 0 == 0 */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	g_hw.tlmm_cfg = 0x200u; /* OE=1 */
	g_hw.tlmm_io = 0u;
	dest = stage0_main(fdt, &m);
	assert(dest == 1);
	assert(stage0_handoff_consume(g_hw.mailbox, &rec) == 1);
	assert(rec.keys == 0u && (rec.flags & STAGE0_HF_FORCE_MENU) == 0u);

	/* 11. PMK8850 PON Vol Down (bit 6 = 0x40 active-high) -> FORCE_MENU */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	g_hw.pon_regs[PMIC_INT_RT_STS] = BALDUR_PON_VOL_DOWN_BIT;
	dest = stage0_main(fdt, &m);
	assert(dest == 1);
	assert(g_hw.wait_us_total == 15000u);
	assert(stage0_handoff_consume(g_hw.mailbox, &rec) == 1);
	assert(rec.keys == STAGE0_KEY_VOL_DOWN);
	assert((rec.flags & STAGE0_HF_FORCE_MENU) != 0u);

	/* 12. Wrong SDAM PERPH_TYPE (!= 0x2E) -> SDAM refused, normal UEFI boot */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	g_hw.sdam_regs[BALDUR_SDAM_PERPH_TYPE_REG] = 0x10u;
	g_hw.sdam_regs[0x68] = STAGE0_ID_ANDROID;
	g_hw.sdam_regs[0x69] = (uint8_t)~STAGE0_ID_ANDROID;
	dest = stage0_main(fdt, &m);
	assert(dest == 1); /* Ignored unverified SDAM, did not touch it */
	assert(g_hw.sdam_regs[0x68] == STAGE0_ID_ANDROID);

	/* 13. Non-v8 SPMI version (< 0x80000000) -> SPMI skipped, TLMM GPIO 101 still works! */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	g_hw.spmi_version = 0x70000000u;
	g_hw.tlmm_io = 0u;
	dest = stage0_main(fdt, &m);
	assert(dest == 1);
	assert(stage0_handoff_consume(g_hw.mailbox, &rec) == 1);
	assert(rec.keys == STAGE0_KEY_VOL_UP && (rec.flags & STAGE0_HF_FORCE_MENU) != 0u);

	/* 14. Dual-window check: CHNLS window reports wrong PERPH_TYPE -> SDAM refused */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	g_hw.chnl_perph_type_override = 0x10;
	g_hw.sdam_regs[0x68] = STAGE0_ID_ANDROID;
	g_hw.sdam_regs[0x69] = (uint8_t)~STAGE0_ID_ANDROID;
	dest = stage0_main(fdt, &m);
	assert(dest == 1);
	assert(g_hw.sdam_regs[0x68] == STAGE0_ID_ANDROID);
	assert(g_hw.sdam_regs[BALDUR_SDAM_STAGE_OFFSET] == 0u);

	/* 15. SDAM_SIZE (0x44) < 2 (32 B payload, 0x40..0x5F) -> SDAM refused */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	g_hw.sdam_regs[BALDUR_SDAM_SIZE_REG] = 1u;
	g_hw.sdam_regs[0x68] = STAGE0_ID_ANDROID;
	g_hw.sdam_regs[0x69] = (uint8_t)~STAGE0_ID_ANDROID;
	dest = stage0_main(fdt, &m);
	assert(dest == 1);
	assert(g_hw.sdam_regs[0x68] == STAGE0_ID_ANDROID);
	assert(g_hw.sdam_regs[BALDUR_SDAM_STAGE_OFFSET] == 0u);

	/* 16. SDAM_SIZE (0x44) == 2 (64 B payload, 0x40..0x7F >= 0x72) -> SDAM accepted */
	init_tb323fu_hw(&m);
	build_fdt(fdt, sizeof(fdt), "androidboot.slot_suffix=_a");
	g_hw.sdam_regs[BALDUR_SDAM_SIZE_REG] = 2u;
	dest = stage0_main(fdt, &m);
	assert(dest == 1);
	assert(g_hw.sdam_regs[BALDUR_SDAM_STAGE_OFFSET] == STAGE0_BOOT_STAGE_STAGE0);
}

int main(void)
{
	test_fdt_classification();
	test_sdam_and_handoff();
	test_stage0_main_scenarios();
	printf("test_stage0: ALL TESTS PASSED\n");
	return 0;
}
