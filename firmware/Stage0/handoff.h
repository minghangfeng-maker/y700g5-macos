/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P)
 * Stage 0 pre-OS boot selector, PMIC SDAM2 cross-reset mailbox, and DRAM handoff.
 *
 * Adapted from onepluspad-2pro-macos/boot/stage0/handoff.h for SM8850P SPMI v8
 * (qcom,canoe-spmi-pmic-arb), PMK8850 SDAM2 safe offsets 0x68..0x71 (never 0x50),
 * SoC TLMM GPIO 101 Volume Up, and DRAM handoff mailbox at 0xC68FF000 (+0x40).
 *
 *   - PMIC SDAM2 (pmk8850@0/sdam@7100, bus 0, SID 0, PPID 0x071, PERPH_TYPE 0x2E):
 *       0x68..0x69 (+0..+1): one-shot request [target, ~target] (1=Android, 2=macOS,
 *                            3=Linux, 4=Menu; 0,0 = none; cleared by Stage 0).
 *       0x6A..0x6B (+2..+3): launcher attempt counter [launcher, ~launcher] (0..15).
 *       0x6C..0x6D (+4..+5): macOS & BOOT.BIN attempts [((boot_bin&0xF)<<4)|(macos&0xF), ~val].
 *       0x6E..0x6F (+6..+7): Linux attempt counter [linux_os, ~linux_os] (0..15).
 *       0x70..0x71         : 2-byte boot-stage marker [current, previous].
 *     Unpaired bytes (val ^ inv != 0xFF) are ignored and treated as absent/zero.
 *   - One 4 KiB DRAM mailbox page at 0xC68FF000 (carved from top of FD_Reserved):
 *       +0x40 (0xC68FF040): 64-byte same-boot Stage 0 -> UEFI handoff record
 *       (STAGE0_HANDOFF_MAGIC, IEEE CRC-32 sealed, consumed and magic-cleared by UEFI).
 *   - Freestanding C11 / C++17 with zero external header dependencies so Stage 0,
 *     EDK II, XNU kexts, and host tests compile the exact same definitions.
 */
#ifndef BOOT_STAGE0_HANDOFF_H
#define BOOT_STAGE0_HANDOFF_H

#ifdef __cplusplus
extern "C" {
#endif

#ifdef __UINT8_TYPE__
typedef __UINT8_TYPE__   stage0_u8;
typedef __UINT16_TYPE__  stage0_u16;
typedef __UINT32_TYPE__  stage0_u32;
typedef __UINT64_TYPE__  stage0_u64;
#else
typedef unsigned char      stage0_u8;
typedef unsigned short     stage0_u16;
typedef unsigned int       stage0_u32;
typedef unsigned long long stage0_u64;
#endif

/* ---- Verified TB323FU SM8850P Hardware Constants ---- */

#define BALDUR_SPMI_CORE_BASE       0x0C400000ULL
#define BALDUR_SPMI_CHNL_MAP_BASE   0x0C403000ULL
#define BALDUR_SPMI_CHNL_OWNER_BASE 0x0C42A000ULL
#define BALDUR_SPMI_OBSRVR_BASE     0x0C4C0000ULL
#define BALDUR_SPMI_OBSRVR_STRIDE   0x20UL
#define BALDUR_SPMI_CHNLS_BASE      0x0C900000ULL
#define BALDUR_SPMI_CHNLS_STRIDE    0x200UL
#define BALDUR_SPMI_MAX_APIDS       8192u

#define BALDUR_TLMM_VOL_UP_BASE     0x0F165000ULL /* SoC TLMM GPIO 101 */
#define BALDUR_STAGE0_MAILBOX_BASE  0xC68FF000ULL
#define BALDUR_SPLASH_BASE          0xFC800000ULL
#define BALDUR_SPLASH_SIZE          0x02B00000ULL

#define BALDUR_PON_PPID             0x013u
#define BALDUR_PON_POWER_BIT        0x80u
#define BALDUR_PON_VOL_DOWN_BIT     0x40u

#define BALDUR_SDAM_PPID            0x071u
#define BALDUR_SDAM_PERPH_TYPE_REG  0x04u
#define BALDUR_SDAM_PERPH_TYPE_VAL  0x2Eu
#define BALDUR_SDAM_SIZE_REG        0x44u
#define BALDUR_SDAM_MIN_SIZE_REG    2u    /* >= 64 B payload covering 0x40..0x7F (0x40 + size_reg*32 >= 0x72) */
#define BALDUR_SDAM_OFFSET          0x68u /* 0x68..0x6F; NEVER touch Canoe DT reserved cells (e.g. 0x50) */
#define BALDUR_SDAM_STAGE_OFFSET    0x70u /* 0x70..0x71 */

/* ---- Boot target identifiers ---- */

enum stage0_id {
	STAGE0_ID_NONE    = 0u, /* handoff only: no override, UEFI follows ESP menu config */
	STAGE0_ID_ANDROID = 1u, /* boot Android via ABL */
	STAGE0_ID_MACOS   = 2u, /* boot macOS via UEFI */
	STAGE0_ID_LINUX   = 3u, /* boot Linux via UEFI */
	STAGE0_ID_MENU    = 4u  /* show the UEFI boot menu */
};

static inline int stage0_id_is_request_target(unsigned id)
{
	return id >= STAGE0_ID_ANDROID && id <= STAGE0_ID_MENU;
}

/* ---- Installed-OS bitmap ---- */

#define STAGE0_OS_BIT(id)      (1u << (unsigned)(id))
#define STAGE0_OS_ANDROID      STAGE0_OS_BIT(STAGE0_ID_ANDROID)
#define STAGE0_OS_MACOS        STAGE0_OS_BIT(STAGE0_ID_MACOS)
#define STAGE0_OS_LINUX        STAGE0_OS_BIT(STAGE0_ID_LINUX)
#define STAGE0_OS_ALL_MASK     (STAGE0_OS_ANDROID | STAGE0_OS_MACOS | STAGE0_OS_LINUX)

static inline int stage0_id_is_os(unsigned id)
{
	return id == STAGE0_ID_ANDROID || id == STAGE0_ID_MACOS || id == STAGE0_ID_LINUX;
}

static inline int stage0_os_installed(stage0_u32 mask, unsigned id)
{
	return stage0_id_is_os(id) && ((mask & STAGE0_OS_BIT(id)) != 0u);
}

/* ---- PMIC SDAM2 cross-reset layout (+0 request, +2..+7 guard) ---- */

#define STAGE0_SDAM_BYTES           8u
#define STAGE0_SDAM_REQ_OFFSET      0u
#define STAGE0_SDAM_GUARD_OFFSET    2u
#define STAGE0_SDAM_GUARD_BYTES     6u
#define STAGE0_SDAM_LAUNCHER_OFFSET 2u
#define STAGE0_SDAM_MACOS_OFFSET    4u
#define STAGE0_SDAM_LINUX_OFFSET    6u
#define STAGE0_SDAM_MIN_OFFSET      0x40u
#define STAGE0_SDAM_MAX_END         0x80u

/* ---- PMIC SDAM2 2-byte boot-stage marker (+0 current, +1 previous) ---- */

#define STAGE0_SDAM_STAGE_BYTES     2u

enum stage0_boot_stage {
	STAGE0_BOOT_STAGE_NONE       = 0x00u,
	STAGE0_BOOT_STAGE_STAGE0     = 0xB1u,
	STAGE0_BOOT_STAGE_UEFI       = 0xB2u,
	STAGE0_BOOT_STAGE_DARWINBOOT = 0xB3u,
	STAGE0_BOOT_STAGE_XNU        = 0xB4u
};

static inline int stage0_boot_stage_is_ours(stage0_u8 val)
{
	return val >= STAGE0_BOOT_STAGE_STAGE0 && val <= STAGE0_BOOT_STAGE_XNU;
}

/*
 * Complete stock SM8850P (Canoe) / TB323FU PMK8850 SDAM2 reserved-cell exclusion.
 * Rejects PMIC metadata registers and all stock Canoe DT nvmem cells:
 *   0x40..0x44, 0x48, 0x49, 0x4E, 0x50, 0x58, 0x59, 0x5A..0x67,
 *   0x76..0x7D, 0x9A, 0x9C, 0x9F, 0xA2, 0xBC..0xBF.
 * TB323FU Stage 0 uses only 0x68..0x6F (request/guard) and 0x70..0x71 (stage).
 */
static inline int stage0_sdam_byte_reserved(stage0_u8 reg)
{
	if (reg < 0x45u)
		return 1;
	if (reg == 0x48u || reg == 0x49u || reg == 0x4Eu || reg == 0x50u)
		return 1;
	if (reg >= 0x58u && reg <= 0x67u)
		return 1;
	if (reg >= 0x76u && reg <= 0x7Du)
		return 1;
	if (reg == 0x9Au || reg == 0x9Cu || reg == 0x9Fu || reg == 0xA2u)
		return 1;
	if (reg >= 0xBCu && reg <= 0xBFu)
		return 1;
	return 0;
}

static inline int stage0_sdam_range_valid(stage0_u8 base, unsigned len)
{
	unsigned i;

	if (len == 0u || base < 0x45u || ((unsigned)base + len) > STAGE0_SDAM_MAX_END)
		return 0;
	for (i = 0u; i < len; ++i) {
		if (stage0_sdam_byte_reserved((stage0_u8)(base + i)))
			return 0;
	}
	return 1;
}

static inline int stage0_sdam_stage_valid_offset(stage0_u8 reg)
{
	return stage0_sdam_range_valid(reg, STAGE0_SDAM_STAGE_BYTES);
}

static inline const char *stage0_boot_stage_name(stage0_u8 val)
{
	switch (val) {
	case STAGE0_BOOT_STAGE_NONE:
		return "none";
	case STAGE0_BOOT_STAGE_STAGE0:
		return "stage0";
	case STAGE0_BOOT_STAGE_UEFI:
		return "uefi";
	case STAGE0_BOOT_STAGE_DARWINBOOT:
		return "darwinboot";
	case STAGE0_BOOT_STAGE_XNU:
		return "xnu";
	default:
		return "foreign";
	}
}

/* Attempt counter slots in `attempts[4]` and pause/fallback thresholds. */
#define STAGE0_ATTEMPT_BOOT_BIN 0u
#define STAGE0_MAX_ATTEMPTS     2u
#define STAGE0_ATTEMPT_CAP      15u

/* ---- 4 KiB same-boot DRAM handoff page (+0x40) ---- */

#define STAGE0_MAILBOX_BYTES    4096u
#define STAGE0_HANDOFF_OFFSET   0x40u
#define STAGE0_MAILBOX_USED     0x80u

#define STAGE0_HANDOFF_MAGIC    0x4F48304547415453ULL /* "STAGE0HO" little-endian */
#define STAGE0_RECORD_VERSION   1u
#define STAGE0_RECORD_BYTES     64u
#define STAGE0_RECORD_BODY      60u

#define STAGE0_HANDOFF_VERSION  STAGE0_RECORD_VERSION
#define STAGE0_HANDOFF_BYTES    STAGE0_RECORD_BYTES
#define STAGE0_HANDOFF_BODY     STAGE0_RECORD_BODY

/* Debounced hardware key state bits in `keys`. */
#define STAGE0_KEY_VOL_UP       0x01u
#define STAGE0_KEY_VOL_DOWN     0x02u
#define STAGE0_KEY_POWER        0x04u
#define STAGE0_KEY_VOL_MASK     (STAGE0_KEY_VOL_UP | STAGE0_KEY_VOL_DOWN)

/* Boot mode observed in ABL /chosen/bootargs (`boot_mode`). */
#define STAGE0_MODE_NORMAL      0u
#define STAGE0_MODE_CHARGER     1u
#define STAGE0_MODE_RECOVERY    2u
#define STAGE0_MODE_INVALID     3u

/* Handoff status flags in `flags`. */
#define STAGE0_HF_REQ_CLEARED   0x01u /* valid one-shot request cleared & verified 0 */
#define STAGE0_HF_REQ_CLEAR_ERR 0x02u /* clearing one-shot failed; fell back to default */
#define STAGE0_HF_FORCE_MENU    0x04u /* UEFI must display the boot menu */
#define STAGE0_HF_HAVE_ANDROID  0x08u /* boot_a carries an Android kernel */
#define STAGE0_HF_ALL_MASK      0x0Fu

/*
 * Same-boot Stage 0 -> UEFI handoff record (+0x40 in DRAM mailbox_base, 16
 * naturally aligned 32-bit words for MMU-off Device-nGnRnE stores).
 */
struct stage0_record {
	stage0_u64 magic;          /*  0: STAGE0_HANDOFF_MAGIC (written last) */
	stage0_u32 version;        /*  8: STAGE0_RECORD_VERSION */
	stage0_u32 flags;          /* 12: STAGE0_HF_* */
	stage0_u32 request_target; /* 16: request target read by Stage 0 (0 or 1..4) */
	stage0_u32 target;         /* 20: enum stage0_id (0..4) */
	stage0_u32 keys;           /* 24: debounced STAGE0_KEY_* bitmask */
	stage0_u32 boot_mode;      /* 28: STAGE0_MODE_* */
	stage0_u32 attempts[4];    /* 32: per-entry attempt counters ([0]=BOOT.BIN, [2]=macOS, [3]=Linux) */
	stage0_u32 reserved[3];    /* 48: must be 0 */
	stage0_u32 checksum;       /* 60: IEEE 802.3 CRC-32 over bytes 0..59 */
};

typedef char stage0_record_size_check[(sizeof(struct stage0_record) == STAGE0_RECORD_BYTES) ? 1 : -1];

struct stage0_guard {
	stage0_u8 launcher;
	stage0_u8 boot_bin;
	stage0_u8 macos;
	stage0_u8 linux_os;
};

#if defined(__GNUC__) || defined(__clang__)
typedef stage0_u32 stage0_word_a __attribute__((__may_alias__));
#else
typedef stage0_u32 stage0_word_a;
#endif

static inline void stage0_mb(void)
{
#if defined(__aarch64__) && !defined(STAGE0_HOST_TEST)
	__asm__ volatile("dsb sy" ::: "memory");
#elif defined(__GNUC__) || defined(__clang__)
	__sync_synchronize();
#endif
}

static inline void stage0_record_zero(struct stage0_record *r)
{
	stage0_word_a *words = (stage0_word_a *)r;
	unsigned i;

	for (i = 0u; i < STAGE0_RECORD_BYTES / 4u; ++i) {
		words[i] = 0u;
#if defined(__GNUC__) || defined(__clang__)
		__asm__ volatile("" ::: "memory");
#endif
	}
}

static inline void stage0_guard_zero(struct stage0_guard *g)
{
	if (!g)
		return;
	g->launcher = 0u;
	g->boot_bin = 0u;
	g->macos = 0u;
	g->linux_os = 0u;
}

static inline volatile void *stage0_handoff_slot(volatile void *mailbox_base)
{
	return mailbox_base
		? (volatile void *)((volatile stage0_u8 *)mailbox_base + STAGE0_HANDOFF_OFFSET)
		: (volatile void *)0;
}

static inline stage0_u8 stage0_sat_inc_u8(stage0_u8 value)
{
	return value < STAGE0_ATTEMPT_CAP ? (stage0_u8)(value + 1u) : (stage0_u8)STAGE0_ATTEMPT_CAP;
}

/* ---- Value + complement pair encoding for PMIC SDAM2 ---- */

static inline int stage0_pair_decode(stage0_u8 val, stage0_u8 inv, stage0_u8 *out)
{
	if ((stage0_u8)(val ^ inv) == 0xFFu) {
		if (out)
			*out = val;
		return 1;
	}
	if (out)
		*out = 0u;
	return 0;
}

static inline void stage0_pair_encode(stage0_u8 val, stage0_u8 out[2])
{
	out[0] = val;
	out[1] = (stage0_u8)~val;
}

static inline int stage0_sdam_decode_request(const stage0_u8 pair[2], unsigned *target_out)
{
	stage0_u8 val = 0u;

	if (target_out)
		*target_out = STAGE0_ID_NONE;
	if (!pair || !target_out)
		return 0;
	if (!stage0_pair_decode(pair[0], pair[1], &val))
		return 0;
	if (!stage0_id_is_request_target(val))
		return 0;
	*target_out = val;
	return 1;
}

static inline int stage0_sdam_decode_guard(
	const stage0_u8 raw[STAGE0_SDAM_GUARD_BYTES],
	struct stage0_guard *out)
{
	stage0_u8 v = 0u;

	if (!out)
		return 0;
	stage0_guard_zero(out);
	if (!raw)
		return 0;
	if (stage0_pair_decode(raw[0], raw[1], &v) && v <= STAGE0_ATTEMPT_CAP)
		out->launcher = v;
	if (stage0_pair_decode(raw[2], raw[3], &v)) {
		out->macos = (stage0_u8)(v & 0x0Fu);
		out->boot_bin = (stage0_u8)((v >> 4) & 0x0Fu);
	}
	if (stage0_pair_decode(raw[4], raw[5], &v) && v <= STAGE0_ATTEMPT_CAP)
		out->linux_os = v;
	return (out->launcher || out->boot_bin || out->macos || out->linux_os) ? 1 : 0;
}

static inline void stage0_sdam_encode_guard(
	const struct stage0_guard *g,
	stage0_u8 raw[STAGE0_SDAM_GUARD_BYTES])
{
	stage0_u8 launcher, macos, boot_bin, linux_os, packed;

	if (!raw)
		return;
	launcher = g && g->launcher <= STAGE0_ATTEMPT_CAP ? g->launcher : (g ? (stage0_u8)STAGE0_ATTEMPT_CAP : 0u);
	boot_bin = g && g->boot_bin <= STAGE0_ATTEMPT_CAP ? g->boot_bin : (g ? (stage0_u8)STAGE0_ATTEMPT_CAP : 0u);
	macos = g && g->macos <= STAGE0_ATTEMPT_CAP ? g->macos : (g ? (stage0_u8)STAGE0_ATTEMPT_CAP : 0u);
	linux_os = g && g->linux_os <= STAGE0_ATTEMPT_CAP ? g->linux_os : (g ? (stage0_u8)STAGE0_ATTEMPT_CAP : 0u);
	packed = (stage0_u8)(((boot_bin & 0x0Fu) << 4) | (macos & 0x0Fu));

	if (launcher == 0u) {
		raw[0] = 0u;
		raw[1] = 0u;
	} else {
		stage0_pair_encode(launcher, &raw[0]);
	}
	if (packed == 0u) {
		raw[2] = 0u;
		raw[3] = 0u;
	} else {
		stage0_pair_encode(packed, &raw[2]);
	}
	if (linux_os == 0u) {
		raw[4] = 0u;
		raw[5] = 0u;
	} else {
		stage0_pair_encode(linux_os, &raw[4]);
	}
}

typedef int (*stage0_sdam_read_fn)(void *ctx, stage0_u8 reg, stage0_u8 *val);
typedef int (*stage0_sdam_write_fn)(void *ctx, stage0_u8 reg, stage0_u8 val);

struct stage0_sdam_io {
	stage0_sdam_read_fn  read8;
	stage0_sdam_write_fn write8;
	void                *ctx;
	stage0_u8            base;
};

static inline int stage0_sdam_io_valid(const struct stage0_sdam_io *io)
{
	if (!io)
		return 0;
	return stage0_sdam_range_valid(io->base, STAGE0_SDAM_BYTES);
}

static inline int stage0_sdam_write_pair(
	const struct stage0_sdam_io *io,
	stage0_u8 rel,
	stage0_u8 val,
	int clear_when_zero)
{
	stage0_u8 reg0, reg1, b0, b1;

	if (!stage0_sdam_io_valid(io) || !io->write8 || rel + 1u >= STAGE0_SDAM_BYTES)
		return -1;
	reg0 = (stage0_u8)(io->base + rel);
	reg1 = (stage0_u8)(reg0 + 1u);
	if (clear_when_zero && val == 0u) {
		/* Zero value byte first so a torn clear is never paired (0 ^ ~old != 0xFF). */
		b0 = 0u;
		b1 = 0u;
		if (io->write8(io->ctx, reg0, b0) != 0 || io->write8(io->ctx, reg1, b1) != 0)
			return -1;
	} else {
		/* Write complement byte first so a torn write from 0,0 or old,~old is never paired. */
		b0 = val;
		b1 = (stage0_u8)~val;
		if (io->write8(io->ctx, reg1, b1) != 0 || io->write8(io->ctx, reg0, b0) != 0)
			return -1;
	}
	if (io->read8) {
		stage0_u8 rb0 = (stage0_u8)~b0, rb1 = (stage0_u8)~b1;

		if (io->read8(io->ctx, reg0, &rb0) != 0 || io->read8(io->ctx, reg1, &rb1) != 0)
			return -1;
		if (rb0 != b0 || rb1 != b1)
			return -1;
	}
	return 0;
}

static inline int stage0_sdam_request_read(const struct stage0_sdam_io *io, unsigned *target_out)
{
	stage0_u8 pair[2] = { 0u, 0u };

	if (target_out)
		*target_out = STAGE0_ID_NONE;
	if (!stage0_sdam_io_valid(io) || !io->read8 || !target_out)
		return 0;
	if (io->read8(io->ctx, (stage0_u8)(io->base + STAGE0_SDAM_REQ_OFFSET), &pair[0]) != 0 ||
	    io->read8(io->ctx, (stage0_u8)(io->base + STAGE0_SDAM_REQ_OFFSET + 1u), &pair[1]) != 0)
		return 0;
	return stage0_sdam_decode_request(pair, target_out);
}

static inline int stage0_sdam_request_write(const struct stage0_sdam_io *io, unsigned target)
{
	if (!stage0_id_is_request_target(target))
		return -1;
	return stage0_sdam_write_pair(io, STAGE0_SDAM_REQ_OFFSET, (stage0_u8)target, 0);
}

static inline int stage0_sdam_request_clear(const struct stage0_sdam_io *io)
{
	return stage0_sdam_write_pair(io, STAGE0_SDAM_REQ_OFFSET, 0u, 1) == 0 ? 1 : 0;
}

static inline int stage0_sdam_guard_read(const struct stage0_sdam_io *io, struct stage0_guard *out)
{
	stage0_u8 raw[STAGE0_SDAM_GUARD_BYTES];
	unsigned i;

	if (!out)
		return 0;
	stage0_guard_zero(out);
	if (!stage0_sdam_io_valid(io) || !io->read8)
		return 0;
	for (i = 0u; i < STAGE0_SDAM_GUARD_BYTES; ++i) {
		if (io->read8(io->ctx, (stage0_u8)(io->base + STAGE0_SDAM_GUARD_OFFSET + i), &raw[i]) != 0) {
			stage0_guard_zero(out);
			return 0;
		}
	}
	return stage0_sdam_decode_guard(raw, out);
}

static inline int stage0_sdam_guard_write(const struct stage0_sdam_io *io, const struct stage0_guard *g)
{
	stage0_u8 raw[STAGE0_SDAM_GUARD_BYTES];

	if (!stage0_sdam_io_valid(io) || !g)
		return -1;
	stage0_sdam_encode_guard(g, raw);
	if (stage0_sdam_write_pair(io, STAGE0_SDAM_LAUNCHER_OFFSET, raw[0], 1) != 0)
		return -1;
	if (stage0_sdam_write_pair(io, STAGE0_SDAM_MACOS_OFFSET, raw[2], 1) != 0)
		return -1;
	if (stage0_sdam_write_pair(io, STAGE0_SDAM_LINUX_OFFSET, raw[4], 1) != 0)
		return -1;
	return 0;
}

static inline stage0_u8 stage0_sdam_guard_note_launcher(const struct stage0_sdam_io *io)
{
	struct stage0_guard g;
	stage0_u8 next;

	if (!stage0_sdam_io_valid(io))
		return 0u;
	(void)stage0_sdam_guard_read(io, &g);
	next = stage0_sat_inc_u8(g.launcher);
	if (stage0_sdam_write_pair(io, STAGE0_SDAM_LAUNCHER_OFFSET, next, 1) != 0)
		return 0u;
	return next;
}

static inline int stage0_sdam_guard_clear_launcher(const struct stage0_sdam_io *io)
{
	if (!stage0_sdam_io_valid(io))
		return -1;
	return stage0_sdam_write_pair(io, STAGE0_SDAM_LAUNCHER_OFFSET, 0u, 1);
}

static inline stage0_u8 stage0_sdam_guard_note_linux(const struct stage0_sdam_io *io)
{
	struct stage0_guard g;
	stage0_u8 next;

	if (!stage0_sdam_io_valid(io))
		return 0u;
	(void)stage0_sdam_guard_read(io, &g);
	next = stage0_sat_inc_u8(g.linux_os);
	if (stage0_sdam_write_pair(io, STAGE0_SDAM_LAUNCHER_OFFSET, 0u, 1) != 0)
		return 0u;
	if (stage0_sdam_write_pair(io, STAGE0_SDAM_LINUX_OFFSET, next, 1) != 0)
		return 0u;
	return next;
}

static inline int stage0_sdam_guard_clear(const struct stage0_sdam_io *io)
{
	if (!stage0_sdam_io_valid(io))
		return -1;
	if (stage0_sdam_write_pair(io, STAGE0_SDAM_LAUNCHER_OFFSET, 0u, 1) != 0)
		return -1;
	if (stage0_sdam_write_pair(io, STAGE0_SDAM_MACOS_OFFSET, 0u, 1) != 0)
		return -1;
	if (stage0_sdam_write_pair(io, STAGE0_SDAM_LINUX_OFFSET, 0u, 1) != 0)
		return -1;
	return 0;
}

static inline int stage0_sdam_stage_read(
	const struct stage0_sdam_io *io,
	stage0_u8 stage_offset,
	stage0_u8 *current_out,
	stage0_u8 *previous_out)
{
	if (current_out)
		*current_out = STAGE0_BOOT_STAGE_NONE;
	if (previous_out)
		*previous_out = STAGE0_BOOT_STAGE_NONE;
	if (!io || !io->read8 || !current_out || !previous_out ||
	    !stage0_sdam_stage_valid_offset(stage_offset))
		return -1;
	if (io->read8(io->ctx, stage_offset, current_out) != 0)
		return -1;
	if (io->read8(io->ctx, (stage0_u8)(stage_offset + 1u), previous_out) != 0)
		return -1;
	return 0;
}

static inline int stage0_sdam_stage_write(
	const struct stage0_sdam_io *io,
	stage0_u8 stage_offset,
	stage0_u8 stage)
{
	stage0_u8 cur = 0u, prev = 0u, rb = (stage0_u8)~stage;
	int rotate = 0;

	if (!io || !io->read8 || !io->write8 ||
	    !stage0_sdam_stage_valid_offset(stage_offset) ||
	    !stage0_boot_stage_is_ours(stage))
		return -1;
	if (io->read8(io->ctx, stage_offset, &cur) != 0 ||
	    io->read8(io->ctx, (stage0_u8)(stage_offset + 1u), &prev) != 0)
		return -1;
	if ((cur != STAGE0_BOOT_STAGE_NONE && !stage0_boot_stage_is_ours(cur)) ||
	    (prev != STAGE0_BOOT_STAGE_NONE && !stage0_boot_stage_is_ours(prev)))
		return -1;
	rotate = (stage == STAGE0_BOOT_STAGE_STAGE0) ||
	         (cur != STAGE0_BOOT_STAGE_NONE && stage < cur);
	if (rotate) {
		rb = (stage0_u8)~cur;
		if (io->write8(io->ctx, (stage0_u8)(stage_offset + 1u), cur) != 0)
			return -1;
		if (io->read8(io->ctx, (stage0_u8)(stage_offset + 1u), &rb) != 0 ||
		    rb != cur)
			return -1;
	}
	rb = (stage0_u8)~stage;
	if (io->write8(io->ctx, stage_offset, stage) != 0)
		return -1;
	if (io->read8(io->ctx, stage_offset, &rb) != 0 || rb != stage)
		return -1;
	return 0;
}

/* ---- CRC-32 and MMIO primitives for same-boot DRAM handoff (+0x40) ---- */

/* Table-free IEEE 802.3 CRC-32 (polynomial 0xEDB88320): emits no .rodata. */
static inline stage0_u32 stage0_crc32(const stage0_u8 *data, unsigned length)
{
	stage0_u32 crc = ~0u;
	unsigned i, bit;

	for (i = 0; i < length; ++i) {
		crc ^= data[i];
		for (bit = 0; bit < 8u; ++bit)
			crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
	}
	return ~crc;
}

static inline void stage0_record_seal(struct stage0_record *r, stage0_u64 magic)
{
	r->magic = magic;
	r->version = STAGE0_RECORD_VERSION;
	r->reserved[0] = 0u;
	r->reserved[1] = 0u;
	r->reserved[2] = 0u;
	r->checksum = stage0_crc32((const stage0_u8 *)r, STAGE0_RECORD_BODY);
}

static inline int stage0_record_valid(const struct stage0_record *r, stage0_u64 expected_magic)
{
	if (!r || expected_magic != STAGE0_HANDOFF_MAGIC)
		return 0;
	if (r->magic != expected_magic || r->version != STAGE0_RECORD_VERSION)
		return 0;
	if (r->reserved[0] || r->reserved[1] || r->reserved[2])
		return 0;
	if ((r->flags & ~STAGE0_HF_ALL_MASK) != 0u)
		return 0;
	if (r->request_target > STAGE0_ID_MENU || r->target > STAGE0_ID_MENU)
		return 0;
	if (r->boot_mode > STAGE0_MODE_INVALID)
		return 0;
	return stage0_crc32((const stage0_u8 *)r, STAGE0_RECORD_BODY) == r->checksum;
}

/*
 * Publish `r` to `slot` using 32-bit aligned volatile stores, clearing magic
 * first and writing magic last so an interrupted write is never mistaken for
 * a valid record.
 */
static inline void stage0_record_write_mmio(
	volatile void *slot,
	struct stage0_record *r,
	stage0_u64 magic)
{
	volatile stage0_u32 *dst = (volatile stage0_u32 *)slot;
	const stage0_word_a *src = (const stage0_word_a *)r;
	unsigned i;

	stage0_record_seal(r, magic);
	dst[0] = 0u;
	dst[1] = 0u;
	stage0_mb();
	for (i = 2u; i < STAGE0_RECORD_BYTES / 4u; ++i)
		dst[i] = src[i];
	stage0_mb();
	dst[0] = src[0];
	dst[1] = src[1];
	stage0_mb();
}

/*
 * Write a 64-byte Stage 0 -> UEFI handoff record at `mailbox_base + 0x40` with
 * magic written last.
 */
static inline void stage0_handoff_write(volatile void *mailbox_base, struct stage0_record *h)
{
	volatile void *slot = stage0_handoff_slot(mailbox_base);

	if (!slot || !h)
		return;
	stage0_record_write_mmio(slot, h, STAGE0_HANDOFF_MAGIC);
}

/*
 * Read, validate and consume a handoff record at `mailbox_base + 0x40`.
 * Returns 1 and zeroes magic at `+0x40` when valid; returns 0 without writing
 * when absent, stale or corrupt.
 */
static inline int stage0_handoff_consume(volatile void *mailbox_base, struct stage0_record *out)
{
	volatile stage0_u32 *slot = (volatile stage0_u32 *)stage0_handoff_slot(mailbox_base);
	stage0_word_a *dst = (stage0_word_a *)out;
	unsigned i;

	if (!slot || !out)
		return 0;
	stage0_record_zero(out);
	for (i = 0u; i < STAGE0_RECORD_BYTES / 4u; ++i)
		dst[i] = slot[i];
	if (!stage0_record_valid(out, STAGE0_HANDOFF_MAGIC))
		return 0;
	slot[0] = 0u;
	slot[1] = 0u;
	stage0_mb();
	return 1;
}

/* ---- Stage 0 pure decision state machine ---- */

enum stage0_dest {
	STAGE0_DEST_ANDROID = 0, /* hand off ABL state to embedded Android kernel */
	STAGE0_DEST_UEFI    = 1  /* jump to BootShim + board UEFI */
};

struct stage0_in {
	int      can_run;        /* 1 when entered at EL1 with MMU off */
	int      have_android;   /* 1 when boot_a carries an Android kernel */
	int      have_uefi;      /* 1 when boot_a carries BootShim + UEFI */
	unsigned boot_mode;      /* STAGE0_MODE_* from /chosen/bootargs */
	unsigned request_target; /* validated target from SDAM2 (1..4), or STAGE0_ID_NONE */
	unsigned keys;           /* debounced STAGE0_KEY_* bitmask */
};

struct stage0_out {
	enum stage0_dest dest;
	unsigned         target;
	int              clear_request;
	enum stage0_dest dest_if_clear_fails;
	unsigned         target_if_clear_fails;
};

/*
 * Decision order:
 *   1. Off-mode charging or recovery (or unreadable FDT): hand off to Android
 *      when Android is present; without Android, proceed normally to UEFI.
 *   2. Valid one-shot request in SDAM2 (target in 1..4): clear request and read
 *      back before jumping to target; if clear/read-back fails, go to default
 *      (UEFI). Invalid records are ignored and never cleared.
 *   3. Volume key held: enter UEFI and tell it to force-display the menu.
 *   4. Otherwise: enter UEFI if installed, else Android.
 */
static inline void stage0_decide(const struct stage0_in *in, struct stage0_out *out)
{
	enum stage0_dest def = in->have_uefi ? STAGE0_DEST_UEFI : STAGE0_DEST_ANDROID;

	out->dest = def;
	out->target = STAGE0_ID_NONE;
	out->clear_request = 0;
	out->dest_if_clear_fails = def;
	out->target_if_clear_fails = STAGE0_ID_NONE;

	if (!in->can_run) {
		out->dest = in->have_android ? STAGE0_DEST_ANDROID : STAGE0_DEST_UEFI;
		return;
	}

	if (in->boot_mode != STAGE0_MODE_NORMAL && in->have_android) {
		out->dest = STAGE0_DEST_ANDROID;
		return;
	}

	if (stage0_id_is_request_target(in->request_target)) {
		out->clear_request = 1;
		if (in->request_target == STAGE0_ID_ANDROID) {
			if (in->have_android) {
				out->dest = STAGE0_DEST_ANDROID;
				out->target = STAGE0_ID_ANDROID;
			} else {
				out->dest = STAGE0_DEST_UEFI;
				out->target = STAGE0_ID_NONE;
			}
		} else {
			if (in->have_uefi) {
				out->dest = STAGE0_DEST_UEFI;
				out->target = in->request_target;
			} else {
				out->dest = STAGE0_DEST_ANDROID;
				out->target = STAGE0_ID_NONE;
			}
		}
		return;
	}

	if ((in->keys & STAGE0_KEY_VOL_MASK) != 0u) {
		if (in->have_uefi) {
			out->dest = STAGE0_DEST_UEFI;
			out->target = STAGE0_ID_MENU;
		} else {
			out->dest = STAGE0_DEST_ANDROID;
			out->target = STAGE0_ID_NONE;
		}
		return;
	}

	out->dest = def;
	out->target = STAGE0_ID_NONE;
}

static inline stage0_u32 stage0_finalize_decision(
	const struct stage0_in *in,
	struct stage0_out *out,
	int clear_ok)
{
	stage0_u32 flags = 0u;

	if (in->have_android)
		flags |= STAGE0_HF_HAVE_ANDROID;
	if (out->clear_request) {
		if (clear_ok) {
			flags |= STAGE0_HF_REQ_CLEARED;
		} else {
			flags |= STAGE0_HF_REQ_CLEAR_ERR;
			out->dest = out->dest_if_clear_fails;
			out->target = out->target_if_clear_fails;
		}
	}
	if (out->target == STAGE0_ID_MENU)
		flags |= STAGE0_HF_FORCE_MENU;
	return flags;
}

/*
 * Emit the Stage 0 -> UEFI handoff record at `mailbox_base + 0x40`, carrying
 * `attempts` read from PMIC SDAM2.
 */
static inline void stage0_emit_handoff(
	volatile void *mailbox_base,
	const struct stage0_in *in,
	const struct stage0_out *out,
	stage0_u32 flags,
	const struct stage0_guard *guard)
{
	volatile void *slot = stage0_handoff_slot(mailbox_base);
	struct stage0_record h;

	if (!slot)
		return;
	stage0_record_zero(&h);
	if (guard) {
		h.attempts[STAGE0_ATTEMPT_BOOT_BIN] = (stage0_u32)guard->boot_bin;
		h.attempts[STAGE0_ID_MACOS] = (stage0_u32)guard->macos;
		h.attempts[STAGE0_ID_LINUX] = (stage0_u32)guard->linux_os;
	}
	h.flags = flags;
	h.request_target = stage0_id_is_request_target(in->request_target)
		? (stage0_u32)in->request_target
		: 0u;
	h.target = (stage0_u32)out->target;
	h.keys = (stage0_u32)in->keys;
	h.boot_mode = (stage0_u32)in->boot_mode;
	stage0_handoff_write(mailbox_base, &h);
}

/* ---- Stage 0 binary parameter block populated by scripts/pack-stage0-boot.py ---- */

#define STAGE0_META_BYTES    272u
#define STAGE0_BOOTARG_CAP   64u
#define STAGE0_STACK_BYTES   8192u

struct stage0_meta {
	char       magic[16];          /*   0: "STAGE0-META-V1\0\0" */
	stage0_u64 stage0_offset;      /*  16: _start byte offset from arm64 Image base */
	stage0_u32 orig_code1;         /*  24: Android kernel code1 branch (0 if standalone) */
	stage0_u32 have_android;       /*  28: 1 if Android kernel present, 0 if standalone */
	stage0_u64 uefi_offset;        /*  32: BootShim byte offset from arm64 Image base */
	stage0_u64 uefi_size;          /*  40: BootShim + FD byte length */
	stage0_u64 orig_image_size;    /*  48: Android kernel original image_size */
	stage0_u64 orig_kernel_size;   /*  56: Android kernel original file size */
	stage0_u64 spmi_core;          /*  64: SPMI v8 arbiter core base (0x0C400000) */
	stage0_u64 spmi_cnfg;          /*  72: SPMI v8 chnl_owner0 base (0x0C42A000) */
	stage0_u64 spmi_obsv;          /*  80: SPMI v8 observer channels base (0x0C4C0000) */
	stage0_u64 mailbox_base;       /*  88: 4 KiB DRAM handoff PA (0xC68FF000) */
	stage0_u64 splash_base;        /*  96: ABL cont_splash framebuffer base (0xFC800000) */
	stage0_u64 splash_size;        /* 104: ABL cont_splash framebuffer size (0x02B00000) */
	stage0_u64 spmi_chnl;          /* 112: SPMI v8 read/write channels base (0x0C900000) */
	stage0_u16 pon_ppid;           /* 120: PMK8850 PON PPID (0x013) */
	stage0_u16 gpio_ppid;          /* 122: optional PMIC GPIO PPID (0 on TB323FU) */
	stage0_u16 sdam_ppid;          /* 124: PMK8850 SDAM2 PPID (0x071) */
	stage0_u8  sdam_offset;        /* 126: PMIC SDAM2 mailbox base offset (0x68) */
	stage0_u8  pon_power_bit;      /* 127: active-high power bit in PON INT_RT_STS (0x80) */
	stage0_u8  pon_vol_up_bit;     /* 128: active-high vol-up bit in PON INT_RT_STS (0x00) */
	stage0_u8  pon_vol_down_bit;   /* 129: active-high vol-down bit in PON INT_RT_STS (0x40) */
	stage0_u8  gpio_vol_up_bit;    /* 130: active-low vol-up bit in PMIC GPIO INT_RT_STS */
	stage0_u8  gpio_vol_down_bit;  /* 131: active-low vol-down bit in PMIC GPIO INT_RT_STS */
	stage0_u8  sdam_stage_offset;  /* 132: PMIC SDAM2 2-byte boot-stage marker offset (0x70) */
	stage0_u8  reserved0[3];       /* 133: 0 */
	stage0_u32 spmi_chnl_map;      /* 136: SPMI v8 chnl_map base (0x0C403000; 0 => core+0x3000) */
	stage0_u32 tlmm_vol_up_base;   /* 140: SoC TLMM GPIO 101 base (0x0F165000, active-low) */
	char       charger_args[STAGE0_BOOTARG_CAP];  /* 144: space-separated charger tokens */
	char       recovery_args[STAGE0_BOOTARG_CAP]; /* 208: space-separated recovery tokens */
};

typedef char stage0_meta_size_check[(sizeof(struct stage0_meta) == STAGE0_META_BYTES) ? 1 : -1];

#ifdef __cplusplus
}
#endif

#endif /* BOOT_STAGE0_HANDOFF_H */
