/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji audio (wuji-f 0x4): the two Awinic AW88480 smart amplifiers of the speakers (chip id 0x2418, Awinic's aw882xx driver
 * PID_2418_ID; apfs-121: both answer, sysctrl 0x9303, sysctrl2 0x8000).
 *
 * Android's wuji.dts, on i2c@a90000 (WujiAudioI2c.c): aw882xx_smartpa@34 (sound-channel 0, reset-gpio <&tlmm 0x72 0> = GPIO 114) and
 * aw882xx_smartpa@37 (sound-channel 1, reset-gpio <&tlmm 0x45 0> = GPIO 69); both pa-vddio-supply L1G_E0 (pmh0110_g_l1: min = max =
 * init 1.2 V, wuji.dts:8630-8633) and pa-dvdd-supply L12B_E0 (pmh0101_l12, 1.2-1.8 V, 1.8 V init, proxy-consumer-enable,
 * wuji.dts:8195-8199), aw-cali-mode "none", sync-load 1, no fade-flag. The speakers' audio comes from the primary MI2S of LPASS
 * (canoe_snd qcom,pri-mi2s-gpios, mi2s master; GPIO 122 SCK, 125 WS, 124 DATA1 = SD1 carries the speaker RX, 123 DATA0 = SD0 the
 * amplifiers' V/I feedback: the board's ACDB, every speaker graph's I2S sink sd_line 2).
 *
 * No reference port drives an Awinic part (sheng and pandora have Cirrus CS35L43s): this follows Awinic's own Android driver
 * (aw882xx_device.c aw882xx_dev_init / aw882xx_device_start / aw882xx_device_stop, aw882xx_init.c aw_pid_2418_dev_init) with the
 * board's own data. Registers: 8-bit address, 16-bit big-endian value. 0x00 ID (write: 0x55aa soft reset, nothing else), 0x01 SYSST
 * (UVLS 14, BSTOCS 11, BSTS 9, CLKS 4, OCDS 3, OTHS 1, PLLS 0), 0x02 SYSINT (read clears; the same fault bits), 0x03 SYSINTM, 0x04
 * SYSCTRL (ULS_HMUTE 15, BOP_EN 12, HMUTE 8, AMPPD 1, PWDN 0), 0x05 SYSCTRL2 (VOL 9:0, attenuation, 1023 = mute, ~0.094 dB per step),
 * 0x08 I2SCTRL3 (I2STXEN 5), 0x25 DBGCTRL (DITHER_EN 15, CCO_MUX 13).
 *
 * Scripts (never in the repository): /private/var/ngpu/firmware/audio/aw882xx-34.txt and aw882xx-37.txt, made by
 * scripts/stage-audio-firmware.py from the tablet's own /vendor/firmware/aw882xx_acf.bin (firmware/audio/manifest.json): the
 * "Music" profile's register list in Android's load order with aw_dev_reg_value_check's masks (0x03 = ffff; 0x04 |= ULS_HMUTE |
 * HMUTE | AMPPD | PWDN; 0x08 I2STXEN cleared), one "0xRR 0xVVVV" per line. Replaying a script leaves the amplifier exactly in
 * Android's idle state. Taken: registers 0x03-0x7f (Android's REG_MAX 0x80; 0x80-0x89 hold zeros past it).
 *
 * Speaker safety (b6, the critic's rules; the hand graph has no Awinic protection module in the DSP):
 *   - Never written, whatever a script says: 0x00 except the soft reset, 0x01/0x02 (status), the test, trim and efuse registers
 *     (0x2d-0x30 TESTOUT/TESTIN, 0x39, 0x6f-0x7f); their present values are only compared with the script and counted. BOP_EN
 *     (0x04 bit 12) is kept as the chip has it: every SYSCTRL change is a read-modify-write of bits 15, 8, 1 and 0.
 *   - I2STXEN stays off: the amplifiers never drive SD0.
 *   - VOL is loaded as 1023 (mute) and ramps, after HMUTE = 0, to the script's VOL + 0x80 (12 dB quieter), never below 0x0a1.
 *   - A failed configuration write (the soft reset is judged by the re-read of 0x00 and 0x04) or a read-back that differs in a
 *     checked register stops the amplifier before PWDN = 0.
 *   - On: PWDN = 0, CLKS | PLLS awaited (the CCO_MUX divided-mode retry), AMPPD = 0, BSTS | CLKS | PLLS awaited; any fault bit
 *     (UVLS, BSTOCS, OCDS, OTHS) powers the amplifier down. Unmute is a separate step, taken while the DSP streams zeros.
 *   - Down (Android's stop): ULS_HMUTE, HMUTE, 10 ms, I2STXEN off, 1 ms, AMPPD, PWDN.
 *   - wuji_audio_amp_check reads SYSST and SYSINT; the caller runs it at least every 100 ms while an amplifier is on.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include "WujiLog.h"
#include "WujiAudio.h"

#define AW_ID        0x00u
#define AW_SYSST     0x01u
#define AW_SYSINT    0x02u
#define AW_SYSINTM   0x03u
#define AW_SYSCTRL   0x04u
#define AW_SYSCTRL2  0x05u
#define AW_I2SCTRL3  0x08u
#define AW_DBGCTRL   0x1fu      /* TB323FU chip 0x2308 (AW88461): DBGCTRL is 0x1f */
#define AW_CHIP      0x2308u
#define AW_RESET     0x55aau
#define AW_PWDN      (1u << 0)
#define AW_AMPPD     (1u << 1)
#define AW_HMUTE     (1u << 8)
#define AW_BOP_EN    (1u << 12)
#define AW_TXEN      (1u << 13) /* TB323FU chip 0x2308: I2STXEN is in SYSCTRL (0x04) bit 13 */
#define AW_ULS_HMUTE (1u << 15)
#define AW_IDLE      (AW_ULS_HMUTE | AW_HMUTE | AW_AMPPD | AW_PWDN)   /* aw_dev_reg_value_check's SYSCTRL load mask */
#define AW_DITHER    0u         /* chip 0x2308 has dither_desc.reg = AW_REG_NONE */
#define AW_CCO_MUX   (1u << 13)
#define AW_VOL       0x3ffu
#define AW_VOL_STEP  64u        /* Awinic's fade step (~6 dB) */
#define AW_VOL_QUIET 0x80u      /* first tones: 12 dB below the acf's VOL */
#define AW_VOL_FLOOR 0x080u     /* never louder than this (acf 0x00b + 0x80 = 0x08b) until speaker protection exists */
#define AW_PLL_OK    0x0011u    /* CLKS | PLLS (AW_IIS_CHECK) */
#define AW_ST_OK     0x0211u    /* BSTS | CLKS | PLLS */
#define AW_FAULT     0x480au    /* UVLS 14, BSTOCS 11, OCDS 3, OTHS 1 (SYSST and SYSINT alike) */
#define AW_MAX_REGS  128u

static const uint8_t wa_addr[WUJI_AUDIO_AMPS] __attribute__((section("__DATA_CONST,__const"))) = {0x34, 0x37};
static const uint8_t wa_reset[WUJI_AUDIO_AMPS] __attribute__((section("__DATA_CONST,__const"))) = {114, 71};
#define WA_STR(id, text) static const char id[] __attribute__((section("__DATA_CONST,__const"))) = text
WA_STR(kAudioDir, "audio");
WA_STR(kBootArg, "wuji-f");
WA_STR(kScriptFmt, "aw882xx-%02x.txt");
WA_STR(kVddio, "L1G_E0");
WA_STR(kDvdd, "L12B_E0");
WA_STR(kOut, "output");
WA_STR(kIn, "input");
WA_STR(kHigh, "high");
WA_STR(kLow, "low");

/* One amplifier's script and state; IOMallocZeroData at load (no big static arrays in the kernel's __DATA). */
typedef struct {
	uint16_t n;
	uint16_t idle;      /* the script's SYSCTRL with AW_IDLE: written when a read-modify-write of SYSCTRL cannot read */
	uint16_t ctrl2;     /* the script's SYSCTRL2 without VOL */
	uint16_t vol;       /* the playing VOL: script VOL + AW_VOL_QUIET, at least AW_VOL_FLOOR */
	uint8_t state;      /* WUJI_AMP_*: 0 nothing done, LOAD idle (powered down, muted), ON (muted), UNMUTE */
	uint8_t dither;     /* the script sets DITHER_EN */
	uint8_t reg[AW_MAX_REGS];
	uint16_t val[AW_MAX_REGS];
} AwScript;

static AwScript *wa_script[WUJI_AUDIO_AMPS];
static unsigned wa_present;

static int
aw_read(unsigned amp, uint8_t reg, uint16_t *value)
{
	uint8_t b[2] = {0, 0};
	int e = wuji_audio_i2c(wa_addr[amp], &reg, 1, b, 2);
	*value = (uint16_t)((b[0] << 8) | b[1]);
	return e;
}

static int
aw_write(unsigned amp, uint8_t reg, uint16_t value)
{
	const uint8_t b[3] = {reg, (uint8_t)(value >> 8), (uint8_t)value};
	return wuji_audio_i2c(wa_addr[amp], b, 3, NULL, 0);
}

/* aw_i2c_write_bits: read, clear, set, write. Nothing is written when the read fails. */
static int
aw_bits(unsigned amp, uint8_t reg, uint16_t clear, uint16_t set)
{
	uint16_t v = 0;
	int e = aw_read(amp, reg, &v);
	return e ? e : aw_write(amp, reg, (uint16_t)((v & ~clear) | set));
}

/* The reset pins (DT reset-gpio <&tlmm 0x72 0> and <&tlmm 0x45 0>: flags 0, and Awinic's aw882xx_hw_reset drives the raw value low to
 * reset and high to run). Each pin read and logged before anything drives it, one "next:" line and 1.2 s pause per pin (the console
 * file flushes about once a second), so a hang names the pin. GPIO 114 and 69 are not in the DT's qcom,gpios-reserved list. */
static void
reset_pins_read(uint32_t ctl[WUJI_AUDIO_AMPS], uint32_t io[WUJI_AUDIO_AMPS])
{
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		WUJI_LOG("audio amp %#x: next: TLMM reset pin GPIO %u (read)\n", wa_addr[i], wa_reset[i]);
		IOSleep(1200);
		io[i] = 0;
		ctl[i] = wuji_audio_gpio_read(wa_reset[i], &io[i]);
		native_audio_amps[i][1] = ctl[i] << 8 | (io[i] & 0xffu);
		WUJI_LOG("audio amp %#x: reset GPIO %u control %#x io %#x (function %u, %s, %s)\n", wa_addr[i], wa_reset[i], ctl[i], io[i],
		    (ctl[i] >> 2) & 0xfu, (ctl[i] & (1u << 9)) ? kOut : kIn, (io[i] & ((ctl[i] & (1u << 9)) ? 2u : 1u)) ? kHigh : kLow);
	}
}

unsigned
wuji_audio_amp_probe(void)
{
	uint32_t flags = 0;
	PE_parse_boot_argn(kBootArg, &flags, sizeof(flags));
	const bool look = (flags & WUJI_F_AUDIO_LOOK) != 0;
	uint32_t ctl[WUJI_AUDIO_AMPS], io[WUJI_AUDIO_AMPS];
	/* apfs-109's freeze at this step was ml_io_unmap of a permanent ml_io_map window (WujiAudioI2c.c header; fixed there), not the pins. */
	reset_pins_read(ctl, io);
	/* b5 amp stage 1, both modes (look still writes no amplifier register): a clean power-on as aw882xx_hw_reset after the supplies.
	 * Resets held low (io 0 before the output enable: no high glitch into an unpowered part), skipping a pin muxed to another function
	 * or unreadable; DVDD L12B_E0 1.8 V (DT max; the panel's VDDIO) then VDDIO L1G_E0 1.2 V (a fixed rail; the UFS ref-clk pad), both
	 * mode 7 = HPM through the one RPMh owner, on only: never voted off or lower (the panel and UFS share them); 5 ms; resets high
	 * (low >= 5 ms, Awinic 1 ms); 5 ms (Awinic 2 ms). */
	bool mine[WUJI_AUDIO_AMPS];
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		mine[i] = ctl[i] != 0xffffffffu && ((ctl[i] >> 2) & 0xfu) == 0;
		if (mine[i]) {
			wuji_audio_gpio(wa_reset[i], 0, 0, 2, 0);
		} else {
			WUJI_LOG("audio amp %#x: reset GPIO %u not a GPIO (or not read): left alone\n", wa_addr[i], wa_reset[i]);
		}
	}
	(void)wuji_audio_vrm_on(kDvdd, 1800);
	(void)wuji_audio_vrm_on(kVddio, 1200);
	IOSleep(5);
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		if (mine[i]) wuji_audio_gpio(wa_reset[i], 0, 0, 2, 1);
	}
	IOSleep(5);
	int err = wuji_audio_i2c_open();
	native_audio_stats[10] = err;
	if (err) {
		WUJI_LOG("audio amp: bus not open: %d\n", err);
		return 0;
	}
	/* The ids on the bus as opened (apfs-121: both amplifiers answer at once; the b5 ladder's rungs B-D are gone). Reads only. */
	uint16_t id[WUJI_AUDIO_AMPS] = {0, 0};
	int e[WUJI_AUDIO_AMPS] = {ENXIO, ENXIO};
	wa_present = 0;
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		e[i] = aw_read(i, AW_ID, &id[i]);
		if (!e[i] && id[i] == AW_CHIP) wa_present |= 1u << i;
	}
	/* Status reads on the amplifiers that answered: SYSST, SYSCTRL (reset default PWDN | AMPPD | HMUTE), SYSCTRL2. No write. */
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		uint16_t st = 0, sc = 0, sc2 = 0;
		if (!e[i]) {
			(void)aw_read(i, AW_SYSST, &st);
			(void)aw_read(i, AW_SYSCTRL, &sc);
			(void)aw_read(i, AW_SYSCTRL2, &sc2);
		}
		native_audio_amps[i][0] = (uint32_t)wa_addr[i] << 16 | id[i];
		native_audio_amps[i][2] = st;
		WUJI_LOG("audio amp %#x: id %#06x (AW88480: 0x2418) sysst %#06x sysctrl %#06x sysctrl2 %#06x (%d)\n", wa_addr[i], id[i], st,
		    sc, sc2, e[i]);
		if (e[i]) native_audio_stats[13] = native_audio_stats[13] + 1;
	}
	native_audio_stats[6] = (int32_t)wa_present;
	/* The look mode is done with the bus: SE4 unmapped and our clock votes taken back (the speaker path keeps it open for
	 * wuji_audio_amp_power). The reset pins stay released and the rails stay on (the amplifiers idle in reset-default power-down). */
	if (look) wuji_audio_i2c_close();
	return wa_present;
}

/* The next hex number at *p ("0x" prefix optional only after "0x" was seen once on the line: plain decimal is not taken). */
static bool
hex_next(const char **p, const char *end, uint32_t *out)
{
	const char *s = *p;
	while (s + 1 < end && !(s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))) {
		if (*s == '\n') return false;
		s++;
	}
	if (s + 1 >= end) return false;
	s += 2;
	uint32_t v = 0;
	unsigned digits = 0;
	for (; s < end && digits < 8; s++, digits++) {
		const char c = *s;
		const uint32_t d = (c >= '0' && c <= '9') ? (uint32_t)(c - '0') : (c >= 'a' && c <= 'f') ? (uint32_t)(c - 'a' + 10) :
		    (c >= 'A' && c <= 'F') ? (uint32_t)(c - 'A' + 10) : 16u;
		if (d == 16u) break;
		v = v << 4 | d;
	}
	if (!digits) return false;
	*p = s;
	*out = v;
	return true;
}

/* The script's "0xRR 0xVVVV" lines, registers 0x03-0x7f in file order; "#" lines are comments. */
static void
parse(AwScript *s, const char *text, size_t size)
{
	const char *p = text, *end = text + size;
	while (p < end) {
		const char *q = p, *eol = p;
		while (eol < end && *eol != '\n') eol++;
		uint32_t reg = 0, val = 0;
		if (*p != '#' && hex_next(&q, eol, &reg) && hex_next(&q, eol, &val) && reg >= AW_SYSINTM && reg < 0x80 && val < 0x10000 &&
		    s->n < AW_MAX_REGS) {
			s->reg[s->n] = (uint8_t)reg;
			s->val[s->n] = (uint16_t)val;
			s->n++;
		}
		p = eol + 1;
	}
}

static bool
find(const AwScript *s, uint8_t reg, uint16_t *val)
{
	for (unsigned k = s->n; k-- > 0;) {
		if (s->reg[k] == reg) {
			*val = s->val[k];
			return true;
		}
	}
	return false;
}

/* Test, trim and efuse registers on chip 0x2308 (TESTOUT 0x2e, TESTIN 0x38, TM/TESTCTRL/EFUSE 0x6e..0x7f): never written. */
static bool
untouchable(uint8_t reg)
{
	return reg == 0x2eu || reg == 0x38u || reg >= 0x6eu;
}

/* What the load writes for a script value: Android's load masks enforced again, BOP_EN as the chip has it, I2STXEN off, VOL muted. */
static uint16_t
load_value(const AwScript *s, uint8_t reg, uint16_t v, uint16_t bop)
{
	if (reg == AW_SYSINTM) return 0xffffu;
	if (reg == AW_SYSCTRL) return (uint16_t)((((v | AW_IDLE) & ~(AW_BOP_EN | AW_TXEN)) | bop));
	if (reg == AW_SYSCTRL2) return (uint16_t)(s->ctrl2 | AW_VOL);
	return v;
}

/* Registers whose read-back must match before the amplifier may power on (bits compared). */
static uint16_t
checked_bits(uint8_t reg)
{
	if (reg == AW_SYSCTRL) return AW_IDLE | AW_BOP_EN | AW_TXEN;
	if (reg == AW_DBGCTRL) return AW_CCO_MUX;
	if (reg >= AW_SYSCTRL2 && reg <= AW_I2SCTRL3) return 0xffffu;
	return 0;
}

unsigned
wuji_audio_amp_load(void)
{
	unsigned loaded = 0;
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		char name[24];
		snprintf(name, sizeof(name), kScriptFmt, wa_addr[i]);
		uint8_t *data = NULL;
		size_t size = 0;
		int err = wuji_audio_file(kAudioDir, name, &data, &size);
		if (!err && !wa_script[i]) {
			wa_script[i] = IOMallocZeroData(sizeof(AwScript));
			if (!wa_script[i]) err = ENOMEM;
		}
		AwScript *s = wa_script[i];
		uint16_t ctrl = 0, ctrl2 = 0, dbg = 0;
		if (!err) {
			bzero(s, sizeof(AwScript));
			parse(s, (const char *)data, size);
			/* Fail closed: no SYSCTRL or SYSCTRL2 in the script, no power-up. */
			if (!find(s, AW_SYSCTRL, &ctrl) || !find(s, AW_SYSCTRL2, &ctrl2)) err = EINVAL;
		}
		if (!err) {
			unsigned vol = (ctrl2 & AW_VOL) + AW_VOL_QUIET;
			s->vol = (uint16_t)(vol < AW_VOL_FLOOR ? AW_VOL_FLOOR : vol > AW_VOL ? AW_VOL : vol);
			s->ctrl2 = (uint16_t)(ctrl2 & ~AW_VOL);
			s->idle = (uint16_t)(ctrl | AW_IDLE);
			s->dither = find(s, AW_DBGCTRL, &dbg) && (dbg & AW_DITHER);
			loaded |= 1u << i;
		} else if (s) {
			s->n = 0;
		}
		wuji_audio_file_free(data, size);
		native_audio_amps[i][3] = s ? (uint32_t)s->n << 16 | s->vol : 0;
		WUJI_LOG("audio amp %#x: script %s: %d, %u registers, vol %#x (script %#x)\n", wa_addr[i], name, err, s ? s->n : 0,
		    s ? s->vol : 0, ctrl2 & AW_VOL);
	}
	return loaded;
}

/* aw882xx_dev_init: soft reset, then the script in file order; then every written register read back. Leaves the amplifier
 * powered down and muted (SYSCTRL = the script's idle value). False: stop here (no PWDN = 0 for this amplifier). */
static bool
load(unsigned i, AwScript *s)
{
	uint16_t v = 0, id = 0, ctrl = 0;
	(void)aw_write(i, AW_ID, AW_RESET);          /* Android ignores its status too: judged by the re-read */
	delay(2000);
	int e = aw_read(i, AW_ID, &id);
	if (!e) e = aw_read(i, AW_SYSCTRL, &ctrl);
	if (!e && (id != AW_CHIP || (ctrl & (AW_HMUTE | AW_AMPPD | AW_PWDN)) != (AW_HMUTE | AW_AMPPD | AW_PWDN))) e = ENODEV;
	const uint16_t bop = ctrl & AW_BOP_EN;
	const bool replay = !e;                      /* nothing but the soft reset was written before this point */
	if (replay) s->idle = (uint16_t)((s->idle & ~AW_BOP_EN) | bop);
	unsigned kept = 0, differ = 0;
	uint8_t kreg = 0, dreg = 0;
	uint16_t kval = 0, dwant = 0, dgot = 0;
	for (unsigned k = 0; k < s->n && !e; k++) {
		const uint8_t reg = s->reg[k];
		if (untouchable(reg)) {
			e = aw_read(i, reg, &v);
			if (!e && v != s->val[k] && !kept++) {kreg = reg; kval = v;}
			continue;
		}
		e = aw_write(i, reg, load_value(s, reg, s->val[k], bop));
	}
	for (unsigned k = 0; k < s->n && !e; k++) {
		const uint8_t reg = s->reg[k];
		if (untouchable(reg)) continue;
		const uint16_t want = load_value(s, reg, s->val[k], bop);
		e = aw_read(i, reg, &v);
		if (e || v == want) continue;
		if (!differ++ || (v ^ want) & checked_bits(reg)) {dreg = reg; dwant = want; dgot = v;}
		if ((v ^ want) & checked_bits(reg)) e = EIO;
	}
	WUJI_LOG("audio amp %#x: load: chip %#06x sysctrl %#06x; %u registers, %u test/trim kept (%#x is %#06x), %u read back "
	    "differ (%#x %#06x, wrote %#06x): %d\n", wa_addr[i], id, ctrl, s->n, kept, kreg, kval, differ, dreg, dgot, dwant, e);
	if (e) {
		if (replay) (void)aw_write(i, AW_SYSCTRL, s->idle);   /* whatever landed: powered down and muted, BOP_EN as it was */
		native_audio_stats[13] = native_audio_stats[13] + 1;
	}
	return !e;
}

/* SYSST polled 10 times 2 ms apart for want (aw_dev_mode1_pll_check / aw_dev_sysst_check); a fault bit ends it at once. */
static int
await(unsigned i, uint16_t want, uint16_t *st)
{
	for (unsigned t = 0; t < 10; t++) {
		const int e = aw_read(i, AW_SYSST, st);
		if (e) return e;
		if (*st & AW_FAULT) return EFAULT;
		if ((*st & want) == want) return 0;
		delay(2000);
	}
	return ETIMEDOUT;
}

/* AMPPD then PWDN (the tail of aw882xx_device_stop and of the start's failure path); SYSCTRL's idle value if a step fails. */
static void
off(unsigned i, AwScript *s)
{
	if (aw_bits(i, AW_SYSCTRL, 0, AW_AMPPD) || aw_bits(i, AW_SYSCTRL, 0, AW_PWDN)) (void)aw_write(i, AW_SYSCTRL, s->idle);
	s->state = WUJI_AMP_LOAD;
}

/* aw882xx_device_start up to (not including) the unmute: dither off, PWDN = 0, the PLL, AMPPD = 0, the boost. I2STXEN stays off. */
static bool
power_on(unsigned i, AwScript *s)
{
	uint16_t st = 0;
	int e = AW_DITHER ? aw_bits(i, AW_DBGCTRL, AW_DITHER, 0) : 0;
	if (!e) e = aw_bits(i, AW_SYSCTRL, AW_PWDN, 0);
	s->state = WUJI_AMP_ON;                      /* from here every failure goes back through off() */
	delay(2000);
	if (!e) e = await(i, AW_PLL_OK, &st);
	int cco = 0;
	if (e == ETIMEDOUT) {                        /* aw_dev_mode2_pll_check: CCO_MUX divided, unless it already is */
		uint16_t dbg = 0;
		e = aw_read(i, AW_DBGCTRL, &dbg);
		if (!e && !(dbg & AW_CCO_MUX)) e = ETIMEDOUT;
		if (!e) {
			cco = 1;
			e = aw_write(i, AW_DBGCTRL, (uint16_t)(dbg & ~AW_CCO_MUX));
			if (!e) e = await(i, AW_PLL_OK, &st);
			const int r = aw_write(i, AW_DBGCTRL, dbg);   /* back to bypass, as Awinic does */
			if (!e) e = r;
			delay(2000);
			if (!e) e = await(i, AW_PLL_OK, &st);
		}
	}
	if (!e) e = aw_bits(i, AW_SYSCTRL, AW_AMPPD, 0);
	delay(1000);
	if (!e) e = await(i, AW_ST_OK, &st);
	native_audio_amps[i][2] = st;
	if (!e) native_audio_stats[7] |= 1 << i;
	/* aw882xx_dev_clear_int_status (read twice; Android's start clears what the power-up latched, the success and failure paths
	 * alike), so the caller's first wuji_audio_amp_check sees only what latches from here on. */
	uint16_t in = 0, in2 = 0;
	(void)aw_read(i, AW_SYSINT, &in);
	(void)aw_read(i, AW_SYSINT, &in2);
	WUJI_LOG("audio amp %#x: on (muted): sysst %#06x sysint %#06x/%#06x, CCO_MUX retry %d: %d\n", wa_addr[i], st, in, in2, cco, e);
	if (e) {
		off(i, s);
		native_audio_stats[13] = native_audio_stats[13] + 1;
	}
	return !e;
}

/* The rest of aw882xx_device_start: ULS_HMUTE = 0, dither back, HMUTE = 0, then VOL from mute down to the playing value (Awinic's
 * fade steps, 1 ms apart). The caller streams zeros meanwhile. */
static bool
unmute(unsigned i, AwScript *s)
{
	uint16_t st = 0, in = 0, ctrl = 0;
	int e = await(i, AW_ST_OK, &st);
	if (!e) e = aw_bits(i, AW_SYSCTRL, AW_ULS_HMUTE, 0);
	if (!e && s->dither) e = aw_bits(i, AW_DBGCTRL, 0, AW_DITHER);
	if (!e) e = aw_bits(i, AW_SYSCTRL, AW_HMUTE, 0);
	s->state = WUJI_AMP_UNMUTE;
	for (unsigned vol = AW_VOL; !e && vol > s->vol;) {
		vol = vol > s->vol + AW_VOL_STEP ? vol - AW_VOL_STEP : s->vol;
		e = aw_write(i, AW_SYSCTRL2, (uint16_t)(s->ctrl2 | vol));
		delay(1000);
	}
	if (!e) e = aw_read(i, AW_SYSCTRL, &ctrl);
	(void)aw_read(i, AW_SYSINT, &in);           /* aw882xx_dev_clear_int_status: read twice */
	if (!e) e = aw_read(i, AW_SYSINT, &in);
	WUJI_LOG("audio amp %#x: unmuted: sysctrl %#06x vol %#x sysst %#06x sysint %#06x: %d\n", wa_addr[i], ctrl, s->vol, st, in, e);
	return !e;
}

/* aw882xx_device_stop, both amplifiers together: ULS_HMUTE and HMUTE, 10 ms (Android: 5 + 5), I2STXEN off, 1 ms, AMPPD, PWDN. */
static unsigned
power_down(void)
{
	unsigned on = 0;
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		AwScript *s = wa_script[i];
		if (!(wa_present & (1u << i)) || !s || s->state < WUJI_AMP_ON) continue;
		on |= 1u << i;
		if (aw_bits(i, AW_SYSCTRL, 0, AW_ULS_HMUTE | AW_HMUTE)) (void)aw_write(i, AW_SYSCTRL, s->idle);
	}
	if (!on) return 0;
	delay(10000);
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		if (on & (1u << i)) (void)aw_bits(i, AW_SYSCTRL, AW_TXEN, 0);
	}
	delay(1000);
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		if (!(on & (1u << i))) continue;
		off(i, wa_script[i]);
		uint16_t st = 0, in = 0, ctrl = 0;
		(void)aw_read(i, AW_SYSST, &st);
		(void)aw_read(i, AW_SYSINT, &in);
		const int e = aw_read(i, AW_SYSCTRL, &ctrl);
		WUJI_LOG("audio amp %#x: down: sysctrl %#06x sysst %#06x sysint %#06x (%d)\n", wa_addr[i], ctrl, st, in, e);
	}
	return on;
}

unsigned
wuji_audio_amp_power(int phase)
{
	if (phase == WUJI_AMP_DOWN) return power_down();
	unsigned done = 0;
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		AwScript *s = wa_script[i];
		if (!(wa_present & (1u << i)) || !s || !s->n || s->state != phase - 1) continue;
		bool ok;
		if (phase == WUJI_AMP_LOAD) {
			ok = load(i, s);
			if (ok) s->state = WUJI_AMP_LOAD;
		} else if (phase == WUJI_AMP_ON) {
			ok = power_on(i, s);
		} else {
			ok = unmute(i, s);
		}
		if (ok) done |= 1u << i;
		if (!ok && phase == WUJI_AMP_UNMUTE) break;   /* no further amplifier unmutes once one failed: the caller mutes all */
	}
	/* An amplifier that failed to unmute is taken down with the rest by the caller's WUJI_AMP_DOWN; one that failed to come on is
	 * already off. */
	return done;
}

/* The machine's sleep: those not known to be off, read back from each; one that does not answer counts. */
unsigned
wuji_audio_amps_up(void)
{
	unsigned up = 0;
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		uint16_t ctrl = 0;
		if ((wa_present & (1u << i)) && wa_script[i] && wa_script[i]->state >= WUJI_AMP_LOAD &&
		    (aw_read(i, AW_SYSCTRL, &ctrl) || !(ctrl & AW_PWDN))) up |= 1u << i;
	}
	return up;
}

unsigned
wuji_audio_amp_check(void)
{
	unsigned bad = 0;
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		const AwScript *s = wa_script[i];
		if (!(wa_present & (1u << i)) || !s || s->state < WUJI_AMP_ON) continue;
		uint16_t st = 0, in = 0;
		int e = aw_read(i, AW_SYSST, &st);
		if (!e) e = aw_read(i, AW_SYSINT, &in);
		native_audio_amps[i][2] = st;
		if (e || ((st | in) & AW_FAULT)) {
			bad |= 1u << i;
			WUJI_LOG("audio amp %#x: fault: sysst %#06x sysint %#06x (%d)\n", wa_addr[i], st, in, e);
		}
	}
	return bad;
}
