/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji audio (wuji-f 0x4): the two Awinic AW88461 smart amplifiers of the speakers (chip id 0x2308, Awinic's aw882xx driver
 * PID_2308_ID; both answer on I2C 0x34 left / 0x37 right, reset GPIOs 114 and 71).
 *
 * Android's wuji.dts, on i2c@a90000 (WujiAudioI2c.c): aw882xx_smartpa@34 (sound-channel 0, reset-gpio <&tlmm 114 0>) and
 * aw882xx_smartpa@37 (sound-channel 1, reset-gpio <&tlmm 71 0>); both pa-vddio-supply L1G_E0 (pmh0110_g_l1: min = max =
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
 * Speaker safety (b6 + M13.6 calibrated protection chain):
 *   - Never written, whatever a script says: 0x00 except the soft reset, 0x01/0x02 (status), the test, trim and efuse registers
 *     (0x2e TESTOUT, 0x38 TESTIN, 0x6e-0x7f); their present values are only compared with the script and counted. BOP_EN
 *     (0x04 bit 12, Battery Brown Out Protection) is preserved from the factory Music script (1), never cleared back to reset default 0.
 *   - I2STXEN stays off: the amplifiers never drive SD0.
 *   - VOL is loaded as 1023 (mute) and ramps, after HMUTE = 0, to:
 *       * baldur-audio-prot=1 (default): script VOL (0x00b) + AW_VOL_QUIET (0x15) = 0x020 (3.01 dB, >= AW_VOL_FLOOR 0x020,
 *         paired with the integer fixed-point HPF+Comp+RMS-Cap+Limiter chain in WujiAudio.cpp submitRing()).
 *       * baldur-audio-prot=0 (fallback): script VOL (0x00b) + AW_VOL_QUIET_SAFE (0x80) = 0x08b (>= AW_VOL_FLOOR_SAFE 0x08b,
 *         paired with submitRing() >> 1). Unprotected loud mode is structurally disallowed.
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
#define AW_VOL_QUIET      0x15u   /* protected mode: 21 steps above acf 0x00b -> 0x020 (3.01 dB, Linux SPEAKER_ATTEN_PROTECTED) */
#define AW_VOL_FLOOR      0x020u  /* hard minimum attenuation when DSP protection is active (~2 dB below Android 0x00b) */
#define AW_VOL_QUIET_SAFE 0x80u   /* unprotected fallback (baldur-audio-prot=0): 12 dB below acf -> 0x08b */
#define AW_VOL_FLOOR_SAFE 0x08bu  /* hard minimum attenuation when DSP protection is disabled (matches 0x00b + 0x80) */
#define AW_PLL_OK    0x0011u    /* CLKS | PLLS (AW_IIS_CHECK) */
#define AW_ST_OK     0x0211u    /* BSTS | CLKS | PLLS */
#define AW_FAULT     0x480au    /* UVLS 14, BSTOCS 11, OCDS 3, OTHS 1 (SYSST and SYSINT alike) */
#define AW_MAX_REGS  128u

static const uint8_t wa_addr[WUJI_AUDIO_AMPS] __attribute__((section("__DATA_CONST,__const"))) = {0x34, 0x37};
static const uint8_t wa_reset[WUJI_AUDIO_AMPS] __attribute__((section("__DATA_CONST,__const"))) = {114, 71};
#define WA_STR(id, text) static const char id[] __attribute__((section("__DATA_CONST,__const"))) = text
WA_STR(kAudioDir, "audio");
WA_STR(kBootArg, "wuji-f");
WA_STR(kProtBootArg, "baldur-audio-prot");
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
	uint16_t vol;       /* playing VOL: 0x020 when baldur-audio-prot=1, 0x08b when 0 */
	uint8_t state;      /* WUJI_AMP_*: 0 nothing done, LOAD idle (powered down, muted), ON (muted), UNMUTE */
	uint8_t dither;     /* the script sets DITHER_EN */
	uint8_t bop_en;     /* 1 if factory script enables BOP_EN (SYSCTRL bit 12) */
	uint8_t reg[AW_MAX_REGS];
	uint16_t val[AW_MAX_REGS];
} AwScript;

static AwScript *wa_script[WUJI_AUDIO_AMPS];
static unsigned wa_present;
/* Independent hardware read-back telemetry (updated solely from I2C reads, never from target fields). */
static unsigned wa_hw_bop_mask;
static unsigned wa_hw_valid_mask;
static uint16_t wa_hw_vol[WUJI_AUDIO_AMPS];

static void
hw_state_clear(unsigned i)
{
	__atomic_fetch_and(&wa_hw_valid_mask, ~(1u << i), __ATOMIC_RELEASE);
	__atomic_fetch_and(&wa_hw_bop_mask, ~(1u << i), __ATOMIC_RELEASE);
	__atomic_store_n(&wa_hw_vol[i], (uint16_t)AW_VOL, __ATOMIC_RELAXED);
}

static void
hw_bop_update(unsigned i, bool on)
{
	if (on) {
		__atomic_fetch_or(&wa_hw_bop_mask, 1u << i, __ATOMIC_RELEASE);
	} else {
		__atomic_fetch_and(&wa_hw_bop_mask, ~(1u << i), __ATOMIC_RELEASE);
	}
}

bool
wuji_audio_prot_enabled(void)
{
	static int cached = -1;
	int v = __atomic_load_n(&cached, __ATOMIC_ACQUIRE);
	if (v < 0) {
		uint32_t arg = 1u;
		PE_parse_boot_argn(kProtBootArg, &arg, sizeof(arg));
		v = (arg != 0u) ? 1 : 0;
		__atomic_store_n(&cached, v, __ATOMIC_RELEASE);
	}
	return v != 0;
}

unsigned
wuji_audio_amp_present_mask(void)
{
	return __atomic_load_n(&wa_present, __ATOMIC_ACQUIRE);
}

uint16_t
wuji_audio_amp_target_vol(unsigned amp)
{
	if (amp >= WUJI_AUDIO_AMPS) return 0;
	const AwScript *s = __atomic_load_n(&wa_script[amp], __ATOMIC_ACQUIRE);
	return s ? __atomic_load_n(&s->vol, __ATOMIC_RELAXED) : 0;
}

unsigned
wuji_audio_amp_bop_target_mask(void)
{
	unsigned mask = 0;
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		const AwScript *s = __atomic_load_n(&wa_script[i], __ATOMIC_ACQUIRE);
		if (s && __atomic_load_n(&s->bop_en, __ATOMIC_RELAXED)) mask |= 1u << i;
	}
	return mask;
}

unsigned
wuji_audio_amp_bop_mask(void)
{
	return __atomic_load_n(&wa_hw_bop_mask, __ATOMIC_ACQUIRE);
}

unsigned
wuji_audio_amp_hw_valid_mask(void)
{
	return __atomic_load_n(&wa_hw_valid_mask, __ATOMIC_ACQUIRE);
}

uint16_t
wuji_audio_amp_hw_vol(unsigned amp)
{
	if (amp >= WUJI_AUDIO_AMPS) return (uint16_t)AW_VOL;
	if (!(__atomic_load_n(&wa_hw_valid_mask, __ATOMIC_ACQUIRE) & (1u << amp))) return (uint16_t)AW_VOL;
	return __atomic_load_n(&wa_hw_vol[amp], __ATOMIC_RELAXED);
}

void
wuji_audio_amp_invalidate_hw(void)
{
	__atomic_store_n(&wa_hw_valid_mask, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&wa_hw_bop_mask, 0u, __ATOMIC_RELEASE);
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		__atomic_store_n(&wa_hw_vol[i], (uint16_t)AW_VOL, __ATOMIC_RELAXED);
	}
}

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

/* The reset pins (DT reset-gpio <&tlmm 0x72 0> and <&tlmm 0x47 0>: flags 0, and Awinic's aw882xx_hw_reset drives the raw value low to
 * reset and high to run). Each pin read and logged before anything drives it, one "next:" line and 1.2 s pause per pin (the console
 * file flushes about once a second), so a hang names the pin. GPIO 114 and 71 are not in the DT's qcom,gpios-reserved list. */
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
	unsigned present = 0;
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		e[i] = aw_read(i, AW_ID, &id[i]);
		if (!e[i] && id[i] == AW_CHIP) present |= 1u << i;
	}
	__atomic_store_n(&wa_present, present, __ATOMIC_RELEASE);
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
		WUJI_LOG("audio amp %#x: id %#06x (AW88461: 0x2308) sysst %#06x sysctrl %#06x sysctrl2 %#06x (%d)\n", wa_addr[i], id[i], st,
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

/* What the load writes for a script value: Android's load masks enforced again, factory BOP_EN preserved (Music=1), I2STXEN off, VOL muted. */
static uint16_t
load_value(const AwScript *s, uint8_t reg, uint16_t v)
{
	if (reg == AW_SYSINTM) return 0xffffu;
	if (reg == AW_SYSCTRL) return (uint16_t)((v | AW_IDLE) & ~AW_TXEN);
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
	const bool prot = wuji_audio_prot_enabled();
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		AwScript *existing = __atomic_load_n(&wa_script[i], __ATOMIC_ACQUIRE);
		if (existing) {
			/* Scripts are immutable once published for the boot. */
			if (existing->n) loaded |= 1u << i;
			continue;
		}
		char name[24];
		snprintf(name, sizeof(name), kScriptFmt, wa_addr[i]);
		uint8_t *data = NULL;
		size_t size = 0;
		int err = wuji_audio_file(kAudioDir, name, &data, &size);
		AwScript *fresh = NULL;
		if (!err) {
			fresh = IOMallocZeroData(sizeof(AwScript));
			if (!fresh) err = ENOMEM;
		}
		uint16_t ctrl = 0, ctrl2 = 0, dbg = 0;
		if (!err) {
			parse(fresh, (const char *)data, size);
			/* Fail closed: no SYSCTRL or SYSCTRL2 in the script, no power-up. */
			if (!find(fresh, AW_SYSCTRL, &ctrl) || !find(fresh, AW_SYSCTRL2, &ctrl2)) {
				err = EINVAL;
			} else if (prot && (ctrl & AW_BOP_EN) == 0) {
				/* Protected loud mode (0x020) structurally requires factory BOP_EN=1. */
				WUJI_LOG("audio amp %#x: script %s: BOP_EN missing in script (sysctrl %#06x), refusing loud mode\n",
				    wa_addr[i], name, ctrl);
				err = EINVAL;
			}
		}
		if (!err) {
			const unsigned quiet = prot ? AW_VOL_QUIET : AW_VOL_QUIET_SAFE;
			const unsigned floor = prot ? AW_VOL_FLOOR : AW_VOL_FLOOR_SAFE;
			unsigned vol = (ctrl2 & AW_VOL) + quiet;
			fresh->vol = (uint16_t)(vol < floor ? floor : vol > AW_VOL ? AW_VOL : vol);
			fresh->ctrl2 = (uint16_t)(ctrl2 & ~AW_VOL);
			fresh->idle = (uint16_t)((ctrl | AW_IDLE) & ~AW_TXEN);
			fresh->bop_en = (ctrl & AW_BOP_EN) != 0 ? 1u : 0u;
			fresh->dither = find(fresh, AW_DBGCTRL, &dbg) && (dbg & AW_DITHER);
			/* Publish only after all fields are fully populated (no torn reads by sysctl). */
			__atomic_store_n(&wa_script[i], fresh, __ATOMIC_RELEASE);
			loaded |= 1u << i;
		} else if (fresh) {
			IOFreeData(fresh, sizeof(AwScript));
			fresh = NULL;
		}
		wuji_audio_file_free(data, size);
		native_audio_amps[i][3] = fresh ? (uint32_t)fresh->n << 16 | fresh->vol : 0;
		WUJI_LOG("audio amp %#x: script %s: %d, %u registers, vol %#x (script %#x, prot=%u, bop=%u)\n", wa_addr[i], name, err,
		    fresh ? fresh->n : 0, fresh ? fresh->vol : 0, ctrl2 & AW_VOL, prot ? 1u : 0u, fresh ? (unsigned)fresh->bop_en : 0u);
	}
	return loaded;
}

/* aw882xx_dev_init: soft reset, then the script in file order; then every written register read back. Leaves the amplifier
 * powered down and muted (SYSCTRL = the script's idle value). False: stop here (no PWDN = 0 for this amplifier). */
static bool
load(unsigned i, AwScript *s)
{
	hw_state_clear(i);
	uint16_t v = 0, id = 0, ctrl = 0, ctrl_rd = 0;
	bool saw_ctrl = false;
	(void)aw_write(i, AW_ID, AW_RESET);          /* Android ignores its status too: judged by the re-read */
	delay(2000);
	int e = aw_read(i, AW_ID, &id);
	if (!e) e = aw_read(i, AW_SYSCTRL, &ctrl);
	if (!e && (id != AW_CHIP || (ctrl & (AW_HMUTE | AW_AMPPD | AW_PWDN)) != (AW_HMUTE | AW_AMPPD | AW_PWDN))) e = ENODEV;
	const bool replay = !e;                      /* nothing but the soft reset was written before this point */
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
		e = aw_write(i, reg, load_value(s, reg, s->val[k]));
	}
	for (unsigned k = 0; k < s->n && !e; k++) {
		const uint8_t reg = s->reg[k];
		if (untouchable(reg)) continue;
		const uint16_t want = load_value(s, reg, s->val[k]);
		e = aw_read(i, reg, &v);
		if (e) continue;
		if (reg == AW_SYSCTRL) {
			ctrl_rd = v;
			saw_ctrl = true;
		}
		if (v == want) continue;
		if (!differ++ || (v ^ want) & checked_bits(reg)) {dreg = reg; dwant = want; dgot = v;}
		if ((v ^ want) & checked_bits(reg)) e = EIO;
	}
	if (!e && (!saw_ctrl || (s->bop_en && !(ctrl_rd & AW_BOP_EN)) || (ctrl_rd & AW_TXEN))) {
		e = EIO;
	}
	WUJI_LOG("audio amp %#x: load: chip %#06x sysctrl %#06x/%#06x; %u registers, %u test/trim kept (%#x is %#06x), %u read back "
	    "differ (%#x %#06x, wrote %#06x): %d\n", wa_addr[i], id, ctrl, ctrl_rd, s->n, kept, kreg, kval, differ, dreg, dgot, dwant, e);
	if (e) {
		hw_state_clear(i);
		if (replay) (void)aw_write(i, AW_SYSCTRL, s->idle);   /* whatever landed: powered down and muted, factory BOP_EN preserved */
		native_audio_stats[13] = native_audio_stats[13] + 1;
	} else {
		hw_bop_update(i, (ctrl_rd & AW_BOP_EN) != 0);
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

/* Mute VOL, clear TXEN, AMPPD then PWDN (tail of aw882xx_device_stop and start's failure path); SYSCTRL's idle value if a step fails. */
static void
off(unsigned i, AwScript *s)
{
	(void)aw_write(i, AW_SYSCTRL2, (uint16_t)(s->ctrl2 | AW_VOL));
	if (aw_bits(i, AW_SYSCTRL, AW_TXEN, AW_AMPPD) || aw_bits(i, AW_SYSCTRL, AW_TXEN, AW_PWDN))
		(void)aw_write(i, AW_SYSCTRL, s->idle);
	hw_state_clear(i);
	s->state = WUJI_AMP_LOAD;
}

/* aw882xx_device_start up to (not including) the unmute: verify SYSCTRL & muted VOL first, then dither off, PWDN = 0, PLL, AMPPD = 0, boost. */
static bool
power_on(unsigned i, AwScript *s)
{
	uint16_t st = 0, ctrl = 0, ctrl2_rd = (uint16_t)AW_VOL;
	/* Pre-on gate: verify BOP_EN/TXEN and preset+readback muted VOL before clearing PWDN/AMPPD. */
	int e = aw_read(i, AW_SYSCTRL, &ctrl);
	if (!e) {
		const bool hw_bop = (ctrl & AW_BOP_EN) != 0;
		hw_bop_update(i, hw_bop);
		if ((ctrl & AW_TXEN) != 0 || (s->bop_en && !hw_bop)) {
			WUJI_LOG("audio amp %#x: pre-on SYSCTRL verify failed (%#06x, want bop=%u tx=0)\n",
			    wa_addr[i], ctrl, (unsigned)s->bop_en);
			e = EIO;
		}
	}
	if (!e) e = aw_write(i, AW_SYSCTRL2, (uint16_t)(s->ctrl2 | AW_VOL));
	if (!e) e = aw_read(i, AW_SYSCTRL2, &ctrl2_rd);
	if (!e && (ctrl2_rd & AW_VOL) != AW_VOL) {
		WUJI_LOG("audio amp %#x: pre-on SYSCTRL2 mute verify failed (%#06x)\n", wa_addr[i], ctrl2_rd);
		e = EIO;
	}
	if (e) {
		off(i, s);
		native_audio_stats[13] = native_audio_stats[13] + 1;
		return false;
	}
	e = AW_DITHER ? aw_bits(i, AW_DBGCTRL, AW_DITHER, 0) : 0;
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
	/* Verify hardware SYSCTRL after power-up: BOP_EN must still be latched if required, and I2STXEN must stay off. */
	if (!e) e = aw_read(i, AW_SYSCTRL, &ctrl);
	if (!e) {
		const bool hw_bop = (ctrl & AW_BOP_EN) != 0;
		hw_bop_update(i, hw_bop);
		if ((s->bop_en && !hw_bop) || (ctrl & AW_TXEN)) {
			WUJI_LOG("audio amp %#x: on: SYSCTRL verify failed (%#06x, want bop=%u tx=0)\n",
			    wa_addr[i], ctrl, (unsigned)s->bop_en);
			e = EIO;
		}
	}
	native_audio_amps[i][2] = st;
	if (!e) native_audio_stats[7] |= 1 << i;
	/* aw882xx_dev_clear_int_status (read twice; Android's start clears what the power-up latched, the success and failure paths
	 * alike), so the caller's first wuji_audio_amp_check sees only what latches from here on. */
	uint16_t in = 0, in2 = 0;
	(void)aw_read(i, AW_SYSINT, &in);
	(void)aw_read(i, AW_SYSINT, &in2);
	WUJI_LOG("audio amp %#x: on (muted): sysctrl %#06x sysst %#06x sysint %#06x/%#06x, CCO_MUX retry %d: %d\n",
	    wa_addr[i], ctrl, st, in, in2, cco, e);
	if (e) {
		off(i, s);
		native_audio_stats[13] = native_audio_stats[13] + 1;
	}
	return !e;
}

/* The rest of aw882xx_device_start: verify SYSCTRL & muted VOL first, then ULS_HMUTE = 0, dither back, HMUTE = 0, VOL ramp. */
static bool
unmute(unsigned i, AwScript *s)
{
	uint16_t st = 0, in = 0, ctrl = 0, ctrl2_rd = (uint16_t)AW_VOL;
	int e = await(i, AW_ST_OK, &st);
	/* Pre-unmute gate: verify BOP_EN/TXEN and muted VOL before clearing ULS_HMUTE/HMUTE. */
	if (!e) e = aw_read(i, AW_SYSCTRL, &ctrl);
	if (!e) {
		const bool hw_bop = (ctrl & AW_BOP_EN) != 0;
		hw_bop_update(i, hw_bop);
		if ((ctrl & AW_TXEN) != 0 || (s->bop_en && !hw_bop)) {
			WUJI_LOG("audio amp %#x: pre-unmute SYSCTRL verify failed (%#06x, want bop=%u tx=0)\n",
			    wa_addr[i], ctrl, (unsigned)s->bop_en);
			e = EIO;
		}
	}
	if (!e) e = aw_read(i, AW_SYSCTRL2, &ctrl2_rd);
	if (!e && (ctrl2_rd & AW_VOL) != AW_VOL) {
		e = aw_write(i, AW_SYSCTRL2, (uint16_t)(s->ctrl2 | AW_VOL));
		if (!e) e = aw_read(i, AW_SYSCTRL2, &ctrl2_rd);
		if (!e && (ctrl2_rd & AW_VOL) != AW_VOL) {
			WUJI_LOG("audio amp %#x: pre-unmute SYSCTRL2 mute verify failed (%#06x)\n", wa_addr[i], ctrl2_rd);
			e = EIO;
		}
	}
	if (e) {
		hw_state_clear(i);
		WUJI_LOG("audio amp %#x: unmute refused before unmute: sysctrl %#06x sysctrl2 %#06x sysst %#06x: %d\n",
		    wa_addr[i], ctrl, ctrl2_rd, st, e);
		return false;
	}
	if (!e) e = aw_bits(i, AW_SYSCTRL, AW_ULS_HMUTE, 0);
	if (!e && s->dither) e = aw_bits(i, AW_DBGCTRL, 0, AW_DITHER);
	if (!e) e = aw_bits(i, AW_SYSCTRL, AW_HMUTE, 0);
	s->state = WUJI_AMP_UNMUTE;
	for (unsigned vol = AW_VOL; !e && vol > s->vol;) {
		vol = vol > s->vol + AW_VOL_STEP ? vol - AW_VOL_STEP : s->vol;
		e = aw_write(i, AW_SYSCTRL2, (uint16_t)(s->ctrl2 | vol));
		delay(1000);
	}
	/* Read back SYSCTRL and SYSCTRL2 while DSP is still streaming zeros; fail closed on any mismatch. */
	if (!e) e = aw_read(i, AW_SYSCTRL, &ctrl);
	if (!e) e = aw_read(i, AW_SYSCTRL2, &ctrl2_rd);
	if (!e) {
		const bool hw_bop = (ctrl & AW_BOP_EN) != 0;
		const uint16_t hw_vol = (uint16_t)(ctrl2_rd & AW_VOL);
		hw_bop_update(i, hw_bop);
		__atomic_store_n(&wa_hw_vol[i], hw_vol, __ATOMIC_RELAXED);
		if ((ctrl & AW_TXEN) != 0 || (s->bop_en && !hw_bop) || hw_vol != s->vol) {
			WUJI_LOG("audio amp %#x: unmute verify failed: sysctrl %#06x sysctrl2 %#06x (want bop=%u tx=0 vol=%#x)\n",
			    wa_addr[i], ctrl, ctrl2_rd, (unsigned)s->bop_en, s->vol);
			e = EIO;
		}
	}
	(void)aw_read(i, AW_SYSINT, &in);           /* aw882xx_dev_clear_int_status: read twice */
	if (!e) e = aw_read(i, AW_SYSINT, &in);
	if (!e && (in & AW_FAULT)) e = EFAULT;
	if (!e) {
		__atomic_fetch_or(&wa_hw_valid_mask, 1u << i, __ATOMIC_RELEASE);
	} else {
		hw_state_clear(i);
	}
	WUJI_LOG("audio amp %#x: unmuted: sysctrl %#06x sysctrl2 %#06x (want vol %#x) sysst %#06x sysint %#06x: %d\n",
	    wa_addr[i], ctrl, ctrl2_rd, s->vol, st, in, e);
	return !e;
}

/* aw882xx_device_stop, both amplifiers together: ULS_HMUTE and HMUTE, 10 ms (Android: 5 + 5), I2STXEN off, 1 ms, AMPPD, PWDN. */
static unsigned
power_down(void)
{
	unsigned on = 0;
	const unsigned present = __atomic_load_n(&wa_present, __ATOMIC_ACQUIRE);
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		AwScript *s = __atomic_load_n(&wa_script[i], __ATOMIC_ACQUIRE);
		if (!(present & (1u << i)) || !s) continue;
		if (s->state < WUJI_AMP_ON) {
			hw_state_clear(i);
			continue;
		}
		on |= 1u << i;
		if (aw_bits(i, AW_SYSCTRL, 0, AW_ULS_HMUTE | AW_HMUTE)) (void)aw_write(i, AW_SYSCTRL, s->idle);
		(void)aw_write(i, AW_SYSCTRL2, (uint16_t)(s->ctrl2 | AW_VOL));
	}
	if (!on) return 0;
	delay(10000);
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		if (on & (1u << i)) (void)aw_bits(i, AW_SYSCTRL, AW_TXEN, 0);
	}
	delay(1000);
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		if (!(on & (1u << i))) continue;
		AwScript *s = __atomic_load_n(&wa_script[i], __ATOMIC_ACQUIRE);
		off(i, s);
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
	const unsigned present = __atomic_load_n(&wa_present, __ATOMIC_ACQUIRE);
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		AwScript *s = __atomic_load_n(&wa_script[i], __ATOMIC_ACQUIRE);
		if (!(present & (1u << i)) || !s || !s->n || s->state != phase - 1) continue;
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
	const unsigned present = __atomic_load_n(&wa_present, __ATOMIC_ACQUIRE);
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		uint16_t ctrl = 0;
		const AwScript *s = __atomic_load_n(&wa_script[i], __ATOMIC_ACQUIRE);
		if ((present & (1u << i)) && s && s->state >= WUJI_AMP_LOAD &&
		    (aw_read(i, AW_SYSCTRL, &ctrl) || !(ctrl & AW_PWDN))) up |= 1u << i;
	}
	return up;
}

unsigned
wuji_audio_amp_check(void)
{
	unsigned bad = 0;
	const unsigned present = __atomic_load_n(&wa_present, __ATOMIC_ACQUIRE);
	for (unsigned i = 0; i < WUJI_AUDIO_AMPS; i++) {
		const AwScript *s = __atomic_load_n(&wa_script[i], __ATOMIC_ACQUIRE);
		if (!(present & (1u << i)) || !s || s->state < WUJI_AMP_ON) continue;
		uint16_t st = 0, in = 0, ctrl = 0, ctrl2_rd = (uint16_t)AW_VOL;
		int e = aw_read(i, AW_SYSST, &st);
		if (!e) e = aw_read(i, AW_SYSINT, &in);
		if (!e) {
			e = aw_read(i, AW_SYSCTRL, &ctrl);
			if (!e) {
				const bool hw_bop = (ctrl & AW_BOP_EN) != 0;
				hw_bop_update(i, hw_bop);
				if ((s->bop_en && !hw_bop) || (ctrl & AW_TXEN) != 0) {
					WUJI_LOG("audio amp %#x: runtime SYSCTRL fault: %#06x (want bop=%u tx=0)\n",
					    wa_addr[i], ctrl, (unsigned)s->bop_en);
					e = EIO;
				}
			}
		}
		if (!e && s->state == WUJI_AMP_UNMUTE) {
			e = aw_read(i, AW_SYSCTRL2, &ctrl2_rd);
			if (!e) {
				const uint16_t hw_vol = (uint16_t)(ctrl2_rd & AW_VOL);
				__atomic_store_n(&wa_hw_vol[i], hw_vol, __ATOMIC_RELAXED);
				if (hw_vol != s->vol) {
					WUJI_LOG("audio amp %#x: runtime SYSCTRL2 VOL fault: %#06x (want vol=%#x)\n",
					    wa_addr[i], ctrl2_rd, s->vol);
					e = EIO;
				}
			}
		}
		native_audio_amps[i][2] = st;
		if (e || ((st | in) & AW_FAULT)) {
			hw_state_clear(i);
			bad |= 1u << i;
			WUJI_LOG("audio amp %#x: fault: sysst %#06x sysint %#06x sysctrl %#06x sysctrl2 %#06x (%d)\n",
			    wa_addr[i], st, in, ctrl, ctrl2_rd, e);
		}
	}
	return bad;
}
