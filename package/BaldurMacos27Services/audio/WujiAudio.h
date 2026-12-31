/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji audio (wuji-f bit 0x4): the pieces of WujiAudio.cpp (thread, SMEM/SMP2P/GLINK link to the ADSP, GPR graph, test tone),
 * WujiAudioPas.c (ADSP firmware files, PAS start, QMP load_state, RPMh votes), WujiAudioI2c.c (QUPv3 wrapper 1 SE4 in FIFO mode
 * through UniXNU-sheng's GeniI2c.c, TLMM pins) and WujiAudioAmp.c (the two Awinic AW882xx smart amplifiers). C linkage throughout;
 * no C++ classes (kalloc_type signatures land in the kernel's full __cstring).
 *
 * The bitmask boot argument "wuji-f" (uint32): nothing in these files runs unless WUJI_F_AUDIO is set. Sub-options follow the
 * convention "feature bit << 8, << 16, << 24" so that features with bits below 0x100 never collide:
 *   0x00000004 WUJI_F_AUDIO        ADSP start (or attach) + GLINK + "adsp_apps" + SPF ready + amplifier ids, then the path up and the
 *                                  audio service iOS's plug-in opens (ShengAudioService.cpp, ShengAudioAbi.h), served "dry": the DSP
 *                                  plays the ring with the amplifiers never powered (same ladder timing)
 *   0x00000400 WUJI_F_AUDIO_TONE   also, once per boot and only with the battery at 30 % or more: the amplifiers loaded from their
 *                                  register scripts, the graphs started on the primary MI2S SD1, a 1 s 1 kHz tone at -24 dBFS (10 ms
 *                                  ramps) between zeros, the amplifiers unmuted 12 dB below the acf's volume (WujiAudioAmp.c); then
 *                                  the service with the speakers (the AW88480 ladder at each start, -6 dB clamp; dry while the battery
 *                                  is under 30 %, after an amplifier fault, three DSP stalls or wuji_audio_quiesce)
 *   0x00040000 WUJI_F_AUDIO_LOOK   survey only: SMEM/SMP2P state, amplifier ids (resets low, amp rails L12B_E0 / L1G_E0 voted on
 *                                  (never off), resets high, ids read); never starts the DSP, never writes an amplifier register
 *   0x04000000 WUJI_F_AUDIO_32     32-bit I2S slots (3.072 MHz bit clock) instead of 16-bit (1.536 MHz): the board's format
 *                                  (resourcemanager MI2S-LPAIF-RX-PRIMARY 48 kHz, 2 x 32 bits; the amplifiers' I2SCTRL1 0x24e8)
 *   0x01000000 WUJI_F_AUDIO_SPEAKERS  b10: the service with the speakers and no boot tone: the scripts loaded once before the path
 *                                  comes up (the tone's order), then every start runs the AW88480 ladder with the same rules as
 *                                  0x400's service (battery >= 30 %, -6 dB clamp, status every 50 ms, DOWN before the graph stops,
 *                                  quiesce on reboot and panic). Clear: dry (the
 *                                  fallback). The bit is outside the << 8/16/24 slots (audio's three are taken); it was the sleep
 *                                  test's (WUJI_F_SLEEP_DRY_RUN), which left this tree, and nothing here reads it otherwise.
 */
#ifndef WUJI_AUDIO_H
#define WUJI_AUDIO_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

#define WUJI_F_AUDIO      0x00000004u
#define WUJI_F_AUDIO_TONE 0x00000400u
#define WUJI_F_AUDIO_LOOK 0x00040000u
#define WUJI_F_AUDIO_32   0x04000000u
#define WUJI_F_AUDIO_SPEAKERS 0x01000000u

/* WujiAudio.cpp: the start hook (LegacyDisplayProbe.cpp, after wuji_battery_start()). Returns at once; does nothing when the bit
 * is clear. */
void wuji_audio_start(void);
/* b8e: ShengAudio published early (LegacyDisplayProbe.cpp's feature thread, ~52 s, before audiomxd loads the plug-in): the shared page
 * and the service only, no hardware; starts asked for before the DSP path is up are served once it is. Nothing when the bit is clear or
 * in the look mode. */
void wuji_audio_publish(void);
/* The reboot and panic paths (patch 0069): both amplifiers' reset pins low, one TLMM write each through windows mapped at start; no
 * lock, mapping or I2C, so it is safe in panic context. Nothing when the bit is clear. */
void wuji_audio_quiesce(void);
/* 1: the sound is up, has given up or is switched off; 0: it is on its way. From any thread. */
int wuji_audio_settled(void);

/* ---- WujiAudioPas.c ---- */
/* Waits (up to wait_s seconds) for the Data volume with the GPU addon's files (native_gpu_addon_stage >= 1). 0 or EAGAIN. */
int wuji_audio_files_ready(unsigned wait_s);
/* A whole file below /private/var/ngpu/firmware/<dir>; *data from IOMallocData (free with wuji_audio_file_free). 0 or an errno. */
int wuji_audio_file(const char *dir, const char *name, uint8_t **data, size_t *size);
void wuji_audio_file_free(uint8_t *data, size_t size);
/* A signed image, <dir>/<base>.mbn (or .mdt and .bNN), to TrustZone's PAS service: init_image, mem_setup, then its segments copied to
 * [pa, pa + size), which nothing else may map. Not started: that is PAS auth_and_reset. 0, EIO refused, ETIMEDOUT never finished. */
int wuji_audio_pas_load(const char *dir, const char *base, unsigned pas, uint64_t pa, uint64_t size);
/* One SCM call under the kernel's one SCM lock; out gets x0 and x1. The same errors. */
int wuji_audio_scm(uint32_t svc, uint32_t cmd, uint64_t arginfo, const uint64_t x[4], uint64_t out[2]);
/* qcom_q6v5_pas.c's prepare + load + start for the canoe ADSP (PAS 1 + DTB PAS 36): LP0 and CE0 bus votes, AOSS load_state "adsp" on,
 * LCX/LMX proxy votes, DTB image then main image. 0: the main image was released from reset (the caller waits for slave-kernel ready). */
int wuji_audio_pas_start(void);
/* The DSP raised handover (or ready without it): the proxy votes go back (qcom_pas_handover). */
void wuji_audio_pas_handover(void);
/* RPMh VRM vote through a free active TCS of apps DRV 2: res (cmd-db name, e.g. "L1G_E0") enabled at mv millivolts. 0 or an errno. */
int wuji_audio_vrm_on(const char *res, uint32_t mv);

/* ---- WujiAudioI2c.c ---- */
/* TLMM pin n (0x0f100000 + n * 0x1000): function, pull (0 none, 1 down, 3 up), drive mA, out (-1 input / function drives, 0, 1). */
void wuji_audio_gpio(unsigned n, unsigned func, unsigned pull, unsigned ma, int out);
uint32_t wuji_audio_gpio_read(unsigned n, uint32_t *io);
/* The amplifiers' I2C (QUPv3 wrapper 1 SE4, 0xa90000) in FIFO mode (GeniI2c.c): pins, clocks voted, SE clock and SCL timing,
 * geni_i2c_prepare. 0 or an errno; the engine stays open until wuji_audio_i2c_close. */
int wuji_audio_i2c_open(void);
/* Write nw (1..8) bytes; or write nw (1..4) bytes, then (repeated start) read nr (1..4) bytes, at 7-bit addr. 0 or an errno. */
int wuji_audio_i2c(uint8_t addr, const uint8_t *w, unsigned nw, uint8_t *r, unsigned nr);
void wuji_audio_i2c_close(void);
/* b5 amp stage 1 (reads only): SE4 FORCE_DEFAULT / OUTPUT_CTRL / CGC_CTRL / GENI_IOS / clock and the GPIO 36/37 pads logged. */
void wuji_audio_i2c_state(void);

/* ---- WujiAudioAmp.c ---- */
#define WUJI_AUDIO_AMPS 2u
/* Reads both reset pins, holds them low, votes the rails (L12B_E0 1.8 V, L1G_E0 1.2 V, on only), releases the resets and reads each
 * amplifier's id register (0x00), then SYSST / SYSCTRL / SYSCTRL2. Bit per amplifier that answered with 0x2418 (AW88480). */
unsigned wuji_audio_amp_probe(void);
/* Reads each amplifier's register script (firmware/audio/aw882xx-<addr>.txt, scripts/stage-audio-firmware.py: the acf's Music
 * profile with Android's load masks) once. Bit per amplifier with a usable script (no script: never powered). */
unsigned wuji_audio_amp_load(void);
/* The amplifier phases, in order (each acts on the amplifiers the previous one left; bit per amplifier that reached it):
 *   WUJI_AMP_LOAD    soft reset, the script written and read back; powered down, muted (no I2S clock needed)
 *   WUJI_AMP_ON      PWDN = 0, PLL lock, AMPPD = 0, boost: still muted (the I2S bit clock must run)
 *   WUJI_AMP_UNMUTE  ULS_HMUTE and HMUTE off, VOL ramped from mute to the capped playing value (the DSP must stream zeros)
 *   WUJI_AMP_DOWN    every amplifier that is on: mute, 10 ms, TX off, AMPPD, PWDN (before the I2S stops; every error path) */
#define WUJI_AMP_DOWN   0
#define WUJI_AMP_LOAD   1
#define WUJI_AMP_ON     2
#define WUJI_AMP_UNMUTE 3
unsigned wuji_audio_amp_power(int phase);
/* SYSST and SYSINT of every amplifier that is on: bit per amplifier with a fault (UVLS, BSTOCS, OCDS, OTHS) or a failed read. The
 * caller mutes (WUJI_AMP_DOWN) on any bit; it runs this at least every 100 ms while an amplifier is on. */
unsigned wuji_audio_amp_check(void);
unsigned wuji_audio_amps_up(void);      /* a bit for each not known to be powered down, read back (the machine's sleep) */
/* Speaker protection policy (boot-arg baldur-audio-prot, default 1):
 *   1: integer fixed-point protection chain in submitRing() (no >>1, 0 dB makeup) + AW88461 VOL 0x030 (4.50 dB).
 *   0: conservative fallback >>1 (-6.02 dB) + AW88461 VOL 0x08b (unprotected loud mode is forbidden). */
bool wuji_audio_prot_enabled(void);
unsigned wuji_audio_amp_present_mask(void);
uint16_t wuji_audio_amp_target_vol(unsigned amp);
unsigned wuji_audio_amp_bop_target_mask(void);
unsigned wuji_audio_amp_bop_mask(void);
unsigned wuji_audio_amp_hw_valid_mask(void);
uint16_t wuji_audio_amp_hw_vol(unsigned amp);
void wuji_audio_amp_invalidate_hw(void);

/* ---- shared state for the boot log (BootLog.c prints these weak symbols; layout in WujiAudio.cpp) ---- */
extern volatile int32_t native_adsp_stats[16];
extern char native_adsp_text[96];
extern volatile int32_t native_audio_stats[16];
extern volatile uint32_t native_audio_amps[6][4];
extern volatile int32_t native_adsp_audio[8];
extern volatile int32_t native_audio_serve[8];

#ifdef __cplusplus
}
#endif
#endif
