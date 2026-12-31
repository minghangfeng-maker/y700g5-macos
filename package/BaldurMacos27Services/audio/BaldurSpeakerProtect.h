/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Pure integer fixed-point speaker protection chain for TB323FU dual AW88461
 * smart amplifiers (48 kHz stereo). Zero floating-point / FPU instructions.
 *
 * Mirrors upstream tb323fu-linux 60-tb323fu-speakers.conf calibrated against
 * the Android SKTune + MBDRC 520 mA battery current envelope:
 *   1. Per-channel 2nd-order Butterworth HPF @ 120 Hz (Q = 0.7071)
 *   2. Gentle stereo-linked compressor (2.5:1 @ -12 dBFS, knee 8 dB, 0 dB makeup,
 *      10 ms attack / 200 ms release, 50% RMS / 50% peak detector — transparent
 *      unity gain at low/mid macOS volume levels)
 *   3. Slow thermal RMS cap (10:1 @ -14 dBFS, knee 3 dB, 0 dB makeup,
 *      150 ms attack / 1000 ms release, pure RMS detector)
 *   4. Look-ahead peak limiter @ -1.0 dBFS (64-sample / 1.33 ms look-ahead,
 *      50 ms release, hard -1.0 dBFS safety ceiling)
 */
#ifndef BALDUR_SPEAKER_PROTECT_H
#define BALDUR_SPEAKER_PROTECT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BALDUR_SPK_PROT_SAMPLE_RATE 48000u
#define BALDUR_SPK_PROT_LOOKAHEAD   64u
#define BALDUR_SPK_PROT_LIMIT_S16   29204  /* floor(32768 * 10^(-1/20)) = -1.00 dBFS */

typedef struct {
    int64_t z1;
    int64_t z2;
} BaldurSpkHpfCh;

typedef struct {
    BaldurSpkHpfCh hpf[2];

    /* Stage 2: compressor detectors & smoothed gain reduction */
    uint64_t comp_rms_pwr[2]; /* Q30 per-channel RMS mean-square power (max drives stereo-linked GR) */
    uint32_t comp_peak_env;   /* Q23 fast peak follower */
    int32_t  comp_gr_q16;     /* Q16 dB smoothed gain reduction (<= 0) */

    /* Stage 3: slow thermal RMS cap detector & smoothed gain reduction */
    uint64_t cap_rms_pwr[2];  /* Q30 per-channel RMS mean-square power (max drives stereo-linked GR) */
    int32_t  cap_gr_q16;      /* Q16 dB smoothed gain reduction (<= 0) */

    /* Stage 4: look-ahead peak limiter */
    int32_t  delay_l[BALDUR_SPK_PROT_LOOKAHEAD];
    int32_t  delay_r[BALDUR_SPK_PROT_LOOKAHEAD];
    uint32_t delay_pk[BALDUR_SPK_PROT_LOOKAHEAD];
    uint32_t delay_pos;
    uint32_t lim_gain;       /* Q24 linear gain, unity = (1u << 24) */

    /* Lightweight telemetry counters */
    uint64_t comp_hits;
    uint64_t rms_hits;
    uint64_t lim_hits;
    uint32_t peak_in;
    uint32_t peak_out;
} BaldurSpkProt;

void baldur_spk_prot_init(BaldurSpkProt *p);
/* Cold reset: clears audio filters, delay line, and all thermal/dynamics envelopes. */
void baldur_spk_prot_reset(BaldurSpkProt *p);
/* Stream-boundary reset: always clears HPF and look-ahead audio delay line to prevent
 * cross-stream clicks, while decaying thermal/dynamics memory by elapsed_ms of silence. */
void baldur_spk_prot_stream_reset(BaldurSpkProt *p, uint64_t elapsed_ms);

/* Single-channel 2nd-order Butterworth HPF @ 120 Hz (Q23 in -> Q23 out). */
int64_t baldur_spk_hpf_step(BaldurSpkHpfCh *ch, int64_t x_q23);

/* Process one stereo frame in-place (int16 range in int32_t; safely clamps any int32_t input). */
void baldur_spk_prot_process_frame(BaldurSpkProt *p, int32_t *l, int32_t *r);

#ifdef __cplusplus
}
#endif

#endif /* BALDUR_SPEAKER_PROTECT_H */
