/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef BALDUR_MIC_HW_H
#define BALDUR_MIC_HW_H
#ifdef __cplusplus
extern "C" {
#endif

/* Powers WCD9395 rails (L15B_E0 1.8V, B1B_E0 bob1, L1G_E0 1.2V), pulses TLMM GPIO 161,
 * and maps TX/VA macro, swr2, and LPI TLMM windows. Safe in caller thread (uses RPMh mutex). */
int baldur_mic_hw_power_and_map(void);

/* Brings up VA/TX macro clocks, SoundWire swr2 (master port 3, lane 1), enumerates WCD9395 TX,
 * configures MICBIAS1 (1.8V) + ADC1 + TX DEC0 (SWR_MIC4), and activates SoundWire capture stream.
 * Call only after ADSP PRM HW_MACRO / HW_DCODEC / TX_CORE_MCLK clocks are granted. */
int baldur_mic_hw_bringup(void);

/* Starts TX macro DEC0 (48 kHz, +14 dB, 150 Hz startup HPF) and unmutes. */
int baldur_mic_hw_start_dec(void);

/* Drops startup 150 Hz HPF back to normal 75 Hz once settled. */
void baldur_mic_hw_hpf_settle(void);

/* Mutes (1) or unmutes (0) TX macro DEC0 PGA. */
void baldur_mic_hw_set_mute(int muted);

#ifdef __cplusplus
}
#endif
#endif
