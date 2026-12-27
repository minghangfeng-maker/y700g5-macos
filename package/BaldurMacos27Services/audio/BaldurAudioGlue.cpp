// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) board stubs for optional wuji audio sub-modules
// not yet enabled in M7.4b (sensors, PDM mic, DP audio).
#include <stdbool.h>
#include <stdint.h>
#include <sys/errno.h>

#include "WujiDpAudio.h"
#include "WujiMic.h"
#include "WujiSns.h"

extern "C" {

/* Sensors (not enabled on M7.4b). */
int wuji_sns_channels(QcomGlink *) { return -1; }
void wuji_sns_serving(void) {}
void wuji_sns_service(QcomGlink *, int) {}
uint32_t wuji_sns_idle_ms(void) { return 250u; }

/* Mic (TB323FU uses WCD9395 SoundWire, not PDM DMIC; wired in follow-up). */
int wuji_mic_init(void) { return 0; }
void wuji_mic_attach(const WujiMicLink *) {}
int wuji_mic_prepare(void) { return ENOTSUP; }
void wuji_mic_turn(int, uint32_t, int, int) {}
int wuji_mic_answer(const WarAnswer *) { return 0; }
uint32_t wuji_mic_idle_ms(uint32_t ms) { return ms; }
int wuji_mic_idle(void) { return 1; }

/* External DP audio (wired in M7.5). */
void wuji_dpaudio_init(void) {}
void wuji_dpaudio_attach(const WujiDpAudioLink *) {}
void wuji_dpaudio_turn(bool, bool) {}
bool wuji_dpaudio_answer(const WarAnswer *) { return false; }
uint32_t wuji_dpaudio_idle_ms(uint32_t ms) { return ms; }
bool wuji_dpaudio_idle(void) { return true; }
int wuji_dpaudio_request(bool) { return ENODEV; }
void *wuji_dpaudio_memory(unsigned, void *, void *) { return nullptr; }

}  // extern "C"
