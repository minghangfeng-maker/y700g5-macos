// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) board stubs for optional wuji audio sub-modules
// not yet enabled (sensors). Mic (BaldurMic.c) and DP audio (WujiDpAudio.c) are live.
#include <stdbool.h>
#include <stdint.h>

#include "WujiSns.h"

extern "C" {

/* Sensors (not enabled on TB323FU yet). */
int wuji_sns_channels(QcomGlink *) { return -1; }
void wuji_sns_serving(void) {}
void wuji_sns_service(QcomGlink *, int) {}
uint32_t wuji_sns_idle_ms(void) { return 250u; }

}  // extern "C"
