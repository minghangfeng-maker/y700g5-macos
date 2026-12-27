/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* What waits longer while the screen is dark (WujiDisplayStandby.cpp); on iPadOS never. bit: of kern.wuji_idle. */
#ifndef WUJI_IDLE_H
#define WUJI_IDLE_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
bool wuji_dark(int32_t bit);
/* IOSleep(lit); in the dark up to dark ms, and over at once when the screen lights up or the switch is written. */
void wuji_nap(int32_t bit, unsigned lit, unsigned dark);
void wuji_idle_look(void);      /* one of the two has changed */
void wuji_sns_look(void);       /* WujiSns.c, for the one above */
#ifdef __cplusplus
}
#endif
#endif
