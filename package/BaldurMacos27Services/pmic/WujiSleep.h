/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The whole machine's timed sleep (WujiSleep.cpp); nothing at all without the boot-arg wuji-sleep=1 or 2. */
#ifndef WUJI_SLEEP_H
#define WUJI_SLEEP_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void wuji_sleep_probe(void);                        /* LegacyDisplayProbe.cpp, once */
/* kern.wuji_sleep (BootDiagExport.c). */
int wuji_sleep_command(const char *text);           /* "N", "ok ROUND NUMBER", "hang", "key N [SECONDS]" or "try N SECONDS"; only asks, never waits for the sleep */
int wuji_sleep_text(char *text, size_t size, size_t *length);
#define WUJI_SLEEP_TEXT 3072u
/* Not 0 from the moment a round is asked for until it is over: nothing that the sleep does not stop may begin meanwhile. A driver looks with
 * its own lock held and answers EBUSY; WujiSleep.cpp sets it first and then asks each driver, under that lock, whether it is busy. */
extern volatile uint32_t wuji_sleep_hold;           /* BootDiagExport.c */
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
bool wuji_sleep_called_off(void);                   /* WujiSleep.cpp, for the Wi-Fi's thread before it cuts the network, and WujiMpss.c: the round goes no further */
#else
static inline bool wuji_sleep_called_off(void) {return false;}   /* no WujiSleep.cpp there */
#endif
#ifdef __cplusplus
/* Whoever uses the tablet, macOS only. ButtonProbe.cpp counts: each press of the power key, each touch, "key 0". */
extern volatile uint32_t wuji_off_turns;
static inline bool wuji_input_dark(void) {return __atomic_load_n(&wuji_off_turns, __ATOMIC_ACQUIRE) & 1u;}
uint32_t wuji_power_turn(void);  /* odd also during the panel's wake */
extern volatile uint32_t wuji_inputs;
bool wuji_user_input(void);                         /* one more. What asks for a dark display or a sleep is off by that; true: something did */
bool wuji_sleep_give_up(void);                      /* WujiSleep.cpp, for the one above; true: a round is on its way, down or up */
void wuji_power_ask(uint32_t inputs);               /* the display is to go dark, unless there has been an input since that one */
extern volatile uint32_t wuji_dark_spell;           /* 0: lit; else each stretch of dark has another number, bit 0: asked for, and no input since */
/* The power key's interrupt, for WujiSleep.cpp. */
#define WUJI_KEY_INTID 778u                         /* PDC pin 1: the SPMI arbiter's interrupt (SPI 746) */
extern volatile int32_t wuji_key_state;             /* 1: ready; 0: not yet, or not asked for; below: the step that failed */
int wuji_key_news(bool clear);                      /* 0: up, and not pressed since it was last cleared; 1: down, or pressed; -errno. Any thread */
bool wuji_key_wakes(void);                          /* the boot core, interrupts off: the key is the one that raised the line */
#endif
static inline int wuji_sleep_holds(void) {return __atomic_load_n(&wuji_sleep_hold, __ATOMIC_SEQ_CST) != 0;}
#ifdef __cplusplus
}
#endif
#endif
