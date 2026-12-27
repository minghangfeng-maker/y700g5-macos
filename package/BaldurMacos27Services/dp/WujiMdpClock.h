/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The display controller's own clock, which both displays run from (WujiMdpClock.c): who needs how much of it. */
#ifndef WUJI_MDP_CLOCK_H
#define WUJI_MDP_CLOCK_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum wuji_mdp_user { MdpPanel, MdpExternal, MdpUsers };
/*
 * At least kHz while `who` is using it; 0 takes that back. 337000 as the boot loader left it, 404400, 505500, 600000 or 650000. Sleeps: no lock may be held.
 * 0: it runs that fast, and does until this user takes it back or asks for less. Else an errno: it runs as before, or, with ETIMEDOUT, maybe slower; what
 * `who` had asked for before still holds. ERANGE: more than there is. EAGAIN: not now, ask again: the panel is dark, or the
 * boot's survey is not over, or its transfers did not stop, or (MdpPanel) the external display is on. Others: the clock is not as it should be;
 * ETIMEDOUT may stay so until the next boot (an update that does not end is left alone), and 337000 and less go on. One call at a time for each user.
 * It changes only while the panel's transfers stand still, about one frame, on the standby's thread:
 *   MdpExternal: any thread, but only while its own stream is stopped, for more and for less; 0 any time, and that takes effect when wuji_dpout_busy() ends.
 *   MdpPanel: that thread itself, with the transfers stopped.
 */
int wuji_mdp_clock(enum wuji_mdp_user who, uint32_t kHz);

/* For WujiDisplayStandby.cpp. due: there is something to change now. change: does it; the transfers stand still, or do not (still false: whoever waits hears
 * EAGAIN). told: whoever waits hears what has come of it. going: the panel's transfers go on, or were to stand still anyway; until that was so once after a
 * change the external display is not told of success. state: MHz | vote << 16 | last errno << 24, 0: nobody has ever asked for more than the boot loader's. */
bool wuji_mdp_due(void);
int wuji_mdp_change(bool still);
void wuji_mdp_told(bool going);
uint32_t wuji_mdp_state(void);
void wuji_display_look(void);              /* WujiDisplayStandby.cpp: its thread looks at all this now */
#ifdef __cplusplus
}
#endif
#endif
