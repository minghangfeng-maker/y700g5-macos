/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The external display's output (WujiDp.cpp, macOS builds, boot-arg wuji-dp=2 or 3): DisplayPort over the middle USB-C port. */
#ifndef WUJI_DP_H
#define WUJI_DP_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* WujiExtDisplay.cpp, once the second display is there: makes kern.wuji_dpout, and nothing else before somebody writes to it. automatic (wuji-dp=3):
 * from now on whatever monitor is plugged in is lit, as with kern.wuji_dpout=6. */
void wuji_dpout_start(bool automatic);

/* Whoever stops the built-in display's clocks (WujiDisplayStandby.cpp) first has the output stop: no new use begins, and 0 means that no
 * register of it is used any more, until resume. ETIMEDOUT: it has not stopped, nothing is held, and the clocks must stay on. */
int wuji_dpout_quiesce(uint32_t ms);
void wuji_dpout_resume(void);
/* The output's hardware is in use, or a kern.wuji_dpout is under way; not while the automatic one waits for a monitor. For the machine's sleep
 * (WujiSleep.cpp: refuse) and for whoever wants the combo PHY or the middle port (WujiUsb.cpp's host rounds: EBUSY). Any thread, no lock needed. */
bool wuji_dpout_busy(void);

/* WujiExtDisplay.cpp's workloop. The scanout is there between the display's plug and unplug, except while the screen is off, the link is trained
 * again or the monitor has just gone: then tick and show say so and the display goes on without it. */
struct wuji_dpout_tick {
	uint32_t frame;                              /* the display controller's count */
	uint32_t next_ns;                            /* until the one after it has begun, a little more */
	bool free;                                   /* what was shown last is on the screen; the next one can be shown */
};
bool wuji_dpout_tick(struct wuji_dpout_tick *);  /* false: no scanout */
/* Copies the picture (BGRA, w x h, 8-byte aligned) and has it fetched from the next frame on. 0, ENXIO no scanout or not one of that size, EBUSY not free. */
int wuji_dpout_show(const uint32_t *picture, uint32_t w, uint32_t h);
/* The display has another mode of those plugged in with. Its scanout is the one of before for a moment, then there is none, then the new one. */
void wuji_dpout_mode(uint32_t index);

/* WujiExtDisplay.cpp, for WujiDp.cpp's thread. */
struct ext_mode;
enum { WUJI_EXT_MODES = 8 };                     /* the most modes of one monitor, for every table of them on both sides */
struct wuji_ext_monitor {
	const struct ext_mode *mode;                 /* `modes` of them, 1 to WUJI_EXT_MODES; `now` is the one it runs at */
	uint32_t modes, now;
	const uint8_t *edid;                         /* 128 or 256 bytes, checked */
	uint32_t edid_bytes;
};
/* 0; EBUSY another display is plugged in, or what is left of one; EAGAIN not ready yet; EPERM WindowServer has exited with a display once. */
int wuji_extdisp_plug(const struct wuji_ext_monitor *);
int wuji_extdisp_unplug(void);                   /* no picture is given to wuji_dpout_show any more, and macOS has been told */
int wuji_extdisp_unplug_mode_switch(void);       /* mode renegotiation unplug: keeps PM/DP eligibility until re-plug/abort/timeout */
void wuji_extdisp_clear_mode_switch(void);       /* clear mode-switch eligibility flag without triggering L5 failsafe */
void wuji_extdisp_abort_mode_switch(void);       /* mode renegotiation gave up without re-plugging: clear flag & fire L5 failsafe */
bool wuji_extdisp_mode_switching(void);          /* lock-free check: mode renegotiation hold active and within timeout */
bool wuji_extdisp_plugged(void);                 /* still: WindowServer's exit and kern.wuji_extdisp=0 take it out as well */
uint32_t wuji_extdisp_refused(void);             /* frames of macOS' that do not fit the display, since one that did or since its mode is another */
void wuji_extdisp_repaint(void);                 /* the scanout is new: show the last picture again */
#ifdef __cplusplus
}
#endif
#endif
