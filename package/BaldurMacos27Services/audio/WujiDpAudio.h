/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Sound through the external display (WujiDpAudio.c), macOS only. Three sides: the thread of the display's output (WujiDp.cpp) has the hardware and
 * gives permission, the audio thread (WujiAudio.cpp) has the DSP, and macOS' plug-in asks through the service. Any thread may call anything here;
 * nothing waits. */
#ifndef WUJI_DP_AUDIO_H
#define WUJI_DP_AUDIO_H
#include <stdbool.h>
#include <stdint.h>
#include "ShengAudioAbi.h"
#include "WujiAudioReach.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	volatile uint8_t *buffer;        /* the DSP's 64 KB buffer as mapped here: what is behind the speaker's and the microphones' part is ours */
	uint64_t dsp;                    /* its address at the DSP, and the DSP's map handle */
	uint32_t handle;
} WujiDpAudioLink;

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
/* ---- WujiDp.cpp's thread ---- */
/* A monitor is lit and macOS has it; the same one again changes nothing. sound: its EDID says that it takes any. */
void wuji_dpaudio_present(const char *name, uint32_t uid, bool sound);
/* It is gone: macOS' device goes at once, and what was asked of it is void. */
void wuji_dpaudio_absent(void);
/* Whether the controller is to carry sound; no more once it has failed, until the next plug or a new kern.wuji_dpaudio. */
bool wuji_dpaudio_asked(void);
void wuji_dpaudio_failed(void);          /* the controller does not take it */
bool wuji_dpaudio_select(void);          /* and the display controller's audio source is to be set too (kern.wuji_dpaudio=8) */
/* From here on the DSP may use the controller. Until revoke, and then until released() says so, the link's and the pixel clock must run: the DSP's
 * port reads registers behind them, and nothing here can restart the DSP. */
void wuji_dpaudio_grant(void);
void wuji_dpaudio_revoke(void);
/* The audio thread has seen the last revoke, and the DSP has said of everything it was given that it is closed. */
bool wuji_dpaudio_released(void);

/* ---- WujiAudio.cpp ---- */
void wuji_dpaudio_init(void);            /* kern.wuji_dpaudio; no hardware. Once a boot */
void wuji_dpaudio_attach(const WujiDpAudioLink *link);
/* One step: at most one command and eight buffers sent, never a wait. quiet: the speaker is starting, stopping or in a command of its own (nothing is
 * opened then); gone: the DSP is dead. */
void wuji_dpaudio_turn(bool quiet, bool gone);
/* Every answer of the DSP, on arrival. true: it was for our port, whether anything was waiting for it or not; the others must not see it. */
bool wuji_dpaudio_answer(const WarAnswer *a);
uint32_t wuji_dpaudio_idle_ms(uint32_t ms);     /* how long an idle audio thread may sleep, given what it would sleep without us */
bool wuji_dpaudio_idle(void);            /* nothing of ours is at the DSP or on its way there */
int wuji_dpaudio_request(bool start);    /* the plug-in's; 0 accepted */
/* The descriptor of the page (0) or the ring (1), or NULL. With one, zeroed: taken if there is none yet; the answer is the one in use. */
void *wuji_dpaudio_memory(unsigned which, void *descriptor, void *bytes);
#else
static inline void wuji_dpaudio_init(void) {}
static inline void wuji_dpaudio_attach(const WujiDpAudioLink *link) {(void)link;}
static inline bool wuji_dpaudio_answer(const WarAnswer *a) {(void)a; return false;}
static inline uint32_t wuji_dpaudio_idle_ms(uint32_t ms) {return ms;}
static inline bool wuji_dpaudio_idle(void) {return true;}
#endif

#ifdef __cplusplus
}
#endif
#endif
