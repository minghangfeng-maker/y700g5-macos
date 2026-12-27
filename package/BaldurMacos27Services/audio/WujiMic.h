/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The built-in digital microphones (WujiMic.c, wuji-f 0x4; wuji-mic=0 leaves them out): the audio thread's side, called by WujiAudio.cpp.
 * Without the argument wuji_mic_init says 0 and nothing else here is called. */
#ifndef WUJI_MIC_H
#define WUJI_MIC_H
#include <stdint.h>
#include "ShengAudioAbi.h"
#include "WujiAudioReach.h"
#ifdef __cplusplus
extern "C" {
#endif

#define WUJI_MIC_END 0xbc00u         /* of the DSP's buffer: behind it is WujiDpAudio.c's part */
typedef struct {
	const volatile uint8_t *buffer;  /* the DSP's 64 KB buffer as mapped here; playback uses its first 15360 bytes */
	uint64_t dsp;                    /* its address at the DSP, and the DSP's map handle */
	uint32_t handle;
	int16_t *ring;                   /* the plug-in's capture ring and control page */
	ShengAudioControl *ctl;
} WujiMicLink;

/* 1 unless wuji-mic=0: the state made, kern.wuji_mic registered; no hardware. Once a boot. */
int wuji_mic_init(void);
/* The path is up: from here on the audio thread calls turn and answer. */
void wuji_mic_attach(const WujiMicLink *link);
/* The supplies and the register windows, once a boot, in the thread of whoever asks for the microphone (an RPMh vote may take a
 * while, and the audio thread never waits). 0 or an errno. */
int wuji_mic_prepare(void);
/* One step of the recording: at most one command sent, never a wait. want / gen: the plug-in's request and how many times it asked;
 * quiet: the speaker is starting, stopping or in a command of its own (only buffers are sent then); gone: the DSP is dead. */
void wuji_mic_turn(int want, uint32_t gen, int quiet, int gone);
/* Every answer of the DSP, on arrival (it sends nothing). 1: it was the microphone's, the speaker must not see it. */
int wuji_mic_answer(const WarAnswer *a);
/* How long an idle audio thread may sleep, given what it would sleep without us. */
uint32_t wuji_mic_idle_ms(uint32_t ms);
/* No recording, nor one that starts or ends, none asked for by kern.wuji_mic, nobody at the supplies, and nothing the DSP may still hold
 * (locked for this boot). */
int wuji_mic_idle(void);

/* ---- WujiAudio.cpp ---- */
/* One packet to the DSP now: 1 sent, 0 no room yet, -1 the channel is down. */
int wuji_audio_try_send(const uint8_t *packet, uint32_t length);
uint64_t wuji_audio_frames(void);        /* the shared timeline's frame that plays now */
void wuji_audio_wake(void);
int wuji_audio_asleep(void);             /* the machine goes to sleep, or has not come back: no supply is touched */
extern volatile int32_t native_audio_stats[16], native_audio_sync[5];

#ifdef __cplusplus
}
#endif
#endif
