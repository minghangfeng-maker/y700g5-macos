/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The DSP's sensor link (WujiSns.c, wuji-f bit 0x40; needs 0x4, whose thread starts the ADSP and owns its GLINK). */
#ifndef WUJI_SNS_H
#define WUJI_SNS_H
#include <stdint.h>
#include "QcomGlink.h"
#ifdef __cplusplus
extern "C" {
#endif

/* ---- the audio thread's side (WujiAudio.cpp), only while wuji-f has 0x40; none of these waits ---- */
/* Registers IPCRTR and fastrpcglink-apps-dsp on the link before its first poll (the library drops the OPEN of a channel it does not
 * know) and starts the sensor thread. 0, or -1: no sensors this boot, the link is unharmed. */
int wuji_sns_channels(QcomGlink *glink);
/* The sound's own bring-up is over: FastRPC and the SMMU may begin. */
void wuji_sns_serving(void);
/* Sends what the sensor thread queued, at most 2 messages a channel. gone: the DSP is dead (its fatal bit now, or a broken
 * link), or the audio thread ends; the sensor thread then ends too. */
void wuji_sns_service(QcomGlink *glink, int gone);
/* How long an idle audio thread may sleep: 2 ms while the DSP reads files (60 s at most), else 20; 250 without a registry (step -5), once the
 * sensors are off, and while they rest in the dark, but not while the machine wakes. */
uint32_t wuji_sns_idle_ms(void);
/* WujiAudio.cpp: wakes the audio thread to run wuji_sns_service. */
void wuji_audio_wake(void);

/* ---- kern.wuji_sns (BootDiagExport.c) ---- */
/* The step reached (docs/2026-12-22-autorotate-plan.md section 1: 2 channels .. 12 orientation), negative: failed in it. ENOTSUP: off. */
int wuji_sns_step(int *step);
/* 1 go on from the failed step, or look the sensor up again; 2 look it up without the registry; 3 log the state; 16..23 the axes
 * (WUJI_AXES_* + 16). Taken by the sensor thread. 0, EINVAL, ENOTSUP (off), EAGAIN (no ADSP yet), ENXIO (stopped for this boot). */
int wuji_sns_command(int command);

/* ---- the whole machine's sleep (WujiSleep.cpp) ---- */
/* The streams off, each word for it sent and granted, no request of the DSP left unserved, then no sample for 300 ms. 0; ENOTSUP: no sensors on this
 * image; ENXIO: they are dead; EAGAIN: they do not stream yet; ETIMEDOUT. The DSP and its link stay on. */
int wuji_sns_sleep(uint32_t limit_ms);
/* Looked at once more before the cores stop: all of it still so. */
int wuji_sns_still(void);
/* What came meanwhile is taken off the link first, then the sensors are looked up anew. woke: 1 a sample has come since, 0 not yet, -1 dead. */
void wuji_sns_wake(void);
int wuji_sns_woke(void);

#ifdef __cplusplus
}
#endif
#endif
