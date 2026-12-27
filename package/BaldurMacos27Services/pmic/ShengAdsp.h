/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Clients of the audio DSP (AdspProbe.cpp): a client registers a GLINK channel by name at any time (before or after the DSP is up) and
 * gets its state and messages through callbacks that run on the DSP thread; they must not block (copy what they need and wake their own
 * thread). Sends are queued and go out from the DSP thread, so a caller never waits for the DSP. */
#ifndef SHENG_ADSP_H
#define SHENG_ADSP_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define SHENG_ADSP_MAX_MESSAGE 560u

typedef struct ShengAdspChannel ShengAdspChannel;
typedef struct {
    void (*state)(void *context, int up);
    void (*receive)(void *context, const uint8_t *data, uint32_t length);
    /* wuji, macOS builds: what became of a message of sheng_adsp_send_on, told before anything that arrives after it; and a message of
     * the remote's was thrown away (nobody knows whose). */
    void (*sent)(void *context, uint32_t ticket, int result);
    void (*lost)(void *context);
} ShengAdspClient;

/* Registers the channel; intent_size/intent_count are the receive buffers offered to the DSP. initiator: we open it (otherwise we answer
 * the DSP's open). Returns null when out of slots or memory. Weak-imported by clients: the DSP code may be absent from a build. */
ShengAdspChannel *sheng_adsp_channel(const char *name, uint32_t intent_size, uint32_t intent_count, int initiator,
                                     const ShengAdspClient *client, void *context);
/* Queues one message (at most SHENG_ADSP_MAX_MESSAGE bytes): 0 queued, -1 queue full or too big, -2 bad arguments. */
int sheng_adsp_send(ShengAdspChannel *channel, const void *data, uint32_t length);
/* wuji, macOS builds: the owners that share a PMIC GLINK channel have a queue each, so one that is full or stuck does not hold up the
 * others; sheng_adsp_send is the battery's. A message that is not in the FIFO at `until` (mach time) is dropped, and all of them when the
 * channel goes down. `sent` is told once for every message queued here (ticket is not 0). Returns as sheng_adsp_send. */
enum {SHENG_ADSP_BATTERY, SHENG_ADSP_UCSI, SHENG_ADSP_DP, SHENG_ADSP_LANES};
enum {SHENG_ADSP_SENT = 0, SHENG_ADSP_LATE = -1, SHENG_ADSP_DOWN = -2};
int sheng_adsp_send_on(ShengAdspChannel *channel, unsigned lane, const void *data, uint32_t length, uint64_t until, uint32_t ticket);
/* 1: taken back, it never goes out and `sent` is not told. 0: too late, `sent` has been told or is about to be. */
int sheng_adsp_cancel(ShengAdspChannel *channel, unsigned lane, uint32_t ticket);

#ifdef __cplusplus
}
#endif
#endif
