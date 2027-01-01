/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * TB323FU ("baldur") built-in analog microphone (WCD9395 on SoundWire swr2 -> LPASS TX macro
 * DEC0 -> ADSP AudioReach TX_CODEC_DMA_TX_3 -> ShengAudio capture ring).
 *
 * State machine follows WujiMic.c directly (non-blocking inside WujiAudio.cpp's thread,
 * sharing the ADSP 64 KiB DMA buffer at MIC_OFFSET 0x8000..0xbc00).
 * Hardware bring-up (WCD9395 + swr2 + TX/VA macro) is delegated to BaldurMicHw.cpp.
 *
 * Boot-arg: wuji-mic=1 (default ON; 0 disables).
 * Sysctl:   kern.wuji_mic (root write-only):
 *   1   ADSP PRM macro/dcodec/clock votes test
 *   2   WCD9395 + swr2 hardware bring-up test
 *   16  2-second capture self-test (logs peak/mean/nonzero without touching CoreAudio ring)
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <IOKit/IOLib.h>
#include <pexpert/pexpert.h>
#include <stdbool.h>
#include <string.h>

#include "BaldurMicHw.h"
#include "WujiLog.h"
#include "WujiMic.h"

#define COUNT(a)        (sizeof(a) / sizeof((a)[0]))
#define MIC_PORT        0x2001u
#define MIC_TOKEN       0x80000000u
#define MIC_OFFSET      0x8000u
#define MIC_PERIOD      SHENG_AUDIO_PERIOD_FRAMES
#define MIC_BYTES       (MIC_PERIOD * 2u)
#define MIC_READS       8u
#define MIC_ANSWER_MS   2000u
#define MIC_LOST        3u
#define MIC_DRAIN_MS    100u
#define MIC_HPF_MS      300u
#define MIC_SETTLE_MS   100u
#define MIC_TEST_BLOCKS 200u
#define MIC_DRIFT       (3 * (int64_t)MIC_PERIOD)
_Static_assert(MIC_OFFSET + 2u * MIC_READS * MIC_BYTES == WUJI_MIC_END, "mic half of DSP buffer");

enum { TestVotes = 1, TestHw = 2, TestRecord = 16 };

enum {
	StIdle, StMacro, StDcodec, StClkTx, StClkVa, StClkRxTx, StHwBringup,
	StOpenDev, StCfgDev, StOpenStream, StCfgStream, StPrepDev, StStartDec,
	StPrepStream, StStartDev, StStartStream, StRun,
	StStopStream, StStopDev, StDrain, StHwMute, StCloseStream, StCloseDev,
	StUnclkRxTx, StUnclkVa, StUnclkTx, StUnDcodec, StUnMacro, StEnd
};
enum { HasMacro = 1, HasDcodec = 2, HasClk = 4, HasDev = 32, HasStream = 64, HasGraph = 128 };

static const uint32_t kClk[3] = { WAR_CLK_TX_CORE_MCLK, WAR_CLK_VA_CORE_MCLK, WAR_CLK_RX_TX_CORE_MCLK };
static const struct { uint32_t hz, attribute; } kRate[3] = {
	{ 19200000u, 1u }, { 9600000u, 1u }, { 19200000u, 0u }
};

struct mic {
	WujiMicLink link;
	uint32_t attached;
	int power;
	uint32_t ask;
	int result;
	unsigned step, test;
	int error;
	bool locked, failed, leak;
	uint32_t failed_gen, gen;
	uint32_t held, lost, refused;
	bool trying, sent, answered;
	uint32_t token, serial, status, attempt;
	uint64_t since;
	uint32_t said[5], took[3];
	uint64_t dec_at, hpf_at, data_at;
	bool running, settled, done;
	uint32_t round, next, out;
	uint32_t slot_token[2 * MIC_READS];
	uint32_t read_refused;
	uint64_t pos;
	int64_t base;
	uint32_t returned, off, resyncs, shorts, bad, stale;
	uint32_t blocks, samples, nonzero;
	uint64_t sum;
	int32_t low, high;
};

static struct mic *mic;
LCK_GRP_DECLARE(baldur_mic_grp, "baldur_mic");
LCK_MTX_DECLARE(baldur_mic_power_lock, &baldur_mic_grp);
LCK_MTX_DECLARE(baldur_mic_test_lock, &baldur_mic_grp);

static uint64_t
now_ms(void)
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000ULL;
}

static void
run_begin(struct mic *m, uint64_t now)
{
	m->running = true;
	m->settled = m->done = false;
	m->hpf_at = 0;
	m->round++;
	m->next = m->out = m->read_refused = 0;
	m->returned = m->off = m->resyncs = m->shorts = m->bad = 0;
	m->blocks = m->samples = m->nonzero = 0;
	m->sum = 0;
	m->low = INT16_MAX;
	m->high = INT16_MIN;
	m->base = 0;
	m->data_at = now;
	baldur_mic_hw_set_mute(0);
	if (!m->test) {
		memset(m->link.ring, 0, SHENG_AUDIO_RING_FRAMES * sizeof(int16_t));
		m->pos = wuji_audio_frames();
		m->link.ctl->in_frames = 0;
		m->link.ctl->in_late = 0;
		__atomic_store_n(&m->link.ctl->in_written, m->pos, __ATOMIC_RELEASE);
		__atomic_or_fetch(&m->link.ctl->state, ShengAudioInputRunning, __ATOMIC_ACQ_REL);
	}
}

static void
run_end(struct mic *m)
{
	if (m->running && !m->test) {
		__atomic_and_fetch(&m->link.ctl->state, ~(uint32_t)ShengAudioInputRunning, __ATOMIC_ACQ_REL);
	}
	m->running = false;
}

static void
put_sample(struct mic *m, uint64_t at, int16_t v)
{
	m->link.ring[at % SHENG_AUDIO_RING_FRAMES] = v;
}

static void
sync_capture(struct mic *m, uint32_t count)
{
	const int64_t gap = (int64_t)(wuji_audio_frames() - m->pos);
	const int64_t drift = gap - m->base;

	if (m->returned == 0 && gap > (int64_t)count) {
		m->pos += (uint64_t)gap - count;
	} else if (m->returned == 2u * MIC_READS) {
		m->base = gap;
	} else if (m->returned > 2u * MIC_READS) {
		m->off = (drift > MIC_DRIFT || drift < -MIC_DRIFT) ? (m->off + 1u) : 0u;
		if (m->off == MIC_READS) {
			for (int64_t i = 0; i < drift && i < SHENG_AUDIO_RING_FRAMES; i++) {
				put_sample(m, m->pos + (uint64_t)i, 0);
			}
			m->pos += (uint64_t)drift;
			m->off = 0;
			m->resyncs++;
			native_audio_sync[3] = native_audio_sync[3] + 1;
		}
	}
	m->returned++;
}

static void
captured(struct mic *m, const WarAnswer *a)
{
	const uint32_t at = (uint32_t)a->address - (uint32_t)(m->link.dsp + MIC_OFFSET);
	const uint32_t slot = at / MIC_BYTES;
	const uint64_t now = now_ms();
	uint32_t count = 0;

	if ((at % MIC_BYTES) != 0 || slot >= 2u * MIC_READS || !(m->out & (1u << slot)) ||
	    ((a->token & MIC_TOKEN) && a->token != m->slot_token[slot])) {
		m->stale++;
		return;
	}
	m->out &= ~(1u << slot);
	if (!m->running) {
		return;
	}
	if (!a->status) {
		count = MIN(a->data_bytes, MIC_BYTES) / 2u;
	}
	if (count < MIC_PERIOD) {
		m->shorts++;
		native_audio_sync[3] = native_audio_sync[3] + (1 << 16);
	}
	if (!count) {
		if (++m->bad <= 3u) {
			WUJI_LOG("audio: mic: empty buffer status=%#x bytes=%u/%u\n", a->status, a->data_bytes, MIC_BYTES);
		}
		m->link.ctl->in_late = m->link.ctl->in_late + 1u;
		return;
	}
	m->data_at = now;
	if (!m->test) {
		sync_capture(m, count);
	}
	__atomic_thread_fence(__ATOMIC_ACQUIRE);
	const volatile int16_t *from = (const volatile int16_t *)(m->link.buffer + MIC_OFFSET + slot * MIC_BYTES);
	const bool counts = !m->test || (m->settled && now - m->hpf_at >= MIC_SETTLE_MS);
	for (uint32_t i = 0; i < count; i++) {
		const int16_t v = from[i];
		if (!m->test) {
			put_sample(m, m->pos + i, v);
		}
		if (counts) {
			m->low = MIN(m->low, v);
			m->high = MAX(m->high, v);
			m->sum += (uint64_t)(v < 0 ? -(int32_t)v : v);
			m->nonzero += (v != 0);
		}
	}
	if (!m->test) {
		m->pos += count;
		__atomic_store_n(&m->link.ctl->in_written, m->pos, __ATOMIC_RELEASE);
		m->link.ctl->in_frames = m->link.ctl->in_frames + count;
	}
	if (counts) {
		m->samples += count;
		m->blocks++;
		m->done = m->test && m->samples >= MIC_TEST_BLOCKS * MIC_PERIOD;
	}
}

static void
give_reads(struct mic *m)
{
	uint8_t b[WGPR_MAX_PACKET];

	if (m->read_refused) {
		m->error = EIO;
	}
	for (unsigned n = 0; n < 4u && !m->error && !m->done; n++) {
		const uint32_t slot = (m->round & 1u) * MIC_READS + (m->next % MIC_READS);
		if (m->out & (1u << slot)) {
			break;
		}
		const uint32_t token = MIC_TOKEN | (++m->serial & ~MIC_TOKEN);
		const int sent = wuji_audio_try_send(b, wuji_ar_read(
			b, sizeof(b), MIC_PORT, token,
			m->link.dsp + MIC_OFFSET + slot * MIC_BYTES, m->link.handle, MIC_BYTES));
		if (sent < 0) {
			m->error = EIO;
		}
		if (sent <= 0) {
			break;
		}
		m->out |= (1u << slot);
		m->slot_token[slot] = token;
		m->next++;
	}
}

static void
run(struct mic *m, uint64_t now, int quiet)
{
	if (!m->running) {
		if (quiet) {
			return;
		}
		run_begin(m, now);
	}
	/*
	 * The HPF settle strobes a TX macro register and busy-waits 1 ms. While the speaker is
	 * starting/stopping (quiet) only capture buffers may be serviced, so defer the settle
	 * until the quiet window ends; the startup 150 Hz corner simply stays a little longer.
	 */
	if (!m->settled && !quiet && now - m->dec_at >= MIC_HPF_MS) {
		baldur_mic_hw_hpf_settle();
		m->hpf_at = now;
		m->settled = true;
	}
	if (!m->read_refused && now - m->data_at >= MIC_ANSWER_MS) {
		WUJI_LOG("audio: mic: no data after %u ms (out=%#x)\n", MIC_ANSWER_MS, m->out);
		m->error = ENODATA;
	}
	give_reads(m);
}

static uint32_t
held_bit(unsigned step)
{
	switch (step) {
	case StMacro: case StUnMacro: return HasMacro;
	case StDcodec: case StUnDcodec: return HasDcodec;
	case StClkTx: case StUnclkTx: return HasClk;
	case StClkVa: case StUnclkVa: return HasClk << 1;
	case StClkRxTx: case StUnclkRxTx: return HasClk << 2;
	case StOpenDev: case StCloseDev: return HasDev;
	case StOpenStream: case StCloseStream: return HasStream;
	}
	return 0;
}

static uint32_t
build(const struct mic *m, uint8_t *b, uint32_t token)
{
	const WarFormat f = { SHENG_AUDIO_RATE, 16, 1 };
	const uint32_t n = WGPR_MAX_PACKET, bit = held_bit(m->step);
	uint32_t op = 0, sg = WAR_SG_MIC;

	if (m->step > StRun && bit && !(m->held & bit)) {
		return 0;
	}
	switch (m->step) {
	case StMacro:
		return (native_audio_stats[11] & 0xff) ? wuji_ar_prm_vote(b, n, WAR_PRM_IID, token, WAR_HW_MACRO, 1) : 0;
	case StDcodec:
		return (native_audio_stats[11] & 0xff00) ? wuji_ar_prm_vote(b, n, WAR_PRM_IID, token, WAR_HW_DCODEC, 1) : 0;
	case StClkTx: case StClkVa: case StClkRxTx:
		return wuji_ar_prm_clock(b, n, WAR_PRM_IID, token, kClk[m->step - StClkTx],
		                         kRate[m->attempt].hz, kRate[m->attempt].attribute);
	case StOpenDev:    return wuji_ar_open_mic_device(b, n, MIC_PORT, token);
	case StCfgDev:     return wuji_ar_config_mic_device(b, n, MIC_PORT, token, &f, WAR_LPAIF_RXTX, WAR_CODEC_TX3, 1);
	case StOpenStream: return wuji_ar_open_capture_stream(b, n, MIC_PORT, token);
	case StCfgStream:  return wuji_ar_config_capture_stream(b, n, MIC_PORT, token, &f);
	case StPrepStream: sg = WAR_SG_CAPTURE; __attribute__((fallthrough));
	case StPrepDev:    op = WAR_OP_GRAPH_PREPARE; break;
	case StStartStream: sg = WAR_SG_CAPTURE; __attribute__((fallthrough));
	case StStartDev:   op = WAR_OP_GRAPH_START; break;
	case StStopStream: sg = WAR_SG_CAPTURE; __attribute__((fallthrough));
	case StStopDev:    op = (m->held & HasGraph) ? WAR_OP_GRAPH_STOP : 0; break;
	case StCloseStream: sg = WAR_SG_CAPTURE; __attribute__((fallthrough));
	case StCloseDev:   op = WAR_OP_GRAPH_CLOSE; break;
	case StUnclkRxTx: case StUnclkVa: case StUnclkTx:
		return wuji_ar_prm_clock(b, n, WAR_PRM_IID, token, kClk[StUnclkTx - m->step], 0, 0);
	case StUnDcodec:   return wuji_ar_prm_vote(b, n, WAR_PRM_IID, token, WAR_HW_DCODEC, 0);
	case StUnMacro:    return wuji_ar_prm_vote(b, n, WAR_PRM_IID, token, WAR_HW_MACRO, 0);
	}
	return op ? wuji_ar_graph_command(b, n, MIC_PORT, token, op, sg) : 0;
}

static void
go(struct mic *m, unsigned step)
{
	m->step = step;
	m->trying = m->sent = m->answered = false;
	m->attempt = 0;
}

static void
holds(struct mic *m)
{
	switch (m->step) {
	case StPrepDev: m->held |= HasGraph; break;
	case StStopDev: m->held &= ~(uint32_t)HasGraph; break;
	default:
		if (m->step < StRun) m->held |= held_bit(m->step);
		else m->held &= ~held_bit(m->step);
	}
}

static void
command_over(struct mic *m)
{
	const uint32_t bit = held_bit(m->step);
	const uint32_t status = m->answered ? m->status : ~0u;
	const unsigned vote = m->step - StMacro;

	if (vote < COUNT(m->said)) {
		m->said[vote] = status;
	}
	if (!m->answered) {
		m->lost++;
		m->locked = m->lost >= MIC_LOST;
		WUJI_LOG("audio: mic step %u: no answer (%u)%s\n", m->step, m->lost, m->locked ? ": locked" : "");
	} else if (status) {
		m->refused++;
		WUJI_LOG("audio: mic step %u: refused status=%#x\n", m->step, status);
		if (m->step < StRun) {
			m->held &= ~bit;
		}
	}
	if (m->step > StRun) {
		m->leak |= status && bit;
		go(m, m->step + 1u);
	} else if (!status) {
		if (m->step >= StClkTx && m->step <= StClkRxTx) {
			m->took[m->step - StClkTx] = m->attempt + 1u;
		}
		go(m, m->step + 1u);
	} else if (m->answered && m->step >= StClkTx && m->step <= StClkRxTx && m->attempt + 1u < COUNT(kRate)) {
		m->attempt++;
		m->trying = m->sent = m->answered = false;
	} else {
		m->error = m->answered ? EIO : ETIMEDOUT;
	}
}

static void
begin(struct mic *m, unsigned test, uint32_t gen)
{
	m->test = test;
	m->gen = gen;
	m->error = 0;
	m->held = m->refused = 0;
	m->stale = m->shorts = m->bad = 0;
	m->blocks = m->samples = 0;
	memset(m->said, 0, sizeof(m->said));
	memset(m->took, 0, sizeof(m->took));
	go(m, StMacro);
}

static void
end(struct mic *m)
{
	const bool ran = m->blocks != 0;

	if (m->test == TestVotes || m->error) {
		WUJI_LOG("audio: mic votes macro=%#x dcodec=%#x clks=%#x/%#x/%#x (took %u/%u/%u)\n",
		         m->said[0], m->said[1], m->said[2], m->said[3], m->said[4],
		         m->took[0], m->took[1], m->took[2]);
	}
	if (m->leak) {
		m->locked = true;
		m->error = m->error ? m->error : EIO;
	}
	WUJI_LOG("audio: mic %s %u: result=%d blocks=%u peak=%d mean=%u nonzero=%u/%u range=%d..%d "
	         "short=%u bad=%u stale=%u lag=%d resyncs=%u refused=%u lost=%u%s\n",
	         m->test ? "test" : "recording", m->test, m->error, m->blocks,
	         ran ? MAX(m->high, -m->low) : 0,
	         ran ? (uint32_t)(m->sum / m->samples) : 0u,
	         ran ? m->nonzero : 0u, m->samples,
	         ran ? m->low : 0, ran ? m->high : 0,
	         m->shorts, m->bad, m->stale,
	         ran ? (int)m->base : 0, ran ? m->resyncs : 0u,
	         m->refused, m->lost, m->locked ? ", LOCKED" : "");
	if (m->test) {
		__atomic_store_n(&m->result, m->error, __ATOMIC_RELEASE);
	} else {
		m->failed = (m->error != 0);
		m->failed_gen = m->gen;
	}
	go(m, StIdle);
}

void
wuji_mic_turn(int want, uint32_t gen, int quiet, int gone)
{
	struct mic *m = mic;
	if (!m) return;
	const uint64_t now = now_ms();
	const uint32_t ask = __atomic_load_n(&m->ask, __ATOMIC_ACQUIRE);

	if (gone && !m->locked) {
		m->locked = true;
		WUJI_LOG("audio: mic: DSP gone\n");
		if (m->step != StIdle) {
			m->error = ENXIO;
			run_end(m);
			go(m, StEnd);
		}
	}
	if (ask) {
		__atomic_store_n(&m->ask, 0, __ATOMIC_RELAXED);
		if (m->step != StIdle || m->locked) {
			__atomic_store_n(&m->result, m->locked ? ENXIO : EBUSY, __ATOMIC_RELEASE);
		} else {
			begin(m, ask, gen);
		}
	}
	if (m->step == StIdle) {
		if (!want || m->locked || (m->failed && m->failed_gen == gen) || __atomic_load_n(&m->power, __ATOMIC_ACQUIRE)) {
			return;
		}
		begin(m, 0, gen);
	}
	if (m->sent) {
		if (!m->answered && now - m->since < MIC_ANSWER_MS) {
			return;
		}
		command_over(m);
	}
	for (;;) {
		if (m->step <= StRun && (m->error || m->done || (!m->test && !want) ||
		    (m->step == StHwBringup && m->test == TestVotes) ||
		    (m->step == StOpenDev && m->test == TestHw))) {
			m->done = false;
			run_end(m);
			go(m, StStopStream);
		}
		switch (m->step) {
		case StHwBringup: {
			if (quiet) {
				return;
			}
			const int rc = baldur_mic_hw_bringup();
			if (rc != 0) {
				WUJI_LOG("audio: mic: WCD9395 bringup failed rc=%d\n", rc);
				m->error = EIO;
				continue;
			}
			go(m, m->step + 1u);
			continue;
		}
		case StStartDec: {
			if (quiet) {
				return;
			}
			const int rc = baldur_mic_hw_start_dec();
			if (rc != 0) {
				WUJI_LOG("audio: mic: TX DEC0 start failed rc=%d\n", rc);
				m->error = EIO;
				continue;
			}
			m->dec_at = now;
			go(m, m->step + 1u);
			continue;
		}
		case StRun:
			run(m, now, quiet);
			if (m->error) continue;
			return;
		case StDrain:
			if (!m->trying) {
				m->trying = true;
				m->since = now;
			}
			if (m->out && !m->locked && now - m->since < MIC_DRAIN_MS) {
				return;
			}
			m->out = 0;
			go(m, m->step + 1u);
			continue;
		case StHwMute:
			if (quiet) {
				return;
			}
			if (!m->locked) {
				baldur_mic_hw_set_mute(1);
			}
			go(m, m->step + 1u);
			continue;
		case StEnd:
			end(m);
			return;
		}

		uint8_t b[WGPR_MAX_PACKET];
		const uint32_t token = MIC_TOKEN | (++m->serial & ~MIC_TOKEN);
		const uint32_t length = m->locked ? 0u : build(m, b, token);
		if (!length) {
			go(m, m->step + 1u);
			continue;
		}
		if (quiet) {
			return;
		}
		if (!m->trying) {
			m->trying = true;
			m->since = now;
		}
		m->token = token;
		const int sent = wuji_audio_try_send(b, length);
		if (sent > 0) {
			m->sent = true;
			m->since = now;
			holds(m);
			return;
		}
		if (sent == 0 && now - m->since < MIC_ANSWER_MS) {
			return;
		}
		command_over(m);
	}
}

int
wuji_mic_answer(const WarAnswer *a)
{
	struct mic *m = mic;
	if (!m || !m->attached) {
		return 0;
	}
	const bool basic = (a->opcode == WGPR_OP_BASIC_RESULT);
	const uint32_t op = basic ? a->result_opcode : a->opcode;

	if (op == WAR_OP_READ_DONE) {
		captured(m, a);
		return 1;
	}
	if (op == WAR_OP_READ) {
		if (a->status && m->running) {
			m->read_refused = a->status;
			WUJI_LOG("audio: mic buffer refused status=%#x\n", a->status);
		}
		return 1;
	}
	const bool prm = (op == WAR_OP_PRM_REQUEST || op == WAR_OP_PRM_RELEASE ||
	                  op == WAR_OP_PRM_REQUEST_DONE || op == WAR_OP_PRM_RELEASE_DONE);
	if (!prm && !(a->token & MIC_TOKEN)) {
		return 0;
	}
	if (m->sent && !m->answered && a->token == m->token && !(prm && basic && !a->status)) {
		m->answered = true;
		m->status = a->status;
	}
	return 1;
}

uint32_t
wuji_mic_idle_ms(uint32_t ms)
{
	if (!mic || mic->step == StIdle) return ms;
	return MIN(ms, mic->step == StRun ? 10u : 2u);
}

int
wuji_mic_idle(void)
{
	if (!mic) return 1;
	if (mic->step != StIdle || mic->locked || __atomic_load_n(&mic->ask, __ATOMIC_ACQUIRE) ||
	    !lck_mtx_try_lock(&baldur_mic_power_lock)) {
		return 0;
	}
	lck_mtx_unlock(&baldur_mic_power_lock);
	if (!lck_mtx_try_lock(&baldur_mic_test_lock)) {
		return 0;
	}
	lck_mtx_unlock(&baldur_mic_test_lock);
	return 1;
}

int
wuji_mic_prepare(void)
{
	struct mic *m = mic;
	if (!m) return ENOTSUP;

	lck_mtx_lock(&baldur_mic_power_lock);
	int err = m->power;
	if (err && wuji_audio_asleep()) {
		err = EBUSY;
	} else if (err) {
		const int rc = baldur_mic_hw_power_and_map();
		err = (rc == 0) ? 0 : EIO;
		WUJI_LOG("audio: mic WCD9395 power+map -> rc=%d err=%d\n", rc, err);
		__atomic_store_n(&m->power, err, __ATOMIC_RELEASE);
	}
	lck_mtx_unlock(&baldur_mic_power_lock);
	return err;
}

static int
mic_command(int value)
{
	struct mic *m = mic;
	if (!m) return ENODEV;
	if (value != TestVotes && value != TestHw && value != TestRecord) {
		return EINVAL;
	}
	if (!__atomic_load_n(&m->attached, __ATOMIC_ACQUIRE)) {
		return EAGAIN;
	}
	int err = wuji_mic_prepare();
	if (err) return err;
	if (!lck_mtx_try_lock(&baldur_mic_test_lock)) {
		return EBUSY;
	}
	if (wuji_audio_asleep()) {
		lck_mtx_unlock(&baldur_mic_test_lock);
		return EBUSY;
	}
	__atomic_store_n(&m->result, -1, __ATOMIC_RELAXED);
	__atomic_store_n(&m->ask, (uint32_t)value, __ATOMIC_RELEASE);
	wuji_audio_wake();
	err = -1;
	for (unsigned t = 0; t < 1000u && err == -1; t++) {
		IOSleep(20);
		err = __atomic_load_n(&m->result, __ATOMIC_ACQUIRE);
	}
	__atomic_store_n(&m->ask, 0, __ATOMIC_RELEASE);
	lck_mtx_unlock(&baldur_mic_test_lock);
	return err == -1 ? ETIMEDOUT : err;
}

static int
mic_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int value = 0;
	if (!req->newptr) return EPERM;
	const int err = SYSCTL_IN(req, &value, sizeof(value));
	return err ? err : mic_command(value);
}

SYSCTL_DECL(_kern);
static struct sysctl_oid baldur_mic_oid = {
	.oid_parent  = &sysctl__kern_children,
	.oid_number  = OID_AUTO,
	.oid_kind    = CTLTYPE_INT | CTLFLAG_WR | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name    = "wuji_mic",
	.oid_handler = mic_sysctl,
	.oid_fmt     = "I",
	.oid_descr   = "",
	.oid_version = SYSCTL_OID_VERSION,
};

int
wuji_mic_init(void)
{
	uint32_t on = 1u;
	(void)PE_parse_boot_argn("wuji-mic", &on, sizeof(on));
	if (on != 1u) {
		return 0;
	}
	struct mic *m = (struct mic *)IOMallocZeroData(sizeof(*m));
	if (!m) return 0;
	m->power = -1;
	mic = m;
	sysctl_register_oid(&baldur_mic_oid);
	WUJI_LOG("audio: WCD9395 mic initialized (kern.wuji_mic ready)\n");
	return 1;
}

void
wuji_mic_attach(const WujiMicLink *link)
{
	if (!mic || !link) return;
	mic->link = *link;
	__atomic_store_n(&mic->attached, 1u, __ATOMIC_RELEASE);
}
