/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Sound through the external display, macOS only: two graphs of the audio DSP, the hardware port and the stream in front of it, on a GPR port of their
 * own; the speaker and the microphones do not see them. Off until kern.wuji_dpaudio is written, and then only while a monitor with sound is on.
 *
 * The DSP's DisplayPort port reads registers behind the clocks of WujiDp.cpp's link, and nothing here can restart the DSP: without those clocks the
 * speaker, the microphones and the turning of the screen may go with it, until the next boot. So
 *   - nothing is opened without a grant, and each grant and revoke is an epoch: revoked is only released once this side has seen that epoch with
 *     nothing at the DSP and nothing on its way there;
 *   - a command counts as done from the moment it is sent. Only its own answer takes that back: a late one too, no answer never, nor a dead channel;
 *   - there is one command on its way at a time, and no token is used twice in a boot;
 *   - a CLOSE that is refused is tried again, less and less often, for good.
 * WujiDp.cpp keeps the clocks on until released. Both sides are under one lock, never held while anything is waited for.
 *
 * kern.wuji_dpaudio, root only. Written:
 *   0       off            6, 7    on, with 16 or 32 bits at the DSP's port
 *   2       a display that is none, for 60 s: macOS' side alone, the DSP hears nothing of it
 *   3, 4    a tone, 16 or 32 bits: a second left, a second right. Answers when it is over; without a monitor nothing is sent
 *   8, 9    set the display controller's audio source too, or not; while there is sound it goes off and on again for that
 * Read: the state.
 *
 * The graphs are UniXNU-OPPO's (WujiAudioReach.c); the timeline, the ring that is cleared as it is read and the steady lead are the speaker's
 * (WujiAudio.cpp, submitRing and syncPlayback).
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include "WujiLog.h"
#include "WujiDpAudio.h"
#include "WujiMic.h"

#define PORT        0x2004u                  /* the speaker's and the microphones' is 0x2001, the sensors' another service */
#define PERIOD      SHENG_AUDIO_PERIOD_FRAMES
#define RING        SHENG_AUDIO_RING_FRAMES
#define BLOCK       (PERIOD * 4u)            /* 10 ms, two channels, 16 bits */
/* All of them on their way, 80 ms: the audio thread is away for about 44 ms while the amplifiers unmute (WujiMic.c). */
#define BLOCKS      8u
#define ALL         ((1u << BLOCKS) - 1)
#define OFFSET      0xc000u                  /* in the DSP's buffer, behind the microphones' part */
#define DRIFT       (3 * (int64_t)PERIOD)
#define STALL_MS    500u
#define SLOW_MS     1000u                    /* an answer this late is told, */
#define LOST_MS     5000u                    /* and this late, only a restart may help */
#define KEEP_MS     5000u                    /* after macOS' stop, as the speaker */
#define FAKE_MS     60000u
#define TEST_MS     15000u
#define TOLD        4u                       /* so many refused closes go into the log; the longest pause between two is 1 s << TOLD */
_Static_assert(OFFSET >= WUJI_MIC_END && OFFSET + BLOCKS * BLOCK <= 0x10000, "our part of the DSP's buffer");
_Static_assert((RING & (RING - 1)) == 0 && SHENG_AUDIO_OUT_CHANNELS == 2, "a ring of whole frames");
_Static_assert(sizeof(ShengAudioDisplay) <= 4096, "one page");

enum { Idle, OpenBe, CfgBe, PrepBe, StartBe, OpenFe, CfgFe, Shmem, PrepFe, StartFe, Run, StopFe, CloseFe, StopBe, CloseBe, Again, Steps };
enum { BeOpen = 1, BeRuns = 2, FeOpen = 4, FeRuns = 8 };
enum { NoDevice, TestDevice, RealDevice };

/* A step's command, and what the DSP may hold: from the moment it is sent, and no more once it is refused, or done. */
static const struct { const char *name; uint32_t opcode; uint8_t sent, refused, done; } steps[Steps] = {
	[Idle] = {"idle", 0, 0, 0, 0},
	[OpenBe] = {"port open", WAR_OP_GRAPH_OPEN, BeOpen, BeOpen, 0},
	[CfgBe] = {"port config", WAR_OP_SET_CFG, 0, 0, 0},
	[PrepBe] = {"port prepare", WAR_OP_GRAPH_PREPARE, 0, 0, 0},
	[StartBe] = {"port start", WAR_OP_GRAPH_START, BeRuns, 0, 0},
	[OpenFe] = {"stream open", WAR_OP_GRAPH_OPEN, FeOpen, FeOpen, 0},
	[CfgFe] = {"stream config", WAR_OP_SET_CFG, 0, 0, 0},
	[Shmem] = {"stream format", WAR_OP_SET_CFG, 0, 0, 0},
	[PrepFe] = {"stream prepare", WAR_OP_GRAPH_PREPARE, 0, 0, 0},
	[StartFe] = {"stream start", WAR_OP_GRAPH_START, FeRuns, 0, 0},
	[Run] = {"running", 0, 0, 0, 0},
	[StopFe] = {"stream stop", WAR_OP_GRAPH_STOP, 0, 0, FeRuns},
	[CloseFe] = {"stream close", WAR_OP_GRAPH_CLOSE, 0, 0, FeOpen | FeRuns},
	[StopBe] = {"port stop", WAR_OP_GRAPH_STOP, 0, 0, BeRuns},
	[CloseBe] = {"port close", WAR_OP_GRAPH_CLOSE, 0, 0, BeOpen | BeRuns},
	[Again] = {"not closed", 0, 0, 0, 0},
};

LCK_GRP_DECLARE(dpaudio_grp, "wuji_dpaudio");
LCK_MTX_DECLARE(dpaudio_lock, &dpaudio_grp);
/* All under the lock. */
static struct {
	bool made, attached;
	WujiDpAudioLink link;
	void *descriptor[2];                 /* the page and the ring */
	ShengAudioDisplay *page;
	uint32_t *ring;                      /* a frame: left in the low half */
	/* Asked for. */
	unsigned mode;                       /* the bits of kern.wuji_dpaudio=6 and 7, 0 off */
	bool select;
	unsigned test, tone;                 /* a tone's bits, until it is through; its frame */
	bool test_over;
	int test_error;
	uint64_t fake;                       /* until then there is a display that is none */
	bool faking;                         /* and macOS plays to it */
	bool want;                           /* macOS plays, to this plug */
	uint64_t keep;                       /* until then as if it did */
	/* The monitor. */
	bool monitor, sound, gave_up;
	char name[16];
	uint32_t uid, plug, plugs;           /* plug: the page's number for macOS' device, 0 none; plugs: how many there were */
	unsigned device;
	/* The controller. */
	bool permit;
	uint32_t epoch, seen;
	/* The DSP. */
	unsigned step, bits, tries;
	uint8_t held;
	bool sent, answered, slow, gone, cut;    /* cut: the last command could not be sent, as the channel is down */
	uint32_t serial, token, status, said[Steps];
	uint32_t from;                       /* who has answered the port's OPEN, and answers a CLOSE */
	uint64_t since, again;               /* the command's time; when closing is tried again */
	/* The blocks: next is the timeline's period, slot and back count one graph's. */
	bool playing, filled, settled;
	uint32_t out, slot, back, slot_token[BLOCKS];
	uint64_t next, back_at;
	int64_t lead;
	uint32_t sent_all, back_all, bad, stale, stray, late, resyncs, peak;     /* stray: the stale ones in the log */
	const char *error;
	uint32_t detail;
} d;

static uint64_t
now_ms(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000;
}

/* ---- what macOS sees ---- */

/* The device, there or not, after anything it depends on has changed. */
static void
show(void)
{
	const unsigned is = !d.page || !d.ring || !d.attached || d.gone ? NoDevice : d.fake ? TestDevice :
	    d.monitor && d.sound && d.mode && !d.gave_up ? RealDevice : NoDevice;

	if (is == d.device) {
		return;
	}
	d.device = is;
	d.plug = is ? ++d.plugs : 0;
	d.want = d.faking = false;           /* what was asked of the one before */
	d.keep = 0;
	if (!d.page) {
		return;
	}
	const char *name = is == TestDevice ? "Display test" : d.name;
	__atomic_store_n(&d.page->seq, d.page->seq + 1, __ATOMIC_RELAXED);
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	d.page->plug = d.plug;
	d.page->uid = is == TestDevice ? 0 : d.uid;
	for (unsigned i = 0, end = 0; i < sizeof(d.name); i++) {
		end = end || !name[i];
		d.page->name[i] = end ? 0 : name[i];
	}
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	__atomic_store_n(&d.page->seq, d.page->seq + 1, __ATOMIC_RELEASE);
	WUJI_LOG("audio: display: device %u %s\n", d.plug ? d.plug : d.plugs, d.plug ? "is there" : "is gone");
}

static void
give_up(const char *what, uint32_t detail)
{
	d.error = what;
	d.detail = detail;
	WUJI_LOG("audio: display: FAILED: %s (%#x) at %s\n", what, detail, steps[d.step].name);
	if (d.test && !d.test_over) {
		d.test_over = true;
		d.test_error = EIO;
	} else if (!d.test) {
		d.gave_up = true;
		show();
	}
}

/* ---- the blocks ---- */

static const int16_t quarter[13] = {0, 538, 1068, 1579, 2063, 2511, 2917, 3273, 3572, 3811, 3984, 4090, 4125};     /* 1 kHz, -18 dBFS */

static int32_t
sine(uint32_t k)
{
	return k <= 12 ? quarter[k] : k <= 24 ? quarter[24 - k] : k <= 36 ? -quarter[k - 24] : -quarter[48 - k];
}

/* Half a second of nothing, for the monitor to wake; a second left, a second right; and nothing for as long as blocks are out. */
#define TONE_LEFT  24000u
#define TONE_RIGHT 72000u
#define TONE_END   120000u
#define TONE_OVER  (TONE_END + 2 * BLOCKS * PERIOD)

static uint32_t
tone(uint32_t at)
{
	if (at < TONE_LEFT || at >= TONE_END) {
		return 0;
	}
	const bool right = at >= TONE_RIGHT;
	const uint32_t v = (uint16_t)sine(at % 48);
	return right ? v << 16 : v;
}

/* The loudest sample yet. */
static uint32_t
loud(uint32_t v)
{
	const int32_t l = (int16_t)(uint16_t)v, r = (int16_t)(uint16_t)(v >> 16);

	d.peak = MAX(d.peak, (uint32_t)MAX(MAX(l, -l), MAX(r, -r)));
	return v;
}

static uint32_t *
frame(uint64_t n)
{
	return &d.ring[n & (RING - 1)];
}

/* The timeline's period n out of the ring, which is left empty: what macOS does not write in time is silence, and never what was there a turn before.
 * to: a block of the DSP's buffer, or nowhere. */
static void
take(uint64_t n, volatile uint32_t *to)
{
	const uint64_t end = (n + 1) * PERIOD;
	uint64_t recent;

	for (uint32_t i = 0; i < PERIOD; i++) {
		uint32_t *from = frame(n * PERIOD + i);
		const uint32_t v = loud(*from);
		*from = 0;
		if (to) {
			to[i] = v;
		}
	}
	nanoseconds_to_absolutetime(100000000ull, &recent);
	if (d.want && mach_absolute_time() - d.page->written_host < recent && d.page->written < end) {
		d.late++;
		d.page->late = d.page->late + 1;
	}
}

static uint64_t
period_now(void)
{
	return (wuji_audio_frames() + PERIOD - 1) / PERIOD;
}

static void
run_begin(uint64_t now)
{
	if (d.ring) {
		bzero(d.ring, RING * 4);
	}
	d.next = period_now();
	d.playing = true;
	d.filled = d.settled = false;
	d.out = d.slot = d.back = d.tone = 0;
	d.back_at = now;
}

/* With every block on its way the distance to what plays now is steady. Once the DSP's clock, which is the link's, has run away from ours by three
 * periods, the next period is set back to it. */
static void
follow(void)
{
	const int64_t lead = (int64_t)(d.next * PERIOD) - (int64_t)wuji_audio_frames(), off = lead - d.lead;

	if (d.out != ALL || d.back < 2 * BLOCKS || d.test) {
		return;
	}
	if (!d.settled) {
		d.lead = lead;
		d.settled = true;
	} else if (off > DRIFT || off < -DRIFT) {
		const uint64_t to = d.next - (uint64_t)(off / (int64_t)PERIOD);
		for (uint64_t at = d.next * PERIOD, i = 0; at + i < to * PERIOD && i < RING; i++) {
			*frame(at + i) = 0;          /* what is jumped over is not to be heard a turn later */
		}
		d.next = to;
		d.resyncs++;
	}
}

/* Every block that is back goes out again. false: that is all, or it has failed. */
static bool
run(uint64_t now)
{
	uint8_t b[WGPR_MAX_PACKET];

	if (!d.playing) {
		run_begin(now);
	}
	for (unsigned i = 0; i < BLOCKS; i++) {
		const uint32_t slot = d.slot % BLOCKS;
		if (d.out & 1u << slot) {
			break;
		}
		if (!d.filled) {
			volatile uint32_t *to = (volatile uint32_t *)(d.link.buffer + OFFSET + slot * BLOCK);
			if (d.test) {
				for (uint32_t f = 0; f < PERIOD; f++) {
					to[f] = loud(tone(d.tone++));
				}
			} else {
				take(d.next++, to);
			}
			__atomic_thread_fence(__ATOMIC_SEQ_CST);
			d.filled = true;
		}
		const uint32_t token = ++d.serial;
		const int sent = wuji_audio_try_send(b, wuji_ar_dp_write(b, sizeof(b), PORT, token, d.link.dsp + OFFSET + slot * BLOCK, d.link.handle, BLOCK));
		if (sent < 0) {
			give_up("the channel is down", 0);
			return false;
		}
		if (!sent) {
			break;
		}
		d.out |= 1u << slot;
		d.slot_token[slot] = token;
		d.filled = false;
		d.slot++;
		d.sent_all++;
	}
	follow();
	if (now - d.back_at >= STALL_MS) {
		give_up("no block comes back", d.back);
		return false;
	}
	if (d.test && d.tone >= TONE_OVER) {
		d.test_over = true;
		return false;
	}
	return true;
}

/* macOS plays to a display that is none: the ring empties as the time goes. */
static void
fake(uint64_t now)
{
	if (now >= d.fake) {
		WUJI_LOG("audio: display: the test is over: %u blocks taken, peak %u, late %u\n", d.back_all, d.peak, d.late);
		d.fake = 0;
		show();
		return;
	}
	if (!d.want) {
		d.faking = false;
		return;
	}
	if (!d.faking) {
		run_begin(now);
		d.playing = false;
		d.faking = true;
	}
	for (const uint64_t until = wuji_audio_frames() / PERIOD; d.next < until; d.back_all++) {
		take(d.next++, NULL);
	}
}

/* ---- the graphs ---- */

static uint32_t
build(uint8_t *b, uint32_t room, uint32_t token)
{
	const WarFormat in = {SHENG_AUDIO_RATE, 16, 2}, port = {SHENG_AUDIO_RATE, (uint16_t)d.bits, 2};

	switch (d.step) {
	case OpenBe: return wuji_ar_open_dp_device(b, room, PORT, token);
	case CfgBe: return wuji_ar_config_dp_device(b, room, PORT, token, &port);
	case OpenFe: return wuji_ar_open_dp_stream(b, room, PORT, token);
	case CfgFe: return wuji_ar_config_dp_stream(b, room, PORT, token, &in, &port);
	case Shmem: return wuji_ar_config_dp_shmem(b, room, PORT, token, &in);
	}
	return wuji_ar_graph_command(b, room, PORT, token, steps[d.step].opcode, d.step == PrepBe || d.step == StartBe || d.step == StopBe || d.step == CloseBe ?
	    WAR_SG_DP_DEVICE : WAR_SG_DP_STREAM);
}

/* The step's answer is there. */
static void
over(uint64_t now)
{
	const unsigned step = d.step;

	if (d.slow) {
		WUJI_LOG("audio: display: the answer to %s has come after %u ms\n", steps[step].name, (uint32_t)(now - d.since));
	}
	d.sent = d.answered = d.slow = false;
	d.said[step] = d.status;
	d.held &= (uint8_t)~(d.status ? steps[step].refused : steps[step].done);
	if (step < Run && d.status) {
		give_up("the DSP refuses", d.status);
	} else if (d.status && d.tries < TOLD) {
		WUJI_LOG("audio: display: the DSP refuses %s: %#x\n", steps[step].name, d.status);
	}
	d.step = step + 1;                   /* or turned round there, as nobody wants it any more */
}

/* What there is to stop or close in this step. */
static bool
needed(void)
{
	switch (d.step) {
	case StopFe: return d.held & FeRuns;
	case CloseFe: return d.held & FeOpen;
	case StopBe: return d.held & BeRuns;
	case CloseBe: return d.held & BeOpen;
	}
	return true;
}

static void
turn(uint64_t now, bool quiet)
{
	uint8_t b[WGPR_MAX_PACKET];

	if (d.sent && d.answered) {
		over(now);
	}
	if (d.sent) {                        /* nothing else is sent before its answer, however long that takes */
		if (!d.slow && now - d.since >= SLOW_MS) {
			d.slow = true;
			WUJI_LOG("audio: display: no answer to %s for %u ms: nothing new is opened, the link's clock stays on\n", steps[d.step].name, SLOW_MS);
		}
		return;
	}
	for (;;) {
		const unsigned bits = d.test ? d.test : d.mode;
		const bool go = d.permit && (d.test ? !d.test_over : d.plug && (d.want || (d.step != Idle && now < d.keep))) &&
		    (d.step == Idle || bits == d.bits);

		if (d.step <= Run && d.step != Idle && !go) {
			d.playing = false;
			d.step = StopFe;
		}
		switch (d.step) {
		case Idle:
			if (!go) {
				return;
			}
			d.bits = bits;
			for (unsigned i = 0; i < Steps; i++) {
				d.said[i] = ~0u;
			}
			d.step = OpenBe;
			continue;
		case Run:
			if (run(now)) {
				return;
			}
			continue;
		case Again:
			if (!d.held) {
				d.tries = 0;
				d.step = Idle;
				WUJI_LOG("audio: display: closed: %u blocks sent, %u back, late %u, peak %u\n", d.sent_all, d.back_all, d.late, d.peak);
				continue;
			}
			if (!d.again) {
				d.again = now + (1000u << MIN(d.tries, TOLD));
				if (d.tries++ < TOLD) {
					WUJI_LOG("audio: display: the DSP does not let go (%x): once more in a while, the link's clock stays on\n", d.held);
				}
			}
			if (now < d.again) {
				return;
			}
			d.again = 0;
			d.step = StopFe;
			continue;
		}
		if (!needed()) {
			d.step++;
			continue;
		}
		if (d.step < Run && quiet) {
			return;
		}
		const uint32_t token = ++d.serial;
		const int sent = wuji_audio_try_send(b, build(b, sizeof(b), token));
		d.cut = sent < 0;
		if (sent < 0 && d.step < Run) {
			give_up("the channel is down", 0);
			continue;
		}
		if (sent <= 0) {                 /* on the way down it is tried for good */
			return;
		}
		d.held |= steps[d.step].sent;
		d.token = token;
		d.since = now;
		d.sent = true;
		return;
	}
}

/* Nothing of ours is at the DSP, nor on its way there: the one way to Idle is through Again with nothing held, and nothing is sent in between. */
static bool
at_rest(void)
{
	return d.step == Idle;
}

void
wuji_dpaudio_turn(bool quiet, bool gone)
{
	lck_mtx_lock(&dpaudio_lock);
	const uint64_t now = now_ms();

	if (gone && !d.gone) {
		d.gone = true;
		d.fake = 0;
		if (!at_rest() || d.test || d.plug) {
			give_up("the DSP is gone", 0);
		}
		show();                      /* no device any more in this boot */
	}
	if (d.fake) {
		fake(now);
	}
	if (!d.gone) {
		turn(now, quiet);
	}
	if (at_rest()) {
		if (!d.permit) {
			d.seen = d.epoch;
		}
		if (d.test_over) {
			d.test = 0;
		}
	}
	if (d.page) {                        /* after run_begin() has emptied the ring */
		__atomic_store_n(&d.page->ring, (d.playing && !d.test) || d.faking ? ShengAudioRingOpen : ShengAudioRingShut, __ATOMIC_RELEASE);
	}
	lck_mtx_unlock(&dpaudio_lock);
}

/* An answer that is none of ours: the first few are told, with what they were held against. at: the block's place in our part of the buffer. */
static void
stray(const WarAnswer *a, uint32_t at)
{
	if (d.stray >= TOLD) {
		return;
	}
	d.stray++;
	WUJI_LOG("audio: display: stale answer %x (to %x) from %x token %x status %x block %x high %x handle %x\n", a->opcode, a->result_opcode, a->src_port,
	    a->token, a->status, at < BLOCKS * BLOCK ? at : ~0u, (uint32_t)((a->address - d.link.dsp - OFFSET - at) >> 32), a->handle);
	WUJI_LOG("audio: display: waiting at %s: token %x from %x, blocks %x handle %x\n", steps[d.step].name, d.sent && !d.answered ? d.token : 0, d.from, d.out,
	    d.link.handle);
}

bool
wuji_dpaudio_answer(const WarAnswer *a)
{
	if (a->dst_port != PORT) {
		return false;
	}
	lck_mtx_lock(&dpaudio_lock);
	const uint32_t at = (uint32_t)a->address - (uint32_t)(d.link.dsp + OFFSET), slot = at / BLOCK;
	unsigned refused = BLOCKS;
	bool ours = false;

	if (a->opcode == WAR_OP_WRITE_DONE) {
		ours = d.playing && a->src_port == WAR_IID_DP_SHMEM && a->handle == d.link.handle && !(at % BLOCK) && slot < BLOCKS &&
		    a->address == d.link.dsp + OFFSET + at && (d.out & 1u << slot) && a->token == d.slot_token[slot];
		if (ours) {
			d.out &= ~(1u << slot);
			d.back++;
			d.back_all++;
			d.back_at = now_ms();
		}
		if (ours && a->status) {
			d.bad++;
			give_up("a block comes back with an error", a->status);
		}
	} else if (a->opcode == WGPR_OP_BASIC_RESULT && a->result_opcode == WAR_OP_WRITE) {
		for (unsigned i = 0; i < BLOCKS && d.playing; i++) {
			refused = (d.out & 1u << i) && a->token == d.slot_token[i] ? i : refused;
		}
		ours = refused < BLOCKS;
		if (ours && a->status) {
			d.bad++;
			give_up("a block is refused", a->status);
		}
	} else if (a->opcode == WGPR_OP_BASIC_RESULT) {
		ours = d.sent && !d.answered && a->token == d.token && a->result_opcode == steps[d.step].opcode &&
		    (a->result_opcode != WAR_OP_GRAPH_CLOSE || a->src_port == d.from);     /* the one the clocks go by */
		if (ours) {
			d.status = a->status;
			d.answered = true;
			d.from = d.step == OpenBe ? a->src_port : d.from;
		}
	}
	d.stale += !ours;
	if (!ours && (d.playing || (a->opcode != WAR_OP_WRITE_DONE && a->result_opcode != WAR_OP_WRITE))) {     /* else the last blocks, after a stop */
		stray(a, at);
	}
	lck_mtx_unlock(&dpaudio_lock);
	return true;
}

uint32_t
wuji_dpaudio_idle_ms(uint32_t ms)
{
	lck_mtx_lock(&dpaudio_lock);
	const bool busy = !at_rest() || d.fake || (d.permit && (d.test || d.want));
	lck_mtx_unlock(&dpaudio_lock);
	return busy ? MIN(ms, 10u) : ms;
}

bool
wuji_dpaudio_idle(void)
{
	lck_mtx_lock(&dpaudio_lock);
	const bool idle = at_rest() && !d.fake;
	lck_mtx_unlock(&dpaudio_lock);
	return idle;
}

/* ---- the display's side ---- */

void
wuji_dpaudio_present(const char *name, uint32_t uid, bool sound)
{
	char clean[sizeof(d.name)];
	unsigned n = 0, end = 0;

	for (; n < sizeof(clean) - 1 && name[n]; n++) {
		clean[n] = name[n] < 0x20 || name[n] > 0x7e ? ' ' : name[n];
		end = clean[n] == ' ' ? end : n + 1;
	}
	bzero(&clean[end], sizeof(clean) - end);
	if (!end) {
		strlcpy(clean, "Display", sizeof(clean));
	}
	lck_mtx_lock(&dpaudio_lock);
	if (!d.monitor || d.uid != uid || d.sound != sound || strncmp(d.name, clean, sizeof(clean))) {
		d.monitor = false;               /* another one: the device of the one before goes first */
		d.fake = 0;
		show();
		d.monitor = true;
		d.sound = sound;
		d.gave_up = false;
		d.uid = uid;
		memcpy(d.name, clean, sizeof(clean));
		show();
		WUJI_LOG("audio: display: monitor '%s' takes %s\n", clean, sound ? "sound" : "NO sound");
	}
	lck_mtx_unlock(&dpaudio_lock);
}

void
wuji_dpaudio_absent(void)
{
	lck_mtx_lock(&dpaudio_lock);
	d.monitor = false;
	show();
	if (d.test && !d.test_over) {
		d.test_over = true;
		d.test_error = ENODEV;
	}
	lck_mtx_unlock(&dpaudio_lock);
	wuji_audio_wake();
}

bool
wuji_dpaudio_asked(void)
{
	lck_mtx_lock(&dpaudio_lock);
	const bool asked = d.attached && d.monitor && d.sound && !d.gone && (d.test || (d.mode && !d.gave_up));
	lck_mtx_unlock(&dpaudio_lock);
	return asked;
}

bool
wuji_dpaudio_select(void)
{
	lck_mtx_lock(&dpaudio_lock);
	const bool select = d.select;
	lck_mtx_unlock(&dpaudio_lock);
	return select;
}

void
wuji_dpaudio_failed(void)
{
	lck_mtx_lock(&dpaudio_lock);
	give_up("the display controller does not take it", 0);
	d.gave_up = true;                    /* for a tone too: what it needs is the same */
	show();
	lck_mtx_unlock(&dpaudio_lock);
	wuji_audio_wake();
}

void
wuji_dpaudio_grant(void)
{
	lck_mtx_lock(&dpaudio_lock);
	const bool news = !d.permit;
	if (news) {
		d.permit = true;
		d.epoch++;
	}
	lck_mtx_unlock(&dpaudio_lock);
	if (news) {                          /* it is said again ten times a second */
		wuji_audio_wake();
	}
}

void
wuji_dpaudio_revoke(void)
{
	lck_mtx_lock(&dpaudio_lock);
	const bool news = d.permit;
	if (news) {
		d.permit = false;
		d.epoch++;
	}
	lck_mtx_unlock(&dpaudio_lock);
	if (news) {
		wuji_audio_wake();
	}
}

bool
wuji_dpaudio_released(void)
{
	lck_mtx_lock(&dpaudio_lock);
	const bool released = !d.permit && d.seen == d.epoch;
	lck_mtx_unlock(&dpaudio_lock);
	return released;
}

/* ---- the plug-in's side ---- */

int
wuji_dpaudio_request(bool start)
{
	int error = 0;

	lck_mtx_lock(&dpaudio_lock);
	if (!start) {
		d.keep = d.want ? now_ms() + KEEP_MS : d.keep;
		d.want = false;
	} else if (d.plug && d.page->start == d.plug) {
		d.want = true;
	} else {
		error = -1;
	}
	lck_mtx_unlock(&dpaudio_lock);
	wuji_audio_wake();
	return error;
}

void *
wuji_dpaudio_memory(unsigned which, void *descriptor, void *bytes)
{
	lck_mtx_lock(&dpaudio_lock);
	if (descriptor && !d.descriptor[which]) {
		d.descriptor[which] = descriptor;
		if (which) {
			d.ring = (uint32_t *)bytes;
		} else {
			d.page = (ShengAudioDisplay *)bytes;
			d.page->version = SHENG_AUDIO_DISPLAY_VERSION;
			d.page->ring_frames = RING;
			d.page->lead_frames = SHENG_AUDIO_DISPLAY_LEAD;
			d.page->ring = ShengAudioRingShut;
			__atomic_store_n(&d.page->magic, SHENG_AUDIO_DISPLAY_MAGIC, __ATOMIC_RELEASE);
		}
		show();
	}
	void *const is = d.descriptor[which];
	lck_mtx_unlock(&dpaudio_lock);
	return is;
}

/* ---- kern.wuji_dpaudio ---- */

/* The tone's whole way: WujiDp.cpp sees that it is asked for and turns the controller's sound on, the audio thread plays, both take it back. */
static int
test(unsigned bits)
{
	int error = 0;

	lck_mtx_lock(&dpaudio_lock);
	if (!d.attached) {
		error = EAGAIN;
	} else if (!d.monitor || !d.sound) {
		error = ENODEV;
	} else if (d.test || d.want || d.fake || !at_rest() || d.gone) {
		error = EBUSY;
	} else {
		d.test = bits;
		d.test_over = false;
		d.test_error = 0;
		d.error = NULL;
		d.sent_all = d.back_all = d.stale = d.bad = d.peak = 0;
	}
	lck_mtx_unlock(&dpaudio_lock);
	if (error) {
		return error;
	}
	wuji_audio_wake();
	for (uint32_t ms = 0;; ms += 20) {
		IOSleep(20);
		lck_mtx_lock(&dpaudio_lock);
		const bool through = !d.test;
		if (ms >= TEST_MS && !d.test_over) {     /* nobody has given the controller, or it plays for ever */
			d.test_over = true;
			d.test_error = ETIMEDOUT;
		}
		error = d.test_error;
		lck_mtx_unlock(&dpaudio_lock);
		if (through) {
			return error;
		}
		if (ms >= TEST_MS + SLOW_MS) {
			return ETIMEDOUT;
		}
	}
}

static int
command(unsigned value)
{
	int error = 0;

	if (value == 3 || value == 4) {
		return test(value == 3 ? 16 : 32);
	}
	lck_mtx_lock(&dpaudio_lock);
	switch (value) {
	case 0:
		d.mode = 0;
		d.fake = 0;
		if (d.test && !d.test_over) {
			d.test_over = true;
			d.test_error = ECANCELED;
		}
		show();
		break;
	case 2:
		if (!d.attached) {
			error = EAGAIN;
		} else if (!d.page || !d.ring) {
			error = ENXIO;               /* no plug-in that knows of it */
		} else if (d.plug || d.test || d.permit || !at_rest() || d.gone) {
			error = EBUSY;
		} else {
			d.fake = now_ms() + FAKE_MS;
			d.back_all = d.peak = d.late = 0;
			show();
		}
		break;
	case 6: case 7:
		d.mode = value == 6 ? 16 : 32;
		d.fake = 0;
		if (d.gave_up) {
			d.gave_up = false;
			d.error = NULL;
		}
		show();
		break;
	case 8: case 9:
		d.select = value == 8;
		break;
	default:
		error = EINVAL;
	}
	lck_mtx_unlock(&dpaudio_lock);
	if (!error) {
		WUJI_LOG("audio: display: kern.wuji_dpaudio=%u\n", value);
		wuji_audio_wake();
	}
	return error;
}

static size_t
text(char *to, size_t room)
{
	const uint64_t now = now_ms();
	size_t at = 0;
#define ADD(...) (at += (size_t)scnprintf(to + at, room - at, __VA_ARGS__))
	lck_mtx_lock(&dpaudio_lock);
	const uint32_t waiting = d.sent ? (uint32_t)(now - d.since) : 0;
	const bool stuck = waiting >= LOST_MS || d.tries >= 3 || ((d.gone || d.cut) && !at_rest());
	ADD("state=%s mode=%u test=%u select=%u%s\n", d.gone ? "the DSP is gone" : d.fake ? "test display" : steps[d.step].name, d.mode, d.test, d.select,
	    stuck ? " STUCK: the display's clock stays on, restart the tablet" : "");
	if (d.error) {
		ADD("error=%s (%#x)\n", d.error, d.detail);
	}
	ADD("monitor=%s%s%s sound=%u device=%u wanted=%u permit=%u released=%u\n", d.monitor ? "'" : "", d.monitor ? d.name : "none", d.monitor ? "'" : "",
	    d.monitor && d.sound, d.plug, d.want, d.permit, !d.permit && d.seen == d.epoch);
	ADD("held=%x waiting_ms=%u answers=", d.held, waiting);
	for (unsigned i = OpenBe; i < Again; i++) {
		if (i != Run) {
			ADD(d.said[i] == ~0u ? "- " : "%x ", d.said[i]);
		}
	}
	ADD("\nbits=%u blocks sent=%u back=%u bad=%u stale=%u late=%u resyncs=%u peak=%u lead=%d\n", d.bits, d.sent_all, d.back_all, d.bad, d.stale, d.late,
	    d.resyncs, d.peak, (int)d.lead);
	lck_mtx_unlock(&dpaudio_lock);
#undef ADD
	return at + 1;
}

static int
handler(__unused struct sysctl_oid *oid, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char line[768];

	if (!kauth_cred_issuser(kauth_cred_get())) {
		return EPERM;
	}
	if (!req->newptr) {
		return SYSCTL_OUT(req, line, text(line, sizeof(line)));
	}
	if (!req->newlen || req->newlen > 2) {
		return EINVAL;
	}
	line[1] = 0;
	const int error = SYSCTL_IN(req, line, req->newlen);
	return error ? error : line[0] < '0' || line[0] > '9' || line[1] ? EINVAL : command((unsigned)(line[0] - '0'));
}

SYSCTL_DECL(_kern);
static struct sysctl_oid oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = "wuji_dpaudio",
	.oid_handler = handler,
	.oid_fmt = "A",
	.oid_descr = "",
	.oid_version = SYSCTL_OID_VERSION,
};

void
wuji_dpaudio_init(void)
{
	if (!d.made) {
		d.made = true;
		for (unsigned i = 0; i < Steps; i++) {
			d.said[i] = ~0u;
		}
		sysctl_register_oid(&oid);
	}
}

void
wuji_dpaudio_attach(const WujiDpAudioLink *link)
{
	lck_mtx_lock(&dpaudio_lock);
	d.link = *link;
	d.attached = true;
	show();
	lck_mtx_unlock(&dpaudio_lock);
}
