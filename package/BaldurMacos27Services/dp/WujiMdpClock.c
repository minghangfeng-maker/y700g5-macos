/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * WujiMdpClock.h. MDP_CLK_SRC of DISP_CC divides PLL0, which nothing else runs from: 1011 MHz by 3 as the boot loader left it, by 2.5 or by 2; or 1800 or 1950 MHz
 * by 3, the vendor's two highest steps (Linux' dispcc-kaanapali.c: it divides by 3 always). More of it needs more voltage: mmcx.lvl is voted first, to the top
 * for the two between, which the vendor does not have, else to the vendor's level (kaanapali.dtsi, mdp_opp_table), and withdrawn last. The withdrawal lowers
 * nothing as long as nobody else has a vote: what the boot loader voted cannot be read (Sm8850Rpmh.c). The two highest are for 8 GB/s to the external display,
 * which with the built-in one's is more than the boot loader's vote for the memory: SH0 and MC0 go to the top with them.
 * Until somebody asks for more than 337 MHz nothing here is allocated, mapped, read or written.
 */
#include <sys/errno.h>
#include <mach/mach_time.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include "WujiLog.h"
#include "WujiMdpClock.h"
#include "Sm8850Platform/Sm8850Rpmh.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
bool wuji_dpout_busy(void);   /* WujiDp.cpp */

static bool mdp_standby_seen;

#define MDP_CC_PA    0x9ba2000u
#define MDP_CMD      0x8164u   /* bit 0: update, 1: root on whatever hangs on it, 4: written and not updated, 31: the root is off */
#define MDP_CFG      0x8168u   /* 12:8 of it the source, 1: PLL0; 4:0: twice the divider, less one */
#define MDP_BUSY     (1u << 31 | 1u << 4 | 1u)
#define MDP_ENDS_US  20000u    /* for an update, at most: the panel's transfers stand still, three frames */
#define MDP_LOCK_US  1500u     /* for PLL0, as Linux has it */
#define MDP_WAIT_MS  1000u     /* for the standby's thread: it waits up to 0.5 s for one thing at a time, or 4 s for the external display itself */

struct mdp_clock {
	IOLock *lock;
	volatile uint32_t *cc;
	uint32_t want[MdpUsers];
	uint32_t ask;          /* MdpExternal's, while it waits for the standby's thread */
	uint32_t served;       /* the ask that answer is for */
	uint32_t khz;          /* read back last; stuck: at least */
	int answer, error;     /* to the one that waits; of the last change, 0 or an errno */
	bool up;               /* that was to a faster one: if it failed, less can still be had */
	uint32_t level;        /* of the voltage, voted; 0: none */
	bool voted, wide;      /* the voltage may be up; the way to the memory may be */
	bool open;             /* it was changed for the external display, and the panel's transfers have not been seen to go on since */
	bool stuck;            /* an update has not ended, or PLL0 does not even lock where it was: nothing is changed any more until the next boot. Both clocks were enough for whoever had one */
};
static struct mdp_clock *mdp;

static const struct mdp_step {
	uint32_t khz, level;
	uint16_t l, alpha;     /* PLL0's: 19.2 MHz times l and alpha / 65536 */
	uint8_t field;         /* of MDP_CFG: twice the divider, less one */
} steps[] = {
	{337000u, 0u, 52u, 0xa800u, 5u}, {404400u, UINT32_MAX, 52u, 0xa800u, 4u}, {505500u, UINT32_MAX, 52u, 0xa800u, 3u},
	{600000u, 320u, 93u, 0xc000u, 5u}, {650000u, 384u, 101u, 0x9000u, 5u},
};
enum {MdpSlowest = 0, MdpWide = 3, MdpFastest = 4};

/* The kernel's __TEXT_EXEC is nearly full, and none of this is in a hurry. */
#pragma clang attribute push (__attribute__((minsize)), apply_to = function)

static struct mdp_clock *
mdp_get(void)
{
	struct mdp_clock *m = __atomic_load_n(&mdp, __ATOMIC_ACQUIRE);
	if (m) {
		return m;
	}
	struct mdp_clock *mine = (struct mdp_clock *)IOMallocZeroData(sizeof(*mine));
	if (!mine) {
		return NULL;
	}
	mine->khz = 337000u;
	mine->lock = IOLockAlloc();
	if (mine->lock && __atomic_compare_exchange_n(&mdp, &m, mine, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		return mine;
	}
	if (mine->lock) {
		IOLockFree(mine->lock);
	}
	IOFreeData(mine, sizeof(*mine));
	return m;
}

static uint32_t
mdp_rd(const struct mdp_clock *m, uint32_t at)
{
	const uint32_t v = m->cc[at / 4u];
	__asm__ volatile ("dsb ld" ::: "memory");
	return v;
}

static void
mdp_wr(const struct mdp_clock *m, uint32_t at, uint32_t v)
{
	m->cc[at / 4u] = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* The lowest step that is enough. */
static int
mdp_step(uint32_t khz)
{
	int i = MdpSlowest;
	while (i < MdpFastest && steps[i].khz < khz) {
		i++;
	}
	return i;
}

/* What is asked of it, with the one that waits. */
static int
mdp_need(const struct mdp_clock *m)
{
	uint32_t need = m->ask;
	for (unsigned u = 0; u < MdpUsers; u++) {
		need = m->want[u] > need ? m->want[u] : need;
	}
	return mdp_step(need);
}

/* The step it runs at. -1: a change is still under way, or the root is off, or it is not one of ours from PLL0, locked and let out. */
static int
mdp_now(const struct mdp_clock *m)
{
	const uint32_t cfg = mdp_rd(m, MDP_CFG), mode = mdp_rd(m, 0);
	if ((mdp_rd(m, MDP_CMD) & MDP_BUSY) || (cfg & ~0x10001fu) != 0x100u || mode == ~0u || !(mode >> 31) || (mode & 5u) != 5u || (mdp_rd(m, 0x04) & 7u) != 1u) {
		return -1;
	}
	const uint32_t l = mdp_rd(m, 0x10) & 0xffffu, alpha = mdp_rd(m, 0x14) & 0xffffu;
	int i = mdp_rd(m, 0x18) & 1u ? MdpFastest : -1;
	while (i >= 0 && (steps[i].l != l || steps[i].alpha != alpha || steps[i].field != (cfg & 0x1fu))) {
		i--;
	}
	return i;
}

/* Two steps of one PLL rate. 0; EIO: it is either of the two; ETIMEDOUT: the update has not ended. */
static int
mdp_divide(struct mdp_clock *m, int to, unsigned *us)
{
	const uint32_t hw = mdp_rd(m, MDP_CFG) & 0x100000u;
	mdp_wr(m, MDP_CFG, hw | 0x100u | steps[to].field);
	mdp_wr(m, MDP_CMD, mdp_rd(m, MDP_CMD) | 1u);
	while ((mdp_rd(m, MDP_CMD) & 1u) && *us < MDP_ENDS_US) {
		delay(10);      /* the reads take time, too */
		*us += 10u;
	}
	const bool runs = (mdp_rd(m, MDP_CMD) & 1u) != 0u;      /* before the look at what it is: it may end between the two */
	return mdp_now(m) == to ? 0 : runs ? ETIMEDOUT : EIO;
}

/* Two steps that divide by 3: PLL0 goes from one rate to the other without being stopped. Order and times are Linux' (clk-alpha-pll.c, lucid_evo's set_rate). */
static int
mdp_relock(struct mdp_clock *m, int to, unsigned *us)
{
	mdp_wr(m, 0x10, (mdp_rd(m, 0x10) & ~0xffffu) | steps[to].l);
	mdp_wr(m, 0x14, steps[to].alpha);
	mdp_wr(m, 0, mdp_rd(m, 0) | 1u << 14);          /* take both */
	delay(1);
	const bool taken = (mdp_rd(m, 0) >> 13 & 1u) != 0u;
	mdp_wr(m, 0, mdp_rd(m, 0) & ~(1u << 14));
	while (!(mdp_rd(m, 0) >> 31) && *us < MDP_LOCK_US) {
		delay(10);
		*us += 10u;
	}
	delay(100);
	return taken && mdp_now(m) == to ? 0 : EIO;
}

/*
 * From one step to a neighbour: the same PLL0, or both by 3. 0; EIO: that did not do, and it is back at the one it was at; ETIMEDOUT: it is either of the two,
 * for good (stuck), and m->khz is the slower one.
 */
static int
mdp_go(struct mdp_clock *m, int at, int next)
{
	const bool lock = steps[at].l != steps[next].l;
	unsigned us = 0, back = 0;
	int err = lock ? mdp_relock(m, next, &us) : mdp_divide(m, next, &us);
	if (err == EIO && (lock ? mdp_relock(m, at, &back) : mdp_divide(m, at, &back))) {
		err = ETIMEDOUT;
	}
	m->stuck = err == ETIMEDOUT;
	WUJI_LOG("wuji mdp: %u -> %u kHz in %u us: %s\n", steps[at].khz, steps[next].khz, us, !err ? "done" : m->stuck ? "it does NOT end, the clock is left alone until the next boot" : "NOT done");
	if (!err || (m->stuck && next < at)) {
		m->khz = steps[next].khz;
	}
	return err;
}

/* Caller holds m->lock, and the panel's transfers stand still. */
static int
mdp_change(struct mdp_clock *m)
{
	const int to = mdp_need(m);
	if (m->stuck) {
		return ETIMEDOUT;
	}
	m->up = false;
	if (!m->cc) {
		WUJI_LOG("wuji mdp: next: DISP_CC %#x: the MDP clock\n", MDP_CC_PA);
		m->cc = (volatile uint32_t *)ml_io_map(MDP_CC_PA, 0x9000);
		if (!m->cc) {
			return ENOMEM;
		}
	}
	const int from = mdp_now(m);
	if (from < 0) {
		WUJI_LOG("wuji mdp: the clock is not as expected (%08x %08x, PLL %08x): left alone\n", mdp_rd(m, MDP_CMD), mdp_rd(m, MDP_CFG), mdp_rd(m, 0));
		return mdp_rd(m, MDP_CMD) & 1u ? EBUSY : ENXIO;
	}
	m->khz = steps[from].khz;
	m->up = to > from;
	int err = 0;
	if (steps[to].level > m->level) {
		err = wuji_rpmh_vote(RpmhDisplay, "mmcx.lvl", steps[to].level);
		if (!err || err == ETIMEDOUT) {         /* without an answer it may be there all the same */
			m->level = steps[to].level;
			m->voted = true;
		}
	}
	if (!err && to >= MdpWide) {
		m->wide = true;
		(void)((err = wuji_rpmh_vote(RpmhDisplay, "SH0", UINT32_MAX)) || (err = wuji_rpmh_vote(RpmhDisplay, "MC0", UINT32_MAX)));
	}
	int at = from, most = from;             /* where it is; stuck: it may be as fast as most */
	for (int goal = err ? from : to; at != goal; ) {
		const int next = steps[at].l == steps[goal].l || steps[at].field == steps[goal].field ? goal : MdpSlowest;      /* never more than PLL0 by 3 while it goes up or down */
		const int e = mdp_go(m, at, next);
		most = at > next ? at : next;
		at = e ? at : next;
		goal = m->stuck || (e && err) ? at : e ? from : goal;           /* back to where it came from, once */
		err = err ? err : e;
	}
	most = m->stuck ? most : at;
	/* What that does not need goes, also what a failure has left. */
	const uint32_t level = steps[most].level;
	if (level < m->level || (!level && m->voted)) {
		const int left = wuji_rpmh_vote(RpmhDisplay, "mmcx.lvl", level);
		m->level = level;
		m->voted = level || left;
	}
	if (most < MdpWide && m->wide) {
		const int left = wuji_rpmh_vote(RpmhDisplay, "MC0", 0);
		m->wide = wuji_rpmh_vote(RpmhDisplay, "SH0", 0) || left;
	}
	return m->stuck ? ETIMEDOUT : err;
}

/* It is faster than anybody needs, and that can be changed. */
static bool
mdp_less(const struct mdp_clock *m)
{
	return !m->stuck && (!m->error || m->up) && steps[mdp_need(m)].khz < m->khz;
}

bool
wuji_mdp_due(void)
{
	__atomic_store_n(&mdp_standby_seen, true, __ATOMIC_RELEASE);
	struct mdp_clock *m = __atomic_load_n(&mdp, __ATOMIC_ACQUIRE);
	if (!m) {
		return false;
	}
	IOLockLock(m->lock);
	const bool more = m->ask != 0u, less = mdp_less(m);
	IOLockUnlock(m->lock);
	return more || (less && !wuji_dpout_busy());
}

int
wuji_mdp_change(bool still)
{
	struct mdp_clock *m = __atomic_load_n(&mdp, __ATOMIC_ACQUIRE);
	if (!m) {
		return 0;
	}
	const bool busy = wuji_dpout_busy();
	IOLockLock(m->lock);
	/* The external display runs from it: it gets what it asks for itself, with its stream stopped, and nothing else is changed. */
	const uint32_t need = steps[mdp_need(m)].khz;
	int err = 0;
	if (!still || (busy && !m->ask && need > m->khz)) {
		err = EAGAIN;
	} else if (m->ask || !busy) {
		err = m->error = mdp_change(m);
	}
	if (m->ask) {
		m->served = m->ask;
		m->answer = err;
		m->open = m->open || still;
	}
	IOLockUnlock(m->lock);
	return err;
}

void
wuji_mdp_told(bool going)
{
	__atomic_store_n(&mdp_standby_seen, true, __ATOMIC_RELEASE);
	struct mdp_clock *m = __atomic_load_n(&mdp, __ATOMIC_ACQUIRE);
	if (!m) {
		return;
	}
	IOLockLock(m->lock);
	if (m->ask && m->ask == m->served) {   /* else it has given up, or asks for something else by now */
		if (!m->answer) {
			m->want[MdpExternal] = m->ask;
		}
		m->ask = 0;
	}
	m->served = 0;
	m->open = m->open && !going;
	IOLockUnlock(m->lock);
}

int
wuji_mdp_clock(enum wuji_mdp_user who, uint32_t kHz)
{
	if ((unsigned)who >= MdpUsers) {
		return EINVAL;
	}
	if (kHz > steps[MdpFastest].khz) {
		return ERANGE;
	}
	struct mdp_clock *m = __atomic_load_n(&mdp, __ATOMIC_ACQUIRE);
	if (!m && kHz <= 337000u) {
		return 0;
	}
	if (!m && !(m = mdp_get())) {
		return ENOMEM;
	}
	const bool has_standby = __atomic_load_n(&mdp_standby_seen, __ATOMIC_ACQUIRE);
	if (!has_standby && who == MdpExternal) {
		IOLockLock(m->lock);
		const uint32_t target_khz = steps[mdp_step(kHz)].khz;
		if (kHz == 0u || target_khz <= 337000u) {
			/* <= 337 MHz requires no PLL/divider change: immediate and safe without standby thread. */
			m->want[who] = kHz;
			IOLockUnlock(m->lock);
			return 0;
		}
		if (m->stuck) {
			IOLockUnlock(m->lock);
			return ETIMEDOUT;
		}
		/* Without a real hardware DSI stop-scan standby handshake, refuse any >337 MHz PLL change. */
		IOLockUnlock(m->lock);
		WUJI_LOG("wuji mdp: refusing >337 MHz PLL change (%u kHz): no hardware DSI stop-scan handshake\n", kHz);
		return ENOTSUP;
	}
	IOLockLock(m->lock);
	const uint32_t was = m->want[who];
	const bool more = steps[mdp_step(kHz)].khz > m->khz || (kHz > 337000u && (!m->level || m->error || m->open));
	if (who == MdpExternal && more && m->stuck) {
		IOLockUnlock(m->lock);
		return ETIMEDOUT;          /* nothing to stop the panel for */
	}
	if (who == MdpPanel || !more) {
		m->want[who] = kHz;
	}
	const bool less = who == MdpExternal && kHz && !more && mdp_less(m);      /* for another stream that is about to begin: now is the time */
	if (who == MdpExternal && (more || less)) {
		m->ask = kHz;
	}
	IOLockUnlock(m->lock);
	if (who == MdpPanel) {
		const int err = wuji_mdp_change(true);
		if (err && more) {
			IOLockLock(m->lock);
			m->want[who] = was;
			IOLockUnlock(m->lock);
		}
		return more ? err : 0;
	}
	if (!more && !less) {
		return 0;                  /* the standby's thread sees to it once nobody has a stream (wuji_mdp_due) */
	}
	wuji_display_look();
	int err = EAGAIN;
	for (unsigned ms = 0; ; ms += 2u) {
		IOLockLock(m->lock);
		const bool over = ms >= MDP_WAIT_MS, done = !m->ask;
		err = done ? m->answer : EAGAIN;
		if (over) {
			m->ask = 0;
		}
		IOLockUnlock(m->lock);
		if (done || over) {
			return more ? err : 0;
		}
		IOSleep(2);
	}
}

uint32_t
wuji_mdp_state(void)
{
	struct mdp_clock *m = __atomic_load_n(&mdp, __ATOMIC_ACQUIRE);
	if (!m) {
		return 0;
	}
	IOLockLock(m->lock);
	const uint32_t s = m->khz / 1000u | (uint32_t)m->voted << 16 | ((uint32_t)m->error & 0xffu) << 24;
	IOLockUnlock(m->lock);
	return s;
}
#pragma clang attribute pop
