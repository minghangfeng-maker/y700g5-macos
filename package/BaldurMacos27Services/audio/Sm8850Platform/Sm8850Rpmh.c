/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* SM8850 apps RSC DRV 2 owner (Sm8850Rpmh.h). The encoder is UniXNU-sheng's QcomRpmh.c; the owner, the lock and the completion poll
 * are wuji's (WujiWifi.c pw_rpmh_write1_locked / TouchProbe.cpp rpmhVote, folded into one place). State lives on the heap (the
 * kernel's __DATA is nearly full): one pointer here. */
#include "Sm8850Rpmh.h"
#include <stdbool.h>
#include <sys/errno.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include "../WujiLog.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);

#define RSC_TCS_BLOCK   0xd00u   /* wuji DT apps_rsc drv-2 qcom,tcs-offset */
#define RSC_DRV         2u       /* this DRV's field in the RSC's TCS configuration register (0x0c, 6 bits per DRV) */
#define RSC_ACTIVE_TCS  3u       /* qcom,tcs-config <2 3>: the ACTIVE type first, TCS 0..2 */
#define RSC_WAIT_US     100000u  /* wuji's bound (WujiWifi.c, TouchProbe.cpp, WujiBt.cpp): 100 ms */
#define CMD_ISSUED_COMPLETED 0x10100u
#define RPMH_SHARED     24u      /* resources with a recorded vote; the board's ARC votes and MM1 are fewer */

struct rpmh_owner {
	IOLock *lock;
	volatile uint32_t *rsc;   /* DRV 2, 64 KiB, mapped once for the boot (ml_io_map windows stay) */
	uint8_t *db;              /* heap copy of the AOP command database */
	QcomRscLayout layout;
	unsigned commands;        /* commands per TCS, at most 4 (qcom_rpmh_active_request) */
	int state;                /* 0 unchecked, 1 ready, < 0: -errno for good */
	uint32_t requests, timeouts;
	struct {
		uint32_t address, vote[RpmhUsers];
		uint8_t users;            /* bit u: user u votes */
	} shared[RPMH_SHARED];
};
static struct rpmh_owner *rpmh;

static struct rpmh_owner *
rpmh_get(void)
{
	struct rpmh_owner *o = __atomic_load_n(&rpmh, __ATOMIC_ACQUIRE);
	if (o) return o;
	struct rpmh_owner *candidate = IOMallocZeroData(sizeof(*candidate));
	if (!candidate) return NULL;
	candidate->lock = IOLockAlloc();
	if (!candidate->lock) {IOFreeData(candidate, sizeof(*candidate)); return NULL;}
	if (__atomic_compare_exchange_n(&rpmh, &o, candidate, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return candidate;
	IOLockFree(candidate->lock);
	IOFreeData(candidate, sizeof(*candidate));
	return o;
}

static uint32_t
rd(struct rpmh_owner *o, uint32_t off)
{
	uint32_t v = o->rsc[off / 4u];
	__asm__ volatile("dsb ld" ::: "memory");
	return v;
}

static void
wr(struct rpmh_owner *o, uint32_t off, uint32_t v)
{
	__asm__ volatile("dsb st" ::: "memory");
	o->rsc[off / 4u] = v;
	__asm__ volatile("dsb sy" ::: "memory");
}

/* Maps DRV 2 and copies cmd-db once (reads only). Both windows have been crossed on every boot since apfs-35 (touch's L4B_E0 vote). */
static int
rpmh_init_locked(struct rpmh_owner *o)
{
	if (o->state) return o->state > 0 ? 0 : -o->state;
	o->state = -ENODEV;
	WUJI_LOG("wuji rpmh: next: apps RSC DRV 2 %#llx and cmd-db %#llx (reads)\n", SM8850_APPS_RSC_DRV2, SM8850_CMD_DB_BASE);
	o->rsc = (volatile uint32_t *)ml_io_map((vm_offset_t)SM8850_APPS_RSC_DRV2, 0x10000);
	volatile uint32_t *dbw = (volatile uint32_t *)ml_io_map((vm_offset_t)SM8850_CMD_DB_BASE, SM8850_CMD_DB_SIZE);
	if (!o->rsc || !dbw) {o->state = -ENOMEM; return ENOMEM;}
	const uint32_t id = rd(o, 0), config = rd(o, 0x0c);
	const unsigned major = (id >> 16) & 0xffu, ntcs = (config >> (6u * RSC_DRV)) & 0x3fu, ncpt = (config >> 27) & 0x1fu;
	if (major < 2 || id == 0xffffffffu || ntcs < RSC_ACTIVE_TCS || ntcs > 16 || ncpt < 3 || ncpt > 16) {
		WUJI_LOG("wuji rpmh: RSC id %#x config %#x (%u TCSs, %u commands): layout not known, nothing voted\n", id, config, ntcs, ncpt);
		return ENODEV;
	}
	o->layout = qcom_rsc_layout(id);
	o->commands = ncpt < 4 ? ncpt : 4;
	o->db = IOMallocData(SM8850_CMD_DB_SIZE);
	if (!o->db) {o->state = -ENOMEM; return ENOMEM;}
	for (uint32_t i = 0; i < SM8850_CMD_DB_SIZE / 4u; i++) {
		const uint32_t w = dbw[i];
		o->db[4 * i] = (uint8_t)w; o->db[4 * i + 1] = (uint8_t)(w >> 8);
		o->db[4 * i + 2] = (uint8_t)(w >> 16); o->db[4 * i + 3] = (uint8_t)(w >> 24);
	}
	const uint32_t magic = (uint32_t)o->db[4] | (uint32_t)o->db[5] << 8 | (uint32_t)o->db[6] << 16 | (uint32_t)o->db[7] << 24;
	if (magic != QCOM_CMD_DB_MAGIC) {
		WUJI_LOG("wuji rpmh: cmd-db magic %#x: nothing voted\n", magic);
		IOFreeData(o->db, SM8850_CMD_DB_SIZE);
		o->db = NULL;
		return ENODEV;
	}
	o->state = 1;
	WUJI_LOG("wuji rpmh: DRV 2 id %#x config %#x (%u TCSs, %u commands), cmd-db copied; one owner, active TCS 0-%u\n", id, config,
	    ntcs, ncpt, RSC_ACTIVE_TCS - 1u);
	return 0;
}

static int
rpmh_find_locked(struct rpmh_owner *o, const char *name, QcomRpmhResource *out)
{
	int err = rpmh_init_locked(o);
	if (err) return err;
	switch (qcom_cmd_db_find(o->db, SM8850_CMD_DB_SIZE, name, out)) {
	case QcomRpmhOk: return 0;
	case QcomRpmhMissing: return ENOENT;
	default: return EIO;
	}
}

/* wuji's TCS rule (TouchProbe.cpp rpmhVote, WujiBt.cpp rhSend): idle (status != 0), nothing programmed (control, enable, wait 0) and
 * no done latched. */
static int
rpmh_write_locked(struct rpmh_owner *o, const uint32_t *addresses, const uint32_t *values, unsigned count, unsigned *tcs_out)
{
	int err = rpmh_init_locked(o);
	if (err) return err;
	if (!count || count > o->commands) return EINVAL;
	const QcomRscLayout *l = &o->layout;
	int chosen = -1;
	for (unsigned t = 0; t < RSC_ACTIVE_TCS && chosen < 0; t++) {
		const uint32_t b = RSC_TCS_BLOCK + l->tcs_stride * t, st = rd(o, b + l->status);
		if (st && st != 0xffffffffu && !rd(o, b + l->control) && !rd(o, b + l->cmd_enable) && !rd(o, b + l->wait_for_cmpl) &&
		    !(rd(o, RSC_TCS_BLOCK + l->irq_status) & (1u << t))) chosen = (int)t;
	}
	if (chosen < 0) {
		WUJI_LOG("wuji rpmh: %#x: no free ACTIVE TCS (%u requests, %u timed out)\n", addresses[0], o->requests, o->timeouts);
		return EBUSY;
	}
	const unsigned t = (unsigned)chosen;
	const uint32_t b = RSC_TCS_BLOCK + l->tcs_stride * t, bit = 1u << t, irq_en = rd(o, RSC_TCS_BLOCK);
	if (tcs_out) *tcs_out = t;
	o->requests++;
	/* wuji (proven): the TCS's done interrupt is off while the request runs, completion is read from CMD_STATUS. */
	wr(o, RSC_TCS_BLOCK, irq_en & ~bit);
	QcomRpmhWrite w[18];
	const unsigned n = qcom_rpmh_active_request(l, t, addresses, values, count, w, 18);
	if (!n) {wr(o, RSC_TCS_BLOCK, irq_en); return EINVAL;}
	for (unsigned i = 0; i < n; i++) wr(o, RSC_TCS_BLOCK + w[i].offset, w[i].value);
	bool done = false;
	uint32_t cs[4] = {0, 0, 0, 0};
	for (unsigned us = 0; us < RSC_WAIT_US && !done; us++) {
		bool all = true;
		for (unsigned c = 0; c < count; c++) {
			cs[c] = rd(o, b + l->cmd_stride * c + l->cmd_data + 4u);   /* CMD_STATUS follows CMD_DATA in both layouts */
			all = all && cs[c] != 0xffffffffu && (cs[c] & CMD_ISSUED_COMPLETED) == CMD_ISSUED_COMPLETED;
		}
		done = all && rd(o, b + l->status) != 0;
		if (!done) IODelay(1);
	}
	if (!done) {
		/* A triggered request is not torn down under the RSC: the TCS stays claimed and later requests pick another. */
		o->timeouts++;
		WUJI_LOG("wuji rpmh: %#x=%#x (%u commands) TCS%u not complete in 100 ms: cmd-status %#x/%#x/%#x/%#x, left claimed\n",
		    addresses[0], values[0], count, t, cs[0], cs[1], cs[2], cs[3]);
		return ETIMEDOUT;
	}
	const unsigned m = qcom_rpmh_finish(l, t, w, 18);
	for (unsigned i = 0; i < m; i++) wr(o, RSC_TCS_BLOCK + w[i].offset, w[i].value);
	wr(o, b + l->wait_for_cmpl, 0);   /* sheng's finish leaves it; the free rule above wants it clear */
	wr(o, RSC_TCS_BLOCK, irq_en);
	return 0;
}

int
wuji_rpmh_find(const char *name, QcomRpmhResource *out)
{
	struct rpmh_owner *o = rpmh_get();
	if (!o) return ENOMEM;
	if (!name || !out) return EINVAL;
	IOLockLock(o->lock);
	const int err = rpmh_find_locked(o, name, out);
	IOLockUnlock(o->lock);
	return err;
}

int
wuji_rpmh_write(const uint32_t *addresses, const uint32_t *values, unsigned count, unsigned *tcs)
{
	struct rpmh_owner *o = rpmh_get();
	if (!o) return ENOMEM;
	if (!addresses || !values) return EINVAL;
	IOLockLock(o->lock);
	const int err = rpmh_write_locked(o, addresses, values, count, tcs);
	IOLockUnlock(o->lock);
	return err;
}

static int
vrm_find(struct rpmh_owner *o, const char *name, uint32_t *address)
{
	QcomRpmhResource r;
	int err = rpmh_find_locked(o, name, &r);
	if (!err && (WUJI_RPMH_SLAVE(r.address) != WUJI_RPMH_VRM || (r.address & 15u))) err = EINVAL;
	if (!err) *address = r.address;
	return err;
}

int
wuji_rpmh_vrm_on(const char *name, uint32_t mv, uint32_t mode)
{
	struct rpmh_owner *o = rpmh_get();
	if (!o) return ENOMEM;
	if (!name) return EINVAL;
	IOLockLock(o->lock);
	uint32_t a = 0;
	int err = vrm_find(o, name, &a);
	const uint32_t addr[3] = {a, a + 8u, a + 4u}, val[3] = {mv, mode, 1};
	for (unsigned i = 0; !err && i < 3; i++) if (i != 1 || mode) err = rpmh_write_locked(o, &addr[i], &val[i], 1, NULL);
	IOLockUnlock(o->lock);
	if (err) WUJI_LOG("wuji rpmh: VRM %s %u mV mode %u on -> %d\n", name, mv, mode, err);
	return err;
}

int
wuji_rpmh_vrm_enable(const char *name, uint32_t enable)
{
	struct rpmh_owner *o = rpmh_get();
	if (!o) return ENOMEM;
	if (!name) return EINVAL;
	IOLockLock(o->lock);
	uint32_t a = 0;
	int err = vrm_find(o, name, &a);
	a += 4u;
	if (!err) err = rpmh_write_locked(o, &a, &enable, 1, NULL);
	IOLockUnlock(o->lock);
	if (err) WUJI_LOG("wuji rpmh: VRM %s enable %u -> %d\n", name, enable, err);
	return err;
}

/* The boot loader's vote for SH0 and MC0 (commit, valid, average 1168, peak 9139: 12 GB/s, memory at 3187 MHz): MC0's as the AOP's table
 * of the DRVs' DDR votes shows it before anybody voted, SH0's the same by the memory going back to 3187 MHz with it. Left at the top after
 * the modem's start they kept the memory at 5333 MHz: 2.95 W with the display off, not 2.55 W. Other resources: 0, not known. */
static uint32_t
rpmh_boot_vote(struct rpmh_owner *o, uint32_t address)
{
	QcomRpmhResource r;
	if (WUJI_RPMH_SLAVE(address) != WUJI_RPMH_BCM) return 0;
	if ((rpmh_find_locked(o, "SH0", &r) || r.address != address) && (rpmh_find_locked(o, "MC0", &r) || r.address != address)) return 0;
	return 3u << 29 | 1168u << 14 | 9139u;
}

/* The higher of two votes: of a BCM's average and of its peak, each. An ARC's is one number below the average's bits. */
static uint32_t
rpmh_higher(uint32_t a, uint32_t b)
{
	const uint32_t peak = 0x3fffu;
	return ((a & ~peak) > (b & ~peak) ? a & ~peak : b & ~peak) | ((a & peak) > (b & peak) ? a & peak : b & peak);
}

/* The DRV has one vote for a resource and the last write wins, so what is written is the highest of the users' votes and the boot loader's.
 * With no user left and the boot loader's not known nothing is written: the display may hang on it, and 0 would drop it. */
static int
rpmh_vote_locked(struct rpmh_owner *o, enum rpmh_user user, uint32_t address, uint32_t vote, bool withdraw)
{
	unsigned i = 0;
	while (i < RPMH_SHARED && o->shared[i].address != address) i++;
	if (i == RPMH_SHARED) {
		if (withdraw) return 0;
		for (i = 0; i < RPMH_SHARED && o->shared[i].users; i++) {}
		if (i == RPMH_SHARED) return ENOSPC;
		o->shared[i].address = address;
	}
	const uint8_t bit = (uint8_t)(1u << user), before = o->shared[i].users;
	const uint32_t was = o->shared[i].vote[user];
	if (withdraw && !(before & bit)) return 0;
	o->shared[i].users = withdraw ? before & (uint8_t)~bit : before | bit;
	if (!withdraw) o->shared[i].vote[user] = vote;
	uint32_t highest = rpmh_boot_vote(o, address);
	for (unsigned u = 0; u < RpmhUsers; u++)
		if (o->shared[i].users >> u & 1) highest = rpmh_higher(highest, o->shared[i].vote[u]);
	const int err = o->shared[i].users || highest ? rpmh_write_locked(o, &address, &highest, 1, NULL) : 0;
	/* Not written: the record is as it was, and what was to be withdrawn still is. One that timed out may have gone up: it stays recorded. */
	if (err && (withdraw || err != ETIMEDOUT)) {
		o->shared[i].users = before;
		o->shared[i].vote[user] = was;
	}
	return err;
}

int
wuji_rpmh_arc(const char *name, uint32_t level, uint32_t *index)
{
	struct rpmh_owner *o = rpmh_get();
	if (!o) return ENOMEM;
	if (!name) return EINVAL;
	IOLockLock(o->lock);
	QcomRpmhResource r;
	uint32_t hlvl = 0;
	int err = rpmh_find_locked(o, name, &r);
	if (!err && (WUJI_RPMH_SLAVE(r.address) != WUJI_RPMH_ARC || qcom_rpmh_level_index(&r, level, &hlvl))) err = EINVAL;
	if (!err) err = rpmh_vote_locked(o, RpmhOthers, r.address, hlvl, false);
	IOLockUnlock(o->lock);
	if (index) *index = hlvl;
	if (err) WUJI_LOG("wuji rpmh: ARC %s level %u -> %d\n", name, level, err);
	return err;
}

int
wuji_rpmh_vote(enum rpmh_user user, const char *name, uint32_t level)
{
	struct rpmh_owner *o = rpmh_get();
	if (!o) return ENOMEM;
	if (!name || user <= RpmhOthers || user >= RpmhUsers) return EINVAL;
	IOLockLock(o->lock);
	QcomRpmhResource r;
	uint32_t vote = 0;
	int err = rpmh_find_locked(o, name, &r);
	if (!err && WUJI_RPMH_SLAVE(r.address) == WUJI_RPMH_ARC) {
		err = qcom_rpmh_level_index(&r, level, &vote) ? EINVAL : 0;
	} else if (!err && WUJI_RPMH_SLAVE(r.address) == WUJI_RPMH_BCM) {
		const uint32_t both = level < 0x3fffu ? level : 0x3fffu;
		vote = 3u << 29 | both << 14 | both;   /* commit, valid, average, peak: equal fields, so the higher word is the higher vote */
	} else if (!err) {
		err = EINVAL;
	}
	if (!err) err = rpmh_vote_locked(o, user, r.address, vote, !level);
	IOLockUnlock(o->lock);
	WUJI_LOG("wuji rpmh: user %u votes %s %#x -> %d\n", user, name, level ? vote : 0, err);
	return err;
}
