/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The one owner of the apps RSC's DRV 2 (0x18920000, wuji DT apps_rsc drv-2, tcs-offset 0xd00) on SM8850: every RPMh vote of the
 * board goes through here. Hybrid of the official encoder and wuji's proven completion check (judge net-bt verdict 2):
 *   - UniXNU-sheng package/QcomRpmh.c/.h (639d6a0, byte-identical copy in package/): the cmd-db lookup over a copy of the database,
 *     the ARC level index, the RSC register layout and the writes of one active request;
 *   - wuji (WujiWifi.c pw_rpmh_write1_locked, TouchProbe.cpp rpmhVote, proven on every boot since apfs-35): the request's commands
 *     are complete when each CMD_STATUS reads ISSUED|COMPLETED (0x10100) and the TCS is idle again, polled with a 100 ms bound
 *     instead of sheng's blind IOSleep(2);
 *   - one lock serialises the TCS pick, the writes and the wait over the 3 ACTIVE TCSs (wuji DT qcom,tcs-config <2 3>: TCS 0..2).
 * A request that triggered but did not complete in 100 ms is left as it is (TouchProbe.cpp/WujiBt.cpp rule): its TCS stays claimed
 * and later requests pick another. Kept under wuji's package until UniXNU-sm8850-common grows kits/Sm8850Platform. */
#ifndef SM8850_RPMH_H
#define SM8850_RPMH_H
#include <stdint.h>
#include "../QcomRpmh.h"
#ifdef __cplusplus
extern "C" {
#endif
#define SM8850_APPS_RSC_DRV2 0x18920000ULL
#define SM8850_CMD_DB_BASE 0x81c60000ULL
#define SM8850_CMD_DB_SIZE 0x20000u
/* cmd-db slave ids, carried in bits 18:16 of a resource address (Linux cmd-db.c cmd_db_read_slave_id). */
#define WUJI_RPMH_ARC 3u
#define WUJI_RPMH_VRM 4u
#define WUJI_RPMH_BCM 5u
#define WUJI_RPMH_SLAVE(address) (((address) >> 16) & 7u)

/* All return 0 or a positive errno: ENODEV (no RSC DRV 2 of a known layout, or no cmd-db), ENOMEM, ENOENT (name not in cmd-db),
 * EINVAL, EBUSY (no free ACTIVE TCS), ETIMEDOUT (triggered, not completed in 100 ms). Thread context only (a mutex). */
int wuji_rpmh_find(const char *name, QcomRpmhResource *out);
/* One active request of count (1..4) commands, in order; *tcs (may be NULL) gets the TCS it ran in. */
int wuji_rpmh_write(const uint32_t *addresses, const uint32_t *values, unsigned count, unsigned *tcs);
/* A VRM (slave 4, 16-byte aligned) rail: voltage (mV, +0), mode (+8, sent only when nonzero), enable 1 (+4), one request each in that
 * order (Linux qcom-rpmh-regulator sends one command per request; WujiWifi.c's proven order). */
int wuji_rpmh_vrm_on(const char *name, uint32_t mv, uint32_t mode);
/* The enable of a VRM resource (rail or clock: +4) alone. */
int wuji_rpmh_vrm_enable(const char *name, uint32_t enable);
/* An ARC (slave 3) vote: the index of the first level at or above level (qcom_rpmh_level_index); *index (may be NULL) gets it. Its
 * callers count as one user, RpmhOthers: among themselves the last one wins, but never below a vote of the users below. */
int wuji_rpmh_arc(const char *name, uint32_t level, uint32_t *index);
/* A vote of a user of its own, for an ARC (as above) or a BCM (level: average and peak, at most 0x3fff). Written is the highest of all
 * users' votes. Level 0 withdraws: down to the highest of the rest, or nothing written when nobody else is recorded. A first vote
 * replaces the boot loader's, which cannot be read: vote UINT32_MAX, the top, where something else may hang on the resource. SH0 and MC0,
 * the way to the memory, are never below what the boot loader voted, which is known, and a withdrawal goes back to it. */
enum rpmh_user { RpmhOthers, RpmhCamera, RpmhVideo, RpmhModem, RpmhDisplay, RpmhUsers };
int wuji_rpmh_vote(enum rpmh_user user, const char *name, uint32_t level);
#ifdef __cplusplus
}
#endif
#endif
