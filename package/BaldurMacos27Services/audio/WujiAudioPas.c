/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji audio (wuji-f 0x4): starting the canoe ADSP with TrustZone's PAS service, as Linux's qcom_q6v5_pas.c does for
 * "qcom,canoe-adsp-pas", and the RPMh votes around it. Called by WujiAudio.cpp's thread after our SMP2P item 429 exists (the DSP looks
 * for it while it boots); that thread then waits for slave-kernel ready (5 s) and calls wuji_audio_pas_handover.
 *
 * Android's wuji.dts, remoteproc-adsp@03000000: firmware-name "adsp.mdt", "adsp_dtb.mdt"; memory-region adspslpi_region@a1400000 +
 * 0x4600000 and q6_adsp_dtb_region@a1380000 + 0x80000; cx-supply / mx-supply with cx/mx-uV-uA <0x180 0> (LCX and LMX at RPMh level
 * 384); qcom,qmp (AOSS load_state "adsp"); interconnects "rproc_ddr" (LPASS to DDR). PAS ids: 1 (main) and 36 (DTB), as
 * UniXNU-data-a-live wsl/pandora_adsp.c AD_PAS_MAIN / AD_PAS_DTB on the same SoC (pandora_adsp.c:65-66). Pandora's carveout is
 * 0x5580000 long; wuji's DT says 0x4600000, used here.
 *
 * Taken over (reuse, not rewrite):
 *   - wuji's own WujiSoccpStart.c (itself pandora_adsp.c's scm_smc / pas_load / pas_auth / rpmh_write1 / arc_vote with WujiGpu.c's
 *     carveout stores, here WujiCarve.h): scm_smc_raw, scm_smc and its lock choice, so_wr, arc_vote (now over Sm8850Rpmh.c), fw_read,
 *     mdt_loadable, mdt_segment, pas_load, pas_auth (WujiSoccpStart.c:72-523), with the file directory and
 *     the log tag as parameters. Kept identical otherwise so a fix in one ports to the other.
 *   - QcomQmp.c (sheng's, linked for WujiGpu.c) driven as WujiGpu.c gpu_aoss_acd (WujiGpu.c:1326-1349) for load_state.
 *   - pandora_adsp.c: bcm_vote and the
 *     LP0-only bus vote with its reason (pandora_adsp.c:430-455: "adsp2: no LP0 vote, no ready in 5 s; adsp3: ready in 434 ms"), and
 *     the start order of pandora_adsp.c:2772-2821 (LP0, load_state, LCX/LMX 384, DTB load+auth, main load+auth).
 *   - TouchProbe.cpp rpmhVote's VRM command triple (voltage +0, mode +8, enable +4; TouchProbe.cpp:441-444) for the amplifier rails.
 *
 * Firmware: the tablet's own files, never in a repository, read at run time from the Data volume where the GPU addon lands
 * (gpu-addon=1, native_gpu_addon_stage >= 1): /private/var/ngpu/firmware/qcom/adsp/{adsp.mdt, adsp.bNN, adsp_dtb.mdt, adsp_dtb.bNN}
 * (or whole .mbn), from Android's /vendor/firmware_mnt/image/.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/vnode.h>
#include <sys/fcntl.h>
#include <sys/uio.h>
#include <sys/kauth.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/kalloc.h>
#include <pexpert/pexpert.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>     /* wuji: xnu-12377 declares kmem_alloc_contig and KMA_* here (as WujiSoccpStart.c) */
#include <arm/caches_internal.h>
#include "WujiLog.h"
#include "WujiAudio.h"
#include "Sm8850Platform/Sm8850Rpmh.h"
#include "QcomQmp.h"
#include "WujiCarve.h"
#include "FatVolume.h"

extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);
extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);
extern void ml_io_unmap(vm_offset_t, vm_size_t);
extern volatile int native_gpu_addon_stage;                 /* kern_exec.c: the addon's files are on the Data volume */
extern int native_ufs_part_find_ab(const char *baseName, uint32_t *lun, uint64_t *first, uint64_t *blocks);
extern int native_ufs_part_read(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst);

/* Strings outside __TEXT (the kernel's __cstring is full): WujiLog.h's rule for formats, applied to the other constants too. */
#define WA_STR(id, text) static const char id[] __attribute__((section("__DATA_CONST,__const"))) = text
WA_STR(kFwRoot, "/private/var/ngpu/firmware");
WA_STR(kPathFmt, "%s/%s/%s");
WA_STR(kAdspDir, "qcom/adsp");
WA_STR(kMbnFmt, "%s.mbn");
WA_STR(kMdtFmt, "%s.mdt");
WA_STR(kSegFmt, "%s.b%02u");
WA_STR(kAdspMain, "adsp");
WA_STR(kAdspDtb, "adsp_dtb");
WA_STR(kLcx, "lcx.lvl");
WA_STR(kLmx, "lmx.lvl");
WA_STR(kLp0, "LP0");
WA_STR(kCe0, "CE0");
WA_STR(kLoadArg, "wuji-adsp-load");
WA_STR(kQmpOn, "{class: image, res: load_state, name: adsp, val: on}");
WA_STR(kElfMagic, "\177ELF");
WA_STR(kReloc, " relocatable");
WA_STR(kEmpty, "");
WA_STR(kQmpOff, "{class: image, res: load_state, name: adsp, val: off}");

#define AD_PAS_MAIN      1u              /* pandora_adsp.c:65 */
#define AD_PAS_DTB       36u             /* pandora_adsp.c:66 */
#define AD_MEM_PA        0xa1400000ull   /* wuji DT adspslpi_region@a1400000 */
#define AD_MEM_SIZE      0x4600000ull
#define AD_DTB_PA        0xa1380000ull   /* wuji DT q6_adsp_dtb_region@a1380000 */
#define AD_DTB_SIZE      0x80000ull
#define AD_QMP_PA        0x0c300000u     /* wuji DT qcom,aoss-qmp reg <0xc300000 0x400> */
#define AD_IPCC_PA       0x01106000u     /* wuji DT qcom,ipcc@1106000 */
#define AD_PROXY_LEVEL   384u            /* DT cx-uV-uA / mx-uV-uA <0x180 0> */
#define BCM_VOTE_MAX     0x3fffu
#define AD_NEXT_PAUSE_MS 1200u           /* after every "next:" line: the disk log flushes about once a second (apfs-106) */

/* ---- SCM (WujiSoccpStart.c:72-133, unchanged but for the lock choice below) --------------------------------------------- */

struct scm_res {
	uint64_t a0, a1, a2, a3;
};

static void
scm_smc_raw(uint64_t fn, uint64_t arginfo, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, struct scm_res *res)
{
	uint64_t a0 = fn, a6 = 0;
	for (int tries = 0; tries < 100000; tries++) {
		register uint64_t r0 __asm__("x0") = a0;
		register uint64_t r1 __asm__("x1") = arginfo;
		register uint64_t r2 __asm__("x2") = x2;
		register uint64_t r3 __asm__("x3") = x3;
		register uint64_t r4 __asm__("x4") = x4;
		register uint64_t r5 __asm__("x5") = x5;
		register uint64_t r6 __asm__("x6") = a6;
		register uint64_t r7 __asm__("x7") = 0;
		__asm__ volatile ("smc #0"
		    : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3), "+r"(r4), "+r"(r5), "+r"(r6), "+r"(r7)
		    :
		    : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		res->a0 = r0;
		res->a1 = r1;
		res->a2 = r2;
		res->a3 = r3;
		if (r0 != 1) {           /* QCOM_SCM_INTERRUPTED */
			return;
		}
		a0 = 1;
		a6 = r6;
	}
}

#define SCM_FN(svc, cmd)  ((1ULL << 30) | (2ULL << 24) | (((uint64_t)(svc) & 0xff) << 8) | ((cmd) & 0xff))
#define SCM_ARGS(n)       ((uint64_t)(n) & 0xf)
#define SCM_RW            2u
#define SCM_WAITQ_SLEEP   2u
#define SCM_SVC_WAITQ     0x24u
#define SCM_WAITQ_RESUME  0x02u
#define SCM_WAITQ_GET_CTX 0x03u
#define SCM_WAKE_ONE      1u

LCK_GRP_DECLARE(wa_scm_grp, "wuji_audio_scm");
LCK_MTX_DECLARE(wa_scm_lock, &wa_scm_grp);

static void
scm_smc(uint64_t fn, uint64_t arginfo, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, struct scm_res *res)
{
	lck_mtx_t *lock = &wa_scm_lock;
	lck_mtx_lock(lock);
	scm_smc_raw(fn, arginfo, x2, x3, x4, x5, res);
	for (unsigned n = 0; res->a0 == SCM_WAITQ_SLEEP && n < 16; n++) {
		uint64_t call = res->a2;
		struct scm_res w = {0, 0, 0, 0};
		for (unsigned ms = 0; ms < 5000; ms++) {
			scm_smc_raw(SCM_FN(SCM_SVC_WAITQ, SCM_WAITQ_GET_CTX), SCM_ARGS(0), 0, 0, 0, 0, &w);
			if (w.a0 == 0 && w.a2 == SCM_WAKE_ONE) {
				break;
			}
			delay(1000);
		}
		if (w.a0 != 0 || w.a2 != SCM_WAKE_ONE) {
			break;                  /* never woken: not ours to resume (WujiMpss.c), and no 16 times 5 s under this lock */
		}
		scm_smc_raw(SCM_FN(SCM_SVC_WAITQ, SCM_WAITQ_RESUME), SCM_ARGS(1), call, 0, 0, 0, res);
	}
	lck_mtx_unlock(lock);
}

/* ---- RPMh (pandora_adsp.c:443-455 bcm_vote, WujiSoccpStart.c arc_vote) through the apps RSC DRV 2 owner ----------------------
 * Sm8850Platform/Sm8850Rpmh.c: cmd-db (sheng QcomRpmh.c), one active request with its bounded completion poll (this file's former
 * rpmh_write1), one lock for every voter (TouchProbe.cpp, WujiWcnPower.c, WujiWifi.c, WujiSoccpStart.c). */

static void
so_wr(vm_offset_t b, uint32_t o, uint32_t v)
{
	__asm__ volatile ("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(b + o) = v;
	__asm__ volatile ("dsb osh" ::: "memory");
}

/* ARC: the vote is the index of the first level in the aux table at or above vlvl (0 votes index 0, i.e. off). */
static int
arc_vote(const char *res, uint32_t vlvl)
{
	uint32_t hlvl = 0;
	QcomRpmhResource r = {0};
	int err = wuji_rpmh_find(res, &r);
	if (err) {
		WUJI_LOG("audio: cmd-db %s: %d\n", res, err);
		return err;
	}
	err = wuji_rpmh_arc(res, vlvl, &hlvl);
	WUJI_LOG("audio: ARC %s %#x vote %u (level %u) -> %d\n", res, r.address, hlvl, hlvl < r.level_count ? r.levels[hlvl] : 0u, err);
	return err;
}

/* BCM (include/soc/qcom/tcs.h BCM_TCS_CMD): commit, valid, x average, y peak, 14 bits each (pandora_adsp.c:425-427). */
#define BCM_CMD(commit, valid, x, y) \
	(((uint32_t)(commit) << 30) | ((uint32_t)(valid) << 29) | (((uint32_t)(x) & 0x3fff) << 14) | ((uint32_t)(y) & 0x3fff))

/* The DSP's way to DDR: only LP0 serves LPASS alone on kaanapali's rproc_ddr path (pandora_adsp.c:430-441). */
static int
bcm_vote(const char *res, uint32_t peak)
{
	QcomRpmhResource r = {0};
	int err = wuji_rpmh_find(res, &r);
	if (err) {
		WUJI_LOG("audio: cmd-db %s: %d\n", res, err);
		return err;
	}
	const uint32_t value = BCM_CMD(1, 1, 0, peak);
	err = wuji_rpmh_write(&r.address, &value, 1, NULL);
	WUJI_LOG("audio: BCM %s %#x peak %#x -> %d\n", res, r.address, peak, err);
	return err;
}

/* VRM: voltage (mV, +0), mode 7 high power (+8), enable (+4), one command per request (Sm8850Rpmh.c wuji_rpmh_vrm_on). */
int
wuji_audio_vrm_on(const char *res, uint32_t mv)
{
	QcomRpmhResource r = {0};
	(void)wuji_rpmh_find(res, &r);
	const int err = wuji_rpmh_vrm_on(res, mv, 7);
	WUJI_LOG("audio: VRM %s %#x %u mV on -> %d\n", res, r.address, mv, err);
	return err;
}

/* ---- AOSS QMP: the QcomQmp library WujiGpu.c links, driven as WujiGpu.c gpu_aoss_acd drives it (WujiGpu.c:1326-1349) ---------- */

static vm_offset_t wa_qmp, wa_ipcc;
static QcomQmp wa_q;
static bool wa_qmp_open;

static void
qmp_kick(void *ctx)
{
	(void)ctx;
	so_wr(wa_ipcc, 0x0c, 0);         /* IPCC_SEND, id (client 0 AOP << 16) | signal 0 */
}

/*
 * WujiGpu.c opened this channel at boot for its ACD message: the AOP's link and channel words are up already, and the handshake
 * below finds its acknowledgements in place (pandora_adsp.c qmp_send opens the same way). The GPU sends once, long before the Data
 * volume this thread waits for; all others take wuji_aoss_lock, from the handshake to the answer (WujiMpss.c too), and not for the pause
 * before the first access.
 */
LCK_MTX_DECLARE(wuji_aoss_lock, &wa_scm_grp);

static int
qmp_send_locked(const char *msg)
{
	int st = QcomQmpOpen;
	if (!wa_qmp_open) {
		qcom_qmp_init(&wa_q, (volatile uint32_t *)wa_qmp, 0x400, qmp_kick, NULL);
		st = QcomQmpIdle;
		for (unsigned t = 0; t < 1000 && (st = qcom_qmp_step(&wa_q)) != QcomQmpOpen && st >= 0; t++) delay(1000);
		if (st != QcomQmpOpen) {
			WUJI_LOG("audio: AOSS QMP channel not open (state %d)\n", st);
			return ETIMEDOUT;
		}
		wa_qmp_open = true;
	}
	st = qcom_qmp_send(&wa_q, msg);
	for (unsigned t = 0; t < 1000 && st == QcomQmpSending; t++) { delay(1000); st = qcom_qmp_step(&wa_q); }
	WUJI_LOG("audio: QMP \"%s\" -> state %d\n", msg, st);
	if (st != QcomQmpOpen) {
		qcom_qmp_abandon(&wa_q);
		return ETIMEDOUT;
	}
	return 0;
}

/* The thread that starts the DSP only. */
static int
qmp_send(const char *msg)
{
	if (!wa_qmp || !wa_ipcc) {
		WUJI_LOG("audio: next: AOSS QMP %#x, IPCC %#x\n", AD_QMP_PA, AD_IPCC_PA);
		IOSleep(AD_NEXT_PAUSE_MS);
		wa_qmp = ml_io_map(AD_QMP_PA, 0x1000);
		wa_ipcc = ml_io_map(AD_IPCC_PA, 0x1000);
		if (!wa_qmp || !wa_ipcc) {
			return ENOMEM;
		}
	}
	lck_mtx_lock(&wuji_aoss_lock);
	const int err = qmp_send_locked(msg);
	lck_mtx_unlock(&wuji_aoss_lock);
	return err;
}

/* For kern.wuji_rpmh, by hand, once the DSP is up. */
int
wuji_aoss_send(const char *msg)
{
	lck_mtx_lock(&wuji_aoss_lock);
	const int err = wa_qmp_open ? qmp_send_locked(msg) : EAGAIN;
	lck_mtx_unlock(&wuji_aoss_lock);
	return err;
}

/* ---- files (WujiSoccpStart.c:268-299 fw_read: UniXNU-sheng WifiFirmware.c, with the directory as a parameter) ------------- */

int
wuji_audio_files_ready(unsigned wait_s)
{
	for (unsigned s = 0; native_gpu_addon_stage < 1 && s < wait_s; s++) {
		delay(1000000);
	}
	return native_gpu_addon_stage >= 1 ? 0 : EAGAIN;
}

void
wuji_audio_file_free(uint8_t *data, size_t size)
{
	if (data) IOFreeData(data, size);
}

/* ---- direct read-only UFS modem_a/modem_b FAT fallback for ADSP firmware (zero bytes added to boot_a.img) ---- */

struct wa_modem_part {
	uint32_t lun;
	uint64_t first;
	uint64_t blocks;
	uint64_t cached_lba;
	uint8_t block[4096];
};

static LCK_MTX_DECLARE(wa_modem_lock, &wa_scm_grp);
static struct wa_modem_part *wa_mpart;
static FatVolume *wa_mvol;

static int
wa_modem_read_cb(void *context, uint64_t offset, void *to, size_t length)
{
	struct wa_modem_part *p = (struct wa_modem_part *)context;
	uint8_t *out = (uint8_t *)to;
	const uint64_t limit = p->blocks * 4096ull;
	if (offset > limit || length > limit - offset) {
		return EIO;
	}
	while (length > 0u) {
		const uint64_t lba = offset / 4096ull;
		const size_t within = (size_t)(offset % 4096ull);
		if (within == 0u && length >= 4096u) {
			uint32_t n = (uint32_t)(length / 4096u);
			if (n > 128u) n = 128u;
			if (!native_ufs_part_read(p->lun, p->first + lba, n, out)) return EIO;
			const size_t done = (size_t)n * 4096u;
			out += done; offset += done; length -= done;
			continue;
		}
		if (p->cached_lba != lba) {
			p->cached_lba = UINT64_MAX;
			if (!native_ufs_part_read(p->lun, p->first + lba, 1u, p->block)) return EIO;
			p->cached_lba = lba;
		}
		const size_t take = (4096u - within < length) ? (4096u - within) : length;
		memcpy(out, p->block + within, take);
		out += take; offset += take; length -= take;
	}
	return 0;
}

static int
wa_modem_mount_locked(void)
{
	if (wa_mvol) return 0;
	uint32_t lun = 0;
	uint64_t first = 0, blocks = 0;
	if (!native_ufs_part_find_ab("modem", &lun, &first, &blocks) || !blocks) {
		return ENXIO;
	}
	struct wa_modem_part *p = IOMallocZeroData(sizeof(*p));
	FatVolume *v = IOMallocZeroData(sizeof(*v));
	if (!p || !v) {
		if (p) IOFreeData(p, sizeof(*p));
		if (v) IOFreeData(v, sizeof(*v));
		return ENOMEM;
	}
	p->lun = lun; p->first = first; p->blocks = blocks; p->cached_lba = UINT64_MAX;
	const uint64_t bytes = blocks * 4096ull;
	int frc = fat_mount(v, bytes, wa_modem_read_cb, p);
	if (frc != FatOk) frc = fat_mount_prefix(v, bytes, wa_modem_read_cb, p);
	if (frc != FatOk) {
		WUJI_LOG("audio: modem FAT mount failed (%d)\n", frc);
		IOFreeData(v, sizeof(*v));
		IOFreeData(p, sizeof(*p));
		return EFTYPE;
	}
	wa_mpart = p;
	wa_mvol = v;
	WUJI_LOG("audio: mounted UFS modem FAT (lun %u first %llu blks %llu)\n", lun, first, blocks);
	return 0;
}

static int
wa_modem_read_file(const char *name, uint8_t **data, size_t *size)
{
	*data = NULL; *size = 0;
	lck_mtx_lock(&wa_modem_lock);
	int err = wa_modem_mount_locked();
	if (!err) {
		char fpath[96];
		snprintf(fpath, sizeof(fpath), "image/%s", name);
		FatFile f;
		int frc = fat_open(wa_mvol, fpath, &f);
		if (frc == FatNotFound) err = ENOENT;
		else if (frc != FatOk) err = EIO;
		else if (!f.size || f.size > 32u * 1024 * 1024) err = EINVAL;
		else {
			uint8_t *buf = IOMallocData((size_t)f.size);
			if (!buf) err = ENOMEM;
			else if (fat_read(wa_mvol, &f, 0, buf, (size_t)f.size) != FatOk) {
				IOFreeData(buf, (size_t)f.size);
				err = EIO;
			} else {
				*data = buf;
				*size = (size_t)f.size;
			}
		}
	}
	lck_mtx_unlock(&wa_modem_lock);
	return err;
}

static bool
wa_modem_has_file(const char *name)
{
	bool ok = false;
	lck_mtx_lock(&wa_modem_lock);
	if (wa_modem_mount_locked() == 0) {
		char fpath[96];
		snprintf(fpath, sizeof(fpath), "image/%s", name);
		FatFile f;
		ok = (fat_open(wa_mvol, fpath, &f) == FatOk && f.size > 0);
	}
	lck_mtx_unlock(&wa_modem_lock);
	return ok;
}

int
wuji_audio_file(const char *dir, const char *name, uint8_t **data, size_t *size)
{
	*data = NULL; *size = 0;
	if (native_gpu_addon_stage >= 1) {
		char path[192]; snprintf(path, sizeof(path), kPathFmt, kFwRoot, dir, name);
		vfs_context_t ctx = vfs_context_kernel(); vnode_t vp = NULL;
		int error = vnode_open(path, FREAD, 0, 0, &vp, ctx);
		uint8_t *buffer = NULL; size_t length = 0;
		if (!error) {
			struct vnode_attr va; VATTR_INIT(&va); VATTR_WANTED(&va, va_data_size);
			error = vnode_getattr(vp, &va, ctx);
			if (!error && (vnode_vtype(vp) != VREG || !va.va_data_size || va.va_data_size > 32u * 1024 * 1024)) error = EINVAL;
			if (!error) {
				length = (size_t)va.va_data_size; buffer = IOMallocData(length);
				if (!buffer) error = ENOMEM;
				else {
					int resid = 0;
					error = vn_rdwr(UIO_READ, vp, (caddr_t)buffer, (int)length, 0, UIO_SYSSPACE,
					    IO_NOAUTH, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
					if (!error && resid) error = EIO;
				}
			}
		}
		if (vp) vnode_close(vp, FREAD, ctx);
		if (!error) { *data = buffer; *size = length; return 0; }
		if (buffer) IOFreeData(buffer, length);
		if (strcmp(dir, kAdspDir) != 0) return error;
	} else if (strcmp(dir, kAdspDir) != 0) {
		return EAGAIN;
	}
	return wa_modem_read_file(name, data, size);
}

/* Whether <base>.mbn or <base>.mdt is on the Data volume or UFS modem_a:/image/. */
static bool
fw_present(const char *base)
{
	const char *fmt[2] = {kMbnFmt, kMdtFmt};
	if (native_gpu_addon_stage >= 1) {
		for (unsigned i = 0; i < 2; i++) {
			char name[48], path[192];
			snprintf(name, sizeof(name), fmt[i], base);
			snprintf(path, sizeof(path), kPathFmt, kFwRoot, kAdspDir, name);
			vnode_t vp = NULL;
			if (!vnode_lookup(path, 0, &vp, vfs_context_kernel())) {
				vnode_put(vp);
				return true;
			}
		}
	}
	for (unsigned i = 0; i < 2; i++) {
		char name[48];
		snprintf(name, sizeof(name), fmt[i], base);
		if (wa_modem_has_file(name)) return true;
	}
	return false;
}

/* ---- PAS images (WujiSoccpStart.c:301-500, unchanged but for the directory and the log tag) ------------------------------- */

struct elf32_phdr {
	uint32_t p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_flags, p_align;
};
#define MDT_TYPE_MASK    (7u << 24)
#define MDT_TYPE_HASH    (2u << 24)
#define MDT_RELOCATABLE  (1u << 27)

static bool
mdt_loadable(const struct elf32_phdr *p)
{
	return p->p_type == 1 && (p->p_flags & MDT_TYPE_MASK) != MDT_TYPE_HASH && p->p_memsz;
}

static int
mdt_segment(const char *dir, const char *base, const uint8_t *img, size_t img_size, const struct elf32_phdr *p, unsigned i,
    const uint8_t **out, uint8_t **owned, size_t *owned_size)
{
	char name[48];
	*owned = NULL;
	*owned_size = 0;
	if ((uint64_t)p->p_offset + p->p_filesz <= img_size) {
		*out = img + p->p_offset;
		return 0;
	}
	snprintf(name, sizeof(name), kSegFmt, base, i);
	int err = wuji_audio_file(dir, name, owned, owned_size);
	if (err || *owned_size != p->p_filesz) {
		WUJI_LOG("audio: %s: %d (%lu bytes, segment wants %u)\n", name, err, (unsigned long)*owned_size, p->p_filesz);
		if (!err) {
			wuji_audio_file_free(*owned, *owned_size);
			*owned = NULL;
		}
		return err ? err : EINVAL;
	}
	*out = *owned;
	return 0;
}

/* Boot-arg wuji-adsp-load, for telling the two changes apart on the tablet: what goes back to the way of before 2026-12-22. */
#define WA_OLD_MAPPING 1u       /* the carveouts mapped as Device */
#define WA_OLD_VOTES   2u       /* no CE0 vote */

static uint32_t
load_old(void)
{
	uint32_t v = 0;
	(void)PE_parse_boot_argn(kLoadArg, &v, sizeof(v));
	return v;
}

/* 0, EIO: TrustZone said no, ETIMEDOUT: it put the call to sleep and never finished it. */
static int
scm_error(const struct scm_res *r)
{
	return r->a0 == SCM_WAITQ_SLEEP ? ETIMEDOUT : (r->a0 || r->a1) ? EIO : 0;
}

int
wuji_audio_pas_load(const char *dir, const char *base, unsigned pas, uint64_t region_pa, uint64_t region_size)
{
	char name[48];
	uint8_t *img = NULL;
	size_t size = 0;
	snprintf(name, sizeof(name), kMbnFmt, base);
	int err = wuji_audio_file(dir, name, &img, &size);
	if (err == ENOENT) {
		snprintf(name, sizeof(name), kMdtFmt, base);
		err = wuji_audio_file(dir, name, &img, &size);
	}
	if (err) {
		WUJI_LOG("audio: %s: %d\n", name, err);
		return err;
	}
	uint32_t phoff = 0, phnum = 0;
	if (size >= 52) {
		memcpy(&phoff, img + 28, 4);
		phnum = (uint32_t)img[44] | ((uint32_t)img[45] << 8);
	}
	if (size < 52 || memcmp(img, kElfMagic, 4) || img[4] != 1 || phnum < 2 || phnum > 128 ||
	    (uint64_t)phoff + phnum * sizeof(struct elf32_phdr) > size) {
		IOFreeData(img, size);
		return EINVAL;
	}
	const struct elf32_phdr *ph = (const struct elf32_phdr *)(const void *)(img + phoff);
	unsigned hash = 0;
	uint64_t lo = ~0ull, hi = 0;
	bool reloc = false;
	for (unsigned i = 0; i < phnum; i++) {
		if (!hash && i && (ph[i].p_flags & MDT_TYPE_MASK) == MDT_TYPE_HASH) {
			hash = i;
		}
		if (!mdt_loadable(&ph[i])) {
			continue;
		}
		reloc |= (ph[i].p_flags & MDT_RELOCATABLE) != 0;
		lo = MIN(lo, (uint64_t)ph[i].p_paddr);
		hi = MAX(hi, ((uint64_t)ph[i].p_paddr + ph[i].p_memsz + 0xfff) & ~0xfffull);
	}
	uint32_t ehdr_size = ph[0].p_filesz, hash_size = hash ? ph[hash].p_filesz : 0;
	if (!hash || ph[0].p_type == 1 || lo == ~0ull || hi - lo > region_size || ehdr_size > size) {
		WUJI_LOG("audio: %s: no hash segment or too big (%#llx-%#llx)\n", name, lo, hi);
		IOFreeData(img, size);
		return EINVAL;
	}
	WUJI_LOG("audio: %s: %u segments, hash %u (%u bytes), load %#llx-%#llx%s\n", name, phnum, hash, hash_size, lo, hi,
	    reloc ? kReloc : kEmpty);
	/* Metadata (ELF header and program headers, then the hash segment) in plain contiguous memory. KMA_PERMANENT as
	 * WujiSoccpStart.c: TrustZone may keep reading it until auth_and_reset; one page or two per start, kept. */
	uint64_t md_size = ((uint64_t)ehdr_size + hash_size + 0xfff) & ~0xfffull, md_pa = 0;
	vm_offset_t md = 0;
	if (kmem_alloc_contig(kernel_map, &md, (vm_size_t)md_size, PAGE_MASK, 0, 0,
	    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		IOFreeData(img, size);
		return ENOMEM;
	}
	md_pa = ptoa_64(pmap_find_phys(kernel_pmap, (addr64_t)md));
	memcpy((void *)md, img, ehdr_size);
	const uint8_t *seg = NULL;
	uint8_t *owned = NULL;
	size_t owned_size = 0;
	if (ehdr_size + hash_size == size) {
		seg = img + ehdr_size;          /* a split .mdt: the hash right after the headers, whatever its p_offset says */
	} else if ((err = mdt_segment(dir, base, img, size, &ph[hash], hash, &seg, &owned, &owned_size))) {
		IOFreeData(img, size);
		return err;
	}
	memcpy((void *)(md + ehdr_size), seg, hash_size);
	if (owned) IOFreeData(owned, owned_size);
	flush_dcache64((addr64_t)md_pa, (unsigned)md_size, TRUE);
	struct scm_res r;
	scm_smc(SCM_FN(2, 1), SCM_ARGS(2) | (SCM_RW << 6), pas, md_pa, 0, 0, &r);
	WUJI_LOG("audio: pas %u init_image -> a0 %#llx (%d) a1 %#llx\n", pas, r.a0, (int)(int32_t)r.a0, r.a1);
	if ((err = scm_error(&r))) {
		IOFreeData(img, size);
		return err;
	}
	if (reloc) {
		scm_smc(SCM_FN(2, 2), SCM_ARGS(3), pas, region_pa, hi - lo, 0, &r);
		WUJI_LOG("audio: pas %u mem_setup %#llx+%#llx -> a0 %#llx a1 %#llx\n", pas, region_pa, hi - lo, r.a0, r.a1);
		if ((err = scm_error(&r))) {
			IOFreeData(img, size);
			return err;
		}
	}
	vm_size_t region = (vm_size_t)((region_size + 0xfff) & ~0xfffull);
	const bool device = (load_old() & WA_OLD_MAPPING) != 0;
	WUJI_LOG("audio: next: carveout %#llx + %#lx (mapping %u: 0 write-combined, 1 Device)\n", region_pa, (unsigned long)region, device);
	IOSleep(AD_NEXT_PAUSE_MS);
	/* Unmapped below: an ml_io_map entry is permanent and ml_io_unmap of one panics with kernel_map locked (apfs-109, WujiAudioI2c.c
	 * header). The cmd-db, RSC, QMP and IPCC windows above stay mapped for good, so ml_io_map is right for them. */
	vm_offset_t dev = ml_io_map_unmappable((vm_offset_t)region_pa, region, device ? VM_WIMG_IO : VM_WIMG_WCOMB);
	if (!dev) {
		IOFreeData(img, size);
		return ENOMEM;
	}
	uint64_t reloc_base = reloc ? lo : region_pa, copied = 0, t0 = mach_absolute_time(), ns;
	for (unsigned i = 0; i < phnum && !err; i++) {
		if (!mdt_loadable(&ph[i])) {
			continue;
		}
		uint64_t off = (uint64_t)ph[i].p_paddr - reloc_base;
		if ((int64_t)off < 0 || (off & 3) || off + ph[i].p_memsz > region_size || ph[i].p_filesz > ph[i].p_memsz) {
			err = EINVAL;
			break;
		}
		seg = NULL;
		if (ph[i].p_filesz && (err = mdt_segment(dir, base, img, size, &ph[i], i, &seg, &owned, &owned_size))) {
			break;
		}
		wuji_carve_store((volatile uint8_t *)(dev + off), seg, ph[i].p_filesz,
		    MIN((uint64_t)((ph[i].p_memsz + 3) & ~3u), region_size - off));
		if (owned) IOFreeData(owned, owned_size);
		owned = NULL;
		copied += ph[i].p_filesz;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	ml_io_unmap(dev, region);
	IOFreeData(img, size);
	WUJI_LOG("audio: %s: %d, %llu bytes at %#llx in %llu ms\n", name, err, copied, region_pa, ns / 1000000);
	return err;
}

static int
pas_auth(unsigned pas)
{
	struct scm_res r;
	uint64_t t0 = mach_absolute_time(), ns;
	scm_smc(SCM_FN(2, 5), SCM_ARGS(1), pas, 0, 0, 0, &r);
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	WUJI_LOG("audio: pas %u auth_and_reset -> a0 %#llx a1 %#llx (%llu ms)\n", pas, r.a0, r.a1, ns / 1000000);
	return (r.a0 || r.a1) ? EIO : 0;
}

/* For WujiVideo.c. TrustZone's "busy" (nothing was done) is asked again without the lock, as WujiMpss.c does. */
int
wuji_audio_scm(uint32_t svc, uint32_t cmd, uint64_t arginfo, const uint64_t x[4], uint64_t out[2])
{
	struct scm_res r = {0, 0, 0, 0};
	for (unsigned n = 0; n < 20; n++) {
		scm_smc(SCM_FN(svc, cmd), arginfo, x[0], x[1], x[2], x[3], &r);
		if ((int32_t)r.a0 != -12) {     /* QCOM_SCM_V2_EBUSY */
			break;
		}
		IOSleep(30);
	}
	out[0] = r.a0;
	out[1] = r.a1;
	return scm_error(&r);
}

/* ---- the start (pandora_adsp.c:2765-2822) ---------------------------------------------------------------------------- */

static bool wa_voted;

/*
 * qcom_pas_handover drops the proxy votes. Only the bus vote goes back here: under UniXNU nothing aggregates the apps DRV 2 ARC votes,
 * so an LCX/LMX vote of 0 would replace whatever the boot stages left (DT proxy consumers hold 0x180) for every apps user of those
 * rails - WujiSoccpStart.c's reason for never taking its ARC votes back. Both stay at 384, the boot proxy level. CE0 stays too, for the
 * same reason: TrustZone checks every other image (the GPU's, the SOCCP's) over that bus on whatever vote is there.
 */
static void
unvote(void)
{
	if (!wa_voted) {
		return;
	}
	wa_voted = false;
	(void)bcm_vote(kLp0, 0);
}

int
wuji_audio_pas_start(void)
{
	struct scm_res r;
	/* apfs-106 review: the firmware first. Without it (not staged yet) nothing is voted, no load_state is sent to the AOP and no SCM
	 * call is made: before, the LP0 vote, load_state on and the LCX/LMX votes went out and were unwound only after pas_load failed. */
	if (!fw_present(kAdspDtb) || !fw_present(kAdspMain)) {
		WUJI_LOG("audio: ADSP firmware (%s/%s, %s and %s .mbn or .mdt) not staged: not started\n", kFwRoot, kAdspDir, kAdspDtb,
		    kAdspMain);
		return ENOENT;
	}
	WUJI_LOG("audio: next: SCM PAS calls (TrustZone), LP0 vote, AOSS load_state\n");
	IOSleep(AD_NEXT_PAUSE_MS);
	/* pandora's SCM probe, logged only: is the PAS service there and does it know both ids. */
	scm_smc(SCM_FN(2, 7), SCM_ARGS(1), AD_PAS_MAIN, 0, 0, 0, &r);
	WUJI_LOG("audio: pas_is_supported(%u) -> a0 %#llx a1 %#llx\n", AD_PAS_MAIN, r.a0, r.a1);
	scm_smc(SCM_FN(2, 7), SCM_ARGS(1), AD_PAS_DTB, 0, 0, 0, &r);
	WUJI_LOG("audio: pas_is_supported(%u) -> a0 %#llx a1 %#llx\n", AD_PAS_DTB, r.a0, r.a1);
	/* qcom_q6v5_prepare: the bus (pandora adsp2/adsp3), then load_state, then the proxy rails. */
	wa_voted = true;
	(void)bcm_vote(kLp0, BCM_VOTE_MAX);
	/* DT remoteproc-adsp interconnects "crypto_ddr"; OPPO's Opd2515Rproc.cpp: without CE0 the DSP can stall on DDR. */
	if (!(load_old() & WA_OLD_VOTES)) {
		(void)bcm_vote(kCe0, BCM_VOTE_MAX);
	}
	int err = qmp_send(kQmpOn);
	if (err) {
		unvote();
		return err;
	}
	(void)arc_vote(kLcx, AD_PROXY_LEVEL);
	(void)arc_vote(kLmx, AD_PROXY_LEVEL);
	/* qcom_pas_load + qcom_pas_start: the DTB image (own PAS id), then the main image. */
	if ((err = wuji_audio_pas_load(kAdspDir, kAdspDtb, AD_PAS_DTB, AD_DTB_PA, AD_DTB_SIZE)) || (err = pas_auth(AD_PAS_DTB))) {
		goto fail;
	}
	if ((err = wuji_audio_pas_load(kAdspDir, kAdspMain, AD_PAS_MAIN, AD_MEM_PA, AD_MEM_SIZE)) || (err = pas_auth(AD_PAS_MAIN))) {
		/* No PAS shutdown on any failure: on this SoC it can hang TrustZone (Opd2515Rproc.cpp). The DTB image stays loaded. */
		goto fail;
	}
	return 0;
fail:
	unvote();
	(void)qmp_send(kQmpOff);   /* qcom_q6v5_unprepare */
	return err;
}

void
wuji_audio_pas_handover(void)
{
	unvote();
}
