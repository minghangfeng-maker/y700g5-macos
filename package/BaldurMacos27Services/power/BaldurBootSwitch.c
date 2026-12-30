/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P) Safe Dual-Boot & Self-Flash Device:
 *   /dev/baldur_boota (0600, root-only RW, strictly bounded to LUN 4 "boot_a", 96 MiB)
 *   /dev/baldur_bootb (0400, root-only RO, strictly bounded to LUN 4 "boot_b", 96 MiB)
 *   /dev/baldur_esp   (0600, root-only RW, strictly bounded to LUN 0 "baldur_esp", 256..1024 MiB ESP;
 *                      registered only when LUN 0 carries a dual-GPT verified EFI System Partition)
 *
 * Modeled directly on UniXNU-iceland/package/power/IcelandBootBSwitch.c, targeting TB323FU's
 * active boot slot ("boot_a", Virtual A/B where "boot_b" stores the stock Android backup)
 * plus optional LUN 0 ESP self-update ("baldur_esp").
 *
 * Safety invariants:
 *   1. Root-only (UID 0); character devices only (invisible to diskarbitrationd).
 *   2. open() dynamically verifies LUN 4 GPT "boot_a" / "boot_b" exact 96 MiB geometry, or
 *      LUN 0 Dual-GPT "baldur_esp" (EFI System Partition GUID, 256..1024 MiB, disjoint from
 *      GPT metadata LBA 0..33 / trailing 33 sectors, userdata, and unixnu).
 *   3. write() requires 4096-byte aligned offset & length strictly within partition bounds
 *      (and /dev/baldur_esp also requires 4096-byte aligned read() offset & length).
 *   4. boot_a write() at offset 0 MUST carry a valid Android boot header ("ANDROID!" + header_version == 4);
 *      writes at offset > 0 are rejected unless a valid header was written at offset 0 in this open session.
 *   5. Every write uses FUA=1; close() after any write issues SCSI SYNCHRONIZE CACHE(10) on the target LUN.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <sys/uio.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <miscfs/devfs/devfs.h>
#include <stdint.h>
#include <string.h>

extern kern_return_t thread_terminate(thread_t);

extern int baldur_ufs_boota_init(int allow_write, uint64_t *out_first_lba, uint64_t *out_blocks) __attribute__((weak_import));
extern void baldur_ufs_boota_close(void) __attribute__((weak_import));
extern int baldur_ufs_boota_read(uint64_t rel_lba, uint32_t sectors, void *dst) __attribute__((weak_import));
extern int baldur_ufs_boota_write(uint64_t rel_lba, uint32_t sectors, const void *src, int fua) __attribute__((weak_import));
extern int baldur_ufs_boota_sync(void) __attribute__((weak_import));
extern int baldur_ufs_bootb_init(uint64_t *out_first_lba, uint64_t *out_blocks) __attribute__((weak_import));
extern int baldur_ufs_bootb_read(uint64_t rel_lba, uint32_t sectors, void *dst) __attribute__((weak_import));
extern int baldur_ufs_esp_probe(uint64_t *out_first_lba, uint64_t *out_blocks) __attribute__((weak_import));
extern int baldur_ufs_esp_init(int allow_write, uint64_t *out_first_lba, uint64_t *out_blocks) __attribute__((weak_import));
extern void baldur_ufs_esp_close(void) __attribute__((weak_import));
extern int baldur_ufs_esp_read(uint64_t rel_lba, uint32_t sectors, void *dst) __attribute__((weak_import));
extern int baldur_ufs_esp_write(uint64_t rel_lba, uint32_t sectors, const void *src, int fua) __attribute__((weak_import));
extern int baldur_ufs_esp_sync(void) __attribute__((weak_import));

#define BOOTA_SECTOR_BYTES  4096ULL
#define BOOTA_MAX_SECS      28U
#define BOOTA_BUF_BYTES     (BOOTA_MAX_SECS * BOOTA_SECTOR_BYTES) /* 112 KiB */
#define BOOTA_MINOR         0
#define BOOTB_MINOR         1
#define ESP_MINOR           2
#define BOOTA_DEV_NAME      "baldur_boota"
#define BOOTB_DEV_NAME      "baldur_bootb"
#define ESP_DEV_NAME        "baldur_esp"

static LCK_GRP_DECLARE(g_boot_lck_grp, "baldur-bootswitch");
static LCK_MTX_DECLARE(g_boot_lock, &g_boot_lck_grp);

static uint8_t  g_boot_buf[BOOTA_BUF_BYTES] __attribute__((aligned(4096)));
static int      g_boot_major = -1;
static void    *g_boota_node = NULL;
static void    *g_bootb_node = NULL;
static void    *g_esp_node = NULL;
static int      g_boota_open_cnt = 0;
static uint64_t g_boota_first_lba = 0;
static uint64_t g_boota_blocks = 0;
static uint64_t g_bootb_blocks = 0;
static int      g_boota_header_ok = 0;
static int      g_boota_dirty = 0;
static uint64_t g_boota_written_bytes = 0;
static int      g_esp_open_cnt = 0;
static uint64_t g_esp_first_lba = 0;
static uint64_t g_esp_blocks = 0;
static int      g_esp_writable = 0;
static int      g_esp_dirty = 0;
static uint64_t g_esp_written_bytes = 0;
static int      g_boot_wait_chan = 0;

static int
boot_open(dev_t dev, int flags, int devtype __unused, struct proc *p __unused)
{
	if (kauth_cred_getuid(kauth_cred_get()) != 0) {
		return EPERM;
	}
	const int m = minor(dev);
	lck_mtx_lock(&g_boot_lock);
	if (m == BOOTB_MINOR) {
		if (flags & FWRITE) {
			lck_mtx_unlock(&g_boot_lock);
			return EROFS;
		}
		if (!baldur_ufs_bootb_init || !baldur_ufs_bootb_read) {
			lck_mtx_unlock(&g_boot_lock);
			return ENXIO;
		}
		uint64_t first = 0, blocks = 0;
		int rc = baldur_ufs_bootb_init(&first, &blocks);
		if (rc != 0 || blocks == 0) {
			lck_mtx_unlock(&g_boot_lock);
			printf("[bootswitch] boot_b open rejected (rc=%d)\n", rc);
			return ENXIO;
		}
		g_bootb_blocks = blocks;
		lck_mtx_unlock(&g_boot_lock);
		return 0;
	}

	if (m == ESP_MINOR) {
		if (g_esp_node == NULL || !baldur_ufs_esp_init || !baldur_ufs_esp_close ||
		    !baldur_ufs_esp_read || !baldur_ufs_esp_write || !baldur_ufs_esp_sync) {
			lck_mtx_unlock(&g_boot_lock);
			return ENXIO;
		}
		if (g_esp_open_cnt > 0) {
			lck_mtx_unlock(&g_boot_lock);
			return EBUSY;
		}
		const int allow_write = (flags & FWRITE) != 0 ? 1 : 0;
		uint64_t first = 0, blocks = 0;
		int rc = baldur_ufs_esp_init(allow_write, &first, &blocks);
		if (rc != 0 || blocks == 0) {
			lck_mtx_unlock(&g_boot_lock);
			printf("[bootswitch] baldur_esp open rejected: dual-GPT/ESP verification failed (rw=%d rc=%d)\n",
			       allow_write, rc);
			return ENXIO;
		}
		g_esp_first_lba = first;
		g_esp_blocks = blocks;
		g_esp_writable = allow_write;
		g_esp_dirty = 0;
		g_esp_written_bytes = 0;
		g_esp_open_cnt = 1;
		lck_mtx_unlock(&g_boot_lock);
		return 0;
	}

	if (m != BOOTA_MINOR) {
		lck_mtx_unlock(&g_boot_lock);
		return ENXIO;
	}

	if (!baldur_ufs_boota_init || !baldur_ufs_boota_read ||
	    !baldur_ufs_boota_write || !baldur_ufs_boota_sync) {
		lck_mtx_unlock(&g_boot_lock);
		return ENXIO;
	}
	if (g_boota_open_cnt > 0) {
		lck_mtx_unlock(&g_boot_lock);
		return EBUSY;
	}
	const int allow_write = (flags & FWRITE) != 0 ? 1 : 0;
	uint64_t first = 0, blocks = 0;
	int rc = baldur_ufs_boota_init(allow_write, &first, &blocks);
	if (rc != 0 || blocks == 0) {
		lck_mtx_unlock(&g_boot_lock);
		printf("[bootswitch] boot_a open rejected: dual-GPT verification failed (rw=%d rc=%d)\n", allow_write, rc);
		return ENXIO;
	}
	g_boota_first_lba = first;
	g_boota_blocks = blocks;
	g_boota_header_ok = 0;
	g_boota_dirty = 0;
	g_boota_written_bytes = 0;
	g_boota_open_cnt = 1;
	lck_mtx_unlock(&g_boot_lock);
	return 0;
}

static int
boot_close(dev_t dev, int flags __unused, int devtype __unused, struct proc *p __unused)
{
	const int m = minor(dev);
	if (m == BOOTB_MINOR) {
		return 0;
	}
	if (m == ESP_MINOR) {
		lck_mtx_lock(&g_boot_lock);
		int err = 0;
		if (g_esp_dirty) {
			int src = baldur_ufs_esp_sync ? baldur_ufs_esp_sync() : -1;
			printf("[bootswitch] wrote %llu bytes to LUN0 baldur_esp (first=%llu) sync_rc=%d\n",
			       (unsigned long long)g_esp_written_bytes,
			       (unsigned long long)g_esp_first_lba, src);
			if (src != 0) {
				err = EIO;
			}
		}
		if (baldur_ufs_esp_close) {
			baldur_ufs_esp_close();
		}
		g_esp_first_lba = 0;
		g_esp_blocks = 0;
		g_esp_writable = 0;
		g_esp_dirty = 0;
		g_esp_written_bytes = 0;
		g_esp_open_cnt = 0;
		lck_mtx_unlock(&g_boot_lock);
		return err;
	}
	if (m != BOOTA_MINOR) {
		return ENXIO;
	}
	lck_mtx_lock(&g_boot_lock);
	int err = 0;
	if (g_boota_dirty) {
		int src = baldur_ufs_boota_sync ? baldur_ufs_boota_sync() : -1;
		printf("[bootswitch] wrote %llu bytes to LUN4 boot_a (first=%llu) sync_rc=%d\n",
		       (unsigned long long)g_boota_written_bytes,
		       (unsigned long long)g_boota_first_lba, src);
		if (src != 0) {
			err = EIO;
		}
	}
	if (baldur_ufs_boota_close) {
		baldur_ufs_boota_close();
	}
	g_boota_header_ok = 0;
	g_boota_dirty = 0;
	g_boota_written_bytes = 0;
	g_boota_open_cnt = 0;
	lck_mtx_unlock(&g_boot_lock);
	return err;
}

static int
esp_read(struct uio *uio)
{
	lck_mtx_lock(&g_boot_lock);
	if (!g_esp_open_cnt || g_esp_blocks == 0 || !baldur_ufs_esp_read) {
		lck_mtx_unlock(&g_boot_lock);
		return ENXIO;
	}
	const uint64_t total_bytes = g_esp_blocks * BOOTA_SECTOR_BYTES;
	int err = 0;

	while (uio_resid(uio) > 0) {
		off_t off = uio_offset(uio);
		uint64_t resid = (uint64_t)uio_resid(uio);
		if (off < 0 ||
		    ((uint64_t)off & (BOOTA_SECTOR_BYTES - 1ULL)) != 0ULL ||
		    (resid & (BOOTA_SECTOR_BYTES - 1ULL)) != 0ULL) {
			printf("[bootswitch] esp read rejected: unaligned off=%lld len=%llu\n",
			       (long long)off, (unsigned long long)resid);
			err = EINVAL;
			break;
		}
		uint64_t uoff = (uint64_t)off;
		if (uoff == total_bytes) {
			break;
		}
		if (uoff > total_bytes) {
			printf("[bootswitch] esp read rejected: out of bounds off=%llu max=%llu\n",
			       (unsigned long long)uoff, (unsigned long long)total_bytes);
			err = EINVAL;
			break;
		}
		uint64_t avail = total_bytes - uoff;
		uint64_t want = resid > avail ? avail : resid;
		if (want > BOOTA_BUF_BYTES) want = BOOTA_BUF_BYTES;

		uint64_t rel_lba = uoff / BOOTA_SECTOR_BYTES;
		uint32_t secs = (uint32_t)(want / BOOTA_SECTOR_BYTES);
		if (secs == 0 || rel_lba >= g_esp_blocks || secs > g_esp_blocks - rel_lba) {
			err = EIO;
			break;
		}
		int rrc = baldur_ufs_esp_read(rel_lba, secs, g_boot_buf);
		if (rrc != 0) {
			err = EIO;
			break;
		}
		err = uiomove((caddr_t)g_boot_buf, (int)want, uio);
		if (err != 0) break;
	}

	lck_mtx_unlock(&g_boot_lock);
	return err;
}

static int
boot_read(dev_t dev, struct uio *uio, int ioflag __unused)
{
	const int m = minor(dev);
	if (m == ESP_MINOR) {
		return esp_read(uio);
	}
	if (m != BOOTA_MINOR && m != BOOTB_MINOR) {
		return ENXIO;
	}
	lck_mtx_lock(&g_boot_lock);
	const int is_b = (m == BOOTB_MINOR);
	const uint64_t total_blocks = is_b ? g_bootb_blocks : g_boota_blocks;
	const uint64_t total_bytes = total_blocks * BOOTA_SECTOR_BYTES;
	int err = 0;

	while (uio_resid(uio) > 0) {
		off_t off = uio_offset(uio);
		if (off < 0 || (uint64_t)off >= total_bytes) {
			break;
		}
		uint64_t uoff = (uint64_t)off;
		uint64_t sec_off = uoff & (BOOTA_SECTOR_BYTES - 1ULL);
		uint64_t rel_lba = uoff / BOOTA_SECTOR_BYTES;
		uint64_t avail = total_bytes - uoff;
		uint64_t want = (uint64_t)uio_resid(uio);
		if (want > avail) want = avail;

		uint64_t max_from_buf = BOOTA_BUF_BYTES - sec_off;
		if (want > max_from_buf) want = max_from_buf;

		uint32_t secs = (uint32_t)((sec_off + want + BOOTA_SECTOR_BYTES - 1ULL) / BOOTA_SECTOR_BYTES);
		if (secs == 0 || rel_lba + secs > total_blocks) {
			err = EIO;
			break;
		}
		int rrc = is_b ? baldur_ufs_bootb_read(rel_lba, secs, g_boot_buf)
		               : baldur_ufs_boota_read(rel_lba, secs, g_boot_buf);
		if (rrc != 0) {
			err = EIO;
			break;
		}
		err = uiomove((caddr_t)(g_boot_buf + sec_off), (int)want, uio);
		if (err != 0) break;
	}

	lck_mtx_unlock(&g_boot_lock);
	return err;
}

static int
esp_write(struct uio *uio)
{
	lck_mtx_lock(&g_boot_lock);
	if (!g_esp_open_cnt || g_esp_blocks == 0 || !baldur_ufs_esp_write) {
		lck_mtx_unlock(&g_boot_lock);
		return ENXIO;
	}
	if (!g_esp_writable) {
		lck_mtx_unlock(&g_boot_lock);
		return EROFS;
	}
	const uint64_t total_bytes = g_esp_blocks * BOOTA_SECTOR_BYTES;
	int err = 0;

	while (uio_resid(uio) > 0) {
		off_t off = uio_offset(uio);
		uint64_t resid = (uint64_t)uio_resid(uio);
		if (off < 0 ||
		    ((uint64_t)off & (BOOTA_SECTOR_BYTES - 1ULL)) != 0ULL ||
		    (resid & (BOOTA_SECTOR_BYTES - 1ULL)) != 0ULL) {
			printf("[bootswitch] esp write rejected: unaligned off=%lld len=%llu\n",
			       (long long)off, (unsigned long long)resid);
			err = EINVAL;
			break;
		}
		uint64_t uoff = (uint64_t)off;
		if (uoff >= total_bytes || resid > total_bytes - uoff) {
			printf("[bootswitch] esp write rejected: out of bounds off=%llu len=%llu max=%llu\n",
			       (unsigned long long)uoff, (unsigned long long)resid,
			       (unsigned long long)total_bytes);
			err = ENOSPC;
			break;
		}
		uint64_t chunk = resid > BOOTA_BUF_BYTES ? BOOTA_BUF_BYTES : resid;
		uint32_t secs = (uint32_t)(chunk / BOOTA_SECTOR_BYTES);
		uint64_t rel_lba = uoff / BOOTA_SECTOR_BYTES;
		if (secs == 0 || rel_lba >= g_esp_blocks || secs > g_esp_blocks - rel_lba) {
			err = ENOSPC;
			break;
		}

		err = uiomove((caddr_t)g_boot_buf, (int)chunk, uio);
		if (err != 0) break;

		int wrc = baldur_ufs_esp_write(rel_lba, secs, g_boot_buf, 1);
		if (wrc != 0) {
			printf("[bootswitch] LUN0 baldur_esp UFS write failed at rel_lba=%llu secs=%u rc=%d\n",
			       (unsigned long long)rel_lba, secs, wrc);
			err = EIO;
			break;
		}
		g_esp_dirty = 1;
		g_esp_written_bytes += chunk;
	}

	lck_mtx_unlock(&g_boot_lock);
	return err;
}

static int
boot_write(dev_t dev, struct uio *uio, int ioflag __unused)
{
	const int m = minor(dev);
	if (m == BOOTB_MINOR) {
		return EROFS;
	}
	if (m == ESP_MINOR) {
		return esp_write(uio);
	}
	if (m != BOOTA_MINOR) {
		return ENXIO;
	}
	lck_mtx_lock(&g_boot_lock);
	const uint64_t total_bytes = g_boota_blocks * BOOTA_SECTOR_BYTES;
	int err = 0;

	while (uio_resid(uio) > 0) {
		off_t off = uio_offset(uio);
		uint64_t resid = (uint64_t)uio_resid(uio);
		if (off < 0 ||
		    ((uint64_t)off & (BOOTA_SECTOR_BYTES - 1ULL)) != 0ULL ||
		    (resid & (BOOTA_SECTOR_BYTES - 1ULL)) != 0ULL) {
			printf("[bootswitch] write rejected: unaligned off=%lld len=%llu\n",
			       (long long)off, (unsigned long long)resid);
			err = EINVAL;
			break;
		}
		uint64_t uoff = (uint64_t)off;
		if (uoff >= total_bytes || resid > total_bytes - uoff) {
			printf("[bootswitch] write rejected: out of bounds off=%llu len=%llu max=%llu\n",
			       (unsigned long long)uoff, (unsigned long long)resid,
			       (unsigned long long)total_bytes);
			err = ENOSPC;
			break;
		}
		if (uoff > 0 && !g_boota_header_ok) {
			printf("[bootswitch] write rejected: offset %llu without verified ANDROID! v4 header at 0\n",
			       (unsigned long long)uoff);
			err = EINVAL;
			break;
		}
		uint64_t chunk = resid > BOOTA_BUF_BYTES ? BOOTA_BUF_BYTES : resid;
		uint32_t secs = (uint32_t)(chunk / BOOTA_SECTOR_BYTES);
		uint64_t rel_lba = uoff / BOOTA_SECTOR_BYTES;

		err = uiomove((caddr_t)g_boot_buf, (int)chunk, uio);
		if (err != 0) break;

		if (uoff == 0) {
			uint32_t hdr_ver = 0;
			memcpy(&hdr_ver, g_boot_buf + 40, sizeof(hdr_ver));
			if (memcmp(g_boot_buf, "ANDROID!", 8) != 0 || hdr_ver != 4U) {
				printf("[bootswitch] write rejected: invalid boot header (magic!=ANDROID! or ver=%u!=4)\n",
				       hdr_ver);
				err = EINVAL;
				break;
			}
		}
		int wrc = baldur_ufs_boota_write(rel_lba, secs, g_boot_buf, 1);
		if (wrc != 0) {
			printf("[bootswitch] UFS write failed at rel_lba=%llu secs=%u rc=%d\n",
			       (unsigned long long)rel_lba, secs, wrc);
			err = EIO;
			break;
		}
		if (uoff == 0) {
			g_boota_header_ok = 1;
		}
		g_boota_dirty = 1;
		g_boota_written_bytes += chunk;
	}

	lck_mtx_unlock(&g_boot_lock);
	return err;
}

static const struct cdevsw g_boot_cdevsw = {
	.d_open       = boot_open,
	.d_close      = boot_close,
	.d_read       = boot_read,
	.d_write      = boot_write,
	.d_ioctl      = eno_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = 0,
};

static int
boot_make_nodes(void)
{
	lck_mtx_lock(&g_boot_lock);
	if (g_boot_major < 0) {
		g_boot_major = cdevsw_add(-1, &g_boot_cdevsw);
	}
	if (g_boot_major >= 0 && g_boota_node == NULL) {
		g_boota_node = devfs_make_node(makedev(g_boot_major, BOOTA_MINOR),
		                               DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600,
		                               BOOTA_DEV_NAME);
	}
	if (g_boot_major >= 0 && g_bootb_node == NULL) {
		g_bootb_node = devfs_make_node(makedev(g_boot_major, BOOTB_MINOR),
		                               DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0400,
		                               BOOTB_DEV_NAME);
	}
	int made = (g_boota_node != NULL && g_bootb_node != NULL) ? 1 : 0;
	lck_mtx_unlock(&g_boot_lock);
	return made;
}

static void
boot_maybe_make_esp_node(void)
{
	if (!baldur_ufs_esp_probe || !baldur_ufs_esp_init || !baldur_ufs_esp_close ||
	    !baldur_ufs_esp_read || !baldur_ufs_esp_write || !baldur_ufs_esp_sync) {
		return;
	}
	uint64_t esp_first = 0, esp_blocks = 0;
	if (baldur_ufs_esp_probe(&esp_first, &esp_blocks) != 0 || esp_blocks == 0) {
		/* No valid LUN 0 baldur_esp partition (e.g. legacy single-OS layout): skip silently. */
		return;
	}
	lck_mtx_lock(&g_boot_lock);
	if (g_boot_major >= 0 && g_esp_node == NULL) {
		g_esp_node = devfs_make_node(makedev(g_boot_major, ESP_MINOR),
		                             DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600,
		                             ESP_DEV_NAME);
	}
	void *node = g_esp_node;
	lck_mtx_unlock(&g_boot_lock);
	if (node != NULL) {
		printf("[bootswitch] /dev/%s registered (LUN0 lba=%llu..%llu, %llu MiB)\n",
		       ESP_DEV_NAME,
		       (unsigned long long)esp_first,
		       (unsigned long long)(esp_first + esp_blocks - 1ULL),
		       (unsigned long long)((esp_blocks * BOOTA_SECTOR_BYTES) >> 20));
	}
}

static void
boot_node_thread(void *ctx __unused, wait_result_t res __unused)
{
	unsigned tries = 0;
	while (!boot_make_nodes() && ++tries < 600) {
		struct timespec pause = { 0, 100 * 1000 * 1000 };
		(void)msleep(&g_boot_wait_chan, NULL, PZERO, "bootnode", &pause);
	}
	printf("[bootswitch] /dev/%s + /dev/%s %s after %u waits (major=%d)\n",
	       BOOTA_DEV_NAME, BOOTB_DEV_NAME,
	       (g_boota_node && g_bootb_node) ? "registered" : "FAILED",
	       tries, g_boot_major);
	if (g_boota_node && g_bootb_node) {
		boot_maybe_make_esp_node();
	}
	thread_terminate(current_thread());
}

void
baldur_boot_switch_probe(void)
{
	static volatile uint32_t started = 0;
	if (__atomic_exchange_n(&started, 1U, __ATOMIC_ACQ_REL)) {
		return;
	}
	thread_t th = NULL;
	if (kernel_thread_start(boot_node_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}
