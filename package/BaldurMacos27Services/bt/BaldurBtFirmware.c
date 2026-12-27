/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BALDUR (TB323FU / SM8850P) WCN7860 Bluetooth read-only UFS firmware loader.
 *
 * Mounts the tablet's own UFS bluetooth_a / bluetooth_b FAT16/FAT32 partition
 * (LUN 4, BTFM.bin) via NativeUfs's read-only partition helpers and loads
 * image/brhbtfw20.tlv and image/brhbtnv20.bin directly from flash with zero
 * bytes added to boot_a.img.
 */
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <stdint.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/systm.h>

#include "BaldurBluetooth.h"
#include "FatVolume.h"

extern int native_ufs_part_find(const char *name, uint32_t *lun, uint64_t *first, uint64_t *blocks);
extern int native_ufs_part_find_ab(const char *baseName, uint32_t *lun, uint64_t *first, uint64_t *blocks);
extern int native_ufs_part_read(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst);

struct baldur_bt_part {
	uint32_t lun;
	uint64_t first;
	uint64_t blocks;
	uint64_t cached_lba;
	uint8_t block[4096];
};

static LCK_GRP_DECLARE(g_bt_fw_grp, "baldur-bt-fw");
static LCK_MTX_DECLARE(g_bt_fw_mtx, &g_bt_fw_grp);

static struct baldur_bt_part *g_bt_part;
static FatVolume *g_bt_vol;
static char g_bt_label[24];

static int
bt_ufs_read_cb(void *context, uint64_t offset, void *to, size_t length)
{
	struct baldur_bt_part *p = (struct baldur_bt_part *)context;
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
			if (n > 128u) {
				n = 128u;
			}
			if (!native_ufs_part_read(p->lun, p->first + lba, n, out)) {
				return EIO;
			}
			const size_t done = (size_t)n * 4096u;
			out += done;
			offset += done;
			length -= done;
			continue;
		}
		if (p->cached_lba != lba) {
			p->cached_lba = UINT64_MAX;
			if (!native_ufs_part_read(p->lun, p->first + lba, 1u, p->block)) {
				return EIO;
			}
			p->cached_lba = lba;
		}
		const size_t take = (4096u - within < length) ? (4096u - within) : length;
		memcpy(out, p->block + within, take);
		out += take;
		offset += take;
		length -= take;
	}
	return 0;
}

static int
bt_try_mount(const char *label, uint32_t lun, uint64_t first, uint64_t blocks)
{
	if (!blocks || blocks > (1ull << 22)) {
		return EINVAL;
	}
	struct baldur_bt_part *p = (struct baldur_bt_part *)kalloc_data(sizeof(*p), Z_WAITOK | Z_ZERO);
	FatVolume *v = (FatVolume *)kalloc_data(sizeof(*v), Z_WAITOK | Z_ZERO);
	if (!p || !v) {
		if (p) kfree_data(p, sizeof(*p));
		if (v) kfree_data(v, sizeof(*v));
		return ENOMEM;
	}
	p->lun = lun;
	p->first = first;
	p->blocks = blocks;
	p->cached_lba = UINT64_MAX;

	const uint64_t bytes = blocks * 4096ull;
	int frc = fat_mount(v, bytes, bt_ufs_read_cb, p);
	if (frc != FatOk) {
		frc = fat_mount_prefix(v, bytes, bt_ufs_read_cb, p);
	}
	if (frc != FatOk) {
		static unsigned fail_logs = 0;
		if (fail_logs++ < 3u) {
			uint8_t h[512];
			memset(h, 0, sizeof(h));
			(void)bt_ufs_read_cb(p, 0, h, sizeof(h));
			printf("[BALDUR-BT] fw: %s (LUN %u first=%llu blocks=%llu) FAT mount failed (%d) sig=%02x%02x hdr=%02x%02x%02x%02x %02x%02x%02x%02x bps=%u spc=%u\n",
			    label, lun, (unsigned long long)first, (unsigned long long)blocks, frc,
			    h[510], h[511], h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7],
			    (unsigned)(h[11] | ((unsigned)h[12] << 8)), (unsigned)h[13]);
		}
		kfree_data(v, sizeof(*v));
		kfree_data(p, sizeof(*p));
		return ENOENT;
	}

	g_bt_part = p;
	g_bt_vol = v;
	strlcpy(g_bt_label, label, sizeof(g_bt_label));
	printf("[BALDUR-BT] fw: mounted %s (LUN %u, %llu blocks, fat%u, cluster=%u B, clusters=%u)\n",
	    g_bt_label, lun, (unsigned long long)blocks,
	    v->fat32 ? 32u : (v->fat12 ? 12u : 16u), v->cluster_bytes, v->clusters);
	return 0;
}

static int
bt_fw_mount_locked(void)
{
	if (g_bt_vol != NULL) {
		return 0;
	}
	uint32_t lun = 0;
	uint64_t first = 0, blocks = 0;
	if (native_ufs_part_find_ab("bluetooth", &lun, &first, &blocks)) {
		if (bt_try_mount("bluetooth_ab", lun, first, blocks) == 0) {
			return 0;
		}
	}
	static const char *const kFallbackParts[] = { "bluetooth_a", "bluetooth_b" };
	for (unsigned i = 0; i < sizeof(kFallbackParts) / sizeof(kFallbackParts[0]); i++) {
		if (native_ufs_part_find(kFallbackParts[i], &lun, &first, &blocks)) {
			if (bt_try_mount(kFallbackParts[i], lun, first, blocks) == 0) {
				return 0;
			}
		}
	}
	return ENODEV;
}

int
baldur_bt_fw_load(const char *const *candidates, unsigned count,
                  uint8_t **out_buf, uint32_t *out_len, const char **out_hit)
{
	if (!candidates || !count || !out_buf || !out_len) {
		return EINVAL;
	}
	*out_buf = NULL;
	*out_len = 0;
	if (out_hit) *out_hit = NULL;

	lck_mtx_lock(&g_bt_fw_mtx);
	int err = bt_fw_mount_locked();
	if (err != 0) {
		lck_mtx_unlock(&g_bt_fw_mtx);
		return err;
	}

	FatFile f;
	memset(&f, 0, sizeof(f));
	const char *hit = NULL;
	for (unsigned i = 0; i < count; i++) {
		if (!candidates[i]) continue;
		if (fat_open(g_bt_vol, candidates[i], &f) == FatOk && !f.directory && f.size > 0u) {
			hit = candidates[i];
			break;
		}
	}
	if (!hit) {
		lck_mtx_unlock(&g_bt_fw_mtx);
		return ENOENT;
	}
	if (f.size > 2u * 1024u * 1024u) {
		lck_mtx_unlock(&g_bt_fw_mtx);
		return EFBIG;
	}

	uint8_t *buf = (uint8_t *)kalloc_data(f.size, Z_WAITOK);
	if (!buf) {
		lck_mtx_unlock(&g_bt_fw_mtx);
		return ENOMEM;
	}
	int rrc = fat_read(g_bt_vol, &f, 0, buf, f.size);
	lck_mtx_unlock(&g_bt_fw_mtx);
	if (rrc != FatOk) {
		kfree_data(buf, f.size);
		printf("[BALDUR-BT] fw: read %s:%s failed (%d)\n", g_bt_label, hit, rrc);
		return EIO;
	}

	printf("[BALDUR-BT] fw: loaded %s:%s (%u B)\n", g_bt_label, hit, f.size);
	*out_buf = buf;
	*out_len = f.size;
	if (out_hit) *out_hit = hit;
	return 0;
}

void
baldur_bt_fw_free(uint8_t *buf, uint32_t len)
{
	if (buf && len) {
		kfree_data(buf, len);
	}
}
