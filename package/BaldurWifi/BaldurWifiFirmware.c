// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BALDUR (TB323FU / SM8850P) WCN7860 "Peach" read-only firmware loader.
 *
 * Mounts the device's own UFS modem_a / modem_b FAT32 partition via
 * NativeUfs's read-only partition helpers (native_ufs_part_find_ab /
 * native_ufs_part_read) and serves image/peach/{amss20.bin, bdwlan.elf,
 * regdb.bin, phy_ucode20.elf, aux_ucode20.elf, qdss_trace_config_v2.cfg}
 * with zero bytes added to boot_a.img.
 */
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <stdint.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/systm.h>

#include "BaldurWifi.h"
#include "vendor/FatVolume.h"

extern int native_ufs_part_find(const char *name, uint32_t *lun, uint64_t *first, uint64_t *blocks);
extern int native_ufs_part_find_ab(const char *baseName, uint32_t *lun, uint64_t *first, uint64_t *blocks);
extern int native_ufs_part_read(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst);

struct baldur_fw_part {
	uint32_t lun;
	uint64_t first;
	uint64_t blocks;
	uint64_t cached_lba;
	uint8_t block[4096];
};

struct baldur_fw_cache_entry {
	char key[96];
	char resolved[112];
	FatFile file;
	int valid;
};

#define BALDUR_FW_CACHE_SLOTS 12u

static LCK_GRP_DECLARE(g_fw_grp, "baldur-wifi-fw");
static LCK_MTX_DECLARE(g_fw_mtx, &g_fw_grp);

static struct baldur_fw_part *g_part;
static FatVolume *g_vol;
static char g_part_label[16];
static struct baldur_fw_cache_entry g_cache[BALDUR_FW_CACHE_SLOTS];
static unsigned g_cache_next;

static int
ufs_part_read_cb(void *context, uint64_t offset, void *to, size_t length)
{
	struct baldur_fw_part *p = (struct baldur_fw_part *)context;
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
try_mount_partition(const char *label, uint32_t lun, uint64_t first, uint64_t blocks)
{
	if (!blocks || blocks > (1ull << 24)) {
		return EINVAL;
	}
	struct baldur_fw_part *p = (struct baldur_fw_part *)kalloc_data(sizeof(*p), Z_WAITOK | Z_ZERO);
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
	int frc = fat_mount(v, bytes, ufs_part_read_cb, p);
	if (frc != FatOk) {
		frc = fat_mount_prefix(v, bytes, ufs_part_read_cb, p);
	}
	if (frc != FatOk) {
		printf("[BALDUR-WIFI] fw: %s (LUN %u first=%llu blocks=%llu) FAT mount failed (%d)\n",
		    label, lun, (unsigned long long)first, (unsigned long long)blocks, frc);
		kfree_data(v, sizeof(*v));
		kfree_data(p, sizeof(*p));
		return ENOENT;
	}

	g_part = p;
	g_vol = v;
	strlcpy(g_part_label, label, sizeof(g_part_label));
	memset(g_cache, 0, sizeof(g_cache));
	g_cache_next = 0;
	printf("[BALDUR-WIFI] fw: mounted %s (LUN %u, %llu blocks, fat%u, cluster=%u B)\n",
	    g_part_label, lun, (unsigned long long)blocks, v->fat32 ? 32u : 16u, v->cluster_bytes);
	return 0;
}

static int
fw_open_locked(void)
{
	if (g_vol != NULL) {
		return 0;
	}

	uint32_t lun = 0;
	uint64_t first = 0, blocks = 0;
	if (native_ufs_part_find_ab("modem", &lun, &first, &blocks)) {
		if (try_mount_partition("modem_ab", lun, first, blocks) == 0) {
			return 0;
		}
	}

	static const char *const kFallbackParts[] = { "modem_a", "modem_b" };
	for (unsigned i = 0; i < sizeof(kFallbackParts) / sizeof(kFallbackParts[0]); i++) {
		if (native_ufs_part_find(kFallbackParts[i], &lun, &first, &blocks)) {
			if (try_mount_partition(kFallbackParts[i], lun, first, blocks) == 0) {
				return 0;
			}
		}
	}
	return ENODEV;
}

static int
fw_lookup_locked(const char *name, FatFile *out_file)
{
	for (unsigned i = 0; i < BALDUR_FW_CACHE_SLOTS; i++) {
		if (g_cache[i].valid && strcmp(g_cache[i].key, name) == 0) {
			*out_file = g_cache[i].file;
			return 0;
		}
	}

	char candidate[112];
	FatFile f;
	int found = 0;

	/* Primary Android /vendor/firmware_mnt layout: image/<name> (e.g. image/peach/amss20.bin). */
	snprintf(candidate, sizeof(candidate), "image/%s", name);
	memset(&f, 0, sizeof(f));
	if (fat_open(g_vol, candidate, &f) == FatOk && !f.directory && f.size > 0u) {
		found = 1;
	}
	if (!found) {
		strlcpy(candidate, name, sizeof(candidate));
		memset(&f, 0, sizeof(f));
		if (fat_open(g_vol, candidate, &f) == FatOk && !f.directory && f.size > 0u) {
			found = 1;
		}
	}
	if (!found) {
		return ENOENT;
	}

	unsigned slot = g_cache_next++ % BALDUR_FW_CACHE_SLOTS;
	memset(&g_cache[slot], 0, sizeof(g_cache[slot]));
	strlcpy(g_cache[slot].key, name, sizeof(g_cache[slot].key));
	strlcpy(g_cache[slot].resolved, candidate, sizeof(g_cache[slot].resolved));
	g_cache[slot].file = f;
	g_cache[slot].valid = 1;

	printf("[BALDUR-WIFI] fw: %s -> %s:/%s (%u B)\n", name, g_part_label, candidate, f.size);
	*out_file = f;
	return 0;
}

int
baldur_wifi_fw_open(void)
{
	lck_mtx_lock(&g_fw_mtx);
	int err = fw_open_locked();
	lck_mtx_unlock(&g_fw_mtx);
	return err;
}

int
baldur_wifi_fw_pread(const char *name, uint64_t off, void *buf, size_t len, uint64_t *size_out)
{
	if (!name || !name[0] || name[0] == '/' || strnstr(name, "..", 96) != NULL) {
		return EINVAL;
	}
	lck_mtx_lock(&g_fw_mtx);
	int err = fw_open_locked();
	FatFile file;
	memset(&file, 0, sizeof(file));
	if (!err) {
		err = fw_lookup_locked(name, &file);
	}
	if (!err && size_out) {
		*size_out = file.size;
	}
	if (!err && len > 0u) {
		if (!buf || off > file.size || len > file.size - off) {
			err = EINVAL;
		} else {
			int frc = fat_read(g_vol, &file, off, buf, len);
			if (frc != FatOk) {
				err = EIO;
			}
		}
	}
	lck_mtx_unlock(&g_fw_mtx);
	return err;
}
