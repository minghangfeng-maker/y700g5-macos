// SPDX-License-Identifier: GPL-2.0-only
/*
 * BALDUR (Lenovo Legion Tab Y700 Gen 5 / TB323FU, SM8850P / Kaanapali)
 * Qualcomm WCN7860 "Peach" (PCIe0 17cb:110e) board-level hardware bring-up
 * for the official UniXNU/Ath12kWifi stack:
 *   - Apps RSC DRV2 @ 0x18920000 + cmd-db @ 0x81c60000 RPMh VRM/ARC voting
 *     (shared with Bluetooth via baldur_wcn_vote_rails())
 *   - TB323FU TLMM GPIOs: WLAN_EN=16, SW_CTRL=18/19, PERST=102, CLKREQ=103,
 *     WAKE=104, HOST_SOL=204, DEV_SOL=205
 *   - PCIe0 RC @ 0x01c00000, PHY @ 0x01c06000, CESTA v3 @ 0x01d01000/0x01d05e00,
 *     SM @ 0x01d07000, DBI @ 0x400000000, ATU @ 0x410000000, CFG @ 0x400100000,
 *     BAR0 @ 0x40400000 (2 MiB)
 *   - Isolated Apps SMMU (0x15000000, 1 MiB, 81 CBs) Stage-1 bank for SID 0x1401
 *     mapping a 96 MiB Normal-NC DMA arena at IOVA 0x20000000
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <arm/caches_internal.h>
#include <libkern/libkern.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "BaldurWifi.h"
#include "BaldurWifiHw.h"
#include "ArmSmmu4KProgram.h"
#include "ArmSmmu4KStreams.h"
#include "vendor/NezhaPcieData.h"

extern bool sm8850_apps_smmu_lock(void) __attribute__((weak_import));
extern void sm8850_apps_smmu_unlock(void) __attribute__((weak_import));
extern boolean_t preemption_enabled(void);

static LCK_GRP_DECLARE(g_wifi_plat_grp, "baldur-wifi-plat");
static LCK_MTX_DECLARE(g_wifi_smmu_mtx, &g_wifi_plat_grp);
static LCK_MTX_DECLARE(g_wifi_rpmh_mtx, &g_wifi_plat_grp);

static bool
wifi_can_block(void)
{
	return !ml_at_interrupt_context() && ml_get_interrupts_enabled() && preemption_enabled();
}

static bool
wifi_smmu_lock_acquire(void)
{
	if (!wifi_can_block() || !sm8850_apps_smmu_lock) {
		return false;
	}
	lck_mtx_lock(&g_wifi_smmu_mtx);
	if (!sm8850_apps_smmu_lock()) {
		lck_mtx_unlock(&g_wifi_smmu_mtx);
		return false;
	}
	return true;
}

static void
wifi_smmu_lock_release(void)
{
	if (sm8850_apps_smmu_unlock) {
		sm8850_apps_smmu_unlock();
	}
	lck_mtx_unlock(&g_wifi_smmu_mtx);
}

static unsigned
wifi_mmio_access(uintptr_t va, uint64_t *value, unsigned write, unsigned wide)
{
	if (!va || !value) {
		return 1u;
	}
	if (write) {
		__asm__ volatile("dsb st" ::: "memory");
		if (wide) {
			*(volatile uint64_t *)va = *value;
		} else {
			*(volatile uint32_t *)va = (uint32_t)*value;
		}
		__asm__ volatile("dsb sy" ::: "memory");
	} else {
		if (wide) {
			*value = *(volatile uint64_t *)va;
		} else {
			*value = *(volatile uint32_t *)va;
		}
		__asm__ volatile("dsb ld" ::: "memory");
	}
	return 0u;
}

/* ---- SM8850P RPMh VRM & ARC voting via apps RSC DRV2 (0x18920000) + cmd-db (0x81c60000) ---- */
#define BW_RSC_PA       0x18920000ull
#define BW_RSC_SIZE     0x10000u
#define BW_CMDDB_PA     0x81c60000ull
#define BW_CMDDB_SIZE   0x20000u
#define BW_CMDDB_MAGIC  0x0c0330dbu
#define BW_TCS_OFF      0xd00u
#define BW_TCS_STRIDE   0x2a0u
#define BW_ACTIVE_N     3u

static uintptr_t bw_rsc_va, bw_db_va;
static int bw_rpmh_state; /* 0 uninit, 1 ok, -1 failed */

static inline uint32_t
bw_rd32(uintptr_t base, uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__asm__ volatile("dsb ld" ::: "memory");
	return v;
}

static inline void
bw_wr32(uintptr_t base, uint32_t off, uint32_t v)
{
	__asm__ volatile("dsb st" ::: "memory");
	*(volatile uint32_t *)(base + off) = v;
	__asm__ volatile("dsb sy" ::: "memory");
}

static uint16_t
bw_db16(uint32_t off)
{
	return (uint16_t)(bw_rd32(bw_db_va, off & ~3u) >> (8u * (off & 3u)));
}

static int
bw_rpmh_init_locked(void)
{
	if (bw_rpmh_state != 0) {
		return bw_rpmh_state > 0 ? 0 : ENODEV;
	}
	bw_rsc_va = baldur_wifi_map_mmio(BW_RSC_PA, BW_RSC_SIZE);
	bw_db_va = baldur_wifi_map_mmio(BW_CMDDB_PA, BW_CMDDB_SIZE);
	if (!bw_rsc_va || !bw_db_va) {
		bw_rpmh_state = -1;
		return ENOMEM;
	}
	uint32_t magic = bw_rd32(bw_db_va, 4);
	uint32_t id = bw_rd32(bw_rsc_va, 0);
	unsigned major = (id >> 16) & 0xffu;
	if (magic != BW_CMDDB_MAGIC || major < 3u) {
		printf("[BALDUR-WIFI] RPMh init mismatch id=%#x magic=%#x\n", id, magic);
		bw_rpmh_state = -1;
		return ENODEV;
	}
	bw_rpmh_state = 1;
	return 0;
}

static int
bw_cmddb_find(const char *res, uint32_t *addr, uint32_t *aux, uint32_t *auxlen, unsigned *slave_out)
{
	uint32_t key[2] = {0, 0};
	for (unsigned i = 0; i < 8u && res[i]; i++) {
		key[i / 4u] |= (uint32_t)(uint8_t)res[i] << (8u * (i % 4u));
	}
	for (unsigned i = 0; i < 8u; i++) {
		uint32_t h = 8u + 16u * i;
		unsigned slave = bw_db16(h);
		if (!slave) {
			break;
		}
		uint32_t entries = 144u + bw_db16(h + 2u);
		uint32_t data = 144u + bw_db16(h + 4u);
		unsigned count = bw_db16(h + 6u);
		for (unsigned j = 0; j < count && entries + 24u * (j + 1u) <= BW_CMDDB_SIZE; j++) {
			uint32_t e = entries + 24u * j;
			if (bw_rd32(bw_db_va, e) == key[0] && bw_rd32(bw_db_va, e + 4u) == key[1]) {
				*addr = bw_rd32(bw_db_va, e + 16u);
				if (auxlen) *auxlen = bw_db16(e + 20u);
				if (aux) *aux = data + bw_db16(e + 22u);
				if (slave_out) *slave_out = slave;
				return 0;
			}
		}
	}
	return ENOENT;
}

static int
bw_rpmh_write1_locked(uint32_t addr, uint32_t data)
{
	int chosen = -1;
	for (unsigned t = 0; t < BW_ACTIVE_N && chosen < 0; t++) {
		uint32_t b = BW_TCS_OFF + t * BW_TCS_STRIDE;
		if (bw_rd32(bw_rsc_va, b + 0x28u) != 0u &&
		    bw_rd32(bw_rsc_va, b + 0x24u) == 0u &&
		    bw_rd32(bw_rsc_va, b + 0x2cu) == 0u &&
		    bw_rd32(bw_rsc_va, b + 0x20u) == 0u) {
			chosen = (int)t;
		}
	}
	if (chosen < 0) {
		return EBUSY;
	}
	uint32_t b = BW_TCS_OFF + (uint32_t)chosen * BW_TCS_STRIDE;
	uint32_t bit = 1u << (uint32_t)chosen;
	uint32_t irq_en = bw_rd32(bw_rsc_va, BW_TCS_OFF + 0u);
	bw_wr32(bw_rsc_va, BW_TCS_OFF + 0u, irq_en & ~bit);
	bw_wr32(bw_rsc_va, b + 0x34u, 8u | (1u << 8) | (1u << 16));
	bw_wr32(bw_rsc_va, b + 0x38u, addr);
	bw_wr32(bw_rsc_va, b + 0x3cu, data);
	bw_wr32(bw_rsc_va, b + 0x20u, 1u);
	bw_wr32(bw_rsc_va, b + 0x2cu, 1u);
	bw_wr32(bw_rsc_va, b + 0x24u, 0u);
	bw_wr32(bw_rsc_va, b + 0x24u, 1u << 16);
	bw_wr32(bw_rsc_va, b + 0x24u, (1u << 16) | (1u << 24));
	bool done = false;
	for (int us = 0; us < 100000 && !done; us++) {
		uint32_t cs = bw_rd32(bw_rsc_va, b + 0x40u);
		done = (cs & 0x10100u) == 0x10100u && bw_rd32(bw_rsc_va, b + 0x28u) != 0u;
		if (!done) {
			delay(1);
		}
	}
	bw_wr32(bw_rsc_va, b + 0x24u, 1u << 16);
	bw_wr32(bw_rsc_va, b + 0x24u, 0u);
	bw_wr32(bw_rsc_va, b + 0x2cu, 0u);
	bw_wr32(bw_rsc_va, b + 0x20u, 0u);
	bw_wr32(bw_rsc_va, BW_TCS_OFF + 8u, bit);
	bw_wr32(bw_rsc_va, BW_TCS_OFF + 0u, irq_en);
	return done ? 0 : ETIMEDOUT;
}

static int
baldur_rpmh_resource(const char *name, uint32_t off, uint32_t val)
{
	lck_mtx_lock(&g_wifi_rpmh_mtx);
	int err = bw_rpmh_init_locked();
	uint32_t addr = 0;
	unsigned slave = 0;
	if (!err) err = bw_cmddb_find(name, &addr, NULL, NULL, &slave);
	if (!err && slave != 4u) err = EINVAL;
	if (!err) err = bw_rpmh_write1_locked(addr + off, val);
	lck_mtx_unlock(&g_wifi_rpmh_mtx);
	if (err) {
		printf("[BALDUR-WIFI] RPMh VRM %s+%#x=%u failed: %d\n", name, off, val, err);
	}
	return err;
}

static int
baldur_rpmh_arc(const char *name, uint32_t vlvl)
{
	lck_mtx_lock(&g_wifi_rpmh_mtx);
	int err = bw_rpmh_init_locked();
	uint32_t addr = 0, aux = 0, len = 0;
	unsigned slave = 0;
	if (!err) err = bw_cmddb_find(name, &addr, &aux, &len, &slave);
	if (!err && (slave != 3u || len < 2u)) err = EINVAL;
	if (!err) {
		uint32_t hlvl = 0, n = len / 2u;
		for (; hlvl < n; hlvl++) {
			if (bw_db16(aux + 2u * hlvl) >= vlvl) {
				break;
			}
		}
		if (hlvl == n) hlvl = n - 1u;
		err = bw_rpmh_write1_locked(addr, hlvl);
	}
	lck_mtx_unlock(&g_wifi_rpmh_mtx);
	if (err) {
		printf("[BALDUR-WIFI] RPMh ARC %s=%u failed: %d\n", name, vlvl, err);
	}
	return err;
}

void
baldur_wifi_get_mac(unsigned char out[6])
{
	DTEntry chosen;
	const void *prop = NULL;
	unsigned prop_bytes = 0;
	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) == kSuccess) {
		if (SecureDTGetProperty(chosen, "mac-address-wifi0", &prop, &prop_bytes) == kSuccess &&
		    prop && prop_bytes == 6u) {
			const unsigned char *m = (const unsigned char *)prop;
			if (!(m[0] & 1u) && memcmp(m, "\0\0\0\0\0\0", 6) != 0) {
				memcpy(out, m, 6);
				return;
			}
		}
	}
	char mac_str[32];
	if (PE_parse_boot_arg_str("baldur-wifi-mac", mac_str, sizeof(mac_str))) {
		unsigned b[6] = {0};
		unsigned idx = 0;
		const char *p = mac_str;
		while (*p && idx < 6u) {
			unsigned v = 0, digits = 0;
			while (*p && *p != ':' && digits < 2u) {
				char c = *p++;
				unsigned d = (c >= '0' && c <= '9') ? (unsigned)(c - '0') :
				    (c >= 'a' && c <= 'f') ? (unsigned)(c - 'a' + 10) :
				    (c >= 'A' && c <= 'F') ? (unsigned)(c - 'A' + 10) : 99u;
				if (d >= 16u) break;
				v = (v << 4) | d;
				digits++;
			}
			if (digits == 0u) break;
			b[idx++] = v;
			if (*p == ':') p++;
		}
		if (idx == 6u && !(b[0] & 1u) && (b[0] | b[1] | b[2] | b[3] | b[4] | b[5])) {
			for (unsigned i = 0; i < 6u; i++) out[i] = (unsigned char)b[i];
			return;
		}
	}
	uint64_t seed = 0x0055463332334254ull; /* "TB323FU\0" fallback */
	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) == kSuccess &&
	    SecureDTGetProperty(chosen, "unique-chip-id", &prop, &prop_bytes) == kSuccess &&
	    prop && prop_bytes >= sizeof(seed)) {
		uint64_t chip = 0;
		memcpy(&chip, prop, sizeof(chip));
		if (chip != 0) seed = chip;
	}
	uint64_t h = 0xcbf29ce484222325ull;
	for (unsigned i = 0; i < 8u; i++) {
		h = (h ^ ((seed >> (8u * i)) & 0xffu)) * 0x100000001b3ull;
	}
	for (unsigned i = 0; i < 6u; i++) {
		out[i] = (unsigned char)(h >> (8u * i));
	}
	out[0] = (unsigned char)((out[0] & 0xfeu) | 0x02u);
}

enum {
	W_GCC, W_PARF, W_PHY, W_SM, W_CRM, W_COMMON, W_CRMC, W_DBI,
	W_ATU, W_CFG, W_BAR, W_SMMU, W_EN, W_SW, W_PERST, W_SOL, W_NWIN
};

struct wifi_window {
	uint64_t pa;
	size_t bytes;
	uintptr_t va;
};

static struct wifi_window wifi_windows[W_NWIN] = {
	{0x00100000, 0xb0000, 0},
	{0x01c00000, 0x3000, 0},
	{0x01c06000, 0x2000, 0},
	{0x01d07000, 0x7000, 0},
	{0x01d01000, 0x2000, 0},
	{NEZHA_PCIE_CRM_COMMON_PA, NEZHA_PCIE_CRM_COMMON_BYTES, 0},
	{0x01d03800, 0x2000, 0},
	{0x400000000ull, 0x10000, 0},
	{0x410000000ull, 0x1000, 0},
	{0x400100000ull, 0x4000, 0},
	{0x40400000, 0x200000, 0},
	{0x15000000, 0x100000, 0}, /* TB323FU CanoeP v2 DTB apps-smmu@15000000 = 1 MiB (81 CBs <= 0xd1000) */
	{0x0f110000, 0x1000, 0},   /* TLMM GPIO 16 (WLAN_EN) */
	{0x0f112000, 0x2000, 0},   /* TLMM GPIO 18..19 (SW_CTRL) */
	{0x0f166000, 0x3000, 0},   /* TLMM GPIO 102..104 (PERST/CLKREQ/WAKE) */
	{0x0f1cc000, 0x2000, 0},   /* TLMM GPIO 204..205 (HOST_SOL/DEV_SOL) */
};

#define WIFI_DMA_LIMIT   0x30000000ull /* 256 MiB IOVA budget above BALDUR_WIFI_IOVA */
#define WIFI_TABLE_BYTES 0x50000u      /* 80 pages (1 L1 + 1 L2 + up to 64 L3 = 66 pages for 128 MiB) */

/* SM8850P PCIe0 PARF interrupt control (Linux pcie-qcom.c v2.7+ / v3.x).
 * PARF_INT_ALL_MASK is an enable mask (1 = forward to GIC, 0 = blocked).
 * PARF_INT_MSI_DEV_0_7 (GENMASK(30, 23)) routes DWC iMSI groups 0..7 to GIC SPI 141..148. */
#define WIFI_PARF_INT_ALL_STATUS  0x224u
#define WIFI_PARF_INT_ALL_CLEAR   0x228u
#define WIFI_PARF_INT_ALL_MASK    0x22cu
#define WIFI_PARF_INT_MSI_DEV_0   (1u << 23)
#define WIFI_PARF_INT_MSI_DEV_0_7 0x7f800000u

static int wifi_fault, wifi_link_faulted, wifi_wait;
static unsigned wifi_phase, wifi_bank, wifi_slot;
static unsigned wifi_msi_cap, wifi_pcie_cap, wifi_pm_cap;
static uint32_t wifi_ep_id, wifi_ltssm_up, wifi_restored;
static const char *wifi_step = "init";

static uintptr_t wifi_arena, wifi_tables;
static uint64_t wifi_tables_pa, wifi_context_offset, wifi_check_at, wifi_gr1;
static size_t wifi_arena_bytes;
static uint32_t wifi_context_control;
static ArmSmmu4KIo wifi_smmu_io;
static ArmSmmu4KConfig wifi_table_config;
static ArmSmmu4KResult wifi_table_result;
static ArmSmmu4KContextConfig wifi_context;
static ArmSmmu4KStreamState wifi_stream;
static ArmSmmu4KStreamResult wifi_stream_result;

#define WIFI_TRY(expr) do { int err_ = (expr); if (err_) return err_; } while (0)
static int wifi_dma_health(void);

static void
wifi_sleep(unsigned us)
{
	uint64_t deadline;
	clock_interval_to_deadline(us, NSEC_PER_USEC, &deadline);
	(void)assert_wait_deadline(&wifi_wait, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static uint64_t
wifi_now_us(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000ull;
}

static int
wifi_map(unsigned index)
{
	struct wifi_window *w = &wifi_windows[index];
	if (w->va) return 0;
	w->va = baldur_wifi_map_mmio(w->pa, w->bytes);
	return w->va ? 0 : ENOMEM;
}

static int
wifi_access_impl(unsigned window, size_t off, uint64_t *value, unsigned write, unsigned wide, int allow_on_fault)
{
	struct wifi_window *w = &wifi_windows[window];
	size_t bytes = wide ? 8 : 4;
	if (wifi_fault && !allow_on_fault) return EIO;
	if (!w->va || (off & (bytes - 1)) || off > w->bytes - bytes) return EINVAL;
	if (wifi_mmio_access(w->va + off, value, write, wide)) {
		wifi_fault = 1;
		printf("[BALDUR-WIFI] MMIO fault in %s at %#llx (%s); stopping\n",
		    wifi_step, (unsigned long long)(w->pa + off), write ? "write" : "read");
		return EIO;
	}
	return 0;
}

static int
wifi_access(unsigned window, size_t off, uint64_t *value, unsigned write, unsigned wide)
{
	return wifi_access_impl(window, off, value, write, wide, 0);
}

static int wifi_rd(unsigned w, size_t o, uint32_t *v)
{
	uint64_t value = 0;
	int err = wifi_access(w, o, &value, 0, 0);
	*v = (uint32_t)value;
	return err;
}

static int wifi_wr(unsigned w, size_t o, uint32_t v)
{
	uint64_t value = v;
	return wifi_access(w, o, &value, 1, 0);
}

static int wifi_modify(unsigned w, size_t o, uint32_t clear, uint32_t set)
{
	uint32_t value;
	WIFI_TRY(wifi_rd(w, o, &value));
	return wifi_wr(w, o, (value & ~clear) | set);
}

static int wifi_poll(unsigned w, size_t o, uint32_t mask, uint32_t want, unsigned ms)
{
	uint64_t end = wifi_now_us() + (uint64_t)ms * 1000ull;
	do {
		uint32_t value;
		if (w == W_BAR) WIFI_TRY(wifi_dma_health());
		WIFI_TRY(wifi_rd(w, o, &value));
		if (value != 0xffffffffu && (value & mask) == want) return 0;
		wifi_sleep(1000);
	} while (wifi_now_us() < end);
	return ETIMEDOUT;
}

static int
wifi_pin(unsigned w, size_t off, unsigned mux, unsigned pull, unsigned drive, int output)
{
	if (output >= 0) WIFI_TRY(wifi_modify(w, off + 4, 2, output ? 2 : 0));
	return wifi_modify(w, off, 0x3ff, pull | (mux << 2) | (drive << 6) |
	    (output >= 0 ? (1u << 9) : 0));
}

static int
baldur_wcn_vote_core_rails(void)
{
	static const struct { const char *name; uint16_t mv; uint8_t mode; } rails[] = {
		{"L3G_E0", 1200, 5}, {"L3K_E1", 1200, 7}, {"L2G_E0", 1800, 5},
		{"S2J_E1", 892, 0},  {"S8F_E0", 1876, 0}, {"S7F_E0", 1328, 7},
		{"S1J_E1", 892, 0},
	};
	for (unsigned i = 0; i < sizeof(rails) / sizeof(rails[0]); i++) {
		int err = baldur_rpmh_resource(rails[i].name, 0, rails[i].mv);
		if (err) return err;
		if (rails[i].mode) {
			err = baldur_rpmh_resource(rails[i].name, 8, rails[i].mode);
			if (err) return err;
		}
		err = baldur_rpmh_resource(rails[i].name, 4, 1);
		if (err) return err;
	}
	return 0;
}

int
baldur_wcn_vote_rails(void)
{
	int err = baldur_wcn_vote_core_rails();
	if (err) return err;
	return baldur_rpmh_resource("C1A_E0", 4, 1);
}

static int
wifi_power(void)
{
	static const struct { const char *name; uint16_t mv; uint8_t mode; } phy_rails[] = {
		{"L1D_E0", 1200, 7}, {"L3D_E0", 880, 7}, {"L3I_E0", 880, 7},
	};
	wifi_step = "board power";
	WIFI_TRY(wifi_pin(W_PERST, 0, 0, 1, 0, 0));
	WIFI_TRY(wifi_pin(W_EN, 0, 0, 1, 0, 0));
	wifi_sleep(5000);
	WIFI_TRY(baldur_wcn_vote_core_rails());
	for (unsigned i = 0; i < sizeof(phy_rails) / sizeof(phy_rails[0]); i++) {
		if (baldur_rpmh_resource(phy_rails[i].name, 0, phy_rails[i].mv) == 0) {
			if (phy_rails[i].mode) (void)baldur_rpmh_resource(phy_rails[i].name, 8, phy_rails[i].mode);
			(void)baldur_rpmh_resource(phy_rails[i].name, 4, 1);
		}
	}
	WIFI_TRY(baldur_rpmh_resource("C1A_E0", 4, 1));
	WIFI_TRY(wifi_modify(W_SW, 0, 0x3c, 1u << 2));
	WIFI_TRY(wifi_modify(W_SW, 0x1000, 0x3c, 1u << 2));
	WIFI_TRY(wifi_pin(W_SOL, 0, 0, 1, 1, 0));
	WIFI_TRY(wifi_pin(W_SOL, 0x1000, 0, 0, 0, -1));
	WIFI_TRY(wifi_pin(W_PERST, 0x1000, 1, 3, 0, -1));
	WIFI_TRY(wifi_pin(W_PERST, 0x2000, 0, 3, 0, -1));
	WIFI_TRY(wifi_pin(W_EN, 0, 0, 3, 7, 1));
	wifi_sleep(1000);
	wifi_phase = 1;
	return 0;
}

static int
wifi_cesta(unsigned perf)
{
	uint32_t cfg, enabled, update, busy;
	wifi_step = "CESTA v3";
	WIFI_TRY(wifi_rd(W_COMMON, 0x0c, &enabled));
	WIFI_TRY(wifi_rd(W_COMMON, 4, &cfg));
	printf("[BALDUR-WIFI] CESTA enabled %#x config %#x\n", enabled, cfg);
	unsigned resources = (cfg >> 6) & 15, nodes = (cfg >> 26) & 31;
	unsigned states = cfg & 15, channels = (cfg >> 4) & 3;
	if (!enabled || enabled == 0xffffffffu || channels != 2 || states < 2 || states > 5 ||
	    resources < 1 || resources > 2 || nodes > 16 || perf > 5 ||
	    (nodes && 0xb0 + (nodes - 1) * 0x2c + 0x14 + states * 4 > 0x370)) return ENOTSUP;
	WIFI_TRY(wifi_rd(W_CRM, 0x374, &update));
	WIFI_TRY(wifi_rd(W_CRM, 0x370, &busy));
	if ((update & ~3u) || update == 3 || (busy & ~3u)) return EBUSY;
	unsigned old = update == 2 ? 1 : 0, target = update ? (old ^ 1) : 0;
	for (unsigned type = 0; type < 2; type++) {
		unsigned n = type ? nodes : resources, base = type ? 0xb0 : 0;
		for (unsigned r = 0; r < n; r++) for (unsigned s = 0; s < states; s++) {
			uint32_t value;
			size_t off = base + r * 0x2c + s * 4;
			WIFI_TRY(wifi_rd(W_CRM, off + old * 0x14, &value));
			if (!type && !r && s < 2) value = perf;
			WIFI_TRY(wifi_wr(W_CRM, off + target * 0x14, value));
		}
	}
	WIFI_TRY(wifi_wr(W_CRM, 0x374, 1u << target));
	WIFI_TRY(wifi_poll(W_CRM, 0x370, 1u << target, 1u << target, 10));
	return 0;
}

static int
wifi_pcie_resources(void)
{
	wifi_step = "PCIe state manager";
	WIFI_TRY(wifi_wr(W_SM, 0x1040, 0));
	WIFI_TRY(wifi_wr(W_SM, 0x1048, 0));
	for (unsigned i = 0; i < sizeof(wifi_sm_seq) / 4; i++)
		WIFI_TRY(wifi_wr(W_SM, 4 * i, wifi_sm_seq[i]));
	for (unsigned i = 0; i < sizeof(wifi_sm_branch) / 4; i++)
		WIFI_TRY(wifi_wr(W_SM, 0x1000 + 4 * i, wifi_sm_branch[i]));
	WIFI_TRY(wifi_modify(W_SM, 0x1090, 0, 1));
	WIFI_TRY(baldur_rpmh_arc("lmx.lvl", 384));
	wifi_step = "PCIe PHY GDSC";
	WIFI_TRY(wifi_modify(W_GCC, 0x6c000, 0xfff002, 0x222000));
	WIFI_TRY(wifi_modify(W_GCC, 0x5214c, 4, 0));
	WIFI_TRY(wifi_poll(W_GCC, 0x6c004, 1u << 16, 1u << 16, 10));
	WIFI_TRY(wifi_modify(W_GCC, 0x6c000, 0, 1u << 11));
	WIFI_TRY(wifi_cesta(4)); /* Gen3 -> perf level 4 */
	wifi_phase = 2;
	return 0;
}

static int
wifi_atu(unsigned region, uint32_t type, uint64_t base, uint64_t end, uint64_t target)
{
	unsigned off = region * 0x200;
	WIFI_TRY(wifi_wr(W_ATU, off, type));
	WIFI_TRY(wifi_wr(W_ATU, off + 8, (uint32_t)base));
	WIFI_TRY(wifi_wr(W_ATU, off + 12, (uint32_t)(base >> 32)));
	WIFI_TRY(wifi_wr(W_ATU, off + 16, (uint32_t)end));
	WIFI_TRY(wifi_wr(W_ATU, off + 20, (uint32_t)target));
	WIFI_TRY(wifi_wr(W_ATU, off + 24, (uint32_t)(target >> 32)));
	WIFI_TRY(wifi_wr(W_ATU, off + 4, 1u << 31));
	return wifi_poll(W_ATU, off + 4, 1u << 31, 1u << 31, 10);
}

static unsigned
wifi_sid_hash(unsigned bdf)
{
	unsigned crc = 0;
	for (int shift = 8; shift >= 0; shift -= 8) {
		crc ^= (bdf >> shift) & 255;
		for (unsigned i = 0; i < 8; i++) crc = (crc << 1) ^ ((crc & 128) ? 7 : 0);
		crc &= 255;
	}
	return crc;
}

static int
wifi_core_preset(uint32_t capability)
{
	unsigned offset = 0x100, gen = capability & 15, lanes = (capability >> 4) & 63;
	WIFI_TRY(wifi_modify(W_DBI, 0x8bc, 0, 1));
	for (unsigned visited = 0; offset && visited < 64; visited++) {
		uint32_t header;
		if ((offset & 3) || offset < 0x100 || offset > 0xfc0) return EINVAL;
		WIFI_TRY(wifi_rd(W_DBI, offset, &header));
		if (!header || header == 0xffffffffu) break;
		unsigned id = header & 65535;
		if ((id == 0x19 && gen >= 3) || (id == 0x26 && gen >= 4)) {
			unsigned first = id == 0x19 ? 12 : 32, step = id == 0x19 ? 2 : 4;
			for (unsigned i = 0; i < lanes; i += step)
				WIFI_TRY(wifi_wr(W_DBI, offset + first + i / step * 4, 0x55555555));
		}
		unsigned next = header >> 20;
		if (next && next <= offset) return EINVAL;
		offset = next;
	}
	return wifi_modify(W_DBI, 0x8bc, 1, 0);
}

static int
wifi_mask_interrupts(void)
{
	uint32_t value, next;
	WIFI_TRY(wifi_rd(W_CFG, 4, &value));
	WIFI_TRY(wifi_wr(W_CFG, 4, (value & 0xfffbu) | 0x400));
	wifi_msi_cap = 0;
	wifi_pcie_cap = 0;
	wifi_pm_cap = 0;
	if (value & 0x100000) {
		WIFI_TRY(wifi_rd(W_CFG, 0x34, &next));
		next &= 255;
		uint64_t visited = 0;
		for (unsigned n = 0; next && n < 48; n++) {
			if ((next & 3) || next < 0x40 || next > 0xfc || (visited & (1ull << (next / 4))))
				return EINVAL;
			visited |= 1ull << (next / 4);
			WIFI_TRY(wifi_rd(W_CFG, next, &value));
			uint32_t masked = value;
			unsigned id = value & 255u;
			if (id == 1u && !wifi_pm_cap) wifi_pm_cap = next;
			if (id == 0x10u && !wifi_pcie_cap) wifi_pcie_cap = next;
			if (id == 5u) {
				if (wifi_msi_cap) return EINVAL;
				wifi_msi_cap = next;
				masked &= ~(1u << 16);
			}
			if (id == 0x11u) masked = (masked & ~(1u << 31)) | (1u << 30);
			if (masked != value) {
				WIFI_TRY(wifi_wr(W_CFG, next, masked));
				uint32_t check;
				WIFI_TRY(wifi_rd(W_CFG, next, &check));
				if (check != masked) return EIO;
			}
			next = (value >> 8) & 255;
		}
		if (next) return EINVAL;
	}
	WIFI_TRY(wifi_rd(W_CFG, 4, &value));
	return (value & 0x404) == 0x400 ? 0 : EIO;
}

static int
wifi_pcie_link(void)
{
	uint32_t value, ltssm = 0;
	wifi_step = "PCIe core reset";
	WIFI_TRY(wifi_modify(W_GCC, 0x6b000, 0, 1));
	WIFI_TRY(wifi_modify(W_GCC, 0x6c01c, 0, 1));
	wifi_sleep(1000);
	WIFI_TRY(wifi_modify(W_GCC, 0x6c01c, 1, 0));
	WIFI_TRY(wifi_modify(W_GCC, 0x6b000, 1, 0));
	wifi_sleep(1000);
	wifi_step = "PCIe PARF";
	WIFI_TRY(wifi_wr(W_PARF, 0x1000, 4));
	WIFI_TRY(wifi_modify(W_PARF, 0x40, 1, 0));
	WIFI_TRY(wifi_wr(W_PARF, 0, 0x365e));
	WIFI_TRY(wifi_modify(W_PARF, 0x174, 0, 1u << 4));
	/* Keep forwarding closed until the worker owns SPI 141. */
	WIFI_TRY(wifi_wr(W_PARF, WIFI_PARF_INT_ALL_MASK, 0u));
	WIFI_TRY(wifi_wr(W_PARF, WIFI_PARF_INT_ALL_CLEAR, 0xffffffffu));
	WIFI_TRY(wifi_wr(W_PARF, 0x508, 0));
	WIFI_TRY(wifi_wr(W_PARF, 0x350, 0));
	WIFI_TRY(wifi_wr(W_PARF, 0x354, 4));
	WIFI_TRY(wifi_wr(W_PARF, 0x634, 0x10000000));
	WIFI_TRY(wifi_wr(W_PARF, 0x638, 4));
	WIFI_TRY(wifi_wr(W_PARF, 0x358, 0));
	WIFI_TRY(wifi_wr(W_PARF, 0x35c, 0x80000000));
	WIFI_TRY(wifi_modify(W_PARF, 0x1a8, 1u << 31, 0));
	WIFI_TRY(wifi_modify(W_PARF, 0x1a4, 1, 0));
	WIFI_TRY(wifi_modify(W_PARF, 0x4a0, 1, 0));
	wifi_step = "PCIe PHY sequence";
	WIFI_TRY(wifi_wr(W_PHY, 0x440, 3));
	for (unsigned i = 0; i < sizeof(wifi_phy_seq) / sizeof(wifi_phy_seq[0]); i++) {
		WIFI_TRY(wifi_wr(W_PHY, wifi_phy_seq[i][0], wifi_phy_seq[i][1]));
		if (wifi_phy_seq[i][2]) wifi_sleep(wifi_phy_seq[i][2]);
	}
	wifi_sleep(1000);
	WIFI_TRY(wifi_poll(W_PHY, 0x414, 1u << 7, 0, 100));
	wifi_sleep(10000);
	WIFI_TRY(wifi_modify(W_DBI, 0x714, 0, 1u << 5));
	WIFI_TRY(wifi_modify(W_DBI, 0x80c, 0x1f00, 1u << 8));
	WIFI_TRY(wifi_rd(W_DBI, 0x7c, &value));
	for (unsigned gen = 3; gen <= (value & 15) && gen <= 4; gen++) {
		WIFI_TRY(wifi_modify(W_DBI, 0x890, 3u << 24, (gen - 3) << 24));
		WIFI_TRY(wifi_modify(W_DBI, 0x8a8, 0xffff00, 0));
		WIFI_TRY(wifi_modify(W_DBI, 0x890, 1, 0));
		WIFI_TRY(wifi_modify(W_DBI, 0x8ac, 31, 0));
	}
	WIFI_TRY(wifi_core_preset(value));
	WIFI_TRY(wifi_modify(W_DBI, 0x9c, 15, 3));
	WIFI_TRY(wifi_rd(W_DBI, 0x78, &value));
	WIFI_TRY(wifi_wr(W_DBI, 0x78, (value & 0x8fff) | 0x5000));
	WIFI_TRY(wifi_modify(W_PARF, 0x2c4, 1, 0));
	WIFI_TRY(wifi_pin(W_PERST, 0, 0, 1, 0, 1));
	wifi_sleep(1000);
	wifi_step = "PCIe link training";
	WIFI_TRY(wifi_modify(W_PARF, 0x1b0, 0, 1u << 8));
	WIFI_TRY(wifi_poll(W_DBI, 0xf28, 0x400, 0x400, 100));
	WIFI_TRY(wifi_poll(W_DBI, 0x80, 1u << 29, 1u << 29, 100));
	WIFI_TRY(wifi_rd(W_DBI, 0x80, &value));
	WIFI_TRY(wifi_rd(W_PARF, 0x1b0, &ltssm));
	wifi_ltssm_up = ltssm & 0x3fu;
	printf("[BALDUR-WIFI] PCIe Gen%u x%u (LTSSM %#x)\n",
	    (value >> 16) & 15, (value >> 20) & 63, wifi_ltssm_up);
	WIFI_TRY(wifi_modify(W_DBI, 0x80, 0xffff0003u, 0));
	WIFI_TRY(wifi_wr(W_DBI, 0xb40, 20));
	WIFI_TRY(wifi_modify(W_PARF, 0x2c48, 0, 9));
	for (unsigned i = 0; i < 256; i++) WIFI_TRY(wifi_wr(W_PARF, 0x2000 + 4 * i, 0));
	WIFI_TRY(wifi_wr(W_PARF, 0x2000 + 4 * wifi_sid_hash(0x100), 0x01000100));
	WIFI_TRY(wifi_modify(W_PARF, 0x2c00, 1, 0));
	WIFI_TRY(wifi_atu(0, 4, 0x400100000ull, 0x40010ffffull, 0x01000000ull));
	WIFI_TRY(wifi_atu(2, 0, 0x40300000ull, 0x43ffffffull, 0x40300000ull));
	wifi_step = "Peach endpoint";
	WIFI_TRY(wifi_rd(W_CFG, 0, &value));
	wifi_ep_id = value;
	if (value != 0x110e17cbu) return ENODEV;
	WIFI_TRY(wifi_mask_interrupts());
	if (wifi_pm_cap) {
		uint32_t pmcsr;
		WIFI_TRY(wifi_rd(W_CFG, wifi_pm_cap + 4, &pmcsr));
		if (pmcsr & 3u) {
			WIFI_TRY(wifi_wr(W_CFG, wifi_pm_cap + 4, pmcsr & ~0x8003u));
			wifi_sleep(10000);
		}
	}
	WIFI_TRY(wifi_rd(W_CFG, 4, &value));
	WIFI_TRY(wifi_wr(W_CFG, 4, value & 0xfff8u));
	uint32_t bar, size;
	WIFI_TRY(wifi_rd(W_CFG, 0x10, &bar));
	if ((bar & 7) != 4) return ENOTSUP;
	WIFI_TRY(wifi_wr(W_CFG, 0x10, 0xffffffffu));
	WIFI_TRY(wifi_rd(W_CFG, 0x10, &size));
	WIFI_TRY(wifi_wr(W_CFG, 0x10, bar));
	if ((size & ~15u) != 0xffe00000u) return ENOTSUP;
	WIFI_TRY(wifi_wr(W_CFG, 0x10, 0x40400000u | (bar & 15u)));
	WIFI_TRY(wifi_wr(W_CFG, 0x14, 0));
	WIFI_TRY(wifi_rd(W_CFG, 0x18, &bar));
	if (bar & 1) return ENOTSUP;
	WIFI_TRY(wifi_wr(W_CFG, 0x18, 0x40300000u | (bar & 15u)));
	if ((bar & 6) == 4) WIFI_TRY(wifi_wr(W_CFG, 0x1c, 0));
	WIFI_TRY(wifi_wr(W_DBI, 0x18, 0x00010100));
	WIFI_TRY(wifi_wr(W_DBI, 0x20, 0x43f04030));
	WIFI_TRY(wifi_wr(W_DBI, 0x24, 0x0000fff0));
	WIFI_TRY(wifi_rd(W_DBI, 4, &value));
	WIFI_TRY(wifi_wr(W_DBI, 4, (value & 0xffffu) | 6u));
	WIFI_TRY(wifi_rd(W_CFG, 4, &value));
	WIFI_TRY(wifi_wr(W_CFG, 4, (value & 0xfffbu) | 2u)); /* MEM decode ON, Bus Master OFF */
	wifi_phase = 3;

	uint32_t reglen = 0, mhiver = 0, bhi = 0, bhie = 0, mhistat = 0;
	(void)wifi_rd(W_BAR, 0x00, &reglen);
	(void)wifi_rd(W_BAR, 0x08, &mhiver);
	(void)wifi_rd(W_BAR, 0x28, &bhi);
	(void)wifi_rd(W_BAR, 0x2c, &bhie);
	(void)wifi_rd(W_BAR, 0x48, &mhistat);
	printf("[BALDUR-WIFI] WCN7860 %#x caps pcie=%#x msi=%#x pm=%#x MHI ver=%#x bhi=%#x bhie=%#x stat=%#x\n",
	    wifi_ep_id, wifi_pcie_cap, wifi_msi_cap, wifi_pm_cap, mhiver, bhi, bhie, mhistat);
	return 0;
}

static int wifi_smmu_read32(void *c, size_t o, uint32_t *v) { (void)c; return wifi_rd(W_SMMU, o, v); }
static int wifi_smmu_write32(void *c, size_t o, uint32_t v) { (void)c; return wifi_wr(W_SMMU, o, v); }
static int wifi_smmu_read64(void *c, size_t o, uint64_t *v) { (void)c; return wifi_access(W_SMMU, o, v, 0, 1); }
static int wifi_smmu_write64(void *c, size_t o, uint64_t v) { (void)c; return wifi_access(W_SMMU, o, &v, 1, 1); }
static int wifi_smmu_barrier(void *c) { (void)c; __asm__ volatile("dsb sy" ::: "memory"); return wifi_fault ? EIO : 0; }

/* Fault-safe SMMU IO callbacks used exclusively during teardown/quiesce so
 * DMA isolation still completes even after wifi_fault is latched. */
static int wifi_smmu_q_read32(void *c, size_t o, uint32_t *v) {
	uint64_t tmp = 0; (void)c;
	int err = wifi_access_impl(W_SMMU, o, &tmp, 0, 0, 1);
	*v = (uint32_t)tmp;
	return err;
}
static int wifi_smmu_q_write32(void *c, size_t o, uint32_t v) {
	uint64_t tmp = v; (void)c;
	return wifi_access_impl(W_SMMU, o, &tmp, 1, 0, 1);
}
static int wifi_smmu_q_read64(void *c, size_t o, uint64_t *v) {
	(void)c;
	return wifi_access_impl(W_SMMU, o, v, 0, 1, 1);
}
static int wifi_smmu_q_write64(void *c, size_t o, uint64_t v) {
	(void)c;
	return wifi_access_impl(W_SMMU, o, &v, 1, 1, 1);
}
static int wifi_smmu_q_barrier(void *c) { (void)c; __asm__ volatile("dsb sy" ::: "memory"); return 0; }

static int
wifi_dma_locked(size_t arena_bytes, uintptr_t arena_va, const uint64_t *pa_list, unsigned npages)
{
	uint32_t id0, id1, id2;
	wifi_step = "isolated WLAN SMMU";
	WIFI_TRY(wifi_rd(W_SMMU, 0x20, &id0));
	WIFI_TRY(wifi_rd(W_SMMU, 0x24, &id1));
	WIFI_TRY(wifi_rd(W_SMMU, 0x28, &id2));
	unsigned slots = id0 & 255, banks = id1 & 255, s2banks = (id1 >> 16) & 255;
	uint64_t page = (id1 & (1u << 31)) ? 0x10000 : 0x1000;
	uint64_t cbbase = page << (((id1 >> 28) & 7) + 1);
	if (!(id0 & (1u << 27)) || !slots || slots > 128 || !banks || banks > 128 || s2banks >= banks ||
	    cbbase + banks * page > wifi_windows[W_SMMU].bytes || (id0 & (1u << 8))) return ENOTSUP;

	bool used[128] = {false}, asid_used[256] = {false};
	wifi_slot = ~0u;
	for (unsigned s = 0; s < slots; s++) {
		uint32_t smr, route;
		WIFI_TRY(wifi_rd(W_SMMU, 0x800 + s * 4, &smr));
		WIFI_TRY(wifi_rd(W_SMMU, 0xc00 + s * 4, &route));
		if (!(smr & (1u << 31))) {
			if (wifi_slot == ~0u) wifi_slot = s;
			continue;
		}
		if (((0x1401u ^ smr) & ~(smr >> 16) & 0x7fff) == 0) return EBUSY;
		if (((route >> 16) & 3) == 0 && (route & 255) < banks) used[route & 255] = true;
	}
	for (unsigned b = s2banks; b < banks; b++) {
		if (!used[b]) continue;
		uint32_t ctl;
		WIFI_TRY(wifi_rd(W_SMMU, cbbase + b * page, &ctl));
		if (ctl & 1) {
			uint64_t ttbr;
			WIFI_TRY(wifi_access(W_SMMU, cbbase + b * page + 0x20, &ttbr, 0, 1));
			if ((ttbr >> 48) < 256) asid_used[ttbr >> 48] = true;
		}
	}
	wifi_bank = ~0u;
	if (banks > s2banks + 1u) {
		for (unsigned b = banks - 1u; b-- > s2banks;) {
			if (b == 0u || used[b]) continue;
			uint32_t ctl, fsr;
			WIFI_TRY(wifi_rd(W_SMMU, cbbase + b * page, &ctl));
			WIFI_TRY(wifi_rd(W_SMMU, cbbase + b * page + 0x58, &fsr));
			if (!(ctl & 1u) && (fsr & 0xc00001feu) == 0u) {
				wifi_bank = b;
				break;
			}
		}
	}
	unsigned asid = 1;
	while (asid < 256 && asid_used[asid]) asid++;
	if (wifi_slot == ~0u || wifi_bank == ~0u || asid == 256) return EBUSY;

	wifi_smmu_io = (ArmSmmu4KIo){NULL, wifi_windows[W_SMMU].bytes,
	    wifi_smmu_read32, wifi_smmu_read64, wifi_smmu_write32, wifi_smmu_write64, wifi_smmu_barrier};
	WIFI_TRY(wifi_wr(W_SMMU, 0xc00 + wifi_slot * 4, 2u << 16));
	ArmSmmu4KStream route = {wifi_slot, 0x1401};
	if (ArmSmmu4KCheckFaultedStreams(&wifi_smmu_io, &route, 1, wifi_bank,
	    &wifi_stream_result) != ArmSmmu4KSuccess) return EBUSY;

	wifi_tables = baldur_wifi_alloc_dma_contig(WIFI_TABLE_BYTES, 0, &wifi_tables_pa);
	if (!wifi_tables) return ENOMEM;

	static const uint8_t widths[] = {32, 36, 40, 42, 44, 48};
	unsigned encoding = (id2 >> 4) & 15;
	if (encoding >= sizeof(widths) || ((wifi_tables_pa + WIFI_TABLE_BYTES) >> widths[encoding]))
		return ENOTSUP;
	for (unsigned p = 0; p < npages; p++) {
		uint64_t pa = pa_list[p];
		if (!pa || (pa & 0xfffu) || ((pa + 0x1000ull) >> widths[encoding])) return ENOTSUP;
	}

	/* Seed root/L2/L3 + TCR/MAIR/TTBR0 via ArmSmmu4KBuild on page 0, then populate pages 1..N-1 in O(N). */
	wifi_table_config = (ArmSmmu4KConfig){32, widths[encoding], wifi_tables_pa,
	    (WIFI_DMA_LIMIT - BALDUR_WIFI_IOVA) / 0x1000};
	ArmSmmu4KRange first_range = {BALDUR_WIFI_IOVA, pa_list[0], 0x1000u,
	    ArmSmmu4KRead | ArmSmmu4KWrite, 0, 2};
	if (ArmSmmu4KBuild(&wifi_table_config, &first_range, 1, (uint64_t *)wifi_tables,
	    WIFI_TABLE_BYTES / 0x1000, &wifi_table_result) != ArmSmmu4KSuccess) return ENOTSUP;

	unsigned table_next = (unsigned)wifi_table_result.table_pages;
	const unsigned max_table_pages = WIFI_TABLE_BYTES / 0x1000u;
	for (unsigned p = 1; p < npages; p++) {
		uint64_t address = BALDUR_WIFI_IOVA + (uint64_t)p * 0x1000ull;
		uint64_t *table = (uint64_t *)wifi_tables;
		for (unsigned level = wifi_table_result.start_level; level < 3; level++) {
			unsigned shift = 39 - 9 * level;
			unsigned width = level == wifi_table_result.start_level ? 32 - shift : 9;
			uint64_t *entry = &table[(address >> shift) & ((1u << width) - 1)];
			if (!*entry) {
				if (table_next >= max_table_pages) return ENOMEM;
				*entry = (wifi_tables_pa + 0x1000ull * table_next++) | 3ull;
			}
			uint64_t next_pa = *entry & 0xfffffffff000ull;
			if ((*entry & 3ull) != 3ull || next_pa < wifi_tables_pa ||
			    next_pa - wifi_tables_pa >= WIFI_TABLE_BYTES) return EIO;
			table = (uint64_t *)(wifi_tables + (uintptr_t)(next_pa - wifi_tables_pa));
		}
		uint64_t *leaf = &table[(address >> 12) & 511];
		if (*leaf) return EBUSY;
		*leaf = pa_list[p] | (3ull << 53) | (1ull << 11) | (1ull << 10) |
		    (2ull << 8) | (1ull << 6) | 3ull;
	}
	wifi_table_result.table_pages = table_next;
	wifi_table_result.leaf_pages = npages;
	clean_dcache64((addr64_t)wifi_tables_pa, WIFI_TABLE_BYTES, TRUE);
	__asm__ volatile("dsb sy" ::: "memory");

	wifi_context = (ArmSmmu4KContextConfig){&wifi_table_config, NULL, &wifi_table_result,
	    NULL, id0, id2, asid, 0, 0, 0};
	WIFI_TRY(wifi_wr(W_SMMU, cbbase + wifi_bank * page + 4, 0));
	uint32_t actlr;
	WIFI_TRY(wifi_rd(W_SMMU, cbbase + wifi_bank * page + 4, &actlr));
	if (actlr) return EIO;

	ArmSmmu4KProgramResult result;
	if (ArmSmmu4KProgramDisabledContext(&wifi_smmu_io, wifi_bank, &wifi_context,
	    1000, &result) != ArmSmmu4KSuccess) return EIO;
	if (ArmSmmu4KAttachStreams(&wifi_smmu_io, &wifi_stream, &route, 1, wifi_bank,
	    &wifi_context, &wifi_stream_result) != ArmSmmu4KSuccess) return EIO;

	wifi_gr1 = page;
	wifi_context_offset = cbbase + wifi_bank * page;
	WIFI_TRY(wifi_rd(W_SMMU, wifi_context_offset, &wifi_context_control));
	wifi_context_control &= ~(1u << 6); /* CFIE clear (bounded FSR polling) */
	WIFI_TRY(wifi_wr(W_SMMU, wifi_context_offset, wifi_context_control));
	uint32_t control;
	WIFI_TRY(wifi_rd(W_SMMU, wifi_context_offset, &control));
	if (control != wifi_context_control) return EIO;

	wifi_arena = arena_va;
	wifi_arena_bytes = arena_bytes;
	wifi_phase = 4;
	printf("[BALDUR-WIFI] SID 0x1401 -> bank %u slot %u ASID %u, IOVA %#llx/%#zx (%u pages, %u tbl)\n",
	    wifi_bank, wifi_slot, asid, (unsigned long long)BALDUR_WIFI_IOVA,
	    arena_bytes, npages, table_next);
	return 0;
}

static int
wifi_dma_health(void)
{
	if (!wifi_context_offset) return wifi_fault ? EIO : 0;
	uint64_t now = wifi_now_us();
	if (now < wifi_check_at) return wifi_fault ? EIO : 0;
	wifi_check_at = now + 1000;
	uint32_t fsr, control, smr, s2cr;
	WIFI_TRY(wifi_rd(W_SMMU, wifi_context_offset + 0x58, &fsr));
	WIFI_TRY(wifi_rd(W_SMMU, wifi_context_offset, &control));
	WIFI_TRY(wifi_rd(W_SMMU, 0x800 + wifi_slot * 4, &smr));
	WIFI_TRY(wifi_rd(W_SMMU, 0xc00 + wifi_slot * 4, &s2cr));
	if ((fsr & 0xc00001feu) || control != wifi_context_control ||
	    smr != 0x80001401u || s2cr != wifi_bank) {
		uint64_t far = 0;
		if (fsr & 0xc00001feu) (void)wifi_access(W_SMMU, wifi_context_offset + 0x60, &far, 0, 1);
		printf("[BALDUR-WIFI] own DMA fault/change FSR=%#x FAR=%#llx SCTLR=%#x SMR=%#x S2CR=%#x\n",
		    fsr, (unsigned long long)far, control, smr, s2cr);
		wifi_fault = 1;
		return EIO;
	}
	return 0;
}

static int
wifi_link_ok(uint32_t *ltssm, uint32_t *elbi, uint32_t *link, unsigned ms)
{
	uint64_t end = wifi_now_us() + (uint64_t)ms * 1000ull;
	for (;;) {
		WIFI_TRY(wifi_rd(W_PARF, 0x1b0, ltssm));
		WIFI_TRY(wifi_rd(W_DBI, 0xf28, elbi));
		WIFI_TRY(wifi_rd(W_DBI, 0x80, link));
		unsigned state = *ltssm & 0x3fu;
		if (*elbi != ~0u && (*elbi & 0x400u) && *link != ~0u && (*link & (1u << 29)) &&
		    (state == 0x11u || state == wifi_ltssm_up || (state >= 0x12u && state <= 0x14u))) {
			return 0;
		}
		if (wifi_now_us() >= end) {
			printf("[BALDUR-WIFI] link down: LTSSM=%#x ELBI=%#x LNKSTA=%#x\n",
			    *ltssm, *elbi, *link);
			wifi_link_faulted = 1;
			wifi_fault = 1;
			return ENETDOWN;
		}
		wifi_sleep(1000);
	}
}

/* ---- Exported board hardware API ---- */

int
baldur_wifi_hw_link(void)
{
	wifi_step = "MMIO map";
	for (unsigned i = 0; i < W_NWIN; i++) {
		WIFI_TRY(wifi_map(i));
	}
	WIFI_TRY(wifi_power());
	WIFI_TRY(wifi_pcie_resources());
	WIFI_TRY(wifi_pcie_link());
	return 0;
}

int
baldur_wifi_hw_endpoint(struct baldur_wifi_ep *ep)
{
	if (!ep || wifi_phase < 3 || wifi_fault ||
	    !wifi_windows[W_BAR].va || !wifi_windows[W_CFG].va || !wifi_windows[W_DBI].va) {
		return ENODEV;
	}
	if (!wifi_msi_cap || !wifi_pcie_cap) return ENOTSUP;
	ep->bar = (volatile void *)wifi_windows[W_BAR].va;
	ep->bar_len = wifi_windows[W_BAR].bytes;
	ep->cfg = (volatile uint32_t *)wifi_windows[W_CFG].va;
	ep->dbi = (volatile uint32_t *)wifi_windows[W_DBI].va;
	ep->device_id = (uint16_t)(wifi_ep_id >> 16);
	ep->msi_cap = (uint16_t)wifi_msi_cap;
	ep->pcie_cap = (uint16_t)wifi_pcie_cap;
	return 0;
}

int
baldur_wifi_hw_dma(unsigned mib, struct baldur_wifi_arena *arena)
{
	if (!arena || wifi_phase < 3 || wifi_fault) return ENODEV;
	if (wifi_arena) return EBUSY;
	if (mib < BALDUR_WIFI_DMA_MIB_MIN) mib = BALDUR_WIFI_DMA_MIB_MIN;
	if (mib > BALDUR_WIFI_DMA_MIB_MAX) mib = BALDUR_WIFI_DMA_MIB_MAX;
	const size_t bytes = (size_t)mib << 20;
	const unsigned npages = (unsigned)(bytes / 0x1000u);

	uint64_t *pa_list = (uint64_t *)kalloc_data((size_t)npages * sizeof(uint64_t), Z_WAITOK | Z_ZERO);
	if (!pa_list) return ENOMEM;

	unsigned got_pages = 0;
	uintptr_t va = baldur_wifi_alloc_dma_pages(bytes, 1, pa_list, npages, &got_pages);
	if (!va || got_pages != npages) {
		printf("[BALDUR-WIFI] failed to allocate %u MiB DMA arena (got %u/%u pages)\n",
		    mib, got_pages, npages);
		kfree_data(pa_list, (size_t)npages * sizeof(uint64_t));
		return ENOMEM;
	}

	if (!wifi_smmu_lock_acquire()) {
		printf("[BALDUR-WIFI] refusing SMMU setup: global sm8850_apps_smmu_lock unavailable\n");
		kfree_data(pa_list, (size_t)npages * sizeof(uint64_t));
		return EAGAIN;
	}
	int err = wifi_dma_locked(bytes, va, pa_list, npages);
	wifi_smmu_lock_release();
	kfree_data(pa_list, (size_t)npages * sizeof(uint64_t));
	if (err) return err;

	arena->va = (uint8_t *)wifi_arena;
	arena->iova = BALDUR_WIFI_IOVA;
	arena->bytes = wifi_arena_bytes;
	arena->bank = wifi_bank;
	arena->slot = wifi_slot;
	arena->pages = npages;
	return 0;
}

static bool
wifi_dbi_clock_ok(void)
{
	if (!wifi_windows[W_DBI].va || !wifi_windows[W_GCC].va || !wifi_windows[W_PARF].va ||
	    wifi_phase < 2u) {
		return false;
	}
	uint64_t gdsc = 0, bcr = 0, id = 0;
	if (wifi_access_impl(W_GCC, 0x6c004u, &gdsc, 0, 0, 1) != 0 ||
	    ((uint32_t)gdsc & (1u << 16)) == 0u) {
		return false;
	}
	if (wifi_access_impl(W_GCC, 0x6b000u, &bcr, 0, 0, 1) != 0 ||
	    ((uint32_t)bcr & 1u) != 0u) {
		return false;
	}
	if (wifi_access_impl(W_DBI, 0u, &id, 0, 0, 1) != 0 ||
	    (uint32_t)id == 0u || (uint32_t)id == 0xffffffffu) {
		return false;
	}
	return true;
}

int
baldur_wifi_hw_dbi_ok(void)
{
	return wifi_dbi_clock_ok() ? 1 : 0;
}

int
baldur_wifi_hw_msi_parf_enable(int on)
{
	if (!wifi_dbi_clock_ok()) return ENODEV;
	if (on) {
		if (wifi_fault) return EIO;
		uint64_t val = WIFI_PARF_INT_MSI_DEV_0_7;
		if (wifi_access_impl(W_PARF, WIFI_PARF_INT_ALL_CLEAR, &val, 1, 0, 0) != 0) return EIO;
		val = WIFI_PARF_INT_MSI_DEV_0;
		if (wifi_access_impl(W_PARF, WIFI_PARF_INT_ALL_MASK, &val, 1, 0, 0) != 0) return EIO;
		uint64_t rb = 0;
		if (wifi_access_impl(W_PARF, WIFI_PARF_INT_ALL_MASK, &rb, 0, 0, 0) != 0) return EIO;
		return ((uint32_t)rb & WIFI_PARF_INT_MSI_DEV_0) != 0u ? 0 : EIO;
	}
	uint64_t zero = 0u;
	(void)wifi_access_impl(W_PARF, WIFI_PARF_INT_ALL_MASK, &zero, 1, 0, 1);
	uint64_t clr = WIFI_PARF_INT_MSI_DEV_0_7;
	(void)wifi_access_impl(W_PARF, WIFI_PARF_INT_ALL_CLEAR, &clr, 1, 0, 1);
	return 0;
}

int
baldur_wifi_hw_msi_parf_diag(uint32_t *status, uint32_t *mask)
{
	if (status) *status = 0u;
	if (mask) *mask = 0u;
	if (!wifi_dbi_clock_ok()) return ENODEV;
	uint64_t st = 0, mk = 0;
	if (wifi_access_impl(W_PARF, WIFI_PARF_INT_ALL_STATUS, &st, 0, 0, 1) != 0 ||
	    wifi_access_impl(W_PARF, WIFI_PARF_INT_ALL_MASK, &mk, 0, 0, 1) != 0) {
		return EIO;
	}
	if (status) *status = (uint32_t)st;
	if (mask) *mask = (uint32_t)mk;
	return 0;
}

static bool
wifi_link_up_now(void)
{
	if (wifi_link_faulted || wifi_phase < 3u || !wifi_windows[W_CFG].va || !wifi_dbi_clock_ok()) {
		return false;
	}
	uint64_t ltssm = 0, elbi = 0, link = 0;
	if (wifi_access_impl(W_PARF, 0x1b0u, &ltssm, 0, 0, 1) != 0 ||
	    wifi_access_impl(W_DBI, 0xf28u, &elbi, 0, 0, 1) != 0 ||
	    wifi_access_impl(W_DBI, 0x80u, &link, 0, 0, 1) != 0) {
		return false;
	}
	const uint32_t e = (uint32_t)elbi;
	const uint32_t l = (uint32_t)link;
	const unsigned state = (unsigned)((uint32_t)ltssm & 0x3fu);
	return e != 0xffffffffu && (e & 0x400u) != 0u &&
	       l != 0xffffffffu && (l & (1u << 29)) != 0u &&
	       (state == 0x11u || state == wifi_ltssm_up || (state >= 0x12u && state <= 0x14u));
}

static int
wifi_smmu_teardown_locked(const char **fail_stage)
{
	if (!wifi_windows[W_SMMU].va || !wifi_context_offset) {
		return 0;
	}
	if (!wifi_smmu_lock_acquire()) {
		*fail_stage = "smmu global lock unavailable";
		return EAGAIN;
	}

	int err = 0;
	uint32_t id0 = 0, id1 = 0, id2 = 0;
	ArmSmmu4KIo qio = {
		NULL, wifi_windows[W_SMMU].bytes,
		wifi_smmu_q_read32, wifi_smmu_q_read64,
		wifi_smmu_q_write32, wifi_smmu_q_write64,
		wifi_smmu_q_barrier
	};
	if (wifi_smmu_q_read32(NULL, 0x20u, &id0) != 0 ||
	    wifi_smmu_q_read32(NULL, 0x24u, &id1) != 0 ||
	    wifi_smmu_q_read32(NULL, 0x28u, &id2) != 0) {
		*fail_stage = "smmu id read";
		err = EIO;
		goto out;
	}
	const unsigned slots = id0 & 255u;
	const unsigned banks = id1 & 255u;
	const unsigned s2banks = (id1 >> 16) & 255u;
	const uint64_t page = (id1 & (1u << 31)) ? 0x10000ull : 0x1000ull;
	const uint64_t cbbase = page << (((id1 >> 28) & 7u) + 1u);
	if (!slots || slots > 128u || !banks || banks > 128u || s2banks >= banks ||
	    wifi_slot >= slots || wifi_bank < s2banks || wifi_bank >= banks ||
	    cbbase + (uint64_t)wifi_bank * page != wifi_context_offset ||
	    wifi_context_offset + 0x1000ull > wifi_windows[W_SMMU].bytes) {
		*fail_stage = "smmu geometry mismatch";
		err = EIO;
		goto out;
	}

	/* Re-verify our SMR exact match for SID 0x1401 and S2CR currently translating to wifi_bank. */
	uint32_t my_smr = 0, my_s2cr = 0;
	if (wifi_smmu_q_read32(NULL, 0x800u + wifi_slot * 4u, &my_smr) != 0 ||
	    wifi_smmu_q_read32(NULL, 0xc00u + wifi_slot * 4u, &my_s2cr) != 0) {
		*fail_stage = "smmu stream read";
		err = EIO;
		goto out;
	}
	if (my_smr != 0x80001401u || ((my_s2cr >> 16) & 3u) != 0u || (my_s2cr & 0xffu) != wifi_bank) {
		printf("[BALDUR-WIFI] smmu stream ownership mismatch slot=%u smr=%#x s2cr=%#x want_bank=%u\n",
		    wifi_slot, my_smr, my_s2cr, wifi_bank);
		*fail_stage = "smmu stream ownership mismatch";
		err = EIO;
		goto out;
	}

	/* Scan all SMR/S2CR entries to compute active translation references to wifi_bank. */
	unsigned bank_refs = 0u;
	for (unsigned s = 0u; s < slots; s++) {
		uint32_t smr = 0, s2cr = 0;
		if (wifi_smmu_q_read32(NULL, 0x800u + s * 4u, &smr) != 0 ||
		    wifi_smmu_q_read32(NULL, 0xc00u + s * 4u, &s2cr) != 0) {
			*fail_stage = "smmu stream scan";
			err = EIO;
			goto out;
		}
		if ((smr & (1u << 31)) != 0u && ((s2cr >> 16) & 3u) == 0u && (s2cr & 0xffu) == wifi_bank) {
			bank_refs++;
		}
	}

	/* Re-verify CB ownership (CBAR/CBA2R/TCR/TCR2/TTBR0/TTBR1/MAIR/SCTLR/ASID) before touching CB. */
	ArmSmmu4KContextConfig actual = wifi_context;
	actual.id0 = id0;
	actual.id2 = id2;
	ArmSmmu4KContextImage expected = {0};
	ArmSmmu4KContextImage observed = {0};
	bool cb_owned = false;
	if (ArmSmmu4KEncodeContext(&actual, &expected) == ArmSmmu4KSuccess &&
	    wifi_smmu_q_read32(NULL, (size_t)(page + wifi_bank * 4u), &observed.cbar) == 0 &&
	    wifi_smmu_q_read32(NULL, (size_t)(page + 0x800u + wifi_bank * 4u), &observed.cba2r) == 0 &&
	    wifi_smmu_q_read32(NULL, (size_t)(wifi_context_offset + 0x30u), &observed.tcr) == 0 &&
	    wifi_smmu_q_read32(NULL, (size_t)(wifi_context_offset + 0x10u), &observed.tcr2) == 0 &&
	    wifi_smmu_q_read64(NULL, (size_t)(wifi_context_offset + 0x20u), &observed.ttbr0) == 0 &&
	    wifi_smmu_q_read64(NULL, (size_t)(wifi_context_offset + 0x28u), &observed.ttbr1) == 0 &&
	    wifi_smmu_q_read32(NULL, (size_t)(wifi_context_offset + 0x38u), &observed.mair0) == 0 &&
	    wifi_smmu_q_read32(NULL, (size_t)(wifi_context_offset + 0x3cu), &observed.mair1) == 0 &&
	    wifi_smmu_q_read32(NULL, (size_t)wifi_context_offset, &observed.sctlr) == 0) {
		const uint32_t tbi_set = observed.tcr2 & ~expected.tcr2 & 0x60u;
		/* Accept ASIDPNE (bit 12) readback 0 and our intentional CFIE (bit 6) clear. */
		const uint32_t sctlr_tol = (expected.sctlr & ~observed.sctlr & 0x1040u);
		cb_owned = (observed.cbar == expected.cbar) &&
		           (observed.cba2r == expected.cba2r) &&
		           (observed.tcr == expected.tcr) &&
		           (((expected.tcr2 ^ observed.tcr2) & ~tbi_set) == 0u) &&
		           (observed.ttbr0 == expected.ttbr0) &&
		           (observed.ttbr1 == expected.ttbr1) &&
		           (observed.mair0 == expected.mair0) &&
		           (observed.mair1 == expected.mair1) &&
		           (((expected.sctlr ^ observed.sctlr) & ~sctlr_tol) == 0u);
	}

	/* Isolate ONLY our verified SID 0x1401 stream slot: write S2CR = FAULT, barrier, readback verify. */
	const uint32_t fault_s2cr = 2u << 16;
	uint32_t s2cr_rb = 0;
	if (wifi_smmu_q_write32(NULL, 0xc00u + wifi_slot * 4u, fault_s2cr) != 0 ||
	    wifi_smmu_q_barrier(NULL) != 0 ||
	    wifi_smmu_q_read32(NULL, 0xc00u + wifi_slot * 4u, &s2cr_rb) != 0 ||
	    s2cr_rb != fault_s2cr) {
		printf("[BALDUR-WIFI] smmu FAULT readback failed slot=%u rb=%#x\n", wifi_slot, s2cr_rb);
		*fail_stage = "smmu stream fault verify";
		err = EIO;
		goto out;
	}

	/* NEVER touch CB registers if bank is shared (bank_refs != 1) or CB ownership is unverified. */
	if (bank_refs != 1u || !cb_owned) {
		printf("[BALDUR-WIFI] smmu SID 0x1401 faulted; CB %u left untouched (bank_refs=%u cb_owned=%u ttbr0=%#llx)\n",
		    wifi_bank, bank_refs, cb_owned ? 1u : 0u, (unsigned long long)observed.ttbr0);
		*fail_stage = "smmu cb not exclusively owned";
		err = EBUSY;
		goto out;
	}

	/* Exclusively owned CB: disable SCTLR (M=0, CFIE=0), verify readback, then TLBIALL + TLBSYNC. */
	uint32_t sctlr_rb = 0xffffffffu;
	if (wifi_smmu_q_write32(NULL, (size_t)wifi_context_offset, 0u) != 0 ||
	    wifi_smmu_q_barrier(NULL) != 0 ||
	    wifi_smmu_q_read32(NULL, (size_t)wifi_context_offset, &sctlr_rb) != 0 ||
	    sctlr_rb != 0u) {
		printf("[BALDUR-WIFI] smmu CB %u disable readback failed sctlr=%#x (tables retained)\n",
		    wifi_bank, sctlr_rb);
		*fail_stage = "smmu cb disable verify";
		err = EIO;
		goto out;
	}

	ArmSmmu4KProgramResult r;
	const ArmSmmu4KStatus st = ArmSmmu4KSyncContextTlb(
	    &qio, wifi_context_offset, wifi_context.asid, 1u, 1000u, &r);
	if (st != ArmSmmu4KSuccess || !r.tlb_synchronized) {
		printf("[BALDUR-WIFI] smmu CB %u TLBIALL sync failed st=%d synced=%u (tables retained)\n",
		    wifi_bank, (int)st, r.tlb_synchronized);
		*fail_stage = "smmu tlbiall sync";
		err = ETIMEDOUT;
		goto out;
	}

out:
	wifi_smmu_lock_release();
	return err;
}

int
baldur_wifi_hw_quiesce_ex(int assert_reset, int emergency)
{
	uint64_t raw = 0;
	int first_err = 0;
	const char *fail_stage = NULL;

	/* Latch wifi_fault BEFORE teardown so no concurrent path can re-enable DMA or MMIO. */
	wifi_fault = 1;
	__asm__ volatile("dsb sy" ::: "memory");

	const bool dbi_ok = wifi_dbi_clock_ok();

	/* 1. Disable PARF MSI forwarding + DesignWare PCIe0 DBI iMSI generation (only if DBI clock is verified on). */
	if (dbi_ok) {
		raw = 0u;
		(void)wifi_access_impl(W_PARF, WIFI_PARF_INT_ALL_MASK, &raw, 1, 0, 1);
		raw = WIFI_PARF_INT_MSI_DEV_0_7;
		(void)wifi_access_impl(W_PARF, WIFI_PARF_INT_ALL_CLEAR, &raw, 1, 0, 1);
		raw = 0u;
		(void)wifi_access_impl(W_DBI, 0x828u, &raw, 1, 0, 1); /* MSI_CTRL_INT_0_EN = 0 */
		raw = 0xffffffffu;
		(void)wifi_access_impl(W_DBI, 0x82cu, &raw, 1, 0, 1); /* MSI_CTRL_INT_0_MASK = all */
		raw = 0xffffffffu;
		(void)wifi_access_impl(W_DBI, 0x830u, &raw, 1, 0, 1); /* MSI_CTRL_INT_0_STATUS W1C */
		(void)wifi_access_impl(W_DBI, 0x830u, &raw, 0, 0, 1); /* readback drain */
	}

	/* 2. Clear endpoint BME + disable INTx ONLY if PCIe link is confirmed up (skip W_CFG on link-down). */
	if (wifi_link_up_now()) {
		uint64_t id = 0;
		if (wifi_access_impl(W_CFG, 0u, &id, 0, 0, 1) == 0 &&
		    (uint32_t)id == 0x110e17cbu) {
			raw = 0;
			if (wifi_access_impl(W_CFG, 4u, &raw, 0, 0, 1) == 0 &&
			    (uint32_t)raw != 0xffffffffu) {
				/* Write low 16-bit Command only (upper 16 bits zero so W1C status bits are untouched). */
				raw = (((uint32_t)raw) & 0xfffbu) | 0x400u;
				(void)wifi_access_impl(W_CFG, 4u, &raw, 1, 0, 1);
				uint64_t ep_rb = 0;
				if (wifi_access_impl(W_CFG, 4u, &ep_rb, 0, 0, 1) != 0 ||
				    ((uint32_t)ep_rb & 4u) != 0u) {
					if (!first_err) { first_err = EIO; fail_stage = "ep bme clear"; }
				}
			}
		}
	}

	/* 3. Clear Root Complex Bus Master Enable (low 16-bit Command ONLY; never clobber W1C Status bits)
	 *    with readback confirmation and upstream DMA drain delay. */
	if (dbi_ok && wifi_phase >= 3u) {
		raw = 0;
		if (wifi_access_impl(W_DBI, 4u, &raw, 0, 0, 1) == 0 &&
		    (uint32_t)raw != 0xffffffffu) {
			raw = ((uint32_t)raw) & 0xfffbu; /* mask low 16 bits, clear bit 2 (BME), high 16 bits = 0 */
			(void)wifi_access_impl(W_DBI, 4u, &raw, 1, 0, 1);
			uint64_t rc_rb = 0;
			if (wifi_access_impl(W_DBI, 4u, &rc_rb, 0, 0, 1) != 0 ||
			    ((uint32_t)rc_rb & 4u) != 0u) {
				if (!first_err) { first_err = EIO; fail_stage = "rc bme clear"; }
			} else {
				delay(1000); /* Allow in-flight upstream DMA transactions to drain */
			}
		} else if (!first_err) {
			first_err = EIO;
			fail_stage = "rc command read";
		}
	}

	/* 4. On full shutdown/fault reset, assert PERST# low with verified readback + hold delay
	 *    BEFORE pulling WLAN_EN low for clean board power-down/cold reboot. */
	if (assert_reset) {
		if (wifi_windows[W_PERST].va) {
			raw = 0;
			if (wifi_access_impl(W_PERST, 4u, &raw, 0, 0, 1) == 0) {
				raw &= ~2ull;
				(void)wifi_access_impl(W_PERST, 4u, &raw, 1, 0, 1);
				uint64_t p_rb = 0;
				if (wifi_access_impl(W_PERST, 4u, &p_rb, 0, 0, 1) != 0 ||
				    ((uint32_t)p_rb & 2u) != 0u) {
					if (!first_err) { first_err = EIO; fail_stage = "perst assert"; }
				}
			}
			delay(5000); /* Hold PERST# low before de-asserting WLAN_EN */
		}
		if (wifi_windows[W_EN].va) {
			raw = 0;
			if (wifi_access_impl(W_EN, 4u, &raw, 0, 0, 1) == 0) {
				raw &= ~2ull;
				(void)wifi_access_impl(W_EN, 4u, &raw, 1, 0, 1);
				uint64_t e_rb = 0;
				if (wifi_access_impl(W_EN, 4u, &e_rb, 0, 0, 1) != 0 ||
				    ((uint32_t)e_rb & 2u) != 0u) {
					if (!first_err) { first_err = EIO; fail_stage = "wlan_en low"; }
				}
			}
		}
		wifi_link_faulted = 1;
	}

	/* 5. Shared Apps SMMU teardown: ONLY in schedulable normal mode under sm8850_apps_smmu_lock.
	 *    In non-preemptible/terminal emergency context, NEVER touch shared SMMU registers. */
	if (!emergency && wifi_windows[W_SMMU].va && wifi_context_offset) {
		const char *smmu_stage = NULL;
		const int smmu_err = wifi_smmu_teardown_locked(&smmu_stage);
		if (smmu_err && !first_err) {
			first_err = smmu_err;
			fail_stage = smmu_stage ? smmu_stage : "smmu teardown";
		}
	}

	if (assert_reset) {
		wifi_phase = 0u;
	} else if (wifi_phase > 4u) {
		wifi_phase = 4u;
	}
	__asm__ volatile("dsb sy" ::: "memory");
	if (first_err) {
		printf("[BALDUR-WIFI] hw quiesce(reset=%d,emerg=%d) failed at stage '%s' (err=%d)\n",
		    assert_reset, emergency, fail_stage ? fail_stage : "unknown", first_err);
	}
	return first_err;
}

void
baldur_wifi_hw_quiesce(int assert_reset)
{
	(void)baldur_wifi_hw_quiesce_ex(assert_reset, wifi_can_block() ? 0 : 1);
}

int
baldur_wifi_hw_master(int on)
{
	uint64_t raw = 0;
	uint32_t value, check;
	wifi_step = "endpoint bus master";
	if (on && (wifi_fault || !wifi_context_offset)) return EPERM;
	/* Never touch W_CFG when link is down/faulted; caller's single stop owner performs isolation. */
	if (!on && (wifi_fault || !wifi_link_up_now())) {
		return EIO;
	}
	const int allow_fault = (on == 0) ? 1 : 0;
	if (wifi_access_impl(W_CFG, 4, &raw, 0, 0, allow_fault) != 0 ||
	    (uint32_t)raw == 0xffffffffu) {
		return EIO;
	}
	value = ((uint32_t)raw & 0xfffbu) | 2u | (on ? 4u : 0u);
	raw = value;
	if (wifi_access_impl(W_CFG, 4, &raw, 1, 0, allow_fault) != 0) {
		return EIO;
	}
	raw = 0;
	if (wifi_access_impl(W_CFG, 4, &raw, 0, 0, allow_fault) != 0) {
		return EIO;
	}
	check = (uint32_t)raw;
	if ((check & 0x406u) != (value & 0x406u)) {
		return EIO;
	}
	wifi_phase = on ? 5 : 4;
	printf("[BALDUR-WIFI] endpoint command %#x (bus master %u)\n", check & 0xffffu, on ? 1u : 0u);
	return 0;
}

static int
wifi_cfg_offset(int off, int size, uint32_t *at)
{
	uint32_t o = (uint32_t)off;
	if (o & 0x80000000u) {
		if (!wifi_pcie_cap) return EINVAL;
		o = wifi_pcie_cap + (o & 0x7fffffffu);
	}
	if ((size != 1 && size != 2 && size != 4) ||
	    (o & (uint32_t)(size - 1)) ||
	    o > 0x1000u - (uint32_t)size) {
		return EINVAL;
	}
	*at = o;
	return 0;
}

int
baldur_wifi_hw_cfg_read(int off, int size, uint32_t *v)
{
	uint32_t o, w = ~0u;
	*v = ~0u;
	WIFI_TRY(wifi_cfg_offset(off, size, &o));
	WIFI_TRY(wifi_rd(W_CFG, o & ~3u, &w));
	*v = (size == 4) ? w :
	     (size == 2) ? ((w >> ((o & 2u) * 8u)) & 0xffffu) :
	                   ((w >> ((o & 3u) * 8u)) & 0xffu);
	return 0;
}

int
baldur_wifi_hw_cfg_write(int off, int size, uint32_t v)
{
	uint32_t o, w;
	WIFI_TRY(wifi_cfg_offset(off, size, &o));
	if (size == 4) return wifi_wr(W_CFG, o, v);
	unsigned shift = (o & (size == 2 ? 2u : 3u)) * 8u;
	uint32_t mask = (size == 2 ? 0xffffu : 0xffu) << shift;
	WIFI_TRY(wifi_rd(W_CFG, o & ~3u, &w));
	return wifi_wr(W_CFG, o & ~3u, (w & ~mask) | ((v << shift) & mask));
}

int
baldur_wifi_hw_health(void)
{
	uint32_t ltssm = 0, elbi = 0, link = 0, id = 0, cmd = 0, bar0 = 0, bar1 = 0;
	if (wifi_fault) return EIO;
	WIFI_TRY(wifi_dma_health());
	WIFI_TRY(wifi_link_ok(&ltssm, &elbi, &link, 500));
	WIFI_TRY(wifi_rd(W_CFG, 0, &id));
	WIFI_TRY(wifi_rd(W_CFG, 4, &cmd));
	WIFI_TRY(wifi_rd(W_CFG, 0x10, &bar0));
	WIFI_TRY(wifi_rd(W_CFG, 0x14, &bar1));
	if (id != 0x110e17cbu || cmd == ~0u) {
		printf("[BALDUR-WIFI] endpoint gone in health check: id=%#x cmd=%#x\n", id, cmd);
		wifi_fault = 1;
		return EIO;
	}
	const bool cfg_lost = ((bar0 & ~15u) != 0x40400000u || bar1 != 0u || (cmd & 6u) != (wifi_phase >= 5 ? 6u : 2u));
	if (cfg_lost) {
		if (wifi_phase >= 5u) {
			/* Never blindly re-enable BME after an unexpected endpoint reset with live MHI rings. */
			printf("[BALDUR-WIFI] unexpected endpoint reset while BME active (bar0=%#x/%#x cmd=%#x)\n",
			    bar0, bar1, cmd);
			wifi_fault = 1;
			return EIO;
		}
		WIFI_TRY(wifi_wr(W_CFG, 0x10, 0x40400000u | (bar0 & 15u)));
		WIFI_TRY(wifi_wr(W_CFG, 0x14, 0));
		WIFI_TRY(wifi_wr(W_CFG, 4, (cmd & 0xfff8u) | 2u));
		if (++wifi_restored <= 4 || !(wifi_restored & 63)) {
			printf("[BALDUR-WIFI] restored BAR0 %#x/%#x cmd %#x before BME (#%u)\n",
			    bar0, bar1, cmd, wifi_restored);
		}
	}
	return 0;
}

int
baldur_wifi_hw_fault(uint32_t out[10])
{
	if (!wifi_context_offset || !wifi_windows[W_SMMU].va) return 0;
	volatile uint32_t *g = (volatile uint32_t *)wifi_windows[W_SMMU].va;
	volatile uint32_t *cb = (volatile uint32_t *)(wifi_windows[W_SMMU].va + wifi_context_offset);
	out[0] = g[0x48 / 4];
	out[1] = g[0x50 / 4];
	out[2] = cb[0x58 / 4];
	out[3] = cb[0x60 / 4];
	out[4] = cb[0x64 / 4];
	out[5] = cb[0x68 / 4];
	out[6] = cb[0];
	out[7] = cb[0x30 / 4];
	out[8] = cb[0x20 / 4];
	out[9] = g[(wifi_gr1 + 4 * wifi_bank) / 4];
	return 1;
}

unsigned baldur_wifi_hw_phase(void) { return wifi_phase; }
const char *baldur_wifi_hw_step(void) { return wifi_step; }
