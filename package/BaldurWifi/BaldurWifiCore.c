// SPDX-License-Identifier: GPL-2.0-only
/*
 * BALDUR (Lenovo Legion Tab Y700 Gen 5 / TB323FU, SM8850P / Kaanapali)
 * Qualcomm WCN7860 "Peach" (PCIe0 17cb:110e) Wi-Fi hardware & protocol driver.
 *
 * Ported from UniXNU-pudding pudding_wifi.c (SM8850 WCN7860 Peach v2 stack)
 * for macOS 27.3 (xnu-12377):
 *   - PCIe0 RC @ 0x01c00000, PHY @ 0x01c06000, CESTA v3 @ 0x01d01000/0x01d05e00,
 *     SM @ 0x01d07000, DBI @ 0x400000000, ATU @ 0x410000000, CFG @ 0x400100000
 *   - Apps RSC DRV2 @ 0x18920000, cmd-db @ 0x81c60000 (verified TB323FU memory map)
 *   - Apps SMMU @ 0x15000000 (2 MiB, 81 context banks), SID 0x1401 isolated Stage-1
 *   - TB323FU TLMM GPIOs: WLAN_EN=16, SW_CTRL=18/19, PERST=102, CLKREQ=103,
 *     WAKE=104, HOST_SOL=204, DEV_SOL=205
 *   - TB323FU PMIC rails: L3G_E0, L3K_E1, L2G_E0, S2J_E1, S8F_E0, S7F_E0, S1J_E1,
 *     C1A_E0 (RPMH_RF_CLK1) + PCIe0 PHY L1D_E0 / L3D_E0 / L3I_E0
 *   - Firmware read directly from device UFS modem_a/modem_b FAT32 (image/peach/*)
 *   - Native macOS 27.3 en0 Wi-Fi / Apple80211 interface via BaldurWifiNet.cpp
 *
 * Boot-arg:
 *   baldur-wifi=0  (default) disabled
 *   baldur-wifi=1  full bring-up + native macOS 27.3 en0 Wi-Fi interface
 *   baldur-wifi=2  Phase 1-4 PCIe0 + WCN7860 17cb:110e + SMMU SID 0x1401 probe only
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/random.h>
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
#include <stdarg.h>
#include <stdbool.h>
#include <string.h>

#include "BaldurWifi.h"
#include "ArmSmmu4KStreams.h"
#include "vendor/PeachMhiFirmware.h"
#include "vendor/PeachMhiHost.h"
#include "vendor/PeachWlfw.h"
#include "vendor/PeachCe.h"
#include "vendor/PeachHtc.h"
#include "vendor/PeachHtt.h"
#include "vendor/PeachWmi.h"
#include "vendor/PeachSrng.h"
#include "vendor/PeachRx.h"
#include "vendor/PeachTx.h"
#include "vendor/PeachStation.h"
#include "vendor/PeachRsn.h"
#include "vendor/PeachNet.h"
#include "vendor/NezhaPcieData.h"

extern kern_return_t thread_terminate(thread_t);

static uint32_t g_wifi_started;
static int g_wifi_boot_mode;
static int g_wifi_last_err;
static LCK_GRP_DECLARE(g_wifi_plat_grp, "baldur-wifi-plat");
static LCK_MTX_DECLARE(g_wifi_smmu_mtx, &g_wifi_plat_grp);
static LCK_MTX_DECLARE(g_wifi_rpmh_mtx, &g_wifi_plat_grp);

/* Direct MMIO helper with full ordering barrier. */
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
	/* Deterministic locally-administered unicast MAC from /chosen/unique-chip-id (matches BaldurEthernet). */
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
	{0x15000000, 0x200000, 0}, /* TB323FU apps_smmu_size = 2 MiB (81 CBs) */
	{0x0f110000, 0x1000, 0},   /* TLMM GPIO 16 (WLAN_EN) */
	{0x0f112000, 0x2000, 0},   /* TLMM GPIO 18..19 (SW_CTRL) */
	{0x0f166000, 0x3000, 0},   /* TLMM GPIO 102..104 (PERST/CLKREQ/WAKE) */
	{0x0f1cc000, 0x2000, 0},   /* TLMM GPIO 204..205 (HOST_SOL/DEV_SOL) */
};

static int wifi_fault, wifi_wait;
static unsigned wifi_phase, wifi_bank, wifi_slot, wifi_msi_cap;
static const char *wifi_step = "init";
static uint64_t wifi_arena_pa, wifi_tables_pa;
static uintptr_t wifi_arena, wifi_tables;
static ArmSmmu4KIo wifi_smmu_io;
static ArmSmmu4KConfig wifi_table_config;
static ArmSmmu4KResult wifi_table_result;
static ArmSmmu4KContextConfig wifi_context;
static ArmSmmu4KStreamState wifi_stream;
static ArmSmmu4KStreamResult wifi_stream_result;
static PeachMhiFirmware wifi_firmware;
static PeachMhiDma wifi_rddm;
static uint32_t wifi_rddm_session;
static PeachMhiHost wifi_host;
static PeachWlfw wifi_wlfw;
static PeachCe wifi_ce;
static PeachHtc wifi_htc;
static PeachHtt wifi_htt;
static PeachWmi wifi_wmi;
static PeachSrng wifi_srng[PeachSrngKinds];
static PeachHttRing wifi_rxmac[2];
static unsigned wifi_rxmac_count;
static PeachRx wifi_rx;
static PeachTx wifi_tx;
static PeachStation wifi_station;
static PeachRsn wifi_rsn;
static PeachNetRequest wifi_request;
static unsigned wifi_net_attached, wifi_net_state = PeachNetStarting;
static uint32_t wifi_target_window = 0xffffffffu;
static uint64_t wifi_context_offset, wifi_dma_next, wifi_check_at;
static uint32_t wifi_context_control;
static unsigned wifi_table_next, wifi_allocations;

#define WIFI_RECOVERIES 3u
#define WIFI_DMA_ALLOCATIONS ((PEACH_WLFW_SEGMENTS + PEACH_WMI_MEMORY_REQUESTS + 12) * (WIFI_RECOVERIES + 1))
static uintptr_t wifi_owned_dma[WIFI_DMA_ALLOCATIONS];

#define WIFI_IOVA        0x20000000ull
#define WIFI_DMA_BYTES   0x920000u
#define WIFI_DMA_LIMIT   0x30000000ull
#define WIFI_IOVA_LIMIT  0xb0010000ull
#define WIFI_TABLE_BYTES 0x90000u
#define WIFI_MSI_OFFSET  0x808000u

static uint64_t wifi_arena_iova = WIFI_IOVA;
static unsigned wifi_recoveries;

#define WIFI_TRY(expr) do { int err_ = (expr); if (err_) return err_; } while (0)
static int wifi_dma_health(void);

static void
wifi_sleep(void *unused, unsigned us)
{
	(void)unused;
	uint64_t deadline;
	clock_interval_to_deadline(us, NSEC_PER_USEC, &deadline);
	(void)assert_wait_deadline(&wifi_wait, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static uint64_t
wifi_now(void *unused)
{
	(void)unused;
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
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
wifi_access(unsigned window, size_t off, uint64_t *value, unsigned write, unsigned wide)
{
	struct wifi_window *w = &wifi_windows[window];
	size_t bytes = wide ? 8 : 4;
	if (wifi_fault) return EIO;
	if (!w->va || (off & (bytes - 1)) || off > w->bytes - bytes) return EINVAL;
	if (wifi_mmio_access(w->va + off, value, write, wide)) {
		wifi_fault = 1;
		printf("[BALDUR-WIFI] MMIO fault in %s at %#llx (%s); stopping\n",
		    wifi_step, (unsigned long long)(w->pa + off), write ? "write" : "read");
		return EIO;
	}
	return 0;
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
	uint64_t end = wifi_now(NULL) + (uint64_t)ms * 1000ull;
	do {
		uint32_t value;
		if (w == W_BAR) WIFI_TRY(wifi_dma_health());
		WIFI_TRY(wifi_rd(w, o, &value));
		if (value != 0xffffffffu && (value & mask) == want) return 0;
		wifi_sleep(NULL, 1000);
	} while (wifi_now(NULL) < end);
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
	/* TB323FU WCN7860 shared PMIC rails (baldur-wifi.dtsi & baldur-regulators.dtsi). */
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
	/* TB323FU PCIe0 PHY PAM rails (xbl_cfg_3_1116c.dts pcie0 node); best-effort. */
	static const struct { const char *name; uint16_t mv; uint8_t mode; } phy_rails[] = {
		{"L1D_E0", 1200, 7}, {"L3D_E0", 880, 7}, {"L3I_E0", 880, 7},
	};
	wifi_step = "board power";
	WIFI_TRY(wifi_pin(W_PERST, 0, 0, 1, 0, 0));
	WIFI_TRY(wifi_pin(W_EN, 0, 0, 1, 0, 0));
	wifi_sleep(NULL, 5000);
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
	wifi_sleep(NULL, 1000);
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
			if ((value & 255) == 5) {
				if (wifi_msi_cap) return EINVAL;
				wifi_msi_cap = next;
				masked &= ~(1u << 16);
			}
			if ((value & 255) == 0x11) masked = (masked & ~(1u << 31)) | (1u << 30);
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
	uint32_t value;
	wifi_step = "PCIe core reset";
	WIFI_TRY(wifi_modify(W_GCC, 0x6b000, 0, 1));
	WIFI_TRY(wifi_modify(W_GCC, 0x6c01c, 0, 1));
	wifi_sleep(NULL, 1000);
	WIFI_TRY(wifi_modify(W_GCC, 0x6c01c, 1, 0));
	WIFI_TRY(wifi_modify(W_GCC, 0x6b000, 1, 0));
	wifi_sleep(NULL, 1000);
	wifi_step = "PCIe PARF";
	WIFI_TRY(wifi_wr(W_PARF, 0x1000, 4));
	WIFI_TRY(wifi_modify(W_PARF, 0x40, 1, 0));
	WIFI_TRY(wifi_wr(W_PARF, 0, 0x365e));
	WIFI_TRY(wifi_modify(W_PARF, 0x174, 0, 1u << 4));
	WIFI_TRY(wifi_wr(W_PARF, 0x22c, 0));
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
		if (wifi_phy_seq[i][2]) wifi_sleep(NULL, wifi_phy_seq[i][2]);
	}
	wifi_sleep(NULL, 1000);
	WIFI_TRY(wifi_poll(W_PHY, 0x414, 1u << 7, 0, 100));
	wifi_sleep(NULL, 10000);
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
	wifi_sleep(NULL, 1000);
	wifi_step = "PCIe link training";
	WIFI_TRY(wifi_modify(W_PARF, 0x1b0, 0, 1u << 8));
	WIFI_TRY(wifi_poll(W_DBI, 0xf28, 0x400, 0x400, 100));
	WIFI_TRY(wifi_poll(W_DBI, 0x80, 1u << 29, 1u << 29, 100));
	WIFI_TRY(wifi_rd(W_DBI, 0x80, &value));
	printf("[BALDUR-WIFI] PCIe Gen%u x%u\n", (value >> 16) & 15, (value >> 20) & 63);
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
	if (value != 0x110e17cb) return ENODEV;
	WIFI_TRY(wifi_mask_interrupts());
	WIFI_TRY(wifi_rd(W_CFG, 4, &value));
	WIFI_TRY(wifi_wr(W_CFG, 4, value & 0xfff8));
	uint32_t bar, size;
	WIFI_TRY(wifi_rd(W_CFG, 0x10, &bar));
	if ((bar & 7) != 4) return ENOTSUP;
	WIFI_TRY(wifi_wr(W_CFG, 0x10, 0xffffffffu));
	WIFI_TRY(wifi_rd(W_CFG, 0x10, &size));
	WIFI_TRY(wifi_wr(W_CFG, 0x10, bar));
	if ((size & ~15u) != 0xffe00000u) return ENOTSUP;
	WIFI_TRY(wifi_wr(W_CFG, 0x10, 0x40400000 | (bar & 15)));
	WIFI_TRY(wifi_wr(W_CFG, 0x14, 0));
	WIFI_TRY(wifi_rd(W_CFG, 0x18, &bar));
	if (bar & 1) return ENOTSUP;
	WIFI_TRY(wifi_wr(W_CFG, 0x18, 0x40300000 | (bar & 15)));
	if ((bar & 6) == 4) WIFI_TRY(wifi_wr(W_CFG, 0x1c, 0));
	WIFI_TRY(wifi_wr(W_DBI, 0x18, 0x00010100));
	WIFI_TRY(wifi_wr(W_DBI, 0x20, 0x43f04030));
	WIFI_TRY(wifi_wr(W_DBI, 0x24, 0x0000fff0));
	WIFI_TRY(wifi_rd(W_DBI, 4, &value));
	WIFI_TRY(wifi_wr(W_DBI, 4, (value & 0xffff) | 6));
	WIFI_TRY(wifi_rd(W_CFG, 4, &value));
	WIFI_TRY(wifi_wr(W_CFG, 4, (value & 0xfffb) | 2));
	wifi_phase = 3;
	return 0;
}

static int wifi_smmu_read32(void *c, size_t o, uint32_t *v) { (void)c; return wifi_rd(W_SMMU, o, v); }
static int wifi_smmu_write32(void *c, size_t o, uint32_t v) { (void)c; return wifi_wr(W_SMMU, o, v); }
static int wifi_smmu_read64(void *c, size_t o, uint64_t *v) { (void)c; return wifi_access(W_SMMU, o, v, 0, 1); }
static int wifi_smmu_write64(void *c, size_t o, uint64_t v) { (void)c; return wifi_access(W_SMMU, o, &v, 1, 1); }
static int wifi_smmu_barrier(void *c) { (void)c; __asm__ volatile("dsb sy" ::: "memory"); return wifi_fault ? EIO : 0; }

static int
wifi_dma_locked(void)
{
	uint32_t id0, id1, id2;
	WIFI_TRY(wifi_rd(W_SMMU, 0x20, &id0));
	WIFI_TRY(wifi_rd(W_SMMU, 0x24, &id1));
	WIFI_TRY(wifi_rd(W_SMMU, 0x28, &id2));
	unsigned slots = id0 & 255, banks = id1 & 255, s2banks = (id1 >> 16) & 255;
	uint64_t page = (id1 & (1u << 31)) ? 0x10000 : 0x1000;
	uint64_t cbbase = page << (((id1 >> 28) & 7) + 1);
	if (!(id0 & (1u << 27)) || !slots || !banks || banks > 128 || s2banks >= banks ||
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
	/* Scan downward from banks-2, skipping banks already in use or faulted. */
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

	wifi_arena = baldur_wifi_alloc_dma_contig(WIFI_DMA_BYTES, 1, &wifi_arena_pa);
	wifi_tables = baldur_wifi_alloc_dma_contig(WIFI_TABLE_BYTES, 0, &wifi_tables_pa);
	if (!wifi_arena || !wifi_tables) return ENOMEM;

	static const uint8_t widths[] = {32, 36, 40, 42, 44, 48};
	unsigned encoding = (id2 >> 4) & 15;
	if (encoding >= sizeof(widths) || ((wifi_arena_pa + WIFI_DMA_BYTES) >> widths[encoding]) ||
	    ((wifi_tables_pa + WIFI_TABLE_BYTES) >> widths[encoding])) return ENOTSUP;

	wifi_table_config = (ArmSmmu4KConfig){32, widths[encoding], wifi_tables_pa,
	    (WIFI_DMA_LIMIT - WIFI_IOVA) / 0x1000};
	ArmSmmu4KRange range = {WIFI_IOVA, wifi_arena_pa, WIFI_DMA_BYTES,
	    ArmSmmu4KRead | ArmSmmu4KWrite, 0, 2};
	if (ArmSmmu4KBuild(&wifi_table_config, &range, 1, (uint64_t *)wifi_tables,
	    WIFI_TABLE_BYTES / 0x1000, &wifi_table_result) != ArmSmmu4KSuccess) return ENOTSUP;
	clean_dcache64((addr64_t)wifi_tables_pa, WIFI_TABLE_BYTES, TRUE);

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

	wifi_context_offset = cbbase + wifi_bank * page;
	WIFI_TRY(wifi_rd(W_SMMU, wifi_context_offset, &wifi_context_control));
	wifi_context_control &= ~(1u << 6);
	WIFI_TRY(wifi_wr(W_SMMU, wifi_context_offset, wifi_context_control));
	uint32_t control;
	WIFI_TRY(wifi_rd(W_SMMU, wifi_context_offset, &control));
	if (control != wifi_context_control) return EIO;

	wifi_table_next = (unsigned)wifi_table_result.table_pages;
	wifi_dma_next = WIFI_IOVA + WIFI_DMA_BYTES;
	printf("[BALDUR-WIFI] SID 0x1401 -> bank %u slot %u ASID %u, IOVA %#llx/%#x\n",
	    wifi_bank, wifi_slot, asid, (unsigned long long)WIFI_IOVA, WIFI_DMA_BYTES);
	wifi_phase = 4;
	return 0;
}

static int
wifi_dma_health(void)
{
	if (!wifi_context_offset) return 0;
	uint64_t now = wifi_now(NULL);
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
wifi_allocate_dma(void *unused, size_t bytes, PeachMhiDma *out)
{
	(void)unused;
	size_t rounded = (bytes + 4095u) & ~(size_t)4095u;
	if (!out || !bytes || rounded < bytes || wifi_allocations >= WIFI_DMA_ALLOCATIONS ||
	    wifi_dma_next >= WIFI_DMA_LIMIT || rounded > WIFI_DMA_LIMIT - wifi_dma_next) return ENOMEM;

	uint64_t alignment = 4096ull;
	while (alignment < rounded) alignment <<= 1;
	uint64_t iova = (wifi_dma_next + alignment - 1ull) & ~(alignment - 1ull);
	if (iova >= WIFI_DMA_LIMIT || rounded > WIFI_DMA_LIMIT - iova) return ENOMEM;

	unsigned npages = (unsigned)(rounded / 4096u);
	uint64_t *pa_list = (uint64_t *)kalloc_data(npages * sizeof(uint64_t), Z_WAITOK | Z_ZERO);
	if (!pa_list) return ENOMEM;

	unsigned got_pages = 0;
	uintptr_t va = baldur_wifi_alloc_dma_pages(rounded, 1, pa_list, npages, &got_pages);
	if (!va || got_pages != npages) {
		kfree_data(pa_list, npages * sizeof(uint64_t));
		return ENOMEM;
	}

	lck_mtx_lock(&g_wifi_smmu_mtx);
	wifi_owned_dma[wifi_allocations++] = va;
	int err = wifi_dma_health();
	for (unsigned p = 0; !err && p < npages; p++) {
		uint64_t address = iova + (uint64_t)p * 4096ull;
		uint64_t pa = pa_list[p];
		if (!pa || (pa & 0xfffu) || (pa >> wifi_table_config.output_bits)) {
			err = EIO;
			break;
		}
		uint64_t *table = (uint64_t *)wifi_tables;
		for (unsigned level = wifi_table_result.start_level; level < 3; level++) {
			unsigned shift = 39 - 9 * level;
			unsigned width = level == wifi_table_result.start_level ? 32 - shift : 9;
			uint64_t *entry = &table[(address >> shift) & ((1u << width) - 1)];
			if (!*entry) {
				if (wifi_table_next >= WIFI_TABLE_BYTES / 0x1000) {
					err = ENOMEM;
					break;
				}
				*entry = (wifi_tables_pa + 0x1000ull * wifi_table_next++) | 3ull;
			}
			uint64_t page = *entry & 0xfffffffff000ull;
			if ((*entry & 3ull) != 3ull || page < wifi_tables_pa ||
			    page - wifi_tables_pa >= WIFI_TABLE_BYTES) {
				err = EIO;
				break;
			}
			table = (uint64_t *)(wifi_tables + (uintptr_t)(page - wifi_tables_pa));
		}
		if (err) break;
		uint64_t *leaf = &table[(address >> 12) & 511];
		if (*leaf) {
			err = EBUSY;
			break;
		}
		*leaf = pa | (3ull << 53) | (1ull << 11) | (1ull << 10) | (2ull << 8) | (1ull << 6) | 3ull;
	}
	clean_dcache64((addr64_t)wifi_tables_pa, WIFI_TABLE_BYTES, TRUE);
	__asm__ volatile("dsb sy" ::: "memory");
	if (!err) {
		*out = (PeachMhiDma){(void *)va, iova, bytes};
		wifi_dma_next = iova + rounded;
	}
	lck_mtx_unlock(&g_wifi_smmu_mtx);
	kfree_data(pa_list, npages * sizeof(uint64_t));
	return err;
}

static int
wifi_dma(void)
{
	wifi_step = "isolated WLAN DMA";
	lck_mtx_lock(&g_wifi_smmu_mtx);
	int err = wifi_dma_locked();
	lck_mtx_unlock(&g_wifi_smmu_mtx);
	return err;
}

static PeachMhiDma wifi_dma_part(size_t offset, size_t bytes)
{
	return (PeachMhiDma){(void *)(wifi_arena + offset), wifi_arena_iova + offset, bytes};
}

static int wifi_firmware_read(void *c, uint64_t o, void *p, size_t n)
{ (void)c; return baldur_wifi_fw_pread("peach/amss20.bin", o, p, n, NULL); }

static int wifi_bar_read(void *c, uint32_t o, uint32_t *v)
{ (void)c; WIFI_TRY(wifi_dma_health()); return wifi_rd(W_BAR, o, v); }

static int wifi_bar_write(void *c, uint32_t o, uint32_t v)
{ (void)c; WIFI_TRY(wifi_dma_health()); return wifi_wr(W_BAR, o, v); }

static void wifi_dma_sync(void *c, const PeachMhiDma *dma, size_t bytes)
{ (void)c; (void)dma; (void)bytes; __asm__ volatile("dsb sy" ::: "memory"); }

static PeachMhiIo wifi_mhi_io = {
	NULL, wifi_bar_read, wifi_bar_write, wifi_dma_sync,
	wifi_now, wifi_sleep, 0x200000, WIFI_IOVA, WIFI_DMA_LIMIT - WIFI_IOVA
};

static void wifi_barrier(void *c) { (void)c; __asm__ volatile("dsb sy" ::: "memory"); }

static int
wifi_enable_poll_msi(void)
{
	uint32_t cap, data, check;
	if (!wifi_msi_cap || !wifi_arena) return ENOTSUP;
	WIFI_TRY(wifi_rd(W_CFG, wifi_msi_cap, &cap));
	if ((cap & 255) != 5 || (cap & (1u << 16)) || ((cap >> 17) & 7) != 5) return ENOTSUP;
	unsigned wide = !!(cap & (1u << 23)), mask = !!(cap & (1u << 24));
	unsigned data_off = wifi_msi_cap + (wide ? 12 : 8);
	unsigned mask_off = wifi_msi_cap + (wide ? 16 : 12);
	uint32_t address = (uint32_t)(wifi_arena_iova + WIFI_MSI_OFFSET);
	*(volatile uint32_t *)(wifi_arena + WIFI_MSI_OFFSET) = 0;
	wifi_barrier(NULL);
	if (mask) WIFI_TRY(wifi_wr(W_CFG, mask_off, 0xffffffffu));
	WIFI_TRY(wifi_wr(W_CFG, wifi_msi_cap + 4, address));
	if (wide) WIFI_TRY(wifi_wr(W_CFG, wifi_msi_cap + 8, 0));
	WIFI_TRY(wifi_rd(W_CFG, data_off, &data));
	WIFI_TRY(wifi_wr(W_CFG, data_off, data & 0xffff0000u));
	cap = (cap & ~((7u << 20) | (1u << 26))) | (5u << 20) | (1u << 16);
	WIFI_TRY(wifi_wr(W_CFG, wifi_msi_cap, cap));
	WIFI_TRY(wifi_rd(W_CFG, wifi_msi_cap, &check));
	if (check != cap) return EIO;
	WIFI_TRY(wifi_rd(W_CFG, wifi_msi_cap + 4, &check));
	if (check != address) return EIO;
	if (mask) {
		WIFI_TRY(wifi_wr(W_CFG, mask_off, 0));
		WIFI_TRY(wifi_rd(W_CFG, mask_off, &check));
		if (check) return EIO;
	}
	printf("[BALDUR-WIFI] MSI 32 vectors -> owned IOVA %#x (polled)\n", address);
	return 0;
}

static int wifi_wlfw_file(void *c, const char *name, uint64_t o, void *p, size_t n, uint64_t *size)
{ (void)c; return baldur_wifi_fw_pread(name, o, p, n, size); }

static void wifi_wlfw_log(void *c, const char *s, uint32_t a, uint32_t b)
{ (void)c; printf("[BALDUR-WIFI] %s %#x %#x\n", s, a, b); }

static const PeachWlfwOps wifi_wlfw_ops = {
	NULL, wifi_allocate_dma, wifi_wlfw_file, wifi_wlfw_log,
	WIFI_IOVA, WIFI_IOVA_LIMIT - WIFI_IOVA
};

static int
wifi_target_offset(uint32_t target, uint32_t *bar)
{
	if ((target & 3) || target >= 0x2000000) return EINVAL;
	WIFI_TRY(wifi_dma_health());
	if (target < 0x80000) { *bar = target; return 0; }
	uint32_t window = 0x40000000u | ((target >> 19) & 0x3f);
	if (window != wifi_target_window) {
		uint32_t check;
		WIFI_TRY(wifi_wr(W_BAR, 0x3278, window));
		WIFI_TRY(wifi_rd(W_BAR, 0x3278, &check));
		if (check != window) {
			printf("[BALDUR-WIFI] target window wanted %#x read %#x\n", window, check);
			return EIO;
		}
		wifi_target_window = window;
	}
	*bar = 0x80000 + (target & 0x7ffff);
	return 0;
}

static int wifi_target_read(void *c, uint32_t target, uint32_t *value)
{
	(void)c;
	uint32_t bar;
	WIFI_TRY(wifi_target_offset(target, &bar));
	return wifi_rd(W_BAR, bar, value);
}

static int wifi_target_write(void *c, uint32_t target, uint32_t value)
{
	(void)c;
	uint32_t bar;
	WIFI_TRY(wifi_target_offset(target, &bar));
	WIFI_TRY(wifi_wr(W_BAR, bar, value));
	wifi_barrier(NULL);
	return 0;
}

static int
wifi_packet_receive(void *c, const void *packet, size_t bytes, const PeachRxInfo *info)
{
	(void)c;
	if (wifi_station.security == PeachStationWpa2Psk) {
		if (peach_rsn_receive(&wifi_rsn, packet, bytes, info)) peach_net_receive(packet, bytes);
	} else if (wifi_station.phase == PeachStationOpenAssociated && wifi_tx.authorized &&
	           !info->encrypted && !memcmp(info->transmitter, wifi_station.bssid, 6)) {
		const PeachHttPeer *p = peach_htt_peer(&wifi_htt, 0, wifi_station.bssid);
		if (p && p->generation == wifi_station.peer_generation && p->peer == info->peer)
			peach_net_receive(packet, bytes);
	}
	return 0;
}

static int
wifi_protocol_progress(void *c)
{
	(void)c;
	int err = peach_wlfw_poll(&wifi_wlfw);
	if (!err) err = peach_wmi_poll_management(&wifi_wmi);
	if (!err) err = peach_rx_poll(&wifi_rx, wifi_packet_receive, NULL);
	if (!err) err = peach_tx_poll(&wifi_tx);
	if (!err) (void)peach_station_poll(&wifi_station);
	if (!err && !wifi_station.error && wifi_tx.authorized)
		err = peach_net_transmit(&wifi_tx);
	return err;
}

static int
wifi_service_receive(void *c, unsigned service, const void *p, size_t n)
{
	(void)c;
	if (service == 0x100) {
		peach_wmi_receive(&wifi_wmi, p, n);
		return wifi_wmi.error;
	} else if (service == 0x300) {
		peach_htt_receive(&wifi_htt, p, n);
		return wifi_htt.error;
	}
	return PeachCeProtocol;
}

static const PeachCeOps wifi_ce_ops = {
	NULL, wifi_target_read, wifi_target_write, wifi_barrier, peach_htc_receive, &wifi_htc
};
static const PeachHtcOps wifi_htc_ops = {
	NULL, wifi_protocol_progress, wifi_now, wifi_sleep, wifi_wlfw_log, wifi_service_receive
};
static const PeachWmiOps wifi_wmi_ops = {
	NULL, wifi_allocate_dma, wifi_barrier, wifi_wlfw_log, WIFI_IOVA, WIFI_DMA_LIMIT - WIFI_IOVA
};
static int wifi_srng_health(void *c) { (void)c; return wifi_dma_health(); }
static const PeachSrngOps wifi_srng_ops = {
	NULL, wifi_target_read, wifi_target_write, wifi_srng_health, wifi_barrier
};

static int
wifi_prepare_srng(void)
{
	const unsigned entries[PeachSrngKinds] = {512, 128, 128, 512, 512, 128, 1024, 512, 128};
	size_t total = 0;
	for (unsigned i = 0; i < PeachSrngKinds; i++) total += peach_srng_bytes(i, entries[i]);
	PeachMhiDma memory;
	WIFI_TRY(wifi_allocate_dma(NULL, total, &memory));
	size_t offset = 0;
	for (unsigned i = 0; i < PeachSrngKinds; i++) {
		size_t bytes = peach_srng_bytes(i, entries[i]);
		PeachMhiDma part = {(unsigned char *)memory.bytes + offset, memory.iova + offset, bytes};
		WIFI_TRY(peach_srng_prepare(&wifi_srng[i], i, entries[i], part, &wifi_srng_ops));
		offset += bytes;
	}
	PeachMhiDma rx_memory;
	WIFI_TRY(wifi_allocate_dma(NULL, PEACH_RX_DMA_BYTES, &rx_memory));
	int rx_err = peach_rx_prepare(&wifi_rx, wifi_srng, rx_memory);
	if (rx_err) {
		printf("[BALDUR-WIFI] REO prepare failed %d at %#x value %#x\n", rx_err,
		    wifi_rx.last_register, wifi_rx.last_value);
		return EIO;
	}
	PeachMhiDma tx_memory;
	WIFI_TRY(wifi_allocate_dma(NULL, PEACH_TX_DMA_BYTES, &tx_memory));
	WIFI_TRY(peach_tx_prepare(&wifi_tx, wifi_srng, &wifi_htt, tx_memory,
	    wifi_wmi.radio.lmac, wifi_wmi.radio.pdev));
	for (unsigned i = 0; i < PeachSrngKinds; i++) {
		if (wifi_srng[i].lmac) continue;
		WIFI_TRY(peach_srng_start_host(&wifi_srng[i]));
	}
	WIFI_TRY(peach_srng_seed_idle(&wifi_srng[PeachSrngIdleLink], wifi_rx.links, PEACH_RX_LINKS));
	printf("[BALDUR-WIFI] host REO/TCL/WBM rings and idle pool ready\n");
	return 0;
}

static int
wifi_alloc_rxmac(unsigned count, unsigned base_pdev)
{
	enum { entries = 4096, bytes = entries * 8 + 128, stride = 0x9000 };
	if (count == 0u || count > 2u) return EINVAL;
	wifi_rxmac_count = count;
	PeachMhiDma memory;
	WIFI_TRY(wifi_allocate_dma(NULL, (size_t)stride * wifi_rxmac_count, &memory));
	memset(memory.bytes, 0, (size_t)stride * wifi_rxmac_count);
	for (unsigned i = 0; i < wifi_rxmac_count; i++) {
		unsigned char *p = (unsigned char *)memory.bytes + (size_t)i * stride;
		uint64_t base = memory.iova + (size_t)i * stride;
		wifi_rxmac[i] = (PeachHttRing){
			{p, base, entries * 8}, {p + entries * 8, base + entries * 8, 4},
			{p + entries * 8 + 64, base + entries * 8 + 64, 4},
			base_pdev + i, 0, PeachHttSwToHw, entries, 2
		};
	}
	return 0;
}

static int
wifi_submit_rxmac(void)
{
	for (unsigned i = 0; i < wifi_rxmac_count; i++) {
		WIFI_TRY(peach_htt_setup_ring(&wifi_htt, &wifi_rxmac[i]));
	}
	return 0;
}

static int
wifi_srng_trace_probe(unsigned stage, const char *label)
{
	const PeachCeRing *ce4 = &wifi_ce.channel[4].ring;
	for (unsigned i = 0; i < 20u; i++) {
		int perr = peach_htc_poll(&wifi_htc);
		if (perr) {
			printf("[BALDUR-WIFI] SRNG-TRACE stage=%u (%s) htc_poll err=%d\n",
			    stage, label, perr);
			return perr;
		}
		if (i >= 4u && ce4->wp == ce4->rp) break;
		wifi_sleep(NULL, 1000);
	}
	unsigned ce4_pending = (ce4->wp != ce4->rp) ? 1u : 0u;
	if (ce4_pending) {
		printf("[BALDUR-WIFI] SRNG-TRACE stage=%u (%s) CE4 drain timeout wp=%u rp=%u\n",
		    stage, label, ce4->wp, ce4->rp);
	}
	uint32_t mhi_st = 0, bhi_ee = 0, fsr = 0;
	uint64_t far = 0;
	(void)wifi_rd(W_BAR, 0x48, &mhi_st);
	(void)wifi_rd(W_BAR, wifi_firmware.bhi + 0x28, &bhi_ee);
	if (wifi_context_offset) {
		(void)wifi_rd(W_SMMU, wifi_context_offset + 0x58, &fsr);
		if (fsr & 0xc00001feu) {
			(void)wifi_access(W_SMMU, wifi_context_offset + 0x60, &far, 0, 1);
		}
	}
	uint32_t rxb_hp = wifi_srng[PeachSrngRxBuffer].head.bytes ?
	    *(volatile uint32_t *)wifi_srng[PeachSrngRxBuffer].head.bytes : 0xffffffffu;
	uint32_t rxb_tp = wifi_srng[PeachSrngRxBuffer].tail.bytes ?
	    *(volatile uint32_t *)wifi_srng[PeachSrngRxBuffer].tail.bytes : 0xffffffffu;
	printf("[BALDUR-WIFI] SRNG-TRACE stage=%u (%s) dma_next=%#llx ce4_pend=%u rxbuf=%u/%u mhi=%u/%u/%#x smmu_fsr=%#x\n",
	    stage, label, (unsigned long long)wifi_dma_next, ce4_pending,
	    rxb_hp, rxb_tp, wifi_host.state, wifi_host.environment, mhi_st, fsr);
	if (far) {
		printf("[BALDUR-WIFI] SRNG-TRACE stage=%u bhi_ee=%#x far=%#llx\n",
		    stage, bhi_ee, (unsigned long long)far);
	}
	uint32_t added = 0u;
	int err = peach_wmi_probe_credits(&wifi_wmi, 0x1500u + stage, &added);
	if (err || added == 0u) {
		uint32_t rxb_hp2 = wifi_srng[PeachSrngRxBuffer].head.bytes ?
		    *(volatile uint32_t *)wifi_srng[PeachSrngRxBuffer].head.bytes : 0xffffffffu;
		uint32_t rxb_tp2 = wifi_srng[PeachSrngRxBuffer].tail.bytes ?
		    *(volatile uint32_t *)wifi_srng[PeachSrngRxBuffer].tail.bytes : 0xffffffffu;
		printf("[BALDUR-WIFI] SRNG-TRACE FIRST FAIL = STAGE %u (%s) err=%d added=%u rxbuf_post=%u/%u\n",
		    stage, label, err, added, rxb_hp2, rxb_tp2);
		for (unsigned i = 0; i < wifi_rxmac_count; i++) {
			uint32_t mhp = wifi_rxmac[i].head.bytes ? *(volatile uint32_t *)wifi_rxmac[i].head.bytes : 0xffffffffu;
			uint32_t mtp = wifi_rxmac[i].tail.bytes ? *(volatile uint32_t *)wifi_rxmac[i].tail.bytes : 0xffffffffu;
			printf("[BALDUR-WIFI] SRNG-TRACE rxmac[%u] pdev=%u hp/tp=%u/%u\n",
			    i, wifi_rxmac[i].pdev, mhp, mtp);
		}
		return err ? err : ECANCELED;
	}
	return 0;
}

static int
wifi_setup_srng(uint32_t trace, uint32_t skip, uint32_t rxmac_mode)
{
	/*
	 * rxmac_mode:
	 *   0: legacy M6.6 order (single rxmac pdev=1, replenish after rxmac)
	 *   1 (default): no_watermark + replenish RxBuffer BEFORE dual rxmac (pdev=1,2)
	 *   2: no_watermark + replenish RxBuffer BEFORE single rxmac (pdev=1)
	 *   3: no_watermark + 13-word SRING_SETUP + prefill RxBuffer BEFORE ring5 + dual rxmac (pdev=1,2)
	 *   4: no_watermark + replenish RxBuffer BEFORE single rxmac (pdev=0)
	 */
	const bool early_replenish = (rxmac_mode >= 1u);
	const bool prefill_before_r5 = (rxmac_mode == 3u);
	const unsigned rxmac_cnt = (rxmac_mode == 1u || rxmac_mode == 3u || rxmac_mode == 5u) ? 2u : 1u;
	const unsigned rxmac_base_pdev = (rxmac_mode == 4u) ? 0u : 1u;

	if (trace) {
		WIFI_TRY(wifi_srng_trace_probe(0u, "pre-srng"));
	}
	if (!(skip & 0x01u)) {
		int tx_err = peach_tx_start(&wifi_tx);
		if (tx_err) {
			printf("[BALDUR-WIFI] TX prepare failed %d\n", tx_err);
			return EIO;
		}
		if (trace) WIFI_TRY(wifi_srng_trace_probe(1u, "peach_tx_start"));
	} else {
		printf("[BALDUR-WIFI] srng-skip bit0: skipping peach_tx_start\n");
	}
	if (prefill_before_r5 && !(skip & 0x02u) && !(skip & 0x20u)) {
		int err = peach_rx_prefill(&wifi_rx);
		if (err) {
			printf("[BALDUR-WIFI] RX prefill before ring5 failed %d\n", err);
			return EIO;
		}
		printf("[BALDUR-WIFI] RxBuffer prefilled (256 bufs) before ring5 setup\n");
	}
	if (!(skip & 0x02u)) {
		int err = peach_srng_start_lmac(&wifi_srng[PeachSrngRxBuffer], &wifi_htt,
		    0, 5, PeachHttSwToSw);
		if (err) {
			printf("[BALDUR-WIFI] HTT SRING_SETUP failed %d, pdev %u ring %u status %#x\n",
			    err, wifi_htt.setup_pdev, wifi_htt.setup_id, wifi_htt.setup_status);
			return EIO;
		}
		if (trace) WIFI_TRY(wifi_srng_trace_probe(2u, "rxbuf_ring5"));
	} else {
		printf("[BALDUR-WIFI] srng-skip bit1: skipping RxBuffer ring5\n");
	}
	if (early_replenish && !prefill_before_r5 && !(skip & 0x20u) &&
	    wifi_srng[PeachSrngRxBuffer].started) {
		int err = peach_rx_replenish_only(&wifi_rx);
		if (err) {
			printf("[BALDUR-WIFI] early RX replenish failed %d\n", err);
			return EIO;
		}
		printf("[BALDUR-WIFI] early RxBuffer replenish posted (%u in_flight)\n",
		    wifi_rx.in_flight);
		if (trace) WIFI_TRY(wifi_srng_trace_probe(21u, "early_replenish"));
	}
	if (!(skip & 0x04u)) {
		WIFI_TRY(wifi_alloc_rxmac(rxmac_cnt, rxmac_base_pdev));
		if (trace) WIFI_TRY(wifi_srng_trace_probe(3u, "rxmac_alloc"));
		if (trace) {
			for (unsigned i = 0; i < wifi_rxmac_count; i++) {
				int err = peach_htt_setup_ring(&wifi_htt, &wifi_rxmac[i]);
				if (err) {
					printf("[BALDUR-WIFI] HTT SRING_SETUP failed %d, pdev %u ring %u status %#x\n",
					    err, wifi_htt.setup_pdev, wifi_htt.setup_id, wifi_htt.setup_status);
					return EIO;
				}
				WIFI_TRY(wifi_srng_trace_probe(40u + i, i == 0u ? "rxmac0" : "rxmac1"));
			}
		} else {
			int err = wifi_submit_rxmac();
			if (err) {
				printf("[BALDUR-WIFI] HTT SRING_SETUP failed %d, pdev %u ring %u status %#x\n",
				    err, wifi_htt.setup_pdev, wifi_htt.setup_id, wifi_htt.setup_status);
				return EIO;
			}
		}
	} else {
		printf("[BALDUR-WIFI] srng-skip bit2: skipping rxmac ring0\n");
	}
	if (!(skip & 0x08u)) {
		int err = peach_srng_start_lmac(&wifi_srng[PeachSrngRxException], &wifi_htt,
		    wifi_wmi.radio.pdev, 7, PeachHttHwToSw);
		if (err) {
			printf("[BALDUR-WIFI] HTT SRING_SETUP failed %d, pdev %u ring %u status %#x\n",
			    err, wifi_htt.setup_pdev, wifi_htt.setup_id, wifi_htt.setup_status);
			return EIO;
		}
		if (trace) WIFI_TRY(wifi_srng_trace_probe(5u, "rxexc_ring7"));
	} else {
		printf("[BALDUR-WIFI] srng-skip bit3: skipping RxException ring7\n");
	}
	if (!(skip & 0x10u)) {
		if ((wifi_htt.configured[0] & (1u << 5)) &&
		    (wifi_htt.configured[wifi_wmi.radio.pdev] & (1u << 7))) {
			int err = peach_rx_config_only(&wifi_rx, &wifi_htt, wifi_wmi.radio.pdev);
			if (err) {
				printf("[BALDUR-WIFI] RX config_rx pdev=%u failed %d\n",
				    wifi_wmi.radio.pdev, err);
				return EIO;
			}
			if (rxmac_cnt == 2u && !(skip & 0x04u)) {
				unsigned other_pdev = (wifi_wmi.radio.pdev == 1u) ? 2u : 1u;
				if ((wifi_htt.configured[other_pdev] & (1u << 0)) &&
				    !(wifi_htt.rx_config_mask & (1u << other_pdev))) {
					err = peach_rx_config_only(&wifi_rx, &wifi_htt, other_pdev);
					if (err) {
						printf("[BALDUR-WIFI] RX config_rx pdev=%u failed %d\n",
						    other_pdev, err);
						return EIO;
					}
				}
			}
			if (trace) WIFI_TRY(wifi_srng_trace_probe(6u, "htt_config_rx"));
		} else {
			printf("[BALDUR-WIFI] skipping htt_config_rx (rings 5/7 not both configured)\n");
		}
	} else {
		printf("[BALDUR-WIFI] srng-skip bit4: skipping htt_config_rx\n");
	}
	if (!(skip & 0x20u)) {
		if (wifi_srng[PeachSrngRxBuffer].started) {
			int err = early_replenish ?
			    peach_rx_mark_started(&wifi_rx, wifi_wmi.peer_metadata_version) :
			    peach_rx_replenish_start(&wifi_rx, wifi_wmi.peer_metadata_version);
			if (err) {
				printf("[BALDUR-WIFI] RX start failed %d\n", err);
				return EIO;
			}
			if (trace) WIFI_TRY(wifi_srng_trace_probe(7u, "rx_started"));
		} else {
			printf("[BALDUR-WIFI] skipping rx_replenish (RxBuffer ring5 not started)\n");
		}
	} else {
		printf("[BALDUR-WIFI] srng-skip bit5: skipping rx_replenish\n");
	}
	return 0;
}

static int
wifi_stage_firmware(void)
{
	uint64_t bytes = 0;
	wifi_step = "stage Peach firmware";
	WIFI_TRY(baldur_wifi_fw_pread("peach/amss20.bin", 0, NULL, 0, &bytes));
	if (bytes <= PEACH_MHI_SEGMENT_BYTES) return EINVAL;
	uint64_t amss = bytes - PEACH_MHI_SEGMENT_BYTES;
	unsigned count = (unsigned)((amss + PEACH_MHI_SEGMENT_BYTES - 1) / PEACH_MHI_SEGMENT_BYTES);
	if (count > PEACH_MHI_MAX_SEGMENTS || (count + 1ull) * PEACH_MHI_SEGMENT_BYTES > 0x800000) return EFBIG;
	wifi_firmware.sbl = wifi_dma_part(0, PEACH_MHI_SEGMENT_BYTES);
	for (unsigned i = 0; i < count; i++)
		wifi_firmware.amss[i] = wifi_dma_part((i + 1) * PEACH_MHI_SEGMENT_BYTES, PEACH_MHI_SEGMENT_BYTES);
	wifi_firmware.vectors = wifi_dma_part(0x800000, 0x1000);
	int err = peach_mhi_firmware_stage(&wifi_firmware, wifi_firmware_read, NULL, bytes);
	printf("[BALDUR-WIFI] firmware stage %d, %llu bytes\n", err, (unsigned long long)bytes);
	if (err) return EINVAL;
	wifi_phase = 5;
	return 0;
}

static int
wifi_rddm_reason(void)
{
	const size_t bytes = 0x600000;
	if (!wifi_rddm.bytes || !wifi_rddm_session) return ENOENT;
	wifi_check_at = 0;
	WIFI_TRY(wifi_dma_health());
	int err = peach_mhi_read_rddm(&wifi_firmware, &wifi_mhi_io, wifi_rddm_session);
	printf("[BALDUR-WIFI] RDDM result %d status %#x\n", err, wifi_firmware.last_status);
	if (err) return EIO;
	wifi_barrier(NULL);
	wifi_check_at = 0;
	WIFI_TRY(wifi_dma_health());
	uint32_t header[2];
	memcpy(header, wifi_rddm.bytes, sizeof(header));
	if (header[1] < 8 || header[1] > 8 + 12 * 64 || (header[1] - 8) % 64) return EINVAL;
	size_t offset = header[1];
	for (unsigned i = 0; i < (header[1] - 8) / 64; i++) {
		const unsigned char *entry = (unsigned char *)wifi_rddm.bytes + 8 + i * 64;
		uint64_t size;
		memcpy(&size, entry + 16, sizeof(size));
		if (size > bytes - offset) return EINVAL;
		if (!memcmp(entry + 44, "Q6-SFR.bin", 11)) {
			unsigned length = size > 512 ? 512 : (unsigned)size;
			printf("[BALDUR-WIFI] firmware SFR: %.*s\n", length, (char *)wifi_rddm.bytes + offset);
		}
		offset += (size_t)size;
	}
	return ENOENT;
}

static void
wifi_mhi_failure(void)
{
	if (wifi_phase < 6 || wifi_fault) return;
	printf("[BALDUR-WIFI] layer errors CE/HTC/WMI/HTT/RX/TX %d/%d/%d/%d/%d/%d WMI %#x HTT %#x\n",
	    wifi_ce.error, wifi_htc.error, wifi_wmi.error, wifi_htt.error,
	    wifi_rx.error, wifi_tx.error, wifi_wmi.last_event, wifi_htt.last_message);
	{
		unsigned wmi_ep = wifi_htc.wmi_endpoint;
		const PeachHtcEndpoint *e = (wmi_ep < PEACH_HTC_ENDPOINTS) ? &wifi_htc.endpoint[wmi_ep] : NULL;
		const PeachCeRing *ce3 = &wifi_ce.channel[3].ring;
		uint32_t ce3_hw = ce3->pointer.bytes ? *(volatile uint32_t *)ce3->pointer.bytes : 0xffffffffu;
		uint32_t mgmt_tail = wifi_wmi.mgmt_rx_dma.bytes ?
		    *(volatile uint32_t *)((unsigned char *)wifi_wmi.mgmt_rx_dma.bytes + 1088) : 0u;
		printf("[BALDUR-WIFI] HTC wmi_ep=%u cred=%u/%u rep=%u add=%u last_ep=%u/%u cmd=%#x/%u vdev=%u\n",
		    wmi_ep, e ? e->credits : 0xffu, e ? e->allocation : 0xffu,
		    wifi_htc.credit_reports, wifi_htc.credits_added,
		    wifi_htc.last_credit_ep, wifi_htc.last_credit_count,
		    wifi_wmi.last_cmd_id, wifi_wmi.last_cmd_len, wifi_wmi.vdev_sent);
		printf("[BALDUR-WIFI] CE3 tx=%u wp/rp=%u/%u hw=%u CE1/2 rx=%u/%u mgmt_rx=%llu/%llu tail=%#x\n",
		    wifi_ce.tx_sent[3], ce3->wp, ce3->rp, ce3_hw,
		    wifi_ce.rx_reaped[1], wifi_ce.rx_reaped[2],
		    (unsigned long long)wifi_wmi.mgmt_rx_received,
		    (unsigned long long)wifi_wmi.mgmt_rx_discarded, mgmt_tail);
	}
	uint32_t status = 0, debug[6] = {0};
	(void)wifi_rd(W_BAR, 0x48, &status);
	printf("[BALDUR-WIFI] MHI state %u EE %u status %#x\n",
	    wifi_host.state, wifi_host.environment, status);
	for (unsigned i = 0; i < 6; i++)
		if (wifi_rd(W_BAR, wifi_firmware.bhi + 0x28 + i * 4, &debug[i])) return;
	printf("[BALDUR-WIFI] BHI EE/status/err %#x %#x %#x %#x %#x %#x\n",
	    debug[0], debug[1], debug[2], debug[3], debug[4], debug[5]);
	if (debug[0] == 3) (void)wifi_rddm_reason();
}

static int
wifi_boot_firmware(PeachMhiDma calibration)
{
	wifi_firmware.phase = 0;
	WIFI_TRY(wifi_stage_firmware());
	wifi_step = "configure polled MSI delivery";
	WIFI_TRY(wifi_enable_poll_msi());
	wifi_step = "BHI SBL download";
	uint32_t command, session;
	read_random(&session, sizeof(session));
	session = (session & 0x3fffffffu) | 1;
	WIFI_TRY(wifi_rd(W_CFG, 4, &command));
	WIFI_TRY(wifi_wr(W_CFG, 4, (command & 0xffff) | 6));
	int err = peach_mhi_download_sbl(&wifi_firmware, &wifi_mhi_io, session);
	if (err) {
		printf("[BALDUR-WIFI] BHI result %d, status %#x\n", err, wifi_firmware.last_status);
		return EIO;
	}
	wifi_phase = 6;
	wifi_step = "MHI READY/M0";
	err = peach_mhi_host_start(&wifi_host, &wifi_mhi_io,
	    wifi_dma_part(0x810000, PEACH_MHI_HOST_BYTES), wifi_barrier);
	if (err) return EIO;
	WIFI_TRY(wifi_poll(W_BAR, wifi_firmware.bhi + 0x28, 0xffffffffu, 1, 10000));
	wifi_step = "prearm firmware crash reason";
	if (!wifi_rddm.bytes) WIFI_TRY(wifi_allocate_dma(NULL, 0x601000, &wifi_rddm));
	PeachMhiDma dump = {wifi_rddm.bytes, wifi_rddm.iova, 0x600000};
	PeachMhiDma vectors = {(unsigned char *)wifi_rddm.bytes + 0x600000,
	    wifi_rddm.iova + 0x600000, 0x1000};
	read_random(&wifi_rddm_session, sizeof(wifi_rddm_session));
	wifi_rddm_session = (wifi_rddm_session & 0x3fffffffu) | 1;
	err = peach_mhi_prepare_rddm(&wifi_firmware, &wifi_mhi_io, dump, vectors, wifi_rddm_session);
	if (err) {
		printf("[BALDUR-WIFI] RDDM prepare failed: %d\n", err);
		return EIO;
	}
	wifi_phase = 7;
	wifi_step = "BHIe AMSS download";
	read_random(&session, sizeof(session));
	session = (session & 0x3fffffffu) | 1;
	err = peach_mhi_download_amss(&wifi_firmware, &wifi_mhi_io, session);
	if (err) {
		printf("[BALDUR-WIFI] BHIe result %d, status %#x\n", err, wifi_firmware.last_status);
		return EIO;
	}
	WIFI_TRY(wifi_poll(W_BAR, wifi_firmware.bhi + 0x28, 0xffffffffu, 2, 10000));
	wifi_step = "MHI IPCR channels";
	if (peach_wlfw_init(&wifi_wlfw, &wifi_host, &wifi_wlfw_ops)) return EIO;
	wifi_wlfw.calibration = calibration;
	wifi_wlfw.calibration_done = calibration.bytes != NULL;
	err = peach_mhi_host_open_ipcr(&wifi_host);
	if (err) {
		printf("[BALDUR-WIFI] MHI IPCR open failed: %d\n", err);
		return EIO;
	}
	wifi_phase = 8;
	wifi_step = "QRTR/WLFW bootstrap";
	err = peach_wlfw_bootstrap(&wifi_wlfw);
	if (err) {
		printf("[BALDUR-WIFI] WLFW phase %u failed: %d\n", wifi_wlfw.phase, err);
		return EIO;
	}
	wifi_phase = 9;
	return 0;
}

static int
wifi_reset_endpoint(void)
{
	uint32_t command, check;
	WIFI_TRY(wifi_rd(W_CFG, 4, &command));
	WIFI_TRY(wifi_wr(W_CFG, 4, command & 0xfffbu));
	WIFI_TRY(wifi_rd(W_CFG, 4, &check));
	if (check & 4) return EBUSY;
	WIFI_TRY(wifi_pin(W_PERST, 0, 0, 1, 0, 0));
	WIFI_TRY(wifi_rd(W_PERST, 4, &check));
	if (check & 2) return EBUSY;
	wifi_sleep(NULL, 100000);
	WIFI_TRY(wifi_power());
	WIFI_TRY(wifi_pcie_resources());
	WIFI_TRY(wifi_pcie_link());
	WIFI_TRY(wifi_dma_health());
	wifi_target_window = 0xffffffffu;
	return 0;
}

static int
wifi_mission_start(PeachMhiDma calibration)
{
	int err;
	WIFI_TRY(wifi_boot_firmware(calibration));
	wifi_step = "prepare CE DMA";
	PeachMhiDma ce_dma;
	WIFI_TRY(wifi_allocate_dma(NULL, PEACH_CE_DMA_BYTES, &ce_dma));
	if (peach_ce_prepare(&wifi_ce, ce_dma, &wifi_ce_ops) ||
	    peach_htc_init(&wifi_htc, &wifi_ce, &wifi_htc_ops) ||
	    peach_htt_init(&wifi_htt, &wifi_htc) ||
	    peach_wmi_init(&wifi_wmi, &wifi_htc, &wifi_wmi_ops)) return EIO;
	uint32_t srng_trace = 0u, srng_skip = 0u, rxmac_mode = 1u, hw_mode_dbs = 1u;
	{
		uint32_t mgmt_mode = 1u, only_2g = 0u, half_dbm = 0u;
		(void)PE_parse_boot_argn("baldur-wifi-mgmt", &mgmt_mode, sizeof(mgmt_mode));
		(void)PE_parse_boot_argn("baldur-wifi-2g", &only_2g, sizeof(only_2g));
		(void)PE_parse_boot_argn("baldur-wifi-halfdbm", &half_dbm, sizeof(half_dbm));
		(void)PE_parse_boot_argn("baldur-wifi-srng-trace", &srng_trace, sizeof(srng_trace));
		(void)PE_parse_boot_argn("baldur-wifi-srng-skip", &srng_skip, sizeof(srng_skip));
		(void)PE_parse_boot_argn("baldur-wifi-rxmac-mode", &rxmac_mode, sizeof(rxmac_mode));
		(void)PE_parse_boot_argn("baldur-wifi-dbs", &hw_mode_dbs, sizeof(hw_mode_dbs));
		if (rxmac_mode > 5u) rxmac_mode = 1u;
		wifi_wmi.mgmt_srng_mode = (mgmt_mode <= 2u) ? mgmt_mode : 1u;
		wifi_wmi.scan_2g_only = only_2g != 0u ? 1u : 0u;
		wifi_wmi.chan_half_dbm = half_dbm != 0u ? 1u : 0u;
		wifi_htt.rxmac_no_watermark = (rxmac_mode >= 1u || (srng_skip & 0x40u)) ? 1u : 0u;
		wifi_htt.rxmac_linux_watermark = (rxmac_mode == 5u) ? 1u : 0u;
		wifi_htt.srng_setup_13w = (rxmac_mode == 3u || rxmac_mode == 5u) ? 1u : 0u;
		wifi_htt.allow_nonzero_head = (rxmac_mode == 3u) ? 1u : 0u;
		printf("[BALDUR-WIFI] WMI knobs: mgmt=%u 2g=%u halfdbm=%u trace=%u skip=%#x rxmac=%u dbs=%u\n",
		    wifi_wmi.mgmt_srng_mode, wifi_wmi.scan_2g_only, wifi_wmi.chan_half_dbm,
		    srng_trace, srng_skip, rxmac_mode, hw_mode_dbs);
	}
	wifi_step = "WLFW WLAN_CFG/MISSION";
	unsigned char mac[6];
	baldur_wifi_get_mac(mac);
	if (peach_wlfw_wlan_enable(&wifi_wlfw, mac)) return EIO;
	wifi_phase = 10;
	wifi_step = "Peach CE rings";
	err = peach_ce_start(&wifi_ce);
	if (err) {
		printf("[BALDUR-WIFI] CE setup failed %d at %#x value %#x\n", err,
		    wifi_ce.last_register, wifi_ce.last_value);
		return EIO;
	}
	wifi_phase = 11;
	wifi_step = "HTC READY and WMI/HTT connect";
	err = peach_htc_bootstrap(&wifi_htc);
	if (err) {
		printf("[BALDUR-WIFI] HTC failed: %d, CE %d at %#x value %#x\n", err,
		    wifi_ce.error, wifi_ce.last_register, wifi_ce.last_value);
		return EIO;
	}
	wifi_phase = 12;
	wifi_step = "WMI services and PHY capabilities";
	err = peach_wmi_wait_services(&wifi_wmi);
	if (err) {
		printf("[BALDUR-WIFI] WMI capabilities failed: %d event %#x tag %u\n", err,
		    wifi_wmi.last_event, wifi_wmi.last_tag);
		return EIO;
	}
	wifi_step = "host REO setup before WMI INIT";
	WIFI_TRY(wifi_prepare_srng());
	wifi_step = "WMI SERVICE_READY/INIT/READY";
	err = peach_wmi_bootstrap(&wifi_wmi);
	if (err) {
		printf("[BALDUR-WIFI] WMI phase %u failed: %d event %#x tag %u\n",
		    wifi_wmi.phase, err, wifi_wmi.last_event, wifi_wmi.last_tag);
		return EIO;
	}
	wifi_phase = 13;
	if (hw_mode_dbs) {
		wifi_step = "WMI PDEV_SET_HW_MODE (DBS)";
		err = peach_wmi_set_hw_mode(&wifi_wmi, hw_mode_dbs);
		if (err) {
			printf("[BALDUR-WIFI] WMI SET_HW_MODE(%u) failed: %d\n", hw_mode_dbs, err);
			return EIO;
		}
	}
	wifi_step = "HTT version negotiation";
	err = peach_htt_negotiate(&wifi_htt);
	if (err) {
		printf("[BALDUR-WIFI] HTT failed: %d\n", err);
		return EIO;
	}
	wifi_phase = 14;
	wifi_step = "management RX refill";
	WIFI_TRY(peach_wmi_start_management(&wifi_wmi, &wifi_htt));
	uint32_t no_srng = 0u;
	(void)PE_parse_boot_argn("baldur-wifi-nosrng", &no_srng, sizeof(no_srng));
	if (!no_srng) {
		wifi_step = "Peach UMAC/LMAC SRNG setup";
		WIFI_TRY(wifi_setup_srng(srng_trace, srng_skip, rxmac_mode));
	} else {
		printf("[BALDUR-WIFI] baldur-wifi-nosrng=1: skipping wifi_setup_srng()\n");
	}
	if (no_srng || !srng_trace) {
		wifi_step = "post-SRNG WMI credit probe";
		WIFI_TRY(peach_wmi_probe_credits(&wifi_wmi, no_srng ? 0x1400u : 0x1401u, NULL));
	}
	bool dp_ready = !no_srng && wifi_rx.started && wifi_tx.started && !(srng_skip & 0x3fu);
	if (dp_ready && peach_station_init(&wifi_station, &wifi_wmi, &wifi_htt, &wifi_rx, &wifi_tx)) return EIO;
	wifi_phase = 15;
	wifi_step = "regulatory rules and passive scan";
	err = peach_wmi_passive_scan(&wifi_wmi);
	if (err && err != PeachWmiScanFailed) {
		printf("[BALDUR-WIFI] passive scan failed %d, event %#x reason %u started %u\n",
		    err, wifi_wmi.scan_event, wifi_wmi.scan_reason, wifi_wmi.scan_started);
		return EIO;
	}
	wifi_phase = 16;
	if (err == PeachWmiScanFailed) {
		printf("[BALDUR-WIFI] initial scan ended (event %#x reason %u); retry available\n",
		    wifi_wmi.scan_event, wifi_wmi.scan_reason);
		return dp_ready ? 0 : ECANCELED;
	}
	printf("[BALDUR-WIFI] passive scan complete: %u BSS found\n", wifi_wmi.bss_count);
	for (unsigned i = 0; i < wifi_wmi.bss_count && i < 8u; i++) {
		const PeachWmiBss *b = &wifi_wmi.bss[i];
		printf("[BALDUR-WIFI] BSS#%u %02x:%02x:%02x:%02x:%02x:%02x %uMHz rssi=%d ssid=%.*s\n",
		    i, b->bssid[0], b->bssid[1], b->bssid[2], b->bssid[3], b->bssid[4], b->bssid[5],
		    b->frequency, b->rssi,
		    (int)(b->ssid_bytes > 32u ? 32u : b->ssid_bytes), (const char *)b->ssid);
	}
	if (!dp_ready) {
		printf("[BALDUR-WIFI] diagnostic mode (no_srng=%u skip=%#x) complete; stopping before data path\n",
		    no_srng, srng_skip);
		return ECANCELED;
	}
	return 0;
}

static int
wifi_start(void)
{
	uint64_t fw_bytes = 0;
	if (g_wifi_boot_mode == 1) {
		for (unsigned waited = 0; waited < 40u; waited++) {
			if (baldur_wifi_fw_open() == 0 &&
			    baldur_wifi_fw_pread("peach/amss20.bin", 0, NULL, 0, &fw_bytes) == 0 &&
			    fw_bytes > 0) {
				printf("[BALDUR-WIFI] peach/amss20.bin ready (%llu B)\n",
				    (unsigned long long)fw_bytes);
				break;
			}
			wifi_sleep(NULL, 500000);
		}
		if (fw_bytes == 0) {
			printf("[BALDUR-WIFI] peach/amss20.bin not found on modem_a/b; running Phase 1-4 only\n");
		}
	}
	for (unsigned i = 0; i < W_NWIN; i++) WIFI_TRY(wifi_map(i));
	WIFI_TRY(wifi_power());
	WIFI_TRY(wifi_pcie_resources());
	WIFI_TRY(wifi_pcie_link());
	WIFI_TRY(wifi_dma());
	if (g_wifi_boot_mode == 2) {
		printf("[BALDUR-WIFI] Phase 1-4 hardware probe PASS (PCIe0 + WCN7860 17cb:110e + SMMU bank %u slot %u)\n",
		    wifi_bank, wifi_slot);
		return ECANCELED;
	}
	if (fw_bytes == 0) {
		printf("[BALDUR-WIFI] Phase 1-4 PASS; stopping cleanly without firmware\n");
		return ENOENT;
	}
	WIFI_TRY(wifi_boot_firmware((PeachMhiDma){0}));
	wifi_step = "cold boot calibration";
	int err = peach_wlfw_calibrate(&wifi_wlfw);
	if (err) {
		printf("[BALDUR-WIFI] calibration failed %d, QMI %#x remote %u\n",
		    err, wifi_wlfw.message, wifi_wlfw.remote_error);
		return EIO;
	}
	PeachMhiDma calibration = wifi_wlfw.calibration;
	WIFI_TRY(wifi_reset_endpoint());
	printf("[BALDUR-WIFI] endpoint reset after calibration; CAL DMA retained\n");
	return wifi_mission_start(calibration);
}

static int wifi_restart_mission(PeachMhiDma calibration);

static unsigned
wifi_select_bss(const PeachControlJoinData *j)
{
	unsigned selected = PEACH_WMI_BSS_ENTRIES;
	for (unsigned i = 0; i < wifi_wmi.bss_count; i++) {
		const PeachWmiBss *b = &wifi_wmi.bss[i];
		if (b->ssid_bytes != j->ssid_bytes || memcmp(b->ssid, j->ssid, j->ssid_bytes) ||
		    (j->bssid_valid && memcmp(b->bssid, j->bssid, 6))) continue;
		int rejected = peach_station_candidate(b, j->security);
		if (rejected) {
			printf("[BALDUR-WIFI] candidate rejected %d MHz %u cap=%#x\n",
			    rejected, b->frequency, b->capability);
			continue;
		}
		if (selected == PEACH_WMI_BSS_ENTRIES || b->rssi > wifi_wmi.bss[selected].rssi) selected = i;
	}
	return selected;
}

static int
wifi_connection_request(void)
{
	if (!peach_net_take_request(&wifi_request)) return 0;
	int err = 0;
	if (wifi_request.action == PeachControlScan) {
		wifi_step = "requested passive scan";
		err = peach_wmi_passive_scan(&wifi_wmi);
		if (err == PeachWmiScanFailed) {
			peach_net_status(&wifi_wmi, wifi_net_state, EAGAIN);
			return 0;
		}
		if (!err) peach_net_status(&wifi_wmi, wifi_net_state, 0);
		return err;
	}
	if (wifi_request.action == PeachControlJoin) {
		printf("[BALDUR-WIFI] join requested (ssid_len=%u security=%u)\n",
		    wifi_request.join.ssid_bytes, wifi_request.join.security);
	}
	if (wifi_tx.bound) {
		if (wifi_recoveries >= WIFI_RECOVERIES) {
			peach_net_status(&wifi_wmi, wifi_net_state, EBUSY);
			goto clear_request;
		}
		printf("[BALDUR-WIFI] leave/switch reset %u/%u\n", ++wifi_recoveries, WIFI_RECOVERIES);
		wifi_net_state = PeachNetReady;
		peach_net_leave();
		peach_rsn_clear(&wifi_rsn);
		unsigned char mac[6];
		memcpy(mac, wifi_wmi.mac, sizeof(mac));
		err = wifi_restart_mission(wifi_wlfw.calibration);
		if (!err && memcmp(mac, wifi_wmi.mac, sizeof(mac))) err = EIO;
		if (err) goto clear_request;
	}
	if (wifi_request.action == PeachControlLeave) {
		wifi_request.action = 0;
		peach_net_status(&wifi_wmi, PeachNetReady, 0);
		printf("[BALDUR-WIFI] leave complete; scan ready\n");
		goto clear_request;
	}
	peach_net_status(&wifi_wmi, PeachNetAssociating, 0);
	PeachControlJoinData *j = &wifi_request.join;
	unsigned selected = wifi_select_bss(j);
	if (selected == PEACH_WMI_BSS_ENTRIES) {
		wifi_step = "passive rescan for join";
		err = peach_wmi_passive_scan_target(&wifi_wmi, j->ssid, j->ssid_bytes,
		    j->bssid_valid ? j->bssid : NULL);
		if (err == PeachWmiScanFailed) err = 0;
		if (err) goto clear_request;
		selected = wifi_select_bss(j);
	}
	if (selected == PEACH_WMI_BSS_ENTRIES) {
		printf("[BALDUR-WIFI] no usable candidate in %u BSS\n", wifi_wmi.bss_count);
		peach_net_status(&wifi_wmi, PeachNetReady, ENOENT);
	} else {
		peach_net_selection(&wifi_wmi.bss[selected], j->security);
		const PeachWmiBss *b = &wifi_wmi.bss[selected];
		printf("[BALDUR-WIFI] selected AP freq=%u rssi=%d\n", b->frequency, b->rssi);
		if (wifi_request.passphrase_bytes) {
			err = peach_rsn_pmk(wifi_request.passphrase, wifi_request.passphrase_bytes,
			    j->ssid, j->ssid_bytes, j->pmk);
		}
		volatile unsigned char *passphrase = wifi_request.passphrase;
		for (size_t i = 0; i < sizeof(wifi_request.passphrase); i++) passphrase[i] = 0;
		wifi_request.passphrase_bytes = 0;
		if (j->security == PeachStationWpa2Psk)
			if (!err) err = peach_rsn_prepare(&wifi_rsn, &wifi_station, selected, j->pmk);
		wifi_step = "802.11 auth/assoc";
		if (!err) err = peach_station_associate(&wifi_station, selected, j->security);
		if (!err && j->security == PeachStationWpa2Psk) {
			wifi_step = "RSN 4-way handshake";
			err = peach_rsn_start(&wifi_rsn);
			if (!err) {
				wifi_net_state = PeachNetHandshake;
				peach_net_status(&wifi_wmi, wifi_net_state, 0);
			}
		} else if (!err) {
			err = peach_wmi_authorize(&wifi_wmi, &wifi_htt);
			if (!err) err = wifi_station.error;
			if (!err) err = peach_tx_authorize(&wifi_tx, 1);
		}
	}
clear_request:;
	volatile unsigned char *secret = (void *)&wifi_request;
	for (size_t i = 0; i < sizeof(wifi_request); i++) secret[i] = 0;
	return err;
}

static int
wifi_connection_recover(int error)
{
	if (wifi_htc.error || wifi_ce.error || wifi_wmi.error || wifi_htt.error ||
	    wifi_rx.error || wifi_tx.error || wifi_wlfw.error || wifi_host.poisoned ||
	    wifi_dma_health()) return error;
	printf("[BALDUR-WIFI] join failed %d (status=%u sta=%u rsn=%u); retiring unkeyed peer\n",
	    error, wifi_station.on_air_status, wifi_station.phase, wifi_rsn.phase);
	peach_rsn_clear(&wifi_rsn);
	int err = peach_station_recover_unkeyed(&wifi_station);
	if (err) {
		printf("[BALDUR-WIFI] unkeyed retirement failed: %d\n", err);
		return error;
	}
	wifi_net_state = PeachNetReady;
	peach_net_status(&wifi_wmi, wifi_net_state, error);
	wifi_step = "ready";
	return 0;
}

static void
wifi_contain(void)
{
	if (wifi_windows[W_PERST].va) {
		uint64_t value = 0;
		uintptr_t va = wifi_windows[W_PERST].va + 4;
		if (!wifi_mmio_access(va, &value, 0, 0)) {
			value &= ~2ull;
			(void)wifi_mmio_access(va, &value, 1, 0);
			printf("[BALDUR-WIFI] PERST asserted for containment; DMA retained\n");
		}
	}
}

static int
wifi_restart_mission(PeachMhiDma calibration)
{
	wifi_step = "firmware recovery reset";
	WIFI_TRY(wifi_reset_endpoint());
	PeachMhiDma arena;
	WIFI_TRY(wifi_allocate_dma(NULL, WIFI_DMA_BYTES, &arena));
	wifi_arena = (uintptr_t)arena.bytes;
	wifi_arena_iova = arena.iova;
	memset(&wifi_firmware, 0, sizeof(wifi_firmware));
	if (wifi_rddm.bytes) memset(wifi_rddm.bytes, 0, wifi_rddm.capacity);
	wifi_rddm_session = 0;
	memset(&wifi_host, 0, sizeof(wifi_host));
	memset(&wifi_wlfw, 0, sizeof(wifi_wlfw));
	memset(&wifi_ce, 0, sizeof(wifi_ce));
	memset(&wifi_htc, 0, sizeof(wifi_htc));
	memset(&wifi_htt, 0, sizeof(wifi_htt));
	memset(&wifi_wmi, 0, sizeof(wifi_wmi));
	memset(wifi_srng, 0, sizeof(wifi_srng));
	memset(wifi_rxmac, 0, sizeof(wifi_rxmac));
	wifi_rxmac_count = 0;
	memset(&wifi_rx, 0, sizeof(wifi_rx));
	memset(&wifi_tx, 0, sizeof(wifi_tx));
	memset(&wifi_station, 0, sizeof(wifi_station));
	return wifi_mission_start(calibration);
}

static int
wifi_firmware_recover(int error)
{
	if (wifi_fault || wifi_recoveries >= WIFI_RECOVERIES ||
	    !wifi_wlfw.calibration_done || !wifi_wlfw.calibration.bytes || !wifi_wmi.ready)
		return error;
	PeachMhiDma calibration = wifi_wlfw.calibration;
	unsigned char mac[6];
	memcpy(mac, wifi_wmi.mac, sizeof(mac));
	wifi_net_state = PeachNetRecovering;
	peach_net_recovering(error);
	peach_rsn_clear(&wifi_rsn);
	while (!wifi_fault && wifi_recoveries < WIFI_RECOVERIES) {
		printf("[BALDUR-WIFI] firmware recovery %u/%u (err=%d)\n",
		    ++wifi_recoveries, WIFI_RECOVERIES, error);
		wifi_mhi_failure();
		if (wifi_fault) break;
		int err = wifi_restart_mission(calibration);
		if (!err && memcmp(mac, wifi_wmi.mac, sizeof(mac))) return EIO;
		if (!err) {
			wifi_net_state = PeachNetReady;
			peach_net_status(&wifi_wmi, wifi_net_state, 0);
			printf("[BALDUR-WIFI] firmware recovered; en0 ready\n");
			return 0;
		}
		printf("[BALDUR-WIFI] recovery failed %d in %s\n", err, wifi_step);
		error = err;
		wifi_sleep(NULL, 100000);
	}
	return error;
}

static volatile int g_wifi_settled = 0;

int
baldur_wifi_settle_state(void)
{
	return __atomic_load_n(&g_wifi_settled, __ATOMIC_ACQUIRE);
}

static void
wifi_thread(void *unused, wait_result_t result)
{
	(void)unused;
	(void)result;
	/* Wait 5s so BaldurTouch and BaldurUsbHost complete their APPS SMMU bank claims first. */
	uint32_t delay_sec = 5u;
	(void)PE_parse_boot_argn("baldur-wifi-delay", &delay_sec, sizeof(delay_sec));
	if (delay_sec > 60u) delay_sec = 60u;
	if (delay_sec > 0u) wifi_sleep(NULL, delay_sec * 1000000u);

	int err = peach_net_init();
	if (!err) err = wifi_start();
	if (!err) {
		__atomic_store_n(&g_wifi_settled, 1, __ATOMIC_RELEASE);
		wifi_net_state = PeachNetReady;
		peach_net_status(&wifi_wmi, wifi_net_state, wifi_wmi.scan_done ? 0 : EAGAIN);
		wifi_step = "en0 ready";
		err = peach_net_attach(wifi_wmi.mac);
		if (!err) wifi_net_attached = 1;
	}
	while (!err) {
		err = peach_htc_poll(&wifi_htc);
		if (!err) err = wifi_station.error;
		unsigned rsn_phase = wifi_rsn.phase;
		if (!err) err = peach_rsn_poll(&wifi_rsn);
		if (wifi_rsn.phase != rsn_phase) {
			printf("[BALDUR-WIFI] RSN phase %u -> %u err=%d\n", rsn_phase, wifi_rsn.phase, err);
		}
		if (!err) err = wifi_connection_request();
		if (err) err = wifi_connection_recover(err);
		if (!err && wifi_tx.authorized) {
			if (wifi_net_state != PeachNetOnline) {
				wifi_net_state = PeachNetOnline;
				peach_net_status(&wifi_wmi, wifi_net_state, 0);
				printf("[BALDUR-WIFI] associated & authorized; en0 link UP\n");
			}
			err = peach_net_transmit(&wifi_tx);
		} else if (!err && wifi_net_attached && wifi_net_state == PeachNetOnline) {
			wifi_net_state = PeachNetHandshake;
			peach_net_status(&wifi_wmi, wifi_net_state, 0);
		}
		if (err && wifi_net_attached) err = wifi_firmware_recover(err);
		if (!err) wifi_sleep(NULL, wifi_tx.bound ? 1000 : 5000);
	}
	g_wifi_last_err = err;
	__atomic_store_n(&g_wifi_settled, -1, __ATOMIC_RELEASE);
	if (g_wifi_boot_mode == 2 && err == ECANCELED) {
		g_wifi_last_err = 0;
		wifi_step = "probe-pass";
		peach_net_stop(0);
		thread_terminate(current_thread());
		return;
	}
	printf("[BALDUR-WIFI] stopped at phase %u (%s): err=%d sta=%u rsn=%u rx=%llu tx=%llu/%llu\n",
	    wifi_phase, wifi_step, err, wifi_station.phase, wifi_rsn.phase,
	    (unsigned long long)wifi_rx.received,
	    (unsigned long long)wifi_tx.submitted, (unsigned long long)wifi_tx.acked);
	peach_net_stop(err);
	peach_rsn_clear(&wifi_rsn);
	wifi_mhi_failure();
	wifi_contain();
	thread_terminate(current_thread());
}

void
baldur_wifi_diag(uint32_t *outPhase, const char **outStep, int *outErr,
                 uint32_t *outBss, uint32_t *outState)
{
	if (outPhase) *outPhase = wifi_phase;
	if (outStep) *outStep = wifi_step;
	if (outErr) *outErr = g_wifi_last_err;
	if (outBss) *outBss = wifi_wmi.bss_count;
	if (outState) *outState = wifi_net_state;
}

void
native_baldur_wifi_start(void)
{
	int on = 0;
	if (!PE_parse_boot_argn("baldur-wifi", &on, sizeof(on)) || on <= 0) {
		__atomic_store_n(&g_wifi_settled, -1, __ATOMIC_RELEASE);
		return;
	}
	if (__atomic_exchange_n(&g_wifi_started, 1u, __ATOMIC_ACQ_REL)) {
		return;
	}
	g_wifi_boot_mode = on;
	if (on == 1) {
		/* Publish macOS 27.3 en0 immediately so clocksyncd/WindowServer never stall
		 * while WCN7860 PCIe0/MHI/WLFW initializes in the background. */
		baldur_wifi_net_start();
	}
	thread_t thread = NULL;
	printf("[BALDUR-WIFI] scheduling WCN7860 Peach bring-up (baldur-wifi=%d)\n", on);
	if (kernel_thread_start(wifi_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		__atomic_store_n(&g_wifi_settled, -1, __ATOMIC_RELEASE);
	}
}
