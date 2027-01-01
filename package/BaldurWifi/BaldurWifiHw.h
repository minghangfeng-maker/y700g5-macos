// SPDX-License-Identifier: GPL-2.0-only
// Hardware boundary between BaldurWifiHw.c (TB323FU PCIe0/RPMh/TLMM/SMMU)
// and BaldurAth12kRuntime.cpp (official UniXNU/Ath12kWifi stack).
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BALDUR_WIFI_IOVA         0x20000000ull
#define BALDUR_WIFI_DMA_MIB_DEF  96u
#define BALDUR_WIFI_DMA_MIB_MIN  48u
#define BALDUR_WIFI_DMA_MIB_MAX  128u

struct baldur_wifi_ep {
	volatile void *bar;
	size_t bar_len;
	volatile uint32_t *cfg;
	volatile uint32_t *dbi;
	uint16_t device_id;
	uint16_t msi_cap;
	uint16_t pcie_cap;
};

struct baldur_wifi_arena {
	uint8_t *va;
	uint64_t iova;
	size_t bytes;
	unsigned bank;
	unsigned slot;
	unsigned pages;
};

int baldur_wifi_hw_link(void);
int baldur_wifi_hw_endpoint(struct baldur_wifi_ep *ep);
int baldur_wifi_hw_dma(unsigned mib, struct baldur_wifi_arena *arena);
int baldur_wifi_hw_master(int on);
void baldur_wifi_hw_quiesce(int assert_reset);
int baldur_wifi_hw_quiesce_ex(int assert_reset, int emergency);
int baldur_wifi_hw_dbi_ok(void);
int baldur_wifi_hw_msi_parf_enable(int on);
int baldur_wifi_hw_msi_parf_diag(uint32_t *status, uint32_t *mask);
int baldur_wifi_hw_cfg_read(int off, int size, uint32_t *v);
int baldur_wifi_hw_cfg_write(int off, int size, uint32_t v);
int baldur_wifi_hw_health(void);
int baldur_wifi_hw_fault(uint32_t out[10]);
unsigned baldur_wifi_hw_phase(void);
const char *baldur_wifi_hw_step(void);

#ifdef __cplusplus
}
#endif
