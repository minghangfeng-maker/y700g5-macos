// SPDX-License-Identifier: BSD-2-Clause-Patent
// Internal contract shared across package/BaldurWifi/ (BaldurWifiCore.c,
// BaldurWifiFirmware.c, BaldurWifiNet.cpp).
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Entry point called from Macos27Services.cpp (gated by boot-arg baldur-wifi=1|2).
void native_baldur_wifi_start(void);

// Diagnostic snapshot for Macos27Services.cpp periodic status log.
void baldur_wifi_diag(uint32_t *outPhase, const char **outStep, int *outErr,
                      uint32_t *outBss, uint32_t *outState);

// Deterministic locally-administered unicast MAC (or /chosen/mac-address-wifi0 / baldur-wifi-mac=).
void baldur_wifi_get_mac(unsigned char out[6]);

// Read-only firmware loader over UFS modem_a/modem_b FAT32 (image/peach/*).
int baldur_wifi_fw_open(void);
int baldur_wifi_fw_pread(const char *name, uint64_t off, void *buf, size_t len, uint64_t *size_out);

// macOS 27.3 (xnu-12377) IOKit MMIO & DMA helpers implemented in BaldurWifiNet.cpp.
uintptr_t baldur_wifi_map_mmio(uint64_t pa, size_t bytes);
uintptr_t baldur_wifi_alloc_dma_contig(size_t bytes, int nocache, uint64_t *pa_out);
uintptr_t baldur_wifi_alloc_dma_pages(size_t bytes, int nocache, uint64_t *pa_pages, unsigned max_pages,
                                      unsigned *out_pages);

// Start macOS 27.3 runtime-adopted en0 Wi-Fi interface early so clocksyncd/WindowServer never stall.
void baldur_wifi_net_start(void);

#ifdef __cplusplus
}
#endif
