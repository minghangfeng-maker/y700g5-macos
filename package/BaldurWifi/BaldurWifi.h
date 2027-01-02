// SPDX-License-Identifier: BSD-2-Clause-Patent
// Internal contract shared across package/BaldurWifi/ (BaldurWifiHw.c,
// BaldurWifiFirmware.c, BaldurAth12kRuntime.cpp, BaldurWifiNet.cpp).
#pragma once

#include <stdbool.h>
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

// Shared WCN7860 PMIC rail vote and settle state (also called by BaldurBluetooth.cpp).
int baldur_wcn_vote_rails(void);
int baldur_wifi_settle_state(void);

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

// Called by BaldurAth12kRuntime once Ath12kWifi reaches stage >= 4 (radio ready).
void baldur_wifi_net_radio_ready(const uint8_t mac[6]);

// Called by BaldurWifiNet after queueing TX or station commands to wake the Ath12kWifi worker immediately.
void baldur_wifi_runtime_wake(void);

// Notify runtime worker when macOS Apple80211 kPowerSave mode changes (0..2).
void baldur_wifi_runtime_ps_hint(uint32_t mode);

// Clean shutdown/quiesce hook: stops Ath12kWifi, masks MSI/IRQ, stops MHI/PCIe DMA & SMMU SID 0x1401.
void baldur_wifi_quiesce(void);
void baldur_wifi_net_quiesce(void);
void baldur_wifi_net_quiesce_sync(int can_wait);

// Reversible system-sleep suspend/resume hook (opt-in via baldur-deep-sleep=1, default 0).
// Parks STA in WMI power-save and pauses the Ath12kWifi polling worker while preserving association.
// Returns true if resume succeeded (enter==false) or pause was confirmed by the worker (enter==true).
bool baldur_wifi_sleep_suspend(bool enter);

// Snapshot net-layer TX/RX frame counters and macOS power-save hint for kern.baldur_wifi telemetry.
void baldur_wifi_net_stats(uint64_t *tx_frames, uint64_t *rx_frames, uint32_t *ps_hint);

// Logging bridge into BaldurAth12kRuntime (rate-limited console log).
void baldur_wifi_logf(int level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

#ifdef __cplusplus
}
#endif
