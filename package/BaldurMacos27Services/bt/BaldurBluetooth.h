/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef BALDUR_BLUETOOTH_H
#define BALDUR_BLUETOOTH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Entry point called from Macos27Services.cpp (opt-in via baldur-bt=1|2, default 0). */
void baldur_bluetooth_probe(void);

/* Shared WCN7860 RPMh rail voter and Wi-Fi settle hook from BaldurWifiCore.c. */
int baldur_wcn_vote_rails(void);
int baldur_wifi_settle_state(void);

/* WCN7860 Bluetooth power & PMIC GPIO helpers (BaldurBtPower.cpp). */
int baldur_bt_power_prepare(void);
int baldur_bt_power_set_reset(bool high);

/* UFS bluetooth_a/bluetooth_b FAT firmware loader (BaldurBtFirmware.c). */
int baldur_bt_fw_load(const char *const *candidates, unsigned count,
                      uint8_t **out_buf, uint32_t *out_len, const char **out_hit);
void baldur_bt_fw_free(uint8_t *buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* BALDUR_BLUETOOTH_H */
