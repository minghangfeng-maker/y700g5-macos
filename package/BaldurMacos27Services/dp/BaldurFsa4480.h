/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P)
 * ONSemi FSA4480 USB-C SBU/AUX polarity switch on QUPv3 wrapper 1 SE5 (i2c5 @ 0x00a94000, addr 0x43).
 */
#ifndef BALDUR_FSA4480_H
#define BALDUR_FSA4480_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Open i2c5 (QUP1 SE5) and probe main DP port FSA4480 at 0x43 only (never touch sub-port 0x42). Returns 0 on ACK. */
int baldur_fsa4480_probe(uint8_t *out_id, uint8_t *out_en, uint8_t *out_sel);

/* Switch SBU/AUX lanes for DP Alt Mode (enable=true) or return to USB-only idle (enable=false).
 * Follows Linux drivers/usb/typec/mux/fsa4480.c safe disable-before-select timing. */
int baldur_fsa4480_set_sbu(bool enable, bool reverse);

/* Packed diagnostic status: (addr << 16) | (switch_enable << 8) | switch_select. */
uint32_t baldur_fsa4480_status(void);

#ifdef __cplusplus
}
#endif

#endif /* BALDUR_FSA4480_H */
