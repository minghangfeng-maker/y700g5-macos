// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) board shims for upstream wuji SOCCP / PMIC GLINK / Battery.
// Provides strong definitions for optional hooks so arm64e ld64 -fixup_chains has
// zero undefined weak imports.
#include <stdbool.h>
#include <stdint.h>
#include <sys/errno.h>

#include "BootResetCore.h"

extern "C" {

extern void baldur_gop_diag(uint32_t *outRot, uint64_t *outFrames,
                            uint64_t *outTransfers,
                            uint64_t *outRejected) __attribute__((weak_import));

/* SOCCP is already booted by Qualcomm ABL; mode 2 attaches directly without PAS start. */
int wuji_soccp_pas_start(void) { return -ENOTSUP; }
void wuji_soccp_pas_stop(void) {}

uint32_t wuji_display_transfers(void) {
    uint64_t transfers = 0;
    if (baldur_gop_diag) {
        baldur_gop_diag(nullptr, nullptr, &transfers, nullptr);
    }
    return (uint32_t)transfers;
}

/* Sleep / watchdog / DP-census hooks (replaced when M7.5 Sleep + ExtDisplay land). */
volatile uint32_t wuji_sleep_hold = 0;
volatile uint32_t wuji_usb_stats[8] = {0};

int boot_reset_guard(unsigned, uint32_t) { return BR_GUARD_NOBODY; }
uint32_t boot_reset_guard_left(unsigned) { return 0; }
void boot_reset_watchdog_stop(void) {}
void wuji_autoreset_note_reboot(void) {}
uint32_t boot_log_ask(void) { return 0; }
int boot_log_landed(uint32_t) { return 0; }

bool wuji_dpout_busy(void) { return false; }
bool wuji_display_on(void) { return true; }
bool wuji_usb_hold(bool) { return false; }
uint32_t wuji_usb_read(uint32_t) { return 0; }

}  // extern "C"
