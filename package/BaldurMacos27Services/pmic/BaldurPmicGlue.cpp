// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) board shims & sysctl exports for upstream wuji
// SOCCP / PMIC GLINK / Battery / External DP / MDP Clock.
// Provides strong definitions for optional hooks so arm64e ld64 -fixup_chains has
// zero undefined weak imports.
#include <IOKit/IOLib.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>

#include "BootResetCore.h"
#include "WujiMdpClock.h"
#include "WujiPmicGlink.h"

SYSCTL_DECL(_kern);

extern "C" {

extern void baldur_gop_diag(uint32_t *outRot, uint64_t *outFrames,
                            uint64_t *outTransfers,
                            uint64_t *outRejected);
extern bool baldur_dpu_ready(void);
extern bool baldur_display_is_on(void);

/* SOCCP is already booted by Qualcomm ABL; mode 2 attaches directly without PAS start. */
int wuji_soccp_pas_start(void) { return -ENOTSUP; }
void wuji_soccp_pas_stop(void) {}

uint32_t wuji_display_transfers(void) {
    uint64_t transfers = 0;
    baldur_gop_diag(nullptr, nullptr, &transfers, nullptr);
    return (uint32_t)transfers;
}

/* Shared state & optional hooks for WujiDp / WujiMdpClock / WujiPmicGlink. */
volatile uint32_t wuji_sleep_hold = 0;
volatile uint32_t wuji_usb_stats[8] = {0};

static uint32_t g_reset_guards[BR_GUARDS] = {0};

int boot_reset_guard(unsigned who, uint32_t seconds) {
    if (who < BR_GUARDS) {
        __atomic_store_n(&g_reset_guards[who], seconds, __ATOMIC_RELEASE);
    }
    return BR_GUARD_DONE;
}
uint32_t boot_reset_guard_left(unsigned who) {
    if (who == BR_GUARD_USER) return 3600u;
    return (who < BR_GUARDS) ? __atomic_load_n(&g_reset_guards[who], __ATOMIC_ACQUIRE) : 0u;
}
void boot_reset_watchdog_stop(void) {}
void wuji_autoreset_note_reboot(void) {}
uint32_t boot_log_ask(void) { return 1; }
int boot_log_landed(uint32_t) { return 1; }

bool wuji_dpu_ready(void) { return baldur_dpu_ready(); }
bool wuji_display_on(void) { return baldur_display_is_on(); }
/* Never fake still=true / wuji_mdp_told(true) without real panel-transfer pause/resume:
 * leave >337 MHz requests to cleanly return EAGAIN while 1080p/1440p/4K60 run at 337 MHz. */
void wuji_display_look(void) {}
bool wuji_dark(int32_t) { return false; }
void wuji_nap(int32_t, unsigned lit, unsigned) { IOSleep(lit); }
void wuji_idle_look(void) {}
void wuji_sns_look(void) {}
void wuji_usb_pipe_utmi(void) {}
bool wuji_usb_hold(bool) { return false; }
uint32_t wuji_usb_read(uint32_t) { return 0; }

/* Optional kLow / GPU-copy DP diagnostic hooks (not needed for normal DP output). */
uint64_t arm_vm_dp_low(uint64_t *bytes) {
    if (bytes) *bytes = 0;
    return 0;
}
int wuji_gpu_blocks(const uint64_t[2], uint64_t, const char **why) {
    if (why) *why = "unsupported";
    return ENOTSUP;
}
int wuji_gpu_words(const uint64_t *, const uint32_t *, uint32_t) { return ENOTSUP; }
int wuji_gpu_copy(uint32_t, uint32_t, uint32_t *) { return ENOTSUP; }

/* kern.wuji_typec and kern.wuji_dp sysctls (from wuji BootDiagExport.c). */
static int baldur_port_sysctl(struct sysctl_oid *, void *, int arg2, struct sysctl_req *req) {
    char text[768];
    if (!req->newptr) {
        const size_t n = arg2 ? wuji_dp_text(text, sizeof text) : wuji_typec_text(text, sizeof text);
        return SYSCTL_OUT(req, text, n);
    }
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (req->newlen < 1 || req->newlen > 2) return EINVAL;
    const int result = SYSCTL_IN(req, text, req->newlen);
    if (result || (req->newlen == 2 && text[1])) return result ? result : EINVAL;
    return arg2 ? wuji_dp_command(text[0] - '0') : wuji_typec_command(text[0] - '0');
}

static struct sysctl_oid g_typec_oid;
static struct sysctl_oid g_dp_oid;
static bool g_port_sysctls_reg = false;

void baldur_pmic_sysctls_init(void) {
    if (g_port_sysctls_reg) return;
    g_typec_oid.oid_parent = &sysctl__kern_children;
    g_typec_oid.oid_number = OID_AUTO;
    g_typec_oid.oid_kind = (int)(CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    g_typec_oid.oid_name = "wuji_typec";
    g_typec_oid.oid_arg2 = 0;
    g_typec_oid.oid_handler = baldur_port_sysctl;
    g_typec_oid.oid_fmt = "A";
    g_typec_oid.oid_descr = "";
    g_typec_oid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&g_typec_oid);

    g_dp_oid.oid_parent = &sysctl__kern_children;
    g_dp_oid.oid_number = OID_AUTO;
    g_dp_oid.oid_kind = (int)(CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    g_dp_oid.oid_name = "wuji_dp";
    g_dp_oid.oid_arg2 = 1;
    g_dp_oid.oid_handler = baldur_port_sysctl;
    g_dp_oid.oid_fmt = "A";
    g_dp_oid.oid_descr = "";
    g_dp_oid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&g_dp_oid);
    g_port_sysctls_reg = true;
}

}  // extern "C"
