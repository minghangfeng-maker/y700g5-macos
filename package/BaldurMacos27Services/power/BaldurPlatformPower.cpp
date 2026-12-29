// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P) PSCI Platform Power.
// Installs PE_halt_restart so `sudo shutdown -h now` / `sudo reboot` / GUI Shut Down
// & Restart cleanly quiesce speakers, blank backlight (on halt), sync UFS, and invoke
// PSCI SYSTEM_OFF (0x84000008) or SYSTEM_RESET (0x84000009) via SMC.
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <pexpert/pexpert.h>
#include <stdint.h>

extern "C" {
boolean_t preemption_enabled(void);
boolean_t ml_at_interrupt_context(void);
boolean_t ml_get_interrupts_enabled(void);
void wuji_audio_quiesce(void) __attribute__((weak_import));
void baldur_wifi_quiesce(void) __attribute__((weak_import));
void baldur_battery_quiesce(void) __attribute__((weak_import));
void baldur_backlight_sleep(bool dark) __attribute__((weak_import));
int native_ufs_store_sync(void) __attribute__((weak_import));
void baldur_platform_power_probe(void);
}

namespace {
constexpr uint32_t kPsciVersion     = 0x84000000u;
constexpr uint32_t kPsciFeatures    = 0x8400000au;
constexpr uint32_t kPsciSystemOff   = 0x84000008u;
constexpr uint32_t kPsciSystemReset = 0x84000009u;

bool gOffAvailable = false;
bool gResetAvailable = false;

uint64_t psciCall(uint32_t fid, uint64_t arg1 = 0) {
    register uint64_t x0 __asm__("x0") = fid;
    register uint64_t x1 __asm__("x1") = arg1;
    register uint64_t x2 __asm__("x2") = 0;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile(
        "smc #0"
        : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
        :
        : "memory", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
          "x12", "x13", "x14", "x15", "x16", "x17");
    return x0;
}

int platformHaltRestart(unsigned type) {
    const bool isHalt = (type == kPEHaltCPU || type == kPEUPSDelayHaltCPU);
    const bool isRestart = (type == kPERestartCPU);

    if (!isHalt && !isRestart) {
        return 0;
    }

    const bool canBlock = preemption_enabled() && !ml_at_interrupt_context() && ml_get_interrupts_enabled();
    printf("BALDUR Power: PE_halt_restart type=%u (%s) off=%u reset=%u canBlock=%u\n",
           type, isHalt ? "HALT" : "RESTART",
           gOffAvailable ? 1u : 0u, gResetAvailable ? 1u : 0u, canBlock ? 1u : 0u);

    if (canBlock) {
        if (wuji_audio_quiesce) {
            wuji_audio_quiesce();
        }
        if (baldur_wifi_quiesce) {
            baldur_wifi_quiesce();
        }
        if (baldur_battery_quiesce) {
            baldur_battery_quiesce();
        }
        if (isHalt && baldur_backlight_sleep) {
            baldur_backlight_sleep(true);
        }
        if (native_ufs_store_sync) {
            (void)native_ufs_store_sync();
        }
    }
    IODelay(50000);

    const uint32_t fid = isHalt ? kPsciSystemOff : kPsciSystemReset;
    const bool avail = isHalt ? gOffAvailable : gResetAvailable;
    if (!avail) {
        printf("BALDUR Power: PSCI 0x%x unavailable\n", fid);
        return -1;
    }

    const int64_t rc = (int64_t)psciCall(fid);
    printf("BALDUR Power: PSCI 0x%x unexpectedly returned %lld\n", fid, (long long)rc);
    return -1;
}
}  // namespace

extern "C" void baldur_platform_power_probe(void) {
    static volatile uint32_t gInstalled = 0;
    if (__atomic_exchange_n(&gInstalled, 1u, __ATOMIC_ACQ_REL)) return;

    unsigned enabled = 1u;
    (void)PE_parse_boot_argn("baldur-power", &enabled, sizeof(enabled));
    if (enabled == 0u) return;

    const uint32_t ver = (uint32_t)psciCall(kPsciVersion);
    gOffAvailable = ((int32_t)psciCall(kPsciFeatures, kPsciSystemOff) >= 0);
    gResetAvailable = ((int32_t)psciCall(kPsciFeatures, kPsciSystemReset) >= 0);

    int (*expected)(unsigned) = nullptr;
    int (*desired)(unsigned) = &platformHaltRestart;
    const bool swapped = __atomic_compare_exchange_n(
        &PE_halt_restart, &expected, desired,
        false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);

    printf("BALDUR Power: PSCI v%u.%u handler %s (off=%u reset=%u)\n",
           (ver >> 16) & 0xffffu, ver & 0xffffu,
           swapped ? "installed" : "retained",
           gOffAvailable ? 1u : 0u, gResetAvailable ? 1u : 0u);
}
