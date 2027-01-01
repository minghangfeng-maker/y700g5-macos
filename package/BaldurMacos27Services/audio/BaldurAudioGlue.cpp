// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) board stubs for optional wuji audio sub-modules
// not yet enabled (ADSP sensor hub). Mic (BaldurMic.c) and DP audio (WujiDpAudio.c) are live.
//
// Why ADSP sensors (WujiSns / WujiSensors, QMI 0x190 over IPCRTR + FastRPC) remain disabled:
//   1. TB323FU's ADSP FastRPC node is secure-only (/dev/fastrpc-adsp-secure) and its exact
//      compute-cb SMMU stream IDs, DSP IOVA stream index, and adsp*.jsn service-locator
//      domains have not been verified from TB323FU vendor DT (reusing TB324ZC/wuji SIDs
//      0x1005/0x1045 on the live apps SMMU 0x15000000 is unsafe without DT verification).
//   2. The ADSP sensor hub requires TB323FU's per-unit sensor registry archive
//      (dsp_a/adsp + vendor_a/etc/sensors + persist/sensors/registry + socinfo packed as
//      OPDSNSR2 sensors_registry.bin) which is not staged in BaldurAddonFw yet.
//   3. QcomQrtr + WujiSnsCore + WujiSensorsCore + a macOS rotation/HID sink are not yet
//      integrated into BaldurMacos27Services.
#include <stdbool.h>
#include <stdint.h>
#include <sys/errno.h>

#include "WujiSns.h"

extern "C" {

/* ADSP sensors (disabled on TB323FU until FastRPC DT SIDs + OPDSNSR2 registry are verified). */
int wuji_sns_channels(QcomGlink *) { return -1; }
void wuji_sns_serving(void) {}
void wuji_sns_service(QcomGlink *, int) {}
uint32_t wuji_sns_idle_ms(void) { return 250u; }
int wuji_sns_step(int *) { return ENOTSUP; }
int wuji_sns_command(int) { return ENOTSUP; }
int wuji_sns_sleep(uint32_t) { return ENOTSUP; }
int wuji_sns_still(void) { return 1; }
void wuji_sns_wake(void) {}
int wuji_sns_woke(void) { return -1; }

}  // extern "C"
