// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BALDUR (TB323FU / SM8850P) WCN7860 Bluetooth power & PMIC GPIO helper.
 *
 * Verified against upstream/tb323fu-linux/kernel/dts/baldur-wifi.dtsi:
 *   - Shared WCN7860 RPMh VRM rails + RF_CLK1 (C1A_E0): serialized via
 *     baldur_wcn_vote_rails() in BaldurWifiCore.c (shared g_wifi_rpmh_mtx).
 *   - alt-sleep-clk: pmk8850@0 (SPMI bus 0, SID 0) GPIO 3 (PPID 0x0ba, func1).
 *   - bt-enable-gpios: pmh0104_j_e1_gpios (SPMI bus 1, SID 9) GPIO 5 (PPID 0x98c,
 *     power-source=1, active-high).
 *
 * Every PMIC GPIO write is gated by a strict read-only PERPH_TYPE == 0x10 check
 * on BOTH the OBS (0x0c4c0000) and CHNLS (0x0c900000) SPMI v8 windows.
 */
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <stdint.h>
#include <string.h>

#include "BaldurBluetooth.h"

namespace {

constexpr uint64_t kSpmiCore       = 0x0c400000ULL;
constexpr uint64_t kSpmiChnlMap    = 0x0c403000ULL;
constexpr uint64_t kSpmiChnlOwner0 = 0x0c42a000ULL;
constexpr uint64_t kSpmiChnlOwner1 = 0x0c43b000ULL;
constexpr uint64_t kSpmiObs        = 0x0c4c0000ULL;
constexpr uint64_t kSpmiChnls      = 0x0c900000ULL;

constexpr uint32_t kSleepClkPpid   = 0x0bau; // pmk8850@0 gpio3 (spmi-0)
constexpr uint32_t kBtResetPpid    = 0x98cu; // pmh0104@9 gpio5 (spmi-1)

struct Win {
    IOMemoryMap *map = nullptr;
    volatile uint32_t *va = nullptr;
};

bool mapWin(Win &w, uint64_t base, uint64_t size) {
    IODeviceMemory *m = IODeviceMemory::withRange(base, size);
    w.map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

void unmapWin(Win &w) {
    if (w.map) w.map->release();
    w.map = nullptr;
    w.va = nullptr;
}

int spmiWait(volatile uint32_t *ch) {
    for (unsigned i = 0; i < 50000u; ++i) {
        uint32_t st = ch[0x08u / 4u];
        if (st & 1u) return (st & 0xeu) ? -2 : 0;
    }
    return -1;
}

int spmiWrite8(volatile uint32_t *chnBase, uint32_t stride, int apid, uint8_t reg, uint8_t val) {
    volatile uint32_t *ch = chnBase + (stride * (uint32_t)apid) / 4u;
    ch[0x10u / 4u] = val;
    ch[0x00u / 4u] = (0u << 27) | ((uint32_t)reg << 4); // EXT_WRITEL, bc=0 (1 byte)
    __asm__ volatile("dsb sy" ::: "memory");
    return spmiWait(ch);
}

int spmiRead8(volatile uint32_t *chnBase, uint32_t stride, int apid, uint8_t reg, uint8_t *out) {
    volatile uint32_t *ch = chnBase + (stride * (uint32_t)apid) / 4u;
    ch[0x00u / 4u] = (1u << 27) | ((uint32_t)reg << 4); // EXT_READL, bc=0 (1 byte)
    __asm__ volatile("dsb sy" ::: "memory");
    int rc = spmiWait(ch);
    if (!rc && out) *out = (uint8_t)(ch[0x18u / 4u] & 0xffu);
    return rc;
}

int enableSleepClkGpio() {
    Win core, chnlMap, chnlOwner0, chnls, obs;
    if (!mapWin(core, kSpmiCore, 0x3000) ||
        !mapWin(chnlMap, kSpmiChnlMap, 0x8000) ||
        !mapWin(chnlOwner0, kSpmiChnlOwner0, 0x4000)) {
        unmapWin(core); unmapWin(chnlMap); unmapWin(chnlOwner0);
        return -12;
    }
    const uint32_t ver = core.va[0];
    const uint32_t feat0 = core.va[1];
    const bool isV8 = (ver >= 0x80000000u);
    const uint32_t bus0Count = isV8 ? (feat0 & 0x1fffu) : 512u;

    int apid = -1, owner = -1;
    uint32_t rawMap = 0;
    for (uint32_t i = 0; i < bus0Count && i < 4096u; ++i) {
        uint32_t map = chnlMap.va[i];
        if (!map || (map & 0x1fffu) != kSleepClkPpid) continue;
        uint32_t ow = chnlOwner0.va[i] & 7u;
        if (apid < 0 || ow == 0u) {
            apid = (int)i;
            owner = (int)ow;
            rawMap = map;
        }
    }
    unmapWin(core); unmapWin(chnlMap); unmapWin(chnlOwner0);

    if (apid < 0 || owner != 0) {
        printf("[BALDUR-BT] pwr: sleep_clk 0x0ba not EE0 apid=%d ow=%d map=0x%x\n", apid, owner, rawMap);
        return -13;
    }
    if (!mapWin(chnls, kSpmiChnls, 0x400000) || !mapWin(obs, kSpmiObs, 0x400000)) {
        unmapWin(chnls); unmapWin(obs);
        return -12;
    }
    const uint32_t rwStride  = isV8 ? 0x200u : 0x1000u;
    const uint32_t obsStride = isV8 ? 0x20u  : 0x1000u;
    uint8_t obsType = 0, obsSub = 0, chnType = 0, chnSub = 0;
    int obsRc = spmiRead8(obs.va, obsStride, apid, 0x04u, &obsType);
    if (!obsRc) obsRc = spmiRead8(obs.va, obsStride, apid, 0x05u, &obsSub);
    int chnRc = spmiRead8(chnls.va, rwStride, apid, 0x04u, &chnType);
    if (!chnRc) chnRc = spmiRead8(chnls.va, rwStride, apid, 0x05u, &chnSub);
    if (obsRc != 0 || chnRc != 0 || obsType != 0x10u || chnType != 0x10u || obsSub != chnSub) {
        printf("[BALDUR-BT] pwr: sleep_clk 0x0ba SAFETY ABORT apid=%d obs(%d,%02x/%02x) chn(%d,%02x/%02x)\n",
               apid, obsRc, obsType, obsSub, chnRc, chnType, chnSub);
        unmapWin(obs); unmapWin(chnls);
        return -14;
    }

    int rc = spmiWrite8(chnls.va, rwStride, apid, 0x42u, 5u);       // bias-disable
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x41u, 0u);  // power-source=0
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x45u, 3u);  // CMOS high drive
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x40u, 1u);  // output
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x44u, 2u);  // func1 (alt-sleep-clk)
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x46u, 0x80u); // enable
    unmapWin(obs); unmapWin(chnls);
    printf("[BALDUR-BT] pwr: sleep_clk pmk8850 gpio3 apid=%d type=%02x/%02x rc=%d\n",
           apid, chnType, chnSub, rc);
    return rc;
}

int setBtResetGpio(bool high) {
    Win core, chnlMap, chnlOwner1, chnls, obs;
    if (!mapWin(core, kSpmiCore, 0x3000) ||
        !mapWin(chnlMap, kSpmiChnlMap, 0x8000) ||
        !mapWin(chnlOwner1, kSpmiChnlOwner1, 0x4000)) {
        unmapWin(core); unmapWin(chnlMap); unmapWin(chnlOwner1);
        return -12;
    }
    const uint32_t ver = core.va[0];
    const uint32_t feat0 = core.va[1], feat1 = core.va[2];
    const bool isV8 = (ver >= 0x80000000u);
    const uint32_t bus0Count = isV8 ? (feat0 & 0x1fffu) : 512u;
    const uint32_t bus1Count = isV8 ? (feat1 & 0x1fffu) : 0u;
    const uint32_t scanStart = isV8 ? bus0Count : 0u;
    const uint32_t scanEnd   = isV8 ? (bus0Count + bus1Count) : bus0Count;

    int apid = -1, owner = -1;
    uint32_t rawMap = 0, rawOwRel = 0;
    for (uint32_t i = scanStart; i < scanEnd && i < 8192u; ++i) {
        const uint32_t rel = i - scanStart;
        if (rel >= 4096u) break;
        uint32_t map = chnlMap.va[i];
        if (!map || (map & 0x1fffu) != kBtResetPpid) continue;
        uint32_t owRel = chnlOwner1.va[rel] & 7u;
        if (apid < 0 || owRel == 0u) {
            apid = (int)i;
            owner = (int)owRel;
            rawMap = map;
            rawOwRel = owRel;
        }
    }
    unmapWin(core); unmapWin(chnlMap); unmapWin(chnlOwner1);

    if (apid < 0 || owner != 0) {
        printf("[BALDUR-BT] pwr: bt_en 0x98c unavailable on spmi-1 [%u..%u) apid=%d map=0x%x owRel=%u\n",
               scanStart, scanEnd, apid, rawMap, rawOwRel);
        return -13;
    }
    if (!mapWin(chnls, kSpmiChnls, 0x400000) || !mapWin(obs, kSpmiObs, 0x400000)) {
        unmapWin(chnls); unmapWin(obs);
        return -12;
    }
    const uint32_t rwStride  = isV8 ? 0x200u : 0x1000u;
    const uint32_t obsStride = isV8 ? 0x20u  : 0x1000u;
    uint8_t obsType = 0, obsSub = 0, chnType = 0, chnSub = 0;
    int obsRc = spmiRead8(obs.va, obsStride, apid, 0x04u, &obsType);
    if (!obsRc) obsRc = spmiRead8(obs.va, obsStride, apid, 0x05u, &obsSub);
    int chnRc = spmiRead8(chnls.va, rwStride, apid, 0x04u, &chnType);
    if (!chnRc) chnRc = spmiRead8(chnls.va, rwStride, apid, 0x05u, &chnSub);
    if (obsRc != 0 || chnRc != 0 || obsType != 0x10u || chnType != 0x10u || obsSub != chnSub) {
        printf("[BALDUR-BT] pwr: bt_en SAFETY ABORT apid=%d obs(%d,%02x/%02x) chn(%d,%02x/%02x)\n",
               apid, obsRc, obsType, obsSub, chnRc, chnType, chnSub);
        unmapWin(obs); unmapWin(chnls);
        return -14;
    }

    int rc = spmiWrite8(chnls.va, rwStride, apid, 0x42u, 5u);                     // bias-disable
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x41u, 1u);                // power-source=1
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x45u, 3u);                // CMOS high drive
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x40u, 1u);                // output
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x44u, high ? 0x80u : 0u); // HIGH / LOW
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x46u, 0x80u);             // enable

    uint8_t postOut = 0, postSt = 0;
    (void)spmiRead8(obs.va, obsStride, apid, 0x44u, &postOut);
    (void)spmiRead8(obs.va, obsStride, apid, 0x08u, &postSt);
    unmapWin(obs); unmapWin(chnls);
    printf("[BALDUR-BT] pwr: bt_en(%d) pmh0104 gpio5 apid=%d type=%02x/%02x out=%02x st=%02x rc=%d\n",
           high ? 1 : 0, apid, chnType, chnSub, postOut, postSt, rc);
    return rc;
}

} // namespace

extern "C" int baldur_bt_power_prepare(void) {
    int railRc = baldur_wcn_vote_rails();
    if (railRc != 0) {
        printf("[BALDUR-BT] pwr: wcn rails failed rc=%d\n", railRc);
        return railRc;
    }
    int clkRc = enableSleepClkGpio();
    printf("[BALDUR-BT] pwr: wcn rails ok, sleep_clk(best-effort) rc=%d\n", clkRc);
    return 0;
}

extern "C" int baldur_bt_power_set_reset(bool high) {
    return setBtResetGpio(high);
}
