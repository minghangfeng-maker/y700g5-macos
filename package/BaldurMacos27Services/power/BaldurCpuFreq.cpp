// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P) Oryon V3 CPU Frequency Control
// via ARM SCMI Protocol 0x13 over qcom,pdp0@0x19980000 + pdp-sram@81f08000, plus TSENS
// thermal guard and read-only MDSS INTF hardware panel refresh probe.
//
// Hardware facts (SM8850P / Kaanapali):
//   - Cluster 0 (6x Oryon M cores cpu@0..500):   SCMI Perf Domain 0 (fast-channel 0x19980000)
//   - Cluster 1 (2x Oryon P cores cpu@10000..1): SCMI Perf Domain 1 (fast-channel 0x1a980000)
//   - pdp-sram@81f08000: pdp_rx @ +0x00, pdp_tx @ +0x100
//   - tsens1 @ 0x0c22a000 (12 sensors -> dom0), tsens3 @ 0x0c22c000 (4 sensors -> dom1)
//
// Ported directly from UniXNU-iceland/package/power/IcelandCpuFreqProbe.cpp.
// Boot args:
//   cpufreq=2 (default)  full dual-cluster DVFS + input/GPU boost + TSENS thermal guard
//   cpufreq=1            read-only probe only
//   cpufreq=0            disabled
//   cpufreq-cap=<MHz>    optional frequency cap
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
void baldur_cpufreq_probe(void);
void baldur_input_boost(uint32_t ms);
void baldur_gpu_input_boost(uint32_t ms) __attribute__((weak_import));
void baldur_gpu_activity_notify(uint32_t busyPct);
void baldur_cpu_telemetry(uint32_t out[8]);
uint32_t baldur_panel_hw_hz(void);
extern volatile int32_t native_battery_stats[16] __attribute__((weak_import));
extern void *processor_array[] __attribute__((weak_import));
extern void processor_cpu_load_info(void *processor, uint32_t ticks[4]) __attribute__((weak_import));
}

namespace {
volatile uint64_t gBootBoostUntilNs  = 0;
volatile uint64_t gInputBoostUntilNs = 0;
volatile uint64_t gGpuLightUntilNs   = 0;
volatile uint64_t gGpuHeavyUntilNs   = 0;
volatile int32_t  gSocMaxTempDeci    = 450;
volatile uint32_t gBoostWait         = 0;
volatile uint32_t gCpuWorkerReady    = 0;
volatile uint32_t gCpuLiveMHz[2]      = { 0u, 0u };
volatile uint32_t gCpuLiveMaxMHz[2]   = { 0u, 0u };
volatile uint32_t gCpuLiveUtilPct[2]  = { 0u, 0u };
volatile int32_t  gCpuLiveTempDeci[2] = { -1000, -1000 };
volatile uint32_t gPanelHwHz          = 0u;

uint64_t nowNs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

constexpr uint64_t kPdpSramBase   = 0x81f08000ULL;
constexpr uint64_t kPdpSramSize   = 0x1000ULL;
constexpr uint32_t kPdpTxShmemOff = 0x100u;
constexpr uint64_t kPdpTxMboxBase = 0x19980000ULL;
constexpr uint64_t kPdpTxMboxSize = 0x1000ULL;
constexpr uint32_t kTxMboxCmd0Off = 0x100u;
constexpr uint32_t kTxMboxCmdWord = 0x104u;

constexpr uint64_t kFcPageBase[2] = { 0x19980000ULL, 0x1a980000ULL };
constexpr uint32_t kFcCmdOff      = 0x118u;
constexpr uint32_t kFcDbOff       = 0x11cu;
constexpr uint32_t kFcDbSet       = 0xfu;

constexpr uint64_t kTsensBase[2]  = { 0x0c22a000ULL, 0x0c22c000ULL };
constexpr uint32_t kTsensCount[2] = { 12u, 4u };
constexpr int32_t  kHotDeci       = 800;   // 80.0 C
constexpr int32_t  kCoolDeci      = 720;   // 72.0 C
constexpr int32_t  kTooHotDeci    = 860;   // 86.0 C
constexpr int32_t  kEmergDeci     = 920;   // 92.0 C

// MDSS DPU 13.0 INTF1/INTF2 (DSI0/DSI1) read-only frame counter window
constexpr uint64_t kMdssIntf1Pa   = 0x09800000ULL + 0x18f000ULL;  // MDP(0x1000) + INTF_1(0x18e000)
constexpr uint32_t kIntfTimingEn  = 0x000u;
constexpr uint32_t kIntfVsyncPer0 = 0x00cu;
constexpr uint32_t kIntfFrameCnt  = 0x0acu;

constexpr uint8_t kProtoBase          = 0x10u;
constexpr uint8_t kProtoPerf          = 0x13u;
constexpr uint8_t kMsgVersion         = 0x00u;
constexpr uint8_t kMsgAttributes      = 0x01u;
constexpr uint8_t kPerfDomainAttrs    = 0x03u;
constexpr uint8_t kPerfDescribeLevels = 0x04u;
constexpr uint8_t kPerfLevelSet       = 0x07u;
constexpr uint8_t kPerfLevelGet       = 0x08u;

struct Win {
    IOMemoryMap *map = nullptr;
    uintptr_t va = 0;
};

bool mapWin(Win &w, uint64_t base, uint64_t size) {
    IODeviceMemory *m = IODeviceMemory::withRange(base, size);
    w.map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    w.va = w.map ? static_cast<uintptr_t>(w.map->getVirtualAddress()) : 0;
    return w.va != 0;
}

inline uint32_t rd32(uintptr_t addr) {
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(addr);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
inline void wr32(uintptr_t addr, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(addr) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

void probePanelHwRefresh() {
    Win intf;
    if (!mapWin(intf, kMdssIntf1Pa, 0x2000ULL)) return;
    for (unsigned idx = 0; idx < 2u; ++idx) {
        const uintptr_t base = intf.va + idx * 0x1000u;
        const uint32_t en = rd32(base + kIntfTimingEn);
        if (!(en & 1u)) continue;
        const uint32_t vper = rd32(base + kIntfVsyncPer0);
        const uint32_t f0 = rd32(base + kIntfFrameCnt);
        const uint64_t t0 = nowNs();
        IOSleep(500);
        const uint32_t f1 = rd32(base + kIntfFrameCnt);
        const uint64_t dtNs = nowNs() - t0;
        const uint32_t df = f1 - f0;
        uint32_t hz = 0;
        if (dtNs > 100000000ULL && df > 0u && df < 1000u) {
            hz = (uint32_t)(((uint64_t)df * 1000000000ULL + dtNs / 2ULL) / dtNs);
            __atomic_store_n(&gPanelHwHz, hz, __ATOMIC_RELEASE);
        }
        printf("BALDUR PanelHW: INTF_%u timing_en=0x%x vsync_per=0x%x frames=%u in %llums -> %u Hz\n",
               idx + 1u, en, vper, df, (unsigned long long)(dtNs / 1000000ULL), hz);
        break;
    }
    if (intf.map) intf.map->release();
}

struct ScmiCtx {
    Win sram, txMbox;
    uint32_t token = 1;
    bool use64Doorbell = false;
};

int scmiXfer(ScmiCtx &ctx, uint8_t proto, uint8_t msgId,
             const uint32_t *txWords, unsigned txCount,
             uint32_t *rxWords, unsigned maxRxWords, unsigned *outRxWords) {
    uintptr_t sh = ctx.sram.va + kPdpTxShmemOff;
    uint32_t st = rd32(sh + 0x04);
    if (st == 0xffffffffu) return -19;
    for (unsigned t = 0; t < 200 && !(st & 1u); ++t) {
        IODelay(100);
        st = rd32(sh + 0x04);
    }
    if (!(st & 1u)) return -110;

    uint32_t tok = (ctx.token++) & 0x3ffu;
    uint32_t hdr = (tok << 18) | ((uint32_t)proto << 10) | (uint32_t)msgId;

    wr32(sh + 0x10, 0u);
    wr32(sh + 0x14, 4u + txCount * 4u);
    wr32(sh + 0x18, hdr);
    for (unsigned i = 0; i < txCount; ++i) {
        wr32(sh + 0x1c + i * 4u, txWords[i]);
    }
    wr32(sh + 0x04, 0u);

    if (ctx.use64Doorbell) {
        wr32(ctx.txMbox.va + kTxMboxCmd0Off, 1u);
    }
    wr32(ctx.txMbox.va + kTxMboxCmdWord, 1u);

    bool done = false;
    for (unsigned t = 0; t < 500; ++t) {
        st = rd32(sh + 0x04);
        if (st & 1u) { done = true; break; }
        IODelay(100);
    }
    if (!done) return -110;
    if (st & 2u) return -5;

    uint32_t rlen = rd32(sh + 0x14);
    if (rlen < 8u || rlen > 0x64u) return -22;
    unsigned words = (rlen - 4u) / 4u;
    uint32_t status = rd32(sh + 0x1c);
    if (outRxWords) *outRxWords = words > 1 ? words - 1 : 0;
    for (unsigned i = 1; i < words && (i - 1) < maxRxWords; ++i) {
        rxWords[i - 1] = rd32(sh + 0x1c + i * 4u);
    }
    return (int32_t)status;
}

void cpufreqWorker(void *arg, wait_result_t) {
    thread_set_thread_name(current_thread(), "baldur cpufreq");
    const unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    unsigned capMHz = 0;
    (void)PE_parse_boot_argn("cpufreq-cap", &capMHz, sizeof(capMHz));
    IOSleep(1200);

    probePanelHwRefresh();

    ScmiCtx ctx;
    if (!mapWin(ctx.sram, kPdpSramBase, kPdpSramSize) ||
        !mapWin(ctx.txMbox, kPdpTxMboxBase, kPdpTxMboxSize)) {
        printf("BALDUR CpuFreq: MMIO map failed\n");
        thread_terminate(current_thread());
        return;
    }

    const uint32_t initSt = rd32(ctx.sram.va + kPdpTxShmemOff + 0x04);
    printf("BALDUR CpuFreq: SM8850P PDP-SCMI probe mode=%u cap=%uMHz shmem_st=0x%08x\n",
           mode, capMHz, initSt);

    uint32_t rx[20] = {};
    unsigned rxN = 0;
    int rc = scmiXfer(ctx, kProtoBase, kMsgVersion, nullptr, 0, rx, 20, &rxN);
    if (rc == -110) {
        ctx.use64Doorbell = true;
        wr32(ctx.sram.va + kPdpTxShmemOff + 0x04, 1u);
        rc = scmiXfer(ctx, kProtoBase, kMsgVersion, nullptr, 0, rx, 20, &rxN);
    }
    if (rc != 0) {
        printf("BALDUR CpuFreq: PDP-SCMI BASE_VERSION failed rc=%d (st=0x%08x)\n",
               rc, rd32(ctx.sram.va + kPdpTxShmemOff + 0x04));
        thread_terminate(current_thread());
        return;
    }
    const uint32_t baseVer = rxN >= 1 ? rx[0] : 0;

    uint32_t perfVer = 0, perfAttr = 0;
    rc = scmiXfer(ctx, kProtoPerf, kMsgVersion, nullptr, 0, rx, 20, &rxN);
    if (rc == 0 && rxN >= 1) perfVer = rx[0];
    rc = scmiXfer(ctx, kProtoPerf, kMsgAttributes, nullptr, 0, rx, 20, &rxN);
    if (rc == 0 && rxN >= 1) perfAttr = rx[0];
    const unsigned numDomains = perfAttr & 0xffffu;
    printf("BALDUR CpuFreq: PDP-SCMI ready base=0x%x perf=0x%x domains=%u\n",
           baseVer, perfVer, numDomains);

    Win fcWin[2], tsensWin[2];
    fcWin[0].va = ctx.txMbox.va;
    (void)mapWin(fcWin[1], kFcPageBase[1], 0x1000ULL);
    (void)mapWin(tsensWin[0], kTsensBase[0], 0x1000ULL);
    (void)mapWin(tsensWin[1], kTsensBase[1], 0x1000ULL);

    auto fcSetLevel = [&](unsigned d, uint32_t lvl) -> bool {
        if (d >= 2u || !fcWin[d].va) return false;
        wr32(fcWin[d].va + kFcCmdOff, lvl);
        wr32(fcWin[d].va + kFcDbOff, kFcDbSet);
        return true;
    };

    auto readDomainTempDeci = [&](unsigned d) -> int32_t {
        if (d >= 2u || !tsensWin[d].va) return -1000;
        int32_t hottest = -1000;
        for (uint32_t i = 0; i < kTsensCount[d]; ++i) {
            uint32_t v = rd32(tsensWin[d].va + 0xa0u + 4u * i);
            if (!(v & (1u << 21))) continue;
            int32_t deci = (int32_t)((v & 0xfffu) << 20) >> 20;
            if (deci > hottest) hottest = deci;
        }
        return hottest;
    };

    uint32_t domTarget[2] = { 0, 0 };
    uint32_t domCur[2] = { 0, 0 };
    uint32_t domSustPerf[2] = { 0, 0 };
    uint32_t domSustKHz[2] = { 0, 0 };

    const unsigned scanDomains = numDomains > 2u ? 2u : numDomains;
    for (unsigned d = 0; d < scanDomains; ++d) {
        uint32_t domArg = d;
        char domName[17] = {};
        uint32_t domFlags = 0, domSustainedKHz = 0, domSustainedPerf = 0, domMult = 0;
        if (scmiXfer(ctx, kProtoPerf, kPerfDomainAttrs, &domArg, 1, rx, 20, &rxN) == 0 && rxN >= 5) {
            domFlags = rx[0];
            domSustainedKHz = rx[2];
            domSustainedPerf = rx[3];
            memcpy(domName, &rx[4], 16);
            domName[16] = 0;
            if (rxN >= 9) domMult = rx[8];
        }
        domSustPerf[d] = domSustainedPerf;
        domSustKHz[d] = domSustainedKHz;

        uint32_t curLevel = 0;
        if (scmiXfer(ctx, kProtoPerf, kPerfLevelGet, &domArg, 1, rx, 20, &rxN) == 0 && rxN >= 1) {
            curLevel = rx[0];
        }

        auto toMHz = [&](uint32_t pv) -> uint32_t {
            if (domSustainedPerf && domSustainedKHz)
                return (uint32_t)((uint64_t)pv * domSustainedKHz / ((uint64_t)domSustainedPerf * 1000ULL));
            return pv > 10000u ? pv / 1000u : pv;
        };

        uint32_t bestPerf = domSustainedPerf;
        if (capMHz && domSustainedPerf && domSustainedKHz) {
            uint64_t capped = ((uint64_t)capMHz * 1000ULL * domSustainedPerf) / domSustainedKHz;
            if (capped < 1ULL) capped = 1ULL;
            if (capped < bestPerf) bestPerf = (uint32_t)capped;
        }
        domTarget[d] = bestPerf;
        domCur[d] = curLevel;

        printf("BALDUR CpuFreq: dom%u '%s' flags=0x%x sust=%uMHz(%u) mult=%u cur=%u(%uMHz) target=%u(%uMHz)\n",
               d, domName, domFlags, domSustainedKHz / 1000u, domSustainedPerf, domMult,
               curLevel, toMHz(curLevel), bestPerf, toMHz(bestPerf));

        if (mode >= 2u && bestPerf > 0u && bestPerf != curLevel) {
            bool usedFc = fcSetLevel(d, bestPerf);
            int setRc = 0;
            if (!usedFc) {
                uint32_t setArgs[2] = { d, bestPerf };
                setRc = scmiXfer(ctx, kProtoPerf, kPerfLevelSet, setArgs, 2, rx, 20, &rxN);
            }
            IOSleep(20);
            uint32_t afterLevel = 0;
            (void)scmiXfer(ctx, kProtoPerf, kPerfLevelGet, &domArg, 1, rx, 20, &rxN);
            if (rxN >= 1) afterLevel = rx[0];
            domCur[d] = afterLevel ? afterLevel : bestPerf;
            const int32_t td = readDomainTempDeci(d);
            printf("BALDUR CpuFreq: dom%u %s=%u(%uMHz) rc=%d -> now=%u(%uMHz) t=%d.%dC\n",
                   d, usedFc ? "fc_set" : "set", bestPerf, toMHz(bestPerf), setRc,
                   afterLevel, toMHz(afterLevel), td / 10, (td < 0 ? -td : td) % 10);
        }
    }

    if (mode >= 2u && (tsensWin[0].va || tsensWin[1].va) && (domTarget[0] || domTarget[1])) {
        auto domMHz = [&](unsigned d, uint32_t pv) -> uint32_t {
            if (domSustPerf[d] && domSustKHz[d])
                return (uint32_t)((uint64_t)pv * domSustKHz[d] / ((uint64_t)domSustPerf[d] * 1000ULL));
            return pv;
        };
        auto pctLvl = [&](unsigned d, uint32_t pct) -> uint32_t {
            uint32_t v = (domTarget[d] * pct + 50u) / 100u;
            if (v < 1u) v = 1u;
            if (v > domTarget[d]) v = domTarget[d];
            return v;
        };

        uint32_t thermalCap[2] = { domTarget[0], domTarget[1] };
        uint32_t idleLvl[2] = { 1u, 1u };
        uint32_t floorLvl[2] = {
            domTarget[0] > 19u ? 19u : 8u,
            domTarget[1] > 17u ? 17u : 8u,
        };
        const uint32_t severeFloorLvl[2] = {
            domTarget[0] > 15u ? 15u : 6u,
            domTarget[1] > 13u ? 13u : 5u,
        };
        const uint32_t inputFloor[2]    = { pctLvl(0, 78u), pctLvl(1, 65u) };
        const uint32_t gpuLightFloor[2] = { pctLvl(0, 62u), pctLvl(1, 40u) };
        const uint32_t gpuHeavyFloor[2] = { pctLvl(0, 82u), pctLvl(1, 78u) };
        const uint32_t bootCapLvl[2]    = { pctLvl(0, 82u), pctLvl(1, 74u) };
        bool throttled[2] = { false, false };
        uint32_t downHold[2] = { 0, 0 };
        uint32_t lastUtil[2] = { 0, 0 };
        uint64_t hotHoldUntilNs[2] = { 0, 0 };

        const bool hasCpuLoad = (&processor_array != nullptr) && (&processor_cpu_load_info != nullptr);
        uint32_t prevBusy[8] = {};
        uint32_t prevTotal[8] = {};
        bool loadPrimed = false;

        auto sampleClusterUtil = [&](uint32_t outUtil[2]) -> bool {
            outUtil[0] = lastUtil[0];
            outUtil[1] = lastUtil[1];
            if (!hasCpuLoad) return false;
            uint32_t sumUtil[2] = { 0u, 0u };
            uint32_t cnt[2] = { 0u, 0u };
            uint32_t maxU[2] = { 0u, 0u };
            uint32_t curBusy[8] = {};
            uint32_t curTotal[8] = {};
            uint32_t maxDeltaTot = 0u;
            for (unsigned cpu = 0; cpu < 8u; ++cpu) {
                void *proc = processor_array[cpu];
                if (!proc) continue;
                uint32_t ticks[4] = {};
                processor_cpu_load_info(proc, ticks);
                curBusy[cpu] = ticks[0] + ticks[1] + ticks[3];
                curTotal[cpu] = curBusy[cpu] + ticks[2];
                if (loadPrimed) {
                    const uint32_t dTot = curTotal[cpu] - prevTotal[cpu];
                    if (dTot > maxDeltaTot) maxDeltaTot = dTot;
                }
            }
            if (!loadPrimed) {
                for (unsigned cpu = 0; cpu < 8u; ++cpu) {
                    prevBusy[cpu] = curBusy[cpu];
                    prevTotal[cpu] = curTotal[cpu];
                }
                loadPrimed = true;
                return false;
            }
            if (maxDeltaTot < 4u) return true;
            bool anyValid = false;
            for (unsigned cpu = 0; cpu < 8u; ++cpu) {
                if (!processor_array[cpu]) continue;
                const uint32_t dBusy = curBusy[cpu] - prevBusy[cpu];
                const uint32_t dTot = curTotal[cpu] - prevTotal[cpu];
                prevBusy[cpu] = curBusy[cpu];
                prevTotal[cpu] = curTotal[cpu];
                if (dTot > 0u) {
                    uint32_t u = (dBusy * 100u) / dTot;
                    if (u > 100u) u = 100u;
                    const unsigned cl = (cpu < 6u) ? 0u : 1u;
                    sumUtil[cl] += u;
                    cnt[cl] += 1u;
                    if (u > maxU[cl]) maxU[cl] = u;
                    anyValid = true;
                }
            }
            for (unsigned cl = 0; cl < 2u; ++cl) {
                const uint32_t avg = cnt[cl] ? (sumUtil[cl] / cnt[cl]) : 0u;
                /* With AppleSMC eliminating PerfPowerServices spin, keep P-cores snappy for foreground bursts
                 * while gently dampening isolated background blips across the 6-core M cluster. */
                if (cl == 1u && maxU[cl] >= 35u) outUtil[cl] = maxU[cl];
                else if (maxU[cl] >= 35u) outUtil[cl] = (avg + maxU[cl] * 3u) / 4u;
                else if (maxU[cl] >= 20u) outUtil[cl] = (avg + maxU[cl] * 2u) / 3u;
                else outUtil[cl] = (avg * 2u + maxU[cl]) / 3u;
            }
            return anyValid;
        };

        uint64_t lastTsensNs = 0;
        uint64_t lastThermalUpNs = 0;
        uint64_t lastLogNs = 0;
        __atomic_store_n(&gBootBoostUntilNs, nowNs() + 12000000000ULL, __ATOMIC_RELEASE);
        for (unsigned d = 0; d < scanDomains; ++d) {
            __atomic_store_n(&gCpuLiveMaxMHz[d], domMHz(d, domTarget[d]), __ATOMIC_RELEASE);
            __atomic_store_n(&gCpuLiveMHz[d], domMHz(d, domCur[d]), __ATOMIC_RELEASE);
        }
        printf("BALDUR CpuFreq: dual-cluster DVFS active (load=%d d0_max=%uMHz d1_max=%uMHz panel=%uHz)\n",
               hasCpuLoad ? 1 : 0, domMHz(0, domTarget[0]), domMHz(1, domTarget[1]),
               __atomic_load_n(&gPanelHwHz, __ATOMIC_ACQUIRE));
        __atomic_store_n(&gCpuWorkerReady, 1u, __ATOMIC_RELEASE);

        for (;;) {
            const uint64_t now0 = nowNs();
            const bool anyBoost0 =
                (now0 < __atomic_load_n(&gBootBoostUntilNs, __ATOMIC_ACQUIRE)) ||
                (now0 < __atomic_load_n(&gInputBoostUntilNs, __ATOMIC_ACQUIRE)) ||
                (now0 < __atomic_load_n(&gGpuLightUntilNs, __ATOMIC_ACQUIRE)) ||
                (now0 < __atomic_load_n(&gGpuHeavyUntilNs, __ATOMIC_ACQUIRE));
            const bool atIdle = !anyBoost0 &&
                                (domCur[0] <= idleLvl[0]) && (domCur[1] <= idleLvl[1]) &&
                                (lastUtil[0] < 10u) && (lastUtil[1] < 10u);
            uint64_t deadline = 0;
            clock_interval_to_deadline(atIdle ? 150 : 25, NSEC_PER_MSEC, &deadline);
            (void)assert_wait_deadline(event_t(&gBoostWait), THREAD_UNINT, deadline);
            thread_block(THREAD_CONTINUE_NULL);

            const uint64_t tNs = nowNs();
            const bool bootBoost  = (tNs < __atomic_load_n(&gBootBoostUntilNs, __ATOMIC_ACQUIRE));
            const bool inputBoost = (tNs < __atomic_load_n(&gInputBoostUntilNs, __ATOMIC_ACQUIRE));
            const bool gpuLight   = (tNs < __atomic_load_n(&gGpuLightUntilNs, __ATOMIC_ACQUIRE));
            const bool gpuHeavy   = (tNs < __atomic_load_n(&gGpuHeavyUntilNs, __ATOMIC_ACQUIRE));

            uint32_t util[2] = { 0u, 0u };
            const bool utilOk = sampleClusterUtil(util);
            if (utilOk) {
                lastUtil[0] = util[0];
                lastUtil[1] = util[1];
                __atomic_store_n(&gCpuLiveUtilPct[0], util[0], __ATOMIC_RELEASE);
                __atomic_store_n(&gCpuLiveUtilPct[1], util[1], __ATOMIC_RELEASE);
            }

            if (lastTsensNs == 0 || (tNs - lastTsensNs) >= 200000000ULL) {
                lastTsensNs = tNs;
                const bool allowClimb = (lastThermalUpNs == 0 || (tNs - lastThermalUpNs) >= 1000000000ULL);
                if (allowClimb) lastThermalUpNs = tNs;
                int32_t temp[2] = { readDomainTempDeci(0), readDomainTempDeci(1) };
                if (temp[0] > -1000) __atomic_store_n(&gCpuLiveTempDeci[0], temp[0], __ATOMIC_RELEASE);
                if (temp[1] > -1000) __atomic_store_n(&gCpuLiveTempDeci[1], temp[1], __ATOMIC_RELEASE);
                int32_t maxT = (temp[0] > temp[1]) ? temp[0] : temp[1];
                if (maxT > -1000) __atomic_store_n(&gSocMaxTempDeci, maxT, __ATOMIC_RELEASE);

                static uint32_t badTsensStreak[2] = { 0u, 0u };
                for (unsigned d = 0; d < scanDomains; ++d) {
                    if (!domTarget[d]) continue;
                    uint32_t cap = thermalCap[d];
                    if (temp[d] <= -1000) {
                        /* Conservative fail-safe if TSENS reads invalid repeatedly. */
                        if (++badTsensStreak[d] >= 5u && cap > floorLvl[d]) {
                            cap = floorLvl[d];
                            thermalCap[d] = cap;
                            throttled[d] = true;
                            printf("BALDUR CpuFreq: dom%u TSENS invalid x%u -> conservative cap=%u(%uMHz)\n",
                                   d, badTsensStreak[d], cap, domMHz(d, cap));
                        }
                        continue;
                    }
                    badTsensStreak[d] = 0u;
                    const uint32_t severeFloor = severeFloorLvl[d];
                    const bool holdActive = (tNs < hotHoldUntilNs[d]);
                    if (temp[d] >= kEmergDeci) {
                        const uint32_t emergMin = (d == 0u) ? 12u : 10u;
                        hotHoldUntilNs[d] = tNs + 10000000000ULL;
                        if (cap > emergMin) cap = emergMin;
                    } else if (temp[d] >= kTooHotDeci) {
                        hotHoldUntilNs[d] = tNs + 10000000000ULL;
                        if (cap > severeFloor) {
                            cap = (cap > severeFloor + 4u) ? (cap - 4u) : severeFloor;
                        } else if (allowClimb && cap < severeFloor) {
                            cap = cap + 1u;
                        }
                    } else if (temp[d] >= kHotDeci) {
                        if (cap > floorLvl[d]) {
                            cap = (cap > floorLvl[d] + 2u) ? (cap - 2u) : floorLvl[d];
                        } else if (allowClimb && cap < floorLvl[d]) {
                            cap = cap + 1u;
                        }
                    } else if (allowClimb && temp[d] <= kCoolDeci && cap < domTarget[d]) {
                        const uint32_t maxRecov = holdActive ? floorLvl[d] : domTarget[d];
                        if (cap < maxRecov) {
                            cap = (cap + 1u <= maxRecov) ? (cap + 1u) : maxRecov;
                        }
                    }
                    if (cap != thermalCap[d]) {
                        thermalCap[d] = cap;
                        bool nowThrot = (cap < domTarget[d]);
                        if (nowThrot != throttled[d] || temp[d] >= kTooHotDeci) {
                            throttled[d] = nowThrot;
                            printf("BALDUR CpuFreq: thermal dom%u t=%d.%dC -> cap=%u(%uMHz)\n",
                                   d, temp[d] / 10, (temp[d] < 0 ? -temp[d] : temp[d]) % 10,
                                   cap, domMHz(d, cap));
                        }
                    }
                }
                if ((tNs - lastLogNs) >= 30000000000ULL) {
                    lastLogNs = tNs;
                    printf("BALDUR CpuFreq: live d0=%u/%uMHz(%u%%,%d.%dC) d1=%u/%uMHz(%u%%,%d.%dC) boost=%d%d%d panel=%uHz\n",
                           domMHz(0, domCur[0]), domMHz(0, thermalCap[0]), lastUtil[0],
                           temp[0] / 10, (temp[0] < 0 ? -temp[0] : temp[0]) % 10,
                           domMHz(1, domCur[1]), domMHz(1, thermalCap[1]), lastUtil[1],
                           temp[1] / 10, (temp[1] < 0 ? -temp[1] : temp[1]) % 10,
                           inputBoost ? 1 : 0, gpuLight ? 1 : 0, gpuHeavy ? 1 : 0,
                           __atomic_load_n(&gPanelHwHz, __ATOMIC_ACQUIRE));
                }
            }

            for (unsigned d = 0; d < scanDomains; ++d) {
                if (!domTarget[d]) continue;
                uint32_t effCap = thermalCap[d];
                if (bootBoost && bootCapLvl[d] < effCap) effCap = bootCapLvl[d];
                uint32_t floor = idleLvl[d];
                if (bootBoost) {
                    floor = effCap;
                } else {
                    if (inputBoost && inputFloor[d] > floor) floor = inputFloor[d];
                    if (gpuLight && gpuLightFloor[d] > floor) floor = gpuLightFloor[d];
                    if (gpuHeavy && gpuHeavyFloor[d] > floor) floor = gpuHeavyFloor[d];
                }
                if (floor > effCap) floor = effCap;

                uint32_t want = floor;
                const uint32_t curUtil = utilOk ? util[d] : 0u;
                if (utilOk) {
                    const uint32_t maxBoostThresh = (d == 1u) ? 70u : 65u;
                    if (curUtil >= maxBoostThresh) {
                        want = effCap;
                        downHold[d] = 0u;
                    } else if (curUtil >= 12u) {
                        const uint32_t rampBase = pctLvl(d, 40u);
                        uint32_t base = (domCur[d] > rampBase) ? domCur[d] : rampBase;
                        uint32_t need = (base * curUtil + 49u) / 50u;
                        if (need < idleLvl[d]) need = idleLvl[d];
                        if (need > effCap) need = effCap;
                        if (need > want) want = need;
                    }
                } else if (inputBoost || gpuLight || gpuHeavy) {
                    want = effCap;
                }

                if (want > effCap) want = effCap;
                if (domCur[d] > effCap) {
                    /* Thermal or boot cap breach: drop immediately, never delay behind downHold. */
                    want = effCap;
                    downHold[d] = 0u;
                } else if (want < domCur[d]) {
                    const bool trulyIdle = (!bootBoost && !inputBoost && !gpuHeavy && curUtil < 12u);
                    const uint32_t holdNeed = trulyIdle ? 1u : 2u;
                    if (++downHold[d] < holdNeed) {
                        want = domCur[d];
                    } else {
                        downHold[d] = 0u;
                        const uint32_t diff = domCur[d] - want;
                        uint32_t step = trulyIdle ? (diff > 8u ? 8u : diff) : (diff > 4u ? 2u : 1u);
                        want = (domCur[d] > want + step) ? (domCur[d] - step) : want;
                    }
                } else {
                    downHold[d] = 0u;
                }
                /* Final safety invariant: no smoothing branch may ever exceed active cap. */
                if (want > effCap) want = effCap;

                if (want != domCur[d]) {
                    if (fcSetLevel(d, want)) domCur[d] = want;
                }
                __atomic_store_n(&gCpuLiveMHz[d], domMHz(d, domCur[d]), __ATOMIC_RELEASE);
            }
        }
    }

    thread_terminate(current_thread());
}
}  // namespace

extern "C" uint32_t baldur_panel_hw_hz(void) {
    return __atomic_load_n(&gPanelHwHz, __ATOMIC_ACQUIRE);
}

extern "C" void baldur_cpu_telemetry(uint32_t out[8]) {
    if (!out) return;
    out[0] = __atomic_load_n(&gCpuLiveMHz[0], __ATOMIC_ACQUIRE);
    out[1] = __atomic_load_n(&gCpuLiveMaxMHz[0], __ATOMIC_ACQUIRE);
    out[2] = __atomic_load_n(&gCpuLiveUtilPct[0], __ATOMIC_ACQUIRE);
    out[3] = (uint32_t)__atomic_load_n(&gCpuLiveTempDeci[0], __ATOMIC_ACQUIRE);
    out[4] = __atomic_load_n(&gCpuLiveMHz[1], __ATOMIC_ACQUIRE);
    out[5] = __atomic_load_n(&gCpuLiveMaxMHz[1], __ATOMIC_ACQUIRE);
    out[6] = __atomic_load_n(&gCpuLiveUtilPct[1], __ATOMIC_ACQUIRE);
    out[7] = (uint32_t)__atomic_load_n(&gCpuLiveTempDeci[1], __ATOMIC_ACQUIRE);
}

extern "C" void baldur_input_boost(uint32_t ms) {
    const uint64_t now = nowNs();
    const uint64_t until = now + (uint64_t)ms * 1000000ULL;
    uint64_t prev = __atomic_load_n(&gInputBoostUntilNs, __ATOMIC_RELAXED);
    if (until > prev) {
        __atomic_store_n(&gInputBoostUntilNs, until, __ATOMIC_RELEASE);
        if (now >= prev) {
            thread_wakeup(event_t(&gBoostWait));
        }
    }
    if (baldur_gpu_input_boost) {
        baldur_gpu_input_boost(ms > 200u ? 200u : ms);
    }
}

extern "C" void baldur_gpu_activity_notify(uint32_t busyPct) {
    if (busyPct >= 55u) {
        const uint64_t until = nowNs() + 220000000ULL;
        uint64_t prev = __atomic_load_n(&gGpuHeavyUntilNs, __ATOMIC_RELAXED);
        if (until > prev) {
            __atomic_store_n(&gGpuHeavyUntilNs, until, __ATOMIC_RELEASE);
            if (nowNs() >= prev) thread_wakeup(event_t(&gBoostWait));
        }
    } else if (busyPct >= 25u) {
        const uint64_t until = nowNs() + 180000000ULL;
        uint64_t prev = __atomic_load_n(&gGpuLightUntilNs, __ATOMIC_RELAXED);
        if (until > prev) {
            __atomic_store_n(&gGpuLightUntilNs, until, __ATOMIC_RELEASE);
            if (nowNs() >= prev) thread_wakeup(event_t(&gBoostWait));
        }
    }
}

extern "C" void baldur_cpufreq_probe(void) {
    static volatile uint32_t gStarted = 0;
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL)) return;

    unsigned mode = 2u;  // Default ON: SM8850P dual-cluster DVFS + thermal guard
    (void)PE_parse_boot_argn("cpufreq", &mode, sizeof(mode));
    if (mode == 0u) return;

    thread_t th = nullptr;
    if (kernel_thread_start(cpufreqWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)), &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}
