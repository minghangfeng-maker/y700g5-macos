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
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>

#include "BaldurStillScreen.h"

SYSCTL_DECL(_kern);

extern "C" {
void baldur_cpufreq_probe(void);
void baldur_input_boost(uint32_t ms);
void baldur_gpu_input_boost(uint32_t ms) __attribute__((weak_import));
void baldur_gpu_activity_notify(uint32_t busyPct);
bool baldur_backlight_is_dark(void) __attribute__((weak_import));
bool baldur_ext_display_active(void) __attribute__((weak_import));
void baldur_cpu_telemetry(uint32_t out[8]);
uint32_t baldur_panel_hw_hz(void);
extern volatile int32_t native_battery_stats[16] __attribute__((weak_import));
extern void *processor_array[] __attribute__((weak_import));
extern void processor_cpu_load_info(void *processor, uint32_t ticks[4]) __attribute__((weak_import));
int baldur_sched_bg_mcore(int enable) __attribute__((weak_import));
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
volatile uint32_t gPowerProfile       = 0u;  // 0=balanced (default), 1=performance, 2=powersave
volatile int32_t gBgMcoreActive = -1;  // -1 unavailable, 0 unrestricted, 1 prefer idle M cores
volatile uint32_t gCpuDiagStage       = 0u;
volatile int32_t  gCpuDiagRc          = 0;
volatile uint32_t gCpuDiagPerfVer     = 0u;
volatile uint32_t gCpuDiagFlags[2]    = { 0u, 0u };
volatile uint32_t gCpuDiagOpps[2]     = { 0u, 0u };
volatile uint32_t gCpuStillActive     = 0u;

struct CpuTelemetrySnapshot {
    uint32_t seq;
    uint32_t ready;
    uint32_t mhz[2];
    uint32_t maxMHz[2];
    uint32_t utilPct[2];
    int32_t  tempDeci[2];
    uint32_t profile;
    uint32_t panelHz;
};
IOSimpleLock *gCpuSnapLock = nullptr;
CpuTelemetrySnapshot gCpuSnap = {
    0u, 0u, { 0u, 0u }, { 0u, 0u }, { 0u, 0u }, { -1000, -1000 }, 0u, 0u
};

void publishCpuSnap(uint32_t ready, const uint32_t mhz[2], const uint32_t maxMHz[2],
                    const uint32_t util[2], const int32_t tempDeci[2],
                    uint32_t panelHz) {
    if (!gCpuSnapLock) return;
    IOSimpleLockLock(gCpuSnapLock);
    gCpuSnap.seq++;
    gCpuSnap.ready = ready;
    gCpuSnap.mhz[0] = mhz[0];
    gCpuSnap.mhz[1] = mhz[1];
    gCpuSnap.maxMHz[0] = maxMHz[0];
    gCpuSnap.maxMHz[1] = maxMHz[1];
    gCpuSnap.utilPct[0] = util[0];
    gCpuSnap.utilPct[1] = util[1];
    gCpuSnap.tempDeci[0] = tempDeci[0];
    gCpuSnap.tempDeci[1] = tempDeci[1];
    gCpuSnap.profile = __atomic_load_n(&gPowerProfile, __ATOMIC_ACQUIRE);
    gCpuSnap.panelHz = panelHz;
    IOSimpleLockUnlock(gCpuSnapLock);
}

CpuTelemetrySnapshot readCpuSnap() {
    CpuTelemetrySnapshot snap = {
        0u, 0u, { 0u, 0u }, { 0u, 0u }, { 0u, 0u }, { -1000, -1000 }, 0u, 0u
    };
    if (gCpuSnapLock) {
        IOSimpleLockLock(gCpuSnapLock);
        snap = gCpuSnap;
        IOSimpleLockUnlock(gCpuSnapLock);
    } else {
        snap.ready = __atomic_load_n(&gCpuWorkerReady, __ATOMIC_ACQUIRE);
        snap.profile = __atomic_load_n(&gPowerProfile, __ATOMIC_ACQUIRE);
        snap.panelHz = __atomic_load_n(&gPanelHwHz, __ATOMIC_ACQUIRE);
    }
    return snap;
}

constexpr uint32_t kProfileBalanced    = 0u;
constexpr uint32_t kProfilePerformance = 1u;
constexpr uint32_t kProfilePowersave   = 2u;

// BEGIN_BALDUR_CPUFREQ_PURE_HELPERS
constexpr uint32_t kDefaultBootBoostMs = 4000u;
constexpr uint32_t kMaxBootBoostMs     = 30000u;
constexpr unsigned kMaxDescribePages   = 64u;
constexpr unsigned kMaxDescribeRxWords = 24u;
constexpr unsigned kMaxOpps            = 64u;
constexpr uint32_t kScmiPerfV2         = 0x20000u;
constexpr uint32_t kScmiPerfV4         = 0x40000u;
constexpr uint32_t kScmiDomFlagIndexed = (1u << 25);
constexpr uint32_t kScmiHdrMatchMask   = 0x0fffffffu;  // token[27:18] | proto[17:10] | type[9:8] | msgId[7:0]
constexpr uint64_t kMaxSaneOppKHz      = 10000000ULL;  // 10 GHz upper sanity bound
constexpr uint32_t kMaxIndexedLevel    = 0xFFFFu;      // sanity bound for v4 level_index
constexpr int32_t  kTsensMinValidDeci  = -400;         // -40.0 C lower physical sanity bound
constexpr int32_t  kTsensMaxValidDeci  = 1500;         // 150.0 C upper physical sanity bound
constexpr int32_t  kTsensInvalidDeci   = -1000;
constexpr int32_t  kHotDeci            = 800;   // 80.0 C
constexpr int32_t  kCoolDeci           = 720;   // 72.0 C
constexpr int32_t  kTooHotDeci         = 860;   // 86.0 C
constexpr int32_t  kEmergDeci          = 920;   // 92.0 C

inline bool decodeTsensRawDeci(uint32_t raw, int32_t *outDeci) {
    if (raw == 0u || raw == 0xffffffffu) return false;
    if ((raw & (1u << 21)) == 0u) return false;
    const int32_t deci = (int32_t)((raw & 0xfffu) << 20) >> 20;
    if (deci < kTsensMinValidDeci || deci > kTsensMaxValidDeci) return false;
    if (outDeci) *outDeci = deci;
    return true;
}

inline bool isPerfVersionSupportedForWrite(uint32_t perfVer, uint32_t domFlags) {
    if (perfVer < kScmiPerfV2) return false;
    if (perfVer < kScmiPerfV4 && (domFlags & kScmiDomFlagIndexed) != 0u) return false;
    return true;
}

inline uint32_t clampBootBoostMs(uint32_t ms) {
    return (ms > kMaxBootBoostMs) ? kMaxBootBoostMs : ms;
}

inline uint32_t computePollIntervalMs(bool atIdle, uint32_t profile) {
    if (atIdle) return 150u;
    if (profile == kProfilePerformance) return 12u;
    if (profile == kProfilePowersave) return 25u;
    return 16u;
}

inline uint32_t computePctLevel(uint32_t target, uint32_t pct) {
    if (target == 0u) return 0u;
    uint64_t v = ((uint64_t)target * (uint64_t)pct + 50ULL) / 100ULL;
    if (v < 1ULL) v = 1ULL;
    if (v > (uint64_t)target) v = (uint64_t)target;
    return (uint32_t)v;
}

inline uint32_t computeEffectiveCap(uint32_t thermalCap, uint32_t profile, bool bootBoost,
                                    uint32_t saveCap, uint32_t bootCap,
                                    uint32_t domTarget = UINT32_MAX) {
    uint32_t effCap = thermalCap;
    if (effCap > domTarget) effCap = domTarget;
    if (profile == kProfilePowersave && saveCap < effCap) effCap = saveCap;
    if (bootBoost && profile != kProfilePerformance && bootCap < effCap) effCap = bootCap;
    if (effCap > domTarget) effCap = domTarget;
    return effCap;
}

inline uint32_t computeDomainFloor(unsigned d, uint32_t profile, uint32_t curUtil,
                                   uint32_t idleLvl, uint32_t effCap,
                                   bool bootBoost, bool inputBoost, bool gpuLight, bool gpuHeavy,
                                   uint32_t perfMinFl, uint32_t balPMinFl,
                                   uint32_t inFl, uint32_t glFl, uint32_t ghFl) {
    uint32_t floor = idleLvl;
    if (profile == kProfilePerformance && curUtil >= 10u && perfMinFl > floor) {
        floor = perfMinFl;
    } else if (profile == kProfileBalanced && d == 1u && curUtil >= 15u && balPMinFl > floor) {
        floor = balPMinFl;
    }
    if (bootBoost) {
        floor = effCap;
    } else {
        if (inputBoost && inFl > floor) floor = inFl;
        if (gpuLight && glFl > floor) floor = glFl;
        if (gpuHeavy && ghFl > floor) floor = ghFl;
    }
    if (floor > effCap) floor = effCap;
    return floor;
}

inline uint32_t computeDomainMHz(uint32_t pv, uint32_t sustPerf, uint32_t sustKHz,
                                 uint32_t maxOppPerf, uint32_t maxOppKHz) {
    uint64_t mhz = 0ULL;
    if (maxOppPerf > sustPerf && maxOppKHz > sustKHz && pv > sustPerf && pv <= maxOppPerf) {
        const uint64_t spanPerf = (uint64_t)(maxOppPerf - sustPerf);
        const uint64_t spanKHz  = (uint64_t)(maxOppKHz - sustKHz);
        const uint64_t kHz = (uint64_t)sustKHz + ((uint64_t)(pv - sustPerf) * spanKHz) / spanPerf;
        mhz = kHz / 1000ULL;
    } else if (sustPerf > 0u && sustKHz > 0u) {
        mhz = ((uint64_t)pv * (uint64_t)sustKHz) / ((uint64_t)sustPerf * 1000ULL);
    } else {
        mhz = (pv > 10000u) ? (uint64_t)(pv / 1000u) : (uint64_t)pv;
    }
    return (mhz > (uint64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)mhz;
}

struct ScmiOpp {
    uint32_t level;
    uint32_t kHz;
};

struct ScmiDescribeLevelsResult {
    uint32_t maxPerf;
    uint32_t maxKHz;     // non-zero only when valid indicative_frequency > sustKHz was reported for maxPerf
    uint32_t totalOpps;
    unsigned oppCount;
    unsigned pagesRead;
    bool indexed;
    bool complete;
    bool foundBoost;
    bool failed;
    ScmiOpp opps[kMaxOpps];
    bool malformed;
};

inline uint32_t oppLevelMHz(uint32_t pv, const ScmiOpp *opps, unsigned oppCount,
                            uint32_t sustPerf, uint32_t sustKHz,
                            uint32_t maxOppPerf, uint32_t maxOppKHz) {
    if (opps && oppCount > 0u) {
        for (unsigned i = 0u; i < oppCount; ++i) {
            if (opps[i].level == pv && opps[i].kHz > 0u) {
                return opps[i].kHz / 1000u;
            }
        }
    }
    return computeDomainMHz(pv, sustPerf, sustKHz, maxOppPerf, maxOppKHz);
}

inline uint32_t snapOppLevelDown(const ScmiOpp *opps, unsigned oppCount,
                                 uint32_t wantLvl, uint32_t maxLvl) {
    if (wantLvl > maxLvl) wantLvl = maxLvl;
    if (!opps || oppCount == 0u) return wantLvl;
    uint32_t chosen = opps[0].level;
    for (unsigned i = 0u; i < oppCount; ++i) {
        if (opps[i].level <= maxLvl && opps[i].level <= wantLvl) {
            chosen = opps[i].level;
        }
    }
    return (chosen > maxLvl) ? maxLvl : chosen;
}

inline uint32_t oppStepLevel(const ScmiOpp *opps, unsigned oppCount,
                             uint32_t curLvl, int delta, uint32_t minLvl, uint32_t maxLvl) {
    if (minLvl > maxLvl) minLvl = maxLvl;
    if (!opps || oppCount == 0u) {
        int64_t next = (int64_t)curLvl + (int64_t)delta;
        if (next < (int64_t)minLvl) next = (int64_t)minLvl;
        if (next > (int64_t)maxLvl) next = (int64_t)maxLvl;
        return (uint32_t)next;
    }
    unsigned curIdx = 0u;
    for (unsigned i = 0u; i < oppCount; ++i) {
        if (opps[i].level <= curLvl) curIdx = i;
    }
    int64_t targetIdx = (int64_t)curIdx + (int64_t)delta;
    if (targetIdx < 0) targetIdx = 0;
    if (targetIdx >= (int64_t)oppCount) targetIdx = (int64_t)(oppCount - 1u);
    uint32_t lvl = opps[(unsigned)targetIdx].level;
    if (lvl < minLvl) lvl = snapOppLevelDown(opps, oppCount, minLvl, maxLvl);
    if (lvl > maxLvl) lvl = snapOppLevelDown(opps, oppCount, maxLvl, maxLvl);
    return lvl;
}

inline bool parseDomainAttributes(const uint32_t *rx, unsigned rxN, uint32_t perfVer,
                                  uint32_t *outFlags, uint32_t *outSustKHz,
                                  uint32_t *outSustPerf, uint32_t *outMult,
                                  char outName[17]) {
    if (outFlags) *outFlags = 0u;
    if (outSustKHz) *outSustKHz = 0u;
    if (outSustPerf) *outSustPerf = 0u;
    if (outMult) *outMult = 0u;
    if (outName) memset(outName, 0, 17u);
    if (!rx || rxN < 4u) return false;

    const uint32_t flags = rx[0];
    const uint32_t sustKHz = rx[2];
    const uint32_t sustPerf = rx[3];
    if (outFlags) *outFlags = flags;
    if (outSustKHz) *outSustKHz = sustKHz;
    if (outSustPerf) *outSustPerf = sustPerf;
    if (outName && rxN > 4u) {
        const unsigned nameWords = (rxN - 4u > 4u) ? 4u : (rxN - 4u);
        memcpy(outName, &rx[4], nameWords * 4u);
        outName[nameWords * 4u] = '\0';
        outName[16] = '\0';
    }
    const bool indexed = (perfVer >= kScmiPerfV4) && ((flags & kScmiDomFlagIndexed) != 0u);
    if (outMult && rxN >= 9u && !indexed) {
        if (rx[8] >= 1000u && rx[8] <= 10000000u) {
            *outMult = rx[8];
        }
    }
    return true;
}

inline int scmiValidateAndExtractResponse(uint32_t sentHdr, uint32_t rlen, uint32_t rxHdr,
                                          uint32_t status, const uint32_t *payloadWords,
                                          uint32_t *rxWords, unsigned maxRxWords,
                                          unsigned *outRxWords) {
    if (outRxWords) *outRxWords = 0u;
    if (rlen < 8u || rlen > 100u || (rlen & 3u) != 0u) return -22;
    if (((rxHdr >> 8) & 3u) != 0u) return -5;
    if ((rxHdr & kScmiHdrMatchMask) != (sentHdr & kScmiHdrMatchMask)) return -5;
    const unsigned words = (rlen - 4u) / 4u;
    unsigned copied = (words > 1u) ? (words - 1u) : 0u;
    if (!rxWords) copied = 0u;
    if (copied > maxRxWords) copied = maxRxWords;
    if (outRxWords) *outRxWords = copied;
    for (unsigned i = 0u; i < copied; ++i) {
        rxWords[i] = payloadWords[i];
    }
    return (int32_t)status;
}

template <typename XferFn>
ScmiDescribeLevelsResult describePerfLevels(unsigned domain, uint32_t perfVer, uint32_t domFlags,
                                            uint32_t domSustainedPerf, uint32_t domSustainedKHz,
                                            uint32_t domMult, XferFn &&xfer) {
    const bool indexed = (perfVer >= kScmiPerfV4) && ((domFlags & kScmiDomFlagIndexed) != 0u);
    ScmiDescribeLevelsResult fallback = {};
    fallback.maxPerf = domSustainedPerf;
    fallback.indexed = indexed;
    fallback.failed = true;

    unsigned stride = 0u;
    if (perfVer >= kScmiPerfV4) {
        stride = 5u;
    } else if (perfVer >= kScmiPerfV2) {
        stride = 3u;
    } else {
        return fallback;
    }
    if (!isPerfVersionSupportedForWrite(perfVer, domFlags)) {
        return fallback;
    }
    if (!indexed && (domSustainedPerf == 0u || domSustainedPerf == UINT32_MAX)) {
        return fallback;
    }

    const uint64_t capDelta = (domSustainedPerf <= 256u)
                            ? 24ULL
                            : ((uint64_t)domSustainedPerf / 2ULL);
    const uint64_t maxAllowedPerf = (uint64_t)domSustainedPerf + capDelta;

    ScmiOpp cand[kMaxOpps] = {};
    unsigned candCount = 0u;
    unsigned pagesRead = 0u;
    uint32_t nextIdx = 0u;
    uint32_t prevRem = UINT32_MAX;
    uint32_t lastKnownKHz = 0u;
    bool haveRawLevel = false;
    uint32_t prevRawLevel = 0u;
    bool complete = false;
    bool parseErr = false;
    bool malformed = false;

    for (unsigned page = 0u; page < kMaxDescribePages; ++page) {
        uint32_t descRx[kMaxDescribeRxWords] = {};
        unsigned descN = 0u;
        const int rc = xfer(domain, nextIdx, descRx, kMaxDescribeRxWords, &descN);
        if (rc != 0) {
            if (page > 0u) malformed = true;
            parseErr = true;
            break;
        }
        if (descN < 1u || descN > kMaxDescribeRxWords) {
            malformed = true;
            parseErr = true;
            break;
        }
        if ((descRx[0] & 0xf000u) != 0u) {
            malformed = true;
            parseErr = true;
            break;
        }
        const uint32_t numRet = descRx[0] & 0xfffu;
        const uint32_t numRem = (descRx[0] >> 16) & 0xffffu;
        if (numRet == 0u) {
            malformed = true;
            parseErr = true;
            break;
        }
        const uint64_t expectedWords = 1ULL + (uint64_t)numRet * (uint64_t)stride;
        if ((uint64_t)descN != expectedWords) {
            malformed = true;
            parseErr = true;
            break;
        }
        if (prevRem != UINT32_MAX) {
            if (numRem >= prevRem || ((uint64_t)numRem + (uint64_t)numRet) != (uint64_t)prevRem) {
                malformed = true;
                parseErr = true;
                break;
            }
        }
        pagesRead = page + 1u;

        for (uint32_t k = 0u; k < numRet; ++k) {
            const uint32_t base = 1u + k * stride;
            const uint32_t pVal = descRx[base + 0u];
            const uint32_t indFreq = (stride == 5u) ? descRx[base + 3u] : 0u;
            const uint32_t levelIdx = (stride == 5u) ? descRx[base + 4u] : 0u;
            const uint32_t level = indexed ? levelIdx : pVal;

            if (level == UINT32_MAX) {
                malformed = true;
                parseErr = true;
                break;
            }
            if (indexed && level > kMaxIndexedLevel) {
                malformed = true;
                parseErr = true;
                break;
            }

            uint32_t fKHz32 = 0u;
            if (indexed) {
                if (indFreq == 0u || indFreq == UINT32_MAX) {
                    malformed = true;
                    parseErr = true;
                    break;
                }
                const uint64_t fKHz = (uint64_t)indFreq;
                if (fKHz == 0ULL || fKHz > kMaxSaneOppKHz) {
                    malformed = true;
                    parseErr = true;
                    break;
                }
                fKHz32 = (uint32_t)fKHz;
            } else if (indFreq != 0u) {
                if (indFreq == UINT32_MAX) {
                    malformed = true;
                    parseErr = true;
                    break;
                }
                const uint64_t fKHz = domMult
                    ? ((uint64_t)indFreq * (uint64_t)domMult) / 1000ULL
                    : (uint64_t)indFreq;
                if (fKHz == 0ULL || fKHz > kMaxSaneOppKHz) {
                    malformed = true;
                    parseErr = true;
                    break;
                }
                fKHz32 = (uint32_t)fKHz;
            }

            // Reject out-of-order / duplicate levels in the raw cross-page stream BEFORE any filtering.
            if (haveRawLevel && level <= prevRawLevel) {
                malformed = true;
                parseErr = true;
                break;
            }
            haveRawLevel = true;
            prevRawLevel = level;

            if (!indexed && (level == 0u || (uint64_t)level > maxAllowedPerf)) {
                continue;
            }
            // Reject non-monotonic frequency inversions (dropping a level must never raise frequency).
            if (fKHz32 > 0u) {
                if (fKHz32 < lastKnownKHz) {
                    malformed = true;
                    parseErr = true;
                    break;
                }
                lastKnownKHz = fKHz32;
            }
            if (candCount >= kMaxOpps) {
                malformed = true;
                parseErr = true;
                break;
            }
            cand[candCount++] = { level, fKHz32 };
        }
        if (parseErr) break;

        prevRem = numRem;
        nextIdx += numRet;
        if (numRem == 0u) {
            complete = true;
            break;
        }
    }

    fallback.pagesRead = pagesRead;
    if (parseErr || !complete || candCount == 0u) {
        fallback.malformed = malformed || (pagesRead > 0u);
        return fallback;
    }

    // Final invariant verification: strictly increasing level and non-decreasing known kHz across all OPPs.
    uint32_t prevKHz = 0u;
    for (unsigned i = 0u; i < candCount; ++i) {
        if (i > 0u && cand[i].level <= cand[i - 1u].level) {
            fallback.malformed = true;
            return fallback;
        }
        if (cand[i].kHz > 0u) {
            if (cand[i].kHz < prevKHz) {
                fallback.malformed = true;
                return fallback;
            }
            prevKHz = cand[i].kHz;
        }
    }

    ScmiDescribeLevelsResult res = {};
    res.pagesRead = pagesRead;
    res.indexed = indexed;
    res.complete = true;
    res.failed = false;
    res.oppCount = candCount;
    res.totalOpps = candCount;
    for (unsigned i = 0u; i < candCount; ++i) {
        res.opps[i] = cand[i];
    }

    const ScmiOpp &top = res.opps[candCount - 1u];
    if (indexed) {
        res.maxPerf = top.level;
        res.maxKHz = top.kHz;
        res.foundBoost = (domSustainedKHz > 0u) ? (top.kHz > domSustainedKHz) : (candCount > 1u);
    } else {
        res.maxPerf = domSustainedPerf;
        res.maxKHz = 0u;
        res.foundBoost = false;
        if (top.level > domSustainedPerf) {
            res.maxPerf = top.level;
            res.foundBoost = true;
            if (top.kHz > domSustainedKHz) {
                res.maxKHz = top.kHz;
            }
        }
        // Final effective-frequency monotonicity check (catches mixed explicit + zero-kHz interpolated tables).
        uint64_t prevEffKHz = 0ULL;
        for (unsigned i = 0u; i < candCount; ++i) {
            uint64_t effKHz = res.opps[i].kHz;
            if (effKHz == 0ULL) {
                if (res.maxPerf > domSustainedPerf && res.maxKHz > domSustainedKHz &&
                    res.opps[i].level > domSustainedPerf && res.opps[i].level <= res.maxPerf) {
                    effKHz = (uint64_t)domSustainedKHz +
                             (((uint64_t)(res.opps[i].level - domSustainedPerf) *
                               (uint64_t)(res.maxKHz - domSustainedKHz)) /
                              (uint64_t)(res.maxPerf - domSustainedPerf));
                } else if (domSustainedPerf > 0u && domSustainedKHz > 0u) {
                    effKHz = ((uint64_t)res.opps[i].level * (uint64_t)domSustainedKHz) /
                             (uint64_t)domSustainedPerf;
                }
            }
            if (effKHz < prevEffKHz) {
                fallback.malformed = true;
                return fallback;
            }
            prevEffKHz = effKHz;
        }
    }
    return res;
}

inline bool levelFitsCapKHz(uint32_t pv, uint32_t oppKHz, uint64_t capKHz,
                            uint32_t sustPerf, uint32_t sustKHz,
                            uint32_t maxOppPerf, uint32_t maxOppKHz) {
    if (oppKHz > 0u) {
        return (uint64_t)oppKHz <= capKHz;
    }
    if (maxOppPerf > sustPerf && maxOppKHz > sustKHz && pv > sustPerf && pv <= maxOppPerf) {
        if (capKHz < (uint64_t)sustKHz) return false;
        const __uint128_t lhs = (__uint128_t)(pv - sustPerf) * (__uint128_t)(maxOppKHz - sustKHz);
        const __uint128_t rhs = (__uint128_t)(capKHz - (uint64_t)sustKHz) * (__uint128_t)(maxOppPerf - sustPerf);
        return lhs <= rhs;
    }
    if (sustPerf > 0u && sustKHz > 0u) {
        return (__uint128_t)pv * (__uint128_t)sustKHz <= (__uint128_t)capKHz * (__uint128_t)sustPerf;
    }
    return (uint64_t)computeDomainMHz(pv, sustPerf, sustKHz, maxOppPerf, maxOppKHz) * 1000ULL <= capKHz;
}

inline uint32_t selectCappedLevel(uint32_t capMHz, uint32_t bestPerf,
                                  uint32_t sustPerf, uint32_t sustKHz,
                                  uint32_t maxOppPerf, uint32_t maxOppKHz,
                                  const ScmiOpp *opps, unsigned oppCount,
                                  bool *outClampedToMin = nullptr) {
    if (outClampedToMin) *outClampedToMin = false;
    if (capMHz == 0u) return bestPerf;

    const uint64_t capKHz = (uint64_t)capMHz * 1000ULL;
    if (opps && oppCount > 0u) {
        bool found = false;
        uint32_t chosen = opps[0].level;
        for (unsigned i = 0u; i < oppCount; ++i) {
            if (opps[i].level > bestPerf) break;
            if (levelFitsCapKHz(opps[i].level, opps[i].kHz, capKHz,
                                sustPerf, sustKHz, maxOppPerf, maxOppKHz)) {
                chosen = opps[i].level;
                found = true;
            } else {
                // Never skip past an over-cap OPP to pick a higher level whose frequency is lower/interpolated.
                break;
            }
        }
        if (!found) {
            if (outClampedToMin) *outClampedToMin = true;
            return opps[0].level;
        }
        return chosen;
    }

    if (sustPerf == 0u || sustKHz == 0u) return bestPerf;

    if (levelFitsCapKHz(bestPerf, 0u, capKHz, sustPerf, sustKHz, maxOppPerf, maxOppKHz)) {
        return bestPerf;
    }

    uint64_t capped = 1ULL;
    if (maxOppPerf > sustPerf && maxOppKHz > sustKHz) {
        if (capKHz >= (uint64_t)sustKHz) {
            const uint64_t spanPerf = (uint64_t)(maxOppPerf - sustPerf);
            const uint64_t spanKHz  = (uint64_t)(maxOppKHz - sustKHz);
            const uint64_t deltaKHz = capKHz - (uint64_t)sustKHz;
            capped = (uint64_t)sustPerf + (deltaKHz * spanPerf) / spanKHz;
        } else {
            capped = (capKHz * (uint64_t)sustPerf) / (uint64_t)sustKHz;
        }
    } else {
        // Untrusted boost frequency model above sustained: never allow cap inversion to overshoot sustained.
        const uint64_t effCapKHz = (capKHz > (uint64_t)sustKHz) ? (uint64_t)sustKHz : capKHz;
        capped = (effCapKHz * (uint64_t)sustPerf) / (uint64_t)sustKHz;
    }
    if (capped < 1ULL) capped = 1ULL;
    if (capped > (uint64_t)bestPerf) capped = (uint64_t)bestPerf;
    while (capped > 1ULL &&
           !levelFitsCapKHz((uint32_t)capped, 0u, capKHz, sustPerf, sustKHz, maxOppPerf, maxOppKHz)) {
        --capped;
    }
    if (!levelFitsCapKHz((uint32_t)capped, 0u, capKHz, sustPerf, sustKHz, maxOppPerf, maxOppKHz)) {
        if (outClampedToMin) *outClampedToMin = true;
    }
    return (uint32_t)capped;
}

inline uint32_t computeThermalCapStep(unsigned d, int32_t tempDeci, uint32_t profile,
                                      uint32_t curCap, uint32_t domTarget,
                                      uint32_t floorLvl, uint32_t severeFloorLvl,
                                      bool allowClimb, bool holdActive,
                                      const ScmiOpp *opps, unsigned oppCount,
                                      uint64_t tNs, uint64_t *ioHotHoldUntilNs) {
    if (floorLvl > domTarget) floorLvl = domTarget;
    if (severeFloorLvl > domTarget) severeFloorLvl = domTarget;
    uint32_t cap = (curCap > domTarget) ? domTarget : curCap;
    const uint32_t minLvl = (opps && oppCount > 0u) ? opps[0].level : (domTarget >= 1u ? 1u : 0u);

    const int32_t hotDeci  = (profile == kProfilePerformance) ? 840
                           : (profile == kProfilePowersave)   ? 750 : kHotDeci;
    const int32_t coolDeci = (profile == kProfilePerformance) ? 760
                           : (profile == kProfilePowersave)   ? 680 : kCoolDeci;

    if (tempDeci >= kEmergDeci) {
        uint32_t emergMin = (d == 0u) ? 12u : 10u;
        if (emergMin > domTarget) emergMin = domTarget;
        emergMin = snapOppLevelDown(opps, oppCount, emergMin, domTarget);
        if (ioHotHoldUntilNs) *ioHotHoldUntilNs = tNs + 10000000000ULL;
        if (cap > emergMin) cap = emergMin;
    } else if (tempDeci >= kTooHotDeci) {
        if (ioHotHoldUntilNs) *ioHotHoldUntilNs = tNs + 10000000000ULL;
        if (cap > severeFloorLvl) cap = severeFloorLvl;
    } else if (tempDeci >= hotDeci) {
        if (cap > floorLvl) {
            cap = oppStepLevel(opps, oppCount, cap, -2, floorLvl, domTarget);
        } else if (allowClimb && cap < floorLvl) {
            cap = oppStepLevel(opps, oppCount, cap, +1, minLvl, floorLvl);
        }
    } else if (allowClimb && tempDeci <= coolDeci && cap < domTarget) {
        const uint32_t maxRecov = holdActive ? floorLvl : domTarget;
        if (cap < maxRecov) {
            cap = oppStepLevel(opps, oppCount, cap, +1, minLvl, maxRecov);
        }
    }
    if (cap > domTarget) cap = domTarget;
    return snapOppLevelDown(opps, oppCount, cap, domTarget);
}

template <typename FcSetFn, typename ScmiSetFn, typename ScmiGetFn>
bool setDomainLevelWithFallback(unsigned d, uint32_t lvl, bool verifyGet,
                                FcSetFn &&fcSet, ScmiSetFn &&scmiSet, ScmiGetFn &&scmiGet,
                                uint32_t *ioCurLevel, bool *ioCurUnknown,
                                uint32_t *ioReqLevel = nullptr,
                                bool *outFcIgnored = nullptr) {
    if (ioReqLevel) *ioReqLevel = lvl;
    if (outFcIgnored) *outFcIgnored = false;

    const bool usedFc = fcSet(d, lvl);
    if (usedFc && !verifyGet) {
        // Unverified fast-channel write: never overwrite confirmed domCur or clear domCurUnknown.
        return true;
    }

    bool needSlowSet = !usedFc;
    if (usedFc && verifyGet) {
        uint32_t gotLvl = 0u;
        unsigned gotN = 0u;
        const int getRc = scmiGet(d, &gotLvl, &gotN);
        if (getRc == 0 && gotN >= 1u) {
            if (ioCurLevel) *ioCurLevel = gotLvl;
            if (ioCurUnknown) *ioCurUnknown = false;
            if (gotLvl <= lvl) {
                return true;
            }
            // Hardware ignored FC write (actual level remains above requested target): fall back to slow SCMI SET.
            if (outFcIgnored) *outFcIgnored = true;
            needSlowSet = true;
        } else {
            if (ioCurUnknown) *ioCurUnknown = true;
            needSlowSet = true;
        }
    }

    if (needSlowSet) {
        const int setRc = scmiSet(d, lvl);
        if (setRc != 0) {
            if (!usedFc && ioCurUnknown) *ioCurUnknown = true;
            return false;
        }
        uint32_t gotLvl = 0u;
        unsigned gotN = 0u;
        const int getRc = scmiGet(d, &gotLvl, &gotN);
        if (getRc == 0 && gotN >= 1u) {
            if (ioCurLevel) *ioCurLevel = gotLvl;
            if (ioCurUnknown) *ioCurUnknown = false;
            return verifyGet ? (gotLvl <= lvl) : true;
        }
        if (ioCurUnknown) *ioCurUnknown = true;
        return false;
    }
    return false;
}

// Prefer idle M cores for Utility/Background dispatch. Clutch shares a run queue.
// Default is 1 in Balanced/Powersave and 0 in Performance (so SSH benchmarks aren't capped),
// unless explicitly overridden via baldur-bg-mcore=<0|1> boot-arg.
struct BgMcorePolicy {
    bool     bootOverride;
    uint32_t bootValue;
    uint32_t active;
    int32_t  applied;
};

inline uint32_t bgMcoreDefaultForProfile(uint32_t profile) {
    return (profile == kProfilePerformance) ? 0u : 1u;
}

inline BgMcorePolicy bgMcoreInit(uint32_t profile, bool hasBootArg, uint32_t bootArgVal) {
    BgMcorePolicy p = { false, 0u, bgMcoreDefaultForProfile(profile), -1 };
    if (hasBootArg && bootArgVal <= 1u) {
        p.bootOverride = true;
        p.bootValue = bootArgVal;
        p.active = bootArgVal;
    }
    return p;
}

inline void bgMcoreOnProfileChange(BgMcorePolicy &p, uint32_t newProfile) {
    if (!p.bootOverride) {
        p.active = bgMcoreDefaultForProfile(newProfile);
    }
}

inline bool bgMcoreSetManual(BgMcorePolicy &p, uint32_t val) {
    if (val > 1u) return false;
    p.active = val;
    return true;
}

inline bool bgMcoreInheritFromTg(uint32_t bgMcore) {
    return (bgMcore == 0u);
}
// END_BALDUR_CPUFREQ_PURE_HELPERS

IOLock *gBgMcoreLock = nullptr;
BgMcorePolicy gBgMcorePolicy = { false, 0u, 1u, -1 };
bool gBgMcoreSymWarned = false;

void applyBgMcorePolicyLocked() {
    const uint32_t want = gBgMcorePolicy.active;
    if (gBgMcorePolicy.applied == (int32_t)want) return;
    const bool ok = &baldur_sched_bg_mcore != nullptr && baldur_sched_bg_mcore((int)want);
    gBgMcorePolicy.applied = ok ? (int32_t)want : -1;
    __atomic_store_n(&gBgMcoreActive, gBgMcorePolicy.applied, __ATOMIC_RELEASE);
    if (!ok && !gBgMcoreSymWarned) {
        gBgMcoreSymWarned = true;
        printf("BALDUR CpuFreq: M-core preference unavailable (requested=%u)\n", want);
    }
}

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
    if (outRxWords) *outRxWords = 0u;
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
    if (rlen < 8u || rlen > 100u || (rlen & 3u) != 0u) return -22;
    uint32_t rxHdr = rd32(sh + 0x18);
    if (((rxHdr >> 8) & 3u) != 0u || (rxHdr & kScmiHdrMatchMask) != (hdr & kScmiHdrMatchMask)) return -5;
    unsigned words = (rlen - 4u) / 4u;
    uint32_t status = rd32(sh + 0x1c);
    uint32_t payload[23] = {};
    const unsigned payCount = (words > 1u) ? (words - 1u) : 0u;
    for (unsigned i = 0u; i < payCount && i < 23u; ++i) {
        payload[i] = rd32(sh + 0x1c + (i + 1u) * 4u);
    }
    return scmiValidateAndExtractResponse(hdr, rlen, rxHdr, status, payload, rxWords, maxRxWords, outRxWords);
}

void cpufreqWorker(void *arg, wait_result_t) {
    thread_set_thread_name(current_thread(), "baldur cpufreq");
    const unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    unsigned capMHz = 0;
    (void)PE_parse_boot_argn("cpufreq-cap", &capMHz, sizeof(capMHz));
    IOSleep(1200);

    probePanelHwRefresh();

    ScmiCtx ctx;
    __atomic_store_n(&gCpuDiagStage, 1u, __ATOMIC_RELEASE);
    if (!mapWin(ctx.sram, kPdpSramBase, kPdpSramSize) ||
        !mapWin(ctx.txMbox, kPdpTxMboxBase, kPdpTxMboxSize)) {
        __atomic_store_n(&gCpuDiagRc, -12, __ATOMIC_RELEASE);
        printf("BALDUR CpuFreq: MMIO map failed\n");
        thread_terminate(current_thread());
        return;
    }

    const uint32_t initSt = rd32(ctx.sram.va + kPdpTxShmemOff + 0x04);
    printf("BALDUR CpuFreq: SM8850P PDP-SCMI probe mode=%u cap=%uMHz shmem_st=0x%08x\n",
           mode, capMHz, initSt);

    __atomic_store_n(&gCpuDiagStage, 2u, __ATOMIC_RELEASE);
    uint32_t rx[20] = {};
    unsigned rxN = 0;
    int rc = scmiXfer(ctx, kProtoBase, kMsgVersion, nullptr, 0, rx, 20, &rxN);
    if (rc == -110) {
        ctx.use64Doorbell = true;
        wr32(ctx.sram.va + kPdpTxShmemOff + 0x04, 1u);
        rc = scmiXfer(ctx, kProtoBase, kMsgVersion, nullptr, 0, rx, 20, &rxN);
    }
    if (rc != 0) {
        __atomic_store_n(&gCpuDiagRc, rc, __ATOMIC_RELEASE);
        printf("BALDUR CpuFreq: PDP-SCMI BASE_VERSION failed rc=%d (st=0x%08x)\n",
               rc, rd32(ctx.sram.va + kPdpTxShmemOff + 0x04));
        thread_terminate(current_thread());
        return;
    }
    const uint32_t baseVer = rxN >= 1 ? rx[0] : 0;

    __atomic_store_n(&gCpuDiagStage, 3u, __ATOMIC_RELEASE);
    uint32_t perfVer = 0, perfAttr = 0;
    const bool perfVerOk = (scmiXfer(ctx, kProtoPerf, kMsgVersion, nullptr, 0, rx, 20, &rxN) == 0 && rxN >= 1u);
    if (perfVerOk) perfVer = rx[0];
    __atomic_store_n(&gCpuDiagPerfVer, perfVer, __ATOMIC_RELEASE);
    const bool scmiPerfWriteBlocked = !perfVerOk || (perfVer < kScmiPerfV2);
    rc = scmiXfer(ctx, kProtoPerf, kMsgAttributes, nullptr, 0, rx, 20, &rxN);
    if (rc == 0 && rxN >= 1) perfAttr = rx[0];
    const unsigned numDomains = perfAttr & 0xffffu;
    printf("BALDUR CpuFreq: PDP-SCMI ready base=0x%x perf=0x%x domains=%u write_blocked=%u\n",
           baseVer, perfVer, numDomains, scmiPerfWriteBlocked ? 1u : 0u);
    if (scmiPerfWriteBlocked) {
        printf("BALDUR CpuFreq: PERF_VERSION unavailable/unsupported (0x%x) -> frequency writes disabled\n", perfVer);
    }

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

    auto scmiSetLevel = [&](unsigned d, uint32_t lvl) -> int {
        uint32_t setArgs[2] = { d, lvl };
        uint32_t tmpRx[4] = {};
        unsigned tmpN = 0u;
        return scmiXfer(ctx, kProtoPerf, kPerfLevelSet, setArgs, 2, tmpRx, 4, &tmpN);
    };

    auto scmiGetLevel = [&](unsigned d, uint32_t *outLvl, unsigned *outN) -> int {
        uint32_t domArg = d;
        uint32_t tmpRx[4] = {};
        unsigned tmpN = 0u;
        const int getRc = scmiXfer(ctx, kProtoPerf, kPerfLevelGet, &domArg, 1, tmpRx, 4, &tmpN);
        if (outN) *outN = tmpN;
        if (getRc == 0 && tmpN >= 1u && outLvl) *outLvl = tmpRx[0];
        return getRc;
    };

    auto readDomainTempDeci = [&](unsigned d) -> int32_t {
        if (d >= 2u || !tsensWin[d].va) return kTsensInvalidDeci;
        int32_t hottest = kTsensInvalidDeci;
        bool anyValid = false;
        for (uint32_t i = 0; i < kTsensCount[d]; ++i) {
            const uint32_t v = rd32(tsensWin[d].va + 0xa0u + 4u * i);
            int32_t deci = 0;
            if (!decodeTsensRawDeci(v, &deci)) continue;
            if (!anyValid || deci > hottest) {
                hottest = deci;
                anyValid = true;
            }
        }
        return anyValid ? hottest : kTsensInvalidDeci;
    };

    bool domValid[2] = { false, false };
    bool domWriteDisabled[2] = { true, true };
    bool domIndexed[2] = { false, false };
    bool domCurUnknown[2] = { true, true };
    bool domReqValid[2] = { false, false };
    bool domFcMismatch[2] = { false, false };
    uint32_t domTarget[2] = { 0, 0 };
    uint32_t domCur[2] = { 0, 0 };
    uint32_t domReq[2] = { 0, 0 };
    uint32_t domSustPerf[2] = { 0, 0 };
    uint32_t domSustKHz[2] = { 0, 0 };
    uint32_t domMaxOppPerf[2] = { 0, 0 };
    uint32_t domMaxOppKHz[2] = { 0, 0 };
    ScmiOpp domOpps[2][kMaxOpps] = {};
    unsigned domOppCount[2] = { 0u, 0u };

    auto setDomainLevel = [&](unsigned d, uint32_t lvl, bool verifyGet) -> bool {
        if (d >= 2u || scmiPerfWriteBlocked || domWriteDisabled[d]) return false;
        bool fcIgnored = false;
        const bool ok = setDomainLevelWithFallback(
            d, lvl, verifyGet,
            fcSetLevel, scmiSetLevel,
            [&](unsigned dom, uint32_t *outLvl, unsigned *outN) -> int {
                if (verifyGet) IOSleep(2);
                return scmiGetLevel(dom, outLvl, outN);
            },
            &domCur[d], &domCurUnknown[d], &domReq[d], &fcIgnored);
        if (ok || domReq[d] == lvl) domReqValid[d] = true;
        if (fcIgnored) domFcMismatch[d] = true;
        return ok;
    };

    auto domMHz = [&](unsigned d, uint32_t pv) -> uint32_t {
        return oppLevelMHz(pv, domOpps[d], domOppCount[d],
                           domSustPerf[d], domSustKHz[d],
                           domMaxOppPerf[d], domMaxOppKHz[d]);
    };

    // Phase 1: Enumerate all domains and verified discrete OPPs WITHOUT writing any frequency to hardware.
    const unsigned scanDomains = numDomains > 2u ? 2u : numDomains;
    for (unsigned d = 0; d < scanDomains; ++d) {
        uint32_t domArg = d;
        char domName[17] = {};
        uint32_t domFlags = 0, domSustainedKHz = 0, domSustainedPerf = 0, domMult = 0;
        bool attrsOk = false;
        if (scmiXfer(ctx, kProtoPerf, kPerfDomainAttrs, &domArg, 1, rx, 20, &rxN) == 0) {
            attrsOk = parseDomainAttributes(rx, rxN, perfVer, &domFlags, &domSustainedKHz,
                                            &domSustainedPerf, &domMult, domName);
        }
        domSustPerf[d] = domSustainedPerf;
        domSustKHz[d] = domSustainedKHz;

        uint32_t curLevel = 0;
        unsigned getN = 0;
        if (scmiGetLevel(d, &curLevel, &getN) == 0 && getN >= 1u) {
            domCur[d] = curLevel;
            domReq[d] = curLevel;
            domReqValid[d] = true;
            domCurUnknown[d] = false;
        } else {
            domCur[d] = 0u;
            domReq[d] = 0u;
            domReqValid[d] = false;
            domCurUnknown[d] = true;
        }

        const ScmiDescribeLevelsResult desc = (attrsOk && !scmiPerfWriteBlocked)
            ? describePerfLevels(
                d, perfVer, domFlags, domSustainedPerf, domSustainedKHz, domMult,
                [&](unsigned dom, uint32_t levelIdx, uint32_t *outWords, unsigned maxW, unsigned *outN) -> int {
                    uint32_t descArgs[2] = { dom, levelIdx };
                    return scmiXfer(ctx, kProtoPerf, kPerfDescribeLevels, descArgs, 2, outWords, maxW, outN);
                })
            : ScmiDescribeLevelsResult{ domSustainedPerf, 0u, 0u, 0u, 0u, false, false, false, true, {}, false };

        domIndexed[d] = desc.indexed;
        domMaxOppPerf[d] = desc.maxPerf;
        domMaxOppKHz[d] = desc.maxKHz;
        domOppCount[d] = desc.complete ? desc.oppCount : 0u;
        for (unsigned i = 0u; i < domOppCount[d]; ++i) {
            domOpps[d][i] = desc.opps[i];
        }

        const bool versionAndSemanticsOk = !scmiPerfWriteBlocked &&
                                           attrsOk &&
                                           isPerfVersionSupportedForWrite(perfVer, domFlags) &&
                                           !(desc.indexed && !desc.complete) &&
                                           !desc.malformed;
        if (versionAndSemanticsOk) {
            const uint32_t rawBest = desc.complete ? desc.maxPerf : domSustainedPerf;
            bool capClampedToMin = false;
            const uint32_t bestPerf = selectCappedLevel(
                capMHz, rawBest, domSustainedPerf, domSustainedKHz,
                domMaxOppPerf[d], domMaxOppKHz[d], domOpps[d], domOppCount[d], &capClampedToMin);
            if (capClampedToMin) {
                printf("BALDUR CpuFreq: dom%u cpufreq-cap=%uMHz below min OPP (%u/%uMHz), clamping to lowest\n",
                       d, capMHz, bestPerf, domMHz(d, bestPerf));
            }
            domTarget[d] = bestPerf;
            // Trim discrete OPP table to <= domTarget[d] AND <= capMHz so no downstream policy can pick above cap.
            if (domOppCount[d] > 0u) {
                const uint64_t capKHz = (uint64_t)capMHz * 1000ULL;
                unsigned kept = 0u;
                for (unsigned i = 0u; i < domOppCount[d]; ++i) {
                    if (domOpps[d][i].level <= domTarget[d] &&
                        (capMHz == 0u || capClampedToMin ||
                         levelFitsCapKHz(domOpps[d][i].level, domOpps[d][i].kHz, capKHz,
                                         domSustainedPerf, domSustainedKHz,
                                         domMaxOppPerf[d], domMaxOppKHz[d]))) {
                        domOpps[d][kept++] = domOpps[d][i];
                    }
                }
                domOppCount[d] = kept;
            }
            domValid[d] = desc.indexed
                ? (domOppCount[d] > 0u)
                : (domTarget[d] > 0u && domTarget[d] != UINT32_MAX);
            domWriteDisabled[d] = !domValid[d];
        } else {
            domTarget[d] = 0u;
            domOppCount[d] = 0u;
            domValid[d] = false;
            domWriteDisabled[d] = true;
        }

        __atomic_store_n(&gCpuDiagStage, 4u + d, __ATOMIC_RELEASE);
        __atomic_store_n(&gCpuDiagFlags[d], domFlags, __ATOMIC_RELEASE);
        __atomic_store_n(&gCpuDiagOpps[d], domOppCount[d], __ATOMIC_RELEASE);
        if (!domValid[d]) {
            __atomic_store_n(&gCpuDiagRc, desc.malformed ? -74 : (desc.failed ? -5 : -22), __ATOMIC_RELEASE);
        }

        printf("BALDUR CpuFreq: dom%u '%s' ver=0x%x flags=0x%x idx=%u opps=%u complete=%u max=%u(%uMHz) sust=%u(%uMHz) target=%u(%uMHz) mult=%u cur=%u(%uMHz)%s\n",
               d, domName, perfVer, domFlags, domIndexed[d] ? 1u : 0u,
               domOppCount[d], desc.complete ? 1u : 0u,
               domMaxOppPerf[d], domMHz(d, domMaxOppPerf[d]),
               domSustainedPerf, domSustainedKHz / 1000u,
               domTarget[d], domMHz(d, domTarget[d]),
               domMult, domCur[d], domMHz(d, domCur[d]),
               desc.failed ? " [desc-fallback]" : "");
    }

    if (mode >= 2u && (domValid[0] || domValid[1])) {
        auto clampSnap = [&](unsigned d, uint32_t v) -> uint32_t {
            if (!domValid[d]) return 0u;
            return snapOppLevelDown(domOpps[d], domOppCount[d], v, domTarget[d]);
        };
        auto pctLvl = [&](unsigned d, uint32_t pct) -> uint32_t {
            if (!domValid[d]) return 0u;
            if (domOppCount[d] > 0u) {
                const uint32_t topKHz = domOpps[d][domOppCount[d] - 1u].kHz;
                if (topKHz > 0u) {
                    const uint64_t wantKHz = ((uint64_t)topKHz * (uint64_t)pct + 50ULL) / 100ULL;
                    uint32_t chosen = domOpps[d][0].level;
                    for (unsigned i = 0u; i < domOppCount[d]; ++i) {
                        if ((uint64_t)domOpps[d][i].kHz <= wantKHz) chosen = domOpps[d][i].level;
                    }
                    return chosen;
                }
                const uint64_t idx = ((uint64_t)(domOppCount[d] - 1u) * (uint64_t)pct + 50ULL) / 100ULL;
                return domOpps[d][(idx < domOppCount[d]) ? (unsigned)idx : (domOppCount[d] - 1u)].level;
            }
            return computePctLevel(domTarget[d], pct);
        };

        uint32_t thermalCap[2] = { domTarget[0], domTarget[1] };
        uint32_t idleLvl[2] = {
            domValid[0] ? (domOppCount[0] ? domOpps[0][0].level : (domTarget[0] >= 1u ? 1u : 0u)) : 0u,
            domValid[1] ? (domOppCount[1] ? domOpps[1][0].level : (domTarget[1] >= 1u ? 1u : 0u)) : 0u,
        };
        const uint32_t floorLvl[2] = {
            clampSnap(0, domTarget[0] > 19u ? 19u : 8u),
            clampSnap(1, domTarget[1] > 17u ? 17u : 8u),
        };
        const uint32_t severeFloorLvl[2] = {
            clampSnap(0, domTarget[0] > 15u ? 15u : 6u),
            clampSnap(1, domTarget[1] > 13u ? 13u : 5u),
        };
        const uint32_t inputFloor[2]    = { pctLvl(0, 78u), pctLvl(1, 65u) };
        const uint32_t gpuLightFloor[2] = { pctLvl(0, 62u), pctLvl(1, 40u) };
        const uint32_t gpuHeavyFloor[2] = { pctLvl(0, 82u), pctLvl(1, 78u) };
        const uint32_t bootCapLvl[2]    = { pctLvl(0, 82u), pctLvl(1, 74u) };
        const uint32_t perfInputFloor[2]    = { pctLvl(0, 88u), pctLvl(1, 80u) };
        const uint32_t perfGpuLightFloor[2] = { pctLvl(0, 74u), pctLvl(1, 56u) };
        const uint32_t perfGpuHeavyFloor[2] = { pctLvl(0, 92u), pctLvl(1, 90u) };
        const uint32_t perfMinFloor[2]      = { pctLvl(0, 35u), pctLvl(1, 25u) };
        const uint32_t balPMinFloor         = pctLvl(1, 20u);
        const uint32_t saveCapLvl[2]        = { pctLvl(0, 72u), pctLvl(1, 62u) };
        const uint32_t saveInputFloor[2]    = { pctLvl(0, 52u), pctLvl(1, 35u) };
        const uint32_t saveGpuLightFloor[2] = { pctLvl(0, 48u), pctLvl(1, 30u) };
        const uint32_t saveGpuHeavyFloor[2] = { pctLvl(0, 66u), pctLvl(1, 55u) };
        bool throttled[2] = { false, false };
        bool tsensBad[2] = { true, true };
        uint32_t badTsensStreak[2] = { 0u, 0u };
        uint32_t downHold[2] = { 0, 0 };
        uint32_t lastUtil[2] = { 0, 0 };
        int32_t lastTempDeci[2] = { -1000, -1000 };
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
        uint64_t domLastGetNs[2] = { 0, 0 };
        uint32_t domGetPolls[2] = { 0u, 0u };
        uint32_t bootBoostMs = kDefaultBootBoostMs;
        (void)PE_parse_boot_argn("baldur-boot-boost-ms", &bootBoostMs, sizeof(bootBoostMs));
        bootBoostMs = clampBootBoostMs(bootBoostMs);
        unsigned stillScreenArg = 1u;
        (void)PE_parse_boot_argn("baldur-still-screen", &stillScreenArg, sizeof(stillScreenArg));
        const bool stillScreenEnabled = (stillScreenArg != 0u);
        baldur_cpufreq::StillScreenState stillState = {};
        const uint64_t initNs = nowNs();
        __atomic_store_n(&gBootBoostUntilNs,
                         bootBoostMs ? (initNs + (uint64_t)bootBoostMs * 1000000ULL) : 0ULL,
                         __ATOMIC_RELEASE);

        // Phase 2: Initial TSENS measurement + thermal policy gate BEFORE any hardware frequency write.
        const uint32_t initProfile = __atomic_load_n(&gPowerProfile, __ATOMIC_ACQUIRE);
        const bool initBootBoost = (bootBoostMs > 0u);
        int32_t initTemp[2] = { readDomainTempDeci(0), readDomainTempDeci(1) };
        lastTsensNs = initNs;
        for (unsigned d = 0; d < scanDomains; ++d) {
            if (!domValid[d]) continue;
            domLastGetNs[d] = initNs;
            domGetPolls[d] = 0u;
            if (domCurUnknown[d]) {
                // Retry GET once before making any initial frequency decision; never step up from unknown state.
                uint32_t gotLvl = 0u;
                unsigned gotN = 0u;
                if (scmiGetLevel(d, &gotLvl, &gotN) == 0 && gotN >= 1u) {
                    domCur[d] = gotLvl;
                    domReq[d] = gotLvl;
                    domReqValid[d] = true;
                    domCurUnknown[d] = false;
                }
            }
            if (initTemp[d] <= kTsensInvalidDeci) {
                tsensBad[d] = true;
                badTsensStreak[d] = 1u;
                thermalCap[d] = floorLvl[d];
                printf("BALDUR CpuFreq: dom%u TSENS unavailable at init -> step-up disabled (cur=%u unknown=%u)\n",
                       d, domCur[d], domCurUnknown[d] ? 1u : 0u);
                if (!domCurUnknown[d] && domCur[d] > floorLvl[d]) {
                    (void)setDomainLevel(d, floorLvl[d], true);
                }
                continue;
            }
            tsensBad[d] = false;
            badTsensStreak[d] = 0u;
            lastTempDeci[d] = initTemp[d];
            __atomic_store_n(&gCpuLiveTempDeci[d], initTemp[d], __ATOMIC_RELEASE);
            thermalCap[d] = computeThermalCapStep(
                d, initTemp[d], initProfile, thermalCap[d], domTarget[d],
                floorLvl[d], severeFloorLvl[d], false, false,
                domOpps[d], domOppCount[d], initNs, &hotHoldUntilNs[d]);
            throttled[d] = (thermalCap[d] < domTarget[d]);
            const uint32_t effCap = clampSnap(
                d, computeEffectiveCap(thermalCap[d], initProfile, initBootBoost,
                                       saveCapLvl[d], bootCapLvl[d], domTarget[d]));
            uint32_t want = effCap;
            bool doInitWrite = false;
            if (domCurUnknown[d]) {
                // Unknown current level: NEVER step up (even if bootBoost is enabled).
                // Only write the verified lowest level if emergency thermal protection is active.
                if (initTemp[d] >= kEmergDeci) {
                    want = (idleLvl[d] <= effCap) ? idleLvl[d] : effCap;
                    doInitWrite = (domIndexed[d] ? (domOppCount[d] > 0u) : (want > 0u));
                } else {
                    doInitWrite = false;
                }
            } else if (!initBootBoost) {
                // bootBoost disabled: never emit a pre-boost spike; only drop if above active cap.
                want = (domCur[d] <= effCap) ? domCur[d] : effCap;
                doInitWrite = (want != domCur[d]);
            } else {
                want = effCap;
                doInitWrite = (want != domCur[d]);
            }
            if (doInitWrite) {
                const bool ok = setDomainLevel(d, want, true);
                domLastGetNs[d] = initNs;
                domGetPolls[d] = 0u;
                printf("BALDUR CpuFreq: dom%u init_set=%u(%uMHz) ok=%d -> now=%u(%uMHz) t=%d.%dC\n",
                       d, want, domMHz(d, want), ok ? 1 : 0,
                       domCur[d], domMHz(d, domCur[d]),
                       initTemp[d] / 10, (initTemp[d] < 0 ? -initTemp[d] : initTemp[d]) % 10);
            }
        }
        {
            int32_t maxT = (initTemp[0] > initTemp[1]) ? initTemp[0] : initTemp[1];
            if (maxT > kTsensInvalidDeci) __atomic_store_n(&gSocMaxTempDeci, maxT, __ATOMIC_RELEASE);
        }

        uint32_t initMHz[2] = { 0u, 0u };
        uint32_t initMaxMHz[2] = { 0u, 0u };
        for (unsigned d = 0; d < scanDomains; ++d) {
            if (!domValid[d]) continue;
            initMaxMHz[d] = domMHz(d, domTarget[d]);
            initMHz[d] = domCurUnknown[d] ? 0u : domMHz(d, domCur[d]);
            __atomic_store_n(&gCpuLiveMaxMHz[d], initMaxMHz[d], __ATOMIC_RELEASE);
            __atomic_store_n(&gCpuLiveMHz[d], initMHz[d], __ATOMIC_RELEASE);
        }
        printf("BALDUR CpuFreq: dual-cluster DVFS active (load=%d d0_max=%uMHz d1_max=%uMHz boot_boost=%ums panel=%uHz)\n",
               hasCpuLoad ? 1 : 0, domMHz(0, domTarget[0]), domMHz(1, domTarget[1]), bootBoostMs,
               __atomic_load_n(&gPanelHwHz, __ATOMIC_ACQUIRE));
        __atomic_store_n(&gCpuWorkerReady, 1u, __ATOMIC_RELEASE);
        publishCpuSnap(1u, initMHz, initMaxMHz, lastUtil, lastTempDeci,
                       __atomic_load_n(&gPanelHwHz, __ATOMIC_ACQUIRE));

        for (;;) {
            const uint64_t now0 = nowNs();
            const uint32_t profile0 = __atomic_load_n(&gPowerProfile, __ATOMIC_ACQUIRE);
            const bool anyBoost0 =
                (now0 < __atomic_load_n(&gBootBoostUntilNs, __ATOMIC_ACQUIRE)) ||
                (now0 < __atomic_load_n(&gInputBoostUntilNs, __ATOMIC_ACQUIRE)) ||
                (now0 < __atomic_load_n(&gGpuLightUntilNs, __ATOMIC_ACQUIRE)) ||
                (now0 < __atomic_load_n(&gGpuHeavyUntilNs, __ATOMIC_ACQUIRE));
            const bool d0Idle = !domValid[0] || (!domCurUnknown[0] && !domFcMismatch[0] && domCur[0] <= idleLvl[0]);
            const bool d1Idle = !domValid[1] || (!domCurUnknown[1] && !domFcMismatch[1] && domCur[1] <= idleLvl[1]);
            const bool atIdle = !anyBoost0 && d0Idle && d1Idle &&
                                (lastUtil[0] < 10u) && (lastUtil[1] < 10u);
            const uint32_t pollMs = computePollIntervalMs(atIdle, profile0);
            uint64_t deadline = 0;
            clock_interval_to_deadline(pollMs, NSEC_PER_MSEC, &deadline);
            (void)assert_wait_deadline(event_t(&gBoostWait), THREAD_UNINT, deadline);
            thread_block(THREAD_CONTINUE_NULL);

            const uint64_t tNs = nowNs();
            const uint32_t profile = __atomic_load_n(&gPowerProfile, __ATOMIC_ACQUIRE);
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
                if (temp[0] > kTsensInvalidDeci) {
                    lastTempDeci[0] = temp[0];
                    __atomic_store_n(&gCpuLiveTempDeci[0], temp[0], __ATOMIC_RELEASE);
                }
                if (temp[1] > kTsensInvalidDeci) {
                    lastTempDeci[1] = temp[1];
                    __atomic_store_n(&gCpuLiveTempDeci[1], temp[1], __ATOMIC_RELEASE);
                }
                int32_t maxT = (temp[0] > temp[1]) ? temp[0] : temp[1];
                if (maxT > kTsensInvalidDeci) __atomic_store_n(&gSocMaxTempDeci, maxT, __ATOMIC_RELEASE);

                for (unsigned d = 0; d < scanDomains; ++d) {
                    if (!domValid[d]) continue;
                    if (temp[d] <= kTsensInvalidDeci) {
                        /* Bad TSENS read: forbid step-up immediately; after 5 consecutive bad reads drop to conservative floor. */
                        tsensBad[d] = true;
                        if (++badTsensStreak[d] >= 5u && thermalCap[d] > floorLvl[d]) {
                            thermalCap[d] = floorLvl[d];
                            throttled[d] = true;
                            printf("BALDUR CpuFreq: dom%u TSENS invalid x%u -> conservative cap=%u(%uMHz)\n",
                                   d, badTsensStreak[d], thermalCap[d], domMHz(d, thermalCap[d]));
                        }
                        continue;
                    }
                    tsensBad[d] = false;
                    badTsensStreak[d] = 0u;
                    const bool holdActive = (tNs < hotHoldUntilNs[d]);
                    const uint32_t cap = computeThermalCapStep(
                        d, temp[d], profile, thermalCap[d], domTarget[d],
                        floorLvl[d], severeFloorLvl[d], allowClimb, holdActive,
                        domOpps[d], domOppCount[d], tNs, &hotHoldUntilNs[d]);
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

            const bool panelDarkNoExt =
                (baldur_backlight_is_dark != nullptr && baldur_backlight_is_dark()) &&
                !(baldur_ext_display_active != nullptr && baldur_ext_display_active());
            const baldur_cpufreq::StillScreenDecision still = stillState.step(
                stillScreenEnabled, profile, utilOk,
                utilOk ? util[0] : 0u, utilOk ? util[1] : 0u,
                bootBoost, inputBoost, gpuHeavy, panelDarkNoExt);
            __atomic_store_n(&gCpuStillActive, still.stillActive ? 1u : 0u, __ATOMIC_RELEASE);

            for (unsigned d = 0; d < scanDomains; ++d) {
                if (!domValid[d]) continue;
                ++domGetPolls[d];
                const bool needReadback =
                    domCurUnknown[d] ||
                    throttled[d] ||
                    (tsensBad[d] && domReq[d] != domCur[d]) ||
                    (domGetPolls[d] >= 8u) ||
                    ((tNs - domLastGetNs[d]) >= 1000000000ULL) ||
                    (domReq[d] != domCur[d] && (domGetPolls[d] >= 4u || (tNs - domLastGetNs[d]) >= 200000000ULL));
                if (needReadback) {
                    uint32_t gotLvl = 0u;
                    unsigned gotN = 0u;
                    domGetPolls[d] = 0u;
                    domLastGetNs[d] = tNs;
                    if (scmiGetLevel(d, &gotLvl, &gotN) == 0 && gotN >= 1u) {
                        const bool hadReq = domReqValid[d];
                        const bool fcIgnoredDown = (hadReq && domReq[d] < gotLvl);
                        domCur[d] = gotLvl;
                        domCurUnknown[d] = false;
                        if (!hadReq) {
                            domReq[d] = gotLvl;
                            domReqValid[d] = true;
                        } else if (fcIgnoredDown) {
                            domFcMismatch[d] = true;
                        } else if (domReq[d] == gotLvl) {
                            domFcMismatch[d] = false;
                        }
                    } else {
                        domCurUnknown[d] = true;
                    }
                }

                const uint32_t effCap = clampSnap(
                    d, computeEffectiveCap(thermalCap[d], profile, bootBoost,
                                           saveCapLvl[d], bootCapLvl[d], domTarget[d]));

                if (domCurUnknown[d]) {
                    // Never step up when actual hardware level is unknown; only drop to verified lowest level in thermal emergency.
                    if (!tsensBad[d] && lastTempDeci[d] >= kEmergDeci) {
                        const uint32_t safeMin = (idleLvl[d] <= effCap) ? idleLvl[d] : effCap;
                        if (domIndexed[d] ? (domOppCount[d] > 0u) : (safeMin > 0u)) {
                            (void)setDomainLevel(d, safeMin, true);
                            domGetPolls[d] = 0u;
                            domLastGetNs[d] = tNs;
                        }
                    }
                    __atomic_store_n(&gCpuLiveMHz[d], domCurUnknown[d] ? 0u : domMHz(d, domCur[d]), __ATOMIC_RELEASE);
                    continue;
                }

                const uint32_t curUtil = utilOk ? util[d] : 0u;
                const uint32_t inFl = (profile == kProfilePerformance) ? perfInputFloor[d]
                                    : (profile == kProfilePowersave)   ? saveInputFloor[d] : inputFloor[d];
                const uint32_t glFl = (profile == kProfilePerformance) ? perfGpuLightFloor[d]
                                    : (profile == kProfilePowersave)   ? saveGpuLightFloor[d] : gpuLightFloor[d];
                const uint32_t ghFl = (profile == kProfilePerformance) ? perfGpuHeavyFloor[d]
                                    : (profile == kProfilePowersave)   ? saveGpuHeavyFloor[d] : gpuHeavyFloor[d];
                const uint32_t effBalPMinFloor = still.suppressBalPMin ? idleLvl[1] : balPMinFloor;
                const bool effGpuLight = gpuLight && !still.suppressGpuLight;
                const uint32_t floor = clampSnap(
                    d, computeDomainFloor(
                        d, profile, curUtil, idleLvl[d], effCap,
                        bootBoost, inputBoost, effGpuLight, gpuHeavy,
                        perfMinFloor[d], effBalPMinFloor, inFl, glFl, ghFl));

                const uint32_t curRef = domFcMismatch[d]
                    ? domCur[d]
                    : (domReqValid[d] ? domReq[d] : domCur[d]);
                uint32_t want = floor;
                if (utilOk) {
                    const uint32_t maxBoostThresh =
                        (profile == kProfilePerformance) ? ((d == 1u) ? 55u : 50u)
                      : (profile == kProfilePowersave)   ? ((d == 1u) ? 85u : 80u)
                                                         : ((d == 1u) ? 70u : 65u);
                    if (curUtil >= maxBoostThresh) {
                        want = effCap;
                        downHold[d] = 0u;
                    } else if (curUtil >= 12u) {
                        const uint32_t rampBase = pctLvl(d, 40u);
                        const uint32_t base = (domCur[d] > rampBase) ? domCur[d] : rampBase;
                        const uint64_t need64 = ((uint64_t)base * (uint64_t)curUtil + 49ULL) / 50ULL;
                        uint32_t need = (need64 > (uint64_t)effCap) ? effCap : (uint32_t)need64;
                        if (need < idleLvl[d]) need = idleLvl[d];
                        need = clampSnap(d, need);
                        if (need > want) want = need;
                    }
                } else if (inputBoost || effGpuLight || gpuHeavy) {
                    want = effCap;
                }

                want = clampSnap(d, want);
                if (want > effCap) want = effCap;
                const bool capBreach = (domCur[d] > effCap);
                if (capBreach) {
                    /* Thermal, powersave, or boot cap breach: drop immediately, never delay behind downHold. */
                    want = effCap;
                    downHold[d] = 0u;
                } else if (want < curRef) {
                    const bool trulyIdle = (!bootBoost && !inputBoost && !gpuHeavy &&
                                            (curUtil < 12u || still.fastStepDown));
                    const uint32_t holdNeed =
                        (profile == kProfilePerformance) ? (trulyIdle ? 2u : 4u)
                      : (profile == kProfilePowersave)   ? 1u
                                                         : (trulyIdle ? 1u : 2u);
                    if (++downHold[d] < holdNeed) {
                        want = curRef;
                    } else {
                        downHold[d] = 0u;
                        const uint32_t diff = curRef - want;
                        const uint32_t step = (profile == kProfilePowersave)
                            ? (diff > 10u ? 10u : diff)
                            : (trulyIdle ? (diff > 8u ? 8u : diff) : (diff > 4u ? 2u : 1u));
                        want = oppStepLevel(domOpps[d], domOppCount[d], curRef,
                                            -(int)step, want, effCap);
                    }
                } else {
                    downHold[d] = 0u;
                }
                /* Final safety invariants: never exceed active cap, and never step up (or undo a lower request) on invalid TSENS. */
                if (want > effCap) want = effCap;
                if (tsensBad[d]) {
                    uint32_t safeCeiling = domCur[d];
                    if (domReqValid[d] && domReq[d] < safeCeiling) {
                        safeCeiling = domReq[d];
                    }
                    if (want > safeCeiling) want = safeCeiling;
                }

                const bool verifyWrite = capBreach || throttled[d] || domFcMismatch[d];
                const bool needWrite = capBreach ||
                                       (want != domReq[d]) ||
                                       (domFcMismatch[d] && want < domCur[d]);
                if (needWrite) {
                    (void)setDomainLevel(d, want, verifyWrite);
                    if (verifyWrite) {
                        domGetPolls[d] = 0u;
                        domLastGetNs[d] = tNs;
                    }
                }
                __atomic_store_n(&gCpuLiveMHz[d], domCurUnknown[d] ? 0u : domMHz(d, domCur[d]), __ATOMIC_RELEASE);
            }
            const uint32_t liveMHz[2] = {
                domCurUnknown[0] ? 0u : domMHz(0, domCur[0]),
                domCurUnknown[1] ? 0u : domMHz(1, domCur[1]),
            };
            const uint32_t maxMHz[2]  = { domMHz(0, domTarget[0]), domMHz(1, domTarget[1]) };
            publishCpuSnap(1u, liveMHz, maxMHz, lastUtil, lastTempDeci,
                           __atomic_load_n(&gPanelHwHz, __ATOMIC_ACQUIRE));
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
    const CpuTelemetrySnapshot snap = readCpuSnap();
    out[0] = snap.mhz[0];
    out[1] = snap.maxMHz[0];
    out[2] = snap.utilPct[0];
    out[3] = (uint32_t)snap.tempDeci[0];
    out[4] = snap.mhz[1];
    out[5] = snap.maxMHz[1];
    out[6] = snap.utilPct[1];
    out[7] = (uint32_t)snap.tempDeci[1];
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

static int baldur_power_profile_sysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    int val = (int)__atomic_load_n(&gPowerProfile, __ATOMIC_ACQUIRE);
    const int err = SYSCTL_OUT(req, &val, sizeof(val));
    if (err || !req->newptr) return err;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (req->newlen != sizeof(val)) return EINVAL;
    const int inErr = SYSCTL_IN(req, &val, sizeof(val));
    if (inErr) return inErr;
    if (val < (int)kProfileBalanced || val > (int)kProfilePowersave) return EINVAL;
    if (__atomic_load_n(&gCpuWorkerReady, __ATOMIC_ACQUIRE) == 0u) return ENXIO;
    if (!gBgMcoreLock) return ENXIO;
    IOLockLock(gBgMcoreLock);
    __atomic_store_n(&gPowerProfile, (uint32_t)val, __ATOMIC_RELEASE);
    if (gCpuSnapLock) {
        IOSimpleLockLock(gCpuSnapLock);
        gCpuSnap.profile = (uint32_t)val;
        IOSimpleLockUnlock(gCpuSnapLock);
    }
    bgMcoreOnProfileChange(gBgMcorePolicy, (uint32_t)val);
    applyBgMcorePolicyLocked();
    const int applied = gBgMcorePolicy.applied;
    IOLockUnlock(gBgMcoreLock);
    thread_wakeup(event_t(&gBoostWait));
    printf("BALDUR CpuFreq: power_profile=%d (%s) bg_mcore=%d\n",
           val, val == (int)kProfilePerformance ? "performance"
              : val == (int)kProfilePowersave   ? "powersave" : "balanced",
           applied);
    return 0;
}

static int baldur_bg_mcore_sysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    int val = (int)__atomic_load_n(&gBgMcoreActive, __ATOMIC_ACQUIRE);
    const int err = SYSCTL_OUT(req, &val, sizeof(val));
    if (err || !req->newptr) return err;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (req->newlen != sizeof(val)) return EINVAL;
    const int inErr = SYSCTL_IN(req, &val, sizeof(val));
    if (inErr) return inErr;
    if (val < 0 || val > 1) return EINVAL;
    if (!gBgMcoreLock) return ENXIO;
    IOLockLock(gBgMcoreLock);
    (void)bgMcoreSetManual(gBgMcorePolicy, (uint32_t)val);
    applyBgMcorePolicyLocked();
    const bool available = gBgMcorePolicy.applied >= 0;
    const bool bootOvr = gBgMcorePolicy.bootOverride;
    IOLockUnlock(gBgMcoreLock);
    if (!available) return ENOTSUP;
    printf("BALDUR CpuFreq: bg_mcore=%d (%s, boot_override=%u)\n",
           val, val ? "idle M-core preferred" : "P-core allowed", bootOvr ? 1u : 0u);
    return 0;
}

static int baldur_cpu_info_sysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    if (gBgMcoreLock) IOLockLock(gBgMcoreLock);
    const CpuTelemetrySnapshot snap = readCpuSnap();
    const uint32_t requested = gBgMcorePolicy.active;
    const int bgMcore = gBgMcorePolicy.applied;
    if (gBgMcoreLock) IOLockUnlock(gBgMcoreLock);
    const uint32_t diagStage = __atomic_load_n(&gCpuDiagStage, __ATOMIC_ACQUIRE);
    const int32_t  diagRc    = __atomic_load_n(&gCpuDiagRc, __ATOMIC_ACQUIRE);
    const uint32_t diagVer   = __atomic_load_n(&gCpuDiagPerfVer, __ATOMIC_ACQUIRE);
    const uint32_t diagF0    = __atomic_load_n(&gCpuDiagFlags[0], __ATOMIC_ACQUIRE);
    const uint32_t diagF1    = __atomic_load_n(&gCpuDiagFlags[1], __ATOMIC_ACQUIRE);
    const uint32_t diagO0    = __atomic_load_n(&gCpuDiagOpps[0], __ATOMIC_ACQUIRE);
    const uint32_t diagO1    = __atomic_load_n(&gCpuDiagOpps[1], __ATOMIC_ACQUIRE);
    const uint32_t stillNow  = __atomic_load_n(&gCpuStillActive, __ATOMIC_ACQUIRE);
    char text[448];
    int n;
    if (snap.ready) {
        n = snprintf(text, sizeof(text),
                     "d0_mhz=%u d0_max=%u d0_util=%u d0_temp_dc=%d "
                     "d1_mhz=%u d1_max=%u d1_util=%u d1_temp_dc=%d profile=%u hz=%u ready=%u opps=%u/%u ver=0x%x bg_mcore=%d bg_mcore_requested=%u still=%u\n",
                     snap.mhz[0], snap.maxMHz[0], snap.utilPct[0], snap.tempDeci[0],
                     snap.mhz[1], snap.maxMHz[1], snap.utilPct[1], snap.tempDeci[1],
                     snap.profile, snap.panelHz, snap.ready, diagO0, diagO1, diagVer, bgMcore, requested, stillNow);
    } else {
        n = snprintf(text, sizeof(text),
                     "d0_mhz=%u d0_max=%u d0_util=%u d0_temp_dc=%d "
                     "d1_mhz=%u d1_max=%u d1_util=%u d1_temp_dc=%d profile=%u hz=%u ready=%u "
                     "stage=%u rc=%d ver=0x%x f=0x%x/0x%x opps=%u/%u bg_mcore=%d bg_mcore_requested=%u\n",
                     snap.mhz[0], snap.maxMHz[0], snap.utilPct[0], snap.tempDeci[0],
                     snap.mhz[1], snap.maxMHz[1], snap.utilPct[1], snap.tempDeci[1],
                     snap.profile, snap.panelHz, snap.ready,
                     diagStage, diagRc, diagVer, diagF0, diagF1, diagO0, diagO1, bgMcore, requested);
    }
    if (n < 0) {
        text[0] = '\0';
        n = 0;
    }
    const size_t len = ((size_t)n < sizeof(text)) ? (size_t)n + 1 : sizeof(text);
    return SYSCTL_OUT(req, text, len);
}

static struct sysctl_oid gPowerProfileOid;
static struct sysctl_oid gBgMcoreOid;
static struct sysctl_oid gCpuInfoOid;
static bool gCpuSysctlsReg = false;

static void registerCpuSysctls() {
    if (gCpuSysctlsReg) return;
    gPowerProfileOid.oid_parent = &sysctl__kern_children;
    gPowerProfileOid.oid_number = OID_AUTO;
    gPowerProfileOid.oid_kind = (int)(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gPowerProfileOid.oid_name = "baldur_power_profile";
    gPowerProfileOid.oid_handler = baldur_power_profile_sysctl;
    gPowerProfileOid.oid_fmt = "I";
    gPowerProfileOid.oid_descr = "BALDUR CPU power profile (0=balanced, 1=performance, 2=powersave)";
    gPowerProfileOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gPowerProfileOid);

    gBgMcoreOid.oid_parent = &sysctl__kern_children;
    gBgMcoreOid.oid_number = OID_AUTO;
    gBgMcoreOid.oid_kind = (int)(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gBgMcoreOid.oid_name = "baldur_bg_mcore";
    gBgMcoreOid.oid_handler = baldur_bg_mcore_sysctl;
    gBgMcoreOid.oid_fmt = "I";
    gBgMcoreOid.oid_descr = "Utility/Background dispatch (-1 unavailable, 0 unrestricted, 1 prefer idle M cores)";
    gBgMcoreOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gBgMcoreOid);

    gCpuInfoOid.oid_parent = &sysctl__kern_children;
    gCpuInfoOid.oid_number = OID_AUTO;
    gCpuInfoOid.oid_kind = (int)(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gCpuInfoOid.oid_name = "baldur_cpu_info";
    gCpuInfoOid.oid_handler = baldur_cpu_info_sysctl;
    gCpuInfoOid.oid_fmt = "A";
    gCpuInfoOid.oid_descr = "BALDUR CPU frequency, thermal and profile telemetry";
    gCpuInfoOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gCpuInfoOid);
    gCpuSysctlsReg = true;
}

extern "C" void baldur_cpufreq_probe(void) {
    static volatile uint32_t gStarted = 0;
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL)) return;

    if (!gCpuSnapLock) gCpuSnapLock = IOSimpleLockAlloc();
    if (!gBgMcoreLock) gBgMcoreLock = IOLockAlloc();
    unsigned profArg = 0u;
    if (PE_parse_boot_argn("baldur-power-profile", &profArg, sizeof(profArg)) &&
        profArg <= kProfilePowersave) {
        __atomic_store_n(&gPowerProfile, profArg, __ATOMIC_RELEASE);
        if (gCpuSnapLock) {
            IOSimpleLockLock(gCpuSnapLock);
            gCpuSnap.profile = profArg;
            IOSimpleLockUnlock(gCpuSnapLock);
        }
    } else {
        profArg = kProfileBalanced;
    }
    uint32_t bgArg = 0u;
    const bool hasBgArg = (PE_parse_boot_argn("baldur-bg-mcore", &bgArg, sizeof(bgArg)) != 0);
    if (gBgMcoreLock) {
        IOLockLock(gBgMcoreLock);
        gBgMcorePolicy = bgMcoreInit(profArg, hasBgArg, bgArg);
        applyBgMcorePolicyLocked();
        IOLockUnlock(gBgMcoreLock);
    } else {
        gBgMcorePolicy = bgMcoreInit(profArg, hasBgArg, bgArg);
    }
    registerCpuSysctls();

    unsigned mode = 2u;  // Default ON: SM8850P dual-cluster DVFS + thermal guard
    (void)PE_parse_boot_argn("cpufreq", &mode, sizeof(mode));
    if (mode == 0u) return;

    thread_t th = nullptr;
    if (kernel_thread_start(cpufreqWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)), &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}
