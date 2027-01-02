// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BALDUR (Lenovo Legion Tab Y700 Gen 5 / TB323FU, SM8850P / Kaanapali)
 * Official UniXNU/Ath12kWifi (Linux ath12k + mac80211 + cfg80211) runtime
 * for Qualcomm WCN7860 "Peach v2" (PCIe0 17cb:110e).
 *
 * Bridges:
 *   - BaldurWifiHw.c: verified TB323FU RPMh/TLMM/PCIe0 Gen3 x2/BAR0/SMMU SID 0x1401
 *   - BaldurWifiFirmware.c: direct UFS modem_a/modem_b FAT32 firmware reader
 *   - BaldurWifiNet.cpp: macOS 27.3 en0 IO80211 / Apple80211 interface
 *   - DesignWare PCIe0 iMSI on GIC SPI 141 (INTID 173) with automatic polling fallback
 *   - Official NW_CONTROL_NAME kern_control socket
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/clock.h>
#include <kern/cpu_data.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/c++/OSData.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/kern_control.h>
#include <sys/kern_control_private.h>
#include <sys/kpi_mbuf.h>
#include <sys/sysctl.h>
#include <stdarg.h>
#include <stdint.h>
#include <string.h>

#include "BaldurWifi.h"
#include "BaldurWifiHw.h"
#include "nw_abi.h"
#include "nw_control_endpoint.h"

SYSCTL_DECL(_kern);

extern "C" IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                                      uint32_t *readback, uint64_t *router) __attribute__((weak_import));
extern "C" IOReturn armcpu_spi_mask(uint32_t intid, bool masked) __attribute__((weak_import));
extern "C" bool baldur_display_is_on(void) __attribute__((weak_import));
extern "C" int nw_ath12k_power_save(uint32_t how);
extern "C" boolean_t preemption_enabled(void);
extern "C" kern_return_t thread_terminate(thread_t);
extern "C" void _disable_preemption(void);
extern "C" void _enable_preemption(void);

namespace {

constexpr uint32_t kMsiAddrLo  = 0x820u;
constexpr uint32_t kMsiAddrHi  = 0x824u;
constexpr uint32_t kMsiEnable0 = 0x828u;
constexpr uint32_t kMsiMask0   = 0x82cu;
constexpr uint32_t kMsiStatus0 = 0x830u;
constexpr uint32_t kMsiSpi     = 141u; /* SM8850 PCIe0 msi0 */

constexpr unsigned kArenaBlocks = 32768u;
struct Arena {
    uint8_t *va = nullptr;
    uint64_t iova = 0;
    size_t bytes = 0;
    struct Block { uint32_t off, size; bool used; } *blocks = nullptr;
    unsigned count = 0;
    size_t used = 0, peak = 0;
    unsigned failures = 0;
} gArena;

volatile uint32_t *gDbi = nullptr;
volatile uint32_t *gNwBar = nullptr;
uint32_t gStarted = 0;
int gBootMode = 0;
int gLastErr = 0;
uint32_t gDiagPhase = 0;
const char *gDiagStep = "init";
bool gNetRadioReady = false;
volatile int gWifiSettled = 0;

volatile uint32_t gMsiPending = 0;
volatile uint32_t gMsiWake = 0;
volatile uint32_t gMsiCount = 0;
volatile uint32_t gMsiBits = 0;
volatile uint32_t gMsiEmpty = 0;
volatile uint32_t gMsiStorms = 0;
volatile uint32_t gMsiAttached = 0;
volatile uint32_t gMsiSpiOwned = 0;
volatile uint32_t gMsiTrusted = 0;
volatile uint32_t gMsiConsumed = 0;
volatile uint32_t gMsiLastStatus = 0;
volatile uint32_t gMsiLastConsumed = 0;
volatile uint32_t gMsiSameRun = 0;
volatile uint64_t gMsiWinStartMs = 0;
volatile uint32_t gMsiWinIrqs = 0;
volatile uint32_t gMsiWinConsumed = 0;
volatile int32_t gMsiAttachRc = -1;
volatile uint32_t gMsiReadback = 0;
volatile uint32_t gMsiHwStatus = 0;
volatile uint32_t gMsiParfStatus = 0;
volatile uint32_t gMsiParfMask = 0;
volatile uint32_t gMsiTrustRevokes = 0;
uint64_t gHealthAt = 0;

volatile uint64_t gPollTicks = 0;
volatile uint64_t gDmaAllocations = 0;
volatile uint64_t gLastActivityMs = 0;
volatile uint32_t gPsMode = 0u;      /* baldur-wifi-ps: 0=off (default: reliable SSH/ARP on dark screen), 1=auto, 2=always on STA_UP */
volatile uint32_t gPsNetHint = 0u;   /* Apple80211 kPowerSave hint (0..2) */
volatile uint32_t gPsActive = 0u;    /* last successful STA PS WMI submission, no firmware acknowledgement */
volatile int32_t gPsStations = 0;
volatile uint32_t gPsFailures = 0u;
volatile int32_t gPsLastRc = 0;
volatile uint32_t gStopEpoch = 0u;
volatile uint32_t gQuiescing = 0u;
volatile uint32_t gHwTeardownOwner = 0u; /* 0=none, 1=in-progress, 2=done-clean, 3=done-emergency */
volatile uint32_t gWorkerExited = 0u;
volatile uint32_t gSleepPauseSeq = 0u;
volatile uint32_t gSleepPauseReqGen = 0u;
volatile uint32_t gSleepPauseAckGen = 0u;
volatile uint32_t gSleepPauseResult = 0u;  /* 0=pending, 1=paused OK, 2=failed/cancelled */
volatile uint32_t gSleepPaused = 0u;
volatile uint32_t gHwTouched = 0u;
thread_t gWorkerThread = nullptr;
IONotifier *gPmNotifier = nullptr;

struct WifiSnapshot {
    uint64_t seq;
    uint64_t timestampMs;
    uint64_t pollTicks;
    uint64_t dmaAllocations;
    size_t dmaUsedMb;
    size_t dmaTotalMb;
    uint32_t stage;
    uint32_t staState;
    uint32_t bssCount;
    uint32_t diagPhase;
    uint32_t msiAttached;
    uint32_t msiTrusted;
    uint32_t msiIrqs;
    uint32_t msiBits;
    uint32_t msiStorms;
    uint32_t msiReadback;
    uint32_t msiHwStatus;
    uint32_t msiParfMask;
    uint32_t msiTrustRevokes;
    int32_t msiAttachRc;
    uint32_t psMode;
    uint32_t psActive;
    uint32_t psFailures;
    uint32_t quiesced;
    int32_t psStations;
    int32_t psLastRc;
    int32_t lastErr;
    const char *diagStep;
    bool radioReady;
    bool valid;
};
IOLock *gSnapLock = nullptr;
WifiSnapshot gSnap = {};

struct sysctl_oid gWifiOid;
struct sysctl_oid gWifiPsOid;
bool gWifiSysctlsReg = false;

uint64_t pNowNs(void)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

uint64_t pBootNs(void)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_continuous_time(), &ns);
    return ns;
}

uint64_t pNowMs(void) { return pNowNs() / 1000000ull; }
void pBusyDelayUs(unsigned int us) { IODelay(us); }
bool msiAttached(void) { return __atomic_load_n(&gMsiAttached, __ATOMIC_ACQUIRE) != 0u; }
bool msiTrusted(void) {
    return msiAttached() && __atomic_load_n(&gMsiTrusted, __ATOMIC_ACQUIRE) != 0u;
}
bool stopRequested(uint32_t startEpoch) {
    return __atomic_load_n(&gStopEpoch, __ATOMIC_ACQUIRE) != startEpoch ||
           __atomic_load_n(&gQuiescing, __ATOMIC_ACQUIRE) != 0u;
}
bool canBlockNow(void) {
    return !ml_at_interrupt_context() && ml_get_interrupts_enabled() && preemption_enabled();
}

void publishSnapshot(uint32_t staState, uint32_t bssCount)
{
    if (!gSnapLock || !canBlockNow()) return;
    WifiSnapshot s = {};
    s.timestampMs = pNowMs();
    s.pollTicks = __atomic_load_n(&gPollTicks, __ATOMIC_RELAXED);
    s.dmaAllocations = __atomic_load_n(&gDmaAllocations, __ATOMIC_RELAXED);
    s.dmaUsedMb = gArena.used >> 20;
    s.dmaTotalMb = gArena.bytes >> 20;
    s.stage = nw_wifi_stats.stage;
    s.staState = staState;
    s.bssCount = bssCount;
    s.diagPhase = gNetRadioReady ? (10u + nw_wifi_stats.stage) : gDiagPhase;
    s.msiAttached = msiAttached() ? 1u : 0u;
    s.msiTrusted = msiTrusted() ? 1u : 0u;
    s.msiIrqs = __atomic_load_n(&gMsiCount, __ATOMIC_RELAXED);
    s.msiBits = __atomic_load_n(&gMsiBits, __ATOMIC_RELAXED);
    s.msiStorms = __atomic_load_n(&gMsiStorms, __ATOMIC_RELAXED);
    s.msiAttachRc = __atomic_load_n(&gMsiAttachRc, __ATOMIC_RELAXED);
    s.msiReadback = __atomic_load_n(&gMsiReadback, __ATOMIC_RELAXED);
    s.msiHwStatus = __atomic_load_n(&gMsiHwStatus, __ATOMIC_RELAXED);
    s.msiParfMask = __atomic_load_n(&gMsiParfMask, __ATOMIC_RELAXED);
    s.msiTrustRevokes = __atomic_load_n(&gMsiTrustRevokes, __ATOMIC_RELAXED);
    s.psMode = __atomic_load_n(&gPsMode, __ATOMIC_RELAXED);
    s.psActive = __atomic_load_n(&gPsActive, __ATOMIC_RELAXED);
    s.psFailures = __atomic_load_n(&gPsFailures, __ATOMIC_RELAXED);
    s.quiesced = __atomic_load_n(&gQuiescing, __ATOMIC_RELAXED);
    s.psStations = __atomic_load_n(&gPsStations, __ATOMIC_RELAXED);
    s.psLastRc = __atomic_load_n(&gPsLastRc, __ATOMIC_RELAXED);
    s.lastErr = gLastErr ? gLastErr : nw_wifi_stats.last_err;
    s.diagStep = gDiagStep;
    s.radioReady = gNetRadioReady;
    s.valid = true;

    IOLockLock(gSnapLock);
    s.seq = gSnap.seq + 1ull;
    gSnap = s;
    IOLockUnlock(gSnapLock);
}

bool hasSubstr(const char *s, const char *w)
{
    if (!s || !w) return false;
    for (; *s; ++s) {
        size_t k = 0;
        while (w[k] && s[k] == w[k]) ++k;
        if (!w[k]) return true;
    }
    return false;
}

void pLog(int level, const char *line)
{
    if (!line) return;
    if (hasSubstr(line, "chan scan list") || hasSubstr(line, "mac channel [")) return;
    if (level >= 7 && (hasSubstr(line, "htc rx completion") || hasSubstr(line, "rx ce pipe") ||
                       hasSubstr(line, "ext irq:") || hasSubstr(line, "event mgmt rx") ||
                       hasSubstr(line, "mgmt rx event") || hasSubstr(line, "chan info vdev_id") ||
                       hasSubstr(line, "scan event foreign channel"))) {
        return;
    }
    static uint32_t recent[16] = {};
    static uint32_t recentAt[16] = {};
    uint32_t h = 2166136261u;
    for (const char *c = line; *c; ++c) h = (h ^ static_cast<uint8_t>(*c)) * 16777619u;
    h ^= static_cast<uint32_t>(level);
    const uint32_t now = static_cast<uint32_t>(pNowMs());
    for (unsigned i = 0; i < 16u; ++i) {
        if (recent[i] == h && (now - recentAt[i]) < 20000u) return;
    }
    memmove(&recent[1], &recent[0], sizeof(recent) - sizeof(recent[0]));
    memmove(&recentAt[1], &recentAt[0], sizeof(recentAt) - sizeof(recentAt[0]));
    recent[0] = h;
    recentAt[0] = now;

    if (level <= 6) {
        printf("[BALDUR-WIFI] nw(%d): %.140s\n", level, line);
    }

    static bool rddmShown = false;
    if (!rddmShown && hasSubstr(line, "MHI_CB_EE_RDDM")) {
        rddmShown = true;
        uint32_t f[10] = {};
        if (baldur_wifi_hw_fault(f)) {
            printf("[BALDUR-WIFI] RDDM smmu gfsr=%08x cb-fsr=%08x far=%08x%08x fsynr0=%08x sctlr=%08x\n",
                   f[0], f[2], f[4], f[3], f[5], f[6]);
        }
    }
}

void msiWait(unsigned ms)
{
    if (__atomic_exchange_n(&gMsiWake, 0u, __ATOMIC_ACQ_REL)) return;
    assert_wait_timeout(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gMsiWake)),
                        THREAD_UNINT, ms, NSEC_PER_MSEC);
    if (__atomic_exchange_n(&gMsiWake, 0u, __ATOMIC_ACQ_REL)) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return;
    }
    thread_block(THREAD_CONTINUE_NULL);
    __atomic_store_n(&gMsiWake, 0u, __ATOMIC_RELEASE);
}

void pSleepMs(unsigned int ms)
{
    if (msiAttached() && ms > 0u) msiWait(ms);
    else IOSleep(ms);
}

void msiDisableHw(void)
{
    __atomic_store_n(&gMsiAttached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiTrusted, 0u, __ATOMIC_RELEASE);
    if (gDbi && baldur_wifi_hw_dbi_ok()) {
        (void)baldur_wifi_hw_msi_parf_enable(0);
        gDbi[kMsiEnable0 / 4u] = 0u;
        gDbi[kMsiMask0 / 4u] = 0xffffffffu;
        gDbi[kMsiStatus0 / 4u] = 0xffffffffu;
        (void)gDbi[kMsiStatus0 / 4u];
        __asm__ volatile("dsb sy" ::: "memory");
        uint32_t parfSt = 0u, parfMk = 0u;
        if (baldur_wifi_hw_msi_parf_diag(&parfSt, &parfMk) == 0) {
            __atomic_store_n(&gMsiParfStatus, parfSt, __ATOMIC_RELAXED);
            __atomic_store_n(&gMsiParfMask, parfMk, __ATOMIC_RELAXED);
        }
    }
    /* Only mask GIC SPI 141 (INTID 173) if Wi-Fi actually attached and owns it. */
    if (__atomic_load_n(&gMsiSpiOwned, __ATOMIC_ACQUIRE) && armcpu_spi_mask) {
        (void)armcpu_spi_mask(32u + kMsiSpi, true);
    }
}

/* Admission and close share one atomic word. An already dispatched ISR that
 * arrives after close cannot touch DBI. Never hold a reference across SPI attach. */
constexpr uint32_t kMsiClosed = 1u << 31;
constexpr uint32_t kMsiDeferred = 1u << 30;
volatile uint32_t gMsiGate = 0u;

void wifiFinishStop(bool assertReset, bool emergency, const char *reason)
{
    msiDisableHw();
    if (__atomic_load_n(&gHwTouched, __ATOMIC_ACQUIRE)) {
        const int err = baldur_wifi_hw_quiesce_ex(assertReset ? 1 : 0, emergency ? 1 : 0);
        if (err) {
            printf("[BALDUR-WIFI] hw teardown (%s, emerg=%u) err=%d\n",
                   reason ? reason : "stop", emergency ? 1u : 0u, err);
        }
    }
    __atomic_store_n(&gHwTeardownOwner, emergency ? 3u : 2u, __ATOMIC_RELEASE);
}

struct MsiAccess {
    bool held = false;
    MsiAccess() {
        uint32_t v = __atomic_load_n(&gMsiGate, __ATOMIC_ACQUIRE);
        while (!(v & kMsiClosed)) {
            if (__atomic_compare_exchange_n(&gMsiGate, &v, v + 1u, false,
                                             __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                held = true;
                break;
            }
        }
    }
    ~MsiAccess() {
        if (held && __atomic_fetch_sub(&gMsiGate, 1u, __ATOMIC_ACQ_REL) ==
                        (kMsiClosed | kMsiDeferred | 1u))
            wifiFinishStop(true, true, "deferred MSI drain");
    }
};

void wifiStopHardwareOnce(bool assertReset, bool emergency, const char *reason)
{
    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gHwTeardownOwner, &expected, 1u,
                                     false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return;
    __atomic_fetch_or(&gMsiGate, kMsiClosed, __ATOMIC_ACQ_REL);
    if (__atomic_load_n(&gMsiSpiOwned, __ATOMIC_ACQUIRE) && armcpu_spi_mask)
        (void)armcpu_spi_mask(32u + kMsiSpi, true);
    for (unsigned i = 0; i < 1000u; ++i) {
        if (__atomic_load_n(&gMsiGate, __ATOMIC_ACQUIRE) == kMsiClosed) {
            wifiFinishStop(assertReset, emergency, reason);
            return;
        }
        IODelay(1);
    }
    /* A preempted reader may share our CPU. Hand emergency teardown to the
     * last reader instead of cutting its clocks or spinning indefinitely. */
    if (__atomic_fetch_or(&gMsiGate, kMsiDeferred, __ATOMIC_ACQ_REL) == kMsiClosed)
        wifiFinishStop(assertReset, emergency, reason);
}

void wifiFaultTerminate(const char *reason)
{
    __atomic_add_fetch(&gStopEpoch, 1u, __ATOMIC_ACQ_REL);
    __atomic_store_n(&gQuiescing, 1u, __ATOMIC_RELEASE);
    gNetRadioReady = false;
    baldur_wifi_net_quiesce_sync(canBlockNow() ? 1 : 0);
    wifiStopHardwareOnce(true, !canBlockNow(), reason);
    publishSnapshot(0u, 0u);
    __atomic_store_n(&gWorkerExited, 1u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

void boardHealth(void)
{
    if (__atomic_load_n(&gQuiescing, __ATOMIC_ACQUIRE)) return;
    const uint64_t now = pNowMs();
    if (now < gHealthAt) return;
    gHealthAt = now + 100ull;
    const int err = baldur_wifi_hw_health();
    if (!err) return;
    gLastErr = err;
    gDiagStep = "hw health fault";
    uint32_t f[10] = {};
    if (baldur_wifi_hw_fault(f)) {
        printf("[BALDUR-WIFI] board stopped (%d): gfsr=%08x cb-fsr=%08x far=%08x%08x fsynr0=%08x sctlr=%08x\n",
               err, f[0], f[2], f[4], f[3], f[5], f[6]);
    } else {
        printf("[BALDUR-WIFI] board stopped (%d)\n", err);
    }
    wifiFaultTerminate("boardHealth");
}

void pPoll(void)
{
    /* lx_pump samples polling immediately after this callback. Force one
     * full dispatch per second even if only RX lost its interrupt. */
    static uint64_t nextSweepMs = 0;
    const uint64_t now = pNowMs();
    const bool sweep = now >= nextSweepMs;
    if (sweep) nextSweepMs = now + 1000ull;
    nw_wifi_irq_mode(msiTrusted() && !sweep ? 1 : 0);
    const uint32_t pending = __atomic_exchange_n(&gMsiPending, 0u, __ATOMIC_ACQ_REL);
    if (pending) {
        __atomic_fetch_add(&gMsiConsumed, 1u, __ATOMIC_RELEASE);
        nw_wifi_irq_pending(pending);
    }
    boardHealth();
    nw_wifi_poll();
}

void pHalt(void)
{
    printf("[BALDUR-WIFI] Ath12kWifi halt requested; isolating hardware once\n");
    gDiagStep = "ath12k halt";
    wifiFaultTerminate("pHalt");
}

void *pAlloc(size_t n)
{
    uint8_t *p = static_cast<uint8_t *>(IOMallocData(n + 16u));
    if (!p) return nullptr;
    *reinterpret_cast<size_t *>(p) = n + 16u;
    return p + 16u;
}

void pFree(void *q)
{
    if (!q) return;
    uint8_t *p = static_cast<uint8_t *>(q) - 16u;
    IOFreeData(p, *reinterpret_cast<size_t *>(p));
}

bool arenaInit(const baldur_wifi_arena &a)
{
    if (!a.va || !a.bytes) return false;
    if (!gArena.blocks) {
        gArena.blocks = static_cast<Arena::Block *>(IOMallocData(kArenaBlocks * sizeof(Arena::Block)));
    }
    if (!gArena.blocks) return false;
    gArena.va = a.va;
    gArena.iova = a.iova;
    gArena.bytes = a.bytes;
    /* Reserve page 0 (4 KiB) as the DesignWare iMSI inbound write sink. */
    gArena.blocks[0] = {4096u, static_cast<uint32_t>(gArena.bytes - 4096u), false};
    gArena.count = 1u;
    gArena.used = gArena.peak = 4096u;
    gArena.failures = 0u;
    bzero(gArena.va, gArena.bytes);
    __asm__ volatile("dsb sy" ::: "memory");
    return true;
}

void *pDmaAlloc(size_t n, uint64_t *bus)
{
    n = (n + 63u) & ~static_cast<size_t>(63u);
    if (n >= 4096u) n = (n + 4095u) & ~static_cast<size_t>(4095u);
    uint32_t align = 64u;
    if (n >= 4096u) {
        align = 4096u;
        while (align < n) align <<= 1;
    }
    for (unsigned i = 0; i < gArena.count; ++i) {
        Arena::Block &b = gArena.blocks[i];
        if (b.used) continue;
        const uint32_t start = (b.off + align - 1u) & ~(align - 1u);
        const uint32_t pad = start - b.off;
        if (b.size < pad + n) continue;
        const bool tail = b.size > pad + n;
        const unsigned extra = (pad ? 1u : 0u) + (tail ? 1u : 0u);
        if (gArena.count + extra > kArenaBlocks) continue;
        const Arena::Block whole = b;
        if (extra) {
            memmove(&gArena.blocks[i + extra], &gArena.blocks[i],
                    (gArena.count - i) * sizeof(Arena::Block));
            gArena.count += extra;
        }
        unsigned at = i;
        if (pad) { gArena.blocks[at] = {whole.off, pad, false}; ++at; }
        gArena.blocks[at] = {start, static_cast<uint32_t>(n), true};
        if (tail) {
            gArena.blocks[at + 1u] = {start + static_cast<uint32_t>(n),
                                      whole.size - pad - static_cast<uint32_t>(n), false};
        }
        uint8_t *p = gArena.va + start;
        gArena.used += n;
        if (gArena.used > gArena.peak) gArena.peak = gArena.used;
        bzero(p, n);
        __asm__ volatile("dsb st" ::: "memory");
        if (bus) *bus = gArena.iova + start;
        return p;
    }
    ++gArena.failures;
    printf("[BALDUR-WIFI] DMA arena full: want %zu used %zu/%zu blocks %u\n",
           n, gArena.used, gArena.bytes, gArena.count);
    return nullptr;
}

void pDmaFree(size_t, void *p, uint64_t)
{
    if (!p || static_cast<uint8_t *>(p) < gArena.va ||
        static_cast<uint8_t *>(p) >= gArena.va + gArena.bytes) {
        return;
    }
    const uint32_t off = static_cast<uint32_t>(static_cast<uint8_t *>(p) - gArena.va);
    for (unsigned i = 0; i < gArena.count; ++i) {
        if (gArena.blocks[i].off != off || !gArena.blocks[i].used) continue;
        gArena.used -= gArena.blocks[i].size;
        gArena.blocks[i].used = false;
        if (i + 1u < gArena.count && !gArena.blocks[i + 1u].used) {
            gArena.blocks[i].size += gArena.blocks[i + 1u].size;
            memmove(&gArena.blocks[i + 1u], &gArena.blocks[i + 2u],
                    (gArena.count - i - 2u) * sizeof(Arena::Block));
            --gArena.count;
        }
        if (i > 0u && !gArena.blocks[i - 1u].used) {
            gArena.blocks[i - 1u].size += gArena.blocks[i].size;
            memmove(&gArena.blocks[i], &gArena.blocks[i + 1u],
                    (gArena.count - i - 1u) * sizeof(Arena::Block));
            --gArena.count;
        }
        return;
    }
}

uint64_t pDmaMap(void *p, size_t, int)
{
    if (!p || static_cast<uint8_t *>(p) < gArena.va ||
        static_cast<uint8_t *>(p) >= gArena.va + gArena.bytes) {
        return 0;
    }
    return gArena.iova + static_cast<uint64_t>(static_cast<uint8_t *>(p) - gArena.va);
}

void pDmaSync(uint64_t, size_t, int)
{
    /* Arena is Normal Non-Cacheable (Write-Combine); drain store buffer before doorbell/read. */
    __asm__ volatile("dsb sy" ::: "memory");
}

/* ---- Direct UFS modem_a/modem_b firmware cache for Ath12kWifi ---- */

struct FwSlot {
    char name[40];
    uint8_t *data;
    size_t size;
    bool tried;
};
FwSlot gFwCache[16] = {};

const char *fwAlias(const char *base)
{
    if (!strcmp(base, "amss.bin")) return "peach/amss20.bin";
    if (!strcmp(base, "m3.bin")) return "peach/phy_ucode20.elf";
    if (!strcmp(base, "aux_ucode.bin") || !strcmp(base, "aux.bin")) return "peach/aux_ucode20.elf";
    if (!strcmp(base, "board.bin")) return "peach/bdwlan.elf";
    if (!strcmp(base, "regdb.bin")) return "peach/regdb.bin";
    if (!strcmp(base, "qdss.cfg") || !strcmp(base, "qdss_trace_config.cfg")) return "peach/qdss_trace_config_v2.cfg";
    if (!strcmp(base, "board-2.bin") || !strcmp(base, "firmware-2.bin")) return nullptr;
    return nullptr;
}

int macFile(const uint8_t **data, size_t *size)
{
    static char text[40] = {};
    static size_t len = 0;
    if (!len) {
        unsigned char m[6] = {};
        baldur_wifi_get_mac(m);
        len = static_cast<size_t>(snprintf(text, sizeof(text),
            "address=%02x%02x%02x%02x%02x%02x\n",
            m[0], m[1], m[2], m[3], m[4], m[5]));
    }
    *data = reinterpret_cast<const uint8_t *>(text);
    *size = len;
    return 0;
}

int pFwGet(const char *path, const uint8_t **data, size_t *size)
{
    if (!path || !data || !size) return -1;
    const char *base = path;
    for (const char *c = path; *c; ++c) {
        if (*c == '/') base = c + 1;
    }
    if (!strcmp(base, "wlan_mac.bin")) return macFile(data, size);

    FwSlot *slot = nullptr;
    for (auto &f : gFwCache) {
        if (f.tried && !strncmp(f.name, base, sizeof(f.name))) {
            slot = &f;
            break;
        }
    }
    if (!slot) {
        for (auto &f : gFwCache) {
            if (!f.tried) {
                slot = &f;
                strlcpy(f.name, base, sizeof(f.name));
                f.tried = true;
                break;
            }
        }
    }
    if (!slot) return -1;

    if (!slot->data && slot->size == 0) {
        const char *mapped = fwAlias(base);
        char fallback[64] = {};
        if (!mapped) {
            if (!strcmp(base, "board-2.bin") || !strcmp(base, "firmware-2.bin")) {
                return -1;
            }
            snprintf(fallback, sizeof(fallback), "peach/%s", base);
            mapped = fallback;
        }
        uint64_t fsize = 0;
        int err = baldur_wifi_fw_pread(mapped, 0, nullptr, 0, &fsize);
        if (err || fsize == 0 || fsize > (32ull << 20)) {
            return -1;
        }
        uint8_t *buf = static_cast<uint8_t *>(IOMallocData(static_cast<size_t>(fsize)));
        if (!buf) return -1;
        err = baldur_wifi_fw_pread(mapped, 0, buf, static_cast<size_t>(fsize), nullptr);
        if (err) {
            IOFreeData(buf, static_cast<size_t>(fsize));
            return -1;
        }
        slot->data = buf;
        slot->size = static_cast<size_t>(fsize);
        printf("[BALDUR-WIFI] fw cached %s -> %s (%zu B)\n", base, mapped, slot->size);
    }
    if (!slot->data) return -1;
    *data = slot->data;
    *size = slot->size;
    return 0;
}

void publishMacToDT(void)
{
    unsigned char m[6] = {};
    baldur_wifi_get_mac(m);
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        if (!chosen->getProperty("mac-address-wifi0")) {
            chosen->setProperty("mac-address-wifi0", m, sizeof(m));
        }
        chosen->release();
    }
    if (IORegistryEntry *wlan = IORegistryEntry::fromPath("/arm-io/wlan", gIODTPlane)) {
        if (!wlan->getProperty("local-mac-address")) {
            wlan->setProperty("local-mac-address", m, sizeof(m));
        }
        wlan->release();
    }
}

int pCfgRead(int off, int size, uint32_t *v) { return -baldur_wifi_hw_cfg_read(off, size, v); }
int pCfgWrite(int off, int size, uint32_t v) { return -baldur_wifi_hw_cfg_write(off, size, v); }
int pMsiTarget(uint32_t *lo, uint32_t *hi, uint32_t *data)
{
    *lo = static_cast<uint32_t>(gArena.iova);
    *hi = static_cast<uint32_t>(gArena.iova >> 32);
    *data = 0u;
    return 0;
}

/* ---- Pure MSI trust, idle polling backoff, and STA power-save policy helpers ---- */
/* --- BEGIN PURE WIFI MSI/POWER POLICY HELPERS --- */
constexpr uint64_t kMsiConfirmTimeoutMs = 10000ull;
constexpr uint64_t kMsiStallRevokeMs    = 3000ull;
constexpr uint32_t kMsiStormSameLimit   = 2000u;
constexpr uint32_t kMsiStormWinLimit    = 4000u;
constexpr uint64_t kMsiStormWinMs       = 100ull;
constexpr uint32_t kMsiStormEmptyLimit  = 2000u;

enum MsiTrustAction : uint32_t {
    kMsiActionNone = 0u,
    kMsiActionConfirmed = 1u,
    kMsiActionTimeoutDisable = 2u,
    kMsiActionRevoked = 3u,
    kMsiActionRestored = 4u,
};

struct MsiTrustTracker {
    bool checked = false;
    bool trusted = false;
    uint64_t attachedAtMs = 0ull;
    uint32_t prevIrqCount = 0u;
    uint64_t stallSinceMs = 0ull;
    uint64_t lastDemandMs = 0ull;
};

MsiTrustAction msiTrustEvaluate(MsiTrustTracker &st,
                                bool attached,
                                uint64_t nowMs,
                                uint32_t bits,
                                uint32_t irqCount,
                                uint32_t consumed,
                                uint32_t staState,
                                bool teardownPending,
                                bool stepBusy)
{
    if (!attached) {
        st.trusted = false;
        st.stallSinceMs = 0ull;
        return kMsiActionNone;
    }
    if (!st.checked) {
        if (bits != 0u && irqCount != 0u && consumed != 0u) {
            st.checked = true;
            st.trusted = true;
            st.prevIrqCount = irqCount;
            st.stallSinceMs = 0ull;
            return kMsiActionConfirmed;
        }
        if (nowMs < st.attachedAtMs + kMsiConfirmTimeoutMs) {
            return kMsiActionNone;
        }
        st.checked = true;
        st.trusted = false;
        st.stallSinceMs = 0ull;
        return kMsiActionTimeoutDisable;
    }

    if (irqCount != st.prevIrqCount) {
        st.prevIrqCount = irqCount;
        st.stallSinceMs = 0ull;
        if (!st.trusted && bits != 0u && consumed != 0u) {
            st.trusted = true;
            return kMsiActionRestored;
        }
        return kMsiActionNone;
    }

    if (st.trusted) {
        /* Only require timely IRQ progress when the state machine or workqueue is actively
         * expecting hardware completions (never during quiet idle or post-scan dwell). */
        const bool transient =
            (staState != NW_STA_OFF && staState != NW_STA_IDLE && staState != NW_STA_UP);
        if (transient || teardownPending || stepBusy) {
            if (nowMs > st.lastDemandMs + 2000ull) st.stallSinceMs = 0ull;
            st.lastDemandMs = nowMs;
            if (st.stallSinceMs == 0ull) {
                st.stallSinceMs = nowMs;
            } else if (nowMs >= st.stallSinceMs + kMsiStallRevokeMs) {
                st.trusted = false;
                st.stallSinceMs = 0ull;
                return kMsiActionRevoked;
            }
        } else if (nowMs > st.lastDemandMs + 2000ull) {
            st.stallSinceMs = 0ull;
        }
    }
    return kMsiActionNone;
}

/* Computes the upper-bound worker sleep (ms) when nw_wifi_step() returned idle (!busy).
 * In trusted MSI mode, inbound RX/ARP/SSH wakes via GIC SPI 141 and TX/control wakes via
 * baldur_wifi_runtime_wake(), so idle sleep can safely extend to 500-1000 ms (bounded by
 * Ath12kWifi's next internal timer). In polling fallback mode, backoff is gentle on STA_UP
 * (4/8/16 ms) and snaps back to 1 ms on the very first RX/TX frame. */
unsigned wifiComputeIdleSleepCapMs(bool msiIsTrusted,
                                   bool radioReady,
                                   uint32_t staState,
                                   bool scanOrAssocActive,
                                   bool displayOff,
                                   uint64_t idleMs)
{
    if (msiIsTrusted) {
        if (!radioReady || scanOrAssocActive) return 20u;
        if (staState == NW_STA_OFF || staState == NW_STA_IDLE) {
            return (idleMs >= 2000ull) ? 1000u : 100u;
        }
        if (idleMs >= 15000ull || (displayOff && idleMs >= 5000ull)) return 1000u;
        if (idleMs >= 2000ull) return 500u;
        return 100u;
    }

    if (!radioReady || scanOrAssocActive || idleMs < 2000ull) return 1u;
    if (staState == NW_STA_OFF || staState == NW_STA_IDLE) {
        if (displayOff && idleMs >= 30000ull) return 50u;
        if (idleMs >= 30000ull) return 20u;
        return 10u;
    }
    if (staState == NW_STA_UP) {
        if (displayOff && idleMs >= 10000ull) return 16u;
        if (idleMs >= 30000ull) return 8u;
        if (idleMs >= 5000ull) return 4u;
    }
    return 1u;
}

struct WifiPsTracker {
    bool applied = false;
    bool uncertain = false;
    bool failedTarget = false;
    uint64_t changedAtMs = 0ull;
    uint64_t retryAtMs = 0ull;
    uint32_t backoffMs = 2000u;
};

void wifiPsReset(WifiPsTracker &ps)
{
    ps.applied = false;
    ps.uncertain = false;
    ps.failedTarget = false;
    ps.changedAtMs = 0ull;
    ps.retryAtMs = 0ull;
    ps.backoffMs = 2000u;
}

bool wifiComputeWantPs(uint32_t psMode, uint32_t psHint, bool displayOff, uint64_t idleMs)
{
    if (psMode == 2u) return true;
    if (psMode == 1u) {
        /* Require >=5s traffic idle even when displayOff so active SSH/ARP/TCP wakes STA PS cleanly. */
        const bool linkIdle = (idleMs >= 5000ull);
        return linkIdle && (displayOff || (psHint != 0u) || (idleMs >= 15000ull));
    }
    return false;
}

bool wifiPsShouldApply(const WifiPsTracker &ps, uint32_t psMode, bool wantPs, uint64_t nowMs)
{
    if (ps.uncertain) return wantPs != ps.failedTarget || nowMs >= ps.retryAtMs;
    if (wantPs == ps.applied) return false;
    if (nowMs < ps.retryAtMs) return false;
    /* Separate failure backoff (retryAtMs) from post-success hysteresis (changedAtMs)
     * so waking (!wantPs) or disabling (psMode==0) exits STA PS immediately without a 2s stall. */
    const bool hysteresisOk =
        (ps.changedAtMs == 0ull) || (nowMs >= ps.changedAtMs + 2000ull) ||
        (psMode == 0u) || !wantPs;
    return hysteresisOk;
}

void wifiPsRecordResult(WifiPsTracker &ps, bool wantPs, int nsta, uint64_t nowMs)
{
    if (nsta > 0) {
        ps.uncertain = false;
        ps.applied = wantPs;
        ps.changedAtMs = nowMs;
        ps.retryAtMs = 0ull;
        ps.backoffMs = 2000u;
    } else {
        ps.uncertain = true;
        ps.failedTarget = wantPs;
        ps.retryAtMs = nowMs + ps.backoffMs;
        if (ps.backoffMs < 30000u) {
            ps.backoffMs = (ps.backoffMs * 2u > 30000u) ? 30000u : (ps.backoffMs * 2u);
        }
    }
}
/* --- END PURE WIFI MSI/POWER POLICY HELPERS --- */

MsiTrustTracker gMsiTrust = {};

/* ---- DesignWare PCIe0 iMSI on GIC SPI 141 ---- */

void msiTripStorm(void)
{
    if (gDbi) {
        gDbi[kMsiEnable0 / 4u] = 0u;
        gDbi[kMsiMask0 / 4u] = 0xffffffffu;
        gDbi[kMsiStatus0 / 4u] = 0xffffffffu;
        (void)gDbi[kMsiStatus0 / 4u];
        __asm__ volatile("dsb sy" ::: "memory");
    }
    if (__atomic_load_n(&gMsiSpiOwned, __ATOMIC_ACQUIRE) && armcpu_spi_mask) {
        (void)armcpu_spi_mask(32u + kMsiSpi, true);
    }
    __atomic_fetch_add(&gMsiStorms, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&gMsiTrusted, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiAttached, 0u, __ATOMIC_RELEASE);
}

void msiIrq(void *)
{
    MsiAccess access;
    if (!access.held) return;
    if (!gDbi || !__atomic_load_n(&gMsiAttached, __ATOMIC_ACQUIRE)) return;
    const uint32_t status = gDbi[kMsiStatus0 / 4u];
    const uint32_t consumed = __atomic_load_n(&gMsiConsumed, __ATOMIC_ACQUIRE);
    const uint64_t nowMs = pNowMs();
    if (status) {
        gDbi[kMsiStatus0 / 4u] = status;
        (void)gDbi[kMsiStatus0 / 4u]; /* drain posted W1C so level line drops before GIC EOI */
        __asm__ volatile("dsb sy" ::: "memory");
        __atomic_fetch_add(&gMsiCount, 1u, __ATOMIC_RELAXED);
        __atomic_fetch_or(&gMsiBits, status, __ATOMIC_RELEASE);
        __atomic_fetch_or(&gMsiPending, status, __ATOMIC_RELEASE);
        __atomic_store_n(&gMsiEmpty, 0u, __ATOMIC_RELAXED);

        /* Detect stuck-same-nonzero-bit storm and short-window rate without consumption progress. */
        const uint32_t prevStatus = __atomic_load_n(&gMsiLastStatus, __ATOMIC_RELAXED);
        const uint32_t prevCons = __atomic_load_n(&gMsiLastConsumed, __ATOMIC_RELAXED);
        uint32_t sameRun = 1u;
        if (status == prevStatus && consumed == prevCons) {
            sameRun = __atomic_add_fetch(&gMsiSameRun, 1u, __ATOMIC_RELAXED);
        } else {
            __atomic_store_n(&gMsiLastStatus, status, __ATOMIC_RELAXED);
            __atomic_store_n(&gMsiLastConsumed, consumed, __ATOMIC_RELAXED);
            __atomic_store_n(&gMsiSameRun, 1u, __ATOMIC_RELAXED);
        }
        const uint64_t winStart = __atomic_load_n(&gMsiWinStartMs, __ATOMIC_RELAXED);
        uint32_t winIrqs = 1u;
        uint32_t winCons = consumed;
        if (nowMs >= winStart + kMsiStormWinMs) {
            __atomic_store_n(&gMsiWinStartMs, nowMs, __ATOMIC_RELAXED);
            __atomic_store_n(&gMsiWinIrqs, 1u, __ATOMIC_RELAXED);
            __atomic_store_n(&gMsiWinConsumed, consumed, __ATOMIC_RELAXED);
        } else {
            winIrqs = __atomic_add_fetch(&gMsiWinIrqs, 1u, __ATOMIC_RELAXED);
            winCons = __atomic_load_n(&gMsiWinConsumed, __ATOMIC_RELAXED);
        }
        if (sameRun > kMsiStormSameLimit || (winIrqs > kMsiStormWinLimit && consumed == winCons)) {
            msiTripStorm();
        }
    } else {
        const uint32_t empty = __atomic_add_fetch(&gMsiEmpty, 1u, __ATOMIC_RELAXED);
        if (empty > kMsiStormEmptyLimit) {
            msiTripStorm();
        }
    }
    __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gMsiWake)));
}

int msiAttach(void)
{
    uint32_t wantMsi = 1u;
    (void)PE_parse_boot_argn("baldur-wifi-msi", &wantMsi, sizeof(wantMsi));
    bool dbiReady = false;
    {
        MsiAccess probe;
        dbiReady = probe.held && gDbi && baldur_wifi_hw_dbi_ok();
    }
    if (!wantMsi || !armcpu_spi_attach || !armcpu_spi_mask || !dbiReady) {
        const int skipRc = !wantMsi ? -78 : (!armcpu_spi_attach || !armcpu_spi_mask ? -79 : -19);
        __atomic_store_n(&gMsiAttachRc, skipRc, __ATOMIC_RELEASE);
        printf("[BALDUR-WIFI] iMSI SPI %u skipped (rc=%d want=%u api=%u dbi=%u)\n",
               kMsiSpi, skipRc, wantMsi, armcpu_spi_attach ? 1u : 0u,
               dbiReady ? 1u : 0u);
        return skipRc;
    }

    __atomic_store_n(&gMsiEmpty, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiSameRun, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiLastStatus, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiLastConsumed, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiWinStartMs, pNowMs(), __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiWinIrqs, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiWinConsumed, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiTrusted, 0u, __ATOMIC_RELEASE);

    uint32_t readback = 0u;
    uint64_t router = 0ull;
    const IOReturn rc = armcpu_spi_attach(32u + kMsiSpi, false, msiIrq, nullptr, &readback, &router);
    __atomic_store_n(&gMsiAttachRc, static_cast<int32_t>(rc), __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiReadback, readback, __ATOMIC_RELEASE);
    if (rc != kIOReturnSuccess) return static_cast<int>(rc);
    __atomic_store_n(&gMsiSpiOwned, 1u, __ATOMIC_RELEASE);
    MsiAccess access;
    if (!access.held || __atomic_load_n(&gHwTeardownOwner, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&gQuiescing, __ATOMIC_ACQUIRE) || !baldur_wifi_hw_dbi_ok()) {
        (void)armcpu_spi_mask(32u + kMsiSpi, true);
        __atomic_store_n(&gMsiAttachRc, -19, __ATOMIC_RELEASE);
        return -19;
    }
    gDbi[kMsiEnable0 / 4u] = 0u;
    gDbi[kMsiMask0 / 4u] = 0xffffffffu;
    gDbi[kMsiStatus0 / 4u] = 0xffffffffu;
    gDbi[kMsiAddrLo / 4u] = static_cast<uint32_t>(gArena.iova);
    gDbi[kMsiAddrHi / 4u] = static_cast<uint32_t>(gArena.iova >> 32);
    __asm__ volatile("dsb sy" ::: "memory");

    const int parfErr = baldur_wifi_hw_msi_parf_enable(1);
    if (parfErr) {
        msiDisableHw();
        __atomic_store_n(&gMsiAttachRc, -parfErr, __ATOMIC_RELEASE);
        return -parfErr;
    }
    __atomic_store_n(&gMsiAttached, 1u, __ATOMIC_RELEASE);
    gDbi[kMsiStatus0 / 4u] = 0xffffffffu; /* clear any stale W1C before unmask */
    (void)gDbi[kMsiStatus0 / 4u];
    __asm__ volatile("dsb sy" ::: "memory");
    gDbi[kMsiMask0 / 4u] = 0u;
    gDbi[kMsiEnable0 / 4u] = 0xffffffffu;
    __asm__ volatile("dsb sy" ::: "memory");

    uint32_t parfSt = 0u, parfMk = 0u;
    (void)baldur_wifi_hw_msi_parf_diag(&parfSt, &parfMk);
    const uint32_t dbiSt = baldur_wifi_hw_dbi_ok() ? gDbi[kMsiStatus0 / 4u] : 0u;
    __atomic_store_n(&gMsiParfStatus, parfSt, __ATOMIC_RELAXED);
    __atomic_store_n(&gMsiParfMask, parfMk, __ATOMIC_RELAXED);
    __atomic_store_n(&gMsiHwStatus, dbiSt, __ATOMIC_RELAXED);

    gMsiTrust = {};
    gMsiTrust.attachedAtMs = pNowMs();
    printf("[BALDUR-WIFI] iMSI SPI %u attach=%d rb=%#x router=%#llx parf=%08x/%08x dbi_st=%08x\n",
           kMsiSpi, static_cast<int>(rc), readback, (unsigned long long)router,
           parfSt, parfMk, dbiSt);
    return static_cast<int>(rc);
}

void msiConfirm(uint64_t now, uint32_t staState, bool teardownPending, bool stepBusy)
{
    MsiAccess access;
    if (!access.held) return;
    const bool attached = msiAttached();
    static uint64_t nextProbeMs = 0;
    if (attached && msiTrusted() && now >= nextProbeMs) {
        nextProbeMs = now + 250ull;
        if (gDbi && baldur_wifi_hw_dbi_ok() && gDbi[kMsiStatus0 / 4u] != 0u)
            stepBusy = true;
    }
    const uint32_t bits = __atomic_load_n(&gMsiBits, __ATOMIC_ACQUIRE);
    const uint32_t cnt = __atomic_load_n(&gMsiCount, __ATOMIC_ACQUIRE);
    const uint32_t cons = __atomic_load_n(&gMsiConsumed, __ATOMIC_ACQUIRE);

    const MsiTrustAction act = msiTrustEvaluate(
        gMsiTrust, attached, now, bits, cnt, cons, staState, teardownPending, stepBusy);
    __atomic_store_n(&gMsiTrusted, (attached && gMsiTrust.trusted) ? 1u : 0u, __ATOMIC_RELEASE);

    switch (act) {
        case kMsiActionConfirmed: {
            uint32_t parfSt = 0u, parfMk = 0u;
            if (baldur_wifi_hw_msi_parf_diag(&parfSt, &parfMk) == 0) {
                __atomic_store_n(&gMsiParfStatus, parfSt, __ATOMIC_RELAXED);
                __atomic_store_n(&gMsiParfMask, parfMk, __ATOMIC_RELAXED);
            }
            printf("[BALDUR-WIFI] MSI confirmed: SPI %u count=%u consumed=%u vectors=%08x parf_m=%08x\n",
                   kMsiSpi, cnt, cons, bits, parfMk);
            break;
        }
        case kMsiActionTimeoutDisable: {
            const uint32_t status = (gDbi && baldur_wifi_hw_dbi_ok()) ? gDbi[kMsiStatus0 / 4u] : 0u;
            uint32_t parfSt = 0u, parfMk = 0u;
            (void)baldur_wifi_hw_msi_parf_diag(&parfSt, &parfMk);
            uint32_t page[2] = {};
            if (gArena.va && gArena.bytes >= sizeof(page)) {
                memcpy(page, gArena.va, sizeof(page));
            }
            __atomic_store_n(&gMsiHwStatus, status, __ATOMIC_RELAXED);
            __atomic_store_n(&gMsiParfStatus, parfSt, __ATOMIC_RELAXED);
            __atomic_store_n(&gMsiParfMask, parfMk, __ATOMIC_RELAXED);
            msiDisableHw();
            printf("[BALDUR-WIFI] no MSI on SPI %u in 10s (iMSI status=%08x parf=%08x/%08x "
                   "page=%08x:%08x rb=%#x); staying on polling\n",
                   kMsiSpi, status, parfSt, parfMk, page[0], page[1],
                   __atomic_load_n(&gMsiReadback, __ATOMIC_RELAXED));
            break;
        }
        case kMsiActionRevoked:
            __atomic_fetch_add(&gMsiTrustRevokes, 1u, __ATOMIC_RELAXED);
            if (gDbi && baldur_wifi_hw_dbi_ok()) {
                __atomic_store_n(&gMsiHwStatus, gDbi[kMsiStatus0 / 4u], __ATOMIC_RELAXED);
            }
            printf("[BALDUR-WIFI] MSI delivery stalled during activity (cnt=%u sta=%u); "
                   "revoking trust -> polling\n",
                   cnt, staState);
            break;
        case kMsiActionRestored:
            printf("[BALDUR-WIFI] MSI delivery resumed (cnt=%u vectors=%08x); restoring IRQ mode\n",
                   cnt, bits);
            break;
        case kMsiActionNone:
        default:
            break;
    }
}

int wifiTelemetrySysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req)
{
    WifiSnapshot snap = {};
    if (gSnapLock) {
        IOLockLock(gSnapLock);
        snap = gSnap;
        IOLockUnlock(gSnapLock);
    }
    uint64_t txFrames = 0, rxFrames = 0;
    uint32_t psHint = 0;
    baldur_wifi_net_stats(&txFrames, &rxFrames, &psHint);
    char buf[640];
    snprintf(buf, sizeof(buf),
             "stage=%u sta=%u msi_attached=%u msi_trusted=%u msi_irqs=%u msi_bits=%08x "
             "msi_storms=%u poll_ticks=%llu ps_mode=%u ps_hint=%u ps_submitted_on=%u ps_sta=%d ps_rc=%d "
             "ps_fail=%u dma_allocations=%llu tx=%llu rx=%llu dma_mb=%zu/%zu quiesced=%u seq=%llu "
             "msi_spi=%u msi_rc=%d msi_rb=%x msi_st=%08x parf_m=%08x msi_revokes=%u",
             snap.stage, snap.staState,
             snap.msiAttached, snap.msiTrusted,
             snap.msiIrqs, snap.msiBits, snap.msiStorms,
             (unsigned long long)snap.pollTicks,
             snap.psMode, psHint, snap.psActive, snap.psStations, snap.psLastRc, snap.psFailures,
             (unsigned long long)snap.dmaAllocations,
             (unsigned long long)txFrames,
             (unsigned long long)rxFrames,
             snap.dmaUsedMb, snap.dmaTotalMb,
             snap.quiesced,
             (unsigned long long)snap.seq,
             kMsiSpi, snap.msiAttachRc, snap.msiReadback, snap.msiHwStatus, snap.msiParfMask,
             snap.msiTrustRevokes);
    return SYSCTL_OUT(req, buf, strlen(buf) + 1u);
}

int wifiPsSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req)
{
    uint32_t cur = __atomic_load_n(&gPsMode, __ATOMIC_ACQUIRE);
    if (req->newptr) {
        if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
        if (req->newlen != sizeof(uint32_t)) return EINVAL;
        uint32_t want = cur;
        int err = SYSCTL_IN(req, &want, sizeof(want));
        if (err) return err;
        if (want > 2u) return EINVAL;
        __atomic_store_n(&gPsMode, want, __ATOMIC_RELEASE);
        baldur_wifi_runtime_wake();
        return 0;
    }
    return SYSCTL_OUT(req, &cur, sizeof(cur));
}

void wifiRegisterSysctls(void)
{
    if (gWifiSysctlsReg) return;
    gWifiOid.oid_parent = &sysctl__kern_children;
    gWifiOid.oid_number = OID_AUTO;
    gWifiOid.oid_kind = CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2;
    gWifiOid.oid_name = "baldur_wifi";
    gWifiOid.oid_handler = wifiTelemetrySysctl;
    gWifiOid.oid_fmt = "A";
    gWifiOid.oid_descr = "BALDUR WCN7860 Wi-Fi MSI/poll/PS telemetry";
    gWifiOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gWifiOid);

    gWifiPsOid.oid_parent = &sysctl__kern_children;
    gWifiPsOid.oid_number = OID_AUTO;
    gWifiPsOid.oid_kind = CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2;
    gWifiPsOid.oid_name = "baldur_wifi_ps";
    gWifiPsOid.oid_handler = wifiPsSysctl;
    gWifiPsOid.oid_fmt = "IU";
    gWifiPsOid.oid_descr = "BALDUR WCN7860 firmware STA power-save mode (0=off, 1=auto, 2=always)";
    gWifiPsOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gWifiPsOid);
    gWifiSysctlsReg = true;
}

/* ---- Official Ath12kWifi kern_control socket ---- */

struct ControlClient { uint64_t session; uint32_t unit; };
kern_ctl_ref gControlRef = nullptr;
IOLock *gControlLock = nullptr;
ControlClient *gControlClient = nullptr;

errno_t controlError(int status)
{
    switch (status) {
        case NW_CONTROL_OK:          return 0;
        case NW_CONTROL_INVALID:     return EINVAL;
        case NW_CONTROL_BUSY:        return EWOULDBLOCK;
        case NW_CONTROL_NOT_READY:   return ENXIO;
        case NW_CONTROL_AUTH_FAILED: return EACCES;
        case NW_CONTROL_TIMED_OUT:   return ETIMEDOUT;
        case NW_CONTROL_UNSUPPORTED: return EOPNOTSUPP;
        case NW_CONTROL_NO_MEMORY:   return ENOBUFS;
        case NW_CONTROL_NOT_FOUND:   return ENOENT;
        case NW_CONTROL_STALE:       return ESTALE;
        default:                     return EIO;
    }
}

errno_t controlConnect(kern_ctl_ref, sockaddr_ctl *address, void **information)
{
    auto *owner = static_cast<ControlClient *>(IOMallocData(sizeof(ControlClient)));
    if (!owner) return ENOMEM;
    const int status = nw_wifi_control_attach(&owner->session);
    if (status) {
        IOFreeData(owner, sizeof(*owner));
        return controlError(status);
    }
    owner->unit = address->sc_unit;
    IOLockLock(gControlLock);
    gControlClient = owner;
    IOLockUnlock(gControlLock);
    printf("[BALDUR-WIFI] supplicant control attached (unit=%u)\n", owner->unit);
    *information = owner;
    return 0;
}

errno_t controlDisconnect(kern_ctl_ref, uint32_t, void *information)
{
    if (!information) return 0;
    auto *owner = static_cast<ControlClient *>(information);
    printf("[BALDUR-WIFI] supplicant control detached (unit=%u)\n", owner->unit);
    nw_wifi_control_detach(owner->session);
    IOLockLock(gControlLock);
    if (gControlClient == owner) gControlClient = nullptr;
    IOLockUnlock(gControlLock);
    IOFreeData(owner, sizeof(*owner));
    return 0;
}

int controlReadMbuf(void *source, void *destination, size_t length)
{
    return mbuf_copydata(static_cast<mbuf_t>(source), 0, length, destination);
}

errno_t controlReceive(kern_ctl_ref, uint32_t, void *information, mbuf_t packet, int)
{
    auto *owner = static_cast<ControlClient *>(information);
    const int status = nw_wifi_control_receive(owner->session, mbuf_pkthdr_len(packet), controlReadMbuf, packet);
    mbuf_freem(packet);
    return controlError(status);
}

void controlReceived(kern_ctl_ref, uint32_t, void *information, int)
{
    nw_wifi_control_writable(static_cast<ControlClient *>(information)->session);
}

errno_t controlGetOption(kern_ctl_ref, uint32_t, void *information, int option, void *bytes, size_t *length)
{
    if (option != NW_CONTROL_GET_SESSION) return ENOPROTOOPT;
    if (!length) return EINVAL;
    if (!bytes || *length < sizeof(uint64_t)) {
        *length = sizeof(uint64_t);
        return EMSGSIZE;
    }
    const uint64_t session = static_cast<ControlClient *>(information)->session;
    memcpy(bytes, &session, sizeof(session));
    *length = sizeof(session);
    return 0;
}

int controlSend(void *, uint64_t session, const void *bytes, size_t length)
{
    IOLockLock(gControlLock);
    const bool active = gControlClient && gControlClient->session == session;
    const uint32_t unit = active ? gControlClient->unit : 0u;
    IOLockUnlock(gControlLock);
    if (!active) return NW_CONTROL_SEND_CLOSED;
    const errno_t result = ctl_enqueuedata(gControlRef, unit, const_cast<void *>(bytes), length, CTL_DATA_EOR);
    if (!result) return NW_CONTROL_SEND_OK;
    if (result == ENOBUFS || result == EWOULDBLOCK) return NW_CONTROL_SEND_AGAIN;
    return NW_CONTROL_SEND_CLOSED;
}

void controlWake(void *) { baldur_wifi_runtime_wake(); }

int controlStart(void)
{
    if (gControlRef) return 0;
    if (!gControlLock) gControlLock = IOLockAlloc();
    if (!gControlLock) return ENOMEM;
    kern_ctl_reg reg = {};
    strlcpy(reg.ctl_name, NW_CONTROL_NAME, sizeof(reg.ctl_name));
    reg.ctl_flags = CTL_FLAG_PRIVILEGED | CTL_FLAG_REG_EXTENDED;
    reg.ctl_sendsize = 256u * 1024u;
    reg.ctl_recvsize = 512u * 1024u;
    reg.ctl_connect = controlConnect;
    reg.ctl_disconnect = controlDisconnect;
    reg.ctl_send = controlReceive;
    reg.ctl_getopt = controlGetOption;
    reg.ctl_rcvd = controlReceived;
    const errno_t rc = ctl_register(&reg, &gControlRef);
    if (rc) return rc;
    const nw_control_transport transport = {nullptr, controlSend, controlWake};
    const int status = nw_wifi_control_transport_set(&transport);
    if (status) {
        ctl_deregister(gControlRef);
        gControlRef = nullptr;
        return controlError(status);
    }
    return 0;
}

void logDiscoveredBss(void)
{
    const int n = nw_wifi_bss_count();
    if (n <= 0) return;
    const int show = n < 8 ? n : 8;
    for (int i = 0; i < show; ++i) {
        nw_bss_info b = {};
        if (nw_wifi_bss_get(i, &b) != 0) continue;
        char ssid[33] = {};
        const unsigned sl = b.ssid_len <= 32u ? b.ssid_len : 32u;
        for (unsigned k = 0; k < sl; ++k) {
            uint8_t c = b.ssid[k];
            ssid[k] = (c >= 0x20u && c < 0x7fu) ? static_cast<char>(c) : '?';
        }
        printf("[BALDUR-WIFI] BSS[%d] '%s' %02x:%02x:%02x:%02x:%02x:%02x %uMHz %ddBm\n",
               i, ssid, b.bssid[0], b.bssid[1], b.bssid[2], b.bssid[3], b.bssid[4], b.bssid[5],
               b.freq_mhz, static_cast<int>(b.signal_dbm));
    }
}

void wifiQuiesceSchedulable(const char *reason)
{
    if (!__atomic_load_n(&gStarted, __ATOMIC_ACQUIRE)) return;
    __atomic_add_fetch(&gStopEpoch, 1u, __ATOMIC_ACQ_REL);
    __atomic_store_n(&gQuiescing, 1u, __ATOMIC_RELEASE);

    /* Drain scan thread_call + net layer synchronously in schedulable PM context. */
    baldur_wifi_net_quiesce_sync(1);
    __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gMsiWake)));

    if (current_thread() != gWorkerThread) {
        for (unsigned waited = 0u; waited < 500u; waited += 10u) {
            if (__atomic_load_n(&gWorkerExited, __ATOMIC_ACQUIRE)) break;
            IOSleep(10);
        }
    }
    /* Single-owner hardware teardown: no-op if worker already completed it. */
    wifiStopHardwareOnce(true, false, reason);
    publishSnapshot(0u, 0u);
    printf("[BALDUR-WIFI] early PM quiesce complete (%s, worker_exited=%u, owner=%u)\n",
           reason, __atomic_load_n(&gWorkerExited, __ATOMIC_ACQUIRE),
           __atomic_load_n(&gHwTeardownOwner, __ATOMIC_ACQUIRE));
}

IOReturn wifiPmInterestHandler(void *, void *, UInt32 messageType, IOService *, void *, vm_size_t)
{
    if (messageType == kIOMessageSystemWillPowerOff ||
        messageType == kIOMessageSystemWillRestart) {
        wifiQuiesceSchedulable(messageType == kIOMessageSystemWillPowerOff ? "pm-poweroff" : "pm-restart");
    }
    return kIOReturnSuccess;
}

void wifiWorker(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "baldur-ath12k");
    gWorkerThread = current_thread();
    const uint32_t startEpoch = __atomic_load_n(&gStopEpoch, __ATOMIC_ACQUIRE);

    if (!gSnapLock) gSnapLock = IOLockAlloc();
    uint32_t psBoot = 0u;
    (void)PE_parse_boot_argn("baldur-wifi-ps", &psBoot, sizeof(psBoot));
    if (psBoot > 2u) psBoot = 0u;
    __atomic_store_n(&gPsMode, psBoot, __ATOMIC_RELEASE);
    wifiRegisterSysctls();
    publishSnapshot(0u, 0u);

    auto abortEarly = [&](const char *why) {
        gDiagStep = why;
        gNetRadioReady = false;
        baldur_wifi_net_quiesce_sync(1);
        wifiStopHardwareOnce(true, false, why);
        publishSnapshot(0u, 0u);
        __atomic_store_n(&gWorkerExited, 1u, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
    };

    if (stopRequested(startEpoch)) {
        abortEarly("cancelled at start");
        return;
    }

    /* Register schedulable early PM shutdown/restart callback so clean teardown + SMMU lock
     * completes before terminal PE_halt_restart. */
    if (!gPmNotifier) {
        gPmNotifier = registerPrioritySleepWakeInterest(wifiPmInterestHandler, nullptr, nullptr);
    }

    uint32_t delaySec = 5u;
    (void)PE_parse_boot_argn("baldur-wifi-delay", &delaySec, sizeof(delaySec));
    if (delaySec > 60u) delaySec = 60u;
    for (uint32_t ms = 0u; ms < delaySec * 1000u; ms += 100u) {
        if (stopRequested(startEpoch)) {
            abortEarly("cancelled during delay");
            return;
        }
        IOSleep(100);
    }
    printf("[BALDUR-WIFI] Ath12kWifi worker start (mode=%d delay=%us)\n", gBootMode, delaySec);
    publishMacToDT();

    /* Wait for UFS modem_a/b FAT32 BEFORE powering WCN7860 so PBL BHI never times out. */
    gDiagPhase = 1u;
    gDiagStep = "wait modem_a";
    publishSnapshot(0u, 0u);
    if (gBootMode == 1) {
        int fwErr = ENODEV;
        for (unsigned tries = 0; tries < 120u; ++tries) {
            if (stopRequested(startEpoch)) {
                abortEarly("cancelled waiting modem_a");
                return;
            }
            fwErr = baldur_wifi_fw_open();
            if (!fwErr) break;
            IOSleep(500);
        }
        if (stopRequested(startEpoch)) {
            abortEarly("cancelled after modem_a");
            return;
        }
        if (fwErr) {
            gLastErr = fwErr;
            __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
            printf("[BALDUR-WIFI] modem_a firmware unavailable: %d\n", fwErr);
            abortEarly("modem_a unavailable");
            return;
        }
        const uint8_t *amss = nullptr;
        size_t amssSize = 0;
        if (pFwGet("amss.bin", &amss, &amssSize) != 0 || amssSize == 0) {
            gLastErr = ENOENT;
            __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
            printf("[BALDUR-WIFI] amss.bin (peach/amss20.bin) load failed\n");
            abortEarly("amss load failed");
            return;
        }
    }

    if (stopRequested(startEpoch)) {
        abortEarly("cancelled before hw_link");
        return;
    }
    gDiagPhase = 2u;
    gDiagStep = "pcie0 link";
    __atomic_store_n(&gHwTouched, 1u, __ATOMIC_RELEASE);
    int err = baldur_wifi_hw_link();
    if (err || stopRequested(startEpoch)) {
        if (err) {
            gLastErr = err;
            gDiagStep = baldur_wifi_hw_step();
            __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
            printf("[BALDUR-WIFI] hw_link failed in %s: %d\n", gDiagStep, err);
        }
        abortEarly(err ? gDiagStep : "cancelled after hw_link");
        return;
    }

    baldur_wifi_ep ep = {};
    err = baldur_wifi_hw_endpoint(&ep);
    if (err || stopRequested(startEpoch)) {
        if (err) {
            gLastErr = err;
            __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
            printf("[BALDUR-WIFI] hw_endpoint failed: %d\n", err);
        }
        abortEarly(err ? "endpoint" : "cancelled after endpoint");
        return;
    }
    gDbi = ep.dbi;
    gNwBar = static_cast<volatile uint32_t *>(ep.bar);

    uint32_t mib = BALDUR_WIFI_DMA_MIB_DEF;
    (void)PE_parse_boot_argn("baldur-wifi-dma-mib", &mib, sizeof(mib));
    gDiagPhase = 4u;
    gDiagStep = "smmu arena";
    baldur_wifi_arena arena = {};
    err = baldur_wifi_hw_dma(mib, &arena);
    if (err || stopRequested(startEpoch)) {
        if (err) {
            gLastErr = err;
            __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
            printf("[BALDUR-WIFI] hw_dma(%u MiB) failed: %d\n", mib, err);
        }
        abortEarly(err ? "smmu arena" : "cancelled after hw_dma");
        return;
    }

    if (gBootMode == 2) {
        gDiagStep = "probe ok";
        __atomic_store_n(&gWifiSettled, 1, __ATOMIC_RELEASE);
        printf("[BALDUR-WIFI] Phase 1-4 probe PASS (WCN7860 %#x, bank %u slot %u, arena %zu B)\n",
               ep.device_id, arena.bank, arena.slot, arena.bytes);
        publishSnapshot(0u, 0u);
        __atomic_store_n(&gWorkerExited, 1u, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    if (!arenaInit(arena) || stopRequested(startEpoch)) {
        gLastErr = ENOMEM;
        __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
        printf("[BALDUR-WIFI] arenaInit failed or cancelled\n");
        abortEarly("arena init");
        return;
    }

    /* Re-check stop epoch strictly before enabling Bus Master DMA! */
    if (stopRequested(startEpoch)) {
        abortEarly("cancelled before bme");
        return;
    }
    gDiagPhase = 5u;
    gDiagStep = "bus master";
    err = baldur_wifi_hw_master(1);
    if (err || stopRequested(startEpoch)) {
        if (err) {
            gLastErr = err;
            __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
            printf("[BALDUR-WIFI] hw_master(1) failed: %d\n", err);
        }
        abortEarly(err ? "bus master" : "cancelled after bme");
        return;
    }

    static const struct lx_platform plat = {
        pNowMs, pSleepMs, pPoll, pLog, pHalt, pAlloc, pFree,
        pDmaAlloc, pDmaFree, pDmaMap, pDmaSync, pFwGet,
        pNowNs, pBootNs, pBusyDelayUs, _disable_preemption, _enable_preemption,
    };
    nw_wifi_set_platform(&plat);

    static struct nw_board board = {};
    board.bar = const_cast<void *>(ep.bar);
    board.bar_len = ep.bar_len;
    board.device_id = ep.device_id;
    board.msi_cap = ep.msi_cap;
    board.irq_base = 1000;
    board.cfg_read = pCfgRead;
    board.cfg_write = pCfgWrite;
    board.msi_target = pMsiTarget;
    board.map_phys = nullptr;
    uint32_t diagFlag = 0u;
    (void)PE_parse_boot_argn("log-wifi", &diagFlag, sizeof(diagFlag));
    board.diagnostics = diagFlag;
    uint32_t mrrs = 512u;
    (void)PE_parse_boot_argn("wifi-mrrs", &mrrs, sizeof(mrrs));
    board.pci_mrrs = static_cast<uint16_t>(mrrs);

    const int ctlRc = controlStart();
    if (ctlRc) {
        printf("[BALDUR-WIFI] control socket register failed: %d\n", ctlRc);
    }

    if (stopRequested(startEpoch)) {
        abortEarly("cancelled before nw_wifi_start");
        return;
    }
    gDiagPhase = 6u;
    gDiagStep = "nw_wifi_start";
    printf("[BALDUR-WIFI] starting official Ath12kWifi (dev=%#x msi_cap=%#x arena=%zu B @ %#llx)\n",
           ep.device_id, ep.msi_cap, arena.bytes, (unsigned long long)arena.iova);

    const int rc = nw_wifi_start(&plat, &board);
    if (rc || stopRequested(startEpoch)) {
        if (rc) {
            gLastErr = rc;
            __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
            printf("[BALDUR-WIFI] nw_wifi_start failed: %d\n", rc);
        } else {
            nw_wifi_stop();
        }
        abortEarly(rc ? "nw_wifi_start failed" : "cancelled after nw_wifi_start");
        return;
    }

    __atomic_store_n(&gWifiSettled, 1, __ATOMIC_RELEASE);
    gDiagPhase = 7u;
    gDiagStep = "running";
    if (!stopRequested(startEpoch)) {
        (void)msiAttach();
    }
    nw_wifi_irq_mode(msiTrusted() ? 1 : 0);

    uint64_t nextReport = pNowMs() + 5000ull;
    uint64_t nextStatsSample = pNowMs() + 1000ull;
    uint64_t nextSnapAt = 0ull;
    uint64_t sliceStarted = pNowNs();
    uint64_t lastTrafficMs = pNowMs();
    uint64_t lastScanMs = 0ull;
    uint32_t lastBssLogged = 0u;
    uint32_t lastScans = 0u;
    uint32_t lastFrames = 0u;
    uint64_t lastTxFrames = 0ull;
    uint32_t lastStaState = NW_STA_OFF;
    uint8_t lastBssid[6] = {};
    WifiPsTracker psTracker = {};
    uint32_t autoScan = 0u;
    (void)PE_parse_boot_argn("baldur-wifi-autoscan", &autoScan, sizeof(autoScan));
    bool initialScanKicked = (autoScan == 0u);
    uint32_t lastHandledPauseGen = 0u;

    for (;;) {
        if (stopRequested(startEpoch)) {
            printf("[BALDUR-WIFI] worker quiesce requested; stopping Ath12kWifi cleanly\n");
            gNetRadioReady = false;
            { MsiAccess access; if (access.held) msiDisableHw(); }
            nw_wifi_stop();
            wifiStopHardwareOnce(true, false, "worker-quiesce");
            publishSnapshot(0u, 0u);
            __atomic_store_n(&gSleepPaused, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&gWorkerExited, 1u, __ATOMIC_RELEASE);
            thread_terminate(current_thread());
            return;
        }

        // Opt-in deeper-sleep Wi-Fi worker pause (baldur-deep-sleep=1): submit STA PS ON
        // while preserving 802.11 association, publish generation-confirmed result (NEVER
        // report paused on PS failure!), and restore original PS cleanly on resume/rollback.
        const uint32_t pauseGen = __atomic_load_n(&gSleepPauseReqGen, __ATOMIC_SEQ_CST);
        if (pauseGen != 0u && pauseGen != lastHandledPauseGen) {
            lastHandledPauseGen = pauseGen;
            bool pauseOk = true;
            bool sleepForcedPs = false;
            const bool origPsApplied = psTracker.applied;
            if (gNetRadioReady && !nw_wifi_teardown_pending()) {
                nw_wifi_status pst = {};
                nw_wifi_status_get(&pst);
                if (pst.state == NW_STA_UP && !psTracker.applied) {
                    const int nsta = nw_ath12k_power_save((1u << 16) | 2u);
                    __atomic_store_n(&gPsLastRc, nsta, __ATOMIC_RELEASE);
                    if (nsta > 0) {
                        wifiPsRecordResult(psTracker, true, nsta, pNowMs());
                        __atomic_store_n(&gPsActive, 1u, __ATOMIC_RELEASE);
                        __atomic_store_n(&gPsStations, nsta, __ATOMIC_RELEASE);
                        sleepForcedPs = true;
                    } else {
                        __atomic_fetch_add(&gPsFailures, 1u, __ATOMIC_RELAXED);
                        __atomic_store_n(&gPsStations, 0, __ATOMIC_RELEASE);
                        pauseOk = false;
                    }
                }
            }
            const bool stillRequested =
                (__atomic_load_n(&gSleepPauseReqGen, __ATOMIC_SEQ_CST) == pauseGen) &&
                !stopRequested(startEpoch);
            if (pauseOk && stillRequested) {
                __atomic_store_n(&gSleepPaused, 1u, __ATOMIC_RELEASE);
                __atomic_store_n(&gSleepPauseResult, 1u, __ATOMIC_RELEASE);
                __atomic_store_n(&gSleepPauseAckGen, pauseGen, __ATOMIC_RELEASE);
                while (__atomic_load_n(&gSleepPauseReqGen, __ATOMIC_SEQ_CST) == pauseGen &&
                       !stopRequested(startEpoch)) {
                    msiWait(100u);
                }
                __atomic_store_n(&gSleepPaused, 0u, __ATOMIC_RELEASE);
            } else {
                // WMI PS failed, or caller timed out / cancelled before park: NEVER report paused!
                __atomic_store_n(&gSleepPaused, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&gSleepPauseResult, 2u, __ATOMIC_RELEASE);
                __atomic_store_n(&gSleepPauseAckGen, pauseGen, __ATOMIC_RELEASE);
            }
            // Restore original PS cleanly if we forced PS ON for this sleep cycle
            // (covers normal wake, WillNotSleep abort, and timeout rollback).
            if (sleepForcedPs && !origPsApplied && gNetRadioReady &&
                !nw_wifi_teardown_pending() && !stopRequested(startEpoch)) {
                nw_wifi_status pst = {};
                nw_wifi_status_get(&pst);
                if (pst.state == NW_STA_UP) {
                    const int nsta = nw_ath12k_power_save(0u);
                    __atomic_store_n(&gPsLastRc, nsta, __ATOMIC_RELEASE);
                    wifiPsRecordResult(psTracker, false, nsta, pNowMs());
                    if (nsta > 0) {
                        __atomic_store_n(&gPsActive, 0u, __ATOMIC_RELEASE);
                        __atomic_store_n(&gPsStations, nsta, __ATOMIC_RELEASE);
                    } else {
                        __atomic_fetch_add(&gPsFailures, 1u, __ATOMIC_RELAXED);
                    }
                }
            }
            lastTrafficMs = pNowMs();
            sliceStarted = pNowNs();
            continue;
        }

        const int busy = nw_wifi_step();

        if (!gNetRadioReady && nw_wifi_stats.stage >= 4u && !stopRequested(startEpoch)) {
            gNetRadioReady = true;
            gDiagPhase = 10u;
            gDiagStep = "ready";
            nw_wifi_status st = {};
            nw_wifi_status_get(&st);
            printf("[BALDUR-WIFI] Ath12kWifi stage=%u READY mac=%02x:%02x:%02x:%02x:%02x:%02x ch=%u\n",
                   nw_wifi_stats.stage,
                   st.mac[0], st.mac[1], st.mac[2], st.mac[3], st.mac[4], st.mac[5],
                   st.channels);
            baldur_wifi_net_radio_ready(st.mac);
            publishSnapshot(st.state, 0u);
        }

        if (gNetRadioReady && !initialScanKicked && !nw_wifi_teardown_pending() && !stopRequested(startEpoch)) {
            initialScanKicked = true;
            static const uint32_t kInitFreqs[] = {
                2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462, 2467, 2472,
                5180, 5200, 5220, 5240, 5745, 5765, 5785, 5805, 5825,
            };
            const int scRc = nw_wifi_scan_frequencies(
                nullptr, 0, kInitFreqs, sizeof(kInitFreqs) / sizeof(kInitFreqs[0]));
            lastScanMs = pNowMs();
            printf("[BALDUR-WIFI] autoscan (22 dual-band ch) -> %d\n", scRc);
        }

        const uint64_t now = pNowMs();
        const bool displayOff = (baldur_display_is_on != nullptr) && !baldur_display_is_on();
        uint64_t txFramesNow = 0ull;
        baldur_wifi_net_stats(&txFramesNow, nullptr, nullptr);
        const bool traffic = nw_wifi_stats.frames != lastFrames || txFramesNow != lastTxFrames ||
            __atomic_load_n(&gLastActivityMs, __ATOMIC_ACQUIRE) > lastTrafficMs;
        if (nw_wifi_stats.frames != lastFrames) {
            lastFrames = nw_wifi_stats.frames;
            lastTrafficMs = now;
            __atomic_store_n(&gLastActivityMs, now, __ATOMIC_RELEASE);
        }
        if (txFramesNow != lastTxFrames) {
            lastTxFrames = txFramesNow;
            lastTrafficMs = now;
            __atomic_store_n(&gLastActivityMs, now, __ATOMIC_RELEASE);
        }
        if (nw_wifi_stats.scans != lastScans) {
            lastScans = nw_wifi_stats.scans;
            lastTrafficMs = now;
            lastScanMs = now;
            __atomic_store_n(&gLastActivityMs, now, __ATOMIC_RELEASE);
        }
        const uint64_t extActivity = __atomic_load_n(&gLastActivityMs, __ATOMIC_ACQUIRE);
        if (extActivity > lastTrafficMs) {
            lastTrafficMs = extActivity;
        }

        nw_wifi_status st = {};
        if (gNetRadioReady) {
            nw_wifi_status_get(&st);
        }
        const bool teardownPending = (nw_wifi_teardown_pending() != 0);
        const bool transientState =
            (st.state != NW_STA_OFF && st.state != NW_STA_IDLE && st.state != NW_STA_UP);
        if (transientState || teardownPending) {
            lastTrafficMs = now;
        }
        const bool scanOrAssocActive =
            transientState || teardownPending ||
            (lastScanMs != 0ull && now < lastScanMs + 5000ull);

        msiConfirm(now, st.state, teardownPending, busy != 0 || traffic);
        nw_wifi_irq_mode(msiTrusted() ? 1 : 0);

        /* Refresh DMA allocation telemetry on worker. */
        if (gNetRadioReady && now >= nextStatsSample) {
            nextStatsSample = now + 1000ull;
            struct nw_buffer_stats bs = {};
            nw_wifi_buffer_stats_get(&bs);
            __atomic_store_n(&gDmaAllocations, bs.dma_allocations, __ATOMIC_RELEASE);
        }

        const uint64_t idleMs = (now >= lastTrafficMs) ? (now - lastTrafficMs) : 0ull;

        if (gNetRadioReady && !teardownPending) {
            const bool staUp = (st.state == NW_STA_UP);
            const bool newJoin = staUp && (lastStaState != NW_STA_UP || memcmp(lastBssid, st.bssid, 6u) != 0);
            if (newJoin || (!staUp && (psTracker.applied || lastStaState == NW_STA_UP))) {
                if (newJoin) memcpy(lastBssid, st.bssid, 6u);
                else memset(lastBssid, 0, sizeof(lastBssid));
                /* Reset PS state & retry backoff cleanly on reconnect or disconnect. */
                wifiPsReset(psTracker);
                __atomic_store_n(&gPsLastRc, 0, __ATOMIC_RELEASE);
                __atomic_store_n(&gPsActive, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&gPsStations, 0, __ATOMIC_RELEASE);
            }
            lastStaState = st.state;

            if (staUp) {
                const uint32_t psMode = __atomic_load_n(&gPsMode, __ATOMIC_ACQUIRE);
                const uint32_t psHint = __atomic_load_n(&gPsNetHint, __ATOMIC_ACQUIRE);
                const bool wantPs = wifiComputeWantPs(psMode, psHint, displayOff, idleMs);
                if (wifiPsShouldApply(psTracker, psMode, wantPs, now)) {
                    /* bit 1 = ON, bits 16..23 = listen interval 1 beacon (zero missed DTIM/mDNS). */
                    const uint32_t how = wantPs ? ((1u << 16) | 2u) : 0u;
                    const int nsta = nw_ath12k_power_save(how);
                    __atomic_store_n(&gPsLastRc, nsta, __ATOMIC_RELEASE);
                    wifiPsRecordResult(psTracker, wantPs, nsta, now);
                    if (nsta > 0) {
                        __atomic_store_n(&gPsActive, psTracker.applied ? 1u : 0u, __ATOMIC_RELEASE);
                        __atomic_store_n(&gPsStations, nsta, __ATOMIC_RELEASE);
                        printf("[BALDUR-WIFI] STA PS WMI submitted -> %s (mode=%u hint=%u dark=%u sta=%d)\n",
                               psTracker.applied ? "ON" : "OFF", psMode, psHint, displayOff ? 1u : 0u, nsta);
                    } else {
                        /* Never mark enable/disable as succeeded on error or 0-STA; apply bounded backoff. */
                        __atomic_fetch_add(&gPsFailures, 1u, __ATOMIC_RELAXED);
                        __atomic_store_n(&gPsStations, 0, __ATOMIC_RELEASE);
                    }
                }
            }
        }

        if (now >= nextSnapAt) {
            nextSnapAt = now + 200ull;
            const int b = gNetRadioReady ? nw_wifi_bss_count() : 0;
            publishSnapshot(st.state, (b > 0) ? static_cast<uint32_t>(b) : nw_wifi_stats.bss_seen);
        }

        if (!busy) {
            __atomic_fetch_add(&gPollTicks, 1u, __ATOMIC_RELAXED);
            const bool trusted = msiTrusted();
            const unsigned capMs = wifiComputeIdleSleepCapMs(
                trusted, gNetRadioReady, st.state, scanOrAssocActive, displayOff, idleMs);
            if (trusted) {
                const unsigned wait = nw_wifi_wait_ms(capMs);
                if (wait) msiWait(wait);
            } else {
                unsigned waitMs = 1u;
                if (capMs > 1u) {
                    nw_wifi_irq_mode(1);
                    const unsigned w = nw_wifi_wait_ms(capMs);
                    nw_wifi_irq_mode(0);
                    if (w > 1u) waitMs = w;
                }
                msiWait(waitMs);
            }
            sliceStarted = pNowNs();
        } else {
            /* Keep draining queued work immediately without falsely resetting traffic idle time
             * on background beacons/housekeeping timers. */
            if (pNowNs() - sliceStarted >= 4000000ull) {
                thread_yield_to_preemption();
                sliceStarted = pNowNs();
            }
        }

        if (now >= nextReport) {
            nextReport = now + (lastBssLogged == 0u ? 5000ull : 20000ull);
            const int bss = nw_wifi_bss_count();
            const unsigned ctlUp = (gControlClient != nullptr) ? 1u : 0u;
            printf("[BALDUR-WIFI] ath12k stage=%u sta=%u ctl=%u scans=%u bss=%d beacons=%u frames=%u "
                   "msi=%u/%08x polls=%llu ps=%u dma=%zu/%zuM\n",
                   nw_wifi_stats.stage, st.state, ctlUp, nw_wifi_stats.scans, bss,
                   nw_wifi_stats.beacons, nw_wifi_stats.frames,
                   __atomic_load_n(&gMsiCount, __ATOMIC_RELAXED),
                   __atomic_load_n(&gMsiBits, __ATOMIC_RELAXED),
                   (unsigned long long)__atomic_load_n(&gPollTicks, __ATOMIC_RELAXED),
                   __atomic_load_n(&gPsActive, __ATOMIC_RELAXED),
                   gArena.used >> 20, gArena.bytes >> 20);
            if (bss > 0 && static_cast<uint32_t>(bss) != lastBssLogged) {
                lastBssLogged = static_cast<uint32_t>(bss);
                logDiscoveredBss();
            }
        }
    }
}

}  // namespace

extern "C" {

void baldur_wifi_logf(int level, const char *fmt, ...)
{
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    pLog(level, line);
}

void baldur_wifi_runtime_wake(void)
{
    __atomic_store_n(&gLastActivityMs, pNowMs(), __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gMsiWake)));
}

void baldur_wifi_runtime_ps_hint(uint32_t mode)
{
    __atomic_store_n(&gPsNetHint, mode, __ATOMIC_RELEASE);
    __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gMsiWake)));
}

bool baldur_wifi_sleep_suspend(bool enter)
{
    if (!enter) {
        __atomic_store_n(&gSleepPauseReqGen, 0u, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&gStarted, __ATOMIC_ACQUIRE) != 0u &&
            __atomic_load_n(&gWorkerExited, __ATOMIC_ACQUIRE) == 0u) {
            __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
            thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gMsiWake)));
            if (canBlockNow() && current_thread() != gWorkerThread) {
                for (unsigned waited = 0u;
                     waited < 200u &&
                     __atomic_load_n(&gSleepPaused, __ATOMIC_ACQUIRE) != 0u &&
                     __atomic_load_n(&gWorkerExited, __ATOMIC_ACQUIRE) == 0u;
                     waited += 5u) {
                    IOSleep(5);
                }
            }
        }
        return (__atomic_load_n(&gSleepPaused, __ATOMIC_ACQUIRE) == 0u ||
                __atomic_load_n(&gWorkerExited, __ATOMIC_ACQUIRE) != 0u);
    }
    if (!__atomic_load_n(&gStarted, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&gQuiescing, __ATOMIC_ACQUIRE) != 0u ||
        __atomic_load_n(&gWorkerExited, __ATOMIC_ACQUIRE) != 0u ||
        !canBlockNow() || current_thread() == gWorkerThread) {
        return false;
    }
    uint32_t gen = __atomic_add_fetch(&gSleepPauseSeq, 1u, __ATOMIC_SEQ_CST);
    if (gen == 0u) {
        gen = __atomic_add_fetch(&gSleepPauseSeq, 1u, __ATOMIC_SEQ_CST);
    }
    __atomic_store_n(&gSleepPauseResult, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gSleepPauseReqGen, gen, __ATOMIC_SEQ_CST);
    __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gMsiWake)));

    bool confirmed = false;
    for (unsigned waited = 0u; waited < 300u; waited += 10u) {
        if (__atomic_load_n(&gSleepPauseReqGen, __ATOMIC_SEQ_CST) != gen) {
            // Cancelled concurrently by WillNotSleep / resume.
            return false;
        }
        if (__atomic_load_n(&gWorkerExited, __ATOMIC_ACQUIRE) != 0u) {
            break;
        }
        if (__atomic_load_n(&gSleepPauseAckGen, __ATOMIC_ACQUIRE) == gen) {
            const uint32_t res = __atomic_load_n(&gSleepPauseResult, __ATOMIC_ACQUIRE);
            if (res == 1u) {
                confirmed = true;
            }
            break;
        }
        IOSleep(10);
    }
    if (!confirmed) {
        uint32_t expected = gen;
        (void)__atomic_compare_exchange_n(&gSleepPauseReqGen, &expected, 0u, false,
                                          __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
        __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
        thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gMsiWake)));
        printf("[BALDUR-WIFI] sleep suspend gen=%u cancelled/failed (ack=%u res=%u)\n",
               gen,
               __atomic_load_n(&gSleepPauseAckGen, __ATOMIC_ACQUIRE),
               __atomic_load_n(&gSleepPauseResult, __ATOMIC_ACQUIRE));
        return false;
    }
    return true;
}

void baldur_wifi_quiesce(void)
{
    if (!__atomic_load_n(&gStarted, __ATOMIC_ACQUIRE)) return;
    __atomic_add_fetch(&gStopEpoch, 1u, __ATOMIC_ACQ_REL);
    __atomic_store_n(&gQuiescing, 1u, __ATOMIC_RELEASE);

    /* If early PM shutdown or worker already completed hardware teardown, never run it twice. */
    if (__atomic_load_n(&gHwTeardownOwner, __ATOMIC_ACQUIRE) >= 2u) {
        return;
    }

    const bool sched = canBlockNow() && current_thread() != gWorkerThread;
    baldur_wifi_net_quiesce_sync(sched ? 1 : 0);
    __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gMsiWake)));

    if (sched) {
        for (unsigned waited = 0u; waited < 500u; waited += 10u) {
            if (__atomic_load_n(&gWorkerExited, __ATOMIC_ACQUIRE) ||
                __atomic_load_n(&gHwTeardownOwner, __ATOMIC_ACQUIRE) >= 2u) {
                break;
            }
            IOSleep(10);
        }
    }

    /* If worker exited and completed teardown, do not run it again; otherwise run emergency
     * standalone hardware isolation (never taking shared SMMU lock in terminal/timeout path). */
    const bool emergency = !sched || !__atomic_load_n(&gWorkerExited, __ATOMIC_ACQUIRE);
    wifiStopHardwareOnce(true, emergency, emergency ? "terminal-emergency" : "quiesce");
    printf("[BALDUR-WIFI] quiesce complete (worker_exited=%u owner=%u)\n",
           __atomic_load_n(&gWorkerExited, __ATOMIC_ACQUIRE),
           __atomic_load_n(&gHwTeardownOwner, __ATOMIC_ACQUIRE));
}

int baldur_wifi_settle_state(void)
{
    return __atomic_load_n(&gWifiSettled, __ATOMIC_ACQUIRE);
}

void baldur_wifi_diag(uint32_t *outPhase, const char **outStep, int *outErr,
                      uint32_t *outBss, uint32_t *outState)
{
    WifiSnapshot snap = {};
    if (gSnapLock && canBlockNow()) {
        IOLockLock(gSnapLock);
        snap = gSnap;
        IOLockUnlock(gSnapLock);
    }
    if (outPhase) *outPhase = snap.valid ? snap.diagPhase : gDiagPhase;
    if (outStep)  *outStep  = snap.valid && snap.diagStep ? snap.diagStep : gDiagStep;
    if (outErr)   *outErr   = snap.valid ? snap.lastErr : gLastErr;
    if (outBss)   *outBss   = snap.valid ? snap.bssCount : 0u;
    if (outState) *outState = snap.valid ? snap.staState : 0u;
}

void native_baldur_wifi_start(void)
{
    int mode = 0;
    (void)PE_parse_boot_argn("baldur-wifi", &mode, sizeof(mode));
    if (mode <= 0) return;
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    gBootMode = mode;
    if (mode == 1) {
        baldur_wifi_net_start();
    }
    thread_t thread = nullptr;
    if (kernel_thread_start(wifiWorker, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    } else {
        gLastErr = ENOMEM;
        gDiagStep = "thread start";
    }
}

}  // extern "C"
