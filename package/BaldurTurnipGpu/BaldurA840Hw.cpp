// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) Adreno 840v2 (0x44050a31) hardware engine for TurnipMetal.
//
// Combines TB323FU's proven SM8850P bring-up (GCC/GPUCC/SCM/GMU/HFI/ZAP/SQE/UBWC6/
// nonctxt/protect/DCVS) with TurnipMetal's chip-agnostic kernel core (GpuDevice,
// GpuSpace on ArmSmmu4KPaged, 4-ring CP preemption BaldurA840Rings, GpuWalker with
// TLBI + Qualcomm PRR discard, clock pairing, GIC SPI 300 IRQ, and genuine hang recovery).
#include "BaldurA840Hw.h"
#include "BaldurA840FenceTracker.h"
#include "BaldurA840Regs.h"
#include "BaldurA840Rings.h"
#include "BaldurA840Tables.h"
#include "core/GpuDevice.h"
#include "core/GpuUserClient.h"

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/param.h>
#include <sys/sysctl.h>
#include <vm/memory_types.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>

SYSCTL_DECL(_kern);

extern "C" {
#include "ArmSmmu4KMmio.h"
#include "ArmSmmu4KStreams.h"
#include "BaldurAddonFw.h"
}

extern "C" {
vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);
void ml_io_unmap(vm_offset_t, vm_size_t);
void clean_dcache64(addr64_t addr, unsigned length, int is_phys);
kern_return_t thread_terminate(thread_t);
void baldur_gpu_activity_notify(uint32_t busy_pct) __attribute__((weak_import));
}

/* Compile-time layout & window invariants (P0-04, P0-06). */
static_assert(A840_CX_MISC_SLICE_OFF + 4u <= A840_CX_MISC_SIZE, "CX_MISC slice offset in bounds");
static_assert(A840_CX_MISC_SW_FUSE_OFF + 4u <= A840_CX_MISC_SIZE, "CX_MISC SW_FUSE offset in bounds");
static_assert(A840_GPU_PA + 4ull * A8XX_CX_MISC_SW_FUSE_VALUE == A840_CX_MISC_PA + A840_CX_MISC_SW_FUSE_OFF,
              "CX_MISC SW_FUSE physical address matches Kaanapali DT cx_mem second page");
static_assert(A840_GMEM_BASE >= A840_GMEM_WINDOW_BASE &&
              A840_GMEM_BASE + A840_GMEM_BYTES <= A840_GMEM_WINDOW_END,
              "GMEM lies within reserved exclusion window");
static_assert(A840_PREEMPT_RECORD_BYTES <= A840_PREEMPT_RECORD_STRIDE,
              "preemption record fits within stride");
static_assert(A840_PREEMPT_RECORD_BASE >= A840_GMEM_WINDOW_END,
              "preemption records must lie outside GMEM exclusion window [0x04000000, 0x20000000)");
static_assert(A840_PREEMPT_RECORD_BASE + uint64_t(GpuRings::Count) * A840_PREEMPT_RECORD_STRIDE <= (1ull << 32),
              "all 4 preemption records must lie below 4 GiB");
static_assert(BaldurPerRingFenceTracker::kRingCount == GpuRings::Count,
              "per-ring fence tracker ring count must match GpuRings::Count");

/* Exposed for thermal/body DCVS ceilings (matches BaldurA840Core.c contract). */
extern "C" {
uint32_t baldur_a840_thermal_top = 0;
uint32_t baldur_a840_body_top = 0;
}

namespace {

/* ---- SM8850P TrustZone SMC helper -------------------------------------------------- */
struct ScmRes {
    uint64_t a0, a1, a2, a3;
};

constexpr uint64_t scmFn(uint32_t svc, uint32_t cmd)
{
    return (1ull << 30) | (2ull << 24) | ((uint64_t(svc) & 0xffu) << 8) | (cmd & 0xffu);
}
constexpr uint64_t scmArgs(uint32_t n) { return uint64_t(n) & 0xfu; }

constexpr uint32_t kScmRw = 2u;
constexpr uint32_t kScmWaitqSleep = 2u;
constexpr uint32_t kScmSvcWaitq = 0x24u;
constexpr uint32_t kScmWaitqResume = 0x02u;
constexpr uint32_t kScmWaitqGetCtx = 0x03u;
constexpr uint32_t kScmWakeOne = 1u;
constexpr uint32_t kScmSvcGpu = 0x28u;
constexpr uint32_t kScmGpuInitRegs = 0x01u;
constexpr uint32_t kGpuAlwaysEnReq = (1u << 0);
constexpr uint32_t kGpuTsenseEnReq = (1u << 3);

IOLock *gScmLock = nullptr;

void scmSmcRaw(uint64_t fn, uint64_t arginfo, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, ScmRes *res)
{
    uint64_t a0 = fn, a6 = 0;
    for (;;) {
#ifdef __aarch64__
        register uint64_t r0 __asm__("x0") = a0;
        register uint64_t r1 __asm__("x1") = arginfo;
        register uint64_t r2 __asm__("x2") = x2;
        register uint64_t r3 __asm__("x3") = x3;
        register uint64_t r4 __asm__("x4") = x4;
        register uint64_t r5 __asm__("x5") = x5;
        register uint64_t r6 __asm__("x6") = a6;
        register uint64_t r7 __asm__("x7") = 0;
        __asm__ volatile("smc #0"
            : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3), "+r"(r4), "+r"(r5), "+r"(r6), "+r"(r7)
            :
            : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
        res->a0 = r0;
        res->a1 = r1;
        res->a2 = r2;
        res->a3 = r3;
        if (r0 != 1u) {
            return;
        }
        a0 = 1u;
        a6 = r6;
#else
        (void)a0; (void)a6; (void)arginfo; (void)x2; (void)x3; (void)x4; (void)x5;
        *res = {1, 0, 0, 0};
        return;
#endif
    }
}

void scmSmc(uint64_t fn, uint64_t arginfo, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, ScmRes *res)
{
    if (gScmLock) IOLockLock(gScmLock);
    scmSmcRaw(fn, arginfo, x2, x3, x4, x5, res);
    for (unsigned n = 0; res->a0 == kScmWaitqSleep && n < 16u; ++n) {
        const uint64_t call = res->a2;
        ScmRes w{};
        for (unsigned ms = 0; ms < 5000u; ++ms) {
            scmSmcRaw(scmFn(kScmSvcWaitq, kScmWaitqGetCtx), scmArgs(0), 0, 0, 0, 0, &w);
            if (w.a0 == 0 && w.a2 == kScmWakeOne) {
                break;
            }
            IODelay(1000);
        }
        scmSmcRaw(scmFn(kScmSvcWaitq, kScmWaitqResume), scmArgs(1), call, 0, 0, 0, res);
    }
    if (gScmLock) IOLockUnlock(gScmLock);
}

/* ---- MMIO helpers ------------------------------------------------------------------ */
vm_offset_t gDbVa = 0;
vm_offset_t gGcc71Va = 0;
vm_offset_t gGcc52Va = 0;
vm_offset_t gCcVa = 0;
vm_offset_t gCxMiscVa = 0;
vm_offset_t gSmmuVa = 0;
vm_offset_t gGmuVa = 0;
vm_offset_t gGpuVa = 0;

bool debugLogsEnabled(void)
{
    uint32_t dbg = 0u;
    return PE_parse_boot_argn("baldur-turnip-debug", &dbg, sizeof(dbg)) != 0 && dbg != 0u;
}

uint32_t mmioRd(vm_offset_t base, uint32_t off)
{
    const uint32_t v = *reinterpret_cast<const volatile uint32_t *>(base + off);
#ifdef __aarch64__
    __asm__ volatile("dmb oshld" ::: "memory");
#endif
    return v;
}

uint64_t mmioRd64(vm_offset_t base, uint32_t off)
{
    const uint64_t v = *reinterpret_cast<const volatile uint64_t *>(base + off);
#ifdef __aarch64__
    __asm__ volatile("dmb oshld" ::: "memory");
#endif
    return v;
}

void mmioWr(vm_offset_t base, uint32_t off, uint32_t v)
{
#ifdef __aarch64__
    __asm__ volatile("dmb oshst" ::: "memory");
#endif
    *reinterpret_cast<volatile uint32_t *>(base + off) = v;
#ifdef __aarch64__
    __asm__ volatile("dsb osh" ::: "memory");
#endif
}

bool cxMiscRd(uint32_t off, uint32_t *out)
{
    if (!gCxMiscVa || !out || (off & 3u) != 0u || off > A840_CX_MISC_SIZE - 4u) {
        return false;
    }
    *out = mmioRd(gCxMiscVa, off);
    return true;
}

uint32_t mmioPoll(vm_offset_t base, uint32_t off, uint32_t mask, uint32_t want, unsigned us, bool *ok)
{
    uint32_t v = mmioRd(base, off);
    for (unsigned t = 0; (v & mask) != want && t < us; t += 10u) {
        IODelay(10);
        v = mmioRd(base, off);
    }
    *ok = ((v & mask) == want);
    return v;
}

uint32_t gr(uint32_t dw) { return mmioRd(gGpuVa, 4u * dw); }
void gw(uint32_t dw, uint32_t v) { mmioWr(gGpuVa, 4u * dw, v); }
void gw64(uint32_t dw, uint64_t v)
{
    gw(dw, static_cast<uint32_t>(v));
    gw(dw + 1u, static_cast<uint32_t>(v >> 32));
}
void gwPipe(uint32_t pipe, uint32_t dw, uint32_t v)
{
    gw(A8XX_CP_APERTURE_CNTL_HOST, A8XX_CP_APERTURE_PIPE(pipe));
    gw(dw, v);
}
uint32_t grPipe(uint32_t pipe, uint32_t dw)
{
    gw(A8XX_CP_APERTURE_CNTL_HOST, A8XX_CP_APERTURE_PIPE(pipe));
    return gr(dw);
}
uint32_t grPipeSlice(uint32_t pipe, uint32_t slice, uint32_t dw)
{
    gw(A8XX_CP_APERTURE_CNTL_HOST, A8XX_CP_APERTURE_PIPE_SLICE(pipe, slice));
    return gr(dw);
}
uint32_t gmuRd(uint32_t dw)
{
    const uint64_t phys = A840_GPU_PA + 4ull * uint64_t(dw);
    if (phys < A840_GMU_PA || phys - A840_GMU_PA > A840_GMU_SIZE - 4u) {
        panic("BALDUR TurnipGpu: gmuRd OOB dword %#x", dw);
    }
    return mmioRd(gGmuVa, static_cast<uint32_t>(phys - A840_GMU_PA));
}
void gmuWr(uint32_t dw, uint32_t v)
{
    const uint64_t phys = A840_GPU_PA + 4ull * uint64_t(dw);
    if (phys < A840_GMU_PA || phys - A840_GMU_PA > A840_GMU_SIZE - 4u) {
        panic("BALDUR TurnipGpu: gmuWr OOB dword %#x", dw);
    }
    mmioWr(gGmuVa, static_cast<uint32_t>(phys - A840_GMU_PA), v);
}

/* ---- cmd-db ------------------------------------------------------------------------ */
uint16_t db16(uint32_t off)
{
    if (!gDbVa || off > A840_CMDDB_SIZE - 2u) {
        return 0u;
    }
    return static_cast<uint16_t>(mmioRd(gDbVa, off & ~3u) >> (8u * (off & 3u)));
}

int cmddbFind(const char *res, uint32_t *addr, uint32_t *aux, uint32_t *auxlen)
{
    if (!gDbVa || !res || !addr || !aux || !auxlen) {
        return ENXIO;
    }
    uint32_t key[2] = {0, 0};
    for (unsigned i = 0; i < 8u && res[i]; ++i) {
        key[i / 4u] |= uint32_t(static_cast<uint8_t>(res[i])) << (8u * (i % 4u));
    }
    for (unsigned i = 0; i < 8u; ++i) {
        const uint32_t h = 8u + 16u * i;
        if (!db16(h)) {
            break;
        }
        const uint32_t entries = 144u + db16(h + 2u);
        const uint32_t data = 144u + db16(h + 4u);
        const unsigned count = db16(h + 6u);
        if (entries >= A840_CMDDB_SIZE || data > A840_CMDDB_SIZE) {
            continue;
        }
        for (unsigned j = 0; j < count && uint64_t(entries) + 24ull * (j + 1u) <= A840_CMDDB_SIZE; ++j) {
            const uint32_t e = entries + 24u * j;
            if (mmioRd(gDbVa, e) == key[0] && mmioRd(gDbVa, e + 4u) == key[1]) {
                const uint32_t aLen = db16(e + 20u);
                const uint32_t aOff = data + db16(e + 22u);
                if (aOff > A840_CMDDB_SIZE || aLen > A840_CMDDB_SIZE - aOff) {
                    return EINVAL;
                }
                *addr = mmioRd(gDbVa, e + 16u);
                *auxlen = aLen;
                *aux = aOff;
                return 0;
            }
        }
    }
    return ENOENT;
}

unsigned cmddbLevels(const char *res, uint16_t *out, unsigned max)
{
    uint32_t addr = 0, aux = 0, len = 0;
    if (cmddbFind(res, &addr, &aux, &len)) {
        return 0;
    }
    const unsigned n = (len / 2u < max) ? (len / 2u) : max;
    for (unsigned k = 0; k < n; ++k) {
        out[k] = db16(aux + 2u * k);
    }
    return n;
}

bool arcVote(uint32_t level, const uint16_t *pri, unsigned np, const uint16_t *sec, unsigned ns, uint32_t *vote)
{
    unsigned p = 0, s = 0, j = 0;
    for (j = 0; j < np; ++j) {
        if (pri[j] >= level) {
            p = j;
            break;
        }
    }
    if (j == np) {
        return false;
    }
    for (j = 0; j < ns; ++j) {
        if (sec[j] >= level) {
            s = j;
            break;
        } else if (sec[j]) {
            s = j;
        }
    }
    *vote = ((uint32_t(pri[p]) & 0xffffu) << 16) | (s << 8) | p;
    return true;
}

/* ---- Firmware loader (BaldurAddonFw) ----------------------------------------------- */
uint8_t *loadFwFile(const char *name, uint64_t *outSize)
{
    const uint8_t *cached = nullptr;
    uint32_t len = 0;
    if (baldur_addon_fw_get_cached(name, &cached, &len) == 0 && cached && len) {
        auto *buf = static_cast<uint8_t *>(IOMallocData(len));
        if (!buf) {
            return nullptr;
        }
        memcpy(buf, cached, len);
        *outSize = len;
        return buf;
    }
    char path[96];
    snprintf(path, sizeof(path), "firmware/%s", name);
    uint8_t *loaded = nullptr;
    if (baldur_addon_fw_load_any(path, &loaded, &len) != 0 || !loaded || !len) {
        printf("BALDUR TurnipGpu: failed to load firmware %s\n", path);
        if (loaded && len) {
            IOFreeData(loaded, len);
        }
        return nullptr;
    }
    *outSize = len;
    return loaded;
}

/* ---- Driver global state ----------------------------------------------------------- */
struct GmuBuf {
    const char *name;
    uint64_t iova;
    uint64_t bytes;
    unsigned perm;
    GpuMemory mem;
};

GmuBuf gGmuBufs[5] = {
    {"icache", 0x00004000u, 0x00FFC000u, ArmSmmu4KRead | ArmSmmu4KWrite | ArmSmmu4KExecute | ArmSmmu4KPrivileged, {}},
    {"dummy",  0x60000000u, 0x00004000u, ArmSmmu4KRead | ArmSmmu4KWrite, {}},
    {"log",    0x60004000u, 0x00004000u, ArmSmmu4KRead | ArmSmmu4KWrite, {}},
    {"hfi",    0x60008000u, 0x00004000u, ArmSmmu4KRead | ArmSmmu4KWrite, {}},
    {"debug",  0x60400000u, 0x00007000u, ArmSmmu4KRead | ArmSmmu4KWrite, {}},
};
constexpr unsigned kGmuBufCount = 5u;

/* Kernel-owned GPU objects mapped inside GpuSpace below 4 GiB. */
struct KernelGpuObj {
    GpuMemory mem;
    GpuRange range;
    bool wc;
};

GpuMemory gZerosPage;
GpuRange gNullGuardRange;
GpuRange gGmemExclusionRange;
KernelGpuObj gSqeObj;
KernelGpuObj gRingObjs[GpuRings::Count];
KernelGpuObj gMemptrsObjs[GpuRings::Count];
KernelGpuObj gRecordObjs[GpuRings::Count];
KernelGpuObj gSmmuInfoObj;
KernelGpuObj gPostambleObj;
KernelGpuObj gScratchObj;
KernelGpuObj gPwrupObj;

/* Cached GMU firmware for hang recovery re-boot without touching VFS. */
uint8_t *gGmuFwCopy = nullptr;
uint64_t gGmuFwLen = 0;

/* SMMU state */
ArmSmmu4KMmio gSmmuMmio{};
ArmSmmu4KIo gSmmuIo{};
GpuMemory gGmuTablesMem;
ArmSmmu4KConfig gGmuTcfg{};
ArmSmmu4KResult gGmuTRes{};
ArmSmmu4KContextConfig gGmuCtx{};
ArmSmmu4KStreamState gGmuStreams{};
ArmSmmu4KConfig gGpuLowerCfg{};
ArmSmmu4KResult gGpuLowerRes{};
ArmSmmu4KContextConfig gGpuCtx{};
ArmSmmu4KStreamState gGpuStreams{};
uint32_t gSmmuId0 = 0, gSmmuId1 = 0, gSmmuId2 = 0;
uint32_t gGpuCbOff = 0;
unsigned gOutputBits = 36u;
uint64_t gGpuRootPa = 0;
uint64_t gGpuTtbr0 = 0;
bool gLpacRouted = false;
bool gLpacPreExisting = false;
uint64_t gPrrPhysical = 0;
IOLock *gTlbLock = nullptr;

/* Core TurnipMetal engine */
GpuSpace gSpace;
BaldurA840Rings gRings;
BaldurPerRingFenceTracker gFenceTracker;
IOSimpleLock *gFenceLock = nullptr;
GpuDevice gDevice;
BaldurA840ClockPair gBootClocks{};

/* Hardware status / capabilities */
uint32_t gChipId = A840_CHIP_ID_3SLICE;
uint32_t gCores = A840_SHADER_PROCESSORS;
uint32_t gSliceMask = 0x7u;
uint32_t gFirstSlice = 0u;
uint32_t gSwFuse = 0;
bool gSwFuseValid = false;
bool gCoherent = false;
bool gZapOk = false;
bool gSingleRing = false;
bool gPwrupPatched = false;
uint32_t gPwrupBytes = 0;
uint32_t gPwrupHeader = 0;
uint32_t gPwrupGmemProtect = 0;
uint32_t gHwReady = 0;
uint32_t gPolling = 1;
uint32_t gLost = 0;
uint32_t gRecovering = 0;
uint32_t gDmaStopped = 0;
uint32_t gHolders = 0;
uint32_t gIrqActive = 0;
uint32_t gRetireActive = 0;
uint32_t gHfiSeq = 0;
uint32_t gDcvsKick = 0;
uint32_t gInputBoostMs = 0;
uint32_t gInitialPerf = 3u;
uint32_t gInitialBw = 2u;
uint32_t gLastFaultFsr = 0;
uint64_t gLastFaultFar = 0;
uint64_t gFaultTotalCount = 0;
uint32_t gFaultBurstCount = 0;
uint64_t gFaultBurstStart = 0;
uint32_t gRecoveryCount = 0;

/* Cumulative RBBM_INT_0_STATUS cause counters (recorded in IRQ before clearing status). */
uint64_t gIrqIntCacheFlush = 0;
uint64_t gIrqIntCpSw = 0;
uint64_t gIrqIntCpHwErr = 0;
uint64_t gIrqIntHang = 0;
uint64_t gIrqIntAhbErr = 0;
uint64_t gIrqIntUcheOob = 0;
uint64_t gIrqIntUcheTrap = 0;
uint64_t gIrqIntTsbErr = 0;
uint64_t gIrqIntSwFuse = 0;
uint64_t gIrqIntOther = 0;

/* Cached register snapshots for read-only kern.baldur_turnipgpu sysctl (never touches MMIO in sysctl). */
struct DiagSnapshot {
    uint32_t valid;
    uint32_t gen;
    uint32_t gmemProtect;
    uint32_t ucheGmemMin;
    uint32_t spGmemMin;
    uint32_t ucheMode;
    uint32_t rbCcuCntl;
    uint32_t rbCsGmemSr;
    uint32_t spReadSel;
    uint32_t rbRbpCntl;
    uint32_t rbDbgEco;
    uint32_t rbbmStatus;
    uint32_t cpGlobalInt;
    uint32_t brHwFault;
    uint32_t brSwFault;
    uint32_t brProtStat;
    uint32_t bvHwFault;
    uint32_t bvSwFault;
    uint32_t bvProtStat;
    uint32_t fsr;
    uint32_t ttbr0Match;
    uint64_t ifpcTicks;
};
DiagSnapshot gBootSnap{};
DiagSnapshot gLiveSnap{};
IOLock *gApertureLock = nullptr;
IOLock *gDiagLock = nullptr;
struct sysctl_oid gTurnipGpuOid{};
bool gTurnipSysctlReg = false;

/* Rolling recovery window: max 5 recoveries within 60 seconds. */
constexpr unsigned kMaxRecoveriesInWindow = 5u;
constexpr uint64_t kRecoveryWindowNs = 60000000000ull;
uint64_t gRecoveryHistory[kMaxRecoveriesInWindow] = {};
unsigned gRecoveryHistoryCount = 0;

/* Synchronization / async calls */
IOLock *gRecoverLock = nullptr;
IOLock *gHfiLock = nullptr;
GpuCall *gRetireCall = nullptr;
GpuCall *gRecoverCall = nullptr;
int gDcvsChan = 0;
int gRecoverWaitChan = 0;
void (*gIrqEnableFn)(void) = nullptr;
bool (*gIrqMaskFn)(bool) = nullptr;
bool gIrqRequested = false;

/* IRQ storm guard (progress-aware with bounded cooldown) */
uint64_t gIrqCount = 0;
uint32_t gIrqEmptyRun = 0;
uint32_t gIrqLastProgress = 0;
uint32_t gIrqNoProgRun = 0;
uint64_t gIrqNoProgStart = 0;
uint32_t gIrqStormActive = 0;
uint32_t gIrqStormReenables = 0;
uint64_t gIrqCooldownUntil = 0;
uint32_t gRecoveryCause = 0;
const char *gRecoveryReason = "";

/* ---- A840v2 OPP / Bandwidth / hw_init tables (proven on TB323FU) ------------------- */
struct Opp {
    uint32_t hz;
    uint32_t level;
};
constexpr Opp kGpuOpps[] = {
    {160000000u, 0x32u},  {191000000u, 0x33u},  {222000000u, 0x34u},  {282000000u, 0x36u},
    {342000000u, 0x38u},  {382000000u, 0x3cu},  {422000000u, 0x40u},  {461000000u, 0x4cu},
    {500000000u, 0x50u},  {578000000u, 0x80u},  {646000000u, 0x90u},  {726000000u, 0xc0u},
    {826000000u, 0xe0u},  {902000000u, 0x100u}, {1000000000u, 0x180u},{1050000000u, 0x1a0u},
    {1100000000u, 0x1b0u},{1200000000u, 0x1c0u},
};
constexpr Opp kGmuOpps[] = {
    {475000000u, 0x38u}, {575000000u, 0x40u}, {700000000u, 0x80u}, {750000000u, 0x100u},
};
constexpr unsigned kNGpu = 1u + sizeof(kGpuOpps) / sizeof(kGpuOpps[0]);
constexpr unsigned kNGmu = 1u + sizeof(kGmuOpps) / sizeof(kGmuOpps[0]);

constexpr uint32_t kGpuDdrKbps[] = {
    0u, 2136718u, 5285156u, 6074218u, 6672899u, 8171875u,
    10687500u, 12449218u, 14398437u, 16500000u, 18671875u, 20832031u,
};
constexpr unsigned kNBw = sizeof(kGpuDdrKbps) / sizeof(kGpuDdrKbps[0]);
constexpr uint8_t kGpuOppBw[kNGpu - 1] = {1, 1, 1, 2, 2, 2, 3, 3, 3, 3, 5, 5, 7, 7, 9, 9, 11, 11};

constexpr uint32_t kA8xxBicubic[20] = {
    0x00000000, 0x3fe05ff4, 0x3fa0ebee, 0x3f5193ed, 0x3f0243f0, 0x00000000, 0x3fd093e8, 0x3f4133dc,
    0x3ea1dfdb, 0x3e0283e0, 0x0000ac2b, 0x0000f01d, 0x00114412, 0x0021980a, 0x0051ec05, 0x0000380e,
    0x3ff09001, 0x3fc10bfa, 0x3f9193f7, 0x3f7227f7,
};

/* ---- Power / Clocks / SCM ---------------------------------------------------------- */
bool branchOn(uint32_t cbcr, const char *name)
{
    bool ok = false;
    uint32_t v = mmioRd(gCcVa, cbcr);
    if (!(v & A840_CBCR_CLK_OFF)) {
        return true;
    }
    mmioWr(gCcVa, cbcr, v | A840_CBCR_CLK_ENABLE);
    v = mmioPoll(gCcVa, cbcr, A840_CBCR_CLK_OFF, 0u, 500u, &ok);
    if (!ok) {
        printf("BALDUR TurnipGpu: %s stayed off (%08x)\n", name, v);
    }
    return ok;
}

bool setRcg(uint32_t cmdOff, uint32_t cfgVal, const char *name)
{
    bool ok = false;
    mmioWr(gCcVa, cmdOff + 4u, cfgVal);
    mmioWr(gCcVa, cmdOff, mmioRd(gCcVa, cmdOff) | 1u);
    const uint32_t cmd = mmioPoll(gCcVa, cmdOff, 1u, 0u, 1000u, &ok);
    if (!ok) {
        printf("BALDUR TurnipGpu: %s RCG update failed (off=%#x cmd=%08x cfg=%08x)\n",
               name, cmdOff, cmd, mmioRd(gCcVa, cmdOff + 4u));
    }
    return ok;
}

bool initPowerAndClocks(void)
{
    gDbVa = ml_io_map(A840_CMDDB_PA, A840_CMDDB_SIZE);
    gGcc71Va = ml_io_map(A840_GCC_PA + A840_GCC_GPU_CFG_AHB - 0x4u, 0x1000u);
    gGcc52Va = ml_io_map(A840_GCC_PA + A840_GCC_GPLL0_VOTE, 0x1000u);
    if (!gDbVa || !gGcc71Va || !gGcc52Va) {
        printf("BALDUR TurnipGpu: failed to map cmd-db/GCC\n");
        return false;
    }
    if (!(mmioRd(gGcc71Va, 4u) & A840_CBCR_CLK_ENABLE)) {
        printf("BALDUR TurnipGpu: gcc_gpu_cfg_ahb not enabled\n");
        return false;
    }
    gCcVa = ml_io_map(A840_GPUCC_PA, A840_GPUCC_SIZE);
    gCxMiscVa = ml_io_map(A840_CX_MISC_PA, A840_CX_MISC_SIZE);
    gSmmuVa = ml_io_map(A840_SMMU_PA, A840_SMMU_SIZE);
    gGmuVa = ml_io_map(A840_GMU_PA, A840_GMU_SIZE);
    gGpuVa = ml_io_map(A840_GPU_PA, A840_GPU_SIZE);
    if (!gCcVa || !gCxMiscVa || !gSmmuVa || !gGmuVa || !gGpuVa) {
        printf("BALDUR TurnipGpu: failed to map GPUCC/CX_MISC/SMMU/GMU/GPU MMIO\n");
        return false;
    }

    uint32_t gdscr = mmioRd(gCcVa, A840_GPUCC_CX_GDSCR);
    if (!(gdscr & A840_GDSCR_PWR_ON)) {
        bool ok = false;
        mmioWr(gCcVa, A840_GPUCC_CX_GDSCR, gdscr & ~1u);
        const uint32_t hw = mmioPoll(gCcVa, A840_GPUCC_CX_GDS_HW, A840_GDSCR_PWR_ON, A840_GDSCR_PWR_ON, 1000u, &ok);
        if (!ok) {
            printf("BALDUR TurnipGpu: CX GDSC failed to power on (gdscr=%08x hw=%08x)\n",
                   mmioRd(gCcVa, A840_GPUCC_CX_GDSCR), hw);
            return false;
        }
    }
    /* All CX/HUB/GMU/AHB/SMMU branches are required on SM8850P; fail bring-up on any error. */
    if (!branchOn(A840_GPUCC_CXO, "gpu_cc_cxo") ||
        !branchOn(A840_GPUCC_HUB_CX_INT, "gpu_cc_hub_cx_int") ||
        !branchOn(A840_GPUCC_CX_GMU, "gpu_cc_cx_gmu") ||
        !branchOn(A840_GPUCC_AHB, "gpu_cc_ahb") ||
        !branchOn(A840_GPUCC_SMMU_VOTE, "smmu_vote")) {
        return false;
    }

    const uint32_t gpll0 = mmioRd(gGcc52Va, 0u);
    mmioWr(gGcc52Va, 0u, gpll0 | (1u << 15) | (1u << 16));
    IODelay(50);
    if (!setRcg(A840_GPUCC_GMU_RCG, 0x505u, "gpu_cc_gmu") ||
        !setRcg(A840_GPUCC_HUB_RCG, 0x603u, "gpu_cc_hub")) {
        return false;
    }

    ScmRes res{};
    scmSmc(scmFn(kScmSvcGpu, kScmGpuInitRegs), scmArgs(1), kGpuAlwaysEnReq | kGpuTsenseEnReq, 0, 0, 0, &res);
    if (res.a0 != 0) {
        printf("BALDUR TurnipGpu: SCM GPU_INIT_REGS failed a0=%#llx a1=%#llx\n",
               static_cast<unsigned long long>(res.a0), static_cast<unsigned long long>(res.a1));
        return false;
    }
    return true;
}

bool readAndValidateCxMiscPostOob(void)
{
    uint32_t sliceRaw = 0;
    if (!cxMiscRd(A840_CX_MISC_SLICE_OFF, &sliceRaw)) {
        printf("BALDUR TurnipGpu: CX_MISC slice register read out of bounds\n");
        return false;
    }
    const uint32_t slices = sliceRaw & 7u;
    const uint32_t sliceCount = static_cast<uint32_t>(__builtin_popcount(slices));
    if (slices == 0u || sliceCount != 3u) {
        printf("BALDUR TurnipGpu: unsupported SM8850P slice mask %#x (count=%u, require 3 slices)\n",
               slices, sliceCount);
        return false;
    }
    gSliceMask = slices;
    gFirstSlice = static_cast<uint32_t>(__builtin_ctz(slices));
    gChipId = A840_CHIP_ID_BASE | (sliceCount << 4);
    if (gChipId != A840_CHIP_ID_3SLICE) {
        printf("BALDUR TurnipGpu: unexpected chip_id %#x (want %#x)\n", gChipId, A840_CHIP_ID_3SLICE);
        return false;
    }
    gCores = sliceCount * 2u;

    uint32_t fuseVal = 0;
    if (cxMiscRd(A840_CX_MISC_SW_FUSE_OFF, &fuseVal)) {
        gSwFuse = fuseVal;
        gSwFuseValid = true;
    } else {
        gSwFuse = 0u;
        gSwFuseValid = false;
    }
    printf("BALDUR TurnipGpu: SM8850P A840v2 post-OOB slices=%#x (%u) chip_id=%#x cores=%u sw_fuse=%#x(valid=%u)\n",
           slices, sliceCount, gChipId, gCores, gSwFuse, gSwFuseValid ? 1u : 0u);
    return true;
}

/* ---- SMMU (GMU bank CB1 + GPU bank CB0 backed by GpuSpace) ------------------------- */
bool initSmmuBase(void)
{
    gSmmuMmio.mapping = reinterpret_cast<volatile unsigned char *>(gSmmuVa);
    gSmmuMmio.bytes = A840_SMMU_SIZE;
    if (ArmSmmu4KBindMmio(&gSmmuMmio, &gSmmuIo) != ArmSmmu4KSuccess) {
        return false;
    }
    gSmmuId0 = mmioRd(gSmmuVa, A840_SMMU_ID0);
    gSmmuId1 = mmioRd(gSmmuVa, A840_SMMU_ID1);
    gSmmuId2 = mmioRd(gSmmuVa, A840_SMMU_ID2);
    static const uint8_t kOasBits[16] = {32, 36, 40, 42, 44, 48};
    const unsigned oasIdx = (gSmmuId2 >> 4) & 15u;
    unsigned oas = (oasIdx < 6u) ? kOasBits[oasIdx] : 36u;
    if (oas > 40u) {
        oas = 40u;
    }
    gOutputBits = oas;
    const uint64_t page = (gSmmuId1 & (1u << 31)) ? 0x10000ull : 0x1000ull;
    const uint64_t numpage = 1ull << (((gSmmuId1 >> 28) & 7u) + 1u);
    gGpuCbOff = static_cast<uint32_t>(numpage * page + uint64_t(A840_SMMU_GPU_BANK) * page);
    printf("BALDUR TurnipGpu: SMMU id0=%08x id1=%08x id2=%08x oas=%u gpu_cb=%#x\n",
           gSmmuId0, gSmmuId1, gSmmuId2, gOutputBits, gGpuCbOff);
    return gGpuCbOff + 0x1000u <= A840_SMMU_SIZE;
}

bool initGmuSmmu(void)
{
    ArmSmmu4KRange ranges[kGmuBufCount]{};
    size_t leaves = 0;
    for (unsigned i = 0; i < kGmuBufCount; ++i) {
        const IOReturn st = gGmuBufs[i].mem.allocate(gGmuBufs[i].bytes, gOutputBits, true);
        if (st != kIOReturnSuccess) {
            printf("BALDUR TurnipGpu: GMU buffer %s alloc failed (%#x)\n", gGmuBufs[i].name, unsigned(st));
            return false;
        }
        const uint64_t pa = gGmuBufs[i].mem.spans()[0].physical;
        ranges[i] = {gGmuBufs[i].iova, pa, gGmuBufs[i].bytes, gGmuBufs[i].perm, 0u, 2u};
        leaves += gGmuBufs[i].bytes / GpuPageSize;
    }
    constexpr size_t kGmuTablePages = 64u;
    if (gGmuTablesMem.allocate(kGmuTablePages * GpuPageSize, gOutputBits, true) != kIOReturnSuccess) {
        return false;
    }
    const uint64_t tpa = gGmuTablesMem.spans()[0].physical;
    auto *tva = static_cast<uint64_t *>(gGmuTablesMem.mapping());
    gGmuTcfg = {32u, gOutputBits, tpa, leaves};
    if (ArmSmmu4KBuild(&gGmuTcfg, ranges, kGmuBufCount, tva, kGmuTablePages, &gGmuTRes) != ArmSmmu4KSuccess) {
        printf("BALDUR TurnipGpu: ArmSmmu4KBuild(GMU) failed\n");
        return false;
    }
    (void)GpuCacheMaintain(tva, gGmuTRes.table_pages * GpuPageSize, GpuCacheClean);

    const uint64_t page = (gSmmuId1 & (1u << 31)) ? 0x10000ull : 0x1000ull;
    const uint64_t numpage = 1ull << (((gSmmuId1 >> 28) & 7u) + 1u);
    const uint32_t gmuCb = static_cast<uint32_t>(numpage * page + uint64_t(A840_SMMU_GMU_BANK) * page);
    if (mmioRd(gSmmuVa, gmuCb + A840_SMMU_CB_SCTLR) & 1u) {
        printf("BALDUR TurnipGpu: GMU SMMU bank %u already enabled\n", A840_SMMU_GMU_BANK);
        return false;
    }
    mmioWr(gSmmuVa, gmuCb + A840_SMMU_CB_ACTLR, A840_SMMU_ACTLR_DEFAULT);
    gGmuCtx = {&gGmuTcfg, nullptr, &gGmuTRes, nullptr, gSmmuId0, gSmmuId2, A840_SMMU_GMU_ASID, 0u, 0u, 1u};
    ArmSmmu4KProgramResult prog{};
    if (ArmSmmu4KProgramDisabledContext(&gSmmuIo, A840_SMMU_GMU_BANK, &gGmuCtx, 1000u, &prog) != ArmSmmu4KSuccess) {
        printf("BALDUR TurnipGpu: GMU SMMU program failed phase=%u\n", prog.phase);
        return false;
    }
    if (mmioRd(gSmmuVa, A840_SMMU_SMR(A840_SMMU_GMU_SLOT)) & (1u << 31)) {
        printf("BALDUR TurnipGpu: GMU SMMU slot %u already in use\n", A840_SMMU_GMU_SLOT);
        return false;
    }
    mmioWr(gSmmuVa, A840_SMMU_S2CR(A840_SMMU_GMU_SLOT), 2u << 16);
    ArmSmmu4KStream route = {A840_SMMU_GMU_SLOT, A840_SMMU_GMU_SID};
    ArmSmmu4KStreamResult sres{};
    if (ArmSmmu4KAttachStreams(&gSmmuIo, &gGmuStreams, &route, 1u, A840_SMMU_GMU_BANK, &gGmuCtx, &sres) != ArmSmmu4KSuccess) {
        printf("BALDUR TurnipGpu: GMU SMMU stream attach failed phase=%u\n", sres.phase);
        return false;
    }
    return true;
}

/* ---- GpuWalker (SMMU CB0 TLB maintenance, fault, PRR discard) ---------------------- */
IOReturn smmuTlbSyncLocked(void)
{
    if (gSmmuIo.write32(gSmmuIo.cookie, gGpuCbOff + A840_SMMU_CB_TLBSYNC, UINT32_MAX) != 0) {
        return kIOReturnIOError;
    }
    const uint64_t deadline = GpuDeadlineAfterNs(10000000ull); /* 10 ms */
    for (unsigned poll = 0;; ++poll) {
        uint32_t st = 0;
        if (gSmmuIo.read32(gSmmuIo.cookie, gGpuCbOff + A840_SMMU_CB_TLBSTATUS, &st) != 0) {
            return kIOReturnIOError;
        }
        if (!(st & 1u)) {
            return kIOReturnSuccess;
        }
        if (GpuNow() >= deadline) {
            return kIOReturnTimeout;
        }
        if (poll >= 16u) {
            IODelay(10);
        }
    }
}

IOReturn walkerFlush(void *, uint64_t iova, uint64_t bytes)
{
    if (__atomic_load_n(&gLost, __ATOMIC_ACQUIRE)) {
        return kIOReturnIOError;
    }
    if (__atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE)) {
        return kIOReturnNotReady;
    }
    IOLockLock(gTlbLock);
    IOReturn status = kIOReturnSuccess;
    const uint64_t pages = bytes / GpuPageSize;
    if (pages > A840_SMMU_TLBI_PAGE_LIMIT) {
        if (gSmmuIo.write32(gSmmuIo.cookie, gGpuCbOff + A840_SMMU_CB_TLBIASID, A840_SMMU_GPU_ASID) != 0) {
            status = kIOReturnIOError;
        }
    } else {
        const uint64_t asid = uint64_t(A840_SMMU_GPU_ASID) << 48;
        for (uint64_t p = 0; p < pages; ++p) {
            if (gSmmuIo.write64(gSmmuIo.cookie, gGpuCbOff + A840_SMMU_CB_TLBIVAL, asid | ((iova >> 12) + p)) != 0) {
                status = kIOReturnIOError;
                break;
            }
        }
    }
    if (status == kIOReturnSuccess) {
        status = smmuTlbSyncLocked();
    }
    IOLockUnlock(gTlbLock);
    return status;
}

bool walkerStill(void *)
{
    IOLockLock(gRecoverLock);
    while (__atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE) && !__atomic_load_n(&gLost, __ATOMIC_ACQUIRE)) {
        IOLockSleep(gRecoverLock, &gRecoverWaitChan, THREAD_UNINT);
    }
    const bool stopped = (__atomic_load_n(&gLost, __ATOMIC_ACQUIRE) != 0u) &&
                         (__atomic_load_n(&gDmaStopped, __ATOMIC_ACQUIRE) != 0u);
    IOLockUnlock(gRecoverLock);
    /* Return true ONLY when the GPU is permanently stopped/isolated; after a successful recovery
     * return false so GpuSpace::cut() retries walkerFlush() on the live TLB. */
    return stopped;
}

IOReturn walkerSettle(void *)
{
    IOLockLock(gTlbLock);
    IOReturn status = (gSmmuIo.write32(gSmmuIo.cookie, gGpuCbOff + A840_SMMU_CB_TLBIASID, A840_SMMU_GPU_ASID) == 0)
        ? smmuTlbSyncLocked()
        : kIOReturnIOError;
    IOLockUnlock(gTlbLock);
    return status;
}

bool faultSlotVerified(uint32_t slot)
{
    const uint32_t exids = (gSmmuId0 >> 8) & 1u;
    const uint32_t faultVal = (2u << 16) | (exids ? (1u << 10) : 0u);
    mmioWr(gSmmuVa, A840_SMMU_S2CR(slot), faultVal);
#ifdef __aarch64__
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    const uint32_t rb = mmioRd(gSmmuVa, A840_SMMU_S2CR(slot));
    return (rb & (3u << 16)) == (2u << 16);
}

bool walkerFaultAndVerify(void)
{
    bool ok = faultSlotVerified(A840_SMMU_GPU_SLOT);
    if (gLpacRouted) {
        ok &= faultSlotVerified(A840_SMMU_LPAC_SLOT);
    }
    if (!ok) {
        printf("BALDUR TurnipGpu: SMMU stream fault isolation readback FAILED\n");
    }
    return ok;
}

void walkerFault(void *)
{
    (void)walkerFaultAndVerify();
}

bool walkerFaultVerified(void *)
{
    return walkerFaultAndVerify();
}

IOReturn programPrrDiscard(uint64_t physical)
{
    if (!physical || (physical & (GpuPageSize - 1u)) != 0 ||
        (gOutputBits < 64u && physical >= (1ull << gOutputBits))) {
        return kIOReturnBadArgument;
    }
    const uint32_t lo = static_cast<uint32_t>(physical);
    const uint32_t hi = static_cast<uint32_t>(physical >> 32);
    mmioWr(gSmmuVa, A840_SMMU_PRR_CFG_LADDR, lo);
    mmioWr(gSmmuVa, A840_SMMU_PRR_CFG_UADDR, hi);
#ifdef __aarch64__
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    const uint32_t rbLo = mmioRd(gSmmuVa, A840_SMMU_PRR_CFG_LADDR);
    const uint32_t rbHi = mmioRd(gSmmuVa, A840_SMMU_PRR_CFG_UADDR);
    const uint64_t rbPhys = uint64_t(rbLo) | (uint64_t(rbHi) << 32);
    if (rbPhys != physical) {
        printf("BALDUR TurnipGpu: PRR discard addr readback mismatch (got=%#llx want=%#llx)\n",
               static_cast<unsigned long long>(rbPhys), static_cast<unsigned long long>(physical));
        const uint32_t curActlr = mmioRd(gSmmuVa, gGpuCbOff + A840_SMMU_CB_ACTLR);
        mmioWr(gSmmuVa, gGpuCbOff + A840_SMMU_CB_ACTLR, curActlr & ~A840_SMMU_ACTLR_PRR);
        gPrrPhysical = 0u;
        return kIOReturnIOError;
    }
    uint32_t actlr = mmioRd(gSmmuVa, gGpuCbOff + A840_SMMU_CB_ACTLR);
    mmioWr(gSmmuVa, gGpuCbOff + A840_SMMU_CB_ACTLR, actlr | A840_SMMU_ACTLR_PRR);
#ifdef __aarch64__
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    actlr = mmioRd(gSmmuVa, gGpuCbOff + A840_SMMU_CB_ACTLR);
    if (!(actlr & A840_SMMU_ACTLR_PRR)) {
        printf("BALDUR TurnipGpu: PRR ACTLR bit did not stick (%08x)\n", actlr);
        gPrrPhysical = 0u;
        return kIOReturnIOError;
    }
    gPrrPhysical = physical;
    return kIOReturnSuccess;
}

IOReturn walkerDiscard(void *, uint64_t physical)
{
    return programPrrDiscard(physical);
}

bool verifyGpuSmmuContext(void)
{
    const uint64_t ttbr0 = mmioRd64(gSmmuVa, gGpuCbOff + A840_SMMU_CB_TTBR0);
    if (ttbr0 != gGpuTtbr0) {
        printf("BALDUR TurnipGpu: CB0 TTBR0 mismatch (got=%#llx want=%#llx)\n",
               static_cast<unsigned long long>(ttbr0), static_cast<unsigned long long>(gGpuTtbr0));
        return false;
    }
    ArmSmmu4KStreamResult obs{};
    const ArmSmmu4KStatus st = ArmSmmu4KObserveStreams(&gSmmuIo, &gGpuStreams, &gGpuCtx, &obs);
    if (st != ArmSmmu4KSuccess) {
        printf("BALDUR TurnipGpu: SMMU stream/CB0 observe failed st=%d\n", int(st));
        return false;
    }
    return true;
}

bool initGpuSpaceAndSmmu(void)
{
    constexpr uint64_t kSpaceBytes = uint64_t(1) << A840_GPU_INPUT_BITS; /* 512 GiB */
    constexpr uint64_t kPoolStart = uint64_t(4) << 30;                   /* [4 GiB, 512 GiB) for clients */
    const GpuSpaceConfig cfg = {A840_GPU_INPUT_BITS, gOutputBits, kSpaceBytes, kPoolStart, kSpaceBytes};
    /* TB323FU CB0 runs outer-NC page table walk (coherent_walk=0); clean modified PTE pages to PoC in tablePublish. */
    gSpace.setCoherentWalk(false);
    const IOReturn pst = gSpace.prepare(cfg, &gGpuRootPa);
    if (pst != kIOReturnSuccess || !gGpuRootPa) {
        printf("BALDUR TurnipGpu: GpuSpace::prepare failed (%#x)\n", unsigned(pst));
        return false;
    }
    if (mmioRd(gSmmuVa, gGpuCbOff + A840_SMMU_CB_SCTLR) & 1u) {
        printf("BALDUR TurnipGpu: GPU SMMU bank %u already enabled\n", A840_SMMU_GPU_BANK);
        return false;
    }
    /* Keep PRR bit clear initially until a real discard page address is programmed & verified. */
    mmioWr(gSmmuVa, gGpuCbOff + A840_SMMU_CB_ACTLR, A840_SMMU_ACTLR_DEFAULT & ~A840_SMMU_ACTLR_PRR);

    gGpuLowerCfg = {A840_GPU_INPUT_BITS, gOutputBits, gGpuRootPa, 1u};
    gGpuLowerRes = {gGpuRootPa, 0x000000000000ff44ull, 1u, 0u, 1u, 0u};
    gGpuCtx = {
        &gGpuLowerCfg, nullptr, &gGpuLowerRes, nullptr, gSmmuId0, gSmmuId2, A840_SMMU_GPU_ASID, 0u, 0u, 1u,
    };
    ArmSmmu4KProgramResult prog{};
    const ArmSmmu4KStatus prc = ArmSmmu4KProgramDisabledContext(&gSmmuIo, A840_SMMU_GPU_BANK, &gGpuCtx, 1000u, &prog);
    if (prc != ArmSmmu4KSuccess) {
        printf("BALDUR TurnipGpu: GPU SMMU context program failed st=%d phase=%u\n", int(prc), prog.phase);
        return false;
    }
    const uint64_t expectedTtbr0 = (uint64_t(A840_SMMU_GPU_ASID) << 48) | gGpuRootPa;
    if (prog.readback.ttbr0 != expectedTtbr0) {
        printf("BALDUR TurnipGpu: GPU SMMU TTBR0 readback mismatch\n");
        return false;
    }
    gGpuTtbr0 = prog.readback.ttbr0;

    const bool exids = ((gSmmuId0 >> 8) & 1u) != 0u;
    const auto slotLive = [exids](uint32_t smr, uint32_t s2cr) -> bool {
        return exids ? ((s2cr & (1u << 10)) != 0u) : ((smr & (1u << 31)) != 0u);
    };

    const uint32_t gpuSmr = mmioRd(gSmmuVa, A840_SMMU_SMR(A840_SMMU_GPU_SLOT));
    const uint32_t gpuS2cr = mmioRd(gSmmuVa, A840_SMMU_S2CR(A840_SMMU_GPU_SLOT));
    if (slotLive(gpuSmr, gpuS2cr)) {
        printf("BALDUR TurnipGpu: GPU SMMU slot %u already in use (smr=%08x s2cr=%08x)\n",
               A840_SMMU_GPU_SLOT, gpuSmr, gpuS2cr);
        return false;
    }
    mmioWr(gSmmuVa, A840_SMMU_S2CR(A840_SMMU_GPU_SLOT), 2u << 16);

    ArmSmmu4KStream routes[2] = {
        {A840_SMMU_GPU_SLOT, A840_SMMU_GPU_SID},
        {A840_SMMU_LPAC_SLOT, A840_SMMU_LPAC_SID},
    };
    unsigned routeCount = 2u;
    gLpacPreExisting = false;

    const uint32_t lpacSmr = mmioRd(gSmmuVa, A840_SMMU_SMR(A840_SMMU_LPAC_SLOT));
    const uint32_t lpacS2cr = mmioRd(gSmmuVa, A840_SMMU_S2CR(A840_SMMU_LPAC_SLOT));
    if (slotLive(lpacSmr, lpacS2cr)) {
        /* Occupied LPAC slot: validate exact SID, zero mask, and target bank ownership; fail otherwise. */
        const uint32_t wantSmr = (exids ? 0u : (1u << 31)) | A840_SMMU_LPAC_SID;
        const uint32_t wantS2crType = (lpacS2cr >> 16) & 3u;
        const uint32_t wantS2crBank = lpacS2cr & 0xffu;
        if (lpacSmr != wantSmr || wantS2crType != 0u || wantS2crBank != A840_SMMU_GPU_BANK) {
            printf("BALDUR TurnipGpu: LPAC SMMU slot %u occupied by foreign route (smr=%08x s2cr=%08x); failing\n",
                   A840_SMMU_LPAC_SLOT, lpacSmr, lpacS2cr);
            return false;
        }
        gLpacPreExisting = true;
        routeCount = 1u;
    } else {
        mmioWr(gSmmuVa, A840_SMMU_S2CR(A840_SMMU_LPAC_SLOT), 2u << 16);
    }

    gGpuStreams = {};
    ArmSmmu4KStreamResult sres{};
    if (ArmSmmu4KAttachStreams(&gSmmuIo, &gGpuStreams, routes, routeCount, A840_SMMU_GPU_BANK, &gGpuCtx, &sres) != ArmSmmu4KSuccess) {
        printf("BALDUR TurnipGpu: GPU SMMU stream attach failed phase=%u\n", sres.phase);
        return false;
    }
    gLpacRouted = true;

    const GpuWalker walker = {
        nullptr, gGpuRootPa, walkerFlush, walkerStill, walkerSettle, walkerFault, walkerDiscard, walkerFaultVerified,
    };
    const IOReturn ast = gSpace.attach(walker);
    if (ast != kIOReturnSuccess) {
        printf("BALDUR TurnipGpu: GpuSpace::attach failed (%#x)\n", unsigned(ast));
        return false;
    }
    if (debugLogsEnabled()) {
        printf("BALDUR TurnipGpu: GPU SMMU CB0 active (root=%#llx, oas=%u, lpac=%u, pre=%u)\n",
               static_cast<unsigned long long>(gGpuRootPa), gOutputBits,
               gLpacRouted ? 1u : 0u, gLpacPreExisting ? 1u : 0u);
    } else {
        printf("BALDUR TurnipGpu: GPU SMMU CB0 active (oas=%u, lpac=%u, pre=%u)\n",
               gOutputBits, gLpacRouted ? 1u : 0u, gLpacPreExisting ? 1u : 0u);
    }
    return true;
}

/* ---- GMU / HFI --------------------------------------------------------------------- */
constexpr uint32_t kGmuDtcmBase = 0x10004000u;
constexpr uint32_t kHfiQueueDwords = 1024u;
constexpr uint32_t kHfiF2hError = 100u;
constexpr uint32_t kHfiH2fBwTable = 3u;
constexpr uint32_t kHfiH2fStart = 10u;
constexpr uint32_t kHfiH2fCoreFwStart = 14u;
constexpr uint32_t kHfiH2fTable = 15u;
constexpr uint32_t kHfiH2fGxBwPerfVote = 30u;
constexpr uint32_t kHfiTableGpuPerf = 1u;

GmuBuf *gmuBufFor(uint32_t addr, uint32_t size)
{
    for (unsigned i = 0; i < kGmuBufCount; ++i) {
        if (addr >= gGmuBufs[i].iova && size <= gGmuBufs[i].bytes &&
            addr - gGmuBufs[i].iova <= gGmuBufs[i].bytes - size) {
            return &gGmuBufs[i];
        }
    }
    return nullptr;
}

bool gmuLoadFirmware(const uint8_t *fw, uint64_t len)
{
    unsigned bad = 0;
    for (uint64_t off = 0; off + 16u <= len;) {
        uint32_t h[4];
        memcpy(h, fw + off, 16u);
        const uint32_t addr = h[0], size = h[1];
        const uint8_t *data = fw + off + 16u;
        if (size > len - off - 16u) {
            return false;
        }
        off += 16u + uint64_t(size);
        if (!size) {
            continue;
        }
        const bool isItcm = (addr < 0x4000u);
        const bool isDtcm = (addr >= kGmuDtcmBase && addr - kGmuDtcmBase < 0x4000u);
        if (isItcm || isDtcm) {
            const uint32_t tcmOff = isItcm ? addr : (addr - kGmuDtcmBase);
            if (tcmOff > 0x4000u || size > 0x4000u - tcmOff) {
                printf("BALDUR TurnipGpu: GMU %s section OOB (off=%#x size=%#x)\n",
                       isItcm ? "ITCM" : "DTCM", tcmOff, size);
                return false;
            }
            if (size < 4u) {
                continue;
            }
            if ((size & 3u) || (addr & 3u)) {
                return false;
            }
            const uint32_t reg = isItcm
                ? (A8XX_GMU_CM3_ITCM_START + (tcmOff >> 2))
                : (A8XX_GMU_CM3_DTCM_START + (tcmOff >> 2));
            for (uint32_t k = 0; k < size / 4u; ++k) {
                uint32_t w = 0;
                memcpy(&w, data + 4u * k, 4u);
                gmuWr(reg + k, w);
            }
            for (uint32_t k = 0; k < size / 4u; ++k) {
                uint32_t w = 0;
                memcpy(&w, data + 4u * k, 4u);
                bad += (gmuRd(reg + k) != w) ? 1u : 0u;
            }
            continue;
        }
        GmuBuf *b = gmuBufFor(addr, size);
        if (!b) {
            return false;
        }
        auto *dst = static_cast<uint8_t *>(b->mem.mapping()) + (addr - b->iova);
        memcpy(dst, data, size);
        const uint64_t pa = b->mem.spans()[0].physical + (addr - b->iova);
        clean_dcache64(static_cast<addr64_t>(pa), size, TRUE);
    }
    return bad == 0u;
}

void gmuInitHfiTable(void)
{
    auto *t = static_cast<uint32_t *>(gGmuBufs[3].mem.mapping());
    bzero(t, gGmuBufs[3].bytes);
    t[0] = 0u;
    t[1] = 24u + 3u * 48u;
    t[2] = 24u >> 2;
    t[3] = 48u >> 2;
    t[4] = 3u;
    t[5] = 3u;
    for (uint32_t q = 0; q < 3u; ++q) {
        uint32_t *qh = t + 6u + 12u * q;
        qh[0] = 1u;
        qh[1] = static_cast<uint32_t>(gGmuBufs[3].iova) + 0x1000u * (q + 1u);
        qh[2] = (10u << 8) | q;
        qh[3] = 0x1000u >> 2;
        qh[6] = 1u;
        qh[7] = 1u;
        qh[8] = 1u;
    }
    clean_dcache64(static_cast<addr64_t>(gGmuBufs[3].mem.spans()[0].physical),
                   static_cast<unsigned>(gGmuBufs[3].bytes), TRUE);
    gHfiSeq = 0u;
}

uint32_t *hfiQueue(unsigned q) { return static_cast<uint32_t *>(gGmuBufs[3].mem.mapping()) + 6u + 12u * q; }

void hfiClean(const void *va, size_t len)
{
    const auto base = reinterpret_cast<uintptr_t>(gGmuBufs[3].mem.mapping());
    const uint64_t pa = gGmuBufs[3].mem.spans()[0].physical + (reinterpret_cast<uintptr_t>(va) - base);
    clean_dcache64(static_cast<addr64_t>(pa), static_cast<unsigned>(len), TRUE);
}

void hfiInval(const void *va, size_t len)
{
    const auto base = reinterpret_cast<uintptr_t>(gGmuBufs[3].mem.mapping());
    const uint64_t pa = gGmuBufs[3].mem.spans()[0].physical + (reinterpret_cast<uintptr_t>(va) - base);
    flush_dcache64(static_cast<addr64_t>(pa), static_cast<unsigned>(len), TRUE);
}

bool hfiSendLocked(uint32_t id, uint32_t *msg, uint32_t dwords)
{
    if (!msg || dwords == 0u || dwords > kHfiQueueDwords - 4u) {
        return false;
    }
    uint32_t *cq = hfiQueue(0), *rq = hfiQueue(1);
    auto *hfiBase = static_cast<uint8_t *>(gGmuBufs[3].mem.mapping());
    auto *cdata = reinterpret_cast<uint32_t *>(hfiBase + 0x1000u);
    auto *rdata = reinterpret_cast<uint32_t *>(hfiBase + 0x2000u);
    const uint32_t seq = (++gHfiSeq) % 0xfffu;
    msg[0] = (seq << 20) | (dwords << 8) | id;

    hfiInval(cq, 48u);
    uint32_t w = cq[11], r = cq[10];
    if (w >= kHfiQueueDwords || r >= kHfiQueueDwords) {
        printf("BALDUR TurnipGpu: HFI CMD queue indices out of range (r=%u w=%u)\n", r, w);
        return false;
    }
    const uint32_t padded = (dwords + 3u) & ~3u;
    const uint32_t space = (r - w - 1u) & (kHfiQueueDwords - 1u);
    if (space < padded) {
        return false;
    }
    for (uint32_t i = 0; i < dwords; ++i) {
        cdata[w] = msg[i];
        w = (w + 1u) % kHfiQueueDwords;
    }
    for (uint32_t i = dwords; i < padded; ++i) {
        cdata[w] = 0xfafafafau;
        w = (w + 1u) % kHfiQueueDwords;
    }
    hfiClean(cdata, 0x1000u);
#ifdef __aarch64__
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    cq[11] = w;
    hfiClean(cq, 48u);
#ifdef __aarch64__
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    gmuWr(A8XX_GMU_HOST2GMU_INTR_SET, 1u);

    const uint64_t deadline = GpuDeadlineAfterNs(2000000000ull); /* 2 s absolute deadline */
    unsigned totalMsgs = 0u;
    for (unsigned tries = 0; tries < 8u && GpuNow() < deadline; ++tries) {
        bool ok = false;
        (void)mmioPoll(gGmuVa, A840_GMU_REG(A8XX_GMU_GMU2HOST_INTR_INFO), 1u, 1u, 250000u, &ok);
        if (!ok) {
            return false;
        }
        gmuWr(A8XX_GMU_GMU2HOST_INTR_CLR, 1u);
        for (unsigned burst = 0; burst < 32u && totalMsgs < 64u && GpuNow() < deadline; ++burst, ++totalMsgs) {
            hfiInval(rq, 48u);
            hfiInval(rdata, 0x1000u);
            uint32_t ri = rq[10];
            const uint32_t rw = rq[11];
            if (ri >= kHfiQueueDwords || rw >= kHfiQueueDwords) {
                printf("BALDUR TurnipGpu: HFI MSG queue indices out of range (r=%u w=%u)\n", ri, rw);
                return false;
            }
            if (ri == rw) {
                rq[8] = 1u;
                hfiClean(rq, 48u);
                break;
            }
            const uint32_t avail = (rw - ri) & (kHfiQueueDwords - 1u);
            const uint32_t hdr = rdata[ri];
            const uint32_t msgId = hdr & 0xffu;
            const uint32_t size = (hdr >> 8) & 0xffu;
            const uint32_t minSize = (msgId == kHfiF2hError) ? 1u : 3u;
            if (size < minSize || size > 19u) {
                printf("BALDUR TurnipGpu: HFI malformed response hdr=%08x size=%u\n", hdr, size);
                return false;
            }
            const uint32_t paddedResp = (size + 3u) & ~3u;
            if (paddedResp == 0u || paddedResp > avail) {
                printf("BALDUR TurnipGpu: HFI response exceeds available ring words (need=%u avail=%u)\n",
                       paddedResp, avail);
                return false;
            }
            uint32_t resp[19] = {};
            for (uint32_t i = 0; i < size; ++i) {
                resp[i] = rdata[(ri + i) % kHfiQueueDwords];
            }
            ri = (ri + paddedResp) % kHfiQueueDwords;
#ifdef __aarch64__
            __asm__ volatile("dsb sy" ::: "memory");
#endif
            rq[10] = ri;
            hfiClean(rq, 48u);
            if (msgId == kHfiF2hError) {
                continue;
            }
            if (((resp[1] >> 20) & 0xfffu) != seq) {
                continue;
            }
            return resp[2] == 0u;
        }
    }
    return false;
}

bool hfiSend(uint32_t id, uint32_t *msg, uint32_t dwords)
{
    IOLockLock(gHfiLock);
    if (__atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE) || __atomic_load_n(&gLost, __ATOMIC_ACQUIRE)) {
        IOLockUnlock(gHfiLock);
        return false;
    }
    const bool ok = hfiSendLocked(id, msg, dwords);
    IOLockUnlock(gHfiLock);
    return ok;
}

bool gmuOobSet(void)
{
    bool ok = false;
    gmuWr(A8XX_GMU_HOST2GMU_INTR_SET, 1u << 30);
    (void)mmioPoll(gGmuVa, A840_GMU_REG(A8XX_GMU_GMU2HOST_INTR_INFO), 1u << 31, 1u << 31, 100000u, &ok);
    gmuWr(A8XX_GMU_GMU2HOST_INTR_CLR, 1u << 31);
    return ok;
}

void gmuOobClear(void)
{
    gmuWr(A8XX_GMU_HOST2GMU_INTR_SET, 1u << 31);
}

bool gmuSendTablesAndStartGxLocked(uint32_t perf, uint32_t bwi)
{
    uint16_t gfx[32] = {}, gmxc[32] = {}, mx[32] = {}, cx[32] = {};
    const unsigned ngfx = cmddbLevels("gfx.lvl", gfx, 32u);
    const unsigned ngmxc = cmddbLevels("gmxc.lvl", gmxc, 32u);
    const unsigned nmx = cmddbLevels("mx.lvl", mx, 32u);
    const unsigned ncx = cmddbLevels("cx.lvl", cx, 32u);
    const uint16_t *sec = ngmxc ? gmxc : mx;
    const unsigned nsec = ngmxc ? ngmxc : nmx;
    if (!ngfx || !nmx || !ncx || !nsec) {
        return false;
    }

    uint32_t perfMsg[7 + 3 * kNGpu + 2 * kNGmu] = {};
    perfMsg[2] = kHfiTableGpuPerf;
    perfMsg[3] = kNGpu;
    perfMsg[4] = 3u;
    uint32_t *g = perfMsg + 5;
    for (unsigned i = 0; i < kNGpu; ++i) {
        const uint32_t lvl = i ? kGpuOpps[i - 1].level : 0u;
        uint32_t gxv = 0, dep = 0xffffffffu;
        if (!arcVote(lvl, gfx, ngfx, sec, nsec, &gxv)) {
            return false;
        }
        if (i) {
            unsigned j = 0;
            for (; j < nmx && mx[j] < lvl; ++j) {}
            if (j == nmx) {
                return false;
            }
            dep = (0x3fffu << 14) | (j << 8) | 0xffu;
        }
        g[3u * i] = gxv;
        g[3u * i + 1u] = dep;
        g[3u * i + 2u] = i ? (kGpuOpps[i - 1].hz / 1000u) : 0u;
    }
    uint32_t *c = g + 3u * kNGpu;
    c[0] = kNGmu;
    c[1] = 2u;
    for (unsigned i = 0; i < kNGmu; ++i) {
        const uint32_t lvl = i ? kGmuOpps[i - 1].level : 0u;
        uint32_t cxv = 0;
        if (!arcVote(lvl, cx, ncx, mx, nmx, &cxv)) {
            return false;
        }
        c[2u + 2u * i] = cxv;
        c[3u + 2u * i] = i ? (kGmuOpps[i - 1].hz / 1000u) : 0u;
    }
    if (!hfiSendLocked(kHfiH2fTable, perfMsg, static_cast<uint32_t>(sizeof(perfMsg) / 4u))) {
        printf("BALDUR TurnipGpu: HFI perf table rejected\n");
        return false;
    }

    static constexpr struct {
        const char *name;
        uint32_t buswidth;
        bool fixed;
        uint32_t perfmode;
    } kBcms[3] = {
        {"SH0", 16u, false, 0u},
        {"MC0", 4u, false, 0u},
        {"ACV", 0u, true, 1u << 2},
    };
    auto bcmCmd = [](bool commit, bool valid, uint32_t x, uint32_t y) -> uint32_t {
        return (uint32_t(commit) << 30) | (uint32_t(valid) << 29) | ((x & 0x3fffu) << 14) | (y & 0x3fffu);
    };

    uint32_t bw[160] = {};
    uint32_t *cnocAddrs = bw + 6, *cnocData = bw + 12, *ddrAddrs = bw + 24, *ddrData = bw + 32;
    uint32_t unit[3] = {}, width[3] = {}, vcd[3] = {};
    for (unsigned j = 0; j < 3u; ++j) {
        uint32_t addr = 0, aux = 0, len = 0;
        if (cmddbFind(kBcms[j].name, &addr, &aux, &len) || len < 8u || aux > A840_CMDDB_SIZE - 8u) {
            return false;
        }
        unit[j] = db16(aux) | (uint32_t(db16(aux + 2u)) << 16);
        width[j] = db16(aux + 4u);
        vcd[j] = db16(aux + 6u) & 0xffu;
        if (!kBcms[j].fixed && (unit[j] == 0u || kBcms[j].buswidth == 0u)) {
            printf("BALDUR TurnipGpu: cmd-db BCM %s has zero unit/buswidth\n", kBcms[j].name);
            return false;
        }
        ddrAddrs[j] = addr;
    }
    for (unsigned i = 0; i < kNBw; ++i) {
        for (unsigned j = 0; j < 3u; ++j) {
            const bool commit = (j == 2u) || (vcd[j] != vcd[j + 1u]);
            uint32_t v = 0;
            if (!kGpuDdrKbps[i]) {
                v = bcmCmd(commit, false, 0u, 0u);
            } else if (kBcms[j].fixed) {
                v = bcmCmd(commit, true, 0u, kBcms[j].perfmode);
            } else {
                uint64_t peak = (uint64_t(kGpuDdrKbps[i]) * width[j]) / kBcms[j].buswidth;
                peak = (peak * 1000ull) / unit[j];
                const uint32_t vote = static_cast<uint32_t>(peak < 1ull ? 1ull : (peak > 0x3fffull ? 0x3fffull : peak));
                v = bcmCmd(commit, true, vote, vote);
            }
            ddrData[8u * i + j] = v;
        }
    }
    bw[1] = kNBw;
    bw[3] = 3u;
    for (unsigned j = 0; j < 3u; ++j) {
        if (ddrData[j] & (1u << 30)) {
            bw[5] |= (1u << j);
        }
    }
    uint32_t cn0 = 0, aux = 0, len = 0;
    if (cmddbFind("CN0", &cn0, &aux, &len)) {
        return false;
    }
    cnocAddrs[0] = cn0;
    bw[2] = 1u;
    cnocData[0] = bcmCmd(true, false, 0u, 0u);
    cnocData[6] = bcmCmd(true, true, 0u, 1u);
    bw[4] = 1u;
    if (!hfiSendLocked(kHfiH2fBwTable, bw, 160u)) {
        printf("BALDUR TurnipGpu: HFI bandwidth table rejected\n");
        return false;
    }
    uint32_t fwStart[2] = {0u, 0u};
    uint32_t startMsg[1] = {0u};
    if (!hfiSendLocked(kHfiH2fCoreFwStart, fwStart, 2u) || !hfiSendLocked(kHfiH2fStart, startMsg, 1u)) {
        printf("BALDUR TurnipGpu: HFI CORE_FW_START/START failed\n");
        return false;
    }

    gmuWr(A8XX_GMU_GMU2HOST_INTR_CLR, ~0u);
    gmuWr(A8XX_GMU_GMU2HOST_INTR_MASK, ~(1u << 23));
    uint32_t vote[4] = {0u, 1u, perf, bwi};
    if (!hfiSendLocked(kHfiH2fGxBwPerfVote, vote, 4u)) {
        printf("BALDUR TurnipGpu: HFI GX perf vote failed\n");
        return false;
    }
    if (!gmuOobSet()) {
        printf("BALDUR TurnipGpu: OOB GPU_SET not acked\n");
        return false;
    }
    bool ok = false;
    const uint32_t st = mmioPoll(gGmuVa, A840_GMU_REG(A8XX_GMUCX_GFX_PWR_CLK_STATUS), 3u, 0u, 100000u, &ok);
    if (!ok) {
        printf("BALDUR TurnipGpu: GX failed to power on (%08x)\n", st);
        gmuOobClear();
        return false;
    }
    return true;
}

bool startGmuColdLocked(bool forceReset)
{
    if (forceReset) {
        gmuWr(A8XX_GMU_CM3_SYSRESET, 1u);
        IODelay(1000);
    }
    if (!gGmuFwCopy) {
        gGmuFwCopy = loadFwFile("gen80200_gmu.bin", &gGmuFwLen);
        if (!gGmuFwCopy) {
            return false;
        }
    }
    gmuWr(A8XX_GMU_CX_FALNEXT_INTF, 1u);
    gmuWr(A8XX_GMU_CX_FAL_INTF, 1u);
    if (!gmuLoadFirmware(gGmuFwCopy, gGmuFwLen)) {
        printf("BALDUR TurnipGpu: GMU firmware load failed\n");
        return false;
    }
    gmuInitHfiTable();
    gmuWr(A8XX_GMU_CM3_FW_INIT_RESULT, 0u);
    gmuWr(A8XX_GMU_CM3_BOOT_CONFIG, 0x02u);
    gmuWr(A8XX_GMU_HFI_QTBL_ADDR, static_cast<uint32_t>(gGmuBufs[3].iova));
    gmuWr(A8XX_GMU_HFI_QTBL_INFO, 1u);
    gmuWr(A8XX_GMU_AHB_FENCE_RANGE_0, (1u << 31) | (0x32u << 18) | 0x8c0u);
    gmuWr(A8XX_GMU_CM3_CFG, 0x4052u);
    gmuWr(A8XX_GMU_GENERAL_10, A840_GMU_CHIPID);
    gmuWr(A8XX_GMU_GENERAL_8,
          (static_cast<uint32_t>(gGmuBufs[2].iova) & 0xfffff000u) |
          (static_cast<uint32_t>(gGmuBufs[2].bytes / 0x1000u - 1u) & 0xffu));
    for (uint32_t i = 0; i < 4u; ++i) {
        gw(A8XX_GBIF_QSB_SIDE0 + i, 0x00071e20u);
    }
    gw(A8XX_GBIF_CX_CONFIG, 0x20023000u);
    gw(A8XX_GBIF_CX_CONFIG, 0x20023000u);
    gmuWr(A8XX_GMU_MRC_GBIF_QOS_CTRL, 0x33u);
    gmuWr(A8XX_GMU_SYS_BUS_CONFIG, 1u);
    gmuWr(A8XX_GMU_ICACHE_CONFIG, 1u);
    gmuWr(A8XX_GMU_DCACHE_CONFIG, 1u);

    const uint32_t ver = gmuRd(A8XX_GMU_CORE_FW_VERSION);
    const uint32_t mask = (ver <= 0x20010004u) ? 0xffffffffu : 0x1ffu;
    const uint32_t want = (ver <= 0x20010004u) ? 0xbabefaceu : 0x100u;
    gmuWr(A8XX_GMU_CM3_SYSRESET, 1u);
    gmuWr(A8XX_GMU_GENERAL_9, 0u);
    gmuWr(A8XX_GMU_CM3_SYSRESET, 0u);

    bool ok = false;
    const uint32_t res = mmioPoll(gGmuVa, A840_GMU_REG(A8XX_GMU_CM3_FW_INIT_RESULT), mask, want, 100000u, &ok);
    if (!ok) {
        printf("BALDUR TurnipGpu: GMU boot timed out (%08x)\n", res);
        gmuWr(A8XX_GMU_CM3_SYSRESET, 1u);
        return false;
    }
    gmuWr(A8XX_GMU_HFI_CTRL_INIT, 1u);
    (void)mmioPoll(gGmuVa, A840_GMU_REG(A8XX_GMU_HFI_CTRL_STATUS), 1u, 1u, 10000u, &ok);
    if (!ok) {
        printf("BALDUR TurnipGpu: GMU HFI ctrl not ready\n");
        return false;
    }
    return gmuSendTablesAndStartGxLocked(gInitialPerf, gInitialBw);
}

bool startGmuCold(bool forceReset)
{
    IOLockLock(gHfiLock);
    const bool ok = startGmuColdLocked(forceReset);
    IOLockUnlock(gHfiLock);
    return ok;
}

/* ---- Kernel GPU objects in GpuSpace ------------------------------------------------ */
bool allocKernelGpuObj(KernelGpuObj &obj, uint64_t iova, size_t bytes, unsigned perm, bool contiguous, bool wc)
{
    IOReturn st = obj.mem.allocate(bytes, gOutputBits, contiguous);
    if (st != kIOReturnSuccess) {
        return false;
    }
    if (wc) {
        st = obj.mem.makeWriteCombined();
        if (st != kIOReturnSuccess) {
            obj.mem.release();
            return false;
        }
        obj.wc = true;
    } else {
        obj.wc = false;
    }
    st = gSpace.reserveAt(&obj.range, iova, bytes);
    if (st != kIOReturnSuccess) {
        obj.mem.release();
        return false;
    }
    /* Kernel CP control buffers are GPU non-cacheable outer-shareable (matching NativeAdrenoGpuContext). */
    const GpuAccess access = {perm, false};
    st = gSpace.map(&obj.range, obj.mem, access);
    if (st != kIOReturnSuccess) {
        gSpace.release(&obj.range);
        obj.mem.release();
        return false;
    }
    return true;
}

bool verifyKernelObjAttrs(const char *name, const KernelGpuObj &obj, unsigned expectPerm)
{
    const uint64_t sampleOffs[2] = {0u, obj.range.bytes > GpuPageSize ? obj.range.bytes - GpuPageSize : 0u};
    for (uint64_t off : sampleOffs) {
        uint64_t desc = 0;
        if (gSpace.lookup(obj.range.iova + off, &desc) != kIOReturnSuccess || (desc & 3u) != 3u) {
            printf("BALDUR TurnipGpu: CP object %s missing valid leaf PTE at +%#llx\n",
                   name, static_cast<unsigned long long>(off));
            return false;
        }
        const bool isPriv = (desc & (1ull << 6)) == 0;
        const bool isRo = (desc & (1ull << 7)) != 0;
        const bool isNoExec = ((desc >> 53) & 3u) == 3u;
        const uint32_t attrIdx = static_cast<uint32_t>((desc >> 2) & 7u);
        const uint32_t sh = static_cast<uint32_t>((desc >> 8) & 3u);
        const bool wantPriv = (expectPerm & ArmSmmu4KPrivileged) != 0;
        const bool wantRo = (expectPerm & ArmSmmu4KWrite) == 0;
        const bool wantNoExec = (expectPerm & ArmSmmu4KExecute) == 0;
        if (isPriv != wantPriv || isRo != wantRo || isNoExec != wantNoExec ||
            attrIdx != 0u || sh != 2u) {
            printf("BALDUR TurnipGpu: CP object %s PTE attr mismatch (desc=%#llx wantPerm=%#x attr=%u sh=%u)\n",
                   name, static_cast<unsigned long long>(desc), expectPerm, attrIdx, sh);
            return false;
        }
    }
    return true;
}

int ringIoWrite32(void *, uint32_t reg_dw, uint32_t value)
{
    if (reg_dw >= (A840_GMU_PA - A840_GPU_PA) / 4u) {
        gmuWr(reg_dw, value);
    } else {
        gw(reg_dw, value);
    }
    return 0;
}

int ringIoRead32(void *, uint32_t reg_dw, uint32_t *value)
{
    if (reg_dw >= (A840_GMU_PA - A840_GPU_PA) / 4u) {
        *value = gmuRd(reg_dw);
    } else {
        *value = gr(reg_dw);
    }
    return 0;
}

int ringIoBarrier(void *)
{
#ifdef __aarch64__
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    return 0;
}

int ringIoFenceStatus(void *, uint32_t *status)
{
    *status = gmuRd(A8XX_GMU_AHB_FENCE_STATUS);
    return 0;
}

void ringIoDelayUs(void *, uint32_t us) { IODelay(us); }

bool initKernelGpuObjectsAndRings(void)
{
    /* Reserve read-only zero page at [0, 1 MiB) and full GMEM exclusion window [0x04000000, 0x20000000)
     * BEFORE allocating any rings or preemption records (P0-06, P1-09). */
    if (gZerosPage.allocate(GpuPageSize, gOutputBits, true) != kIOReturnSuccess ||
        gSpace.reserveAt(&gNullGuardRange, 0ull, A840_NULL_GUARD_BYTES) != kIOReturnSuccess ||
        gSpace.fill(&gNullGuardRange, gZerosPage, {ArmSmmu4KRead, false}) != kIOReturnSuccess) {
        printf("BALDUR TurnipGpu: failed to map read-only null guard window\n");
        return false;
    }
    if (gSpace.reserveAt(&gGmemExclusionRange, A840_GMEM_WINDOW_BASE, A840_GMEM_WINDOW_BYTES) != kIOReturnSuccess) {
        printf("BALDUR TurnipGpu: failed to reserve GMEM exclusion window [%#llx, %#llx)\n",
               static_cast<unsigned long long>(A840_GMEM_WINDOW_BASE),
               static_cast<unsigned long long>(A840_GMEM_WINDOW_END));
        return false;
    }

    constexpr unsigned kCodePerm = ArmSmmu4KRead | ArmSmmu4KExecute;
    constexpr unsigned kPrivRoPerm = ArmSmmu4KRead | ArmSmmu4KPrivileged;
    constexpr unsigned kPrivRwPerm = ArmSmmu4KRead | ArmSmmu4KWrite | ArmSmmu4KPrivileged;

    uint64_t sqeLen = 0;
    uint8_t *sqe = loadFwFile("gen80200_sqe.fw", &sqeLen);
    if (!sqe || sqeLen <= 4u || sqeLen - 4u > 0x20000u) {
        if (sqe) IOFreeData(sqe, sqeLen);
        printf("BALDUR TurnipGpu: gen80200_sqe.fw missing or oversized\n");
        return false;
    }
    if (!allocKernelGpuObj(gSqeObj, 0x00200000ull, 0x20000u, kCodePerm, false, false)) {
        IOFreeData(sqe, sqeLen);
        return false;
    }
    memcpy(gSqeObj.mem.mapping(), sqe + 4u, static_cast<size_t>(sqeLen - 4u));
    (void)GpuCacheMaintain(gSqeObj.mem.mapping(), 0x20000u, GpuCacheClean);
    IOFreeData(sqe, sqeLen);

    if (!allocKernelGpuObj(gSmmuInfoObj, 0x00600000ull, GpuPageSize, kPrivRoPerm, true, true) ||
        !allocKernelGpuObj(gPostambleObj, 0x00610000ull, GpuPageSize, kPrivRoPerm, true, true) ||
        !allocKernelGpuObj(gScratchObj,   0x00620000ull, GpuPageSize, kPrivRwPerm, true, true) ||
        !allocKernelGpuObj(gPwrupObj,     A840_PWRUP_IOVA, A840_PWRUP_BYTES, kPrivRwPerm, true, true)) {
        printf("BALDUR TurnipGpu: failed to allocate shared CP control pages\n");
        return false;
    }

    BaldurA840RingBuffers bufs{};
    bufs.ring_bytes = A840_RING_BYTES;
    bufs.memptrs_bytes = GpuPageSize;
    bufs.record_bytes = A840_PREEMPT_RECORD_BYTES;
    bufs.smmu_info_cpu = gSmmuInfoObj.mem.mapping();
    bufs.smmu_info_iova = gSmmuInfoObj.range.iova;
    bufs.postamble_cpu = gPostambleObj.mem.mapping();
    bufs.postamble_iova = gPostambleObj.range.iova;

    for (unsigned r = 0; r < GpuRings::Count; ++r) {
        const uint64_t ringIova = 0x00400000ull + uint64_t(r) * 0x10000ull;
        const uint64_t memIova = 0x00500000ull + uint64_t(r) * 0x10000ull;
        const uint64_t recIova = A840_PREEMPT_RECORD_BASE + uint64_t(r) * A840_PREEMPT_RECORD_STRIDE;
        /* P0-07 & P0-08: ring is Privileged RO; memptrs & record are Privileged RW; ALL are write-combined. */
        if (!allocKernelGpuObj(gRingObjs[r], ringIova, A840_RING_BYTES, kPrivRoPerm, true, true) ||
            !allocKernelGpuObj(gMemptrsObjs[r], memIova, GpuPageSize, kPrivRwPerm, true, true) ||
            !allocKernelGpuObj(gRecordObjs[r], recIova, A840_PREEMPT_RECORD_BYTES, kPrivRwPerm, false, true)) {
            printf("BALDUR TurnipGpu: failed to allocate ring %u buffers\n", r);
            return false;
        }
        bufs.ring_cpu[r] = gRingObjs[r].mem.mapping();
        bufs.ring_iova[r] = gRingObjs[r].range.iova;
        bufs.memptrs_cpu[r] = gMemptrsObjs[r].mem.mapping();
        bufs.memptrs_iova[r] = gMemptrsObjs[r].range.iova;
        bufs.record_cpu[r] = gRecordObjs[r].mem.mapping();
        bufs.record_iova[r] = gRecordObjs[r].range.iova;
    }

    /* Verify every CP control object's SMMU leaf PTE permissions before proceeding (P0-07). */
    if (!verifyKernelObjAttrs("sqe", gSqeObj, kCodePerm) ||
        !verifyKernelObjAttrs("smmu_info", gSmmuInfoObj, kPrivRoPerm) ||
        !verifyKernelObjAttrs("postamble", gPostambleObj, kPrivRoPerm) ||
        !verifyKernelObjAttrs("scratch", gScratchObj, kPrivRwPerm) ||
        !verifyKernelObjAttrs("pwrup", gPwrupObj, kPrivRwPerm)) {
        return false;
    }
    for (unsigned r = 0; r < GpuRings::Count; ++r) {
        if (!verifyKernelObjAttrs("ring", gRingObjs[r], kPrivRoPerm) ||
            !verifyKernelObjAttrs("memptrs", gMemptrsObjs[r], kPrivRwPerm) ||
            !verifyKernelObjAttrs("record", gRecordObjs[r], kPrivRwPerm)) {
            return false;
        }
    }

    const BaldurA840RingIo io = {
        nullptr, ringIoWrite32, ringIoRead32, ringIoBarrier, ringIoFenceStatus, ringIoDelayUs,
    };
    /* P0-09: Pass full ASID-encoded TTBR0 (prog.readback.ttbr0) to BaldurA840Rings. */
    const IOReturn st = gRings.attach(io, bufs, gGpuTtbr0, gSingleRing);
    if (st != kIOReturnSuccess) {
        printf("BALDUR TurnipGpu: BaldurA840Rings::attach failed (%#x)\n", unsigned(st));
        return false;
    }
    return true;
}

/* ---- ZAP shader (PAS 13) ----------------------------------------------------------- */
struct Elf32Phdr {
    uint32_t p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_flags, p_align;
};

bool loadZapOnce(void)
{
    static bool loaded = false;
    if (loaded) {
        return true;
    }
    uint64_t fsize = 0;
    uint8_t *blob = loadFwFile("gen80200_zap.mbn", &fsize);
    if (!blob || fsize < 52u || fsize > 0x10000u) {
        if (blob) IOFreeData(blob, fsize);
        return false;
    }
    uint32_t phoff = 0;
    memcpy(&phoff, blob + 28u, 4u);
    const uint32_t phnum = uint32_t(blob[44]) | (uint32_t(blob[45]) << 8);
    if (memcmp(blob, "\177ELF", 4u) != 0 || blob[4] != 1u || phnum < 2u || phnum > 128u ||
        uint64_t(phoff) > fsize || uint64_t(phnum) * sizeof(Elf32Phdr) > fsize - phoff) {
        IOFreeData(blob, fsize);
        return false;
    }
    const auto *ph = reinterpret_cast<const Elf32Phdr *>(blob + phoff);
    unsigned hash = 0;
    uint64_t minPa = ~0ull, maxPa = 0;
    bool reloc = false;
    auto loadable = [](const Elf32Phdr &p) { return p.p_type == 1u && ((p.p_flags >> 24) & 7u) != 2u && p.p_memsz != 0u; };
    for (unsigned i = 0; i < phnum; ++i) {
        if (!hash && i && ((ph[i].p_flags >> 24) & 7u) == 2u) {
            hash = i;
        }
        if (!loadable(ph[i])) {
            continue;
        }
        reloc |= (ph[i].p_flags & (1u << 27)) != 0u;
        if (ph[i].p_paddr < minPa) minPa = ph[i].p_paddr;
        const uint64_t end = (uint64_t(ph[i].p_paddr) + uint64_t(ph[i].p_memsz) + 0xfffu) & ~0xfffull;
        if (end < ph[i].p_paddr) {
            IOFreeData(blob, fsize);
            return false;
        }
        if (end > maxPa) maxPa = end;
    }
    if (!hash || ph[0].p_type == 1u || minPa == ~0ull || maxPa < minPa || maxPa - minPa > A840_ZAP_SIZE) {
        IOFreeData(blob, fsize);
        return false;
    }
    const uint32_t ehdrSize = ph[0].p_filesz, hashSize = ph[hash].p_filesz;
    const size_t mdSize = (size_t(ehdrSize) + hashSize + 0xfffu) & ~size_t(0xfffu);
    GpuMemory mdMem;
    if (uint64_t(ehdrSize) > fsize || uint64_t(ph[hash].p_offset) > fsize ||
        uint64_t(hashSize) > fsize - ph[hash].p_offset ||
        mdMem.allocate(mdSize, gOutputBits, true) != kIOReturnSuccess) {
        IOFreeData(blob, fsize);
        return false;
    }
    memcpy(mdMem.mapping(), blob, ehdrSize);
    memcpy(static_cast<uint8_t *>(mdMem.mapping()) + ehdrSize, blob + ph[hash].p_offset, hashSize);
    (void)GpuCacheMaintain(mdMem.mapping(), mdSize, GpuCacheCleanInvalidate);

    ScmRes r{};
    scmSmc(scmFn(2u, 1u), scmArgs(2u) | (kScmRw << 6), A840_ZAP_PAS, mdMem.spans()[0].physical, 0, 0, &r);
    if (r.a0 || r.a1) {
        mdMem.release();
        IOFreeData(blob, fsize);
        return false;
    }
    if (reloc) {
        scmSmc(scmFn(2u, 2u), scmArgs(3u), A840_ZAP_PAS, A840_ZAP_PA, maxPa - minPa, 0, &r);
        if (r.a0 || r.a1) {
            mdMem.release();
            IOFreeData(blob, fsize);
            return false;
        }
    }
    const vm_offset_t mem = ml_io_map_unmappable(static_cast<vm_offset_t>(A840_ZAP_PA), A840_ZAP_SIZE, VM_WIMG_WCOMB);
    if (!mem) {
        mdMem.release();
        IOFreeData(blob, fsize);
        return false;
    }
    const uint64_t relocBase = reloc ? minPa : A840_ZAP_PA;
    bool copyOk = true;
    for (unsigned i = 0; i < phnum; ++i) {
        if (!loadable(ph[i])) {
            continue;
        }
        /* Overflow-safe bounds checks against ZAP window and ELF file size (P0-12). */
        if (uint64_t(ph[i].p_paddr) < relocBase || ph[i].p_filesz > ph[i].p_memsz ||
            uint64_t(ph[i].p_offset) > fsize || uint64_t(ph[i].p_filesz) > fsize - ph[i].p_offset) {
            copyOk = false;
            break;
        }
        const uint64_t off = uint64_t(ph[i].p_paddr) - relocBase;
        if (off > A840_ZAP_SIZE || uint64_t(ph[i].p_memsz) > A840_ZAP_SIZE - off) {
            copyOk = false;
            break;
        }
        for (uint32_t k = 0; k < ph[i].p_filesz; ++k) {
            *reinterpret_cast<volatile uint8_t *>(mem + off + k) = blob[ph[i].p_offset + k];
        }
        for (uint32_t k = ph[i].p_filesz; k < ph[i].p_memsz; ++k) {
            *reinterpret_cast<volatile uint8_t *>(mem + off + k) = 0u;
        }
    }
#ifdef __aarch64__
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    ml_io_unmap(mem, A840_ZAP_SIZE);
    if (copyOk) {
        scmSmc(scmFn(2u, 5u), scmArgs(1u), A840_ZAP_PAS, 0, 0, 0, &r);
        copyOk = (r.a0 == 0 && r.a1 == 0);
    }
    mdMem.release();
    IOFreeData(blob, fsize);
    if (copyOk) {
        loaded = true;
    }
    return copyOk;
}

bool waitCpIdle(uint32_t targetWptr, unsigned ms)
{
    for (unsigned t = 0; t < ms * 10u; ++t) {
        const uint32_t rptr = gr(A8XX_CP_RB_RPTR);
        const uint32_t st = gr(A8XX_RBBM_STATUS);
        const uint32_t int0 = gr(A8XX_RBBM_INT_0_STATUS);
        if (int0 & A8XX_INT_FATAL) {
            return false;
        }
        if (rptr == targetWptr && !(st & ~1u)) {
            return true;
        }
        IODelay(100);
    }
    return false;
}

uint64_t gmuIfpcTicks(void)
{
    const uint32_t hi = gmuRd(A8XX_GMU_POWER_COUNTER_XO1_H);
    uint32_t lo = gmuRd(A8XX_GMU_POWER_COUNTER_XO1_L);
    const uint32_t hi2 = gmuRd(A8XX_GMU_POWER_COUNTER_XO1_H);
    if (hi2 != hi) {
        lo = gmuRd(A8XX_GMU_POWER_COUNTER_XO1_L);
    }
    return (uint64_t(hi2) << 32) | lo;
}

/* Must be called with GX powered on and gApertureLock held (never in IRQ or sysctl). */
void captureDiagSnapshotApertureLocked(DiagSnapshot *dst)
{
    if (!dst) {
        return;
    }
    DiagSnapshot s{};
    s.valid = 1u;
    s.rbbmStatus = gr(A8XX_RBBM_STATUS);
    s.cpGlobalInt = gr(A8XX_CP_INTERRUPT_STATUS_GLOBAL);
    gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);
    s.ucheGmemMin = gr(A8XX_UCHE_CCHE_GC_GMEM_RANGE_MIN);
    s.spGmemMin = gr(A8XX_SP_HLSQ_GC_GMEM_RANGE_MIN);
    s.ucheMode = gr(A8XX_UCHE_MODE_CNTL);
    s.spReadSel = gr(A8XX_SP_READ_SEL);
    s.gmemProtect = grPipeSlice(A8XX_PIPE_BR, gFirstSlice, A8XX_RB_GC_GMEM_PROTECT);
    s.rbCcuCntl = grPipeSlice(A8XX_PIPE_BR, gFirstSlice, A8XX_RB_CCU_CNTL);
    s.rbCsGmemSr = grPipeSlice(A8XX_PIPE_BR, gFirstSlice, A8XX_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE);
    s.rbRbpCntl = grPipeSlice(A8XX_PIPE_BR, gFirstSlice, A8XX_RB_RBP_CNTL);
    s.rbDbgEco = grPipeSlice(A8XX_PIPE_BR, gFirstSlice, A8XX_RB_DBG_ECO_CNTL);
    s.brHwFault = grPipeSlice(A8XX_PIPE_BR, gFirstSlice, A8XX_CP_HW_FAULT_STATUS_PIPE);
    s.brSwFault = grPipeSlice(A8XX_PIPE_BR, gFirstSlice, A8XX_CP_INTERRUPT_STATUS_PIPE);
    s.brProtStat = grPipeSlice(A8XX_PIPE_BR, gFirstSlice, A8XX_CP_PROTECT_STATUS_PIPE);
    s.bvHwFault = grPipeSlice(A8XX_PIPE_BV, gFirstSlice, A8XX_CP_HW_FAULT_STATUS_PIPE);
    s.bvSwFault = grPipeSlice(A8XX_PIPE_BV, gFirstSlice, A8XX_CP_INTERRUPT_STATUS_PIPE);
    s.bvProtStat = grPipeSlice(A8XX_PIPE_BV, gFirstSlice, A8XX_CP_PROTECT_STATUS_PIPE);
    gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);
    s.fsr = mmioRd(gSmmuVa, gGpuCbOff + A840_SMMU_CB_FSR);
    s.ttbr0Match = (mmioRd64(gSmmuVa, gGpuCbOff + A840_SMMU_CB_TTBR0) == gGpuTtbr0) ? 1u : 0u;
    s.ifpcTicks = gmuIfpcTicks();

    if (gDiagLock) {
        IOLockLock(gDiagLock);
        s.gen = dst->gen + 1u;
        *dst = s;
        IOLockUnlock(gDiagLock);
    } else {
        s.gen = dst->gen + 1u;
        *dst = s;
    }
}

int baldurTurnipGpuSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req)
{
    DiagSnapshot boot{}, live{};
    uint32_t pwrupPatched = 0u, pwrupHeader = 0u, pwrupBytes = 0u, pwrupGmemProtect = 0u;
    if (gDiagLock) {
        IOLockLock(gDiagLock);
        boot = gBootSnap;
        live = gLiveSnap;
        pwrupPatched = gPwrupPatched ? 1u : 0u;
        pwrupHeader = gPwrupHeader;
        pwrupBytes = gPwrupBytes;
        pwrupGmemProtect = gPwrupGmemProtect;
        IOLockUnlock(gDiagLock);
    }
    const DiagSnapshot &cur = live.valid ? live : boot;
    char text[768];
    int n = snprintf(
        text, sizeof(text),
        "ready=%u chip=%#x preempt=%u single=%u lost=%u rec=%u "
        "pwrup=(ok=%u hdr=%#08x bytes=%u gmem_prot=%#x) "
        "boot=(gmem_prot=%#x uche_gmem=%#x sp_gmem=%#x uche_mode=%#x ccu=%#x sr=%u rbp=%#x eco=%#x sp_rd=%#x ttbr=%u) "
        "live=(gen=%u gmem_prot=%#x uche_gmem=%#x sp_gmem=%#x uche_mode=%#x ccu=%#x sr=%u rbp=%#x eco=%#x sp_rd=%#x "
        "rbbm=%#x cp_g=%#x br=%#x/%#x/%#x bv=%#x/%#x/%#x fsr=%#x ttbr=%u ifpc=%llu) "
        "sw=(req=%llu done=%llu cur=%u last=%u->%u) "
        "irq=(tot=%llu flush=%llu cpsw=%llu hwerr=%llu hang=%llu ahb=%llu oob=%llu trap=%llu tsb=%llu fuse=%llu oth=%llu) "
        "faults=%llu",
        __atomic_load_n(&gHwReady, __ATOMIC_ACQUIRE),
        gChipId,
        gSingleRing ? 0u : 1u,
        gSingleRing ? 1u : 0u,
        __atomic_load_n(&gLost, __ATOMIC_ACQUIRE),
        __atomic_load_n(&gRecoveryCount, __ATOMIC_RELAXED),
        pwrupPatched,
        pwrupHeader,
        pwrupBytes,
        pwrupGmemProtect,
        boot.gmemProtect, boot.ucheGmemMin, boot.spGmemMin, boot.ucheMode,
        boot.rbCcuCntl, boot.rbCsGmemSr, boot.rbRbpCntl, boot.rbDbgEco, boot.spReadSel, boot.ttbr0Match,
        cur.gen, cur.gmemProtect, cur.ucheGmemMin, cur.spGmemMin, cur.ucheMode,
        cur.rbCcuCntl, cur.rbCsGmemSr, cur.rbRbpCntl, cur.rbDbgEco, cur.spReadSel,
        cur.rbbmStatus, cur.cpGlobalInt,
        cur.brHwFault, cur.brSwFault, cur.brProtStat,
        cur.bvHwFault, cur.bvSwFault, cur.bvProtStat,
        cur.fsr, cur.ttbr0Match, static_cast<unsigned long long>(cur.ifpcTicks),
        static_cast<unsigned long long>(gRings.switchRequests()),
        static_cast<unsigned long long>(gRings.switchCompleted()),
        gRings.current(),
        gRings.lastSwitchFrom(),
        gRings.lastSwitchTo(),
        static_cast<unsigned long long>(__atomic_load_n(&gIrqCount, __ATOMIC_RELAXED)),
        static_cast<unsigned long long>(__atomic_load_n(&gIrqIntCacheFlush, __ATOMIC_RELAXED)),
        static_cast<unsigned long long>(__atomic_load_n(&gIrqIntCpSw, __ATOMIC_RELAXED)),
        static_cast<unsigned long long>(__atomic_load_n(&gIrqIntCpHwErr, __ATOMIC_RELAXED)),
        static_cast<unsigned long long>(__atomic_load_n(&gIrqIntHang, __ATOMIC_RELAXED)),
        static_cast<unsigned long long>(__atomic_load_n(&gIrqIntAhbErr, __ATOMIC_RELAXED)),
        static_cast<unsigned long long>(__atomic_load_n(&gIrqIntUcheOob, __ATOMIC_RELAXED)),
        static_cast<unsigned long long>(__atomic_load_n(&gIrqIntUcheTrap, __ATOMIC_RELAXED)),
        static_cast<unsigned long long>(__atomic_load_n(&gIrqIntTsbErr, __ATOMIC_RELAXED)),
        static_cast<unsigned long long>(__atomic_load_n(&gIrqIntSwFuse, __ATOMIC_RELAXED)),
        static_cast<unsigned long long>(__atomic_load_n(&gIrqIntOther, __ATOMIC_RELAXED)),
        static_cast<unsigned long long>(__atomic_load_n(&gFaultTotalCount, __ATOMIC_RELAXED)));
    if (n < 0) n = 0;
    if (static_cast<size_t>(n) >= sizeof(text)) n = static_cast<int>(sizeof(text) - 1u);
    return SYSCTL_OUT(req, text, static_cast<size_t>(n) + 1u);
}

void registerTurnipGpuSysctl(void)
{
    if (gTurnipSysctlReg) {
        return;
    }
    gTurnipGpuOid.oid_parent = &sysctl__kern_children;
    gTurnipGpuOid.oid_number = OID_AUTO;
    gTurnipGpuOid.oid_kind = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gTurnipGpuOid.oid_name = "baldur_turnipgpu";
    gTurnipGpuOid.oid_handler = baldurTurnipGpuSysctl;
    gTurnipGpuOid.oid_fmt = "A";
    gTurnipGpuOid.oid_descr = "TB323FU TurnipMetal Adreno 840v2 diagnostics";
    gTurnipGpuOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gTurnipGpuOid);
    gTurnipSysctlReg = true;
}

bool patchPwrupReglistApertureLocked(void)
{
    if (gDiagLock) {
        IOLockLock(gDiagLock);
        gPwrupPatched = false;
        gPwrupBytes = 0u;
        gPwrupHeader = 0u;
        gPwrupGmemProtect = 0u;
        IOLockUnlock(gDiagLock);
    }

    gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);
    size_t written = 0u;
    uint32_t capturedGmemProtect = 0u;
    const bool ok = baldurA840BuildPwrupReglist(
        gPwrupObj.mem.mapping(),
        A840_PWRUP_BYTES,
        [](uint32_t reg) -> uint32_t {
            gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);
            return gr(reg);
        },
        [](uint32_t pipe, uint32_t reg) -> uint32_t {
            return grPipeSlice(pipe, gFirstSlice, reg);
        },
        []() {
#ifdef __aarch64__
            __asm__ volatile("dsb sy" ::: "memory");
#endif
        },
        &written,
        &capturedGmemProtect);
    gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);

    if (!ok || written != kA840PwrupTotalBytes) {
        printf("BALDUR TurnipGpu: patchPwrup failed (ok=%u written=%zu want=%u)\n",
               ok ? 1u : 0u, written, kA840PwrupTotalBytes);
        return false;
    }
    const auto *hdr = static_cast<const volatile uint32_t *>(gPwrupObj.mem.mapping());
    if (hdr[3] != kA840PwrupHeaderWord3 || capturedGmemProtect != A840_RB_GC_GMEM_PROTECT_VALUE) {
        printf("BALDUR TurnipGpu: patchPwrup verify failed (hdr=%#08x want=%#08x gmem_prot=%#x want=%#x)\n",
               hdr[3], kA840PwrupHeaderWord3, capturedGmemProtect, A840_RB_GC_GMEM_PROTECT_VALUE);
        return false;
    }
    if (gDiagLock) {
        IOLockLock(gDiagLock);
        gPwrupBytes = static_cast<uint32_t>(written);
        gPwrupHeader = hdr[3];
        gPwrupGmemProtect = capturedGmemProtect;
        gPwrupPatched = true;
        IOLockUnlock(gDiagLock);
    }
    return true;
}

/* ---- A840v2 CP hw_init + SQE + ME_INIT + ZAP + pwrup_reglist + preempt ------------- */
/* Strictly aligned with Linux mainline a8xx_gpu.c::hw_init() and a8xx_preempt_hw_init(). */
bool initCpAndHw(void)
{
    IOLockLock(gApertureLock);
    /* Reset gZapOk and pwrup state on every cold start / recovery before bring-up. */
    gZapOk = false;
    if (gDiagLock) {
        IOLockLock(gDiagLock);
        gPwrupPatched = false;
        IOLockUnlock(gDiagLock);
    }

    /* 1. Clear aperture, GBIF/RBBM halts (with posting reads), and SECVID TSB. */
    gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);
    gw(A8XX_GBIF_HALT, 0u);
    (void)gr(A8XX_GBIF_HALT);
    gw(A8XX_RBBM_GBIF_HALT, 0u);
    (void)gr(A8XX_RBBM_GBIF_HALT);
    gw(A8XX_RBBM_SECVID_TSB_CNTL, 0u);
    gw64(A8XX_RBBM_SECVID_TSB_TRUSTED_BASE, 0u);
    gw(A8XX_RBBM_SECVID_TSB_TRUSTED_SIZE, 0u);

    /* 2. Core hw_init registers BEFORE SQE/ME_INIT (GMEM range, UCHE trap, perfctrs,
     *    UBWC6, bicubic, UCHE_CLIENT_PF, exact Linux a840_nonctxt_regs, hang detect,
     *    GMU busy/IFPC counters, 68-entry kaanapali_protect, GMEM save/restore). */
    gw(A8XX_RBBM_PERFCTR_GPU_BUSY_MASKED, 0xffffffffu);
    gw64(A8XX_UCHE_CCHE_GC_GMEM_RANGE_MIN, A840_GMEM_BASE);
    gw64(A8XX_SP_HLSQ_GC_GMEM_RANGE_MIN, A840_GMEM_BASE);
    gw64(0x00e08u, A840_UCHE_TRAP_BASE);
    gw64(0x00e06u, A840_UCHE_TRAP_BASE);
    gw64(0x00f06u, A840_UCHE_TRAP_BASE);
    gw64(0x00f04u, A840_UCHE_TRAP_BASE);
    gw(A8XX_RBBM_PERFCTR_CNTL, 1u);
    gw(A8XX_RBBM_SLICE_PERFCTR_CNTL, 1u);
    gmuWr(A8XX_GMU_POWER_COUNTER_SELECT_XO1, 0x4u); /* IFPC countable on XOCLK1 */
    gw(A8XX_CP_PERFCTR_CP_SEL(0), 1u);

    gwPipe(A8XX_PIPE_BV, 0x8700u, 0x60u);
    gwPipe(A8XX_PIPE_BR, 0x8700u, 0x60u);
    gwPipe(A8XX_PIPE_BR, 0x8e08u, 0x46u);
    gwPipe(A8XX_PIPE_BR, 0x8f00u, 0x28046u);
    gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);
    gw(0x0ae02u, 0x26u);
    gw(0x0b604u, 0x06u);
    for (unsigned i = 0; i < 20u; ++i) {
        gw(0x0b606u + i, kA8xxBicubic[i]);
    }
    gw(A8XX_UCHE_CLIENT_PF, (1u << 7) | 1u);

    for (uint32_t pipe = A8XX_PIPE_NONE; pipe <= A8XX_PIPE_DDE_BV; ++pipe) {
        if (pipe == A8XX_PIPE_LPAC) {
            continue;
        }
        gw(A8XX_CP_APERTURE_CNTL_HOST, A8XX_CP_APERTURE_PIPE(pipe));
        const uint32_t bit = 1u << pipe;
        for (const BaldurA840PipeReg &pr : kA840NonCtxt) {
            if (pr.pipes & bit) {
                gw(pr.off, pr.val);
            }
        }
    }
    gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);

    gw(A8XX_RBBM_INTERFACE_HANG_INT_CNTL, (1u << 30) | 0xcfffffu);
    gw(A8XX_RBBM_SLICE_INTERFACE_HANG_INT_CNTL, 1u << 30);
    gmuWr(A8XX_GMU_AO_GPU_CX_BUSY_MASK, 0xff000000u);
    gmuWr(A8XX_GMU_POWER_COUNTER_SELECT_XO0, (gmuRd(A8XX_GMU_POWER_COUNTER_SELECT_XO0) & ~0xffu) | (1u << 5));
    gmuWr(A8XX_GMU_POWER_COUNTER_ENABLE, 1u);

    /* Exact Linux a8xx_set_cp_protect() with 68-entry kaanapali_protect_regs:
     * entries 0..63 -> CP_PROTECT_GLOBAL(i); entries 64..67 -> CP_PROTECT_PIPE(0..3) on BR & BV;
     * last non-zero entry -> CP_PROTECT_PIPE(15) on BR & BV for last-span infinite range. */
    constexpr uint32_t kProtCntl = 0xffff000bu;
    constexpr unsigned kProtCount = sizeof(kA840Protect) / sizeof(kA840Protect[0]);
    uint32_t finalProt = 0u;
    gwPipe(A8XX_PIPE_BR, A8XX_CP_PROTECT_CNTL_PIPE, kProtCntl);
    gwPipe(A8XX_PIPE_BV, A8XX_CP_PROTECT_CNTL_PIPE, kProtCntl);
    gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);
    for (unsigned i = 0; i < kProtCount && i < 64u; ++i) {
        if (!kA840Protect[i]) {
            continue;
        }
        gw(A8XX_CP_PROTECT_GLOBAL(i), kA840Protect[i]);
        finalProt = kA840Protect[i];
    }
    for (unsigned i = 64u; i < kProtCount; ++i) {
        if (!kA840Protect[i]) {
            continue;
        }
        gwPipe(A8XX_PIPE_BR, A8XX_CP_PROTECT_PIPE(i - 64u), kA840Protect[i]);
        gwPipe(A8XX_PIPE_BV, A8XX_CP_PROTECT_PIPE(i - 64u), kA840Protect[i]);
        finalProt = kA840Protect[i];
    }
    gwPipe(A8XX_PIPE_BR, A8XX_CP_PROTECT_PIPE_LAST, finalProt);
    gwPipe(A8XX_PIPE_BV, A8XX_CP_PROTECT_PIPE_LAST, finalProt);
    gwPipe(A8XX_PIPE_BR, A8XX_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE, 1u);

    /* 3. Per-pipe APRIV & fault masks (skip LPAC) + global & RBBM interrupt masks. */
    static constexpr uint32_t kPipes[] = {
        A8XX_PIPE_BR, A8XX_PIPE_BV, A8XX_PIPE_AQE0, A8XX_PIPE_AQE1, A8XX_PIPE_DDE_BR, A8XX_PIPE_DDE_BV,
    };
    for (uint32_t p : kPipes) {
        const uint32_t want = (p == A8XX_PIPE_BR) ? 0x6fu : 0x0fu;
        gwPipe(p, A8XX_CP_APRIV_CNTL_PIPE, want);
        const uint32_t rb = gr(A8XX_CP_APRIV_CNTL_PIPE);
        if ((rb & want) != want) {
            gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);
            IOLockUnlock(gApertureLock);
            printf("BALDUR TurnipGpu: CP_APRIV_CNTL_PIPE pipe %u verify failed (got=%#x want=%#x)\n", p, rb, want);
            return false;
        }
        gw(A8XX_CP_INTERRUPT_MASK_PIPE, 0x07e83f7fu);
        gw(A8XX_CP_HW_FAULT_MASK_PIPE, 0x0000077fu);
    }
    gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);
    const uint32_t staleInt = gr(A8XX_RBBM_INT_0_STATUS);
    if (staleInt) {
        gw(A8XX_RBBM_INT_CLEAR_CMD, staleInt);
    }
    gw(A8XX_CP_INTERRUPT_MASK_GLOBAL, 0x007f007fu);
    gw(A8XX_RBBM_INT_0_MASK, A8XX_INT_MASK);

    /* 4. SQE microcode base, ring0 registers, preemption records & SMMU_INFO=0 BEFORE SQE start. */
    gRings.restart();
    gw64(A8XX_CP_SQE_INSTR_BASE, gSqeObj.range.iova);
    gw64(A8XX_CP_RB_BASE, gRings[GpuRings::Desktop].ringIova());
    gw(A8XX_CP_RB_CNTL, A840_CP_RB_CNTL_VALUE);
    gw64(A8XX_CP_RB_RPTR_ADDR, gRings[GpuRings::Desktop].memptrsIova() + A840_MEMPTRS_RPTR);
    gw64(A8XX_CP_RB_RPTR_ADDR_BV, gRings[GpuRings::Desktop].memptrsIova() + A840_MEMPTRS_BV_RPTR);
    gw64(A8XX_CP_CONTEXT_SWITCH_SMMU_INFO, 0u);
    gwPipe(A8XX_PIPE_BR, A8XX_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE, 1u);
    gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);

    /* Zero dedicated pwrup_reglist page before starting SQE so ME_INIT sees clean zeroed lock/lengths. */
    memset(gPwrupObj.mem.mapping(), 0, A840_PWRUP_BYTES);
#ifdef __aarch64__
    __asm__ volatile("dsb sy" ::: "memory");
#endif

    /* 5. Start SQE and submit CP_THREAD_CONTROL(bit27) + CP_ME_INIT(7) with dedicated pwrup page IOVA. */
    gw(A8XX_CP_SQE_CNTL, 1u);
#ifdef __aarch64__
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    IODelay(1000);

    const uint64_t pwrupIova = gPwrupObj.range.iova;
    const uint32_t meInit[10] = {
        a840Pm4Type7(A8XX_PM4_CP_THREAD_CONTROL, 1u), 0x08000000u,
        a840Pm4Type7(A8XX_PM4_CP_ME_INIT, 7u),
        0x0000014bu, 0x00000003u, 0x20000000u, 0x00000002u,
        static_cast<uint32_t>(pwrupIova), static_cast<uint32_t>(pwrupIova >> 32),
        0x80000000u,
    };
    uint32_t wptr = 0;
    if (gRings[GpuRings::Desktop].submitRaw(meInit, 10u, &wptr) != kIOReturnSuccess || !waitCpIdle(wptr, 1000u)) {
        const uint32_t rptr = gr(A8XX_CP_RB_RPTR), rbbm = gr(A8XX_RBBM_STATUS), int0 = gr(A8XX_RBBM_INT_0_STATUS);
        IOLockUnlock(gApertureLock);
        printf("BALDUR TurnipGpu: CP_ME_INIT failed (rptr=%u wptr=%u rbbm=%08x int0=%08x)\n", rptr, wptr, rbbm, int0);
        return false;
    }

    /* 6. Load ZAP firmware and exit secure mode via CP_SET_SECURE_MODE(0). */
    if (!loadZapOnce()) {
        IOLockUnlock(gApertureLock);
        printf("BALDUR TurnipGpu: ZAP firmware load/auth failed\n");
        return false;
    }
    const uint32_t secOff[2] = {a840Pm4Type7(A8XX_PM4_CP_SET_SECURE_MODE, 1u), 0u};
    if (gRings[GpuRings::Desktop].submitRaw(secOff, 2u, &wptr) != kIOReturnSuccess || !waitCpIdle(wptr, 1000u)) {
        const uint32_t rptr = gr(A8XX_CP_RB_RPTR), rbbm = gr(A8XX_RBBM_STATUS), int0 = gr(A8XX_RBBM_INT_0_STATUS);
        IOLockUnlock(gApertureLock);
        printf("BALDUR TurnipGpu: CP_SET_SECURE_MODE(0) failed (rptr=%u wptr=%u rbbm=%08x int0=%08x)\n",
               rptr, wptr, rbbm, int0);
        return false;
    }
    gZapOk = true;

    /* 7. Program RB_GC_GMEM_PROTECT on PIPE_BR AFTER leaving secure mode and verify readback. */
    gwPipe(A8XX_PIPE_BR, A8XX_RB_GC_GMEM_PROTECT, A840_RB_GC_GMEM_PROTECT_VALUE);
    const uint32_t gmemProtRb = grPipeSlice(A8XX_PIPE_BR, gFirstSlice, A8XX_RB_GC_GMEM_PROTECT);
    gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);
    if (gmemProtRb != A840_RB_GC_GMEM_PROTECT_VALUE) {
        IOLockUnlock(gApertureLock);
        printf("BALDUR TurnipGpu: RB_GC_GMEM_PROTECT readback mismatch (got=%#x want=%#x)\n",
               gmemProtRb, A840_RB_GC_GMEM_PROTECT_VALUE);
        return false;
    }

    /* 8. Populate SQE pwrup_reglist (84 IFPC + 48 pwrup + 110 dynamic triplets = 2392 B)
     *    BEFORE enabling preemption or releasing control to user workloads. */
    if (!patchPwrupReglistApertureLocked()) {
        IOLockUnlock(gApertureLock);
        return false;
    }

    /* Disable GBIF CX clock gating (HWCG kept off for controlled bring-up). */
    gw(A8XX_GBIF_CX_CONFIG, gr(A8XX_GBIF_CX_CONFIG) & ~1u);

    /* 9. Arm CP preemption save/postamble addresses and yield ONLY in multi-ring mode. */
    if (!gSingleRing) {
        if (gRings[GpuRings::Desktop].begin() != kIOReturnSuccess ||
            !waitCpIdle(gRings[GpuRings::Desktop].writeIndex(), 1000u)) {
            IOLockUnlock(gApertureLock);
            printf("BALDUR TurnipGpu: CP preemption begin() failed\n");
            return false;
        }
    }

    /* 10. Verify CB0 TTBR0 and capture boot diagnostic register snapshot. */
    const uint64_t ttbr0 = mmioRd64(gSmmuVa, gGpuCbOff + A840_SMMU_CB_TTBR0);
    if (ttbr0 != gGpuTtbr0) {
        IOLockUnlock(gApertureLock);
        printf("BALDUR TurnipGpu: CB0 TTBR0 readback mismatch after CP init\n");
        return false;
    }
    captureDiagSnapshotApertureLocked(&gBootSnap);
    captureDiagSnapshotApertureLocked(&gLiveSnap);
    IOLockUnlock(gApertureLock);

    printf("BALDUR TurnipGpu: CP hw_init OK (preempt=%u pwrup=%#08x/%uB gmem_prot=%#x uche_gmem=%#x sp_gmem=%#x ccu=%#x)\n",
           gSingleRing ? 0u : 1u, gPwrupHeader, gPwrupBytes,
           gBootSnap.gmemProtect, gBootSnap.ucheGmemMin, gBootSnap.spGmemMin, gBootSnap.rbCcuCntl);
    return true;
}

/* ---- GBIF halt helper -------------------------------------------------------------- */
bool haltGbifVerified(void)
{
    bool okGx = false, okClient = false, okArb = false;
    gw(A8XX_RBBM_GBIF_HALT, A8XX_RBBM_GBIF_HALT_GX);
    const uint32_t ackGx = mmioPoll(gGpuVa, 4u * A8XX_RBBM_GBIF_HALT_ACK,
                                    A8XX_RBBM_GBIF_HALT_GX, A8XX_RBBM_GBIF_HALT_GX, 100000u, &okGx);
    gw(A8XX_GBIF_HALT, A8XX_GBIF_HALT_CLIENT);
    const uint32_t ackClient = mmioPoll(gGpuVa, 4u * A8XX_GBIF_HALT_ACK,
                                        A8XX_GBIF_HALT_CLIENT, A8XX_GBIF_HALT_CLIENT, 100000u, &okClient);
    gw(A8XX_GBIF_HALT, A8XX_GBIF_HALT_CLIENT | A8XX_GBIF_HALT_ARB);
    const uint32_t ackArb = mmioPoll(gGpuVa, 4u * A8XX_GBIF_HALT_ACK,
                                     A8XX_GBIF_HALT_ARB, A8XX_GBIF_HALT_ARB, 100000u, &okArb);
    if (!okGx || !okClient || !okArb) {
        printf("BALDUR TurnipGpu: GBIF halt ACK failed (gx=%u(%08x) client=%u(%08x) arb=%u(%08x))\n",
               okGx ? 1u : 0u, ackGx, okClient ? 1u : 0u, ackClient, okArb ? 1u : 0u, ackArb);
        return false;
    }
    /* Leave GBIF halted until initCpAndHw() runs after cold GMU reset. */
    return true;
}

/* ---- Hardware IO-coherence probe (fail-closed, DMA-safe, P0-10) -------------------- */
bool probeHardwareCoherency(void)
{
    int cohArg = 1;
    (void)PE_parse_boot_argn("baldur-a840-coherent", &cohArg, sizeof(cohArg));
    if (cohArg == 0) {
        printf("BALDUR TurnipGpu: HW IO-coherence disabled by boot-arg; refusing to publish cached device\n");
        return false;
    }
    /* Heap-allocate probe object so we can retain/leak it safely if DMA quiesce is unconfirmed. */
    auto *probe = new KernelGpuObj{};
    if (!probe) {
        return false;
    }
    if (probe->mem.allocate(0x10000u, gOutputBits, false) != kIOReturnSuccess) {
        delete probe;
        return false;
    }
    if (gSpace.reserveAt(&probe->range, 0x00800000ull, 0x10000u) != kIOReturnSuccess) {
        probe->mem.release();
        delete probe;
        return false;
    }
    auto releaseProbeSafe = [&](bool mayHaveBeenMapped) {
        gSpace.release(&probe->range);
        if (mayHaveBeenMapped && gSpace.dmaQuarantined()) {
            printf("BALDUR TurnipGpu: coherency probe SMMU unmap quarantined; retaining probe page and marking lost\n");
            probe->mem.quarantine();
            __atomic_store_n(&gLost, 1u, __ATOMIC_RELEASE);
            delete probe;
        } else {
            probe->mem.release();
            delete probe;
        }
    };

    bool probeExposed = false;
    if (gSpace.map(&probe->range, probe->mem, {ArmSmmu4KRead | ArmSmmu4KWrite, true}, &probeExposed) != kIOReturnSuccess) {
        releaseProbeSafe(probeExposed);
        return false;
    }

    auto *base = static_cast<volatile uint32_t *>(probe->mem.mapping());
    volatile uint32_t *tgt = base + (0x8000u / 4u);
    *tgt = 0xdeadbeefu;
    base[0] = a840Pm4Type7(A8XX_PM4_CP_MEM_WRITE, 3u);
    base[1] = static_cast<uint32_t>(probe->range.iova + 0x8000u);
    base[2] = static_cast<uint32_t>((probe->range.iova + 0x8000u) >> 32);
    base[3] = 0xc0ffee42u;
#ifdef __aarch64__
    __asm__ volatile("dsb ishst" ::: "memory");
#endif
    const GpuIb ib = {probe->range.iova, 4u, GpuIbBegins};
    uint32_t seq = 0;
    /* Use reserved kernel context UINT32_MAX so user connection id=1 always triggers a clean reset. */
    const IOReturn subSt = gRings.submit(GpuRings::Desktop, UINT32_MAX, &ib, 1u, &seq);
    if (subSt != kIOReturnSuccess) {
        printf("BALDUR TurnipGpu: HW IO-coherence probe submit failed (%#x)\n", unsigned(subSt));
        releaseProbeSafe(true);
        return false;
    }

    const uint64_t deadline = GpuDeadlineAfterNs(500000000ull);
    while (static_cast<int32_t>(gRings.completed(GpuRings::Desktop) - seq) < 0 && GpuNow() < deadline) {
        gRings.look();
        IODelay(100);
    }
    const bool fenceDone = (static_cast<int32_t>(gRings.completed(GpuRings::Desktop) - seq) >= 0);
    if (!fenceDone) {
        /* Timeout: stop/isolate DMA BEFORE touching or freeing probe memory. */
        printf("BALDUR TurnipGpu: HW IO-coherence probe TIMEOUT (seq=%u completed=%u)\n",
               seq, gRings.completed(GpuRings::Desktop));
        gRings.stop();
        gw(A8XX_RBBM_INT_0_MASK, 0u);
        const bool halted = haltGbifVerified();
        const bool isolated = walkerFaultAndVerify();
        if (halted && isolated) {
            releaseProbeSafe(true);
        } else {
            /* Retain probe page AND probe struct (whose range stays registered in gSpace) while DMA may be live. */
            printf("BALDUR TurnipGpu: coherency probe DMA quiesce unconfirmed; retaining probe page and marking lost\n");
            probe->mem.quarantine();
            __atomic_store_n(&gLost, 1u, __ATOMIC_RELEASE);
        }
        return false;
    }

#ifdef __aarch64__
    __asm__ volatile("dsb ishld" ::: "memory");
#endif
    const uint32_t observed = *tgt;
    const bool dataMatch = (observed == 0xc0ffee42u);
    const bool idle = waitCpIdle(gRings[GpuRings::Desktop].writeIndex(), 200u);
    if (idle) {
        releaseProbeSafe(true);
        if (gSpace.dmaQuarantined()) {
            return false;
        }
    } else {
        /* CP did not reach idle after fence; isolate and retain probe page. */
        const bool halted = haltGbifVerified();
        const bool isolated = walkerFaultAndVerify();
        if (halted && isolated) {
            releaseProbeSafe(true);
        } else {
            /* Retain probe struct so gSpace's embedded GpuRange pointer never dangles. */
            printf("BALDUR TurnipGpu: coherency probe CP idle unconfirmed; retaining probe page\n");
            probe->mem.quarantine();
            __atomic_store_n(&gLost, 1u, __ATOMIC_RELEASE);
        }
        return false;
    }

    if (!dataMatch) {
        printf("BALDUR TurnipGpu: HW IO-coherence probe DATA MISMATCH (got=%#x want=0xc0ffee42)\n", observed);
        return false;
    }
    gRings[GpuRings::Desktop].useContext(0u);
    printf("BALDUR TurnipGpu: HW IO-coherence probe PASS\n");
    return true;
}

IOReturn pairBootClocks(BaldurA840ClockPair *out)
{
    constexpr size_t kSlotOff = GpuPageSize - sizeof(uint64_t);
    auto *slot = reinterpret_cast<volatile uint64_t *>(static_cast<uint8_t *>(gScratchObj.mem.mapping()) + kSlotOff);
    return gRings.pairClocks(slot, gScratchObj.range.iova + kSlotOff, GpuNsToAbs(20000000ull), out);
}

/* ---- Hang recovery (serialized, DMA-quiesced, rolling failure budget, P0-11) ------- */
void logLine(const char *line)
{
    printf("BALDUR TurnipGpu: %s\n", line ? line : "");
}

void triggerRecovery(const char *reason, uint32_t cause)
{
    if (__atomic_load_n(&gLost, __ATOMIC_ACQUIRE)) {
        return;
    }
    uint32_t expected = 0u;
    if (__atomic_compare_exchange_n(&gRecovering, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        gRecoveryReason = reason;
        gRecoveryCause = cause;
        if (gRecoverCall) {
            GpuCallEnter(gRecoverCall);
        }
    }
}

bool recoveryBudgetAllows(uint64_t nowAbs)
{
    const uint64_t windowAbs = GpuNsToAbs(kRecoveryWindowNs);
    unsigned recent = 0u;
    for (unsigned i = 0; i < gRecoveryHistoryCount; ++i) {
        if (nowAbs - gRecoveryHistory[i] <= windowAbs) {
            gRecoveryHistory[recent++] = gRecoveryHistory[i];
        }
    }
    gRecoveryHistoryCount = recent;
    if (gRecoveryHistoryCount >= kMaxRecoveriesInWindow) {
        return false;
    }
    gRecoveryHistory[gRecoveryHistoryCount++] = nowAbs;
    return true;
}

void recoverCallFn(void *, void *)
{
    if (__atomic_load_n(&gLost, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&gRecovering, 0u, __ATOMIC_RELEASE);
        return;
    }

    /* 1. Block new job placement and stop rings. */
    gDevice.halt(true);

    /* 2. Mask GIC SPI and synchronously drain IRQ handler, ring alarm, and retire call. */
    if (gIrqMaskFn) {
        (void)gIrqMaskFn(true);
    }
    __atomic_store_n(&gPolling, 1u, __ATOMIC_RELEASE);
    for (unsigned ms = 0; ms < 500u && __atomic_load_n(&gIrqActive, __ATOMIC_ACQUIRE) != 0u; ++ms) {
        IOSleep(1);
    }
    gRings.cancelAndDrainAlarm();
    if (gRetireCall) {
        (void)GpuCallCancelWait(gRetireCall);
    }
    for (unsigned ms = 0; ms < 500u && __atomic_load_n(&gRetireActive, __ATOMIC_ACQUIRE) != 0u; ++ms) {
        IOSleep(1);
    }

    /* 3. Wait for active power holders WITHOUT holding gRecoverLock (avoids lock inversion). */
    bool holdersDrained = true;
    for (unsigned ms = 0; __atomic_load_n(&gHolders, __ATOMIC_ACQUIRE) != 0u; ++ms) {
        if (ms >= 2000u) {
            holdersDrained = false;
            break;
        }
        IOSleep(1);
    }

    /* 4. Serialize hardware teardown, reset, and SMMU/CP re-verification under gRecoverLock. */
    IOLockLock(gRecoverLock);
    if (__atomic_load_n(&gLost, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&gRecovering, 0u, __ATOMIC_RELEASE);
        thread_wakeup(&gRecoverWaitChan);
        IOLockUnlock(gRecoverLock);
        return;
    }

    auto failIntoLost = [&](bool dmaIsolated, const char *why) {
        printf("BALDUR TurnipGpu: RECOVERY FAILED (%s); entering DEVICE LOST (dma_isolated=%u)\n",
               why, dmaIsolated ? 1u : 0u);
        __atomic_store_n(&gDmaStopped, dmaIsolated ? 1u : 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gLost, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gRecovering, 0u, __ATOMIC_RELEASE);
        thread_wakeup(&gRecoverWaitChan);
        IOLockUnlock(gRecoverLock);
        gDevice.lose();
    };

    if (!holdersDrained) {
        const bool iso = walkerFaultAndVerify();
        failIntoLost(iso, "holders-drain-timeout");
        return;
    }

    const uint32_t pwrSt = gmuRd(A8XX_GMUCX_GFX_PWR_CLK_STATUS);
    const bool gxOn = !(pwrSt & 3u);
    const uint32_t fsr = mmioRd(gSmmuVa, gGpuCbOff + A840_SMMU_CB_FSR);
    const uint64_t far = uint64_t(mmioRd(gSmmuVa, gGpuCbOff + A840_SMMU_CB_FAR)) |
                         (uint64_t(mmioRd(gSmmuVa, gGpuCbOff + A840_SMMU_CB_FAR_HI)) << 32);
    bool dmaQuiesced = false;
    if (gxOn) {
        IOLockLock(gApertureLock);
        const uint32_t rbbm = gr(A8XX_RBBM_STATUS);
        const uint32_t int0 = gr(A8XX_RBBM_INT_0_STATUS);
        const uint32_t rptr = gr(A8XX_CP_RB_RPTR);
        const uint32_t wptr = gr(A8XX_CP_RB_WPTR);
        const uint64_t brIb1 = uint64_t(grPipe(A8XX_PIPE_BR, A8XX_CP_IB1_BASE)) |
                               (uint64_t(grPipe(A8XX_PIPE_BR, A8XX_CP_IB1_BASE + 1u)) << 32);
        const uint32_t brRem = gr(A8XX_CP_IB1_REM_SIZE);
        gw(A8XX_CP_APERTURE_CNTL_HOST, 0u);
        IOLockUnlock(gApertureLock);
        printf("BALDUR TurnipGpu: RECOVERY (%s cause=%#x) ring=%u rbbm=%08x int0=%08x rptr=%u wptr=%u br_ib1=%#llx(rem=%u) fsr=%08x far=%#llx\n",
               gRecoveryReason, gRecoveryCause, gRings.current(), rbbm, int0, rptr, wptr,
               static_cast<unsigned long long>(brIb1), brRem, fsr, static_cast<unsigned long long>(far));
        gw(A8XX_RBBM_INT_0_MASK, 0u);
        dmaQuiesced = haltGbifVerified();
    } else {
        printf("BALDUR TurnipGpu: RECOVERY (%s cause=%#x) gx_off pwr=%08x fsr=%08x far=%#llx\n",
               gRecoveryReason, gRecoveryCause, pwrSt, fsr, static_cast<unsigned long long>(far));
        dmaQuiesced = true;
    }

    if (!dmaQuiesced) {
        /* Do NOT clear ARB HALT, do NOT wipe records, do NOT rewind/free pages while DMA may be live! */
        const bool iso = walkerFaultAndVerify();
        failIntoLost(iso, "gbif-halt-unconfirmed");
        return;
    }

    if (!recoveryBudgetAllows(GpuNow())) {
        const bool iso = walkerFaultAndVerify();
        failIntoLost(iso, "recovery-window-budget-exceeded");
        return;
    }

    /* DMA is verified halted: safe to wipe preemption records and rewind scheduler. */
    __atomic_store_n(&gDmaStopped, 1u, __ATOMIC_RELEASE);
    gRings.wipe();
    uint32_t replayed = 0;
    (void)gDevice.rewind(true, &replayed);

    /* Hold gHfiLock across GMU reset & HFI queue table rebuild so DCVS cannot race HFI. */
    IOLockLock(gHfiLock);
    gmuOobClear();
    bool ok = startGmuColdLocked(true);
    IOLockUnlock(gHfiLock);

    const char *failReason = "gmu-cold-restart";
    if (ok) {
        if (!verifyGpuSmmuContext()) {
            ok = false;
            failReason = "smmu-observe-failed";
        }
    }
    if (ok && gPrrPhysical) {
        if (programPrrDiscard(gPrrPhysical) != kIOReturnSuccess) {
            ok = false;
            failReason = "prr-reprogram-failed";
        }
    }
    if (ok) {
        if (walkerSettle(nullptr) != kIOReturnSuccess) {
            ok = false;
            failReason = "tlb-settle-failed";
        }
    }
    if (ok) {
        if (!initCpAndHw()) {
            ok = false;
            failReason = "cp-hw-init-failed";
        }
    }
    if (ok) {
        BaldurA840ClockPair clocks{};
        if (pairBootClocks(&clocks) != kIOReturnSuccess) {
            ok = false;
            failReason = "clock-pair-failed";
        } else {
            gDevice.setClock(clocks.gpu, clocks.cpu);
        }
    }

    if (!ok) {
        const bool iso = walkerFaultAndVerify();
        failIntoLost(iso, failReason);
        return;
    }

    /* Recovery succeeded: reset IRQ storm counters and reopen scheduling/IRQ only after completion. */
    __atomic_fetch_add(&gRecoveryCount, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&gDmaStopped, 0u, __ATOMIC_RELEASE);
    gIrqEmptyRun = 0u;
    gIrqNoProgRun = 0u;
    gIrqNoProgStart = 0u;
    gIrqLastProgress = gRings.completedSum();
    __atomic_store_n(&gIrqStormActive, 0u, __ATOMIC_RELEASE);
    gDevice.halt(false);
    __atomic_store_n(&gRecovering, 0u, __ATOMIC_RELEASE);
    thread_wakeup(&gRecoverWaitChan);
    IOLockUnlock(gRecoverLock);

    if (gIrqRequested && gIrqEnableFn) {
        const uint32_t stale = gr(A8XX_RBBM_INT_0_STATUS);
        if (stale) {
            gw(A8XX_RBBM_INT_CLEAR_CMD, stale);
        }
        gIrqEnableFn();
    }
    gDevice.retired();
}

void retireCallFn(void *, void *)
{
    __atomic_fetch_add(&gRetireActive, 1u, __ATOMIC_ACQ_REL);
    if (!__atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE) && !__atomic_load_n(&gLost, __ATOMIC_ACQUIRE)) {
        gDevice.retired();
    }
    __atomic_fetch_sub(&gRetireActive, 1u, __ATOMIC_ACQ_REL);
}

/* ---- GpuPower callbacks ------------------------------------------------------------ */
IOReturn powerAcquire(void *)
{
    if (__atomic_load_n(&gLost, __ATOMIC_ACQUIRE)) {
        return kIOReturnNotResponding;
    }
    if (__atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE)) {
        return kIOReturnBusy;
    }
    __atomic_fetch_add(&gHolders, 1u, __ATOMIC_ACQ_REL);
    if (__atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE) || __atomic_load_n(&gLost, __ATOMIC_ACQUIRE)) {
        __atomic_fetch_sub(&gHolders, 1u, __ATOMIC_ACQ_REL);
        return kIOReturnBusy;
    }
    return kIOReturnSuccess;
}

void powerRelease(void *)
{
    __atomic_fetch_sub(&gHolders, 1u, __ATOMIC_ACQ_REL);
}

bool powerAwake(void *)
{
    return !__atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE) && !__atomic_load_n(&gLost, __ATOMIC_ACQUIRE);
}

void powerPlaced(void *)
{
    __atomic_store_n(&gDcvsKick, 1u, __ATOMIC_RELEASE);
}

bool powerPolled(void *)
{
    return __atomic_load_n(&gPolling, __ATOMIC_ACQUIRE) != 0u;
}

void powerRingFailed(void *)
{
    triggerRecovery("ring-failed", gRings.current());
}

void powerLost(void *)
{
    __atomic_store_n(&gLost, 1u, __ATOMIC_RELEASE);
    thread_wakeup(&gRecoverWaitChan);
}

/* ---- DCVS + SMMU fault poll + hang watchdog + 1s GpuDevice::tick() thread ---------- */
uint64_t gmuBusyTicks(void)
{
    const uint32_t hi = gmuRd(A8XX_GMU_POWER_COUNTER_XO0_H);
    uint32_t lo = gmuRd(A8XX_GMU_POWER_COUNTER_XO0_L);
    const uint32_t hi2 = gmuRd(A8XX_GMU_POWER_COUNTER_XO0_H);
    if (hi2 != hi) {
        lo = gmuRd(A8XX_GMU_POWER_COUNTER_XO0_L);
    }
    return (uint64_t(hi2) << 32) | lo;
}

uint32_t oppLevelForHz(uint64_t hz, uint32_t top)
{
    uint32_t l = 1u;
    while (l < top && kGpuOpps[l - 1u].hz < hz) {
        ++l;
    }
    return l;
}

// BEGIN_BALDUR_A840_BOOST_HELPER
constexpr uint32_t kDefaultInputBoostFloorMHz = 850u;

inline uint64_t clampGpuInputBoostFloorHz(uint32_t mhz, uint32_t top)
{
    const uint32_t effTop = (top < 1u) ? 1u : (top >= kNGpu ? (kNGpu - 1u) : top);
    const uint64_t minHz = kGpuOpps[0].hz;
    const uint64_t maxHz = kGpuOpps[effTop - 1u].hz;
    const uint64_t wantHz = uint64_t(mhz) * 1000000ull;
    if (wantHz < minHz) return minHz;
    if (wantHz > maxHz) return maxHz;
    return wantHz;
}
// END_BALDUR_A840_BOOST_HELPER

void checkSmmuFaults(void)
{
    const uint32_t fsr = mmioRd(gSmmuVa, gGpuCbOff + A840_SMMU_CB_FSR);
    if ((fsr & A840_SMMU_FSR_FAULT_MASK) == 0u) {
        gLastFaultFsr = fsr;
        return;
    }
    const uint32_t farLo = mmioRd(gSmmuVa, gGpuCbOff + A840_SMMU_CB_FAR);
    const uint32_t farHi = mmioRd(gSmmuVa, gGpuCbOff + A840_SMMU_CB_FAR_HI);
    const uint64_t far = (uint64_t(farHi) << 32) | farLo;
    mmioWr(gSmmuVa, gGpuCbOff + A840_SMMU_CB_FSR, fsr);

    __atomic_fetch_add(&gFaultTotalCount, 1u, __ATOMIC_RELAXED);
    const uint64_t now = GpuNow();
    if (gFaultBurstCount == 0u || GpuAbsToNs(now - gFaultBurstStart) > 200000000ull) {
        gFaultBurstStart = now;
        gFaultBurstCount = 1u;
    } else {
        ++gFaultBurstCount;
    }
    if (fsr != gLastFaultFsr || far != gLastFaultFar) {
        gLastFaultFsr = fsr;
        gLastFaultFar = far;
        gDevice.faulted(far);
    }
    /* Trigger recovery on sustained SMMU fault storms instead of logging indefinitely (P1-02). */
    if (gFaultBurstCount >= 16u) {
        gFaultBurstCount = 0u;
        printf("BALDUR TurnipGpu: sustained SMMU fault storm (total=%llu fsr=%08x far=%#llx)\n",
               static_cast<unsigned long long>(gFaultTotalCount), fsr, static_cast<unsigned long long>(far));
        triggerRecovery("smmu-fault-storm", fsr);
    }
}

void serviceThread(void *, wait_result_t)
{
    uint32_t fixedPerf = 0u;
    const bool fixed = PE_parse_boot_argn("baldur-a840-perf", &fixedPerf, sizeof(fixedPerf)) != 0;
    uint32_t top = kNGpu - 1u;
    (void)PE_parse_boot_argn("baldur-a840-perf-max", &top, sizeof(top));
    if (top < 1u) top = 1u;
    if (top >= kNGpu) top = kNGpu - 1u;
    uint32_t boostFloorMHz = kDefaultInputBoostFloorMHz;
    (void)PE_parse_boot_argn("baldur-a840-boost-mhz", &boostFloorMHz, sizeof(boostFloorMHz));
    const uint64_t inputBoostFloorHz = clampGpuInputBoostFloorHz(boostFloorMHz, top);
    const uint32_t inputBoostOpp = oppLevelForHz(inputBoostFloorHz, top);
    printf("BALDUR TurnipGpu: DCVS ready (fixed=%u top=%u/%uMHz boost_floor=%uMHz->opp%u/%uMHz)\n",
           fixed ? 1u : 0u, top, kGpuOpps[top - 1u].hz / 1000000u,
           static_cast<uint32_t>(inputBoostFloorHz / 1000000ull),
           inputBoostOpp, kGpuOpps[inputBoostOpp - 1u].hz / 1000000u);
    uint32_t hangMs = 2000u;
    (void)PE_parse_boot_argn("baldur-turnip-hang-ms", &hangMs, sizeof(hangMs));
    if (hangMs < 50u) hangMs = 50u;
    if (hangMs > 15000u) hangMs = 15000u;

    gmuWr(A8XX_GMU_AO_GPU_CX_BUSY_MASK, 0xff000000u);
    gmuWr(A8XX_GMU_POWER_COUNTER_SELECT_XO0, (gmuRd(A8XX_GMU_POWER_COUNTER_SELECT_XO0) & ~0xffu) | (1u << 5));
    gmuWr(A8XX_GMU_POWER_COUNTER_ENABLE, 1u);

    uint32_t cur = gInitialPerf;
    uint64_t lastBusy = gmuBusyTicks();
    uint64_t lastT = mach_absolute_time();
    uint64_t lastTickT = lastT;
    uint64_t idleSince = lastT;
    uint64_t lastProgressAt = lastT;
    uint32_t lastProgressSum = gRings.completedSum();
    uint64_t runNs = 0, boostUntil = 0, boostHz = 0;
    uint32_t down = 0, hold = 0;
    bool deepIdle = false;

    for (;;) {
        const bool prePolling = __atomic_load_n(&gPolling, __ATOMIC_ACQUIRE) != 0u;
        const bool prePending = (gRings.submitted() != gRings.retired());
        const uint32_t sleepMs = (prePolling && prePending) ? 2u : (deepIdle ? 80u : 16u);
        uint64_t deadline = 0;
        clock_interval_to_deadline(sleepMs, NSEC_PER_MSEC, &deadline);
        (void)assert_wait_deadline(&gDcvsChan, THREAD_UNINT, deadline);
        thread_block(THREAD_CONTINUE_NULL);

        /* Re-sample recovery/lost/polling AFTER waking (never reuse pre-sleep snapshot, P0-11). */
        const bool lost = __atomic_load_n(&gLost, __ATOMIC_ACQUIRE) != 0u;
        if (lost) {
            continue;
        }
        const bool recovering = __atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE) != 0u;
        const bool polling = __atomic_load_n(&gPolling, __ATOMIC_ACQUIRE) != 0u;
        const uint64_t t = mach_absolute_time();

        if (!recovering) {
            if (polling) {
                gDevice.completed();
                gDevice.retired();
            }
            /* Bounded cooldown re-unmask after an IRQ storm (only when IRQ mode is enabled, P1-01). */
            if (__atomic_load_n(&gIrqStormActive, __ATOMIC_ACQUIRE) != 0u &&
                gIrqRequested && gIrqEnableFn && gIrqStormReenables < 5u && t >= gIrqCooldownUntil) {
                ++gIrqStormReenables;
                gIrqEmptyRun = 0u;
                gIrqNoProgRun = 0u;
                gIrqNoProgStart = 0u;
                gIrqLastProgress = gRings.completedSum();
                __atomic_store_n(&gIrqStormActive, 0u, __ATOMIC_RELEASE);
                const uint32_t stale = gr(A8XX_RBBM_INT_0_STATUS);
                if (stale) {
                    gw(A8XX_RBBM_INT_CLEAR_CMD, stale);
                }
                gIrqEnableFn();
            }

            checkSmmuFaults();

            const bool pending = (gRings.submitted() != gRings.retired());
            const uint32_t progSum = gRings.completedSum();
            if (!pending || progSum != lastProgressSum) {
                lastProgressSum = progSum;
                lastProgressAt = t;
            } else if (GpuAbsToNs(t - lastProgressAt) >= uint64_t(hangMs) * 1000000ull) {
                lastProgressAt = t;
                triggerRecovery("fence-stall", gRings.current());
            }

            if (gRings.failed()) {
                triggerRecovery("ring-failed", gRings.current());
            } else if (gRings.overdue(t)) {
                triggerRecovery("switch-timeout", gRings.current());
            }
        } else {
            lastProgressAt = t;
            lastProgressSum = gRings.completedSum();
        }

        uint64_t tickNs = 0;
        absolutetime_to_nanoseconds(t - lastTickT, &tickNs);
        if (tickNs >= 1000000000ull) {
            lastTickT = t;
            gDevice.tick();
            if (!__atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE) &&
                !__atomic_load_n(&gLost, __ATOMIC_ACQUIRE) &&
                (gmuRd(A8XX_GMUCX_GFX_PWR_CLK_STATUS) & 3u) == 0u) {
                IOLockLock(gApertureLock);
                if (!__atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE) &&
                    !__atomic_load_n(&gLost, __ATOMIC_ACQUIRE) &&
                    (gmuRd(A8XX_GMUCX_GFX_PWR_CLK_STATUS) & 3u) == 0u) {
                    captureDiagSnapshotApertureLocked(&gLiveSnap);
                }
                IOLockUnlock(gApertureLock);
            }
        }

        if (fixed || __atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE) != 0u) {
            lastT = t;
            continue;
        }

        const uint64_t busy = gmuBusyTicks();
        uint64_t ns = 0, nowNs = 0;
        absolutetime_to_nanoseconds(t - lastT, &ns);
        absolutetime_to_nanoseconds(t, &nowNs);
        const uint64_t busyDeltaNs = (busy - lastBusy) * 625ull / 12ull;
        const uint64_t busyNs = busyDeltaNs < ns ? busyDeltaNs : ns;
        lastBusy = busy;
        lastT = t;
        if (!ns) {
            continue;
        }
        if (baldur_gpu_activity_notify) {
            const uint32_t pct = static_cast<uint32_t>((busyNs * 100ull) / ns);
            if (pct >= 25u) {
                baldur_gpu_activity_notify(pct);
            }
        }
        if (__atomic_exchange_n(&gDcvsKick, 0u, __ATOMIC_ACQ_REL)) {
            uint32_t boostMs = __atomic_exchange_n(&gInputBoostMs, 0u, __ATOMIC_ACQ_REL);
            if (boostMs < 50u) boostMs = 50u;
            if (boostMs > 200u) boostMs = 200u;
            const uint64_t twoX = 2ull * kGpuOpps[cur - 1u].hz;
            boostHz = twoX > inputBoostFloorHz ? twoX : inputBoostFloorHz;
            const uint64_t candUntil = nowNs + uint64_t(boostMs) * 1000000ull;
            if (candUntil > boostUntil) {
                boostUntil = candUntil;
            }
        }
        const uint32_t floorLvl = (nowNs < boostUntil) ? oppLevelForHz(boostHz, top) : 1u;
        const uint64_t need = (busyNs * kGpuOpps[cur - 1u].hz * 2ull) / ns;
        runNs = (busyNs * 100ull >= ns * 95ull) ? (runNs + ns) : 0u;
        const bool pendingNow = (gRings.submitted() != gRings.retired());
        const bool active = (busyNs > 0u) || pendingNow;
        uint32_t want = cur;
        if (busyNs * 100ull > ns * 85ull || runNs >= 50000000ull) {
            want = top;
        } else if (oppLevelForHz(need * 11ull / 10ull, top) > cur) {
            want = oppLevelForHz(need * 11ull / 10ull, top);
        } else if (active) {
            if (cur > 1u && need * 10ull <= uint64_t(kGpuOpps[cur - 2u].hz) * 8ull) {
                if (++down >= 4u + hold) {
                    want = cur - 1u;
                }
            } else {
                down = 0u;
            }
        } else {
            uint64_t idleNs = 0;
            absolutetime_to_nanoseconds(t - idleSince, &idleNs);
            if (idleNs >= 80000000ull && cur != 1u) {
                want = 1u;
            }
            deepIdle = (idleNs >= 200000000ull && nowNs >= boostUntil);
        }
        if (active) {
            idleSince = t;
            deepIdle = false;
        }
        if (want < floorLvl) want = floorLvl;
        const uint32_t tcap = __atomic_load_n(&baldur_a840_thermal_top, __ATOMIC_RELAXED);
        if (tcap && want > tcap) want = tcap;
        const uint32_t bcap = __atomic_load_n(&baldur_a840_body_top, __ATOMIC_RELAXED);
        if (bcap && want > bcap) want = bcap;
        if (want != cur) {
            uint32_t vote[4] = {0u, 1u, want, kGpuOppBw[want - 1u]};
            if (hfiSend(kHfiH2fGxBwPerfVote, vote, 4u)) {
                hold = (want > cur) ? 1u : 0u;
                cur = want;
            }
            down = 0u;
        }
    }
}

} // namespace

/* ---- Public C / C++ entry points --------------------------------------------------- */

extern "C" int baldur_turnip_hw_bringup(void)
{
    static uint32_t bringupState = 0u; /* 0 = idle, 1 = running, 2 = ready, 3 = failed */
    uint32_t st = __atomic_load_n(&bringupState, __ATOMIC_ACQUIRE);
    if (st == 2u) {
        return 1;
    }
    if (st == 3u) {
        return 0;
    }
    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&bringupState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return baldur_a840_ready();
    }

    gScmLock = IOLockAlloc();
    gTlbLock = IOLockAlloc();
    gRecoverLock = IOLockAlloc();
    gHfiLock = IOLockAlloc();
    gApertureLock = IOLockAlloc();
    gDiagLock = IOLockAlloc();
    gFenceLock = IOSimpleLockAlloc();
    gRetireCall = GpuCallAllocate(retireCallFn, nullptr);
    gRecoverCall = GpuCallAllocate(recoverCallFn, nullptr);
    if (!gScmLock || !gTlbLock || !gRecoverLock || !gHfiLock ||
        !gApertureLock || !gDiagLock || !gFenceLock || !gRetireCall || !gRecoverCall) {
        __atomic_store_n(&bringupState, 3u, __ATOMIC_RELEASE);
        return 0;
    }
    gFenceTracker.reset();

    uint32_t preemptArg = 1u;
    (void)PE_parse_boot_argn("baldur-turnip-preempt", &preemptArg, sizeof(preemptArg));
    gSingleRing = (preemptArg == 0u);
    registerTurnipGpuSysctl();

    uint32_t perf = 3u, bwi = 2u;
    (void)PE_parse_boot_argn("baldur-a840-perf", &perf, sizeof(perf));
    (void)PE_parse_boot_argn("baldur-a840-bw", &bwi, sizeof(bwi));
    if (perf < 1u) perf = 1u;
    if (perf >= kNGpu) perf = kNGpu - 1u;
    if (bwi < 1u) bwi = 1u;
    if (bwi >= kNBw) bwi = kNBw - 1u;
    gInitialPerf = perf;
    gInitialBw = bwi;

    if (!initPowerAndClocks() ||
        !initSmmuBase() ||
        !initGmuSmmu() ||
        !startGmuCold(false) ||
        !readAndValidateCxMiscPostOob() ||
        !initGpuSpaceAndSmmu() ||
        !initKernelGpuObjectsAndRings() ||
        !initCpAndHw()) {
        __atomic_store_n(&bringupState, 3u, __ATOMIC_RELEASE);
        return 0;
    }

    gCoherent = probeHardwareCoherency();
    if (!gCoherent) {
        printf("BALDUR TurnipGpu: refusing to publish device with unproven HW IO-coherence\n");
        __atomic_store_n(&bringupState, 3u, __ATOMIC_RELEASE);
        return 0;
    }
    if (pairBootClocks(&gBootClocks) != kIOReturnSuccess) {
        printf("BALDUR TurnipGpu: initial CP clock pair timed out; refusing to publish device\n");
        __atomic_store_n(&bringupState, 3u, __ATOMIC_RELEASE);
        return 0;
    }

    __atomic_store_n(&gHwReady, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&bringupState, 2u, __ATOMIC_RELEASE);
    printf("BALDUR TurnipGpu: Adreno 840v2 ready (chip=%#x, cores=%u, coherent=%u, zap=%u, oas=%u)\n",
           gChipId, gCores, gCoherent ? 1u : 0u, gZapOk ? 1u : 0u, gOutputBits);
    return 1;
}

extern "C" IOReturn baldur_turnip_publish_and_start(IOService *service)
{
    if (!service || !baldur_a840_ready()) {
        return kIOReturnNotReady;
    }
    uint32_t rtArg = 0u;
    (void)PE_parse_boot_argn("baldur-turnip-rt", &rtArg, sizeof(rtArg));
    const bool rtEnabled = (rtArg != 0u) && gSwFuseValid && ((gSwFuse & A8XX_CX_MISC_SW_FUSE_RAYTRACING) != 0u);

    uint64_t budgetBytes = (max_mem ? max_mem / 2ull : (uint64_t(4) << 30));
    if (budgetBytes < (uint64_t(2) << 30)) budgetBytes = uint64_t(2) << 30;
    if (budgetBytes > (uint64_t(8) << 30)) budgetBytes = uint64_t(8) << 30;
    uint32_t budgetMb = 0u;
    if (PE_parse_boot_argn("baldur-turnip-budget-mb", &budgetMb, sizeof(budgetMb)) && budgetMb >= 512u) {
        budgetBytes = uint64_t(budgetMb) << 20;
    }

    GpuInfo info{};
    info.chip_id = gChipId;
    info.flags = (gCoherent ? uint32_t(GpuInfoCached) : 0u) | (rtEnabled ? uint32_t(GpuInfoRayTracing) : 0u);
    info.gmem_base = A840_GMEM_BASE;
    info.gmem_bytes = A840_GMEM_BYTES;
    info.uche_trap_base = A840_UCHE_TRAP_BASE;
    info.highest_bank_bit = A840_HIGHEST_BANK_BIT;
    info.ubwc_swizzle = A840_UBWC_SWIZZLE;
    info.ubwc_version = A840_UBWC_VERSION;
    info.macrotile_mode = A840_MACROTILE_MODE;
    info.cores = gCores;
    info.max_bo_bytes = GpuMemoryMaxBytes;
    info.budget_bytes = budgetBytes;

    GpuDeviceConfig config{};
    config.rings = &gRings;
    config.space = &gSpace;
    config.power = {nullptr, powerAcquire, powerRelease, powerAwake, powerPlaced, powerPolled, powerRingFailed, logLine, powerLost};
    config.info = info;
    config.output_bits = gOutputBits;
    config.render_reserve = uint64_t(256) << 20;

    const IOReturn rc = GpuStart(&gDevice, service, config);
    if (rc != kIOReturnSuccess) {
        return rc;
    }
    if (gBootClocks.gpu) {
        gDevice.setClock(gBootClocks.gpu, gBootClocks.cpu);
    }

    thread_t thr = nullptr;
    if (kernel_thread_start(serviceThread, nullptr, &thr) != KERN_SUCCESS) {
        printf("BALDUR TurnipGpu: failed to start DCVS/watchdog service thread; aborting publish\n");
        GpuStop(&gDevice);
        return kIOReturnNoMemory;
    }
    thread_deallocate(thr);
    printf("BALDUR TurnipGpu: GpuDevice started (budget=%llu MiB, flags=%#x, rt_fuse=%u)\n",
           static_cast<unsigned long long>(budgetBytes >> 20), info.flags,
           (gSwFuseValid && (gSwFuse & A8XX_CX_MISC_SW_FUSE_RAYTRACING)) ? 1u : 0u);
    return kIOReturnSuccess;
}

extern "C" void baldur_turnip_unpublish_and_stop(void)
{
    GpuStop(&gDevice);
    __atomic_store_n(&gHwReady, 0u, __ATOMIC_RELEASE);
}

extern "C" int baldur_turnip_hw_irq(void)
{
    __atomic_fetch_add(&gIrqActive, 1u, __ATOMIC_ACQ_REL);
    int maskSpi = 0;

    /* Never touch GX registers when recovering, lost, or GX is powered off. */
    if (__atomic_load_n(&gLost, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE) ||
        (gmuRd(A8XX_GMUCX_GFX_PWR_CLK_STATUS) & 3u) != 0u) {
        __atomic_fetch_sub(&gIrqActive, 1u, __ATOMIC_ACQ_REL);
        return 1;
    }

    const uint32_t st = gr(A8XX_RBBM_INT_0_STATUS);
    const uint32_t prog = gRings.completedSum();
    const uint64_t now = GpuNow();
    __atomic_fetch_add(&gIrqCount, 1u, __ATOMIC_RELAXED);

    if (st != 0u) {
        if (st & A8XX_RBBM_INT_0_CP_CACHE_FLUSH_TS) __atomic_fetch_add(&gIrqIntCacheFlush, 1u, __ATOMIC_RELAXED);
        if (st & A8XX_RBBM_INT_0_CP_SW)             __atomic_fetch_add(&gIrqIntCpSw, 1u, __ATOMIC_RELAXED);
        if (st & A8XX_RBBM_INT_0_CP_HW_ERROR)       __atomic_fetch_add(&gIrqIntCpHwErr, 1u, __ATOMIC_RELAXED);
        if (st & A8XX_RBBM_INT_0_HANG_DETECT)       __atomic_fetch_add(&gIrqIntHang, 1u, __ATOMIC_RELAXED);
        if (st & A8XX_RBBM_INT_0_CP_AHB_ERROR)      __atomic_fetch_add(&gIrqIntAhbErr, 1u, __ATOMIC_RELAXED);
        if (st & A8XX_RBBM_INT_0_UCHE_OOB_ACCESS)   __atomic_fetch_add(&gIrqIntUcheOob, 1u, __ATOMIC_RELAXED);
        if (st & A8XX_RBBM_INT_0_UCHE_TRAP_INTR)    __atomic_fetch_add(&gIrqIntUcheTrap, 1u, __ATOMIC_RELAXED);
        if (st & A8XX_RBBM_INT_0_TSBWRITEERROR)     __atomic_fetch_add(&gIrqIntTsbErr, 1u, __ATOMIC_RELAXED);
        if (st & A8XX_RBBM_INT_0_SWFUSEVIOLATION)   __atomic_fetch_add(&gIrqIntSwFuse, 1u, __ATOMIC_RELAXED);
        constexpr uint32_t kKnownIrqBits =
            A8XX_RBBM_INT_0_CP_CACHE_FLUSH_TS | A8XX_RBBM_INT_0_CP_SW | A8XX_RBBM_INT_0_CP_HW_ERROR |
            A8XX_RBBM_INT_0_HANG_DETECT | A8XX_RBBM_INT_0_CP_AHB_ERROR | A8XX_RBBM_INT_0_UCHE_OOB_ACCESS |
            A8XX_RBBM_INT_0_UCHE_TRAP_INTR | A8XX_RBBM_INT_0_TSBWRITEERROR | A8XX_RBBM_INT_0_SWFUSEVIOLATION;
        if (st & ~kKnownIrqBits)                    __atomic_fetch_add(&gIrqIntOther, 1u, __ATOMIC_RELAXED);
        gw(A8XX_RBBM_INT_CLEAR_CMD, st);
    }

    /* Handle fatal interrupts FIRST before any storm suppression (P1-01). */
    if (st & A8XX_INT_FATAL) {
        gw(A8XX_RBBM_INT_0_MASK, A8XX_RBBM_INT_0_CP_CACHE_FLUSH_TS);
        triggerRecovery("fatal-irq", st);
        __atomic_fetch_sub(&gIrqActive, 1u, __ATOMIC_ACQ_REL);
        return 1;
    }

    if (st & (A8XX_RBBM_INT_0_CP_CACHE_FLUSH_TS | A8XX_RBBM_INT_0_CP_SW)) {
        gDevice.completed();
        if (gRetireCall) {
            GpuCallEnter(gRetireCall);
        }
    }

    if (st == 0u) {
        gIrqNoProgRun = 0u;
        if (++gIrqEmptyRun >= 64u) {
            gIrqCooldownUntil = now + GpuNsToAbs(2000000000ull);
            __atomic_store_n(&gIrqStormActive, 1u, __ATOMIC_RELEASE);
            maskSpi = 1;
        }
    } else {
        gIrqEmptyRun = 0u;
        if (prog != gIrqLastProgress) {
            /* Real fence progress occurred: never treat healthy fence traffic as a storm. */
            gIrqLastProgress = prog;
            gIrqNoProgRun = 0u;
            gIrqNoProgStart = now;
        } else {
            if (gIrqNoProgRun == 0u || GpuAbsToNs(now - gIrqNoProgStart) > 50000000ull) {
                gIrqNoProgStart = now;
                gIrqNoProgRun = 1u;
            } else if (++gIrqNoProgRun >= 64u) {
                gIrqCooldownUntil = now + GpuNsToAbs(2000000000ull);
                __atomic_store_n(&gIrqStormActive, 1u, __ATOMIC_RELEASE);
                maskSpi = 1;
            }
        }
    }

    __atomic_fetch_sub(&gIrqActive, 1u, __ATOMIC_ACQ_REL);
    return maskSpi;
}

extern "C" void baldur_turnip_hw_irq_attach(void (*enable)(void), bool (*mask)(bool))
{
    gIrqMaskFn = mask;
    int irqOn = 1;
    if (!PE_parse_boot_argn("baldur-turnip-irq", &irqOn, sizeof(irqOn))) {
        (void)PE_parse_boot_argn("baldur-a840-irq", &irqOn, sizeof(irqOn));
    }
    gIrqRequested = (irqOn != 0);
    if (gIrqRequested && enable && baldur_a840_ready()) {
        gIrqEnableFn = enable;
        gIrqLastProgress = gRings.completedSum();
        const uint32_t stale = gr(A8XX_RBBM_INT_0_STATUS);
        if (stale) {
            gw(A8XX_RBBM_INT_CLEAR_CMD, stale);
        }
        enable();
    } else {
        /* Keep gIrqEnableFn null when IRQ is disabled so recovery never re-enables SPI. */
        gIrqEnableFn = nullptr;
        __atomic_store_n(&gPolling, 1u, __ATOMIC_RELEASE);
    }
}

extern "C" void baldur_turnip_hw_irq_set_polling(bool polling)
{
    __atomic_store_n(&gPolling, polling ? 1u : 0u, __ATOMIC_RELEASE);
}

/* ---- Bounded input boost hook (strong definition for BaldurCpuFreq.cpp, P0-03) ----- */
extern "C" void baldur_gpu_input_boost(uint32_t ms)
{
    if (!baldur_a840_ready() ||
        __atomic_load_n(&gLost, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&gRecovering, __ATOMIC_ACQUIRE)) {
        return;
    }
    if (ms == 0u) {
        return;
    }
    if (ms > 200u) {
        ms = 200u;
    }
    uint32_t prev = __atomic_load_n(&gInputBoostMs, __ATOMIC_RELAXED);
    while (ms > prev &&
           !__atomic_compare_exchange_n(&gInputBoostMs, &prev, ms, true, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {
    }
    __atomic_store_n(&gDcvsKick, 1u, __ATOMIC_RELEASE);
    thread_wakeup(&gDcvsChan);
}

/* ---- Display scanout sync & BaldurA840 drop-in C contract -------------------------- */
extern "C" int baldur_gpu_wait_memory(IOMemoryDescriptor *memory, uint64_t timeout_ns)
{
    if (!baldur_a840_ready() || !memory) {
        return -1;
    }
    GpuRun run{};
    const IOReturn st = gDevice.waitSurfaceMemory(memory, GpuDeadlineAfterNs(timeout_ns), &run);
    if (st == kIOReturnNotFound || st == kIOReturnNotReady) {
        return -1;
    }
    if (st == kIOReturnSuccess) {
        return 0;
    }
    return (st == kIOReturnTimeout) ? ETIMEDOUT : EIO;
}

extern "C" int baldur_a840_ready(void)
{
    return __atomic_load_n(&gHwReady, __ATOMIC_ACQUIRE) ? 1 : 0;
}

extern "C" uint32_t baldur_a840_chip_id(void)
{
    return gChipId;
}

extern "C" uint32_t baldur_turnip_gpu_cores(void)
{
    return gCores;
}

extern "C" bool baldur_a840_owned_coherent(void)
{
    return gCoherent;
}

extern "C" uint32_t baldur_a840_issued(void)
{
    return baldur_a840_ready() ? gRings[GpuRings::Desktop].lastSubmitted() : 0u;
}

extern "C" uint32_t baldur_a840_retired(void)
{
    return baldur_a840_ready() ? gRings[GpuRings::Desktop].completed() : 0u;
}

extern "C" int baldur_a840_wait(uint64_t fence, uint64_t timeout_ns)
{
    if (!baldur_a840_ready() || fence == 0u) {
        return 0;
    }
    const uint32_t seq = static_cast<uint32_t>(fence);
    const uint64_t deadline = GpuDeadlineAfterNs(timeout_ns);
    while (static_cast<int32_t>(gRings[GpuRings::Desktop].completed() - seq) < 0) {
        gRings.look();
        if (static_cast<int32_t>(gRings[GpuRings::Desktop].completed() - seq) >= 0) {
            return 0;
        }
        if (GpuNow() >= deadline || __atomic_load_n(&gLost, __ATOMIC_ACQUIRE)) {
            return ETIMEDOUT;
        }
        IODelay(100);
    }
    return 0;
}

extern "C" bool native_adreno_fences(uint32_t *submitted, uint32_t *retired)
{
    if (!baldur_a840_ready() || gRings.failed() || !gFenceLock) {
        return false;
    }
    uint32_t issued = 0u;
    uint32_t ret = 0u;
    const IOInterruptState ints = IOSimpleLockLockDisableInterrupt(gFenceLock);
    uint32_t curSub[BaldurPerRingFenceTracker::kRingCount]{};
    uint32_t curRet[BaldurPerRingFenceTracker::kRingCount]{};
    for (unsigned r = 0u; r < GpuRings::Count; ++r) {
        curRet[r] = gRings[r].completed();
        curSub[r] = gRings[r].lastSubmitted();
    }
    gFenceTracker.query(curSub, curRet, &issued, &ret);
    IOSimpleLockUnlockEnableInterrupt(gFenceLock, ints);
    if (submitted) *submitted = issued;
    if (retired) *retired = ret;
    return true;
}

extern "C" bool native_adreno_fences_detail(uint32_t *submitted, uint32_t *retired, uint32_t *ring_retired)
{
    uint32_t ret = 0u;
    if (!native_adreno_fences(submitted, &ret)) {
        return false;
    }
    if (retired) *retired = ret;
    if (ring_retired) *ring_retired = ret;
    return true;
}
