// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (Lenovo Legion Tab Y700 Gen 5, TB323FU / SM8850P) Novatek NT36536 SPI touchscreen driver.
//
// Hardware facts (M4.5-CONTRACT.md §1.2 + xbl_cfg_3_1116c.dts + sm8850_hw.h):
//   - Bus: QUP4 SE0 (spi19) at 0x01a80000 (0x4000 B), QUP4 wrapper at 0x01ac0000 (0x2000 B)
//   - GCC: 0x00100000 (map 0xb0000), vote 0x52018 bits (0x1f << 22);
//          branch CBCRs {0x23548, 0x2354c, 0x23550, 0x23564, 0xa9004}; SE0 RCG 0xa9014
//   - TLMM: 0x0f100000 (SM8850_TLMM_BASE / xbl_cfg_3_1116c.dts pinctrl@f100000):
//           gpio48 MISO, gpio49 MOSI, gpio50 CLK (pull-down), gpio51 CS (pull-up) -> func 1, 6 mA;
//           gpio158 IRQ -> func 0 input (no pull, auto-detected idle polarity); gpio66 RESET untouched
//   - Panel coordinates: X in 0..19040 -> 0..1903, Y in 0..30400 -> 0..3039, rotated via baldur-rotate
//   - Firmware: pre-cached NGPUADD2 entry "novatek_ts_fw.bin" via baldur_addon_fw_get_cached()
//   - HID: runtime-adopted IOHIDDevice (VID 0x1af4, PID 0x5054) via BaldurHidDevice
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSString.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <stdint.h>
#include <string.h>

#include "BaldurAddonFw.h"
#include "BaldurGeniSpi.h"
#include "BaldurHidDevice.h"
#include "BaldurKbd.h"
#include "BaldurTouchDt2w.h"
#include "BaldurTouchHid.h"

extern "C" bool sm8850_apps_smmu_lock(void);
extern "C" void sm8850_apps_smmu_unlock(void);
extern "C" bool baldur_ext_display_active(void) __attribute__((weak_import));
extern "C" bool baldur_backlight_is_dark(void) __attribute__((weak_import));
extern "C" void baldur_touch_force_enable(void);

SYSCTL_DECL(_kern);

namespace {
volatile uint32_t gTouchRotateDeg = 0u;
volatile uint32_t gTouchDisable = 0u;
volatile uint32_t gTouchAutoMute = 1u;
bool gTouchSysctlReg = false;
struct sysctl_oid gTouchRotateOid;
struct sysctl_oid gTouchDisableOid;
struct sysctl_oid gTouchAutoMuteOid;

static int touchRotateSysctlHandler(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
    (void)oidp;
    (void)arg1;
    (void)arg2;
    int val = (int)__atomic_load_n(&gTouchRotateDeg, __ATOMIC_ACQUIRE);
    const int outErr = SYSCTL_OUT(req, &val, sizeof(val));
    if (outErr || !req->newptr) {
        return outErr;
    }
    if (!kauth_cred_issuser(kauth_cred_get())) {
        return EPERM;
    }
    if (req->newlen != sizeof(int)) {
        return EINVAL;
    }
    int next = 0;
    const int err = SYSCTL_IN(req, &next, sizeof(next));
    if (err) {
        return err;
    }
    if (next != 0 && next != 90 && next != 180 && next != 270) {
        return EINVAL;
    }
    __atomic_store_n(&gTouchRotateDeg, (uint32_t)next, __ATOMIC_RELEASE);
    IOLog("BALDUR Touch: runtime rotation -> %d\n", next);
    return 0;
}

static int touchDisableSysctlHandler(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
    (void)oidp;
    (void)arg1;
    (void)arg2;
    int val = (int)__atomic_load_n(&gTouchDisable, __ATOMIC_ACQUIRE);
    const int outErr = SYSCTL_OUT(req, &val, sizeof(val));
    if (outErr || !req->newptr) {
        return outErr;
    }
    if (!kauth_cred_issuser(kauth_cred_get())) {
        return EPERM;
    }
    if (req->newlen != sizeof(int)) {
        return EINVAL;
    }
    int next = 0;
    const int err = SYSCTL_IN(req, &next, sizeof(next));
    if (err) {
        return err;
    }
    if (next != 0 && next != 1) {
        return EINVAL;
    }
    __atomic_store_n(&gTouchDisable, (uint32_t)next, __ATOMIC_RELEASE);
    IOLog("BALDUR Touch: kern.baldur_touch_disable -> %d\n", next);
    return 0;
}

static int touchAutoMuteSysctlHandler(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
    (void)oidp;
    (void)arg1;
    (void)arg2;
    int val = (int)__atomic_load_n(&gTouchAutoMute, __ATOMIC_ACQUIRE);
    const int outErr = SYSCTL_OUT(req, &val, sizeof(val));
    if (outErr || !req->newptr) {
        return outErr;
    }
    if (!kauth_cred_issuser(kauth_cred_get())) {
        return EPERM;
    }
    if (req->newlen != sizeof(int)) {
        return EINVAL;
    }
    int next = 0;
    const int err = SYSCTL_IN(req, &next, sizeof(next));
    if (err) {
        return err;
    }
    if (next != 0 && next != 1) {
        return EINVAL;
    }
    __atomic_store_n(&gTouchAutoMute, (uint32_t)next, __ATOMIC_RELEASE);
    IOLog("BALDUR Touch: kern.baldur_touch_auto_mute -> %d\n", next);
    return 0;
}
}  // namespace

namespace {

constexpr uint64_t kGccBasePa = 0x00100000ull;
constexpr uint64_t kGccBytes = 0x000b0000ull;
constexpr uint64_t kSe0BasePa = 0x01a80000ull;
constexpr uint64_t kSe0Bytes = 0x4000ull;
constexpr uint64_t kQup4BasePa = 0x01ac0000ull;
constexpr uint64_t kQup4Bytes = 0x2000ull;
// QUP4 GPI DMA (qcom,gpi-dma@1a00000, ee-offset 0x10000, GPII 1 = first HLOS channel):
// per-GPII PA = 0x01a00000 - 0x10000 + 0x20000 + 0x4000 * 1 = 0x01a14000.
constexpr uint32_t kGpiGpii = 1u;
constexpr uint64_t kGpiBasePa = 0x01a00000ull - 0x10000ull + 0x20000ull + 0x4000ull * kGpiGpii;
constexpr uint64_t kGpiBytes = 0x4000ull;
constexpr uint64_t kAppsSmmuPa = 0x15000000ull;
constexpr uint64_t kAppsSmmuBytes = 0x1000ull;
constexpr uint32_t kGpiDmaBytes = 0x6000u;
constexpr uint32_t kGpiEvOff = 0x0000u;
constexpr uint32_t kGpiTxRingOff = 0x1000u;
constexpr uint32_t kGpiRxRingOff = 0x1400u;
constexpr uint32_t kGpiTxbOff = 0x2000u;
constexpr uint32_t kGpiRxbOff = 0x4000u;
constexpr uint32_t kGpiBufMax = 0x2000u;
constexpr uint32_t kGpiRingLen = 64u;
constexpr uint32_t kGpiEvRingLen = 256u;
constexpr uint32_t kGpiCh0 = 0x0000u;
constexpr uint32_t kGpiCh1 = 0x0080u;
constexpr uint32_t kGpiEv = 0x1000u;
constexpr uint32_t kGpiChDb0 = 0x2000u;
constexpr uint32_t kGpiChDb1 = 0x2008u;
constexpr uint32_t kGpiEvDb = 0x2100u;
constexpr uint32_t kGpiGpiiOff = 0x3000u;
constexpr uint32_t kSeDmaTxClr = 0x0c44u;
constexpr uint32_t kSeDmaRxClr = 0x0d44u;
// SM8850P TLMM pin register window starts at 0x0f100000 (0x0f000000 + 0x100000 tile offset;
// verified in sm8850_hw.h, xbl_cfg_3_1116c.dts pinctrl@f100000, and BaldurButtonsDxe).
constexpr uint64_t kTlmmBasePa = 0x0f100000ull;

constexpr uint32_t kGccVoteOff = 0x52018u;
constexpr uint32_t kGccVoteBits = 0x1fu << 22;
constexpr uint32_t kBranchCbcrs[5] = {0x23548u, 0x2354cu, 0x23550u, 0x23564u, 0xa9004u};
constexpr uint32_t kSe0RcgOff = 0xa9014u;

constexpr uint32_t kPinMiso = 48u;
constexpr uint32_t kPinMosi = 49u;
constexpr uint32_t kPinClk = 50u;
constexpr uint32_t kPinCs = 51u;
constexpr uint32_t kPinIrq = 158u;

// NT36536 registers & constants
constexpr uint32_t kNvtPointDataLen = 108u;
constexpr uint32_t kNvtChecksumLen = 65u;
constexpr uint32_t kNvtMaxTouches = 10u;
constexpr uint32_t kNvtTouchRecLen = 6u;
constexpr uint32_t kNvtFwChunkLen = 4096u;
constexpr uint32_t kNvtMaxPartitions = 32u;

constexpr uint32_t kNvtEventBuf = 0x130900u;
constexpr uint8_t kNvtEventResetComplete = 0x60u;
constexpr uint8_t kNvtEventFwInfo = 0x78u;
constexpr uint8_t kNvtEventHostCmd = 0x50u;
constexpr uint8_t kNvtResetInit = 0xa0u;
constexpr uint8_t kNvtResetRek = 0xa1u;
constexpr uint8_t kNvtResetMax = 0xafu;

constexpr uint32_t kNvtEngRst = 0x7fff80u;
constexpr uint32_t kNvtChipVerTrim = 0x1fb104u;
constexpr uint32_t kNvtSwRstN8 = 0x1fb43eu;
constexpr uint32_t kNvtBootRdy = 0x1fb50du;
constexpr uint32_t kNvtTxAutoCopyEn = 0x1fc825u;
constexpr uint32_t kNvtEnbCasc = 0x1fb12cu;
constexpr uint32_t kNvtIlmDes = 0x1fcc30u;
constexpr uint32_t kNvtIlmLen = 0x1fcc34u;
constexpr uint32_t kNvtGIlmCrc = 0x1fcc38u;
constexpr uint32_t kNvtDlmDes = 0x1fcc40u;
constexpr uint32_t kNvtDlmLen = 0x1fcc44u;
constexpr uint32_t kNvtGDlmCrc = 0x1fcc48u;

constexpr int32_t kRawMaxX = 19040;
constexpr int32_t kRawMaxY = 30400;

struct NvtPartition {
    uint32_t binAddr;
    uint32_t sramAddr;
    uint32_t size;
    uint32_t crc;
};

struct MmioMap {
    IOMemoryMap *map = nullptr;
    uintptr_t va = 0;
};

uint32_t gTouchStarted = 0;
uint32_t gTouchMode = 2u;
const char *volatile gTouchStep = "uninit";
volatile uint32_t gTouchErr = 0u;
volatile uint32_t gTouchTrim = 0u;
volatile uint64_t gTouchPackets = 0u;
volatile uint64_t gTouchReports = 0u;

MmioMap gGcc, gSe0, gQup4, gGpi, gSmmu;
MmioMap gPinMap[5];  // MISO, MOSI, CLK, CS, IRQ
struct baldur_geni_spi gSpi = {};
bool gUseGpiDma = false;
bool gGpiDead = false;
IOBufferMemoryDescriptor *gGpiDmaDesc = nullptr;
uintptr_t gGpiDmaVa = 0;
uint64_t gGpiDmaPa = 0;
uint32_t gGpiWp[2] = {0, 0};
uint32_t gGpiEvRp = 0;
uint32_t gGpiDfsLevel = 0;
uint32_t gGpiClkDiv = 2u;
uint8_t *gFwBuf = nullptr;
uint8_t gTxSmall[kNvtPointDataLen + 4u];
uint8_t gRxSmall[kNvtPointDataLen + 4u];
uint8_t gPointData[kNvtPointDataLen + 1u];

// Opt-in NT36536 DT2W over s2idle PDC (boot-arg baldur-dt2w=1, default 0).
// Trivially zero-initialized POD state (emits zero __mod_init_func constructors).
volatile uint32_t gTouchActive = 0u;
volatile uint32_t gDt2wBootEnabled = 0u;
volatile uint32_t gDt2wReloadNeeded = 0u;
volatile uint32_t gDt2wIrqActiveLevel = 0u;
baldurtouch::Dt2wStateMachine gDt2wState = {};
baldurtouch::Dt2wParkHandshake gDt2wPark = {};
uint8_t gDt2wTxBuf[baldurtouch::kDt2wGestureFrameBytes + 4u];
uint8_t gDt2wRxBuf[baldurtouch::kDt2wGestureFrameBytes + 4u];

inline uint64_t readCounterTicks()
{
    uint64_t v = 0ull;
    __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(v));
    return v;
}

inline uint64_t readCounterHz()
{
    uint64_t hz = 0ull;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
    return hz;
}

inline void sleepSpinUs(unsigned us, uint64_t hz)
{
    const uint64_t ticks = (hz != 0ull) ? ((hz * uint64_t(us)) / 1000000ull) : 19ull;
    const uint64_t wait = (ticks != 0ull) ? ticks : 1ull;
    const uint64_t start = readCounterTicks();
    while ((readCounterTicks() - start) < wait) {
        __asm__ volatile("yield");
    }
}

inline uint32_t rd32(uintptr_t addr)
{
    uint32_t v;
    __asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(addr) : "memory");
    return v;
}

inline void wr32(uintptr_t addr, uint32_t v)
{
    __asm__ volatile("str %w0, [%1]" : : "r"(v), "r"(addr) : "memory");
}

inline void dsb()
{
    __asm__ volatile("dsb sy" ::: "memory");
}

void delayUs(unsigned us);
bool mapMmio(MmioMap &m, uint64_t pa, uint64_t bytes);

void gpiCacheClean(uintptr_t va, size_t len)
{
    uintptr_t p = va & ~uintptr_t(63u);
    const uintptr_t end = va + len;
    for (; p < end; p += 64u) {
        __asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
    }
    dsb();
}

void gpiCacheFlush(uintptr_t va, size_t len)
{
    uintptr_t p = va & ~uintptr_t(63u);
    const uintptr_t end = va + len;
    for (; p < end; p += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    dsb();
}

inline uint32_t gpiState(uint32_t ctxOff)
{
    return (rd32(gGpi.va + ctxOff) >> 20) & 0xfu;
}

bool gpiCmd(uint32_t regOff, uint32_t cmdVal, uint32_t ctxOff, uint32_t wantState)
{
    wr32(gGpi.va + kGpiGpiiOff + regOff, cmdVal);
    dsb();
    for (unsigned i = 0; i < 50000u; ++i) {
        const uint32_t st = gpiState(ctxOff);
        if (st == wantState) {
            wr32(gGpi.va + kGpiGpiiOff + 0xa0u, rd32(gGpi.va + kGpiGpiiOff + 0x90u));
            wr32(gGpi.va + kGpiGpiiOff + 0xa4u, rd32(gGpi.va + kGpiGpiiOff + 0x94u));
            dsb();
            return true;
        }
        if (st == 0xfu) {
            break;
        }
        delayUs(1u);
    }
    gTouchErr = (gpiState(ctxOff) << 24) | (rd32(gGpi.va + kGpiGpiiOff + 0x200u) & 0x00ffffffu);
    IOLog("BALDUR Touch: GPI cmd %#x -> state %u (want %u) errlog=%#x\n",
          cmdVal, gpiState(ctxOff), wantState, rd32(gGpi.va + kGpiGpiiOff + 0x200u));
    return false;
}

// Install APPS SMMU stream matches for QUP4 GPI (SID 0x536) and QUP4 (SID 0x523)
// pointing at the same bypass context bank UFS (SID 0x60) already uses.
bool gpiSmmuSetup()
{
    if (!sm8850_apps_smmu_lock()) {
        gTouchStep = "gpi-smmu-lock";
        return false;
    }
    static const uint16_t kSids[2] = {0x536u, 0x523u};
    const uint32_t cr0 = rd32(gSmmu.va + 0x00u);
    const uint32_t id0 = rd32(gSmmu.va + 0x20u);
    const uint32_t nsmr = id0 & 0xffu;
    const bool exids = ((cr0 >> 3) & 1u) != 0u;
    const uint32_t sidMask = exids ? 0xffffu : 0x7fffu;

    uint32_t ufsS2cr = 0;
    bool foundUfs = false;
    for (uint32_t i = 0; i < nsmr; ++i) {
        const uint32_t smr = rd32(gSmmu.va + 0x800u + 4u * i);
        const uint32_t s2cr = rd32(gSmmu.va + 0xc00u + 4u * i);
        const bool valid = exids ? (((s2cr >> 10) & 1u) != 0u) : ((smr & 0x80000000u) != 0u);
        if (!valid) {
            continue;
        }
        const uint32_t mask = (smr >> 16) & sidMask;
        if (((0x60u ^ smr) & ~mask & sidMask) == 0u) {
            ufsS2cr = s2cr;
            foundUfs = true;
            break;
        }
    }
    if (!foundUfs || ((ufsS2cr >> 16) & 3u) != 0u) {
        gTouchStep = "gpi-smmu-noufs";
        gTouchErr = ufsS2cr;
        sm8850_apps_smmu_unlock();
        IOLog("BALDUR Touch: no UFS SMMU stream match to copy (found=%u s2cr=%#x)\n",
              foundUfs ? 1u : 0u, ufsS2cr);
        return false;
    }

    for (unsigned j = 0; j < 2u; ++j) {
        uint32_t freeIdx = 0xffffffffu;
        bool matched = false;
        for (uint32_t i = 0; i < nsmr; ++i) {
            const uint32_t smr = rd32(gSmmu.va + 0x800u + 4u * i);
            const uint32_t s2cr = rd32(gSmmu.va + 0xc00u + 4u * i);
            const bool valid = exids ? (((s2cr >> 10) & 1u) != 0u) : ((smr & 0x80000000u) != 0u);
            if (!valid) {
                if (freeIdx == 0xffffffffu) {
                    freeIdx = i;
                }
                continue;
            }
            const uint32_t mask = (smr >> 16) & sidMask;
            if (((kSids[j] ^ smr) & ~mask & sidMask) == 0u) {
                matched = true;
                break;
            }
        }
        if (matched) {
            continue;
        }
        if (freeIdx == 0xffffffffu) {
            gTouchStep = "gpi-smmu-full";
            gTouchErr = kSids[j];
            sm8850_apps_smmu_unlock();
            return false;
        }
        if (exids) {
            wr32(gSmmu.va + 0x800u + 4u * freeIdx, kSids[j]);
            dsb();
            wr32(gSmmu.va + 0xc00u + 4u * freeIdx, ufsS2cr | (1u << 10));
        } else {
            wr32(gSmmu.va + 0xc00u + 4u * freeIdx, ufsS2cr);
            dsb();
            wr32(gSmmu.va + 0x800u + 4u * freeIdx, 0x80000000u | kSids[j]);
        }
        dsb();
        IOLog("BALDUR Touch: SMMU SMR %u = sid %#x -> S2CR %#x\n",
              freeIdx, kSids[j], rd32(gSmmu.va + 0xc00u + 4u * freeIdx));
    }
    sm8850_apps_smmu_unlock();
    return true;
}

bool gpiInitRings()
{
    const uint32_t lo = uint32_t(gGpiDmaPa);
    const uint32_t hi = uint32_t(gGpiDmaPa >> 32);

    unsigned failStage = 0u;
    if (!baldurtouch::gpiQuiesceRingsForReset(
            [](uint32_t off) -> uint32_t { return gpiState(off); },
            [](uint32_t regOff, uint32_t cmdVal, uint32_t ctxOff, uint32_t wantState) -> bool {
                return gpiCmd(regOff, cmdVal, ctxOff, wantState);
            },
            kGpiCh0, kGpiCh1, kGpiEv, &failStage)) {
        IOLog("BALDUR Touch: GPI ring stop/reset failed stage=%u (ch0=%u ch1=%u ev=%u) -> refusing to zero DMA\n",
              failStage, gpiState(kGpiCh0), gpiState(kGpiCh1), gpiState(kGpiEv));
        return false;
    }

    bzero(reinterpret_cast<void *>(gGpiDmaVa), kGpiDmaBytes);
    gpiCacheFlush(gGpiDmaVa, kGpiDmaBytes);

    wr32(gGpi.va + kGpiGpiiOff + 0x88u, 0x4fu);
    wr32(gGpi.va + kGpiGpiiOff + 0xb8u, 1u);
    wr32(gGpi.va + kGpiGpiiOff + 0x98u, 3u);
    wr32(gGpi.va + kGpiGpiiOff + 0x9cu, 1u);
    wr32(gGpi.va + kGpiGpiiOff + 0x108u, 1u);
    wr32(gGpi.va + kGpiGpiiOff + 0x120u, 0xfu);
    wr32(gGpi.va + kGpiGpiiOff + 0x188u, 0u);
    wr32(gGpi.va + kGpiGpiiOff + 0x18cu, 0u);
    wr32(gGpi.va + kGpiGpiiOff + 0x400u, 0u);
    wr32(gGpi.va + kGpiGpiiOff + 0x404u, 0u);
    wr32(gGpi.va + kGpiGpiiOff + 0x180u, 1u);
    wr32(gGpi.va + kGpiGpiiOff + 0x200u, 0u);
    dsb();

    if (!gpiCmd(0x10u, 0u, kGpiEv, 1u)) {
        return false;
    }
    wr32(gGpi.va + kGpiEv + 0x00u, 0x10010002u);
    wr32(gGpi.va + kGpiEv + 0x04u, kGpiEvRingLen * 16u);
    wr32(gGpi.va + kGpiEv + 0x08u, lo + kGpiEvOff);
    wr32(gGpi.va + kGpiEv + 0x0cu, hi);
    wr32(gGpi.va + kGpiEvDb + 4u, hi);
    for (uint32_t o = 0x20u; o <= 0x34u; o += 4u) {
        wr32(gGpi.va + kGpiEv + o, 0u);
    }
    gGpiEvRp = 0u;
    dsb();
    wr32(gGpi.va + kGpiEvDb, lo + kGpiEvOff + kGpiEvRingLen * 16u - 16u);
    dsb();

    for (unsigned k = 0; k < 2u; ++k) {
        const uint32_t ch = k ? kGpiCh1 : kGpiCh0;
        const uint32_t chDb = k ? kGpiChDb1 : kGpiChDb0;
        const uint32_t ringOff = k ? kGpiRxRingOff : kGpiTxRingOff;
        if (!gpiCmd(0x08u, k, ch, 1u)) {
            return false;
        }
        wr32(gGpi.va + ch + 0x00u, k ? 0x10000002u : 0x1000000au);
        wr32(gGpi.va + ch + 0x04u, kGpiRingLen * 16u);
        wr32(gGpi.va + ch + 0x08u, lo + ringOff);
        wr32(gGpi.va + ch + 0x0cu, hi);
        wr32(gGpi.va + chDb + 4u, hi);
        // SCRATCH_0: pair channel, protocol 1 (SPI), SE 0.
        wr32(gGpi.va + ch + 0x60u, k ? 0x00000010u : 0x00010010u);
        wr32(gGpi.va + ch + 0x64u, 0u);
        wr32(gGpi.va + ch + 0x68u, 0u);
        wr32(gGpi.va + ch + 0x6cu, 0u);
        wr32(gGpi.va + ch + 0x5cu, 1u);
        dsb();
        gGpiWp[k] = 0u;
    }
    for (unsigned k = 0; k < 2u; ++k) {
        const uint32_t ch = k ? kGpiCh1 : kGpiCh0;
        if (!gpiCmd(0x08u, (1u << 24) | k, ch, 2u)) {
            return false;
        }
    }
    return true;
}

void gpiPushTre(unsigned k, uint32_t d0, uint32_t d1, uint32_t d2, uint32_t d3)
{
    const uint32_t ringOff = k ? kGpiRxRingOff : kGpiTxRingOff;
    const uint32_t off = ringOff + 16u * gGpiWp[k];
    volatile uint32_t *t = reinterpret_cast<volatile uint32_t *>(gGpiDmaVa + off);
    t[0] = d0;
    t[1] = d1;
    t[2] = d2;
    t[3] = d3;
    gpiCacheClean(gGpiDmaVa + off, 16u);
    gGpiWp[k] = (gGpiWp[k] + 1u) % kGpiRingLen;
}

void gpiRingDb(unsigned k)
{
    const uint32_t ringOff = k ? kGpiRxRingOff : kGpiTxRingOff;
    const uint32_t chDb = k ? kGpiChDb1 : kGpiChDb0;
    dsb();
    wr32(gGpi.va + chDb, uint32_t(gGpiDmaPa) + ringOff + 16u * gGpiWp[k]);
    dsb();
}

int gpiWaitDone(uint32_t wantMask)
{
    uint32_t seen = 0u;
    const uint32_t evBaseLo = uint32_t(gGpiDmaPa) + kGpiEvOff;
    for (unsigned us = 0; us < 150000u; ++us) {
        const uint32_t hw = rd32(gGpi.va + kGpiEv + baldurtouch::kGpiEvRpRegOff);
        uint32_t hwIdx = 0u;
        if (!baldurtouch::gpiValidateEvRp(hw, evBaseLo, kGpiEvRingLen, &hwIdx)) {
            gTouchErr = hw;
            IOLog("BALDUR Touch: GPI bad ev rp hw=%#x base=%#x\n", hw, evBaseLo);
            return -5;
        }
        bool bad = false;
        unsigned drained = 0u;
        while (hwIdx != gGpiEvRp && drained < kGpiEvRingLen) {
            ++drained;
            const uint32_t off = kGpiEvOff + 16u * gGpiEvRp;
            gpiCacheFlush(gGpiDmaVa + off, 16u);
            volatile uint32_t *e = reinterpret_cast<volatile uint32_t *>(gGpiDmaVa + off);
            const uint32_t d2 = e[2];
            const uint32_t d3 = e[3];
            gGpiEvRp = (gGpiEvRp + 1u) % kGpiEvRingLen;
            const baldurtouch::GpiEventDecoded ev = baldurtouch::gpiDecodeEvent(d2, d3);
            if (ev.kind == baldurtouch::GpiEventKind::Error) {
                bad = true;
                gTouchErr = (ev.code << 24) | (ev.type << 16) | (ev.ch << 8) | (d2 & 0xffu);
                IOLog("BALDUR Touch: GPI bad event d2=%#x d3=%#x\n", d2, d3);
            } else if (ev.kind == baldurtouch::GpiEventKind::Complete) {
                seen |= (1u << ev.ch);
            }
        }
        wr32(gGpi.va + kGpiEvDb, evBaseLo + 16u * ((gGpiEvRp + kGpiEvRingLen - 1u) % kGpiEvRingLen));
        wr32(gGpi.va + kGpiGpiiOff + 0xc0u, 1u);
        dsb();
        if (bad) {
            return -5;
        }
        if ((seen & wantMask) == wantMask) {
            return 0;
        }
        delayUs(1u);
    }
    gTouchErr = (seen << 24) | (rd32(gGpi.va + kGpiGpiiOff + 0x200u) & 0x00ffffffu);
    return -110;
}

int gpiSpiTransfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (gGpiDead || !len || len > kGpiBufMax) {
        return -22;
    }
    uint8_t *txb = reinterpret_cast<uint8_t *>(gGpiDmaVa + kGpiTxbOff);
    uint8_t *rxb = reinterpret_cast<uint8_t *>(gGpiDmaVa + kGpiRxbOff);
    if (tx) {
        memcpy(txb, tx, len);
    } else {
        memset(txb, 0xff, len);
    }
    gpiCacheClean(gGpiDmaVa + kGpiTxbOff, len);
    if (rx) {
        gpiCacheFlush(gGpiDmaVa + kGpiRxbOff, len);
    }
    const uint32_t lo = uint32_t(gGpiDmaPa);
    const uint32_t hi = uint32_t(gGpiDmaPa >> 32);
    const uint32_t n = uint32_t(len);
    const bool fullDuplex = (rx != nullptr);

    if (fullDuplex) {
        gpiPushTre(1u, lo + kGpiRxbOff, hi, n, 0x00100200u);
    }
    // CONFIG0: 8-bit words (8-4), TX/RX packing, SPI mode 0, DFS level + clock div.
    gpiPushTre(0u, 0x03000004u, 0u, (gGpiDfsLevel << 16) | gGpiClkDiv, 0x00220001u);
    // GO: full duplex (3, link_rx=1) or TX-only (1, link_rx=0), chain=1.
    gpiPushTre(0u, fullDuplex ? 3u : 1u, 0u, fullDuplex ? n : 0u,
               fullDuplex ? 0x00200801u : 0x00200001u);
    gpiPushTre(0u, lo + kGpiTxbOff, hi, n, 0x00100200u);

    if (fullDuplex) {
        gpiRingDb(1u);
    }
    gpiRingDb(0u);

    const int rc = gpiWaitDone(fullDuplex ? 3u : 1u);
    if (rc) {
        static unsigned gpiFails = 0u;
        if (gpiFails++ < 8u) {
            IOLog("BALDUR Touch: GPI SPI xfer failed rc=%d n=%u fd=%u ch0=%#x ch1=%#x err=%#x\n",
                  rc, n, fullDuplex ? 1u : 0u, rd32(gGpi.va + kGpiCh0), rd32(gGpi.va + kGpiCh1),
                  rd32(gGpi.va + kGpiGpiiOff + 0x200u));
        }
        if (!gpiInitRings()) {
            gGpiDead = true;
        }
        return rc;
    }
    if (fullDuplex) {
        gpiCacheFlush(gGpiDmaVa + kGpiRxbOff, len);
        memcpy(rx, rxb, len);
    }
    return 0;
}

bool setupGpiDma(uint32_t dfsLevel, uint32_t seHz)
{
    // Configure SE0 for GENI_GPI_DMA mode (matches Linux geni_se_select_mode(GENI_GPI_DMA)).
    wr32(gSe0.va + BALDUR_SE_GSI_EVENT_EN, 0u);
    wr32(gSe0.va + BALDUR_SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
    wr32(gSe0.va + BALDUR_SE_GENI_S_IRQ_CLEAR, 0xffffffffu);
    wr32(gSe0.va + kSeDmaTxClr, 0xffffffffu);
    wr32(gSe0.va + kSeDmaRxClr, 0xffffffffu);
    wr32(gSe0.va + BALDUR_GENI_CGC_CTRL, rd32(gSe0.va + BALDUR_GENI_CGC_CTRL) | 0x7fu);
    wr32(gSe0.va + BALDUR_SE_DMA_GENERAL_CFG, rd32(gSe0.va + BALDUR_SE_DMA_GENERAL_CFG) | 0xfu);
    wr32(gSe0.va + BALDUR_GENI_OUTPUT_CTRL, 0x7fu);
    wr32(gSe0.va + BALDUR_GENI_FORCE_DEFAULT_REG, 1u);
    wr32(gSe0.va + BALDUR_SE_IRQ_EN, 0u);
    wr32(gSe0.va + BALDUR_SE_GENI_M_IRQ_EN,
         rd32(gSe0.va + BALDUR_SE_GENI_M_IRQ_EN) & ~((1u << 0) | (1u << 26) | (1u << 27) | (1u << 30)));
    wr32(gSe0.va + BALDUR_SE_GENI_S_IRQ_EN, rd32(gSe0.va + BALDUR_SE_GENI_S_IRQ_EN) & ~1u);
    wr32(gSe0.va + BALDUR_SE_GENI_DMA_MODE_EN, 1u);
    wr32(gSe0.va + BALDUR_SE_GSI_EVENT_EN, rd32(gSe0.va + BALDUR_SE_GSI_EVENT_EN) | 0xfu);
    dsb();

    if (!mapMmio(gSmmu, kAppsSmmuPa, kAppsSmmuBytes) ||
        !mapMmio(gGpi, kGpiBasePa, kGpiBytes)) {
        gTouchStep = "gpi-map-fail";
        return false;
    }
    if (!gpiSmmuSetup()) {
        return false;
    }

    gGpiDmaDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) |
            static_cast<IOOptionBits>(kIOMemoryMapperNone) |
            static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        static_cast<mach_vm_size_t>(kGpiDmaBytes),
        ((1ull << 36) - 1ull) & ~4095ull);
    if (!gGpiDmaDesc) {
        gTouchStep = "gpi-dma-alloc";
        return false;
    }
    if (gGpiDmaDesc->prepare() != kIOReturnSuccess) {
        gTouchStep = "gpi-dma-prep";
        return false;
    }
    IOByteCount segLen = 0, tailLen = 0;
    const addr64_t firstPa = gGpiDmaDesc->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    const addr64_t lastPa = gGpiDmaDesc->getPhysicalSegment(
        static_cast<IOByteCount>(kGpiDmaBytes - 4096u), &tailLen, kIOMemoryMapperNone);
    gGpiDmaPa = static_cast<uint64_t>(firstPa);
    gGpiDmaVa = uintptr_t(gGpiDmaDesc->getBytesNoCopy());
    if (!gGpiDmaPa || (gGpiDmaPa & 4095ull) || !gGpiDmaVa ||
        lastPa != firstPa + kGpiDmaBytes - 4096u ||
        gGpiDmaPa + kGpiDmaBytes > (1ull << 36)) {
        gTouchStep = "gpi-dma-range";
        gTouchErr = uint32_t(gGpiDmaPa >> 20);
        IOLog("BALDUR Touch: GPI DMA bad range first=%#llx last=%#llx seg=%llu\n",
              (unsigned long long)firstPa, (unsigned long long)lastPa, (unsigned long long)segLen);
        return false;
    }

    gGpiDfsLevel = dfsLevel & 7u;
    uint32_t div = (seHz + 9600000u - 1u) / 9600000u;
    if (div < 1u) div = 1u;
    if (div > 0xfffu) div = 0xfffu;
    gGpiClkDiv = div;

    if (!gpiInitRings()) {
        gTouchStep = "gpi-ring-fail";
        return false;
    }
    gUseGpiDma = true;
    IOLog("BALDUR Touch: QUP4 SE0 GPI DMA active (GPII=%u dma=%#llx dfs=%u div=%u ~%u kHz)\n",
          kGpiGpii, (unsigned long long)gGpiDmaPa, gGpiDfsLevel, gGpiClkDiv,
          (seHz / gGpiClkDiv) / 1000u);
    return true;
}

int touchSpiTransfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (gUseGpiDma) {
        return gpiSpiTransfer(tx, rx, len);
    }
    return baldur_geni_spi_transfer(&gSpi, tx, rx, len, 0u);
}

// Primary-IRQ / sleepBootWait-safe polled SPI transfer: zero IOLog, zero locks, zero alloc.
// Shares the same GPI Event Ring RP (+0x10) and bounds/event validator as normal mode,
// bounded by a caller-supplied wall-clock deadline (total TX+RX <= 20 ms).
int touchSpiTransferQuiet(const uint8_t *tx, uint8_t *rx, size_t len,
                          uint64_t deadlineTicks, uint64_t counterHz)
{
    if (!baldurtouch::dt2wSleepTransferAllowed(gUseGpiDma)) {
        return -5;  // -EIO: FIFO mode lacks 20 ms deadline; never fall back to baldur_geni_spi_transfer
    }
    if (gGpiDead || gDt2wState.needsRingReset() || !len || len > kGpiBufMax ||
        !gGpiDmaVa || !gGpiDmaPa || !gGpi.va ||
        (gGpiDmaPa & 4095ull) != 0ull || (gGpiDmaVa + kGpiDmaBytes) < gGpiDmaVa ||
        gGpiEvRp >= kGpiEvRingLen || gGpiWp[0] >= kGpiRingLen || gGpiWp[1] >= kGpiRingLen) {
        return -22;
    }
    if (readCounterTicks() >= deadlineTicks) {
        return -110;
    }
    const uint32_t evBaseLo = uint32_t(gGpiDmaPa) + kGpiEvOff;
    if (evBaseLo > UINT32_MAX - baldurtouch::kGpiTreBytes * kGpiEvRingLen) {
        return -22;
    }

    uint8_t *txb = reinterpret_cast<uint8_t *>(gGpiDmaVa + kGpiTxbOff);
    uint8_t *rxb = reinterpret_cast<uint8_t *>(gGpiDmaVa + kGpiRxbOff);
    if (tx) {
        memcpy(txb, tx, len);
    } else {
        memset(txb, 0xff, len);
    }
    gpiCacheClean(gGpiDmaVa + kGpiTxbOff, len);
    if (rx) {
        gpiCacheFlush(gGpiDmaVa + kGpiRxbOff, len);
    }
    const uint32_t lo = uint32_t(gGpiDmaPa);
    const uint32_t hi = uint32_t(gGpiDmaPa >> 32);
    const uint32_t n = uint32_t(len);
    const bool fullDuplex = (rx != nullptr);
    if (fullDuplex) {
        gpiPushTre(1u, lo + kGpiRxbOff, hi, n, 0x00100200u);
    }
    gpiPushTre(0u, 0x03000004u, 0u, (gGpiDfsLevel << 16) | gGpiClkDiv, 0x00220001u);
    gpiPushTre(0u, fullDuplex ? 3u : 1u, 0u, fullDuplex ? n : 0u,
               fullDuplex ? 0x00200801u : 0x00200001u);
    gpiPushTre(0u, lo + kGpiTxbOff, hi, n, 0x00100200u);
    if (fullDuplex) {
        gpiRingDb(1u);
    }
    gpiRingDb(0u);

    const uint32_t wantMask = fullDuplex ? 3u : 1u;
    uint32_t seen = 0u;
    const uintptr_t evRingVa = gGpiDmaVa + kGpiEvOff;
    const uintptr_t evRingEndVa = evRingVa + uintptr_t(baldurtouch::kGpiTreBytes) * kGpiEvRingLen;
    while (readCounterTicks() < deadlineTicks) {
        // Read Event Ring RP at +0x10 (GPI_EV_CH_E_CNTXT_4_OFFS), NOT +0x20 (INT_MOD)!
        const uint32_t hw = rd32(gGpi.va + kGpiEv + baldurtouch::kGpiEvRpRegOff);
        uint32_t hwIdx = 0u;
        if (!baldurtouch::gpiValidateEvRp(hw, evBaseLo, kGpiEvRingLen, &hwIdx)) {
            return -5;
        }
        if (hwIdx == gGpiEvRp) {
            sleepSpinUs(1u, counterHz);
            continue;
        }
        bool bad = false;
        unsigned drained = 0u;
        while (hwIdx != gGpiEvRp && drained < kGpiEvRingLen) {
            ++drained;
            const uintptr_t entryVa = evRingVa + uintptr_t(baldurtouch::kGpiTreBytes) * gGpiEvRp;
            if (entryVa < evRingVa || entryVa + baldurtouch::kGpiTreBytes > evRingEndVa) {
                return -5;
            }
            gpiCacheFlush(entryVa, baldurtouch::kGpiTreBytes);
            volatile uint32_t *e = reinterpret_cast<volatile uint32_t *>(entryVa);
            const uint32_t d2 = e[2];
            const uint32_t d3 = e[3];
            gGpiEvRp = (gGpiEvRp + 1u) % kGpiEvRingLen;
            const baldurtouch::GpiEventDecoded ev = baldurtouch::gpiDecodeEvent(d2, d3);
            if (ev.kind == baldurtouch::GpiEventKind::Error) {
                bad = true;
            } else if (ev.kind == baldurtouch::GpiEventKind::Complete) {
                seen |= (1u << ev.ch);
            }
        }
        wr32(gGpi.va + kGpiEvDb, evBaseLo + 16u * ((gGpiEvRp + kGpiEvRingLen - 1u) % kGpiEvRingLen));
        wr32(gGpi.va + kGpiGpiiOff + 0xc0u, 1u);
        dsb();
        if (bad) {
            return -5;
        }
        if ((seen & wantMask) == wantMask) {
            if (fullDuplex) {
                gpiCacheFlush(gGpiDmaVa + kGpiRxbOff, len);
                memcpy(rx, rxb, len);
            }
            return 0;
        }
        sleepSpinUs(1u, counterHz);
    }
    return -110;
}

int nvtReadGestureFrameSleepQuiet(uint8_t outFrame[baldurtouch::kDt2wGestureFrameBytes])
{
    const uint64_t hz = readCounterHz();
    const uint64_t budgetTicks = (hz != 0ull)
        ? ((hz * baldurtouch::kDt2wWakePollBudgetMs) / 1000ull)
        : (19200ull * baldurtouch::kDt2wWakePollBudgetMs);
    const uint64_t deadlineTicks = readCounterTicks() + budgetTicks;

    uint8_t pageCmd[3] = {
        0xffu | 0x80u,
        uint8_t((baldurtouch::kDt2wEventBufAddr >> 15) & 0xffu),
        uint8_t((baldurtouch::kDt2wEventBufAddr >> 7) & 0xffu),
    };
    int rc = touchSpiTransferQuiet(pageCmd, nullptr, sizeof(pageCmd), deadlineTicks, hz);
    if (rc != 0) {
        return rc;
    }
    constexpr size_t kReadLen = baldurtouch::kDt2wGestureFrameBytes + 2u;  // addr + dummy + 65 bytes
    memset(gDt2wTxBuf, 0, kReadLen);
    memset(gDt2wRxBuf, 0, kReadLen);
    gDt2wTxBuf[0] = 0x00u;  // read at offset 0 of kDt2wEventBufAddr (bit 7 = 0)
    rc = touchSpiTransferQuiet(gDt2wTxBuf, gDt2wRxBuf, kReadLen, deadlineTicks, hz);
    if (rc != 0) {
        return rc;
    }
    memcpy(outFrame, gDt2wRxBuf + 2u, baldurtouch::kDt2wGestureFrameBytes);
    return 0;
}

uint64_t nowMs()
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ull;
}

void delayUs(unsigned us)
{
    if (us >= 2000u) {
        IOSleep(us / 1000u);
        us %= 1000u;
    }
    if (us) {
        uint64_t interval = 0;
        nanoseconds_to_absolutetime(uint64_t(us) * 1000ull, &interval);
        const uint64_t start = mach_absolute_time();
        while (mach_absolute_time() - start < interval) {
            __asm__ volatile("yield");
        }
    }
}

bool mapMmio(MmioMap &m, uint64_t pa, uint64_t bytes)
{
    IODeviceMemory *mem = IODeviceMemory::withRange(pa, bytes);
    m.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    OSSafeReleaseNULL(mem);
    m.va = m.map ? uintptr_t(m.map->getVirtualAddress()) : 0;
    return m.va != 0;
}

uint32_t geniRd(void *ctx, uint32_t reg)
{
    return rd32(uintptr_t(ctx) + reg);
}

void geniWr(void *ctx, uint32_t reg, uint32_t val)
{
    wr32(uintptr_t(ctx) + reg, val);
    dsb();
}

void geniDelay(void *, unsigned us)
{
    delayUs(us);
}

// gcc_parent_map_0 on SM8850P: 0 = 19.2 MHz TCXO, 1 = 600 MHz GPLL0, 6 = 300 MHz GPLL0_OUT_EVEN
uint32_t decodeRcgRate(uint32_t cfg, uint32_t m, uint32_t notNMinusM)
{
    static const uint32_t kParents[8] = {19200000u, 600000000u, 0u, 0u, 0u, 0u, 300000000u, 0u};
    uint64_t hz = kParents[(cfg >> 8) & 7u];
    if (!hz) {
        return 0;
    }
    const uint32_t div = cfg & 0x1fu;
    const uint32_t mode = (cfg >> 12) & 3u;
    if (div) {
        hz = (hz * 2ull) / (div + 1u);
    }
    if (mode) {
        const uint32_t mm = m & 0xffffu;
        const uint32_t n = ((~notNMinusM) & 0xffffu) + mm;
        if (!mm || !n || mm > n) {
            return 0;
        }
        hz = (hz * mm) / n;
    }
    return uint32_t(hz);
}

uint32_t configureSe0Clock(uint32_t *outClkSel)
{
    const uint32_t dfs = rd32(gGcc.va + kSe0RcgOff + 0x14u);
    const bool dfsOn = (dfs & 1u) != 0;
    uint32_t sel = 0u;
    uint32_t hz = 0u;

    if (dfsOn) {
        // Pick the highest DFS performance level <= 38.4 MHz (or fall back to level 0).
        uint32_t bestHz = 0u;
        uint32_t bestSel = 0u;
        for (uint32_t lvl = 0; lvl < 8u; ++lvl) {
            const uint32_t cfg = rd32(gGcc.va + kSe0RcgOff + 0x1cu + 4u * lvl);
            const uint32_t m = rd32(gGcc.va + kSe0RcgOff + 0x5cu + 4u * lvl);
            const uint32_t n = rd32(gGcc.va + kSe0RcgOff + 0x9cu + 4u * lvl);
            const uint32_t rate = decodeRcgRate(cfg, m, n);
            if (rate && rate <= 38400000u && rate >= bestHz) {
                bestHz = rate;
                bestSel = lvl;
            }
        }
        if (bestHz) {
            sel = bestSel;
            hz = bestHz;
        } else {
            const uint32_t cfg = rd32(gGcc.va + kSe0RcgOff + 0x1cu);
            const uint32_t m = rd32(gGcc.va + kSe0RcgOff + 0x5cu);
            const uint32_t n = rd32(gGcc.va + kSe0RcgOff + 0x9cu);
            hz = decodeRcgRate(cfg, m, n);
        }
        IOLog("BALDUR Touch: SE0 RCG DFS on (dfs=%#x sel=%u rate=%u Hz)\n", dfs, sel, hz);
    } else {
        const uint32_t cfg = rd32(gGcc.va + kSe0RcgOff + 0x4u);
        const uint32_t m = rd32(gGcc.va + kSe0RcgOff + 0x8u);
        const uint32_t n = rd32(gGcc.va + kSe0RcgOff + 0xcu);
        hz = decodeRcgRate(cfg, m, n);
        if (!hz) {
            // Switch to safe TCXO 19.2 MHz undivided (source=0, div=1 -> cfg=1).
            const uint32_t newCfg = (cfg & ~(0x371fu | (1u << 20))) | 1u;
            wr32(gGcc.va + kSe0RcgOff + 0x4u, newCfg);
            dsb();
            wr32(gGcc.va + kSe0RcgOff, rd32(gGcc.va + kSe0RcgOff) | 1u);
            dsb();
            for (unsigned i = 0; i < 5000u; ++i) {
                if ((rd32(gGcc.va + kSe0RcgOff) & 1u) == 0u) {
                    break;
                }
                delayUs(1u);
            }
            hz = 19200000u;
        }
        IOLog("BALDUR Touch: SE0 RCG dfs=0 cfg=%#x m=%#x n=%#x -> %u Hz\n", cfg, m, n, hz);
    }

    if (outClkSel) {
        *outClkSel = sel;
    }
    return hz ? hz : 19200000u;
}

void writeTlmmCtl(uintptr_t pinVa, int pull, uint32_t func, uint32_t driveMa, bool output)
{
    const uint32_t pullBits = pull < 0 ? 1u : (pull > 0 ? 3u : 0u);
    const uint32_t drive = (driveMa >= 2u && driveMa <= 16u) ? ((driveMa / 2u) - 1u) : 0u;
    const uint32_t cur = rd32(pinVa);
    uint32_t next = (cur & ~0x3ffu) | pullBits | ((func & 0xfu) << 2) |
                    ((drive & 7u) << 6) | (output ? (1u << 9) : 0u);
    if (next & (1u << 11)) {
        next |= (1u << 12);
    }
    wr32(pinVa, next);
}

bool verifyAndEnableSpiClocks()
{
    if (!gGcc.va) {
        return false;
    }
    const uint32_t vBefore = rd32(gGcc.va + kGccVoteOff);
    if ((vBefore & kGccVoteBits) != kGccVoteBits) {
        wr32(gGcc.va + kGccVoteOff, vBefore | kGccVoteBits);
        dsb();
    }
    for (unsigned tries = 0; tries < 200u; ++tries) {
        bool clocksOk = true;
        for (unsigned i = 0; i < 5u; ++i) {
            const uint32_t cbcr = rd32(gGcc.va + kBranchCbcrs[i]);
            if (!(cbcr & 2u) && (cbcr & (1u << 31))) {
                clocksOk = false;
            }
        }
        if (clocksOk) {
            return true;
        }
        delayUs(20u);
    }
    return false;
}

bool setupBus()
{
    if (!mapMmio(gGcc, kGccBasePa, kGccBytes) ||
        !mapMmio(gSe0, kSe0BasePa, kSe0Bytes) ||
        !mapMmio(gQup4, kQup4BasePa, kQup4Bytes)) {
        IOLog("BALDUR Touch: MMIO map failed\n");
        return false;
    }

    const uint32_t pins[5] = {kPinMiso, kPinMosi, kPinClk, kPinCs, kPinIrq};
    for (unsigned i = 0; i < 5u; ++i) {
        if (!mapMmio(gPinMap[i], kTlmmBasePa + uint64_t(pins[i]) * 0x1000ull, 0x1000u)) {
            IOLog("BALDUR Touch: TLMM pin %u map failed\n", pins[i]);
            return false;
        }
    }

    // Enable QUP4 wrapper + SE0 GCC branch clocks via vote register 0x52018.
    const uint32_t vBefore = rd32(gGcc.va + kGccVoteOff);
    if (!verifyAndEnableSpiClocks()) {
        gTouchStep = "clk-fail";
        gTouchErr = rd32(gGcc.va + kBranchCbcrs[4]);
        IOLog("BALDUR Touch: QUP4/SE0 clocks failed to start (vote=%#x->%#x cbcr4=%#x)\n",
              vBefore, rd32(gGcc.va + kGccVoteOff), gTouchErr);
        return false;
    }

    // Mux QUP4 SE0 SPI pins (gpio48..51 -> func 1, 6 mA) and IRQ pin (gpio158 -> func 0 input, no pull).
    // gpio66 RESET is left untouched per baldur-touch.dtsi.
    writeTlmmCtl(gPinMap[0].va,  0, 1u, 6u, false);  // MISO
    writeTlmmCtl(gPinMap[1].va,  0, 1u, 6u, false);  // MOSI
    writeTlmmCtl(gPinMap[2].va, -1, 1u, 6u, false);  // CLK (pull-down)
    writeTlmmCtl(gPinMap[3].va,  1, 1u, 6u, false);  // CS (pull-up)
    writeTlmmCtl(gPinMap[4].va,  0, 0u, 2u, false);  // IRQ (input, bias-disable)
    dsb();

    bzero(&gSpi, sizeof(gSpi));
    gSpi.se.ctx = reinterpret_cast<void *>(gSe0.va);
    gSpi.se.rd = geniRd;
    gSpi.se.wr = geniWr;
    gSpi.se.delay_us = geniDelay;
    gSpi.wrapper.ctx = reinterpret_cast<void *>(gQup4.va);
    gSpi.wrapper.rd = geniRd;
    gSpi.wrapper.wr = geniWr;
    gSpi.wrapper.delay_us = geniDelay;
    gSpi.allow_fifo_disabled = 1u;
    gSpi.poll_limit = 500000u;

    int rc = baldur_geni_spi_init(&gSpi);
    if (rc) {
        gTouchStep = "spi-init-fail";
        gTouchErr = (uint32_t)(rc & 0xff) | (uint32_t(gSpi.info.protocol) << 8) | (uint32_t(gSpi.info.fifo_disabled) << 16);
        IOLog("BALDUR Touch: baldur_geni_spi_init failed rc=%d proto=%u fifo_dis=%u depth=%u width=%u\n",
              rc, gSpi.info.protocol, gSpi.info.fifo_disabled,
              gSpi.info.tx_fifo_depth, gSpi.info.fifo_width_bits);
        return false;
    }

    uint32_t clkSel = 0u;
    const uint32_t seHz = configureSe0Clock(&clkSel);
    if (gSpi.info.fifo_disabled) {
        if (!setupGpiDma(clkSel, seHz)) {
            return false;
        }
    } else {
        rc = baldur_geni_spi_setup(&gSpi, 0u, 0u);
        if (!rc) {
            const uint32_t targetHz = seHz >= 9600000u ? 9600000u : seHz;
            rc = baldur_geni_spi_set_clock(&gSpi, targetHz, seHz, clkSel);
        }
        if (rc) {
            gTouchStep = "spi-clk-fail";
            gTouchErr = uint32_t(rc);
            IOLog("BALDUR Touch: baldur_geni_spi_setup/clock failed rc=%d\n", rc);
            return false;
        }
    }

    IOLog("BALDUR Touch: QUP4 SE0 ready (fw=%#x qup=%#x fifo_dis=%u gpi=%u depth=%u seHz=%u)\n",
          gSpi.info.fw_revision, gSpi.info.qup_hw_version, gSpi.info.fifo_disabled,
          gUseGpiDma ? 1u : 0u, gSpi.info.tx_fifo_depth, seHz);
    return true;
}

// ---------------------------------------------------------------------------
// NT36536 SPI framing & firmware upload
// ---------------------------------------------------------------------------
inline uint32_t getLe32(const uint8_t *p)
{
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

int nvtSpiRead(uint8_t *buf, size_t len)
{
    if (len < 2u || len > kNvtPointDataLen + 1u) {
        return -1;
    }
    bzero(gTxSmall, len + 1u);
    bzero(gRxSmall, len + 1u);
    memcpy(gTxSmall, buf, len);
    gTxSmall[0] &= 0x7fu;
    const int rc = touchSpiTransfer(gTxSmall, gRxSmall, len + 1u);
    if (rc) {
        return rc;
    }
    memcpy(buf + 1u, gRxSmall + 2u, len - 1u);
    return 0;
}

int nvtSpiWrite(const uint8_t *buf, size_t len)
{
    if (!len || len > kNvtFwChunkLen + 1u) {
        return -1;
    }
    memcpy(gFwBuf, buf, len);
    gFwBuf[0] |= 0x80u;
    return touchSpiTransfer(gFwBuf, nullptr, len);
}

int nvtSpiWriteChunk(uint8_t addr, const uint8_t *data, size_t len)
{
    if (!len || len > kNvtFwChunkLen) {
        return -1;
    }
    gFwBuf[0] = uint8_t((addr & 0x7fu) | 0x80u);
    memcpy(gFwBuf + 1u, data, len);
    return touchSpiTransfer(gFwBuf, nullptr, len + 1u);
}

int nvtSetPage(uint32_t addr)
{
    const uint8_t buf[3] = {
        0xffu,
        uint8_t((addr >> 15) & 0xffu),
        uint8_t((addr >> 7) & 0xffu),
    };
    return nvtSpiWrite(buf, sizeof(buf));
}

int nvtWriteAddr(uint32_t addr, uint8_t value)
{
    const uint8_t buf[2] = {uint8_t(addr & 0x7fu), value};
    int rc = nvtSetPage(addr);
    return rc ? rc : nvtSpiWrite(buf, sizeof(buf));
}

int nvtReadAddr(uint32_t addr, uint8_t *value)
{
    uint8_t buf[2] = {uint8_t(addr & 0x7fu), 0u};
    int rc = nvtSetPage(addr);
    if (rc) {
        return rc;
    }
    rc = nvtSpiRead(buf, sizeof(buf));
    if (!rc) {
        *value = buf[1];
    }
    return rc;
}

int nvtWriteLe24(uint32_t addr, uint32_t value)
{
    const uint8_t buf[4] = {
        uint8_t(addr & 0x7fu),
        uint8_t(value & 0xffu),
        uint8_t((value >> 8) & 0xffu),
        uint8_t((value >> 16) & 0xffu),
    };
    int rc = nvtSetPage(addr);
    return rc ? rc : nvtSpiWrite(buf, sizeof(buf));
}

int nvtWriteLe32(uint32_t addr, uint32_t value)
{
    const uint8_t buf[5] = {
        uint8_t(addr & 0x7fu),
        uint8_t(value & 0xffu),
        uint8_t((value >> 8) & 0xffu),
        uint8_t((value >> 16) & 0xffu),
        uint8_t((value >> 24) & 0xffu),
    };
    int rc = nvtSetPage(addr);
    return rc ? rc : nvtSpiWrite(buf, sizeof(buf));
}

int nvtBootloaderReset()
{
    int rc = nvtWriteAddr(kNvtSwRstN8, 0x69u);
    if (!rc) {
        IOSleep(6);
    }
    return rc;
}

int nvtCheckFwInfo(uint16_t *outPid)
{
    uint8_t buf[39] = {kNvtEventFwInfo};
    int rc = nvtSetPage(kNvtEventBuf | kNvtEventFwInfo);
    if (rc) {
        return rc;
    }
    rc = nvtSpiRead(buf, sizeof(buf));
    if (rc) {
        return rc;
    }
    if (uint8_t(buf[1] + buf[2]) != 0xffu) {
        IOLog("BALDUR Touch: NT36536 fw info bad checksum %02x+%02x\n", buf[1], buf[2]);
        return -2;
    }
    const uint16_t pid = uint16_t((uint16_t(buf[36]) << 8) | buf[35]);
    if (outPid) {
        *outPid = pid;
    }
    IOLog("BALDUR Touch: NT36536 fw_ver=%02x res=%02x proto=%02x PID=%04x\n",
          buf[1], buf[14], buf[13], pid);
    return 0;
}

bool nvtAlreadyRunning()
{
    uint8_t buf[6] = {kNvtEventResetComplete, 0, 0, 0, 0, 0};
    if (nvtSetPage(kNvtEventBuf)) {
        return false;
    }
    if (nvtSpiRead(buf, sizeof(buf))) {
        return false;
    }
    if (buf[1] < kNvtResetInit || buf[1] > kNvtResetMax) {
        return false;
    }
    uint16_t pid = 0;
    return nvtCheckFwInfo(&pid) == 0;
}

bool nvtAddPartition(uint32_t fwSize, NvtPartition *parts, unsigned *numParts,
                     uint32_t binAddr, uint32_t sramAddr, uint32_t size, uint32_t crc)
{
    if (!size) {
        return true;
    }
    if (*numParts >= kNvtMaxPartitions) {
        return false;
    }
    if (binAddr >= fwSize || size >= fwSize - binAddr) {
        return false;
    }
    if (sramAddr > 0x7fffffu || size > 0x7fffffu - sramAddr) {
        return false;
    }
    NvtPartition &p = parts[(*numParts)++];
    p.binAddr = binAddr;
    p.sramAddr = sramAddr;
    p.size = size;
    p.crc = crc;
    return true;
}

bool nvtParseFirmware(const uint8_t *data, uint32_t fwSize,
                      NvtPartition *parts, unsigned *numParts, bool *cascade)
{
    if (fwSize < 4096u || memcmp(data + fwSize - 3u, "NVT", 3u) != 0) {
        return false;
    }
    if (uint8_t(data[fwSize - 4096u] + data[fwSize - 4095u]) != 0xffu) {
        return false;
    }
    const uint32_t headerEnd = getLe32(data);
    if (headerEnd < 0x30u || headerEnd > fwSize || (headerEnd % 16u) != 0) {
        return false;
    }
    if (data[0x28] & (1u << 4)) {
        return false;
    }
    *cascade = (data[0x20] & (1u << 1)) != 0;
    if (*cascade && (data[0x29] & 1u)) {
        return false;
    }
    *numParts = 0;

    uint32_t limit = headerEnd;
    for (uint32_t pos = 0x30u; pos <= headerEnd - 0x10u; pos += 0x10u) {
        if (getLe32(data + pos + 4u) && !getLe32(data + pos + 8u)) {
            limit = pos + 0x10u;
            break;
        }
    }
    if (*cascade && limit > headerEnd / 2u) {
        return false;
    }

    for (unsigned i = 0; i < 2u; ++i) {
        const uint32_t pos = i * 12u;
        const uint32_t binAddr = getLe32(data + pos);
        const uint32_t sramAddr = getLe32(data + pos + 4u);
        const uint32_t size = getLe32(data + pos + 8u);
        const uint32_t crc = getLe32(data + 0x18u + i * 4u);
        if (!size || !nvtAddPartition(fwSize, parts, numParts, binAddr, sramAddr, size, crc)) {
            return false;
        }
    }

    for (uint32_t pos = 0x30u; pos <= limit - 0x10u; pos += 0x10u) {
        const uint32_t sramAddr = getLe32(data + pos);
        const uint32_t size = getLe32(data + pos + 4u);
        const uint32_t binAddr = getLe32(data + pos + 8u);
        const uint32_t crc = getLe32(data + pos + 12u);
        if (!nvtAddPartition(fwSize, parts, numParts, binAddr, sramAddr, size, crc)) {
            return false;
        }
    }

    if (*cascade) {
        const uint32_t pos = 2u * limit - 0x10u;
        const uint32_t sramAddr = getLe32(data + pos);
        const uint32_t size = getLe32(data + pos + 4u);
        const uint32_t binAddr = getLe32(data + pos + 8u);
        const uint32_t crc = getLe32(data + pos + 12u);
        if (!size || binAddr != limit ||
            !nvtAddPartition(fwSize, parts, numParts, binAddr, sramAddr, size, crc)) {
            return false;
        }
    }
    return *numParts >= 2u;
}

bool nvtUploadFirmware(const uint8_t *fwData, uint32_t fwLen)
{
    NvtPartition parts[kNvtMaxPartitions];
    unsigned numParts = 0;
    bool cascade = false;
    if (!nvtParseFirmware(fwData, fwLen, parts, &numParts, &cascade)) {
        gTouchStep = "fw-parse";
        gTouchErr = fwLen;
        IOLog("BALDUR Touch: firmware header parse failed (len=%u)\n", fwLen);
        return false;
    }

    int rc = nvtWriteAddr(kNvtEngRst, 0x5au);
    if (rc) {
        gTouchStep = "eng-rst";
        gTouchErr = uint32_t(rc);
        IOLog("BALDUR Touch: ENG_RST failed rc=%d\n", rc);
        return false;
    }
    IOSleep(12);
    rc = nvtBootloaderReset();
    if (rc) {
        gTouchStep = "bl-rst";
        gTouchErr = uint32_t(rc);
        IOLog("BALDUR Touch: bootloader reset failed rc=%d\n", rc);
        return false;
    }

    uint8_t trim[7] = {uint8_t(kNvtChipVerTrim & 0x7fu), 0, 0, 0, 0, 0, 0};
    rc = nvtSetPage(kNvtChipVerTrim);
    if (!rc) rc = nvtSpiWrite(trim, sizeof(trim));
    if (rc) {
        gTouchStep = "trim-wr";
        gTouchErr = uint32_t(rc);
        IOLog("BALDUR Touch: trim write failed rc=%d\n", rc);
        return false;
    }
    trim[0] = uint8_t(kNvtChipVerTrim & 0x7fu);
    rc = nvtSpiRead(trim, sizeof(trim));
    if (rc) {
        gTouchStep = "trim-rd";
        gTouchErr = uint32_t(rc);
        IOLog("BALDUR Touch: trim read failed rc=%d\n", rc);
        return false;
    }
    IOLog("BALDUR Touch: trim ID %02x %02x %02x %02x %02x %02x\n",
          trim[1], trim[2], trim[3], trim[4], trim[5], trim[6]);
    gTouchTrim = (uint32_t(trim[1]) << 24) | (uint32_t(trim[4]) << 16) |
                 (uint32_t(trim[5]) << 8) | uint32_t(trim[6]);
    // tb323fu-linux patch 0025 trim_id_table: NT36536 matches id[0] = 0x14 or 0x15
    // with id[3..5] = {0x23, 0x65, 0x03}.
    if ((trim[1] != 0x14u && trim[1] != 0x15u) ||
        trim[4] != 0x23u || trim[5] != 0x65u || trim[6] != 0x03u) {
        gTouchStep = "trim-mismatch";
        gTouchErr = gTouchTrim;
        IOLog("BALDUR Touch: unexpected NT36536 trim ID\n");
        return false;
    }

    uint8_t cascReg = 0;
    (void)nvtReadAddr(kNvtEnbCasc, &cascReg);
    IOLog("BALDUR Touch: downloading %u partitions (cascade=%u strap=%02x)\n",
          numParts, cascade ? 1u : 0u, cascReg);

    if (nvtBootloaderReset()) {
        return false;
    }

    if (nvtWriteLe24(kNvtIlmDes, parts[0].sramAddr) ||
        nvtWriteLe24(kNvtIlmLen, parts[0].size) ||
        nvtWriteLe32(kNvtGIlmCrc, parts[0].crc) ||
        nvtWriteLe24(kNvtDlmDes, parts[1].sramAddr) ||
        nvtWriteLe24(kNvtDlmLen, parts[1].size) ||
        nvtWriteLe32(kNvtGDlmCrc, parts[1].crc)) {
        IOLog("BALDUR Touch: CRC bank setup failed\n");
        return false;
    }

    if (cascade && nvtWriteAddr(kNvtTxAutoCopyEn, 0x56u)) {
        IOLog("BALDUR Touch: TX_AUTO_COPY_EN failed\n");
        return false;
    }

    for (unsigned i = 0; i < numParts; ++i) {
        size_t rem = parts[i].size + 1u;
        uint32_t binAddr = parts[i].binAddr;
        uint32_t sramAddr = parts[i].sramAddr;
        while (rem) {
            const size_t chunk = rem > kNvtFwChunkLen ? kNvtFwChunkLen : rem;
            rc = nvtSetPage(sramAddr);
            if (!rc) rc = nvtSpiWriteChunk(uint8_t(sramAddr & 0x7fu), fwData + binAddr, chunk);
            if (rc) {
                gTouchStep = "fw-wr";
                gTouchErr = (i << 24) | (uint32_t(rc) & 0xffu);
                IOLog("BALDUR Touch: partition %u write failed at sram=%#x rc=%d\n", i, sramAddr, rc);
                return false;
            }
            sramAddr += uint32_t(chunk);
            binAddr += uint32_t(chunk);
            rem -= chunk;
        }
    }

    if (cascade) {
        uint8_t val = 0xffu;
        bool dmaOk = false;
        for (unsigned tries = 0; tries < 200u; ++tries) {
            if (!nvtReadAddr(kNvtTxAutoCopyEn, &val) && val == 0u) {
                dmaOk = true;
                break;
            }
            IOSleep(2);
        }
        if (!dmaOk) {
            IOLog("BALDUR Touch: cascade auto-copy timeout (val=%02x)\n", val);
            return false;
        }
    }

    const uint8_t resetStatus[7] = {kNvtEventResetComplete, 0, 0, 0, 0, 0, 0};
    const uint8_t crcCmd[3] = {kNvtEventHostCmd, 0xaeu, 0};
    if (nvtSetPage(kNvtEventBuf) ||
        nvtSpiWrite(resetStatus, sizeof(resetStatus)) ||
        nvtSpiWrite(crcCmd, sizeof(crcCmd)) ||
        nvtWriteAddr(kNvtBootRdy, 1u)) {
        IOLog("BALDUR Touch: boot-ready sequence failed\n");
        return false;
    }

    // Wait for RESET_STATE_REK [0xa1..0xaf] (tb323fu-linux patch 0027: waiting only
    // for 0xa0 RESET_STATE_INIT leaves NT36536 silent at boot without touch reports).
    if (nvtSetPage(kNvtEventBuf)) {
        return false;
    }
    bool ready = false;
    uint8_t rbuf[6] = {};
    for (unsigned tries = 0; tries < 100u; ++tries) {
        IOSleep(10);
        bzero(rbuf, sizeof(rbuf));
        rbuf[0] = kNvtEventResetComplete;
        if (!nvtSpiRead(rbuf, sizeof(rbuf)) &&
            rbuf[1] >= kNvtResetRek && rbuf[1] <= kNvtResetMax) {
            ready = true;
            break;
        }
    }
    if (!ready) {
        gTouchStep = "rek-timeout";
        gTouchErr = (uint32_t(rbuf[1]) << 16) | (uint32_t(rbuf[2]) << 8) | uint32_t(rbuf[3]);
        IOLog("BALDUR Touch: reset-state REK timeout (%02x %02x %02x)\n", rbuf[1], rbuf[2], rbuf[3]);
        return false;
    }

    uint16_t pid = 0;
    if (nvtCheckFwInfo(&pid) != 0) {
        IOLog("BALDUR Touch: fw info verification failed (pid=%04x)\n", pid);
        return false;
    }
    IOSleep(35);
    return true;
}

bool validChecksum(const uint8_t *data)
{
    uint8_t sum = 0;
    for (unsigned i = 0; i < kNvtChecksumLen - 1u; ++i) {
        sum = uint8_t(sum + data[i + 1u]);
    }
    return uint8_t(uint8_t(~sum) + 1u) == data[kNvtChecksumLen];
}

bool isRecoveryFrame(const uint8_t *data)
{
    for (unsigned i = 1u; i <= 6u; ++i) {
        if (data[i] != 0x77u) {
            return false;
        }
    }
    return true;
}

uint32_t detectIrqActiveLevel(uint32_t polArg)
{
    // Drain one event buffer read so any post-boot edge settles before sampling idle state.
    bzero(gPointData, sizeof(gPointData));
    gPointData[0] = 0;
    (void)nvtSpiRead(gPointData, sizeof(gPointData));
    IOSleep(10);

    unsigned highCount = 0u;
    for (unsigned s = 0; s < 5u; ++s) {
        if ((rd32(gPinMap[4].va + 4u) & 1u) != 0u) {
            ++highCount;
        }
        if (s + 1u < 5u) {
            IOSleep(2);
        }
    }
    const uint32_t idleLevel = (highCount >= 3u) ? 1u : 0u;
    uint32_t activeLevel = 0u;
    if (polArg == 1u) {
        activeLevel = 1u;
    } else if (polArg == 2u) {
        activeLevel = 0u;
    } else {
        activeLevel = idleLevel ? 0u : 1u;
    }
    IOLog("BALDUR Touch: gpio158 IRQ pol=%u idle=%u active=%u (high=%u/5)\n",
          polArg, idleLevel, activeLevel, highCount);
    return activeLevel;
}

extern "C" void baldur_input_boost(uint32_t ms) __attribute__((weak_import));

void noteTouchBoost(void)
{
    if (!baldur_input_boost) {
        return;
    }
    static uint64_t lastBoostNs = 0;
    uint64_t nowNs = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &nowNs);
    if (nowNs - lastBoostNs >= 80000000ULL) {
        lastBoostNs = nowNs;
        baldur_input_boost(200u);
    }
}

bool emitGestureReports(IOService *hidDev, IOBufferMemoryDescriptor *reportDesc,
                        uint8_t *reportBytes, const baldurtouch::GestureOut &out,
                        uint64_t &totalReports)
{
    if (out.count > 0) {
        noteTouchBoost();
    }
    bool allOk = true;
    for (unsigned r = 0; r < out.count; ++r) {
        uint8_t buf[baldurtouch::kPointerBytes] = {};
        baldurtouch::encodePointerReport(out.events[r], buf);
        memcpy(reportBytes, buf, baldurtouch::kPointerBytes);
        const IOReturn rc = baldur_hid_handle_report(hidDev, reportDesc, 0, 0);
        if (rc == kIOReturnSuccess) {
            ++totalReports;
        } else {
            allOk = false;
        }
    }
    return allOk;
}

bool emitNativeReports(IOService *hidDev, IOBufferMemoryDescriptor *reportDesc,
                       uint8_t *reportBytes, const baldurtouch::NativeOut &out,
                       uint64_t &totalReports)
{
    if (out.count > 0) {
        noteTouchBoost();
    }
    bool allOk = true;
    for (unsigned r = 0; r < out.count; ++r) {
        memcpy(reportBytes, out.report[r], baldurtouch::kScreenReportBytes);
        const IOReturn rc = baldur_hid_handle_report(hidDev, reportDesc, 0, 0);
        if (rc == kIOReturnSuccess) {
            ++totalReports;
        } else {
            allOk = false;
        }
    }
    return allOk;
}

bool emitNativeCancelWithRetry(IOService *hidDev, IOBufferMemoryDescriptor *reportDesc,
                               uint8_t *reportBytes, const baldurtouch::NativeOut &out,
                               uint64_t &totalReports, unsigned &nextIndex)
{
    while (nextIndex < out.count) {
        memcpy(reportBytes, out.report[nextIndex], baldurtouch::kScreenReportBytes);
        const IOReturn rc = baldur_hid_handle_report(hidDev, reportDesc, 0, 0);
        if (rc != kIOReturnSuccess) {
            return false;
        }
        ++totalReports;
        ++nextIndex;
    }
    return true;
}

bool emitGestureCancelWithRetry(IOService *hidDev, IOBufferMemoryDescriptor *reportDesc,
                                uint8_t *reportBytes, const baldurtouch::GestureOut &out,
                                uint64_t &totalReports, unsigned &nextIndex)
{
    while (nextIndex < out.count) {
        uint8_t buf[baldurtouch::kPointerBytes] = {};
        baldurtouch::encodePointerReport(out.events[nextIndex], buf);
        memcpy(reportBytes, buf, baldurtouch::kPointerBytes);
        const IOReturn rc = baldur_hid_handle_report(hidDev, reportDesc, 0, 0);
        if (rc != kIOReturnSuccess) {
            return false;
        }
        ++totalReports;
        ++nextIndex;
    }
    return true;
}

bool findInternalDisplayUuid(char *out, size_t outSize)
{
    if (!out || outSize < 37u) {
        return false;
    }
    out[0] = '\0';
    static const char *const kClasses[] = {"IOMobileFramebuffer", "IOMobileFramebufferLegacy"};
    for (unsigned ci = 0; ci < 2u; ++ci) {
        OSDictionary *match = IOService::serviceMatching(kClasses[ci]);
        if (!match) {
            continue;
        }
        bool found = false;
        if (OSIterator *it = IOService::getMatchingServices(match)) {
            while (OSObject *o = it->getNextObject()) {
                IOService *svc = OSDynamicCast(IOService, o);
                if (!svc) {
                    continue;
                }
                if (svc->getProperty("external") == kOSBooleanTrue) {
                    continue;
                }
                const OSString *u = OSDynamicCast(OSString, svc->getProperty("IOMFBUUID"));
                if (u && baldurtouch::screenUuidValid(u->getCStringNoCopy())) {
                    strlcpy(out, u->getCStringNoCopy(), outSize);
                    found = true;
                    break;
                }
            }
            it->release();
        }
        match->release();
        if (found) {
            return true;
        }
    }
    return false;
}

void touchWorker(void *, wait_result_t)
{
    IOSleep(1500);

    gTouchStep = "wait-platform";
    IOService *platform = IOService::getPlatform();
    for (unsigned tries = 0; !platform && tries < 50u; ++tries) {
        IOSleep(100);
        platform = IOService::getPlatform();
    }
    if (!platform) {
        gTouchStep = "no-platform";
        IOLog("BALDUR Touch: IOPlatformExpert unavailable\n");
        thread_terminate(current_thread());
        return;
    }

    // Bring up virtual HID keyboard + vendor control (Feature Report ID 7) as soon as
    // platform + IOHIDDevice adoption are available, independent of NT36536 SPI bringup.
    bool hidReady = false;
    for (unsigned tries = 0; tries < 25u; ++tries) {
        if (baldur_hid_ensure_ready()) {
            hidReady = true;
            break;
        }
        IOSleep(200);
    }
    if (hidReady) {
        baldur_kbd_start(platform);
    }
    if (!gTouchMode) {
        gTouchStep = "kbd-only";
        thread_terminate(current_thread());
        return;
    }

    gFwBuf = reinterpret_cast<uint8_t *>(IOMallocData(kNvtFwChunkLen + 4u));
    if (!gFwBuf) {
        gTouchStep = "no-mem";
        IOLog("BALDUR Touch: failed to allocate SPI transfer buffer\n");
        thread_terminate(current_thread());
        return;
    }

    gTouchStep = "bus-setup";
    if (!setupBus()) {
        if (strcmp(gTouchStep, "bus-setup") == 0) {
            gTouchStep = "bus-fail";
        }
        thread_terminate(current_thread());
        return;
    }

    gTouchStep = "fw-load";
    const uint8_t *cachedFw = nullptr;
    uint8_t *ownedFw = nullptr;
    uint32_t fwLen = 0u;
    if (baldur_addon_fw_get_cached("novatek_ts_fw.bin", &cachedFw, &fwLen) != 0 || !cachedFw) {
        if (baldur_addon_fw_load_any("firmware/novatek_ts_fw.bin", &ownedFw, &fwLen) == 0 && ownedFw) {
            cachedFw = ownedFw;
        }
    }

    bool fwReady = nvtAlreadyRunning();
    if (fwReady) {
        IOLog("BALDUR Touch: NT36536 firmware already running\n");
    } else if (cachedFw && fwLen) {
        gTouchStep = "fw-upload";
        for (unsigned attempt = 1u; attempt <= 3u && !fwReady; ++attempt) {
            IOLog("BALDUR Touch: firmware upload attempt %u/3 (len=%u)\n", attempt, fwLen);
            fwReady = nvtUploadFirmware(cachedFw, fwLen);
            if (!fwReady) {
                IOSleep(250);
            }
        }
    } else {
        gTouchStep = "no-fw";
        IOLog("BALDUR Touch: novatek_ts_fw.bin unavailable in BaldurAddonFw\n");
    }

    // Keep ownedFw resident for NT36536 ESD recovery frames if cachedFw points to it.
    if (!fwReady) {
        if (ownedFw) {
            cachedFw = nullptr;
            IOFreeData(ownedFw, fwLen);
            ownedFw = nullptr;
        }
        if (strcmp(gTouchStep, "fw-upload") == 0) {
            gTouchStep = "fw-fail";
        }
        IOLog("BALDUR Touch: NT36536 firmware init failed after 3 attempts\n");
        thread_terminate(current_thread());
        return;
    }

    // Leave page pointed at EVENT_BUF for fast IRQ packet reads.
    (void)nvtSetPage(kNvtEventBuf);

    uint32_t irqPolArg = 0u;
    (void)PE_parse_boot_argn("baldur-touch-irq-pol", &irqPolArg, sizeof(irqPolArg));
    const uint32_t irqActiveLevel = detectIrqActiveLevel(irqPolArg);

    uint32_t pollAlways = 0u;
    (void)PE_parse_boot_argn("baldur-touch-poll-always", &pollAlways, sizeof(pollAlways));

    uint32_t rotateArg = 0u;
    (void)PE_parse_boot_argn("baldur-rotate", &rotateArg, sizeof(rotateArg));
    (void)PE_parse_boot_argn("baldur-touch-rotate", &rotateArg, sizeof(rotateArg));
    uint32_t rotateDeg = baldurtouch::normalizeRotation(rotateArg);
    __atomic_store_n(&gTouchRotateDeg, rotateDeg, __ATOMIC_RELEASE);

    for (unsigned tries = 0; !hidReady && tries < 25u; ++tries) {
        if (baldur_hid_ensure_ready()) {
            hidReady = true;
            break;
        }
        IOSleep(200);
    }
    gTouchStep = "hid-ready";
    if (!hidReady) {
        gTouchStep = "hid-unavail";
        IOLog("BALDUR Touch: IOHIDDevice adoption unavailable\n");
        thread_terminate(current_thread());
        return;
    }
    baldur_kbd_start(platform);
    // baldur-touch=2 (default): pure-native 8-slot HID Digitizer (0x0D/0x04)
    // baldur-touch=1: legacy absolute pointer + software gesture fallback (0x01/0x02)
    const bool nativeDigitizer = (gTouchMode >= 2u);
    char displayUuid[40] = {};
    if (nativeDigitizer) {
        for (unsigned tries = 0; tries < 60u; ++tries) {
            if (findInternalDisplayUuid(displayUuid, sizeof(displayUuid))) {
                IOLog("BALDUR Touch: bound internal displayUUID=%s (try=%u)\n",
                      displayUuid, tries);
                break;
            }
            IOSleep(250);
        }
        if (!displayUuid[0]) {
            IOLog("BALDUR Touch: internal IOMFBUUID unavailable after 15s; publishing digitizer without displayUUID\n");
        }
    }

    const bool landscape = (rotateDeg == 90u || rotateDeg == 270u);
    static constexpr baldurtouch::TouchDescriptor kLegacyDesc = baldurtouch::kTouchDescriptor;
    static constexpr baldurtouch::ScreenDescriptor kDigPortrait = baldurtouch::kScreenDescriptorPortrait;
    static constexpr baldurtouch::ScreenDescriptor kDigLandscape = baldurtouch::kScreenDescriptorLandscape;

    BaldurHidConfig cfg = {};
    cfg.transport = "SPI";
    cfg.manufacturer = "Novatek";
    cfg.product = "BALDUR Touchscreen";
    if (nativeDigitizer) {
        cfg.vendorId = baldurtouch::kScreenVendorId;
        cfg.productId = baldurtouch::kScreenProductId;
        cfg.locationId = baldurtouch::kScreenLocationId;
        cfg.primaryUsagePage = baldurtouch::kPageDigitizer;
        cfg.primaryUsage = baldurtouch::kUsageTouchScreen;
        cfg.reportDescriptor = landscape ? kDigLandscape.bytes : kDigPortrait.bytes;
        cfg.reportDescriptorLen = landscape ? kDigLandscape.length : kDigPortrait.length;
        cfg.digitizer = true;
        cfg.builtIn = true;
        cfg.displayUuid = displayUuid[0] ? displayUuid : nullptr;
    } else {
        cfg.vendorId = baldurtouch::kVendorId;
        cfg.productId = baldurtouch::kProductId;
        cfg.locationId = baldurtouch::kLocationId;
        cfg.primaryUsagePage = 0x01u;
        cfg.primaryUsage = 0x02u;
        cfg.reportDescriptor = kLegacyDesc.bytes;
        cfg.reportDescriptorLen = kLegacyDesc.length;
        cfg.digitizer = false;
        cfg.builtIn = true;
        cfg.displayUuid = nullptr;
    }

    IOService *hidDev = baldur_hid_create_device(platform, &cfg);
    if (!hidDev) {
        gTouchStep = "hid-pub-fail";
        IOLog("BALDUR Touch: failed to publish IOHIDDevice (native=%u)\n",
              nativeDigitizer ? 1u : 0u);
        thread_terminate(current_thread());
        return;
    }

    const uint32_t reportLen = nativeDigitizer ? baldurtouch::kScreenReportBytes
                                               : baldurtouch::kPointerBytes;
    IOBufferMemoryDescriptor *reportDesc = IOBufferMemoryDescriptor::withCapacity(
        reportLen, kIODirectionOut, false);
    if (!reportDesc) {
        IOLog("BALDUR Touch: failed to allocate HID report buffer (%u B)\n", reportLen);
        thread_terminate(current_thread());
        return;
    }
    reportDesc->setLength(reportLen);
    uint8_t *reportBytes = static_cast<uint8_t *>(reportDesc->getBytesNoCopy());

    baldurtouch::LogicalPoint dims = baldurtouch::rotateTouchPoint(rotateDeg, 0, 0);
    baldurtouch::GestureMachine gesture;
    baldurtouch::GestureConfig gcfg;
    gcfg.gestures = true;
    gcfg.slopPx = 28;
    gcfg.scrollPx = 14;
    gcfg.longPressMs = 550u;
    baldurtouch::gestureReset(gesture, gcfg, dims.width, dims.height);

    baldurtouch::NativeRouter nativeRouter;
    baldurtouch::nativeReset(nativeRouter);
    constexpr uint64_t kNativeMoveMinMs = 8u;  // 120 Hz pacing (8.33 ms/frame)
    constexpr unsigned kNoiseFloodThreshold = 7u;  // >=7 simultaneous contacts = charger/ESD noise flood
    constexpr uint64_t kNoiseCooldownMs = 120u;
    uint64_t lastNativeMoveMs = 0u;
    uint64_t noiseSuppressUntilMs = 0u;
    uint32_t noiseFloodCount = 0u;

    bool hadContacts = false;
    bool legacyDirectTouch = false;
    bool wasMuted = false;
    bool waitAllUp = false;
    uint64_t waitAllUpIdleSinceMs = 0;
    constexpr uint64_t kWaitAllUpIdleMs = 300u;
    constexpr unsigned kMaxCancelRetries = 10u;
    baldurtouch::NativeOut pendingNativeCancel = {};
    unsigned pendingNativeCancelIdx = 0;
    unsigned pendingNativeCancelRetries = 0;
    baldurtouch::GestureOut pendingLegacyCancel = {};
    unsigned pendingLegacyCancelIdx = 0;
    unsigned pendingLegacyCancelRetries = 0;
    uint64_t lastPacketMs = 0;
    uint64_t totalPackets = 0;
    uint64_t totalReports = 0;

    if (!gTouchSysctlReg) {
        gTouchRotateOid.oid_parent = &sysctl__kern_children;
        gTouchRotateOid.oid_number = OID_AUTO;
        gTouchRotateOid.oid_kind = CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2;
        gTouchRotateOid.oid_name = "baldur_touch_rotate";
        gTouchRotateOid.oid_handler = touchRotateSysctlHandler;
        gTouchRotateOid.oid_fmt = "I";
        gTouchRotateOid.oid_descr = "";
        gTouchRotateOid.oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&gTouchRotateOid);

        gTouchDisableOid.oid_parent = &sysctl__kern_children;
        gTouchDisableOid.oid_number = OID_AUTO;
        gTouchDisableOid.oid_kind = CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2;
        gTouchDisableOid.oid_name = "baldur_touch_disable";
        gTouchDisableOid.oid_handler = touchDisableSysctlHandler;
        gTouchDisableOid.oid_fmt = "I";
        gTouchDisableOid.oid_descr = "";
        gTouchDisableOid.oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&gTouchDisableOid);

        gTouchAutoMuteOid.oid_parent = &sysctl__kern_children;
        gTouchAutoMuteOid.oid_number = OID_AUTO;
        gTouchAutoMuteOid.oid_kind = CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2;
        gTouchAutoMuteOid.oid_name = "baldur_touch_auto_mute";
        gTouchAutoMuteOid.oid_handler = touchAutoMuteSysctlHandler;
        gTouchAutoMuteOid.oid_fmt = "I";
        gTouchAutoMuteOid.oid_descr = "";
        gTouchAutoMuteOid.oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&gTouchAutoMuteOid);

        gTouchSysctlReg = true;
    }

    gTouchStep = "active";
    gTouchErr = irqActiveLevel;
    __atomic_store_n(&gDt2wIrqActiveLevel, irqActiveLevel, __ATOMIC_RELEASE);
    __atomic_store_n(&gTouchActive, 1u, __ATOMIC_RELEASE);
    if (__atomic_load_n(&gDt2wBootEnabled, __ATOMIC_ACQUIRE) != 0u && !gUseGpiDma) {
        IOLog("BALDUR Touch: DT2W requires GPI DMA mode (non-GPI FIFO unsupported) -> DT2W disarmed\n");
    }
    IOLog("BALDUR Touch: active (mode=%u native=%u rot=%u logical=%dx%d uuid=%s irqActive=%u pollAlways=%u dt2w=%u)\n",
          gTouchMode, nativeDigitizer ? 1u : 0u, rotateDeg, dims.width, dims.height,
          displayUuid[0] ? displayUuid : "none", irqActiveLevel, pollAlways ? 1u : 0u,
          baldurtouch::canArmDt2w(__atomic_load_n(&gDt2wBootEnabled, __ATOMIC_ACQUIRE) != 0u,
                                  true, gUseGpiDma) ? 1u : 0u);

    for (;;) {
        const uint32_t parkGen = gDt2wPark.workerClaimRequest();
        if (parkGen != 0u) {
            if (hadContacts) {
                if (nativeDigitizer) {
                    baldurtouch::NativeOut cout;
                    baldurtouch::nativeCancel(nativeRouter, cout);
                    emitNativeReports(hidDev, reportDesc, reportBytes, cout, totalReports);
                } else {
                    baldurtouch::GestureOut gout;
                    gout.count = 0u;
                    gout.push(0u, gesture.lastX, gesture.lastY, gesture.width, gesture.height);
                    emitGestureReports(hidDev, reportDesc, reportBytes, gout, totalReports);
                    baldurtouch::gestureReset(gesture, gcfg, dims.width, dims.height);
                    legacyDirectTouch = false;
                }
                hadContacts = false;
                gTouchReports = totalReports;
            }
            const bool armed = gDt2wState.enterSleepTwoStepGpi(
                gUseGpiDma,
                [&]() -> bool {
                    return nvtWriteAddr(baldurtouch::kDt2wHostCmdAddr,
                                        baldurtouch::kDt2wCmdWakeupGesture) == 0;
                },
                [&]() -> bool {
                    return nvtSetPage(baldurtouch::kDt2wEventBufAddr) == 0;
                });
            gDt2wPark.workerPublishParked(parkGen, armed);
            IOLog("BALDUR Touch: DT2W sleep park gen=%u (%s)\n",
                  parkGen, armed ? "0x13 armed" : "arm failed");
            if (armed) {
                while (gDt2wPark.workerShouldStayParked(parkGen)) {
                    IOSleep(10);
                }
            }
            const bool needRingReset = gDt2wState.needsRingReset();
            const bool needReload =
                (__atomic_exchange_n(&gDt2wReloadNeeded, 0u, __ATOMIC_ACQ_REL) != 0u) |
                gDt2wState.exitSleep();
            if (needRingReset || needReload) {
                const bool clkOk = verifyAndEnableSpiClocks();
                bool ringOk = true;
                if (gUseGpiDma && (needRingReset || gGpiDead ||
                                   gpiState(kGpiCh0) != 2u || gpiState(kGpiCh1) != 2u)) {
                    ringOk = clkOk && gpiInitRings();
                    gGpiDead = !ringOk;
                    gDt2wState.completeRingReset(ringOk);
                    IOLog("BALDUR Touch: DT2W wake GPI ring reset (clk=%u ring=%u)\n",
                          clkOk ? 1u : 0u, ringOk ? 1u : 0u);
                } else if (needRingReset) {
                    gDt2wState.completeRingReset(clkOk);
                }
                if (needReload) {
                    IOSleep(60);
                    bool fwReady = false;
                    if (clkOk && ringOk) {
                        if (cachedFw && fwLen) {
                            if (nvtUploadFirmware(cachedFw, fwLen) &&
                                nvtSetPage(kNvtEventBuf) == 0) {
                                fwReady = true;
                            }
                        } else if (nvtAlreadyRunning() && nvtSetPage(kNvtEventBuf) == 0) {
                            fwReady = true;
                        }
                    }
                    // NEVER let a later page-select overwrite a failed firmware upload!
                    gDt2wState.completeReload(fwReady);
                    waitAllUp = true;
                    waitAllUpIdleSinceMs = nowMs();
                    IOLog("BALDUR Touch: DT2W wake resume -> firmware %s (reloads=%u needsRec=%u)\n",
                          fwReady ? "ready" : "recovery-pending",
                          gDt2wState.reloads,
                          gDt2wState.needsFirmwareRecovery() ? 1u : 0u);
                }
            }
            gDt2wPark.workerMarkExited(parkGen);
            continue;
        }
        // If a prior DT2W firmware reload or GPI ring reset failed, retry cleanly before resuming normal touch.
        if (gDt2wState.needsRingReset() || gDt2wState.needsFirmwareRecovery()) {
            const bool clkOk = verifyAndEnableSpiClocks();
            bool ringOk = !gUseGpiDma || (!gDt2wState.needsRingReset() && !gGpiDead);
            if (gUseGpiDma && (gDt2wState.needsRingReset() || gGpiDead)) {
                ringOk = clkOk && gpiInitRings();
                gGpiDead = !ringOk;
                gDt2wState.completeRingReset(ringOk);
            } else if (gDt2wState.needsRingReset()) {
                gDt2wState.completeRingReset(clkOk);
            }
            if (gDt2wState.needsFirmwareRecovery() && clkOk && ringOk) {
                bool fwReady = false;
                if (cachedFw && fwLen) {
                    fwReady = nvtUploadFirmware(cachedFw, fwLen) && (nvtSetPage(kNvtEventBuf) == 0);
                } else {
                    fwReady = nvtAlreadyRunning() && (nvtSetPage(kNvtEventBuf) == 0);
                }
                gDt2wState.completeReload(fwReady);
                if (fwReady) {
                    waitAllUp = true;
                    waitAllUpIdleSinceMs = nowMs();
                    IOLog("BALDUR Touch: DT2W deferred recovery succeeded (reloads=%u)\n", gDt2wState.reloads);
                }
            }
            if (gDt2wState.needsRingReset() || gDt2wState.needsFirmwareRecovery()) {
                IOSleep(100);
                continue;
            }
        }
        const bool extActive = (baldur_ext_display_active != nullptr) && baldur_ext_display_active();
        const bool blDark = (baldur_backlight_is_dark != nullptr) && baldur_backlight_is_dark();
        const bool touchMuted =
            (__atomic_load_n(&gTouchDisable, __ATOMIC_ACQUIRE) != 0u) ||
            (__atomic_load_n(&gTouchAutoMute, __ATOMIC_ACQUIRE) != 0u && extActive && blDark);
        if (touchMuted) {
            if (!wasMuted) {
                wasMuted = true;
                waitAllUp = false;
                if (nativeDigitizer) {
                    pendingNativeCancel = {};
                    pendingNativeCancelIdx = 0;
                    pendingNativeCancelRetries = 0;
                    baldurtouch::nativeCancel(nativeRouter, pendingNativeCancel);
                    if (!emitNativeCancelWithRetry(hidDev, reportDesc, reportBytes,
                                                   pendingNativeCancel, totalReports,
                                                   pendingNativeCancelIdx)) {
                        pendingNativeCancelRetries = 1u;
                    }
                } else {
                    pendingLegacyCancel = {};
                    pendingLegacyCancelIdx = 0;
                    pendingLegacyCancelRetries = 0;
                    if (hadContacts) {
                        pendingLegacyCancel.count = 0u;
                        pendingLegacyCancel.push(0u, gesture.lastX, gesture.lastY, gesture.width, gesture.height);
                        if (!emitGestureCancelWithRetry(hidDev, reportDesc, reportBytes,
                                                        pendingLegacyCancel, totalReports,
                                                        pendingLegacyCancelIdx)) {
                            pendingLegacyCancelRetries = 1u;
                        }
                    }
                    baldurtouch::gestureReset(gesture, gcfg, dims.width, dims.height);
                }
                hadContacts = false;
                legacyDirectTouch = false;
                gTouchReports = totalReports;
                IOLog("BALDUR Touch: muted (disable=%u auto=%u ext=%u dark=%u)\n",
                      __atomic_load_n(&gTouchDisable, __ATOMIC_ACQUIRE),
                      __atomic_load_n(&gTouchAutoMute, __ATOMIC_ACQUIRE),
                      extActive ? 1u : 0u, blDark ? 1u : 0u);
            } else {
                /* Retry any HID cancel/release report that failed on mute entry. */
                if (nativeDigitizer && pendingNativeCancelIdx < pendingNativeCancel.count &&
                    pendingNativeCancelRetries < kMaxCancelRetries) {
                    if (!emitNativeCancelWithRetry(hidDev, reportDesc, reportBytes,
                                                   pendingNativeCancel, totalReports,
                                                   pendingNativeCancelIdx)) {
                        ++pendingNativeCancelRetries;
                    }
                    gTouchReports = totalReports;
                } else if (!nativeDigitizer && pendingLegacyCancelIdx < pendingLegacyCancel.count &&
                           pendingLegacyCancelRetries < kMaxCancelRetries) {
                    if (!emitGestureCancelWithRetry(hidDev, reportDesc, reportBytes,
                                                    pendingLegacyCancel, totalReports,
                                                    pendingLegacyCancelIdx)) {
                        ++pendingLegacyCancelRetries;
                    }
                    gTouchReports = totalReports;
                }
            }
            IOSleep(50);
            continue;
        }
        if (wasMuted) {
            /* Flush any remaining cancel/release report before resuming active touch.
             * Never discard unfinished cancel reports on HID failure (P2-1): keep
             * pending indices intact and retry below until delivered or explicitly reset. */
            if (nativeDigitizer && pendingNativeCancelIdx < pendingNativeCancel.count) {
                (void)emitNativeCancelWithRetry(hidDev, reportDesc, reportBytes,
                                                pendingNativeCancel, totalReports,
                                                pendingNativeCancelIdx);
            } else if (!nativeDigitizer && pendingLegacyCancelIdx < pendingLegacyCancel.count) {
                (void)emitGestureCancelWithRetry(hidDev, reportDesc, reportBytes,
                                                 pendingLegacyCancel, totalReports,
                                                 pendingLegacyCancelIdx);
            }
            wasMuted = false;
            waitAllUp = true;
            waitAllUpIdleSinceMs = nowMs();
            gTouchReports = totalReports;
            IOLog("BALDUR Touch: unmuted (waiting for cancel flush & all-up frame)\n");
        }

        const bool hasPendingCancel = nativeDigitizer
            ? (pendingNativeCancelIdx < pendingNativeCancel.count)
            : (pendingLegacyCancelIdx < pendingLegacyCancel.count);
        if (hasPendingCancel) {
            bool cancelDone = false;
            if (nativeDigitizer) {
                cancelDone = emitNativeCancelWithRetry(hidDev, reportDesc, reportBytes,
                                                       pendingNativeCancel, totalReports,
                                                       pendingNativeCancelIdx);
            } else {
                cancelDone = emitGestureCancelWithRetry(hidDev, reportDesc, reportBytes,
                                                        pendingLegacyCancel, totalReports,
                                                        pendingLegacyCancelIdx);
            }
            gTouchReports = totalReports;
            waitAllUpIdleSinceMs = nowMs();
            if (!cancelDone) {
                IOSleep(10);
                continue;
            }
        }

        const uint32_t wantRot = __atomic_load_n(&gTouchRotateDeg, __ATOMIC_ACQUIRE);
        if (wantRot != rotateDeg) {
            const uint64_t rotNow = nowMs();
            pendingNativeCancel = {};
            pendingNativeCancelIdx = 0;
            pendingLegacyCancel = {};
            pendingLegacyCancelIdx = 0;
            if (nativeDigitizer) {
                baldurtouch::NativeOut cout;
                baldurtouch::nativeCancel(nativeRouter, cout);
                emitNativeReports(hidDev, reportDesc, reportBytes, cout, totalReports);
            } else if (hadContacts) {
                baldurtouch::GestureOut gout;
                baldurtouch::gestureUpdate(gesture, nullptr, 0u, rotNow, gout);
                emitGestureReports(hidDev, reportDesc, reportBytes, gout, totalReports);
            }
            rotateDeg = wantRot;
            dims = baldurtouch::rotateTouchPoint(rotateDeg, 0, 0);
            baldurtouch::gestureReset(gesture, gcfg, dims.width, dims.height);
            hadContacts = false;
            legacyDirectTouch = false;
            gTouchReports = totalReports;
            IOLog("BALDUR Touch: applied rot=%u logical=%dx%d\n", rotateDeg, dims.width, dims.height);
        }
        const uint32_t pinLevel = rd32(gPinMap[4].va + 4u) & 1u;
        const bool irqActive = (pinLevel == irqActiveLevel);
        const uint64_t now = nowMs();

        if (irqActive || pollAlways) {
            bzero(gPointData, sizeof(gPointData));
            gPointData[0] = 0;
            if (nvtSpiRead(gPointData, sizeof(gPointData)) == 0) {
                if (isRecoveryFrame(gPointData)) {
                    pendingNativeCancel = {};
                    pendingNativeCancelIdx = 0;
                    pendingLegacyCancel = {};
                    pendingLegacyCancelIdx = 0;
                    if (nativeDigitizer) {
                        baldurtouch::NativeOut cout;
                        baldurtouch::nativeCancel(nativeRouter, cout);
                        emitNativeReports(hidDev, reportDesc, reportBytes, cout, totalReports);
                        hadContacts = false;
                    } else if (hadContacts) {
                        hadContacts = false;
                        baldurtouch::GestureOut out;
                        baldurtouch::gestureUpdate(gesture, nullptr, 0u, now, out);
                        emitGestureReports(hidDev, reportDesc, reportBytes, out, totalReports);
                        legacyDirectTouch = false;
                        gesture.cfg.gestures = gcfg.gestures;
                    }
                    gTouchReports = totalReports;
                    if (cachedFw && fwLen && nvtUploadFirmware(cachedFw, fwLen)) {
                        (void)nvtSetPage(kNvtEventBuf);
                    }
                    IOSleep(10);
                    continue;
                }

                if (validChecksum(gPointData)) {
                    ++totalPackets;
                    gTouchPackets = totalPackets;
                    lastPacketMs = now;

                    bool seenSlot[kNvtMaxTouches] = {};
                    baldurtouch::GestureContact legContacts[kNvtMaxTouches];
                    baldurtouch::NativeContact natContacts[kNvtMaxTouches];
                    int32_t physX[kNvtMaxTouches] = {};
                    int32_t physY[kNvtMaxTouches] = {};
                    unsigned count = 0;

                    for (unsigned i = 0; i < kNvtMaxTouches; ++i) {
                        const unsigned off = 1u + kNvtTouchRecLen * i;
                        const uint8_t status = gPointData[off] & 0x7u;
                        const uint8_t rawId = uint8_t((gPointData[off] >> 3) - 1u);
                        const bool isPalm = (status == 6u);
                        if (rawId >= kNvtMaxTouches || (status != 1u && status != 2u && !isPalm) || seenSlot[rawId]) {
                            continue;
                        }
                        const uint32_t rx = (uint32_t(gPointData[off + 1u]) << 8) | gPointData[off + 2u];
                        const uint32_t ry = (uint32_t(gPointData[off + 3u]) << 8) | gPointData[off + 4u];
                        if (!isPalm && (rx > uint32_t(kRawMaxX) || ry > uint32_t(kRawMaxY))) {
                            continue;
                        }
                        seenSlot[rawId] = true;

                        const int32_t px = int32_t((uint64_t(rx) * uint64_t(baldurtouch::kPanelWidth - 1)) /
                                                   uint64_t(kRawMaxX));
                        const int32_t py = int32_t((uint64_t(ry) * uint64_t(baldurtouch::kPanelHeight - 1)) /
                                                   uint64_t(kRawMaxY));
                        const baldurtouch::LogicalPoint lp = baldurtouch::rotateTouchPoint(rotateDeg, px, py);
                        physX[count] = px;
                        physY[count] = py;
                        legContacts[count] = baldurtouch::GestureContact{uint8_t(rawId + 1u), lp.x, lp.y};
                        natContacts[count] = baldurtouch::NativeContact{uint8_t(rawId + 1u), isPalm, lp.x, lp.y};
                        ++count;
                    }

                    // Suppress charger/ESD ghost-touch floods (>=7 simultaneous touches)
                    // so plugging a power bank or noisy adapter never injects phantom clicks.
                    // Always fall through to the unified sleep path so IRQ-low storms never spin.
                    bool suppressed = false;
                    if (count >= kNoiseFloodThreshold) {
                        noiseSuppressUntilMs = now + kNoiseCooldownMs;
                        ++noiseFloodCount;
                        if (noiseFloodCount <= 8u || (noiseFloodCount % 64u) == 0u) {
                            IOLog("BALDUR Touch: noise flood suppressed (count=%u total=%u)\n",
                                  count, noiseFloodCount);
                        }
                        if (hadContacts) {
                            hadContacts = false;
                            if (nativeDigitizer) {
                                baldurtouch::NativeOut cout;
                                baldurtouch::nativeCancel(nativeRouter, cout);
                                emitNativeReports(hidDev, reportDesc, reportBytes, cout, totalReports);
                            } else {
                                /* Reset legacy gesture state without synthesizing a click. */
                                baldurtouch::GestureOut gout;
                                gout.count = 0u;
                                gout.push(0u, gesture.lastX, gesture.lastY, gesture.width, gesture.height);
                                emitGestureReports(hidDev, reportDesc, reportBytes, gout, totalReports);
                                baldurtouch::gestureReset(gesture, gcfg, dims.width, dims.height);
                                legacyDirectTouch = false;
                            }
                            gTouchReports = totalReports;
                        }
                        suppressed = true;
                    } else if (now < noiseSuppressUntilMs) {
                        suppressed = true;
                    }

                    if (waitAllUp) {
                        if (count == 0u) {
                            waitAllUp = false;
                        } else {
                            waitAllUpIdleSinceMs = now;
                            suppressed = true;
                        }
                    }

                    if (!suppressed && nativeDigitizer) {
                        if (count > 0u || hadContacts) {
                            baldurtouch::NativeOut nout;
                            baldurtouch::nativeUpdate(nativeRouter, natContacts, count,
                                                      dims.width, dims.height, nout);
                            hadContacts = baldurtouch::nativeHasActive(nativeRouter);
                            if (nout.count > 0u) {
                                const bool sendNow = nout.stateChanged ||
                                                     (nout.moved && (now - lastNativeMoveMs) >= kNativeMoveMinMs);
                                if (sendNow) {
                                    emitNativeReports(hidDev, reportDesc, reportBytes, nout, totalReports);
                                    lastNativeMoveMs = now;
                                    gTouchReports = totalReports;
                                }
                            }
                            if (totalPackets == 1u && count > 0u) {
                                IOLog("BALDUR Touch: first native contact (count=%u reports=%llu)\n",
                                      count, (unsigned long long)totalReports);
                            }
                        }
                    } else if (!suppressed && (count > 0u || hadContacts)) {
                        if (!hadContacts && count == 1u &&
                            baldur_kbd_in_direct_rect(physX[0], physY[0])) {
                            legacyDirectTouch = true;
                            gesture.cfg.gestures = false;
                        }
                        hadContacts = (count > 0u);
                        baldurtouch::GestureOut out;
                        baldurtouch::gestureUpdate(gesture, legContacts, count, now, out);
                        emitGestureReports(hidDev, reportDesc, reportBytes, out, totalReports);
                        if (!hadContacts && legacyDirectTouch) {
                            legacyDirectTouch = false;
                            gesture.cfg.gestures = gcfg.gestures;
                        }
                        gTouchReports = totalReports;
                        if (totalPackets == 1u && count > 0u) {
                            IOLog("BALDUR Touch: first contact (count=%u reports=%llu)\n",
                                  count, (unsigned long long)totalReports);
                        }
                    }
                }
            }
            if (irqActive) {
                IOSleep(2);
                continue;
            }
        }

        if (waitAllUp && !irqActive && (now - waitAllUpIdleSinceMs) >= kWaitAllUpIdleMs) {
            waitAllUp = false;
        }

        if (hadContacts) {
            if ((now - lastPacketMs) >= 40u) {
                hadContacts = false;
                if (nativeDigitizer) {
                    baldurtouch::NativeOut nout;
                    baldurtouch::nativeUpdate(nativeRouter, nullptr, 0u, dims.width, dims.height, nout);
                    emitNativeReports(hidDev, reportDesc, reportBytes, nout, totalReports);
                } else {
                    baldurtouch::GestureOut out;
                    baldurtouch::gestureUpdate(gesture, nullptr, 0u, now, out);
                    emitGestureReports(hidDev, reportDesc, reportBytes, out, totalReports);
                    if (legacyDirectTouch) {
                        legacyDirectTouch = false;
                        gesture.cfg.gestures = gcfg.gestures;
                    }
                }
                gTouchReports = totalReports;
            } else if (!nativeDigitizer) {
                baldurtouch::GestureOut out;
                baldurtouch::gestureTick(gesture, now, out);
                emitGestureReports(hidDev, reportDesc, reportBytes, out, totalReports);
                gTouchReports = totalReports;
            }
        }
        const uint32_t idleMs = hadContacts ? 2u : (((now - lastPacketMs) >= 3000u) ? 16u : 4u);
        IOSleep(idleMs);
    }
}

}  // namespace

extern "C" void baldur_touch_force_enable(void)
{
    const uint32_t prev = __atomic_exchange_n(&gTouchDisable, 0u, __ATOMIC_ACQ_REL);
    if (prev != 0u) {
        IOLog("BALDUR Touch: force enabled (cleared disable)\n");
    }
}

extern "C" bool baldur_touch_dt2w_enabled(void)
{
    return baldurtouch::canArmDt2w(
        __atomic_load_n(&gDt2wBootEnabled, __ATOMIC_ACQUIRE) != 0u,
        __atomic_load_n(&gTouchActive, __ATOMIC_ACQUIRE) != 0u,
        gUseGpiDma);
}

extern "C" uint32_t baldur_touch_dt2w_irq_active_level(void)
{
    return __atomic_load_n(&gDt2wIrqActiveLevel, __ATOMIC_ACQUIRE);
}

extern "C" bool baldur_touch_dt2w_enter_sleep(void)
{
    if (!gUseGpiDma) {
        static volatile uint32_t gLoggedNoGpiArm = 0u;
        if (__atomic_exchange_n(&gLoggedNoGpiArm, 1u, __ATOMIC_ACQ_REL) == 0u) {
            IOLog("BALDUR Touch: DT2W arm rejected (GPI DMA inactive; non-GPI FIFO has no 20ms deadline)\n");
        }
        return false;
    }
    if (!baldur_touch_dt2w_enabled()) {
        return false;
    }
    const uint32_t gen = gDt2wPark.beginRequest();
    for (unsigned waited = 0u; waited < 200u; waited += 5u) {
        const uint32_t res = gDt2wPark.pollParked(gen);
        if (res == 1u) {
            return true;
        }
        if (res == 2u) {
            gDt2wPark.cancelRequest(gen);
            for (unsigned ex = 0u; ex < 200u && !gDt2wPark.isWorkerClearedOf(gen); ex += 5u) {
                IOSleep(5);
            }
            return false;
        }
        IOSleep(5);
    }
    gDt2wPark.cancelRequest(gen);
    for (unsigned ex = 0u; ex < 200u && !gDt2wPark.isWorkerClearedOf(gen); ex += 5u) {
        IOSleep(5);
    }
    IOLog("BALDUR Touch: DT2W sleep park timeout (gen=%u cleared=%u) -> leaving DT2W disarmed\n",
          gen, gDt2wPark.isWorkerClearedOf(gen) ? 1u : 0u);
    return false;
}

// True only while the touch worker is actually parked in 0x13 wakeup-gesture
// mode and the DT2W state machine is still armed. Called from BaldurSleep's
// WillSleep (serialized PM work loop) so a DarkWake -> Maintenance Sleep
// re-entry re-arms PDC pin 104 / INTID 647 without parking NT36536 again.
extern "C" bool baldur_touch_dt2w_is_parked(void)
{
    return baldurtouch::dt2wParkedArmed(gDt2wPark, gDt2wState);
}

// Called on CPU0 alone with interrupts masked during ArmCpu sleepBootWait().
// Zero IOLog, zero locks, zero allocs.
// Returns +1 (DoubleTap -> wake), 0 (ignore), or -1 (storm/timeout -> caller masks PDC pin 104 + INTID 647).
extern "C" int baldur_touch_dt2w_sleep_check(uint8_t *outKind, uint8_t *outGid)
{
    if (!gDt2wPark.isParkedAndArmed() || !gDt2wState.isArmed()) {
        if (outKind) *outKind = 0u;
        if (outGid) *outGid = 0u;
        return 0;
    }
    uint8_t frame[baldurtouch::kDt2wGestureFrameBytes];
    const int spiRc = nvtReadGestureFrameSleepQuiet(frame);
    baldurtouch::GestureKind kind = baldurtouch::GestureKind::InvalidLen;
    uint8_t gid = 0u;
    int decision = 0;
    if (spiRc == -110 || spiRc == -5) {
        // First GPI timeout or ring error: disable DT2W for the rest of this sleep cycle
        // and flag ringNeedsReset so touchWorker resets the GPI ring + verifies clocks on wake.
        decision = gDt2wState.onSleepSpiTimeout(&kind, &gid);
    } else {
        decision = gDt2wState.onSleepFrame(frame, sizeof(frame), spiRc == 0, &kind, &gid);
    }
    if (outKind) *outKind = static_cast<uint8_t>(kind);
    if (outGid) *outGid = gid;
    return decision;
}

extern "C" void baldur_touch_dt2w_exit_sleep(bool wokeByTouch)
{
    (void)wokeByTouch;
    if (__atomic_load_n(&gDt2wBootEnabled, __ATOMIC_ACQUIRE) == 0u) {
        return;
    }
    const bool hadReq = gDt2wPark.releaseAny();
    if (hadReq || gDt2wState.isArmed() || gDt2wState.needsFirmwareRecovery() || gDt2wState.needsRingReset()) {
        __atomic_store_n(&gDt2wReloadNeeded, 1u, __ATOMIC_RELEASE);
    }
}

extern "C" void baldur_touch_dt2w_stats(uint32_t *outEnabled, uint32_t *outArmed,
                                        uint32_t *outWakes, uint32_t *outIgnored,
                                        uint32_t *outStorms)
{
    if (outEnabled) *outEnabled = __atomic_load_n(&gDt2wBootEnabled, __ATOMIC_ACQUIRE);
    if (outArmed)   *outArmed   = gDt2wState.isArmed() ? 1u : 0u;
    if (outWakes)   *outWakes   = gDt2wState.storm.wakes;
    if (outIgnored) *outIgnored = gDt2wState.storm.ignored;
    if (outStorms)  *outStorms  = gDt2wState.storm.storms;
}

extern "C" void baldur_touch_diag(const char **outStep, uint32_t *outErr,
                                  uint32_t *outTrim, uint64_t *outPackets, uint64_t *outReports)
{
    if (outStep) *outStep = gTouchStep;
    if (outErr) *outErr = gTouchErr;
    if (outTrim) *outTrim = gTouchTrim;
    if (outPackets) *outPackets = gTouchPackets;
    if (outReports) *outReports = gTouchReports;
}

extern "C" void native_baldur_touch_start(void)
{
    uint32_t mode = 2u;
    if (!PE_parse_boot_argn("baldur-touch", &mode, sizeof(mode))) {
        mode = 2u;
    }
    uint32_t kbdEnabled = 1u;
    (void)PE_parse_boot_argn("baldur-kbd", &kbdEnabled, sizeof(kbdEnabled));
    uint32_t dt2wEnabled = 0u;
    (void)PE_parse_boot_argn("baldur-dt2w", &dt2wEnabled, sizeof(dt2wEnabled));
    const bool dt2wOn = (dt2wEnabled == 1u);
    gDt2wState.configure(dt2wOn);
    __atomic_store_n(&gDt2wBootEnabled, dt2wOn ? 1u : 0u, __ATOMIC_RELEASE);
    if (!mode && !kbdEnabled) {
        return;
    }
    if (__atomic_exchange_n(&gTouchStarted, 1u, __ATOMIC_ACQ_REL)) {
        return;
    }
    gTouchMode = mode;
    thread_t thread = nullptr;
    if (kernel_thread_start(touchWorker, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
        printf("BALDUR Touch: worker launched (baldur-touch=%u baldur-kbd=%u baldur-dt2w=%u)\n",
               mode, kbdEnabled, dt2wOn ? 1u : 0u);
    } else {
        printf("BALDUR Touch: worker launch failed\n");
    }
}
