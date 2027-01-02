// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P) Physical Buttons HID Driver.
//
// Hardware facts (verified from baldur-keys.dtsi & wuji ButtonProbe.cpp):
//   - Volume Up:   TLMM GPIO 101 (0x0f100000 + 101 * 0x1000 = 0x0f165000), active-low, pull-up
//   - Volume Down: PMK8850 pon_hlos@1300 (SID 0, PPID 0x013), RT_STS 0x10 bit 6 (RESIN)
//   - Power:       PMK8850 pon_hlos@1300 (SID 0, PPID 0x013), RT_STS 0x10 bit 7 (PWRKEY)
//   - SPMI v8 arbiter (qcom,canoe-spmi-pmic-arb):
//       core       = 0x0c400000 (version >= 0x80000000, FEATURES +4 bits 12:0 = bus 0 APID count)
//       chnl_map   = 0x0c403000 + 4*apid (bits 12:0 = PPID)
//       chnl_owner = 0x0c42a000 + 4*apid (bits 2:0 = EE owner)
//       obsrvr     = 0x0c4c0000 + 0x20*apid (EE 0 read-only observer; CMD +0, STATUS +8, RDATA0 +0x18)
//
// Read-only polling (20 ms active / 50 ms idle) avoids shared SPMI/PDC interrupt storms.
// Publishes a standard HID 1.11 Consumer Control device (Usage Page 0x0C, Usage 0x01) via
// BaldurHidDevice so macOS IOHIDEventDriver handles Volume Up (0xE9) & Volume Down (0xEA) natively.
// Power key HID reporting defaults to Vendor Defined 0xFF00:0x30 (baldur-buttons-power=1,
// handled by baldur-powerbuttond without racing macOS loginwindow's 0x0C:0x30 handler;
// pass baldur-buttons-power=0 to gate HID power events, or =2 for legacy Consumer 0x0C:0x30).
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSDictionary.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include <stdint.h>

#include "BaldurHidDevice.h"
#include "BaldurSleep.h"

SYSCTL_DECL(_kern);

extern "C" {
void baldur_buttons_probe(void);
void baldur_buttons_diag(int32_t *outStage, uint32_t *outPolls,
                         uint32_t *outReports, uint32_t *outMask);
void baldur_backlight_ensure_lit(void) __attribute__((weak_import));
void baldur_touch_force_enable(void) __attribute__((weak_import));
IOReturn armcpu_spi_attach_masked(uint32_t intid, void (*handler)(void *), void *context)
    __attribute__((weak_import));
IOReturn armcpu_spi_mask(uint32_t intid, bool masked) __attribute__((weak_import));
}

namespace {
constexpr uint64_t kSpmiCore      = 0x0c400000ULL;
constexpr uint64_t kSpmiChnlMap   = 0x0c403000ULL;
constexpr uint64_t kSpmiChnlOwner = 0x0c42a000ULL;
constexpr uint64_t kSpmiObsrvr    = 0x0c4c0000ULL;
constexpr uint64_t kSpmiChnls     = 0x0c900000ULL;
constexpr uint64_t kSpmiBus0Intr  = 0x0c8c0000ULL;
constexpr uint64_t kPdcBase       = baldur_sleep::kPdcBase;
constexpr uint64_t kTlmmGpio101   = 0x0f100000ULL + 0x1000ULL * 101ULL;

constexpr uint32_t kV8Min         = 0x80000000u;
constexpr uint32_t kMaxApids      = 8192u;
constexpr uint32_t kEe            = 0u;
constexpr uint32_t kPonPpid       = 0x013u;
constexpr uint32_t kObsStride     = 0x20u;
constexpr uint32_t kChnlStride    = 0x200u;
constexpr uint32_t kCmdOff        = 0x00u;
constexpr uint32_t kStatusOff     = 0x08u;
constexpr uint32_t kWdata0Off     = 0x10u;
constexpr uint32_t kAccEnableOff  = 0x100u;
constexpr uint32_t kIrqStatusOff  = 0x104u;
constexpr uint32_t kIrqClearOff   = 0x108u;
constexpr uint32_t kOpExtWritel   = 0u;

constexpr uint32_t kPdcPin        = baldur_sleep::kPdcPinSpmi0;
constexpr uint32_t kPdcVersionOff = 0x1000u;
constexpr uint32_t kPdcCfgOff     = 0x110u;
constexpr uint32_t kPdcBankOff    = 0x10u;
constexpr uint32_t kPdcLevelHigh  = 4u;
constexpr uint32_t kPdcEnable32   = 1u << 3;
constexpr uint32_t kSpmi0Intid    = baldur_sleep::kPowerWakeIntid;  // GIC SPI 746 -> INTID 778

constexpr uint8_t  kRegPerphType  = 0x04u;  // PON = 0x01
constexpr uint8_t  kRegPerphSub   = 0x05u;  // PON HLOS = 0x09
constexpr uint8_t  kRegRtSts      = 0x10u;
constexpr uint8_t  kRegSetType    = 0x11u;
constexpr uint8_t  kRegPolHigh    = 0x12u;
constexpr uint8_t  kRegPolLow     = 0x13u;
constexpr uint8_t  kRegLatchedClr = 0x14u;
constexpr uint8_t  kRegEnSet      = 0x15u;
constexpr uint8_t  kRegEnClr      = 0x16u;
constexpr uint8_t  kPowerBit      = 1u << 7;
constexpr uint8_t  kResinBit      = 1u << 6;
// Only clear the power-key wake bit owned by this driver; never clear other PON consumer bits.
constexpr uint8_t  kPonClearMask  = kPowerBit;

constexpr unsigned kPollActiveMs  = 20u;
constexpr unsigned kPollIdleMs    = 50u;
constexpr unsigned kIdleAfterMs   = 10000u;
constexpr unsigned kPowerMinMs    = 420u;
constexpr unsigned kRecoverHoldMs = 1500u;
constexpr unsigned kComboMaxGapMs = 250u;

constexpr uint8_t kReportId       = 1u;
constexpr uint8_t kBitPower       = 1u << 0;
constexpr uint8_t kBitVolUp       = 1u << 1;
constexpr uint8_t kBitVolDown     = 1u << 2;
constexpr uint8_t kBitVendorPower = 1u << 3;

// HID 1.11 Consumer Control (Usage Page 0x0C, Usage 0x01):
//   byte 0: Report ID (1)
//   byte 1: bit 0 = Consumer Power (0x0C:0x30, legacy baldur-buttons-power=2),
//           bit 1 = Volume Increment (0x0C:0xE9),
//           bit 2 = Volume Decrement (0x0C:0xEA),
//           bit 3 = Vendor Power (0xFF00:0x30, default baldur-buttons-power=1),
//           bits 4..7 = constant padding
constexpr uint8_t kButtonsDescriptor[] = {
    0x05, 0x0c,        // Usage Page (Consumer)
    0x09, 0x01,        // Usage (Consumer Control)
    0xa1, 0x01,        // Collection (Application)
    0x85, kReportId,   //   Report ID (1)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x75, 0x01,        //   Report Size (1)
    0x95, 0x03,        //   Report Count (3)
    0x09, 0x30,        //   Usage (Power)
    0x09, 0xe9,        //   Usage (Volume Increment)
    0x09, 0xea,        //   Usage (Volume Decrement)
    0x81, 0x02,        //   Input (Data, Variable, Absolute)
    0x06, 0x00, 0xff,  //   Usage Page (Vendor Defined 0xFF00)
    0x95, 0x01,        //   Report Count (1)
    0x09, 0x30,        //   Usage (0x30)
    0x81, 0x02,        //   Input (Data, Variable, Absolute)
    0x95, 0x04,        //   Report Count (4)
    0x81, 0x03,        //   Input (Constant, Variable, Absolute)
    0xc0               // End Collection
};

struct Window {
    IOMemoryMap *map = nullptr;
    volatile uint32_t *va = nullptr;
};

Window gCore, gMap, gOwner, gObs, gTlmm;
Window gChnls, gBus0Intr, gPdc;
uint32_t gApids = 0u;
uint32_t gPdcVer = 0u;
int gPonApid = -1;
bool gVolUpAvailable = false;
IOService *gHidDev = nullptr;

volatile int32_t gStage = 0;
volatile uint32_t gPolls = 0;
volatile uint32_t gReports = 0;
volatile uint32_t gPressedMask = 0;
volatile uint32_t gReadErrors = 0;
volatile uint32_t gDisplayRecoverSeq = 0;
volatile uint32_t gRescueReady = 0;
volatile uint32_t gSleepIrqAttached = 0;
baldur_sleep::WakeIrqGate gIrqGate = {};
IOLock *gWakeLock = nullptr;  // Serializes arm, rollback, disarm and worker retries.
volatile uint32_t gPendingPonRestore = 0;
volatile uint32_t gSleepIrqCount = 0;
volatile uint32_t gSleepForeignCleared = 0;
volatile uint32_t gSleepSpuriousCount = 0;

// Trivially zero-initialized POD state (emits zero __mod_init_func constructors).
IOLock *gSpmiLock = nullptr;
baldur_sleep::WakeIrqStormGuard gWakeIrq = {};
baldur_sleep::WakePowerSwallow gWakeSwallow = {};

struct PonIrqSavedConfig {
    bool valid;
    uint8_t setType;
    uint8_t polHigh;
    uint8_t polLow;
    uint8_t enMask;
    uint32_t accEnable;
};
PonIrqSavedConfig gSavedPonCfg = {};

bool gRecoverSysctlReg = false;
struct sysctl_oid gDisplayRecoverSeqOid;
struct sysctl_oid gRescueReadyOid;

IOLock *spmiLock() {
    IOLock *lock = __atomic_load_n(&gSpmiLock, __ATOMIC_ACQUIRE);
    if (lock) return lock;
    IOLock *cand = IOLockAlloc();
    if (!cand) return nullptr;
    if (__atomic_compare_exchange_n(&gSpmiLock, &lock, cand, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return cand;
    }
    IOLockFree(cand);
    return lock;
}

static int displayRecoverSeqSysctlHandler(struct sysctl_oid *oidp, void *arg1, int arg2,
                                          struct sysctl_req *req) {
    (void)oidp;
    (void)arg1;
    (void)arg2;
    uint32_t val = __atomic_load_n(&gDisplayRecoverSeq, __ATOMIC_ACQUIRE);
    return SYSCTL_OUT(req, &val, sizeof(val));
}

static int rescueReadySysctlHandler(struct sysctl_oid *oidp, void *arg1, int arg2,
                                    struct sysctl_req *req) {
    (void)oidp;
    (void)arg1;
    (void)arg2;
    uint32_t val = __atomic_load_n(&gRescueReady, __ATOMIC_ACQUIRE);
    return SYSCTL_OUT(req, &val, sizeof(val));
}

void registerDisplayRecoverSysctl() {
    if (gRecoverSysctlReg) return;
    gDisplayRecoverSeqOid.oid_parent = &sysctl__kern_children;
    gDisplayRecoverSeqOid.oid_number = OID_AUTO;
    gDisplayRecoverSeqOid.oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gDisplayRecoverSeqOid.oid_name = "baldur_display_recover_seq";
    gDisplayRecoverSeqOid.oid_handler = displayRecoverSeqSysctlHandler;
    gDisplayRecoverSeqOid.oid_fmt = "IU";
    gDisplayRecoverSeqOid.oid_descr = "";
    gDisplayRecoverSeqOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gDisplayRecoverSeqOid);

    gRescueReadyOid.oid_parent = &sysctl__kern_children;
    gRescueReadyOid.oid_number = OID_AUTO;
    gRescueReadyOid.oid_kind = static_cast<int>(CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gRescueReadyOid.oid_name = "baldur_buttons_rescue_ready";
    gRescueReadyOid.oid_handler = rescueReadySysctlHandler;
    gRescueReadyOid.oid_fmt = "IU";
    gRescueReadyOid.oid_descr = "";
    gRescueReadyOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gRescueReadyOid);

    gRecoverSysctlReg = true;
}

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

uint64_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

int findApid(uint32_t ppid, uint32_t count) {
    int found = -1;
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t m = gMap.va[i];
        if (!m || (m & 0x1fffu) != ppid) continue;
        if (found < 0 || (gOwner.va[i] & 7u) == 0u) {
            found = (int)i;
        }
    }
    return found;
}

int spmiObsRead8Locked(int apid, uint8_t reg, uint8_t *out) {
    if (!gObs.va || apid < 0) return -3;
    volatile uint32_t *ch = gObs.va + ((uint64_t)apid * kObsStride) / 4u;
    // EXT_READL (op=1) at byte_addr=reg, byte_count=0 (1 byte)
    ch[0] = (1u << 27) | ((uint32_t)reg << 4);
    __asm__ volatile("dsb osh" ::: "memory");
    IODelay(5);
    for (unsigned n = 0; n < 10000u; ++n) {
        const uint32_t s = ch[0x08 / 4u];
        if (s & 1u) {
            if (s & 0x0eu) return -5;
            *out = (uint8_t)(ch[0x18 / 4u] & 0xffu);
            return 0;
        }
    }
    return -60;
}

int spmiObsRead8(int apid, uint8_t reg, uint8_t *out) {
    IOLock *lock = spmiLock();
    if (!lock) return -12;
    IOLockLock(lock);
    const int rc = spmiObsRead8Locked(apid, reg, out);
    IOLockUnlock(lock);
    return rc;
}

inline void sleepMmioBarrier() {
    __asm__ volatile("dsb sy" ::: "memory");
}

inline volatile uint32_t *apidChnlReg(uint32_t apid, uint32_t off) {
    return gChnls.va + ((uint64_t)apid * kChnlStride + off) / 4u;
}

int spmiWrite8Locked(int apid, uint8_t reg, uint8_t val) {
    if (!gChnls.va || apid < 0) return -3;
    volatile uint32_t *ch = gChnls.va + ((uint64_t)(uint32_t)apid * kChnlStride) / 4u;
    ch[kWdata0Off / 4u] = val;
    ch[kCmdOff / 4u] = (kOpExtWritel << 27) | ((uint32_t)reg << 4);
    sleepMmioBarrier();
    for (unsigned n = 0; n < 20000u; ++n) {
        const uint32_t s = ch[kStatusOff / 4u];
        if (s & 1u) {
            return (s & 0x0eu) ? -5 : 0;
        }
    }
    return -60;
}

// The observer may poll a fallback mapping. Writing a wake configuration
// requires exactly one IRQ mapping (bit 31) and one EE0 writer, both ours.
bool ponWakeOwned() {
    if (!gMap.va || !gOwner.va || gPonApid < 0 || (uint32_t)gPonApid >= gApids) return false;
    unsigned irqs = 0u, writers = 0u;
    for (uint32_t apid = 0; apid < gApids; ++apid) {
        const uint32_t map = gMap.va[apid];
        if ((map & 0x1fffu) != kPonPpid) continue;
        const bool irq = (map >> 31) != 0u;
        const bool writer = (gOwner.va[apid] & 7u) == kEe;
        if ((int)apid == gPonApid && (!irq || !writer)) return false;
        irqs += irq;
        writers += writer;
    }
    return (gMap.va[gPonApid] & 0x1fffu) == kPonPpid && irqs == 1u && writers == 1u;
}

bool wakeLineFree() {
    if (!gBus0Intr.va || !gChnls.va || gPonApid < 0 || (uint32_t)gPonApid >= gApids) return false;
    for (uint32_t w = 0u; w * 32u < gApids; ++w) {
        uint32_t pending = gBus0Intr.va[(0x1000u * kEe) / 4u + w];
        if (w == (uint32_t)gPonApid / 32u) pending &= ~(1u << ((uint32_t)gPonApid % 32u));
        if (pending) return false;
    }
    return (*apidChnlReg((uint32_t)gPonApid, kIrqStatusOff) & ~uint32_t(kPonClearMask)) == 0u;
}

void maskPdcPin1() {
    if (!gPdc.va || !gPdcVer) return;
    if (gPdcVer >= 0x30200u) {
        gPdc.va[(kPdcCfgOff + 4u * kPdcPin) / 4u] &= ~kPdcEnable32;
    } else {
        gPdc.va[(kPdcBankOff + 4u * (kPdcPin / 32u)) / 4u] &= ~(1u << (kPdcPin % 32u));
    }
    sleepMmioBarrier();
}

void tripWakeIrqStorm() {
    gIrqGate.close();
    // Primary-IRQ-safe: pure MMIO + atomic stores only (zero lock, alloc, IOLog, or sleep).
    maskPdcPin1();
    if (armcpu_spi_mask) {
        (void)armcpu_spi_mask(kSpmi0Intid, true);
    }
    __atomic_store_n(&gPendingPonRestore, 1u, __ATOMIC_RELEASE);
    baldur_sleep_on_wake_irq_lost();
}

bool enablePdcPin1() {
    if (!gPdc.va || !gPdcVer) return false;
    const uint32_t cfgIdx = (kPdcCfgOff + 4u * kPdcPin) / 4u;
    const uint32_t bankIdx = (kPdcBankOff + 4u * (kPdcPin / 32u)) / 4u;
    uint32_t rb = 0u;
    bool ok = false;
    if (gPdcVer >= 0x30200u) {
        gPdc.va[cfgIdx] = (gPdc.va[cfgIdx] & ~0xfu) | kPdcEnable32 | kPdcLevelHigh;
        sleepMmioBarrier();
        rb = gPdc.va[cfgIdx];
        ok = (rb & 0xfu) == (kPdcEnable32 | kPdcLevelHigh);
    } else {
        gPdc.va[cfgIdx] = (gPdc.va[cfgIdx] & ~7u) | kPdcLevelHigh;
        gPdc.va[bankIdx] |= (1u << (kPdcPin % 32u));
        sleepMmioBarrier();
        rb = gPdc.va[cfgIdx];
        ok = ((rb & 7u) == kPdcLevelHigh) &&
             ((gPdc.va[bankIdx] & (1u << (kPdcPin % 32u))) != 0u);
    }
    printf("BALDUR Buttons: PDC pin %u ver=0x%x cfg_rb=0x%x (%s)\n",
           kPdcPin, gPdcVer, rb, ok ? "enabled" : "refused");
    return ok;
}

void restorePonPowerIrqLocked(int apid) {
    if (!gSavedPonCfg.valid || apid < 0 || !gChnls.va) return;
    if ((gSavedPonCfg.enMask & kPowerBit) == 0u) {
        (void)spmiWrite8Locked(apid, kRegEnClr, kPowerBit);
    }
    (void)spmiWrite8Locked(apid, kRegSetType, gSavedPonCfg.setType);
    (void)spmiWrite8Locked(apid, kRegPolHigh, gSavedPonCfg.polHigh);
    (void)spmiWrite8Locked(apid, kRegPolLow, gSavedPonCfg.polLow);
    (void)spmiWrite8Locked(apid, kRegLatchedClr, kPonClearMask);
    *apidChnlReg((uint32_t)apid, kIrqClearOff) = kPonClearMask;
    *apidChnlReg((uint32_t)apid, kAccEnableOff) = gSavedPonCfg.accEnable;
    sleepMmioBarrier();
}

// Caller holds gWakeLock. A late, already acknowledged interrupt cannot
// acquire the channel after close(), even if GIC masking has not taken effect.
bool stopWakeLocked() {
    gIrqGate.close();
    maskPdcPin1();
    if (armcpu_spi_mask && __atomic_load_n(&gSleepIrqAttached, __ATOMIC_ACQUIRE))
        (void)armcpu_spi_mask(kSpmi0Intid, true);
    return gWakeIrq.drain_and_disarm(gIrqGate, gPendingPonRestore,
                                     [](unsigned us) { IODelay(us); });
}

void restoreWakeLocked() {
    if (!stopWakeLocked()) return;
    IOLock *lock = spmiLock();
    if (!lock) {
        __atomic_store_n(&gPendingPonRestore, 1u, __ATOMIC_RELEASE);
        return;
    }
    IOLockLock(lock);
    restorePonPowerIrqLocked(gPonApid);
    IOLockUnlock(lock);
    __atomic_store_n(&gPendingPonRestore, 0u, __ATOMIC_RELEASE);
}

int armPonPowerIrqLocked(int apid) {
    for (unsigned attempt = 0; attempt < 4u; ++attempt) {
        uint8_t type = 0, high = 0, low = 0, en = 0;
        int rc = spmiObsRead8Locked(apid, kRegSetType, &type);
        if (!rc) rc = spmiObsRead8Locked(apid, kRegPolHigh, &high);
        if (!rc) rc = spmiObsRead8Locked(apid, kRegPolLow, &low);
        if (!rc) rc = spmiObsRead8Locked(apid, kRegEnSet, &en);
        if (!rc && !gSavedPonCfg.valid) {
            gSavedPonCfg.setType = type;
            gSavedPonCfg.polHigh = high;
            gSavedPonCfg.polLow = low;
            gSavedPonCfg.enMask = en;
            gSavedPonCfg.accEnable = *apidChnlReg((uint32_t)apid, kAccEnableOff);
            gSavedPonCfg.valid = true;
        }
        if (!rc) rc = spmiWrite8Locked(apid, kRegSetType, (uint8_t)(type | kPowerBit));
        if (!rc) rc = spmiWrite8Locked(apid, kRegPolHigh, (uint8_t)(high | kPowerBit));
        if (!rc) rc = spmiWrite8Locked(apid, kRegPolLow, (uint8_t)(low | kPowerBit));
        if (!rc) rc = spmiWrite8Locked(apid, kRegLatchedClr, kPonClearMask);
        if (!rc) rc = spmiWrite8Locked(apid, kRegEnSet, kPowerBit);
        if (!rc) {
            *apidChnlReg((uint32_t)apid, kIrqClearOff) = kPonClearMask;
            *apidChnlReg((uint32_t)apid, kAccEnableOff) = gSavedPonCfg.accEnable | 1u;
            sleepMmioBarrier();
            uint8_t enabled = 0u;
            if ((*apidChnlReg((uint32_t)apid, kAccEnableOff) & 1u) &&
                !spmiObsRead8Locked(apid, kRegEnSet, &enabled) && (enabled & kPowerBit)) return 0;
        }
        IODelay(5000);
    }
    restorePonPowerIrqLocked(apid);
    return -1;
}

// Primary IRQ handler for INTID 778 (only attached when platform-sleep=1).
// Clears strictly our own kPonClearMask bit on PON and verifies write + readback;
// any foreign APID, status==0, non-power bit, or failed latch clear counts toward
// the 1000/s storm breaker, which masks BOTH PDC pin 1 and GIC INTID 778 and revokes
// the wake source via baldur_sleep_on_wake_irq_lost().
void buttonsSleepIrq(void *) {
    if (!gIrqGate.enter()) return;
    if (!gBus0Intr.va || !gChnls.va) {
        gIrqGate.leave();
        return;
    }
    bool madeProgress = false;
    const uint32_t eeWords = (0x1000u * kEe) / 4u;
    for (uint32_t word = 0; word * 32u < gApids; ++word) {
        uint32_t pending = gBus0Intr.va[eeWords + word];
        while (pending) {
            const int apid = (int)(word * 32u + (uint32_t)__builtin_ctz(pending));
            pending &= pending - 1u;
            if ((uint32_t)apid >= gApids) break;
            if (apid != gPonApid) {
                // Never blindly clear foreign APIDs (preserves other SPMI consumers' events).
                __atomic_fetch_add(&gSleepForeignCleared, 1u, __ATOMIC_RELAXED);
                continue;
            }
            const uint32_t status = *apidChnlReg((uint32_t)apid, kIrqStatusOff);
            const uint32_t ownBits = status & kPonClearMask;
            if (ownBits != 0u) {
                const int clrRc = spmiWrite8Locked(apid, kRegLatchedClr, static_cast<uint8_t>(ownBits));
                *apidChnlReg((uint32_t)apid, kIrqClearOff) = ownBits;
                sleepMmioBarrier();
                const uint32_t statusAfter = *apidChnlReg((uint32_t)apid, kIrqStatusOff);
                if (clrRc == 0 && (statusAfter & ownBits) == 0u) {
                    madeProgress = true;
                }
            }
        }
    }
    sleepMmioBarrier();

    uint64_t now = 0ULL, freq = 0ULL;
    __asm__ volatile("mrs %0, cntpct_el0" : "=r"(now));
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(freq));
    const bool tripped = gWakeIrq.record_isr(madeProgress, now, freq);
    if (!madeProgress) {
        __atomic_fetch_add(&gSleepSpuriousCount, 1u, __ATOMIC_RELAXED);
        if (tripped) {
            tripWakeIrqStorm();
        }
        gIrqGate.leave();
        return;
    }
    __atomic_fetch_add(&gSleepIrqCount, 1u, __ATOMIC_RELAXED);
    gIrqGate.leave();
}

bool setupHardware() {
    if (!mapWindow(gCore, kSpmiCore, 0x1000ULL) ||
        !mapWindow(gMap, kSpmiChnlMap, 4ULL * kMaxApids) ||
        !mapWindow(gOwner, kSpmiChnlOwner, 4ULL * kMaxApids) ||
        !mapWindow(gTlmm, kTlmmGpio101, 0x1000ULL)) {
        __atomic_store_n(&gStage, -1, __ATOMIC_RELEASE);
        printf("BALDUR Buttons: MMIO map failed\n");
        return false;
    }

    const uint32_t version = gCore.va[0];
    const uint32_t count = gCore.va[1] & 0x1fffu;
    if (version < kV8Min || count == 0u || count > kMaxApids) {
        __atomic_store_n(&gStage, -2, __ATOMIC_RELEASE);
        printf("BALDUR Buttons: unexpected SPMI arbiter ver=0x%x apids=%u\n", version, count);
        return false;
    }

    const uint64_t obsSize = (((uint64_t)kObsStride * count) + 0xfffULL) & ~0xfffULL;
    if (!mapWindow(gObs, kSpmiObsrvr, obsSize)) {
        __atomic_store_n(&gStage, -3, __ATOMIC_RELEASE);
        printf("BALDUR Buttons: observer map failed\n");
        return false;
    }

    gApids = count;
    gPonApid = findApid(kPonPpid, count);
    if (gPonApid < 0) {
        __atomic_store_n(&gStage, -4, __ATOMIC_RELEASE);
        printf("BALDUR Buttons: PON PPID 0x%x not found\n", kPonPpid);
        return false;
    }

    uint8_t rt = 0;
    const int rc = spmiObsRead8(gPonApid, kRegRtSts, &rt);
    if (rc != 0) {
        __atomic_store_n(&gStage, -5, __ATOMIC_RELEASE);
        printf("BALDUR Buttons: PON RT_STS probe failed rc=%d\n", rc);
        return false;
    }

    const uint32_t ctl = gTlmm.va[0];
    gVolUpAvailable = ((ctl & 0x3cu) == 0u) && ((ctl & 0x200u) == 0u);
    __atomic_store_n(&gWakeLock, IOLockAlloc(), __ATOMIC_RELEASE);
    __atomic_store_n(&gStage, 2, __ATOMIC_RELEASE);
    printf("BALDUR Buttons: SPMI v0x%x apids=%u pon_apid=%d rt=0x%02x gpio101_ctl=0x%x (vol+=%s)\n",
           version, count, gPonApid, rt, ctl, gVolUpAvailable ? "on" : "withheld");
    return true;
}

bool createHidDevice() {
    OSDictionary *match = IOService::serviceMatching("IOResources");
    IOService *resources = match ? IOService::waitForMatchingService(match, 5000000000ULL) : nullptr;
    if (match) match->release();
    if (!resources) {
        printf("BALDUR Buttons: IOResources unavailable\n");
        return false;
    }

    BaldurHidConfig cfg{};
    cfg.transport = "SPMI";
    cfg.manufacturer = "Lenovo";
    cfg.product = "Baldur Buttons";
    cfg.vendorId = 0x17efu;
    cfg.productId = 0xb002u;
    cfg.locationId = 0x42444200u;
    cfg.primaryUsagePage = 0x0cu;
    cfg.primaryUsage = 0x01u;
    cfg.reportDescriptor = kButtonsDescriptor;
    cfg.reportDescriptorLen = (uint32_t)sizeof(kButtonsDescriptor);
    cfg.digitizer = false;

    gHidDev = baldur_hid_create_device(resources, &cfg);
    resources->release();
    if (!gHidDev) {
        __atomic_store_n(&gStage, -6, __ATOMIC_RELEASE);
        printf("BALDUR Buttons: baldur_hid_create_device failed\n");
        return false;
    }
    __atomic_store_n(&gStage, 3, __ATOMIC_RELEASE);
    printf("BALDUR Buttons: HID Consumer Control device ready (vid=0x17ef pid=0xb002)\n");
    return true;
}

void sendConsumerReport(uint8_t bits) {
    if (!gHidDev) return;
    uint8_t report[2] = { kReportId, bits };
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::withBytes(
        report, sizeof(report), kIODirectionNone);
    if (!desc) return;
    const IOReturn rc = baldur_hid_handle_report(gHidDev, desc, 0, 0);
    desc->release();
    if (rc == kIOReturnSuccess) {
        __atomic_fetch_add(&gReports, 1u, __ATOMIC_RELAXED);
    } else {
        printf("BALDUR Buttons: handleReport(0x%02x) rc=0x%x\n", bits, (unsigned)rc);
    }
}

void buttonsWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "baldur buttons");
    // Wait until BaldurTouch has finished baldur_hid_ensure_ready() and IOHIDFamily is loaded.
    IOSleep(3500);
    if (!setupHardware()) {
        __atomic_store_n(&gRescueReady, 0u, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }
    const bool hidOk = createHidDevice();
    const bool rescueReady = gVolUpAvailable;
    __atomic_store_n(&gRescueReady, rescueReady ? 1u : 0u, __ATOMIC_RELEASE);
    unsigned reportPower = 1u;
    (void)PE_parse_boot_argn("baldur-buttons-power", &reportPower, sizeof(reportPower));
    printf("BALDUR Buttons: worker active (hid=%u rescue_ready=%u pwr_mode=%u)\n",
           hidOk ? 1u : 0u, rescueReady ? 1u : 0u, reportPower);
    // Even without HID or rescue, keep servicing deferred wake IRQ restores.

    uint8_t lastPon = 0;
    uint8_t lastSent = 0;
    bool lastRawPower = false;
    uint64_t lastChangeMs = nowMs();
    uint64_t powerHoldUntilMs = 0;
    uint64_t comboAccumMs = 0;
    uint64_t lastComboSampleMs = 0;
    bool comboFired = false;

    for (;;) {
        const uint64_t now = nowMs();
        __atomic_fetch_add(&gPolls, 1u, __ATOMIC_RELAXED);

        if (__atomic_load_n(&gPendingPonRestore, __ATOMIC_ACQUIRE)) {
            IOLockLock(gWakeLock);
            if (__atomic_load_n(&gPendingPonRestore, __ATOMIC_ACQUIRE))
                restoreWakeLocked();
            IOLockUnlock(gWakeLock);
        }
        if (!hidOk && !rescueReady) {
            IOSleep(kPollIdleMs);
            continue;
        }

        const uint64_t swallowSnap = gWakeSwallow.begin_sample();
        uint8_t pon = 0;
        const bool spmiOk = (spmiObsRead8(gPonApid, kRegRtSts, &pon) == 0);
        if (spmiOk) {
            lastPon = pon;
        } else {
            __atomic_fetch_add(&gReadErrors, 1u, __ATOMIC_RELAXED);
            pon = lastPon;
        }

        const bool rawPower = (pon & kPowerBit) != 0;
        const bool volDown = (pon & kResinBit) != 0;
        const bool volUp = gVolUpAvailable && ((gTlmm.va[1] & 1u) == 0u);

        // Emergency Vol+ & Vol- hold rescue requires fresh, time-continuous valid SPMI samples.
        // Any SPMI read failure immediately clears the accumulated hold timer so stale lastPon
        // can never false-trigger recovery.
        if (!spmiOk) {
            comboAccumMs = 0u;
            lastComboSampleMs = 0u;
        } else if (volUp && volDown) {
            if (lastComboSampleMs == 0u) {
                lastComboSampleMs = now;
                comboAccumMs = 0u;
            } else if (now >= lastComboSampleMs && (now - lastComboSampleMs) <= kComboMaxGapMs) {
                comboAccumMs += (now - lastComboSampleMs);
                lastComboSampleMs = now;
            } else {
                // Non-continuous gap or clock anomaly: restart accumulation from this fresh sample.
                lastComboSampleMs = now;
                comboAccumMs = 0u;
            }
            if (!comboFired && comboAccumMs >= kRecoverHoldMs) {
                comboFired = true;
                const uint32_t seq = __atomic_add_fetch(&gDisplayRecoverSeq, 1u, __ATOMIC_ACQ_REL);
                printf("BALDUR Buttons: Vol+ & Vol- held >= %u ms -> emergency display recover seq=%u\n",
                       kRecoverHoldMs, seq);
                if (baldur_touch_force_enable) {
                    baldur_touch_force_enable();
                }
                if (baldur_backlight_ensure_lit) {
                    baldur_backlight_ensure_lit();
                }
            }
        } else {
            comboAccumMs = 0u;
            lastComboSampleMs = 0u;
            if (!volUp && !volDown) {
                comboFired = false;
            }
        }

        if (rawPower != lastRawPower) {
            lastRawPower = rawPower;
            if (rawPower && !reportPower) {
                printf("BALDUR Buttons: power key pressed (HID gated; pass baldur-buttons-power=1)\n");
            }
        }

        // Only a fresh, valid SPMI sample from the same wake generation can clear swallow;
        // SPMI read failures or stale cross-sleep samples preserve the pending swallow state.
        const bool effectivePower = gWakeSwallow.step(swallowSnap, spmiOk, rawPower);
        const bool swallowPending = gWakeSwallow.is_pending();

        uint8_t mask = 0;
        if (volUp) mask |= kBitVolUp;
        if (volDown) mask |= kBitVolDown;
        if (reportPower == 2u) {
            if (effectivePower) {
                mask |= kBitPower;
                if (!(lastSent & kBitPower)) {
                    powerHoldUntilMs = now + kPowerMinMs;
                }
            } else if (!swallowPending && (lastSent & kBitPower) && powerHoldUntilMs && now < powerHoldUntilMs) {
                mask |= kBitPower;
            } else {
                powerHoldUntilMs = 0;
            }
        } else if (reportPower != 0u) {
            powerHoldUntilMs = 0;
            if (effectivePower) {
                mask |= kBitVendorPower;
            }
        }

        __atomic_store_n(&gPressedMask, mask, __ATOMIC_RELEASE);
        if (mask != lastSent) {
            lastSent = mask;
            lastChangeMs = now;
            sendConsumerReport(mask);
            printf("BALDUR Buttons: mask=0x%02x (vol+=%u vol-=%u pwr=%u vpwr=%u)\n",
                   mask,
                   (mask & kBitVolUp) ? 1u : 0u,
                   (mask & kBitVolDown) ? 1u : 0u,
                   (mask & kBitPower) ? 1u : 0u,
                   (mask & kBitVendorPower) ? 1u : 0u);
        }

        const bool active = (mask != 0) || (now - lastChangeMs < kIdleAfterMs);
        IOSleep(active ? kPollActiveMs : kPollIdleMs);
    }
}
}  // namespace

static bool armWakeLocked() {
    if (__atomic_load_n(&gPendingPonRestore, __ATOMIC_ACQUIRE)) return false;
    if (gWakeIrq.is_armed()) {
        return true;
    }
    if (gWakeIrq.is_tripped()) {
        return false;
    }
    if (__atomic_load_n(&gStage, __ATOMIC_ACQUIRE) < 2 ||
        gPonApid < 0 || gApids == 0u || gApids > kMaxApids || !gOwner.va) {
        return false;
    }
    if (!ponWakeOwned()) {
        printf("BALDUR Buttons: ambiguous PON IRQ/writer for APID %d, keeping polling only\n", gPonApid);
        return false;
    }
    if (!armcpu_spi_attach_masked || !armcpu_spi_mask) {
        printf("BALDUR Buttons: ArmCpu SPI attach/mask API unavailable\n");
        return false;
    }

    uint8_t ptype = 0u, psub = 0u;
    if (spmiObsRead8(gPonApid, kRegPerphType, &ptype) != 0 ||
        spmiObsRead8(gPonApid, kRegPerphSub, &psub) != 0 ||
        ptype != 0x01u || psub != 0x09u) {
        printf("BALDUR Buttons: PON identity mismatch (type=0x%02x sub=0x%02x)\n", ptype, psub);
        return false;
    }

    const uint64_t chnlsSize = (((uint64_t)gApids * kChnlStride) + 0xfffULL) & ~0xfffULL;
    if ((!gChnls.va && !mapWindow(gChnls, kSpmiChnls, chnlsSize)) ||
        (!gBus0Intr.va && !mapWindow(gBus0Intr, kSpmiBus0Intr, 0x10000ULL)) ||
        (!gPdc.va && !mapWindow(gPdc, kPdcBase, 0x2000ULL))) {
        printf("BALDUR Buttons: SPMI/PDC wake MMIO map failed\n");
        return false;
    }

    IOLock *lock = spmiLock();
    if (!lock) {
        return false;
    }

    // Never take a shared line already asserted by another peripheral or
    // turn the boot key press into a wake event. The init worker retries.
    uint8_t rt = 0u;
    if (spmiObsRead8(gPonApid, kRegRtSts, &rt) != 0 || (rt & kPowerBit) || !wakeLineFree()) {
        return false;
    }
    // stopWakeLocked() masks the pin even on the first arm. Identify the
    // register layout before that first write, including PON failure paths.
    // Under gWakeLock, publish once before opening the IRQ gate.
    if (!gPdcVer) {
        const uint32_t version = gPdc.va[kPdcVersionOff / 4u];
        if (!version || version == UINT32_MAX) return false;
        if (!__atomic_load_n(&gSleepIrqAttached, __ATOMIC_ACQUIRE)) {
            const IOReturn rc = armcpu_spi_attach_masked(kSpmi0Intid, buttonsSleepIrq, nullptr);
            if (rc != kIOReturnSuccess) {
                printf("BALDUR Buttons: masked SPI %u unavailable rc=0x%x\n", kSpmi0Intid, (unsigned)rc);
                return false;
            }
            __atomic_store_n(&gSleepIrqAttached, 1u, __ATOMIC_RELEASE);
        }
        gPdcVer = version;
        printf("BALDUR Buttons: PDC ver=0x%x before wake IRQ setup\n", version);
    }
    if (!stopWakeLocked() || gWakeIrq.is_tripped()) return false;
    IOLockLock(lock);
    const int ponRc = wakeLineFree() ? armPonPowerIrqLocked(gPonApid) : -1;
    IOLockUnlock(lock);
    if (ponRc != 0) {
        maskPdcPin1();
        printf("BALDUR Buttons: PON wake IRQ arm failed\n");
        return false;
    }

    // Transition to Arming BEFORE enabling PDC/GIC so any storm firing inside the
    // unmask window transitions state -> Tripped and cannot be overwritten by commit_arm().
    gWakeIrq.begin_arm();

    if (!enablePdcPin1()) {
        restoreWakeLocked();
        printf("BALDUR Buttons: PDC pin %u enable failed\n", kPdcPin);
        return false;
    }

    gIrqGate.open();
    if (armcpu_spi_mask(kSpmi0Intid, false) != kIOReturnSuccess) {
        restoreWakeLocked();
        printf("BALDUR Buttons: SPI %u unmask failed\n", kSpmi0Intid);
        return false;
    }

    if (!gWakeIrq.commit_arm()) {
        restoreWakeLocked();
        printf("BALDUR Buttons: wake IRQ storm tripped during unmask (intid=%u)\n", kSpmi0Intid);
        return false;
    }

    printf("BALDUR Buttons: sleep wake IRQ armed (intid=%u pon_apid=%d)\n", kSpmi0Intid, gPonApid);
    return true;
}

extern "C" bool baldur_buttons_sleep_arm(void) {
    if (__atomic_load_n(&gStage, __ATOMIC_ACQUIRE) < 2 || !gWakeLock) return false;
    IOLockLock(gWakeLock);
    const bool armed = armWakeLocked();
    IOLockUnlock(gWakeLock);
    return armed;
}

extern "C" void baldur_buttons_sleep_disarm(void) {
    if (!__atomic_load_n(&gWakeLock, __ATOMIC_ACQUIRE)) return;
    IOLockLock(gWakeLock);
    restoreWakeLocked();
    IOLockUnlock(gWakeLock);
}

// Called on the boot core alone with interrupts masked during ArmCpu sleepBootWait().
// Returns 1 if the power key is pressed (latched or real-time) and leaves PON latched
// for buttonsSleepIrq on resume while advancing the wake swallow generation.
extern "C" int baldur_buttons_sleep_check(void) {
    if (!gIrqGate.is_open() || !gWakeIrq.is_armed() || gPonApid < 0 || !gBus0Intr.va || !gChnls.va) {
        return 0;
    }
    int wake = 0;
    bool ponSeen = false;
    const uint32_t eeWords = (0x1000u * kEe) / 4u;
    for (uint32_t word = 0u; word * 32u < gApids; ++word) {
        uint32_t pending = gBus0Intr.va[eeWords + word];
        while (pending) {
            const int apid = (int)(word * 32u + (uint32_t)__builtin_ctz(pending));
            pending &= pending - 1u;
            if ((uint32_t)apid >= gApids) break;
            if (apid != gPonApid) {
                // Never blindly clear foreign APIDs.
                __atomic_fetch_add(&gSleepForeignCleared, 1u, __ATOMIC_RELAXED);
                continue;
            }
            ponSeen = true;
            const uint32_t status = *apidChnlReg((uint32_t)apid, kIrqStatusOff);
            uint8_t rt = 0u;
            (void)spmiObsRead8Locked(gPonApid, kRegRtSts, &rt);
            if (((status | rt) & kPowerBit) != 0u) {
                wake = 1;
                continue;
            }
            // Leave non-power PON consumer bits untouched.
        }
    }
    if (!wake && !ponSeen) {
        uint8_t rt = 0u;
        if (spmiObsRead8Locked(gPonApid, kRegRtSts, &rt) == 0 && (rt & kPowerBit) != 0u) {
            wake = 1;
        }
    }
    sleepMmioBarrier();
    if (wake) {
        gWakeSwallow.arm_on_wake();
    }
    return wake;
}

extern "C" bool baldur_buttons_sleep_irq_ready(void) {
    return gIrqGate.is_open() && gWakeIrq.is_armed();
}

extern "C" bool baldur_buttons_sleep_irq_tripped(void) {
    return gWakeIrq.is_tripped();
}

extern "C" void baldur_buttons_sleep_stats(uint32_t *outIrqs, uint32_t *outForeign,
                                           uint32_t *outSpurious) {
    if (outIrqs) *outIrqs = __atomic_load_n(&gSleepIrqCount, __ATOMIC_RELAXED);
    if (outForeign) *outForeign = __atomic_load_n(&gSleepForeignCleared, __ATOMIC_RELAXED);
    if (outSpurious) *outSpurious = __atomic_load_n(&gSleepSpuriousCount, __ATOMIC_RELAXED);
}

extern "C" void baldur_buttons_diag(int32_t *outStage, uint32_t *outPolls,
                                    uint32_t *outReports, uint32_t *outMask) {
    if (outStage) *outStage = __atomic_load_n(&gStage, __ATOMIC_ACQUIRE);
    if (outPolls) *outPolls = __atomic_load_n(&gPolls, __ATOMIC_RELAXED);
    if (outReports) *outReports = __atomic_load_n(&gReports, __ATOMIC_RELAXED);
    if (outMask) *outMask = __atomic_load_n(&gPressedMask, __ATOMIC_ACQUIRE);
}

extern "C" void baldur_buttons_probe(void) {
    static volatile uint32_t gStarted = 0;
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL)) return;

    // Register kern.baldur_display_recover_seq unconditionally at boot so userland
    // can probe M13.8 Display 1/2 power decoupling even when baldur-buttons=0.
    registerDisplayRecoverSysctl();

    unsigned enabled = 1u;
    (void)PE_parse_boot_argn("baldur-buttons", &enabled, sizeof(enabled));
    if (enabled == 0u) return;

    thread_t th = nullptr;
    if (kernel_thread_start(buttonsWorker, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}
