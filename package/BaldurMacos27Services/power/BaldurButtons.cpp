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
// Power key (0x30) HID reporting defaults ON (baldur-buttons-power=1, with ADT sleep-disabled=1
// preventing unsafe system suspend; pass baldur-buttons-power=0 to gate HID power events).
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSDictionary.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include <stdint.h>

#include "BaldurHidDevice.h"

SYSCTL_DECL(_kern);

extern "C" {
void baldur_buttons_probe(void);
void baldur_buttons_diag(int32_t *outStage, uint32_t *outPolls,
                         uint32_t *outReports, uint32_t *outMask);
void baldur_backlight_ensure_lit(void) __attribute__((weak_import));
void baldur_touch_force_enable(void) __attribute__((weak_import));
}

namespace {
constexpr uint64_t kSpmiCore      = 0x0c400000ULL;
constexpr uint64_t kSpmiChnlMap   = 0x0c403000ULL;
constexpr uint64_t kSpmiChnlOwner = 0x0c42a000ULL;
constexpr uint64_t kSpmiObsrvr    = 0x0c4c0000ULL;
constexpr uint64_t kTlmmGpio101   = 0x0f100000ULL + 0x1000ULL * 101ULL;

constexpr uint32_t kV8Min         = 0x80000000u;
constexpr uint32_t kMaxApids      = 8192u;
constexpr uint32_t kPonPpid       = 0x013u;
constexpr uint32_t kObsStride     = 0x20u;
constexpr uint8_t  kRegRtSts      = 0x10u;
constexpr uint8_t  kPowerBit      = 1u << 7;
constexpr uint8_t  kResinBit      = 1u << 6;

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

// HID 1.11 Consumer Control (Usage Page 0x0C, Usage 0x01):
//   byte 0: Report ID (1)
//   byte 1: bit 0 = Power (0x30), bit 1 = Volume Increment (0xE9),
//           bit 2 = Volume Decrement (0xEA), bits 3..7 = constant padding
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
    0x95, 0x05,        //   Report Count (5)
    0x81, 0x03,        //   Input (Constant, Variable, Absolute)
    0xc0               // End Collection
};

struct Window {
    IOMemoryMap *map = nullptr;
    volatile uint32_t *va = nullptr;
};

Window gCore, gMap, gOwner, gObs, gTlmm;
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
bool gRecoverSysctlReg = false;
struct sysctl_oid gDisplayRecoverSeqOid;
struct sysctl_oid gRescueReadyOid;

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

int spmiObsRead8(int apid, uint8_t reg, uint8_t *out) {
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
    printf("BALDUR Buttons: worker active (hid=%u rescue_ready=%u)\n",
           hidOk ? 1u : 0u, rescueReady ? 1u : 0u);
    if (!hidOk && !rescueReady) {
        thread_terminate(current_thread());
        return;
    }

    unsigned reportPower = 1u;
    (void)PE_parse_boot_argn("baldur-buttons-power", &reportPower, sizeof(reportPower));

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

        uint8_t mask = 0;
        if (volUp) mask |= kBitVolUp;
        if (volDown) mask |= kBitVolDown;
        if (reportPower) {
            if (rawPower) {
                mask |= kBitPower;
                if (!(lastSent & kBitPower)) {
                    powerHoldUntilMs = now + kPowerMinMs;
                }
            } else if ((lastSent & kBitPower) && powerHoldUntilMs && now < powerHoldUntilMs) {
                mask |= kBitPower;
            } else {
                powerHoldUntilMs = 0;
            }
        }

        __atomic_store_n(&gPressedMask, mask, __ATOMIC_RELEASE);
        if (mask != lastSent) {
            lastSent = mask;
            lastChangeMs = now;
            sendConsumerReport(mask);
            printf("BALDUR Buttons: mask=0x%02x (vol+=%u vol-=%u pwr=%u)\n",
                   mask,
                   (mask & kBitVolUp) ? 1u : 0u,
                   (mask & kBitVolDown) ? 1u : 0u,
                   (mask & kBitPower) ? 1u : 0u);
        }

        const bool active = (mask != 0) || (now - lastChangeMs < kIdleAfterMs);
        IOSleep(active ? kPollActiveMs : kPollIdleMs);
    }
}
}  // namespace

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
