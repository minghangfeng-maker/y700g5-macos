// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (Lenovo Legion Tab Y700 Gen 5, TB323FU / SM8850P) Zero-TCC Virtual HID
// Keyboard (Report ID 3, 6KRO + LED Output) + Consumer Control (Report ID 4) and
// Vendor Control HID (UsagePage 0xFF00/0x01, Feature Report ID 7).
//
// Zero IOHIDFamily link or header dependency: built on BaldurHidDevice runtime-adopted
// IOHIDDevice with vtable overrides for newCountryCodeNumber, getReport, and setReport.

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include <stdint.h>
#include <string.h>

#include "BaldurHidDevice.h"
#include "BaldurKbd.h"
#include "BaldurKbdProto.h"

SYSCTL_DECL(_kern);

extern "C" void baldur_input_boost(uint32_t ms) __attribute__((weak_import));

namespace {

// Explicit IOHIDReportType values (zero IOHIDFamily header dependency).
constexpr uint32_t kHidReportTypeInput   = 0u;
constexpr uint32_t kHidReportTypeOutput  = 1u;
constexpr uint32_t kHidReportTypeFeature = 2u;

// Standard USB HID Boot Keyboard (Report ID 3, 6KRO + 5-bit LED Output) +
// Consumer Control (Report ID 4, 16-bit usage 0..0x03FF).
const uint8_t kKeyboardDescriptor[] = {
    // Collection 1: Generic Desktop / Keyboard
    0x05, 0x01,                        // Usage Page (Generic Desktop)
    0x09, 0x06,                        // Usage (Keyboard)
    0xa1, 0x01,                        // Collection (Application)
    0x85, baldur_kbd::kKbdReportId,    //   Report ID (3)
    0x05, 0x07,                        //   Usage Page (Keyboard/Keypad)
    0x19, 0xe0,                        //   Usage Minimum (Left Control)
    0x29, 0xe7,                        //   Usage Maximum (Right GUI)
    0x15, 0x00,                        //   Logical Minimum (0)
    0x25, 0x01,                        //   Logical Maximum (1)
    0x75, 0x01,                        //   Report Size (1)
    0x95, 0x08,                        //   Report Count (8)
    0x81, 0x02,                        //   Input (Data, Var, Abs) - Modifiers
    0x95, 0x01,                        //   Report Count (1)
    0x75, 0x08,                        //   Report Size (8)
    0x81, 0x01,                        //   Input (Const) - Reserved
    0x95, 0x05,                        //   Report Count (5)
    0x75, 0x01,                        //   Report Size (1)
    0x05, 0x08,                        //   Usage Page (LEDs)
    0x19, 0x01,                        //   Usage Minimum (Num Lock)
    0x29, 0x05,                        //   Usage Maximum (Kana)
    0x91, 0x02,                        //   Output (Data, Var, Abs) - LEDs
    0x95, 0x01,                        //   Report Count (1)
    0x75, 0x03,                        //   Report Size (3)
    0x91, 0x01,                        //   Output (Const) - LED padding
    0x95, 0x06,                        //   Report Count (6)
    0x75, 0x08,                        //   Report Size (8)
    0x15, 0x00,                        //   Logical Minimum (0)
    0x26, 0xff, 0x00,                  //   Logical Maximum (255)
    0x05, 0x07,                        //   Usage Page (Keyboard/Keypad)
    0x19, 0x00,                        //   Usage Minimum (0)
    0x2a, 0xff, 0x00,                  //   Usage Maximum (255)
    0x81, 0x00,                        //   Input (Data, Array) - 6 Keycodes
    0xc0,                              // End Collection

    // Collection 2: Consumer Control
    0x05, 0x0c,                        // Usage Page (Consumer)
    0x09, 0x01,                        // Usage (Consumer Control)
    0xa1, 0x01,                        // Collection (Application)
    0x85, baldur_kbd::kConsumerReportId, // Report ID (4)
    0x15, 0x00,                        //   Logical Minimum (0)
    0x26, 0xff, 0x03,                  //   Logical Maximum (0x03FF)
    0x19, 0x00,                        //   Usage Minimum (0)
    0x2a, 0xff, 0x03,                  //   Usage Maximum (0x03FF)
    0x75, 0x10,                        //   Report Size (16)
    0x95, 0x01,                        //   Report Count (1)
    0x81, 0x00,                        //   Input (Data, Array)
    0xc0,                              // End Collection
};

// Vendor-Defined Control HID (UsagePage 0xFF00 / Usage 0x01, Feature Report ID 7).
const uint8_t kVendorCtrlDescriptor[] = {
    BALDUR_VENDOR_CTRL_KBD_DESC
};

enum KbdQueueType : uint8_t {
    kEvSetKeyState = 1u, // Fast ring: real-time 6KRO state (zero blocking sleep)
    kEvConsumerTap = 2u, // Normal ring: consumer key press/release pulse
};

struct KbdEvent {
    uint8_t  type;
    uint8_t  mods;
    uint16_t usage;
    uint32_t clearEpoch;
    uint8_t  keys[baldur_kbd::kKbdMaxKeys];
};

constexpr uint32_t kFastRingMask = 63u;  // 64 priority slots for real-time 6KRO
constexpr uint32_t kSlowRingMask = 255u; // 256 normal slots for consumer taps

KbdEvent gFastRing[kFastRingMask + 1u];
KbdEvent gSlowRing[kSlowRingMask + 1u];
IOSimpleLock *gKbdRingLock = nullptr;
volatile uint32_t gFastHead = 0u;
volatile uint32_t gFastTail = 0u;
volatile uint32_t gSlowHead = 0u;
volatile uint32_t gSlowTail = 0u;
volatile uint32_t gKbdForceClearPending = 0u;
volatile uint32_t gKbdClearEpoch = 0u;
uint32_t gKbdWakeEvent = 0u;

IOService *volatile gKbdDev  = nullptr;
IOService *volatile gCtrlDev = nullptr;
IOBufferMemoryDescriptor *gKbdReportDesc  = nullptr;
IOBufferMemoryDescriptor *gConsReportDesc = nullptr;
uint8_t *gKbdReportBytes  = nullptr;
uint8_t *gConsReportBytes = nullptr;

volatile uint32_t gKbdStarted = 0u;
volatile uint32_t gKbdReady   = 0u;

volatile uint32_t gKbdSent          = 0u;
volatile uint32_t gKbdErr           = 0u;
volatile uint32_t gKbdLastRc        = 0u;
volatile uint32_t gKbdInjectSetCnt  = 0u;
volatile uint32_t gKbdInjectGetCnt  = 0u;
volatile uint32_t gKbdInjectErrCnt  = 0u;
volatile uint32_t gKbdInjectDropCnt = 0u;
volatile uint32_t gKbdWdogReleases  = 0u;

volatile uint32_t gKbdHasActiveInput    = 0u;
volatile uint64_t gKbdDirectRectPacked  = 0ULL;
volatile uint64_t gKbdDirectRect2Packed = 0ULL;

baldur_kbd::KbdWatchdogState gKbdWdog = {};
uint8_t gKbdDesiredMods = 0u;
uint8_t gKbdDesiredKeys[baldur_kbd::kKbdMaxKeys] = {};
bool gKbdDesiredDirty         = false;
bool gConsReleaseRetryPending = false;

bool gKbdSysctlReg = false;
struct sysctl_oid gKbdSysctlOid;

uint64_t nowMs64()
{
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

void noteKbdInputActivity(IOService *kbdDev, uint64_t nowMs, uint64_t &lastBoostMs, uint64_t &lastPmMs)
{
    if (baldur_input_boost && (lastBoostMs == 0ULL || (nowMs - lastBoostMs) >= 80ULL)) {
        lastBoostMs = nowMs;
        baldur_input_boost(200u);
    }
    if (kbdDev && (lastPmMs == 0ULL || (nowMs - lastPmMs) >= 2000ULL)) {
        lastPmMs = nowMs;
        if (IOPMrootDomain *pm = IOService::getPMRootDomain()) {
            pm->requestUserActive(kbdDev, "BaldurVirtualKbd");
        }
    }
}

bool kbdEnqueueEvent(KbdEvent ev)
{
    if (!gKbdRingLock) {
        __atomic_fetch_add(&gKbdInjectDropCnt, 1u, __ATOMIC_RELAXED);
        return false;
    }
    const bool fast = (ev.type == kEvSetKeyState);
    IOSimpleLockLock(gKbdRingLock);
    ev.clearEpoch = __atomic_load_n(&gKbdClearEpoch, __ATOMIC_RELAXED);
    if (fast) {
        const uint32_t head = __atomic_load_n(&gFastHead, __ATOMIC_RELAXED);
        const uint32_t tail = __atomic_load_n(&gFastTail, __ATOMIC_ACQUIRE);
        if ((head - tail) >= kFastRingMask) {
            IOSimpleLockUnlock(gKbdRingLock);
            __atomic_fetch_add(&gKbdInjectDropCnt, 1u, __ATOMIC_RELAXED);
            return false;
        }
        gFastRing[head & kFastRingMask] = ev;
        __atomic_store_n(&gFastHead, head + 1u, __ATOMIC_RELEASE);
    } else {
        const uint32_t head = __atomic_load_n(&gSlowHead, __ATOMIC_RELAXED);
        const uint32_t tail = __atomic_load_n(&gSlowTail, __ATOMIC_ACQUIRE);
        if ((head - tail) >= kSlowRingMask) {
            IOSimpleLockUnlock(gKbdRingLock);
            __atomic_fetch_add(&gKbdInjectDropCnt, 1u, __ATOMIC_RELAXED);
            return false;
        }
        gSlowRing[head & kSlowRingMask] = ev;
        __atomic_store_n(&gSlowHead, head + 1u, __ATOMIC_RELEASE);
    }
    IOSimpleLockUnlock(gKbdRingLock);
    thread_wakeup(event_t(&gKbdWakeEvent));
    return true;
}

bool submitKbdReport(IOService *kbdDev, IOBufferMemoryDescriptor *desc, uint8_t *dst,
                     const uint8_t *src, size_t len)
{
    if (!kbdDev || !desc || !dst || !src) {
        return false;
    }
    memcpy(dst, src, len);
    const IOReturn rc = baldur_hid_handle_report(kbdDev, desc, kHidReportTypeInput, 0);
    __atomic_store_n(&gKbdLastRc, static_cast<uint32_t>(rc), __ATOMIC_RELEASE);
    if (rc == kIOReturnSuccess) {
        const uint32_t sent = __atomic_add_fetch(&gKbdSent, 1u, __ATOMIC_RELAXED);
        if (sent == 1u) {
            IOLog("BALDUR Kbd: first HID keyboard/consumer report delivered\n");
        }
        return true;
    }
    const uint32_t err = __atomic_add_fetch(&gKbdErr, 1u, __ATOMIC_RELAXED);
    if (err <= 5u) {
        IOLog("BALDUR Kbd: handleReport failed rc=0x%x (sent=%u err=%u)\n",
              rc, __atomic_load_n(&gKbdSent, __ATOMIC_RELAXED), err);
    }
    return false;
}

bool sendKeyReport6(IOService *kbdDev, uint8_t mods, const uint8_t keys[baldur_kbd::kKbdMaxKeys])
{
    uint8_t report[baldur_kbd::kKbdReportLen] = {};
    baldur_kbd::encodeHidKeyboardReport6(mods, keys, report);
    return submitKbdReport(kbdDev, gKbdReportDesc, gKbdReportBytes, report, sizeof(report));
}

bool sendConsumerReport(IOService *kbdDev, uint16_t usage)
{
    uint8_t report[baldur_kbd::kConsumerReportLen] = {};
    baldur_kbd::encodeHidConsumerReport(usage, report);
    return submitKbdReport(kbdDev, gConsReportDesc, gConsReportBytes, report, sizeof(report));
}

void performForceClear(IOService *kbdDev, uint32_t &handledClearEpoch)
{
    const uint32_t curEpoch = __atomic_load_n(&gKbdClearEpoch, __ATOMIC_ACQUIRE);
    handledClearEpoch = curEpoch;
    gKbdDesiredMods = 0u;
    memset(gKbdDesiredKeys, 0, sizeof(gKbdDesiredKeys));
    const uint8_t zero[baldur_kbd::kKbdMaxKeys] = {};
    if (sendKeyReport6(kbdDev, 0u, zero)) {
        baldur_kbd::kbdWatchdogOnClear(gKbdWdog);
        gKbdDesiredDirty = false;
        __atomic_store_n(&gKbdHasActiveInput, 0u, __ATOMIC_RELEASE);
    } else {
        if (!gKbdWdog.hasActiveInput) {
            gKbdWdog.lastStateMs = nowMs64();
        }
        gKbdDesiredDirty = true;
        gKbdWdog.hasActiveInput = true;
        __atomic_store_n(&gKbdHasActiveInput, 1u, __ATOMIC_RELEASE);
    }
}

void checkWatchdogTimeout(IOService *kbdDev)
{
    if (!kbdDev || !gKbdWdog.hasActiveInput) {
        return;
    }
    if (baldur_kbd::kbdWatchdogIsTimedOut(gKbdWdog, nowMs64())) {
        gKbdDesiredMods = 0u;
        memset(gKbdDesiredKeys, 0, sizeof(gKbdDesiredKeys));
        const uint8_t zero[baldur_kbd::kKbdMaxKeys] = {};
        if (sendKeyReport6(kbdDev, 0u, zero)) {
            baldur_kbd::kbdWatchdogCommitTimeout(gKbdWdog);
            gKbdDesiredDirty = false;
            __atomic_store_n(&gKbdDirectRectPacked, 0ULL, __ATOMIC_RELEASE);
            __atomic_store_n(&gKbdDirectRect2Packed, 0ULL, __ATOMIC_RELEASE);
            __atomic_store_n(&gKbdHasActiveInput, 0u, __ATOMIC_RELEASE);
            const uint32_t rel = __atomic_add_fetch(&gKbdWdogReleases, 1u, __ATOMIC_RELAXED);
            IOLog("BALDUR Kbd: watchdog released stuck keys + cleared directRect (releases=%u)\n", rel);
        } else {
            gKbdDesiredDirty = true;
        }
    }
}

void runWatchdogAndRetries(IOService *kbdDev)
{
    if (!kbdDev) {
        return;
    }
    if (gKbdWdog.hasActiveInput && baldur_kbd::kbdWatchdogIsTimedOut(gKbdWdog, nowMs64())) {
        checkWatchdogTimeout(kbdDev);
    } else if (gKbdDesiredDirty) {
        const uint64_t nowMs = nowMs64();
        if (sendKeyReport6(kbdDev, gKbdDesiredMods, gKbdDesiredKeys)) {
            if (gKbdDesiredMods == 0u && gKbdDesiredKeys[0] == 0u) {
                baldur_kbd::kbdWatchdogOnClear(gKbdWdog);
            } else {
                baldur_kbd::kbdWatchdogOnKeyState(gKbdWdog, gKbdDesiredMods, gKbdDesiredKeys, nowMs);
            }
            gKbdDesiredDirty = false;
            __atomic_store_n(&gKbdHasActiveInput, gKbdWdog.hasActiveInput ? 1u : 0u, __ATOMIC_RELEASE);
        }
    }
    if (gConsReleaseRetryPending) {
        if (sendConsumerReport(kbdDev, 0u)) {
            gConsReleaseRetryPending = false;
        }
    }
}

void kbdWorkerThread(void *, wait_result_t)
{
    uint64_t lastBoostMs = 0ULL;
    uint64_t lastPmMs = 0ULL;
    uint32_t handledClearEpoch = 0u;
    baldur_kbd::initKbdWatchdog(gKbdWdog);
    gKbdDesiredMods = 0u;
    memset(gKbdDesiredKeys, 0, sizeof(gKbdDesiredKeys));
    gKbdDesiredDirty = false;
    gConsReleaseRetryPending = false;

    for (;;) {
        IOService *kbdDev = __atomic_load_n(&gKbdDev, __ATOMIC_ACQUIRE);

        // Priority 0: guaranteed ClearAll delivery (never dropped even when fast ring is full).
        if (kbdDev && __atomic_exchange_n(&gKbdForceClearPending, 0u, __ATOMIC_ACQ_REL) != 0u) {
            performForceClear(kbdDev, handledClearEpoch);
            continue;
        }

        KbdEvent ev = {};
        bool haveEv = false;

        // Priority-drain fast real-time 6KRO ring first (zero HoL blocking behind consumer taps).
        const uint32_t ftail = __atomic_load_n(&gFastTail, __ATOMIC_RELAXED);
        const uint32_t fhead = __atomic_load_n(&gFastHead, __ATOMIC_ACQUIRE);
        if (ftail != fhead) {
            ev = gFastRing[ftail & kFastRingMask];
            __atomic_store_n(&gFastTail, ftail + 1u, __ATOMIC_RELEASE);
            haveEv = true;
        } else {
            const uint32_t stail = __atomic_load_n(&gSlowTail, __ATOMIC_RELAXED);
            const uint32_t shead = __atomic_load_n(&gSlowHead, __ATOMIC_ACQUIRE);
            if (stail != shead) {
                ev = gSlowRing[stail & kSlowRingMask];
                __atomic_store_n(&gSlowTail, stail + 1u, __ATOMIC_RELEASE);
                haveEv = true;
            }
        }

        if (!haveEv) {
            runWatchdogAndRetries(kbdDev);
            const uint64_t waitNs = (gKbdDesiredDirty || gConsReleaseRetryPending)
                                    ? 50000000ULL
                                    : 200000000ULL;
            uint64_t waitAbs = 0ULL;
            nanoseconds_to_absolutetime(waitNs, &waitAbs);
            assert_wait_deadline(event_t(&gKbdWakeEvent), THREAD_UNINT, mach_absolute_time() + waitAbs);
            if (__atomic_load_n(&gKbdForceClearPending, __ATOMIC_ACQUIRE) == 0u &&
                __atomic_load_n(&gFastTail, __ATOMIC_RELAXED) == __atomic_load_n(&gFastHead, __ATOMIC_ACQUIRE) &&
                __atomic_load_n(&gSlowTail, __ATOMIC_RELAXED) == __atomic_load_n(&gSlowHead, __ATOMIC_ACQUIRE)) {
                thread_block(THREAD_CONTINUE_NULL);
            } else {
                clear_wait(current_thread(), THREAD_AWAKENED);
            }
            continue;
        }

        if (!kbdDev) {
            continue;
        }

        if (ev.type == kEvSetKeyState) {
            const uint32_t curEpoch = __atomic_load_n(&gKbdClearEpoch, __ATOMIC_ACQUIRE);
            if (ev.clearEpoch != curEpoch) {
                // Superseded by a later ClearAll; never re-press stale keys.
                continue;
            }
            if (ev.clearEpoch != handledClearEpoch) {
                // A ClearAll preceded this SetKeyState; execute the clear first.
                __atomic_store_n(&gKbdForceClearPending, 0u, __ATOMIC_RELEASE);
                performForceClear(kbdDev, handledClearEpoch);
            }
            checkWatchdogTimeout(kbdDev);

            gKbdDesiredMods = ev.mods;
            baldur_kbd::normalizeKeyArray(ev.keys, baldur_kbd::kKbdMaxKeys, gKbdDesiredKeys);
            const uint64_t nowMs = nowMs64();
            if (sendKeyReport6(kbdDev, gKbdDesiredMods, gKbdDesiredKeys)) {
                baldur_kbd::kbdWatchdogOnKeyState(gKbdWdog, gKbdDesiredMods, gKbdDesiredKeys, nowMs);
                gKbdDesiredDirty = false;
                __atomic_store_n(&gKbdHasActiveInput, gKbdWdog.hasActiveInput ? 1u : 0u, __ATOMIC_RELEASE);
                if (gKbdWdog.hasActiveInput) {
                    noteKbdInputActivity(kbdDev, nowMs, lastBoostMs, lastPmMs);
                }
            } else {
                // Delivery failed (including partial key release such as Shift+A -> Shift):
                // mark desired state dirty for fast 50 ms retry and keep watchdog armed.
                if (!gKbdWdog.hasActiveInput) {
                    gKbdWdog.lastStateMs = nowMs;
                }
                gKbdDesiredDirty = true;
                if (gKbdWdog.hasActiveInput || gKbdDesiredMods != 0u || gKbdDesiredKeys[0] != 0u) {
                    gKbdWdog.hasActiveInput = true;
                    __atomic_store_n(&gKbdHasActiveInput, 1u, __ATOMIC_RELEASE);
                }
            }
        } else if (ev.type == kEvConsumerTap) {
            const uint32_t curEpoch = __atomic_load_n(&gKbdClearEpoch, __ATOMIC_ACQUIRE);
            if (ev.clearEpoch != curEpoch) {
                continue;
            }
            runWatchdogAndRetries(kbdDev);
            const uint64_t nowMs = nowMs64();
            noteKbdInputActivity(kbdDev, nowMs, lastBoostMs, lastPmMs);
            if (sendConsumerReport(kbdDev, ev.usage)) {
                gConsReleaseRetryPending = false;
                IOSleep(18);
                if (!sendConsumerReport(kbdDev, 0u)) {
                    gConsReleaseRetryPending = true;
                }
                IOSleep(12);
            }
        }
    }
}

IOReturn kbdSetReportCallback(void *, IOMemoryDescriptor *, uint32_t reportType, IOOptionBits)
{
    return (reportType == kHidReportTypeOutput) ? kIOReturnSuccess : kIOReturnUnsupported;
}

IOReturn ctrlGetReportCallback(void *, IOMemoryDescriptor *report, uint32_t reportType, IOOptionBits options)
{
    if (!report || reportType != kHidReportTypeFeature) {
        return kIOReturnUnsupported;
    }
    const uint8_t id = static_cast<uint8_t>(options & 0xffu);
    if (id != baldur_kbd::kKbdInjectReportId) {
        return kIOReturnUnsupported;
    }

    // Never echo live held keys/modifiers to callers; return a protocol-valid
    // all-zero SetKeyState packet as a liveness/health response.
    uint8_t pkt[baldur_kbd::kKbdInjectReportLen] = {};
    const uint8_t zeroKeys[baldur_kbd::kKbdMaxKeys] = {};
    baldur_kbd::encodeKbdSetKeyState(0u, zeroKeys, baldur_kbd::kKbdMaxKeys, pkt);

    const IOByteCount cap = report->getLength();
    if (cap >= sizeof(pkt)) {
        if (report->writeBytes(0, pkt, sizeof(pkt)) != sizeof(pkt)) {
            return kIOReturnNoSpace;
        }
        if (cap > sizeof(pkt)) {
            if (IOBufferMemoryDescriptor *bufDesc = OSDynamicCast(IOBufferMemoryDescriptor, report)) {
                bufDesc->setLength(sizeof(pkt));
            }
        }
        __atomic_fetch_add(&gKbdInjectGetCnt, 1u, __ATOMIC_RELAXED);
        return kIOReturnSuccess;
    }
    if (cap == sizeof(pkt) - 1u) {
        if (report->writeBytes(0, pkt + 1, sizeof(pkt) - 1u) != sizeof(pkt) - 1u) {
            return kIOReturnNoSpace;
        }
        __atomic_fetch_add(&gKbdInjectGetCnt, 1u, __ATOMIC_RELAXED);
        return kIOReturnSuccess;
    }
    return kIOReturnNoSpace;
}

IOReturn ctrlSetReportCallback(void *, IOMemoryDescriptor *report, uint32_t reportType, IOOptionBits options)
{
    if (!report || reportType != kHidReportTypeFeature) {
        return kIOReturnUnsupported;
    }
    const uint8_t id = static_cast<uint8_t>(options & 0xffu);
    if (id != baldur_kbd::kKbdInjectReportId) {
        return kIOReturnUnsupported;
    }

    uint8_t pkt[baldur_kbd::kKbdInjectReportLen] = {};
    const IOByteCount len = report->getLength();
    if (len == sizeof(pkt)) {
        if (report->readBytes(0, pkt, sizeof(pkt)) != sizeof(pkt)) {
            __atomic_fetch_add(&gKbdInjectErrCnt, 1u, __ATOMIC_RELAXED);
            return kIOReturnBadArgument;
        }
    } else if (len == sizeof(pkt) - 1u) {
        pkt[0] = baldur_kbd::kKbdInjectReportId;
        if (report->readBytes(0, pkt + 1, sizeof(pkt) - 1u) != sizeof(pkt) - 1u) {
            __atomic_fetch_add(&gKbdInjectErrCnt, 1u, __ATOMIC_RELAXED);
            return kIOReturnBadArgument;
        }
    } else {
        __atomic_fetch_add(&gKbdInjectErrCnt, 1u, __ATOMIC_RELAXED);
        return kIOReturnBadArgument;
    }

    baldur_kbd::KbdInjectDecoded dec = {};
    if (!baldur_kbd::decodeKbdInjectReport(pkt, dec)) {
        __atomic_fetch_add(&gKbdInjectErrCnt, 1u, __ATOMIC_RELAXED);
        return kIOReturnBadArgument;
    }

    __atomic_fetch_add(&gKbdInjectSetCnt, 1u, __ATOMIC_RELAXED);
    switch (dec.op) {
        case baldur_kbd::kKbdOpSetKeyState: {
            KbdEvent ev = {};
            ev.type = kEvSetKeyState;
            ev.mods = dec.mods;
            memcpy(ev.keys, dec.keys, baldur_kbd::kKbdMaxKeys);
            return kbdEnqueueEvent(ev) ? kIOReturnSuccess : kIOReturnNoResources;
        }
        case baldur_kbd::kKbdOpConsumerTap: {
            KbdEvent ev = {};
            ev.type = kEvConsumerTap;
            ev.usage = dec.consumerUsage;
            return kbdEnqueueEvent(ev) ? kIOReturnSuccess : kIOReturnNoResources;
        }
        case baldur_kbd::kKbdOpClearAll: {
            if (gKbdRingLock) {
                IOSimpleLockLock(gKbdRingLock);
                __atomic_fetch_add(&gKbdClearEpoch, 1u, __ATOMIC_ACQ_REL);
                __atomic_store_n(&gKbdForceClearPending, 1u, __ATOMIC_RELEASE);
                IOSimpleLockUnlock(gKbdRingLock);
            } else {
                __atomic_fetch_add(&gKbdClearEpoch, 1u, __ATOMIC_ACQ_REL);
                __atomic_store_n(&gKbdForceClearPending, 1u, __ATOMIC_RELEASE);
            }
            thread_wakeup(event_t(&gKbdWakeEvent));
            return kIOReturnSuccess;
        }
        case baldur_kbd::kKbdOpSetDirectRect: {
            const uint64_t packed = baldur_kbd::packDirectRect(dec.rect);
            if (dec.rectFlags & baldur_kbd::kKbdRectFlagSecondary) {
                __atomic_store_n(&gKbdDirectRect2Packed, packed, __ATOMIC_RELEASE);
            } else {
                __atomic_store_n(&gKbdDirectRectPacked, packed, __ATOMIC_RELEASE);
                if (packed == 0ULL) {
                    __atomic_store_n(&gKbdDirectRect2Packed, 0ULL, __ATOMIC_RELEASE);
                }
            }
            return kIOReturnSuccess;
        }
        default:
            __atomic_fetch_add(&gKbdInjectErrCnt, 1u, __ATOMIC_RELAXED);
            return kIOReturnBadArgument;
    }
}

int kbdDiagSysctlHandler(struct sysctl_oid *, void *, int, struct sysctl_req *req)
{
    const baldur_kbd::KbdDirectRect r1 = baldur_kbd::unpackDirectRect(
        __atomic_load_n(&gKbdDirectRectPacked, __ATOMIC_ACQUIRE));
    const baldur_kbd::KbdDirectRect r2 = baldur_kbd::unpackDirectRect(
        __atomic_load_n(&gKbdDirectRect2Packed, __ATOMIC_ACQUIRE));

    char buf[256];
    snprintf(buf, sizeof(buf),
             "ready=%u active=%u kbd_sent=%u kbd_err=%u set=%u get=%u err=%u drop=%u wdog=%u "
             "r1=%u,%u,%u,%u r2=%u,%u,%u,%u",
             __atomic_load_n(&gKbdReady, __ATOMIC_ACQUIRE),
             __atomic_load_n(&gKbdHasActiveInput, __ATOMIC_ACQUIRE) ? 1u : 0u,
             __atomic_load_n(&gKbdSent, __ATOMIC_RELAXED),
             __atomic_load_n(&gKbdErr, __ATOMIC_RELAXED),
             __atomic_load_n(&gKbdInjectSetCnt, __ATOMIC_RELAXED),
             __atomic_load_n(&gKbdInjectGetCnt, __ATOMIC_RELAXED),
             __atomic_load_n(&gKbdInjectErrCnt, __ATOMIC_RELAXED),
             __atomic_load_n(&gKbdInjectDropCnt, __ATOMIC_RELAXED),
             __atomic_load_n(&gKbdWdogReleases, __ATOMIC_RELAXED),
             r1.x0, r1.y0, r1.x1, r1.y1,
             r2.x0, r2.y0, r2.x1, r2.y1);
    return SYSCTL_OUT(req, buf, strlen(buf) + 1u);
}

void registerKbdSysctl()
{
    if (gKbdSysctlReg) {
        return;
    }
    gKbdSysctlOid.oid_parent = &sysctl__kern_children;
    gKbdSysctlOid.oid_number = OID_AUTO;
    gKbdSysctlOid.oid_kind = CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2;
    gKbdSysctlOid.oid_name = "baldur_kbd";
    gKbdSysctlOid.oid_handler = kbdDiagSysctlHandler;
    gKbdSysctlOid.oid_fmt = "A";
    gKbdSysctlOid.oid_descr = "BALDUR Virtual HID Keyboard & Feature Report ID 7 telemetry";
    gKbdSysctlOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gKbdSysctlOid);
    gKbdSysctlReg = true;
}

}  // namespace

extern "C" void baldur_kbd_start(IOService *platform)
{
    if (!platform) {
        return;
    }
    uint32_t enabled = 1u;
    (void)PE_parse_boot_argn("baldur-kbd", &enabled, sizeof(enabled));
    if (!enabled) {
        return;
    }
    if (__atomic_exchange_n(&gKbdStarted, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return;
    }
    if (!baldur_hid_ensure_ready()) {
        IOLog("BALDUR Kbd: IOHIDDevice adoption unavailable\n");
        __atomic_store_n(&gKbdStarted, 0u, __ATOMIC_RELEASE);
        return;
    }

    auto cleanupPrePublish = []() {
        if (gKbdRingLock) {
            IOSimpleLockFree(gKbdRingLock);
            gKbdRingLock = nullptr;
        }
        gKbdReportBytes = nullptr;
        gConsReportBytes = nullptr;
        OSSafeReleaseNULL(gKbdReportDesc);
        OSSafeReleaseNULL(gConsReportDesc);
        __atomic_store_n(&gKbdStarted, 0u, __ATOMIC_RELEASE);
    };

    // Allocate synchronization lock & pre-allocated HID report buffers BEFORE publishing devices.
    gKbdRingLock = IOSimpleLockAlloc();
    gKbdReportDesc = IOBufferMemoryDescriptor::withCapacity(baldur_kbd::kKbdReportLen, kIODirectionOut, false);
    gConsReportDesc = IOBufferMemoryDescriptor::withCapacity(baldur_kbd::kConsumerReportLen, kIODirectionOut, false);
    if (!gKbdRingLock || !gKbdReportDesc || !gConsReportDesc) {
        IOLog("BALDUR Kbd: failed to allocate ring lock or HID report descriptors\n");
        cleanupPrePublish();
        return;
    }
    gKbdReportDesc->setLength(baldur_kbd::kKbdReportLen);
    gConsReportDesc->setLength(baldur_kbd::kConsumerReportLen);
    gKbdReportBytes = static_cast<uint8_t *>(gKbdReportDesc->getBytesNoCopy());
    gConsReportBytes = static_cast<uint8_t *>(gConsReportDesc->getBytesNoCopy());
    if (!gKbdReportBytes || !gConsReportBytes) {
        IOLog("BALDUR Kbd: report descriptor backing memory unavailable\n");
        cleanupPrePublish();
        return;
    }

    BaldurHidConfig kbdCfg = {};
    kbdCfg.transport = "USB";
    kbdCfg.manufacturer = "BALDUR";
    kbdCfg.product = "BALDUR Virtual Keyboard";
    kbdCfg.vendorId = baldur_kbd::kKbdVendorId;
    kbdCfg.productId = baldur_kbd::kKbdProductId;
    kbdCfg.locationId = baldur_kbd::kKbdLocationId;
    kbdCfg.primaryUsagePage = 0x01u;
    kbdCfg.primaryUsage = 0x06u;
    kbdCfg.reportDescriptor = kKeyboardDescriptor;
    kbdCfg.reportDescriptorLen = static_cast<uint32_t>(sizeof(kKeyboardDescriptor));
    kbdCfg.digitizer = false;
    kbdCfg.builtIn = false;
    kbdCfg.displayUuid = nullptr;
    kbdCfg.skipEventDriverMatch = false;
    kbdCfg.hasCountryCode = true;
    kbdCfg.countryCode = 0u;
    kbdCfg.getReportCallback = nullptr;
    kbdCfg.setReportCallback = kbdSetReportCallback;
    kbdCfg.callbackCtx = nullptr;

    IOService *kbdDev = baldur_hid_create_device(platform, &kbdCfg);
    if (!kbdDev) {
        IOLog("BALDUR Kbd: failed to publish virtual keyboard IOHIDDevice\n");
        cleanupPrePublish();
        return;
    }
    __atomic_store_n(&gKbdDev, kbdDev, __ATOMIC_RELEASE);

    thread_t kth = nullptr;
    if (kernel_thread_start(kbdWorkerThread, nullptr, &kth) != KERN_SUCCESS) {
        IOLog("BALDUR Kbd: failed to start kbdWorkerThread\n");
        registerKbdSysctl();
        return;
    }
    thread_deallocate(kth);

    BaldurHidConfig ctrlCfg = {};
    ctrlCfg.transport = "Virtual";
    ctrlCfg.manufacturer = "BALDUR";
    ctrlCfg.product = "BALDUR Keyboard Control";
    ctrlCfg.vendorId = baldur_kbd::kCtrlVendorId;
    ctrlCfg.productId = baldur_kbd::kCtrlProductId;
    ctrlCfg.locationId = baldur_kbd::kCtrlLocationId;
    ctrlCfg.primaryUsagePage = 0xff00u;
    ctrlCfg.primaryUsage = 0x01u;
    ctrlCfg.reportDescriptor = kVendorCtrlDescriptor;
    ctrlCfg.reportDescriptorLen = static_cast<uint32_t>(sizeof(kVendorCtrlDescriptor));
    ctrlCfg.digitizer = false;
    ctrlCfg.builtIn = false;
    ctrlCfg.displayUuid = nullptr;
    ctrlCfg.skipEventDriverMatch = true;
    ctrlCfg.hasCountryCode = false;
    ctrlCfg.countryCode = 0u;
    ctrlCfg.getReportCallback = ctrlGetReportCallback;
    ctrlCfg.setReportCallback = ctrlSetReportCallback;
    ctrlCfg.callbackCtx = nullptr;

    IOService *ctrlDev = baldur_hid_create_device(platform, &ctrlCfg);
    if (!ctrlDev) {
        IOLog("BALDUR Kbd: failed to publish vendor control IOHIDDevice\n");
        registerKbdSysctl();
        return;
    }
    __atomic_store_n(&gCtrlDev, ctrlDev, __ATOMIC_RELEASE);
    __atomic_store_n(&gKbdReady, 1u, __ATOMIC_RELEASE);
    registerKbdSysctl();
    IOLog("BALDUR Kbd: virtual keyboard (0x%04x:0x%04x) + vendor control (0x%04x:0x%04x, Feature ID %u) ready\n",
          baldur_kbd::kKbdVendorId, baldur_kbd::kKbdProductId,
          baldur_kbd::kCtrlVendorId, baldur_kbd::kCtrlProductId,
          static_cast<unsigned>(baldur_kbd::kKbdInjectReportId));
}

extern "C" bool baldur_kbd_in_direct_rect(int32_t px, int32_t py)
{
    const baldur_kbd::KbdDirectRect r1 = baldur_kbd::unpackDirectRect(
        __atomic_load_n(&gKbdDirectRectPacked, __ATOMIC_ACQUIRE));
    if (baldur_kbd::directRectContains(r1, px, py)) {
        return true;
    }
    const baldur_kbd::KbdDirectRect r2 = baldur_kbd::unpackDirectRect(
        __atomic_load_n(&gKbdDirectRect2Packed, __ATOMIC_ACQUIRE));
    return baldur_kbd::directRectContains(r2, px, py);
}
