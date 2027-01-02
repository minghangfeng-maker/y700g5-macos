// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur) Root Power-Button Sleep Daemon.
//
// Listens to "Baldur Buttons" power button usage — both the vendor-defined
// power usage (UsagePage 0xFF00, Usage 0x30) and legacy Consumer Control Power
// (UsagePage 0x0C, Usage 0x30) — via IOHIDManager in the system root
// LaunchDaemon context so short power-button presses trigger real
// IOPMSleepSystem() (platform-sleep=1 s2idle + DT2W) on BOTH the Desktop and
// the Lock Screen, while preserving wake presses and >= 1.5s emergency
// display/touch rescue holds.
//
// M17.1 wake-press handling:
//   When the panel/DPU is dark at press time (the 1-2 s sleep-entry window,
//   DarkWake, or a PDC power-key wake whose display has not been restored yet),
//   never silently drop the release. Declare local user activity immediately on
//   the press with IOPMAssertionDeclareUserActivity("baldur power key wake",
//   kIOPMUserActiveLocal) so powerd brings the display up / promotes DarkWake to
//   FullWake, mark the press as a wake press, and suppress any sleep request on
//   its release. The normal "display on, press power to sleep" gesture is left
//   untouched.
//
//   To avoid turning the press that started a sleep into a wake press when the
//   HID callback is delivered late (e.g. loginwindow/powerd's native "Sleep On
//   Power Button" path beat us to kIOMessageSystemWillSleep), presses are
//   classified with IOHIDValueGetTimeStamp() (OS AbsoluteTime = mach_absolute_time):
//     - event predates the current sleep-entry / display-off boundary => it is
//       the press that originated this sleep transition, never a wake press;
//     - event predates the last wake boundary => it is the press that woke the
//       system (or lost the race with it), and its release must never sleep.

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/IOMessage.h>
#include <IOKit/hid/IOHIDElement.h>
#include <IOKit/hid/IOHIDKeys.h>
#include <IOKit/hid/IOHIDManager.h>
#include <IOKit/hid/IOHIDValue.h>
#include <IOKit/pwr_mgt/IOPMLib.h>
#include <mach/mach_time.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <time.h>

static const int kBaldurButtonsVid = 6127;   /* 0x17EF */
static const int kBaldurButtonsPid = 45058;  /* 0xB002 */
static const uint32_t kBaldurVendorUsagePage  = 0xFF00u;
static const uint32_t kBaldurVendorPowerUsage = 0x30u;

static const uint64_t kMaxShortPressMs    = 1300ULL;
static const uint64_t kWakeGraceNs        = 2000000000ULL;  /* 2.0 s */
static const uint64_t kDisplayOnGraceNs   = 1500000000ULL;  /* 1.5 s */
static const uint64_t kSleepDebounceNs    = 2500000000ULL;  /* 2.5 s */
static const CFTimeInterval kWakeAssertionTimeoutSec     = 4.0;
static const CFTimeInterval kWakeAssertionDisplayOnSec   = 0.5;

#define kBaldurWakeActivityName "baldur power key wake"

static io_connect_t gRootPort = IO_OBJECT_NULL;
static IONotificationPortRef gPwrNotifyPort = NULL;
static io_object_t gPwrNotifier = IO_OBJECT_NULL;

static IONotificationPortRef gDispNotifyPort = NULL;
static io_object_t gDispNotifier = IO_OBJECT_NULL;

static bool gSystemSleeping = false;
static bool gDisplayAwake = true;
static uint64_t gLastWakeNs = 0;
static uint64_t gLastDisplayOnNs = 0;
static uint64_t gLastSleepReqNs = 0;

/* OS AbsoluteTime (mach_absolute_time) boundaries used to classify late HID
 * events against the sleep/wake transitions they belong to. */
static uint64_t gSleepEntryAbs = 0;      /* kIOMessageSystemWillSleep observed */
static uint64_t gLastDisplayOffAbs = 0;  /* display WillPowerOff observed */
static uint64_t gLastWakeAbs = 0;        /* wake started / completed */

static uint64_t gDownNs = 0;
static bool gDownDisplayAwake = false;
static uint64_t gDownSleepEntries = 0;
static bool gDownWakePress = false;
static bool gDownOriginatingSleep = false;
static bool gDownDeclaredActivity = false;

/* Active UserIsActive assertion ID declared on wake presses; always released on
 * display-on, sleep/wake completion, or a 4.0 s safety timer so it never lingers. */
static IOPMAssertionID gWakeAssertionId = 0;
static CFRunLoopTimerRef gWakeReleaseTimer = NULL;

static uint64_t nowNs(void) {
    return clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
}

static void cancelWakeReleaseTimer(void) {
    if (gWakeReleaseTimer != NULL) {
        CFRunLoopTimerInvalidate(gWakeReleaseTimer);
        CFRelease(gWakeReleaseTimer);
        gWakeReleaseTimer = NULL;
    }
}

static void releasePowerKeyWakeAssertion(const char *reason) {
    cancelWakeReleaseTimer();
    if (gWakeAssertionId != 0) {
        const IOPMAssertionID aid = gWakeAssertionId;
        gWakeAssertionId = 0;
        const IOReturn rc = IOPMAssertionRelease(aid);
        fprintf(stderr,
                "[baldur-powerbuttond] released wake assertion aid=%u (%s) rc=0x%x\n",
                (unsigned)aid, reason ? reason : "unknown", (unsigned)rc);
        fflush(stderr);
    }
}

static void wakeReleaseTimeoutCallback(CFRunLoopTimerRef timer, void *info) {
    (void)timer;
    (void)info;
    releasePowerKeyWakeAssertion("timeout");
}

static void wakeReleaseDisplayOnCallback(CFRunLoopTimerRef timer, void *info) {
    (void)timer;
    (void)info;
    releasePowerKeyWakeAssertion("display-has-powered-on");
}

static void armWakeReleaseTimer(CFTimeInterval delaySec,
                                CFRunLoopTimerCallBack callback) {
    cancelWakeReleaseTimer();
    CFRunLoopTimerRef timer = CFRunLoopTimerCreate(
        kCFAllocatorDefault,
        CFAbsoluteTimeGetCurrent() + delaySec,
        0.0,
        0,
        0,
        callback,
        NULL);
    if (timer != NULL) {
        gWakeReleaseTimer = timer;
        CFRunLoopAddTimer(CFRunLoopGetMain(), timer, kCFRunLoopDefaultMode);
    }
}

static bool queryDpuPowered(void) {
    char buf[512];
    size_t len = sizeof(buf) - 1;
    if (sysctlbyname("kern.baldur_dpu", buf, &len, NULL, 0) != 0) {
        return gDisplayAwake;
    }
    buf[len] = '\0';
    const char *p = strstr(buf, "pwr=");
    if (!p) return gDisplayAwake;
    return atoi(p + 4) != 0;
}

static uint64_t querySleepEntries(void) {
    char buf[512];
    size_t len = sizeof(buf) - 1;
    if (sysctlbyname("kern.baldur_sleep", buf, &len, NULL, 0) != 0) {
        return 0;
    }
    buf[len] = '\0';
    const char *p = strstr(buf, "entries=");
    if (!p) return 0;
    return strtoull(p + 8, NULL, 10);
}

/* Ask powerd to power the display on / promote DarkWake to FullWake and reset
 * the wake/sleep debounce so the release of this same press cannot sleep.
 * Release any prior assertion first so every wake press gets a clean fresh
 * trigger, and arm a 4.0 s one-shot timer so the assertion can never linger. */
static IOReturn declarePowerKeyWake(uint64_t now) {
    if (gWakeAssertionId != 0) {
        releasePowerKeyWakeAssertion("re-declare");
    }
    IOPMAssertionID aid = 0;
    const IOReturn rc = IOPMAssertionDeclareUserActivity(
        CFSTR(kBaldurWakeActivityName), kIOPMUserActiveLocal, &aid);
    if (rc == kIOReturnSuccess && aid != 0) {
        gWakeAssertionId = aid;
        armWakeReleaseTimer(kWakeAssertionTimeoutSec, wakeReleaseTimeoutCallback);
    }
    gLastWakeNs = now;
    gLastSleepReqNs = now;
    return rc;
}

static void systemPowerCallback(void *refcon, io_service_t service,
                                natural_t msgType, void *msgArg) {
    (void)refcon;
    (void)service;
    switch (msgType) {
    case kIOMessageCanSystemSleep:
        IOAllowPowerChange(gRootPort, (long)msgArg);
        break;
    case kIOMessageSystemWillSleep:
        releasePowerKeyWakeAssertion("system-will-sleep");
        gSystemSleeping = true;
        gSleepEntryAbs = mach_absolute_time();
        gDownNs = 0;
        gDownWakePress = false;
        gDownOriginatingSleep = false;
        gDownDeclaredActivity = false;
        IOAllowPowerChange(gRootPort, (long)msgArg);
        break;
    case kIOMessageSystemWillNotSleep:
        gSystemSleeping = false;
        gLastWakeNs = nowNs();
        gLastWakeAbs = mach_absolute_time();
        gDownNs = 0;
        gDownWakePress = false;
        gDownOriginatingSleep = false;
        gDownDeclaredActivity = false;
        break;
    case kIOMessageSystemHasPoweredOn:
        releasePowerKeyWakeAssertion("system-has-powered-on");
        gSystemSleeping = false;
        gLastWakeNs = nowNs();
        gLastWakeAbs = mach_absolute_time();
        gDownNs = 0;
        gDownWakePress = false;
        gDownOriginatingSleep = false;
        gDownDeclaredActivity = false;
        break;
    case kIOMessageSystemWillPowerOn:
        /* Wake has started. HasPoweredOn is not dispatched for DarkWake, so
         * stamp the wake boundary here as well; any press generated before
         * this instant belongs to the wake, not to a new sleep request. */
        gLastWakeNs = nowNs();
        gLastWakeAbs = mach_absolute_time();
        break;
    default:
        break;
    }
}

static void displayPowerCallback(void *refcon, io_service_t service,
                                 natural_t msgType, void *msgArg) {
    (void)refcon;
    (void)service;
    (void)msgArg;
    if (msgType == kIOMessageDeviceWillPowerOff) {
        gDisplayAwake = false;
        gLastDisplayOffAbs = mach_absolute_time();
    } else if (msgType == kIOMessageDeviceHasPoweredOn) {
        gDisplayAwake = true;
        gLastDisplayOnNs = nowNs();
        if (gWakeAssertionId != 0) {
            /* Give loginwindow 0.5 s after display power-on to observe user
             * activity, then release the wake assertion cleanly. */
            armWakeReleaseTimer(kWakeAssertionDisplayOnSec,
                                wakeReleaseDisplayOnCallback);
        }
    }
}

static void hidInputCallback(void *context, IOReturn result, void *sender,
                             IOHIDValueRef value) {
    (void)context;
    (void)sender;
    if (result != kIOReturnSuccess || !value) return;

    IOHIDElementRef elem = IOHIDValueGetElement(value);
    if (!elem) return;

    const uint32_t page = IOHIDElementGetUsagePage(elem);
    const uint32_t usage = IOHIDElementGetUsage(elem);
    const bool isVendorPower =
        (page == kBaldurVendorUsagePage && usage == kBaldurVendorPowerUsage);
    const bool isLegacyConsumerPower =
        (page == kHIDPage_Consumer && usage == kHIDUsage_Csmr_Power);
    if (!isVendorPower && !isLegacyConsumerPower) {
        return;
    }

    const CFIndex pressed = IOHIDValueGetIntegerValue(value);
    const uint64_t t = nowNs();

    if (pressed != 0) {
        if (gDownNs != 0) {
            /* Repeated "pressed" value while the button is already down: keep
             * the original press classification and press duration. */
            return;
        }
        const uint64_t evAbs = IOHIDValueGetTimeStamp(value);
        const bool dpuPowered = queryDpuPowered();
        const bool displayReady = gDisplayAwake && dpuPowered;
        const bool sleepEntryPending = gSystemSleeping ||
            (gLastSleepReqNs != 0 && (t - gLastSleepReqNs) < kSleepDebounceNs);
        const bool needWake = sleepEntryPending || !displayReady;
        /* Event timestamps are OS AbsoluteTime ticks; boundaries are too. */
        const bool predatesSleepEntry =
            (evAbs != 0) && (gSleepEntryAbs != 0) && (evAbs <= gSleepEntryAbs);
        const bool predatesDisplayOff =
            (evAbs != 0) && (gLastDisplayOffAbs != 0) && (evAbs <= gLastDisplayOffAbs);
        const bool predatesLastWake =
            (evAbs != 0) && (gLastWakeAbs != 0) && (evAbs <= gLastWakeAbs);

        gDownNs = t;
        gDownDisplayAwake = displayReady;
        gDownSleepEntries = querySleepEntries();
        gDownWakePress = false;
        gDownOriginatingSleep = false;
        gDownDeclaredActivity = false;

        if (needWake && (predatesSleepEntry || predatesDisplayOff) && !predatesLastWake) {
            /* Late HID delivery of the very press that started this sleep
             * transition (native loginwindow/powerd path won the race). Never
             * turn "press power to sleep" into "stay awake". */
            gDownOriginatingSleep = true;
            fprintf(stderr,
                    "[baldur-powerbuttond] press: late delivery of sleep-originating press "
                    "(ev_abs=%llu sleep_entry_abs=%llu display_off_abs=%llu display_awake=%d "
                    "dpu_pwr=%d sleeping=%d entry_pending=%d) -> not a wake press\n",
                    (unsigned long long)evAbs,
                    (unsigned long long)gSleepEntryAbs,
                    (unsigned long long)gLastDisplayOffAbs,
                    gDisplayAwake ? 1 : 0, dpuPowered ? 1 : 0,
                    gSystemSleeping ? 1 : 0, sleepEntryPending ? 1 : 0);
            fflush(stderr);
            return;
        }
        if (needWake) {
            gDownWakePress = true;
            gDownDeclaredActivity = true;
            const IOReturn rc = declarePowerKeyWake(t);
            fprintf(stderr,
                    "[baldur-powerbuttond] wake press: IOPMAssertionDeclareUserActivity(\"%s\", "
                    "kIOPMUserActiveLocal) rc=0x%x aid=%u "
                    "(display_awake=%d dpu_pwr=%d sleeping=%d entry_pending=%d "
                    "ev_abs=%llu sleep_entry_abs=%llu display_off_abs=%llu last_wake_abs=%llu)\n",
                    kBaldurWakeActivityName, (unsigned)rc, (unsigned)gWakeAssertionId,
                    gDisplayAwake ? 1 : 0, dpuPowered ? 1 : 0,
                    gSystemSleeping ? 1 : 0, sleepEntryPending ? 1 : 0,
                    (unsigned long long)evAbs,
                    (unsigned long long)gSleepEntryAbs,
                    (unsigned long long)gLastDisplayOffAbs,
                    (unsigned long long)gLastWakeAbs);
            fflush(stderr);
            return;
        }
        if (predatesLastWake) {
            /* Late HID delivery of the press generated at/before the last wake:
             * it woke the machine. Its release must never request sleep. */
            gDownWakePress = true;
            fprintf(stderr,
                    "[baldur-powerbuttond] press: late delivery of wake-originating press "
                    "(ev_abs=%llu last_wake_abs=%llu) -> mark as wake press, release will not sleep\n",
                    (unsigned long long)evAbs, (unsigned long long)gLastWakeAbs);
            fflush(stderr);
            return;
        }
        return;
    }

    /* Power button released */
    if (gDownNs == 0) return;
    const uint64_t durMs = (t >= gDownNs) ? ((t - gDownNs) / 1000000ULL) : 0ULL;
    const bool wasDisplayAwake = gDownDisplayAwake;
    const uint64_t downEntries = gDownSleepEntries;
    const bool wakePress = gDownWakePress;
    const bool originatingSleep = gDownOriginatingSleep;
    const bool declaredActivity = gDownDeclaredActivity;
    gDownNs = 0;
    gDownWakePress = false;
    gDownOriginatingSleep = false;
    gDownDeclaredActivity = false;

    if (wakePress) {
        if (declaredActivity) {
            fprintf(stderr,
                    "[baldur-powerbuttond] release (%llu ms): wake press (user activity declared "
                    "on press) -> no sleep request\n",
                    (unsigned long long)durMs);
        } else {
            fprintf(stderr,
                    "[baldur-powerbuttond] release (%llu ms): wake-originating press (press "
                    "predates last wake, no activity declaration needed) -> no sleep request\n",
                    (unsigned long long)durMs);
        }
        fflush(stderr);
        return;
    }
    if (originatingSleep) {
        fprintf(stderr,
                "[baldur-powerbuttond] release (%llu ms): late sleep-originating press "
                "-> no wake, no sleep\n",
                (unsigned long long)durMs);
        fflush(stderr);
        return;
    }
    if (!wasDisplayAwake) {
        /* Defensive fallback: display was dark at press time but the press was
         * not classified above (e.g. timestamp unavailable). Never silently
         * ignore a dark-screen press: wake the display now. */
        const IOReturn rc = declarePowerKeyWake(t);
        fprintf(stderr,
                "[baldur-powerbuttond] release (%llu ms): display was off (wake press fallback): "
                "IOPMAssertionDeclareUserActivity(\"%s\", kIOPMUserActiveLocal) rc=0x%x aid=%u\n",
                (unsigned long long)durMs, kBaldurWakeActivityName,
                (unsigned)rc, (unsigned)gWakeAssertionId);
        fflush(stderr);
        return;
    }
    if (gSystemSleeping) {
        fprintf(stderr, "[baldur-powerbuttond] ignored release (%llu ms): sleep already in progress\n",
                (unsigned long long)durMs);
        fflush(stderr);
        return;
    }
    if (gLastWakeNs != 0 && (t - gLastWakeNs) < kWakeGraceNs) {
        fprintf(stderr, "[baldur-powerbuttond] ignored release (%llu ms): within system wake grace\n",
                (unsigned long long)durMs);
        fflush(stderr);
        return;
    }
    if (gLastDisplayOnNs != 0 && (t - gLastDisplayOnNs) < kDisplayOnGraceNs) {
        fprintf(stderr, "[baldur-powerbuttond] ignored release (%llu ms): within display-on grace\n",
                (unsigned long long)durMs);
        fflush(stderr);
        return;
    }
    if (querySleepEntries() != downEntries) {
        fprintf(stderr, "[baldur-powerbuttond] ignored release (%llu ms): sleep entry changed\n",
                (unsigned long long)durMs);
        fflush(stderr);
        return;
    }
    if (gLastSleepReqNs != 0 && (t - gLastSleepReqNs) < kSleepDebounceNs) {
        fprintf(stderr, "[baldur-powerbuttond] ignored release (%llu ms): within sleep debounce\n",
                (unsigned long long)durMs);
        fflush(stderr);
        return;
    }
    if (durMs > kMaxShortPressMs) {
        fprintf(stderr, "[baldur-powerbuttond] ignored long press (%llu ms > %llu ms)\n",
                (unsigned long long)durMs, (unsigned long long)kMaxShortPressMs);
        fflush(stderr);
        return;
    }

    gLastSleepReqNs = t;
    const IOReturn rc = IOPMSleepSystem(gRootPort);
    fprintf(stderr, "[baldur-powerbuttond] short power press (%llu ms) -> IOPMSleepSystem rc=0x%x\n",
            (unsigned long long)durMs, (unsigned)rc);
    fflush(stderr);
}

static CFDictionaryRef createButtonsMatchDict(void) {
    CFMutableDictionaryRef dict = CFDictionaryCreateMutable(
        kCFAllocatorDefault, 0,
        &kCFTypeDictionaryKeyCallBacks,
        &kCFTypeDictionaryValueCallBacks);
    if (!dict) return NULL;
    int vid = kBaldurButtonsVid;
    int pid = kBaldurButtonsPid;
    int page = kHIDPage_Consumer;
    CFNumberRef nVid = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &vid);
    CFNumberRef nPid = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &pid);
    CFNumberRef nPage = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &page);
    CFDictionarySetValue(dict, CFSTR(kIOHIDVendorIDKey), nVid);
    CFDictionarySetValue(dict, CFSTR(kIOHIDProductIDKey), nPid);
    CFDictionarySetValue(dict, CFSTR(kIOHIDPrimaryUsagePageKey), nPage);
    CFRelease(nVid);
    CFRelease(nPid);
    CFRelease(nPage);
    return dict;
}

int main(void) {
    gDisplayAwake = queryDpuPowered();
    gRootPort = IORegisterForSystemPower(NULL, &gPwrNotifyPort,
                                         systemPowerCallback, &gPwrNotifier);
    if (gRootPort == IO_OBJECT_NULL) {
        fprintf(stderr, "[baldur-powerbuttond] ERROR: IORegisterForSystemPower failed\n");
        return 1;
    }
    CFRunLoopAddSource(CFRunLoopGetMain(),
                       IONotificationPortGetRunLoopSource(gPwrNotifyPort),
                       kCFRunLoopDefaultMode);

    io_service_t wrangler = IOServiceGetMatchingService(
        kIOMainPortDefault, IOServiceMatching("IODisplayWrangler"));
    if (wrangler != IO_OBJECT_NULL) {
        gDispNotifyPort = IONotificationPortCreate(kIOMainPortDefault);
        if (gDispNotifyPort) {
            CFRunLoopAddSource(CFRunLoopGetMain(),
                               IONotificationPortGetRunLoopSource(gDispNotifyPort),
                               kCFRunLoopDefaultMode);
            (void)IOServiceAddInterestNotification(
                gDispNotifyPort, wrangler, kIOGeneralInterest,
                displayPowerCallback, NULL, &gDispNotifier);
        }
        IOObjectRelease(wrangler);
    }

    IOHIDManagerRef mgr = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
    if (!mgr) {
        fprintf(stderr, "[baldur-powerbuttond] ERROR: IOHIDManagerCreate failed\n");
        return 1;
    }
    CFDictionaryRef match = createButtonsMatchDict();
    IOHIDManagerSetDeviceMatching(mgr, match);
    if (match) CFRelease(match);
    IOHIDManagerRegisterInputValueCallback(mgr, hidInputCallback, NULL);
    IOHIDManagerScheduleWithRunLoop(mgr, CFRunLoopGetMain(), kCFRunLoopDefaultMode);

    const IOReturn openRc = IOHIDManagerOpen(mgr, kIOHIDOptionsTypeNone);
    if (openRc != kIOReturnSuccess) {
        fprintf(stderr, "[baldur-powerbuttond] ERROR: IOHIDManagerOpen rc=0x%x\n", (unsigned)openRc);
        return 1;
    }

    fprintf(stderr, "[baldur-powerbuttond] started (display_awake=%d sleep_entries=%llu)\n",
            gDisplayAwake ? 1 : 0, (unsigned long long)querySleepEntries());
    fflush(stderr);
    CFRunLoopRun();
    return 0;
}
