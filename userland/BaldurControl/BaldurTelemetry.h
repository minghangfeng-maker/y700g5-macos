// SPDX-License-Identifier: BSD-2-Clause-Patent
// Unprivileged battery, PMIC charge-control & CPU profile telemetry reader
// for Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur) on macOS 27.3.
#import <Foundation/Foundation.h>

typedef struct {
    BOOL valid;
    BOOL kernelBattSupported;
    int stage;
    int percent;
    int voltageMv;
    int currentMa;          // positive = charging, negative = discharging
    long long powerMw;      // positive = charging, negative = discharging
    int usbVoltageMv;
    int usbCurrentMa;
    long long usbPowerMw;
    int usbType;
    double tempC;
    BOOL tempValid;
    BOOL acOnline;
    BOOL charging;
    BOOL fullyCharged;
    char state[24];         // charging, discharging, bypass, limit, full, idle, offline
    BOOL bypassRequested;
    BOOL bypassActive;
    char bypassState[24];   // off, pending, curr_limit, at_limit, failed
    char ctrlState[24];     // idle, pending, confirmed, failed
    int chargeLimit;        // 0 = off/100%, or 50..100
    int chgLimMa;
    int chgMaxMa;
    int pmicRc;

    BOOL cpuValid;
    BOOL cpuReady;
    int d0MHz;
    int d1MHz;
    int d0Util;
    int d1Util;
    double socTempC;
    BOOL socTempValid;
    int powerProfile;       // 0 = balanced, 1 = performance, 2 = powersave
    BOOL powerProfileValid;
    int panelHz;

    BOOL keyboardInstalled;
    BOOL keyboardRunning;

    BOOL sdamSupported;
    int nextBoot;           // -1 = unavailable (ENOENT/ENXIO), 0 = default/none, 1 = Android, 2 = macOS, 4 = UEFI Menu
} BaldurTelemetrySnapshot;

NS_ASSUME_NONNULL_BEGIN

// Safe to call on a serial background GCD queue (no AppKit UI calls).
BaldurTelemetrySnapshot BaldurReadTelemetry(void);
// Call on main queue to populate AppKit-only fields (running applications).
void BaldurPopulateMainThreadTelemetry(BaldurTelemetrySnapshot *snapshot);
NSString *BaldurKeyboardAppPath(void);
NSString *BaldurUsbTypeLabel(int usbType);

NS_ASSUME_NONNULL_END
