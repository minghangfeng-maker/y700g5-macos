// SPDX-License-Identifier: BSD-2-Clause-Patent
#import "BaldurTelemetry.h"
#import <AppKit/AppKit.h>
#import <IOKit/IOKitLib.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>

static BOOL readSysctlInt(const char *name, int *outVal) {
    int v = 0;
    size_t len = sizeof(v);
    if (sysctlbyname(name, &v, &len, NULL, 0) != 0 || len != sizeof(v)) {
        return NO;
    }
    *outVal = v;
    return YES;
}

static BOOL readSysctlString(const char *name, char *buf, size_t cap) {
    if (!buf || cap < 2) return NO;
    size_t len = cap - 1;
    if (sysctlbyname(name, buf, &len, NULL, 0) != 0) {
        return NO;
    }
    if (len >= cap) len = cap - 1;
    buf[len] = '\0';
    return YES;
}

static void parseKeyValueLine(const char *line, void (^handler)(const char *key, const char *val)) {
    char copy[512];
    strlcpy(copy, line, sizeof(copy));
    char *saveptr = NULL;
    for (char *tok = strtok_r(copy, " \t\r\n", &saveptr); tok != NULL;
         tok = strtok_r(NULL, " \t\r\n", &saveptr)) {
        char *eq = strchr(tok, '=');
        if (!eq) continue;
        *eq = '\0';
        handler(tok, eq + 1);
    }
}

static void fallbackReadIOPMPowerSource(BaldurTelemetrySnapshot *s) {
    io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("IOPMPowerSource"));
    if (!svc) return;
    CFMutableDictionaryRef props = NULL;
    if (IORegistryEntryCreateCFProperties(svc, &props, kCFAllocatorDefault, 0) == KERN_SUCCESS && props) {
        NSDictionary *dict = (__bridge_transfer NSDictionary *)props;
        NSNumber *curCap = dict[@"CurrentCapacity"];
        NSNumber *maxCap = dict[@"MaxCapacity"];
        NSNumber *ext = dict[@"AppleRawExternalConnected"] ?: dict[@"ExternalConnected"];
        NSNumber *chg = dict[@"IsCharging"];
        NSNumber *full = dict[@"FullyCharged"];
        NSNumber *volt = dict[@"Voltage"];
        NSNumber *amp = dict[@"InstantAmperage"] ?: dict[@"Amperage"];
        NSNumber *temp = dict[@"Temperature"];
        if (curCap && maxCap && maxCap.intValue > 0) {
            int pct = (curCap.intValue * 100) / maxCap.intValue;
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
            s->percent = pct;
            s->valid = YES;
        }
        if (ext) s->acOnline = ext.boolValue;
        if (chg) s->charging = chg.boolValue;
        if (full) s->fullyCharged = full.boolValue;
        if (volt) s->voltageMv = volt.intValue;
        if (amp) s->currentMa = amp.intValue;
        if (s->voltageMv > 0) {
            s->powerMw = ((long long)s->voltageMv * (long long)s->currentMa) / 1000LL;
        }
        if (temp) {
            double t = temp.doubleValue / 100.0;
            if (t >= -40.0 && t <= 90.0) {
                s->tempC = t;
                s->tempValid = YES;
            }
        }
        if (!s->acOnline) strlcpy(s->state, "discharging", sizeof(s->state));
        else if (s->fullyCharged) strlcpy(s->state, "full", sizeof(s->state));
        else if (s->charging) strlcpy(s->state, "charging", sizeof(s->state));
        else strlcpy(s->state, "idle", sizeof(s->state));
    }
    IOObjectRelease(svc);
}

NSString *BaldurKeyboardAppPath(void) {
    NSFileManager *fm = [NSFileManager defaultManager];
    NSArray<NSString *> *candidates = @[
        @"/Applications/BaldurKeyboard.app",
        [NSHomeDirectory() stringByAppendingPathComponent:@"Applications/BaldurKeyboard.app"],
    ];
    for (NSString *path in candidates) {
        if ([fm fileExistsAtPath:path]) {
            return path;
        }
    }
    return @"";
}

NSString *BaldurUsbTypeLabel(int usbType) {
    switch (usbType) {
        case 1: return @"USB SDP";
        case 2: return @"USB DCP";
        case 3: return @"USB CDP";
        case 5: return @"USB-C";
        case 6: return @"USB-C PD";
        case 7: return @"USB-C PD DRP";
        case 8: return @"USB-C PPS";
        default: return @"外接电源";
    }
}

BaldurTelemetrySnapshot BaldurReadTelemetry(void) {
    BaldurTelemetrySnapshot s;
    memset(&s, 0, sizeof(s));
    s.chgLimMa = -1;
    s.chgMaxMa = -1;
    s.nextBoot = -1;
    strlcpy(s.state, "offline", sizeof(s.state));
    strlcpy(s.bypassState, "off", sizeof(s.bypassState));
    strlcpy(s.ctrlState, "idle", sizeof(s.ctrlState));

    char buf[512];
    if (readSysctlString("kern.baldur_batt_info", buf, sizeof(buf))) {
        s.kernelBattSupported = YES;
        __block BaldurTelemetrySnapshot tmp = s;
        __block BOOL hasTempValidKey = NO;
        __block BOOL explicitTempValid = NO;
        __block long parsedTempDc = -999;
        __block BOOL hasTempDc = NO;
        parseKeyValueLine(buf, ^(const char *key, const char *val) {
            if (strcmp(key, "stage") == 0) tmp.stage = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "pct") == 0) tmp.percent = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "mv") == 0) tmp.voltageMv = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "ma") == 0) tmp.currentMa = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "mw") == 0) tmp.powerMw = strtoll(val, NULL, 10);
            else if (strcmp(key, "temp_valid") == 0) {
                hasTempValidKey = YES;
                explicitTempValid = (strtol(val, NULL, 10) != 0);
            }
            else if (strcmp(key, "temp_dc") == 0) {
                parsedTempDc = strtol(val, NULL, 10);
                hasTempDc = YES;
            }
            else if (strcmp(key, "ac") == 0) tmp.acOnline = (strtol(val, NULL, 10) != 0);
            else if (strcmp(key, "chg") == 0) tmp.charging = (strtol(val, NULL, 10) != 0);
            else if (strcmp(key, "full") == 0) tmp.fullyCharged = (strtol(val, NULL, 10) != 0);
            else if (strcmp(key, "usb_mv") == 0) tmp.usbVoltageMv = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "usb_ma") == 0) tmp.usbCurrentMa = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "usb_mw") == 0) tmp.usbPowerMw = strtoll(val, NULL, 10);
            else if (strcmp(key, "usb_type") == 0) tmp.usbType = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "state") == 0) strlcpy(tmp.state, val, sizeof(tmp.state));
            else if (strcmp(key, "bypass_req") == 0) tmp.bypassRequested = (strtol(val, NULL, 10) != 0);
            else if (strcmp(key, "bypass_act") == 0) tmp.bypassActive = (strtol(val, NULL, 10) != 0);
            else if (strcmp(key, "bypass_state") == 0) strlcpy(tmp.bypassState, val, sizeof(tmp.bypassState));
            else if (strcmp(key, "ctrl_state") == 0) strlcpy(tmp.ctrlState, val, sizeof(tmp.ctrlState));
            else if (strcmp(key, "limit") == 0) tmp.chargeLimit = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "chg_lim_ma") == 0) tmp.chgLimMa = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "chg_max_ma") == 0) tmp.chgMaxMa = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "pmic_rc") == 0) tmp.pmicRc = (int)strtol(val, NULL, 10);
        });
        if (hasTempDc && parsedTempDc >= -400 && parsedTempDc <= 900 &&
            (!hasTempValidKey || explicitTempValid)) {
            tmp.tempC = (double)parsedTempDc / 10.0;
            tmp.tempValid = YES;
        } else {
            tmp.tempValid = NO;
        }
        s = tmp;
        s.valid = (s.stage >= 4);
    }

    int limitVal = 0;
    if (readSysctlInt("kern.baldur_charge_limit", &limitVal)) {
        s.chargeLimit = limitVal;
        s.kernelBattSupported = YES;
    }
    int bypassVal = 0;
    if (readSysctlInt("kern.baldur_bypass_charge", &bypassVal)) {
        s.bypassRequested = (bypassVal != 0);
        s.kernelBattSupported = YES;
    }

    if (!s.valid) {
        fallbackReadIOPMPowerSource(&s);
    }

    int profVal = 0;
    if (readSysctlInt("kern.baldur_power_profile", &profVal)) {
        s.powerProfile = profVal;
        s.powerProfileValid = YES;
    }

    if (readSysctlString("kern.baldur_cpu_info", buf, sizeof(buf))) {
        __block BaldurTelemetrySnapshot tmp = s;
        __block long t0 = -1000, t1 = -1000;
        __block BOOL hasReadyKey = NO;
        parseKeyValueLine(buf, ^(const char *key, const char *val) {
            if (strcmp(key, "d0_mhz") == 0) tmp.d0MHz = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "d1_mhz") == 0) tmp.d1MHz = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "d0_util") == 0) tmp.d0Util = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "d1_util") == 0) tmp.d1Util = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "d0_temp_dc") == 0) t0 = strtol(val, NULL, 10);
            else if (strcmp(key, "d1_temp_dc") == 0) t1 = strtol(val, NULL, 10);
            else if (strcmp(key, "profile") == 0) { tmp.powerProfile = (int)strtol(val, NULL, 10); tmp.powerProfileValid = YES; }
            else if (strcmp(key, "hz") == 0) tmp.panelHz = (int)strtol(val, NULL, 10);
            else if (strcmp(key, "ready") == 0) { hasReadyKey = YES; tmp.cpuReady = (strtol(val, NULL, 10) != 0); }
        });
        if (!hasReadyKey) tmp.cpuReady = YES;
        long maxT = (t0 > t1) ? t0 : t1;
        if (maxT > -500 && maxT < 1300) {
            tmp.socTempC = (double)maxT / 10.0;
            tmp.socTempValid = YES;
        }
        tmp.cpuValid = YES;
        s = tmp;
    }

    NSString *kbPath = BaldurKeyboardAppPath();
    s.keyboardInstalled = (kbPath.length > 0);

    // Optional M12b PMIC SDAM one-shot boot switch telemetry (non-fatal if absent or ENXIO when SDAM not ready).
    int nextBootVal = 0;
    if (readSysctlInt("kern.baldur_next_boot", &nextBootVal)) {
        s.sdamSupported = YES;
        s.nextBoot = nextBootVal;
    }
    return s;
}

void BaldurPopulateMainThreadTelemetry(BaldurTelemetrySnapshot *snapshot) {
    if (!snapshot) return;
    NSArray<NSRunningApplication *> *kbApps =
        [NSRunningApplication runningApplicationsWithBundleIdentifier:@"org.baldur.keyboard"];
    snapshot->keyboardRunning = (kbApps.count > 0);
}
