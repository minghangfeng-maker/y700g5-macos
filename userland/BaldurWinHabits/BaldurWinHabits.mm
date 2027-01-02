// SPDX-License-Identifier: BSD-2-Clause-Patent
// BaldurWinHabits v3 — Windows-style ergonomics daemon for Lenovo Legion Tab Y700 Gen 5 (macOS 27.3):
//   1. External physical keyboard Ctrl <-> Cmd mapping via Zero-TCC IORegistry matching
//      (IOServiceAddMatchingNotification on IOHIDEventDriver + hidutil UserKeyMapping,
//       strictly excluding BALDUR Virtual Keyboard 0x0627:0x0001 and built-in devices).
//      -> Ctrl+C / Ctrl+V / Ctrl+X / Ctrl+A / Ctrl+Z / Ctrl+S / Ctrl+F / Ctrl+W / Ctrl+T work natively!
//   2. Bare Left/Right Shift tap on external physical keyboard toggles Chinese <-> English
//      input source via Carbon TISSelectInputSource (disarmed immediately by any key, click, or chord).
//   3. Ensures Caps Lock remains pure UPPERCASE/lowercase toggle (TISRomanSwitchState = 0).
//   4. Windows-style app lifecycle: closing an app's last standard window quits the app
//      (excluding macOS system daemons, Finder, Dock, Control Center, Baldur apps).

#import <AppKit/AppKit.h>
#import <ApplicationServices/ApplicationServices.h>
#import <Carbon/Carbon.h>
#import <CoreGraphics/CoreGraphics.h>
#import <Foundation/Foundation.h>
#import <IOKit/IOKitLib.h>
#import <IOKit/hid/IOHIDKeys.h>

#include <signal.h>
#include <stdio.h>
#include <time.h>

static constexpr uint32_t kBaldurVirtualKbdVID = 0x0627u;
static constexpr uint32_t kBaldurVirtualKbdPID = 0x0001u;
static constexpr uint32_t kBaldurTouchVID      = 0x1af4u;
static constexpr uint32_t kBaldurButtonsVID    = 0x17efu;
static constexpr uint32_t kBaldurButtonsPID    = 0xb002u;

static constexpr CGKeyCode kKeyCodeLeftCmd     = 55;
static constexpr CGKeyCode kKeyCodeRightCmd    = 54;
static constexpr CGKeyCode kKeyCodeLeftShift   = 56;
static constexpr CGKeyCode kKeyCodeLeftCtrl    = 59;
static constexpr CGKeyCode kKeyCodeRightShift  = 60;
static constexpr CGKeyCode kKeyCodeRightCtrl   = 62;
static constexpr double    kShiftTapMaxSec     = 0.40;
static constexpr double    kShiftSwitchMinGap  = 0.12;

// Device-dependent modifier flag bits in IOLLEvent.h / NX_DEVICEL*KEYMASK
static constexpr uint64_t kDevLeftCtrlMask     = 0x00000001ULL;
static constexpr uint64_t kDevLeftCmdMask      = 0x00000008ULL;
static constexpr uint64_t kDevRightCmdMask     = 0x00000010ULL;
static constexpr uint64_t kDevRightCtrlMask    = 0x00002000ULL;

static NSString *const kEmptyKeyMapJSON = @"{\"UserKeyMapping\":[]}";

static CGEventFlags swapCtrlAndCmdFlags(CGEventFlags inFlags) {
    uint64_t f = (uint64_t)inFlags;
    const BOOL hasCtrl = (f & kCGEventFlagMaskControl) != 0;
    const BOOL hasCmd  = (f & kCGEventFlagMaskCommand) != 0;
    const BOOL hasLCtrl = (f & kDevLeftCtrlMask) != 0;
    const BOOL hasRCtrl = (f & kDevRightCtrlMask) != 0;
    const BOOL hasLCmd  = (f & kDevLeftCmdMask) != 0;
    const BOOL hasRCmd  = (f & kDevRightCmdMask) != 0;

    f &= ~(kCGEventFlagMaskControl | kCGEventFlagMaskCommand |
           kDevLeftCtrlMask | kDevRightCtrlMask |
           kDevLeftCmdMask  | kDevRightCmdMask);

    if (hasCtrl)  f |= kCGEventFlagMaskCommand;
    if (hasCmd)   f |= kCGEventFlagMaskControl;
    if (hasLCtrl) f |= kDevLeftCmdMask;
    if (hasRCtrl) f |= kDevRightCmdMask;
    if (hasLCmd)  f |= kDevLeftCtrlMask;
    if (hasRCmd)  f |= kDevRightCtrlMask;
    return (CGEventFlags)f;
}

static CGKeyCode swapCtrlAndCmdKeyCode(CGKeyCode kc) {
    switch (kc) {
        case kKeyCodeLeftCtrl:  return kKeyCodeLeftCmd;
        case kKeyCodeRightCtrl: return kKeyCodeRightCmd;
        case kKeyCodeLeftCmd:   return kKeyCodeLeftCtrl;
        case kKeyCodeRightCmd:  return kKeyCodeRightCtrl;
        default:                return kc;
    }
}

static double monotonicNowSec(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
        return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
    }
    return NSProcessInfo.processInfo.systemUptime;
}

static void winHabitsLog(NSString *fmt, ...) NS_FORMAT_FUNCTION(1, 2);
static void winHabitsLog(NSString *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    NSString *msg = [[NSString alloc] initWithFormat:fmt arguments:ap];
    va_end(ap);
    fprintf(stdout, "%s\n", msg.UTF8String);
    fflush(stdout);
}

static BOOL isSessionLockedOrOffConsole(void) {
    NSDictionary *dict = CFBridgingRelease(CGSessionCopyCurrentDictionary());
    if (![dict isKindOfClass:[NSDictionary class]]) return YES;
    NSNumber *onConsole = dict[(__bridge NSString *)kCGSessionOnConsoleKey];
    if (onConsole && !onConsole.boolValue) return YES;
    NSNumber *locked = dict[@"CGSSessionScreenIsLocked"];
    if (locked && locked.boolValue) return YES;
    NSNumber *loginDone = dict[(__bridge NSString *)kCGSessionLoginDoneKey];
    if (loginDone && !loginDone.boolValue) return YES;
    return NO;
}

static BOOL readRegistryInt(io_registry_entry_t entry, CFStringRef key, int *outVal) {
    if (!entry || !outVal) return NO;
    CFTypeRef ref = IORegistryEntrySearchCFProperty(
        entry, kIOServicePlane, key, kCFAllocatorDefault,
        kIORegistryIterateRecursively | kIORegistryIterateParents);
    if (!ref) return NO;
    BOOL ok = NO;
    if (CFGetTypeID(ref) == CFNumberGetTypeID()) {
        ok = CFNumberGetValue((CFNumberRef)ref, kCFNumberIntType, outVal) ? YES : NO;
    }
    CFRelease(ref);
    return ok;
}

static BOOL readRegistryBool(io_registry_entry_t entry, CFStringRef key, BOOL *outVal) {
    if (!entry || !outVal) return NO;
    CFTypeRef ref = IORegistryEntrySearchCFProperty(
        entry, kIOServicePlane, key, kCFAllocatorDefault,
        kIORegistryIterateRecursively | kIORegistryIterateParents);
    if (!ref) return NO;
    BOOL ok = NO;
    if (CFGetTypeID(ref) == CFBooleanGetTypeID()) {
        *outVal = CFBooleanGetValue((CFBooleanRef)ref) ? YES : NO;
        ok = YES;
    } else if (CFGetTypeID(ref) == CFNumberGetTypeID()) {
        int v = 0;
        if (CFNumberGetValue((CFNumberRef)ref, kCFNumberIntType, &v)) {
            *outVal = (v != 0);
            ok = YES;
        }
    }
    CFRelease(ref);
    return ok;
}

static NSString * _Nullable readRegistryString(io_registry_entry_t entry, CFStringRef key) {
    if (!entry) return nil;
    CFTypeRef ref = IORegistryEntrySearchCFProperty(
        entry, kIOServicePlane, key, kCFAllocatorDefault,
        kIORegistryIterateRecursively | kIORegistryIterateParents);
    if (!ref) return nil;
    NSString *result = nil;
    if (CFGetTypeID(ref) == CFStringGetTypeID()) {
        result = [(__bridge NSString *)ref copy];
    }
    CFRelease(ref);
    return result;
}

static BOOL entryHasKeyboardUsage(io_registry_entry_t entry) {
    int page = 0, usage = 0;
    if (readRegistryInt(entry, CFSTR(kIOHIDPrimaryUsagePageKey), &page) &&
        readRegistryInt(entry, CFSTR(kIOHIDPrimaryUsageKey), &usage)) {
        if (page == 0x01 && usage == 0x06) return YES;
    }
    CFTypeRef pairsRef = IORegistryEntrySearchCFProperty(
        entry, kIOServicePlane, CFSTR(kIOHIDDeviceUsagePairsKey), kCFAllocatorDefault,
        kIORegistryIterateRecursively | kIORegistryIterateParents);
    if (pairsRef) {
        BOOL found = NO;
        if (CFGetTypeID(pairsRef) == CFArrayGetTypeID()) {
            NSArray *pairs = (__bridge NSArray *)pairsRef;
            for (id item in pairs) {
                if (![item isKindOfClass:[NSDictionary class]]) continue;
                NSDictionary *d = (NSDictionary *)item;
                NSNumber *p = d[@(kIOHIDDeviceUsagePageKey)];
                NSNumber *u = d[@(kIOHIDDeviceUsageKey)];
                if (p.intValue == 0x01 && u.intValue == 0x06) {
                    found = YES;
                    break;
                }
            }
        }
        CFRelease(pairsRef);
        if (found) return YES;
    }
    return NO;
}

static BOOL isExternalPhysicalKeyboardEntry(io_registry_entry_t entry,
                                            uint32_t *outVid,
                                            uint32_t *outPid,
                                            NSString * _Nullable * _Nullable outProduct) {
    if (!entry || !entryHasKeyboardUsage(entry)) return NO;

    int vid = 0, pid = 0;
    (void)readRegistryInt(entry, CFSTR(kIOHIDVendorIDKey), &vid);
    (void)readRegistryInt(entry, CFSTR(kIOHIDProductIDKey), &pid);
    uint32_t uvid = (uint32_t)vid;
    uint32_t upid = (uint32_t)pid;

    if (uvid == kBaldurVirtualKbdVID && upid == kBaldurVirtualKbdPID) return NO;
    if (uvid == kBaldurTouchVID) return NO;
    if (uvid == kBaldurButtonsVID && upid == kBaldurButtonsPID) return NO;

    NSString *prod = readRegistryString(entry, CFSTR(kIOHIDProductKey));
    if (prod && [prod caseInsensitiveCompare:@"BALDUR Virtual Keyboard"] == NSOrderedSame) {
        return NO;
    }

    BOOL builtIn = NO;
    if (readRegistryBool(entry, CFSTR(kIOHIDBuiltInKey), &builtIn) && builtIn) {
        return NO;
    }

    NSString *transport = readRegistryString(entry, CFSTR(kIOHIDTransportKey));
    if (transport) {
        if ([transport caseInsensitiveCompare:@"Virtual"] == NSOrderedSame ||
            [transport caseInsensitiveCompare:@"SPI"] == NSOrderedSame ||
            [transport caseInsensitiveCompare:@"SPMI"] == NSOrderedSame) {
            return NO;
        }
    }

    if (outVid) *outVid = uvid;
    if (outPid) *outPid = upid;
    if (outProduct) *outProduct = prod;
    return YES;
}

static NSString * _Nullable tisStringProperty(TISInputSourceRef src, CFStringRef key) {
    if (!src) return nil;
    CFTypeRef ref = TISGetInputSourceProperty(src, key);
    if (!ref || CFGetTypeID(ref) != CFStringGetTypeID()) return nil;
    return (__bridge NSString *)ref;
}

static BOOL tisSourceIsChinese(TISInputSourceRef src) {
    if (!src) return NO;
    NSString *sid = tisStringProperty(src, kTISPropertyInputSourceID);
    NSString *low = sid.lowercaseString ?: @"";
    if ([low containsString:@"scim"] || [low containsString:@"tcim"] ||
        [low containsString:@"pinyin"] || [low containsString:@"wubi"] ||
        [low containsString:@"shuangpin"] || [low containsString:@"chinese"] ||
        [low containsString:@"rime"] || [low containsString:@"squirrel"] ||
        [low containsString:@"sogou"] || [low containsString:@"wetype"] ||
        [low containsString:@"wechat"]) {
        return YES;
    }
    CFTypeRef langsRef = TISGetInputSourceProperty(src, kTISPropertyInputSourceLanguages);
    if (langsRef && CFGetTypeID(langsRef) == CFArrayGetTypeID()) {
        for (id lang in (__bridge NSArray *)langsRef) {
            if ([lang isKindOfClass:[NSString class]] &&
                [((NSString *)lang) hasPrefix:@"zh"]) {
                return YES;
            }
        }
    }
    return NO;
}

static void ensureCapsLockPureCaseToggle(void) {
    CFPropertyListRef cur = CFPreferencesCopyAppValue(CFSTR("TISRomanSwitchState"), kCFPreferencesAnyApplication);
    BOOL isHijacked = NO;
    if (cur) {
        if (CFGetTypeID(cur) == CFBooleanGetTypeID()) {
            isHijacked = CFBooleanGetValue((CFBooleanRef)cur) ? YES : NO;
        } else if (CFGetTypeID(cur) == CFNumberGetTypeID()) {
            int v = 0;
            if (CFNumberGetValue((CFNumberRef)cur, kCFNumberIntType, &v)) {
                isHijacked = (v != 0);
            }
        }
        CFRelease(cur);
    }
    if (isHijacked) {
        CFPreferencesSetAppValue(CFSTR("TISRomanSwitchState"), kCFBooleanFalse, kCFPreferencesAnyApplication);
        CFPreferencesAppSynchronize(kCFPreferencesAnyApplication);
        winHabitsLog(@"[baldur-winhabits] disabled TISRomanSwitchState so Caps Lock controls uppercase/lowercase");
    }
}

static NSSet<NSString *> *excludedQuitBundleIDs(void) {
    static NSSet<NSString *> *set = nil;
    static dispatch_once_t onceToken;
    dispatch_once(&onceToken, ^{
        set = [NSSet setWithArray:@[
            @"com.apple.finder",
            @"com.apple.dock",
            @"com.apple.loginwindow",
            @"com.apple.SystemUIServer",
            @"com.apple.controlcenter",
            @"com.apple.notificationcenterui",
            @"com.apple.Spotlight",
            @"com.apple.WindowServer",
            @"com.apple.SecurityAgent",
            @"com.apple.ScreenSaver.Engine",
            @"com.apple.UserNotificationCenter",
            @"com.apple.universalcontrol",
            @"com.apple.accessibility.universalAccessAuthWarn",
            @"org.baldur.keyboard",
            @"org.baldur.control",
            @"org.baldur.winhabits",
        ]];
    });
    return set;
}

@interface BaldurWinHabitsDaemon : NSObject
- (void)start;
- (void)stop;
@end

@implementation BaldurWinHabitsDaemon {
    // Windows close-last-window-quits-app state (v2)
    NSMutableDictionary<NSNumber *, id> *_observers;
    NSMutableDictionary<NSNumber *, id> *_appElems;
    NSMutableSet<NSNumber *> *_hadWindowPIDs;
    NSMutableDictionary<NSNumber *, dispatch_block_t> *_pendingChecks;
    id _mouseDownMonitor;
    id _mouseUpMonitor;
    pid_t _closeBtnDownPID;
    double _closeBtnDownTime;

    // Zero-TCC external physical keyboard discovery & hidutil Ctrl<->Cmd mapper (v3)
    IONotificationPortRef _ioNotifyPort;
    io_iterator_t _kbdMatchedIter;
    io_iterator_t _kbdTerminatedIter;
    NSMutableDictionary<NSNumber *, NSDictionary *> *_extKbdsByRegID;
    dispatch_queue_t _hidUtilQueue;

    // Bare Shift tap -> Chinese/English input source switcher & Ctrl<->Cmd remapper (v3)
    CFMachPortRef _eventTap;
    CFRunLoopSourceRef _eventTapSource;
    CGEventSourceRef _cleanEventSource;
    uint32_t _remapLogCount;
    BOOL _shiftArmed;
    CGKeyCode _shiftKeyCode;
    double _shiftDownMono;
    double _lastInputSwitchMono;

    NSTimer *_trustWatchTimer;
    dispatch_source_t _sigTerm;
    dispatch_source_t _sigInt;
}

static void onIOKbdMatched(void *refcon, io_iterator_t iter) {
    BaldurWinHabitsDaemon *self = (__bridge BaldurWinHabitsDaemon *)refcon;
    if (self) [self drainMatchedKeyboards:iter];
}

static void onIOKbdTerminated(void *refcon, io_iterator_t iter) {
    BaldurWinHabitsDaemon *self = (__bridge BaldurWinHabitsDaemon *)refcon;
    if (self) [self drainTerminatedKeyboards:iter];
}

static CGEventRef onEventTapCallback(CGEventTapProxy proxy,
                                     CGEventType type,
                                     CGEventRef event,
                                     void *refcon) {
    BaldurWinHabitsDaemon *self = (__bridge BaldurWinHabitsDaemon *)refcon;
    if (self) {
        return [self handleEventTapProxy:proxy type:type event:event];
    }
    return event;
}

static void onAXWindowNotification(AXObserverRef observer,
                                   AXUIElementRef element,
                                   CFStringRef notification,
                                   void *refcon) {
    (void)observer;
    BaldurWinHabitsDaemon *self = (__bridge BaldurWinHabitsDaemon *)refcon;
    if (!self) return;
    pid_t pid = 0;
    if (AXUIElementGetPid(element, &pid) != kAXErrorSuccess || pid <= 0) return;
    if (CFStringCompare(notification, kAXWindowCreatedNotification, 0) == kCFCompareEqualTo ||
        CFStringCompare(notification, kAXMainWindowChangedNotification, 0) == kCFCompareEqualTo ||
        CFStringCompare(notification, kAXFocusedWindowChangedNotification, 0) == kCFCompareEqualTo) {
        [self noteWindowSeenForPID:pid];
        [self watchAllWindowsForPID:pid];
    } else if (CFStringCompare(notification, kAXUIElementDestroyedNotification, 0) == kCFCompareEqualTo) {
        [self scheduleQuitCheckForPID:pid requireSeenWindow:YES delaySec:0.22];
    }
}

- (instancetype)init {
    self = [super init];
    if (self) {
        _observers = [NSMutableDictionary dictionary];
        _appElems = [NSMutableDictionary dictionary];
        _hadWindowPIDs = [NSMutableSet set];
        _pendingChecks = [NSMutableDictionary dictionary];
        _extKbdsByRegID = [NSMutableDictionary dictionary];
        _hidUtilQueue = dispatch_queue_create("org.baldur.winhabits.hidutil", DISPATCH_QUEUE_SERIAL);
    }
    return self;
}

- (void)start {
    ensureCapsLockPureCaseToggle();
    [self installSignalHandlers];
    [self setupExternalKeyboardMapper];

    NSNotificationCenter *wsnc = [NSWorkspace sharedWorkspace].notificationCenter;
    [wsnc addObserver:self selector:@selector(onAppLaunched:) name:NSWorkspaceDidLaunchApplicationNotification object:nil];
    [wsnc addObserver:self selector:@selector(onAppActivated:) name:NSWorkspaceDidActivateApplicationNotification object:nil];
    [wsnc addObserver:self selector:@selector(onAppTerminated:) name:NSWorkspaceDidTerminateApplicationNotification object:nil];
    [wsnc addObserver:self selector:@selector(onSystemDidWake:) name:NSWorkspaceDidWakeNotification object:nil];

    BOOL trusted = AXIsProcessTrusted();
    if (trusted) {
        [self attachAllRunningApps];
        [self setupCloseButtonMonitors];
        [self setupShiftSwitchEventTap];
    } else {
        NSDictionary *opts = @{ (__bridge NSString *)kAXTrustedCheckOptionPrompt: @YES };
        (void)AXIsProcessTrustedWithOptions((__bridge CFDictionaryRef)opts);
    }

    __weak __typeof__(self) weakSelf = self;
    _trustWatchTimer = [NSTimer scheduledTimerWithTimeInterval:3.0 repeats:YES block:^(NSTimer * _Nonnull t) {
        (void)t;
        BaldurWinHabitsDaemon *s = weakSelf;
        if (!s) return;
        if (AXIsProcessTrusted()) {
            if (s->_observers.count == 0) {
                [s attachAllRunningApps];
                [s setupCloseButtonMonitors];
                winHabitsLog(@"[baldur-winhabits] Accessibility granted -> tracked=%lu",
                             (unsigned long)s->_observers.count);
            }
            if (!s->_eventTap) {
                [s setupShiftSwitchEventTap];
            }
        }
    }];

    winHabitsLog(@"[baldur-winhabits] v3 started pid=%d trusted=%d tracked=%lu extKbds=%lu tap=%d",
                 getpid(), trusted ? 1 : 0, (unsigned long)_observers.count,
                 (unsigned long)_extKbdsByRegID.count, _eventTap ? 1 : 0);
}

- (void)stop {
    [_trustWatchTimer invalidate];
    _trustWatchTimer = nil;

    [[NSWorkspace sharedWorkspace].notificationCenter removeObserver:self];

    if (_mouseDownMonitor) { [NSEvent removeMonitor:_mouseDownMonitor]; _mouseDownMonitor = nil; }
    if (_mouseUpMonitor) { [NSEvent removeMonitor:_mouseUpMonitor]; _mouseUpMonitor = nil; }

    [self teardownShiftSwitchEventTap];
    [self teardownExternalKeyboardMapper];

    for (NSNumber *pidNum in [_observers.allKeys copy]) {
        [self detachObserverForPID:(pid_t)pidNum.intValue];
    }
    for (dispatch_block_t blk in _pendingChecks.allValues) {
        dispatch_block_cancel(blk);
    }
    [_pendingChecks removeAllObjects];
}

- (void)installSignalHandlers {
    signal(SIGTERM, SIG_IGN);
    _sigTerm = dispatch_source_create(DISPATCH_SOURCE_TYPE_SIGNAL, SIGTERM, 0, dispatch_get_main_queue());
    dispatch_source_set_event_handler(_sigTerm, ^{
        [NSApp terminate:nil];
    });
    dispatch_resume(_sigTerm);

    signal(SIGINT, SIG_IGN);
    _sigInt = dispatch_source_create(DISPATCH_SOURCE_TYPE_SIGNAL, SIGINT, 0, dispatch_get_main_queue());
    dispatch_source_set_event_handler(_sigInt, ^{
        [NSApp terminate:nil];
    });
    dispatch_resume(_sigInt);
}

#pragma mark - Zero-TCC External Physical Keyboard Ctrl<->Cmd Mapper

- (void)setupExternalKeyboardMapper {
    _ioNotifyPort = IONotificationPortCreate(kIOMainPortDefault);
    if (!_ioNotifyPort) {
        winHabitsLog(@"[baldur-winhabits] failed to create IONotificationPort");
        return;
    }
    CFRunLoopAddSource(CFRunLoopGetMain(),
                       IONotificationPortGetRunLoopSource(_ioNotifyPort),
                       kCFRunLoopCommonModes);

    CFMutableDictionaryRef matchAdd = IOServiceMatching("IOHIDEventService");
    if (matchAdd) {
        kern_return_t kr = IOServiceAddMatchingNotification(
            _ioNotifyPort, kIOMatchedNotification, matchAdd,
            onIOKbdMatched, (__bridge void *)self, &_kbdMatchedIter);
        if (kr == KERN_SUCCESS) {
            [self drainMatchedKeyboards:_kbdMatchedIter];
        } else {
            winHabitsLog(@"[baldur-winhabits] IOServiceAddMatchingNotification(match) kr=0x%x", kr);
        }
    }

    CFMutableDictionaryRef matchRem = IOServiceMatching("IOHIDEventService");
    if (matchRem) {
        kern_return_t kr = IOServiceAddMatchingNotification(
            _ioNotifyPort, kIOTerminatedNotification, matchRem,
            onIOKbdTerminated, (__bridge void *)self, &_kbdTerminatedIter);
        if (kr == KERN_SUCCESS) {
            [self drainTerminatedKeyboards:_kbdTerminatedIter];
        }
    }
}

- (void)teardownExternalKeyboardMapper {
    if (_kbdMatchedIter) { IOObjectRelease(_kbdMatchedIter); _kbdMatchedIter = 0; }
    if (_kbdTerminatedIter) { IOObjectRelease(_kbdTerminatedIter); _kbdTerminatedIter = 0; }
    if (_ioNotifyPort) {
        CFRunLoopRemoveSource(CFRunLoopGetMain(),
                              IONotificationPortGetRunLoopSource(_ioNotifyPort),
                              kCFRunLoopCommonModes);
        IONotificationPortDestroy(_ioNotifyPort);
        _ioNotifyPort = NULL;
    }
    [_extKbdsByRegID removeAllObjects];
}

- (void)drainMatchedKeyboards:(io_iterator_t)iter {
    io_service_t svc = 0;
    while ((svc = IOIteratorNext(iter)) != 0) {
        uint32_t vid = 0, pid = 0;
        NSString *prod = nil;
        if (isExternalPhysicalKeyboardEntry(svc, &vid, &pid, &prod)) {
            uint64_t regID = 0;
            IORegistryEntryGetRegistryEntryID(svc, &regID);
            NSNumber *key = @(regID);
            NSDictionary *info = @{
                @"vid": @(vid),
                @"pid": @(pid),
                @"product": prod ?: @"",
                @"regID": @(regID),
            };
            _extKbdsByRegID[key] = info;
            ensureCapsLockPureCaseToggle();
            winHabitsLog(@"[baldur-winhabits] ext kbd matched: 0x%04x:0x%04x regID=0x%llx prod=\"%@\" (total=%lu)",
                         vid, pid, regID, prod ?: @"", (unsigned long)_extKbdsByRegID.count);
            [self scheduleHidUtilRemapForVid:vid pid:pid product:prod regID:regID];
        }
        IOObjectRelease(svc);
    }
}

- (void)drainTerminatedKeyboards:(io_iterator_t)iter {
    io_service_t svc = 0;
    while ((svc = IOIteratorNext(iter)) != 0) {
        uint64_t regID = 0;
        if (IORegistryEntryGetRegistryEntryID(svc, &regID) == KERN_SUCCESS) {
            NSNumber *key = @(regID);
            NSDictionary *info = _extKbdsByRegID[key];
            if (info) {
                [_extKbdsByRegID removeObjectForKey:key];
                winHabitsLog(@"[baldur-winhabits] ext kbd removed: 0x%04x:0x%04x regID=0x%llx (total=%lu)",
                             [info[@"vid"] unsignedIntValue], [info[@"pid"] unsignedIntValue],
                             regID, (unsigned long)_extKbdsByRegID.count);
            }
        }
        IOObjectRelease(svc);
    }
}

- (void)onSystemDidWake:(NSNotification *)note {
    (void)note;
    ensureCapsLockPureCaseToggle();
    for (NSDictionary *info in _extKbdsByRegID.allValues) {
        uint32_t vid = [info[@"vid"] unsignedIntValue];
        uint32_t pid = [info[@"pid"] unsignedIntValue];
        uint64_t regID = [info[@"regID"] unsignedLongLongValue];
        NSString *prod = info[@"product"];
        [self scheduleHidUtilRemapForVid:vid pid:pid product:prod regID:regID];
    }
}

- (void)scheduleHidUtilRemapForVid:(uint32_t)vid
                               pid:(uint32_t)pid
                           product:(NSString * _Nullable)product
                             regID:(uint64_t)regID {
    NSString *matchJSON = nil;
    if (vid != 0u || pid != 0u) {
        matchJSON = [NSString stringWithFormat:@"{\"VendorID\":%u,\"ProductID\":%u}", vid, pid];
    } else if (product.length > 0) {
        NSData *d = [NSJSONSerialization dataWithJSONObject:@{@"Product": product} options:0 error:NULL];
        if (d) matchJSON = [[NSString alloc] initWithData:d encoding:NSUTF8StringEncoding];
    }
    if (matchJSON.length == 0) return;

    // Clear any stale hidutil UserKeyMapping on external keyboards so CGEventTap is
    // the single source of truth for Ctrl <-> Cmd (macOS 14.2+ ignores non-root UserKeyMapping,
    // and having both would risk double-swapping).
    dispatch_async(_hidUtilQueue, ^{
        @autoreleasepool {
            NSTask *task = [[NSTask alloc] init];
            task.executableURL = [NSURL fileURLWithPath:@"/usr/bin/hidutil"];
            task.arguments = @[
                @"property",
                @"--matching", matchJSON,
                @"--set", kEmptyKeyMapJSON,
            ];
            task.standardOutput = [NSFileHandle fileHandleWithNullDevice];
            task.standardError = [NSFileHandle fileHandleWithNullDevice];
            NSError *err = nil;
            int rc = -1;
            if ([task launchAndReturnError:&err]) {
                [task waitUntilExit];
                rc = task.terminationStatus;
            }
            winHabitsLog(@"[baldur-winhabits] cleared hidutil UserKeyMapping on ext kbd 0x%04x:0x%04x (regID=0x%llx) rc=%d (Ctrl<->Cmd handled by CGEventTap)",
                         vid, pid, regID, rc);
        }
    });
}

#pragma mark - Bare Shift Tap -> Chinese / English Input Source Toggle

- (void)setupShiftSwitchEventTap {
    if (_eventTap) return;
    if (!_cleanEventSource) {
        _cleanEventSource = CGEventSourceCreate(kCGEventSourceStatePrivate);
    }
    CGEventMask mask = CGEventMaskBit(kCGEventFlagsChanged) |
                       CGEventMaskBit(kCGEventKeyDown) |
                       CGEventMaskBit(kCGEventKeyUp) |
                       CGEventMaskBit(kCGEventLeftMouseDown) |
                       CGEventMaskBit(kCGEventRightMouseDown);
    // Prefer kCGHIDEventTap so Ctrl <-> Cmd rewrite runs before WindowServer key translation
    // and system shortcuts; fall back to kCGSessionEventTap if HID tap is unavailable.
    const char *locName = "HID";
    CFMachPortRef tap = CGEventTapCreate(
        kCGHIDEventTap,
        kCGHeadInsertEventTap,
        kCGEventTapOptionDefault,
        mask,
        onEventTapCallback,
        (__bridge void *)self);
    if (!tap) {
        locName = "Session";
        tap = CGEventTapCreate(
            kCGSessionEventTap,
            kCGHeadInsertEventTap,
            kCGEventTapOptionDefault,
            mask,
            onEventTapCallback,
            (__bridge void *)self);
    }
    if (!tap) {
        winHabitsLog(@"[baldur-winhabits] CGEventTapCreate failed (trusted=%d)", AXIsProcessTrusted() ? 1 : 0);
        return;
    }
    CFRunLoopSourceRef src = CFMachPortCreateRunLoopSource(kCFAllocatorDefault, tap, 0);
    CFRunLoopAddSource(CFRunLoopGetMain(), src, kCFRunLoopCommonModes);
    CGEventTapEnable(tap, true);
    _eventTap = tap;
    _eventTapSource = src;
    winHabitsLog(@"[baldur-winhabits] CGEventTap active (loc=%s Ctrl<->Cmd + Shift EN/CN)", locName);
}

- (void)teardownShiftSwitchEventTap {
    if (_eventTapSource) {
        CFRunLoopRemoveSource(CFRunLoopGetMain(), _eventTapSource, kCFRunLoopCommonModes);
        CFRelease(_eventTapSource);
        _eventTapSource = NULL;
    }
    if (_eventTap) {
        CGEventTapEnable(_eventTap, false);
        CFRelease(_eventTap);
        _eventTap = NULL;
    }
    if (_cleanEventSource) {
        CFRelease(_cleanEventSource);
        _cleanEventSource = NULL;
    }
    _shiftArmed = NO;
}

- (CGEventRef)handleEventTapProxy:(CGEventTapProxy)proxy
                             type:(CGEventType)type
                            event:(CGEventRef)event {
    if (type == kCGEventTapDisabledByTimeout || type == kCGEventTapDisabledByUserInput) {
        if (_eventTap) {
            CGEventTapEnable(_eventTap, true);
        }
        _shiftArmed = NO;
        return event;
    }

    if (type == kCGEventLeftMouseDown ||
        type == kCGEventRightMouseDown) {
        _shiftArmed = NO;
        return event;
    }

    if (!event) return event;

    // Only apply external-keyboard remaps (Ctrl <-> Cmd, bare Shift EN/CN) while an
    // external physical keyboard is attached.
    if (_extKbdsByRegID.count == 0) {
        _shiftArmed = NO;
        return event;
    }

    if (type == kCGEventKeyDown || type == kCGEventKeyUp) {
        if (type == kCGEventKeyDown) {
            _shiftArmed = NO;
        }
        CGEventFlags flags = CGEventGetFlags(event);
        CGEventFlags swapped = swapCtrlAndCmdFlags(flags);
        if (swapped != flags) {
            // Re-synthesize from a clean private CGEventSource so macOS populates normal
            // letters ('c', 'v', 'a', 'z') instead of Control-baked ASCII control bytes (0x03/0x16).
            CGKeyCode kc = (CGKeyCode)CGEventGetIntegerValueField(event, kCGKeyboardEventKeycode);
            int64_t autorep = CGEventGetIntegerValueField(event, kCGKeyboardEventAutorepeat);
            CGEventRef fresh = CGEventCreateKeyboardEvent(_cleanEventSource, kc, (type == kCGEventKeyDown));
            if (fresh) {
                CGEventSetFlags(fresh, swapped);
                CGEventSetIntegerValueField(fresh, kCGKeyboardEventAutorepeat, autorep);
                if (type == kCGEventKeyDown && _remapLogCount < 5u) {
                    _remapLogCount++;
                    winHabitsLog(@"[baldur-winhabits] remapped combo flags 0x%llx -> 0x%llx",
                                 (unsigned long long)flags, (unsigned long long)swapped);
                }
                CGEventTapPostEvent(proxy, fresh);
                CFRelease(fresh);
                return NULL;
            }
            CGEventSetFlags(event, swapped);
        }
        return event;
    }

    if (type != kCGEventFlagsChanged) return event;

    CGKeyCode keyCode = (CGKeyCode)CGEventGetIntegerValueField(event, kCGKeyboardEventKeycode);
    CGEventFlags flags = CGEventGetFlags(event);

    // Swap physical Ctrl <-> Cmd keycodes & flags on external keyboard so Ctrl+C/V/X/A/Z/S/F work natively.
    CGKeyCode mappedKeyCode = swapCtrlAndCmdKeyCode(keyCode);
    CGEventFlags mappedFlags = swapCtrlAndCmdFlags(flags);
    if (mappedKeyCode != keyCode) {
        CGEventSetIntegerValueField(event, kCGKeyboardEventKeycode, (int64_t)mappedKeyCode);
    }
    if (mappedFlags != flags) {
        CGEventSetFlags(event, mappedFlags);
    }

    BOOL isShiftKey = (mappedKeyCode == kKeyCodeLeftShift || mappedKeyCode == kKeyCodeRightShift);
    BOOL shiftHeld = (mappedFlags & kCGEventFlagMaskShift) != 0;
    BOOL otherMods = (mappedFlags & (kCGEventFlagMaskCommand |
                                     kCGEventFlagMaskControl |
                                     kCGEventFlagMaskAlternate)) != 0;

    if (!isShiftKey || otherMods) {
        _shiftArmed = NO;
        return event;
    }

    double now = monotonicNowSec();
    if (shiftHeld) {
        if (!_shiftArmed) {
            _shiftArmed = YES;
            _shiftKeyCode = mappedKeyCode;
            _shiftDownMono = now;
        } else {
            // Pressing both Shifts together cancels bare-tap switch.
            _shiftArmed = NO;
        }
    } else {
        BOOL shouldToggle = (_shiftArmed &&
                             mappedKeyCode == _shiftKeyCode &&
                             (now - _shiftDownMono) <= kShiftTapMaxSec &&
                             (now - _lastInputSwitchMono) >= kShiftSwitchMinGap);
        _shiftArmed = NO;
        if (shouldToggle && !IsSecureEventInputEnabled() && !isSessionLockedOrOffConsole()) {
            _lastInputSwitchMono = now;
            [self toggleChineseEnglishInputSource];
        }
    }
    return event;
}

- (void)toggleChineseEnglishInputSource {
    TISInputSourceRef cur = TISCopyCurrentKeyboardInputSource();
    if (!cur) return;
    NSString *curID = [tisStringProperty(cur, kTISPropertyInputSourceID) copy] ?: @"";
    BOOL curIsZh = tisSourceIsChinese(cur);
    CFRelease(cur);

    NSDictionary *filter = @{
        (__bridge NSString *)kTISPropertyInputSourceCategory: (__bridge NSString *)kTISCategoryKeyboardInputSource,
        (__bridge NSString *)kTISPropertyInputSourceIsEnabled: @YES,
        (__bridge NSString *)kTISPropertyInputSourceIsSelectCapable: @YES,
    };
    CFArrayRef list = TISCreateInputSourceList((__bridge CFDictionaryRef)filter, false);
    if (!list) return;

    TISInputSourceRef bestZh = NULL;
    TISInputSourceRef bestEn = NULL;
    TISInputSourceRef fallbackOther = NULL;

    CFIndex count = CFArrayGetCount(list);
    for (CFIndex i = 0; i < count; i++) {
        TISInputSourceRef src = (TISInputSourceRef)CFArrayGetValueAtIndex(list, i);
        NSString *sid = tisStringProperty(src, kTISPropertyInputSourceID);
        if (!sid || [sid containsString:@"PressAndHold"] || [sid containsString:@"CharacterPalette"]) {
            continue;
        }
        BOOL isZh = tisSourceIsChinese(src);
        if (isZh) {
            if (!bestZh || [sid containsString:@"ITABC"]) {
                bestZh = src;
            }
        } else {
            if (!bestEn || [sid isEqualToString:@"com.apple.keylayout.ABC"] ||
                [sid isEqualToString:@"com.apple.keylayout.US"]) {
                bestEn = src;
            }
        }
        if (!fallbackOther && ![sid isEqualToString:curID]) {
            fallbackOther = src;
        }
    }

    TISInputSourceRef target = curIsZh ? (bestEn ?: fallbackOther) : (bestZh ?: fallbackOther);
    if (target) {
        NSString *targetID = [tisStringProperty(target, kTISPropertyInputSourceID) copy] ?: @"?";
        OSStatus st = TISSelectInputSource(target);
        winHabitsLog(@"[baldur-winhabits] Shift tap EN/CN switch: %@ -> %@ (status=%d)",
                     curID, targetID, (int)st);
    }
    CFRelease(list);
}

#pragma mark - Windows Close-Last-Window Quits App (v2 behavior preserved)

- (BOOL)shouldTrackApp:(NSRunningApplication *)app {
    if (!app || app.activationPolicy != NSApplicationActivationPolicyRegular) return NO;
    NSString *bid = app.bundleIdentifier;
    if (bid.length > 0 && [excludedQuitBundleIDs() containsObject:bid]) return NO;
    if (app.processIdentifier <= 0 || app.processIdentifier == getpid()) return NO;
    return YES;
}

- (void)attachAllRunningApps {
    for (NSRunningApplication *app in [NSWorkspace sharedWorkspace].runningApplications) {
        if ([self shouldTrackApp:app]) {
            [self attachObserverForApp:app];
        }
    }
}

- (void)onAppLaunched:(NSNotification *)note {
    NSRunningApplication *app = note.userInfo[NSWorkspaceApplicationKey];
    if ([self shouldTrackApp:app] && AXIsProcessTrusted()) {
        [self attachObserverForApp:app];
    }
}

- (void)onAppActivated:(NSNotification *)note {
    NSRunningApplication *app = note.userInfo[NSWorkspaceApplicationKey];
    if ([self shouldTrackApp:app] && AXIsProcessTrusted()) {
        [self attachObserverForApp:app];
        [self watchAllWindowsForPID:app.processIdentifier];
    }
}

- (void)onAppTerminated:(NSNotification *)note {
    NSRunningApplication *app = note.userInfo[NSWorkspaceApplicationKey];
    if (!app) return;
    pid_t pid = app.processIdentifier;
    [self detachObserverForPID:pid];
    [_hadWindowPIDs removeObject:@(pid)];
    dispatch_block_t blk = _pendingChecks[@(pid)];
    if (blk) {
        dispatch_block_cancel(blk);
        [_pendingChecks removeObjectForKey:@(pid)];
    }
}

- (void)noteWindowSeenForPID:(pid_t)pid {
    if (pid > 0) [_hadWindowPIDs addObject:@(pid)];
}

- (void)attachObserverForApp:(NSRunningApplication *)app {
    pid_t pid = app.processIdentifier;
    NSNumber *key = @(pid);
    if (_observers[key]) return;

    AXObserverRef obs = NULL;
    if (AXObserverCreate(pid, onAXWindowNotification, &obs) != kAXErrorSuccess || !obs) return;

    AXUIElementRef appElem = AXUIElementCreateApplication(pid);
    AXUIElementSetMessagingTimeout(appElem, 0.25f);
    AXObserverAddNotification(obs, appElem, kAXWindowCreatedNotification, (__bridge void *)self);
    AXObserverAddNotification(obs, appElem, kAXMainWindowChangedNotification, (__bridge void *)self);
    AXObserverAddNotification(obs, appElem, kAXFocusedWindowChangedNotification, (__bridge void *)self);
    CFRunLoopAddSource(CFRunLoopGetMain(), AXObserverGetRunLoopSource(obs), kCFRunLoopCommonModes);

    _observers[key] = CFBridgingRelease(obs);
    _appElems[key] = CFBridgingRelease(appElem);
    [self watchAllWindowsForPID:pid];
}

- (void)detachObserverForPID:(pid_t)pid {
    NSNumber *key = @(pid);
    id obsObj = _observers[key];
    if (obsObj) {
        AXObserverRef obs = (__bridge AXObserverRef)obsObj;
        CFRunLoopRemoveSource(CFRunLoopGetMain(), AXObserverGetRunLoopSource(obs), kCFRunLoopCommonModes);
        [_observers removeObjectForKey:key];
    }
    [_appElems removeObjectForKey:key];
}

- (void)watchAllWindowsForPID:(pid_t)pid {
    id obsObj = _observers[@(pid)];
    id appObj = _appElems[@(pid)];
    if (!obsObj || !appObj) return;
    AXObserverRef obs = (__bridge AXObserverRef)obsObj;
    AXUIElementRef appElem = (__bridge AXUIElementRef)appObj;

    CFTypeRef winsRef = NULL;
    if (AXUIElementCopyAttributeValue(appElem, kAXWindowsAttribute, &winsRef) != kAXErrorSuccess || !winsRef) {
        return;
    }
    if (CFGetTypeID(winsRef) == CFArrayGetTypeID()) {
        NSArray *wins = (__bridge NSArray *)winsRef;
        for (id w in wins) {
            AXUIElementRef win = (__bridge AXUIElementRef)w;
            AXObserverAddNotification(obs, win, kAXUIElementDestroyedNotification, (__bridge void *)self);
        }
        if (wins.count > 0) {
            [self noteWindowSeenForPID:pid];
        }
    }
    CFRelease(winsRef);
}

- (int)countRealWindowsForPID:(pid_t)pid {
    id appObj = _appElems[@(pid)];
    if (!appObj) return -1;
    AXUIElementRef appElem = (__bridge AXUIElementRef)appObj;
    CFTypeRef winsRef = NULL;
    if (AXUIElementCopyAttributeValue(appElem, kAXWindowsAttribute, &winsRef) != kAXErrorSuccess || !winsRef) {
        return -1;
    }
    int realCount = 0;
    if (CFGetTypeID(winsRef) == CFArrayGetTypeID()) {
        NSArray *wins = (__bridge NSArray *)winsRef;
        for (id w in wins) {
            AXUIElementRef win = (__bridge AXUIElementRef)w;
            CFTypeRef roleRef = NULL;
            NSString *role = nil;
            if (AXUIElementCopyAttributeValue(win, kAXRoleAttribute, &roleRef) == kAXErrorSuccess && roleRef) {
                if (CFGetTypeID(roleRef) == CFStringGetTypeID()) role = (__bridge NSString *)roleRef;
            }
            BOOL isWindow = [role isEqualToString:(__bridge NSString *)kAXWindowRole];
            if (roleRef) CFRelease(roleRef);
            if (!isWindow) continue;

            CFTypeRef minRef = NULL;
            BOOL minimized = NO;
            if (AXUIElementCopyAttributeValue(win, kAXMinimizedAttribute, &minRef) == kAXErrorSuccess && minRef) {
                if (CFGetTypeID(minRef) == CFBooleanGetTypeID()) {
                    minimized = CFBooleanGetValue((CFBooleanRef)minRef);
                }
                CFRelease(minRef);
            }
            if (minimized) {
                realCount++;
                continue;
            }

            CFTypeRef subRef = NULL;
            NSString *subrole = nil;
            if (AXUIElementCopyAttributeValue(win, kAXSubroleAttribute, &subRef) == kAXErrorSuccess && subRef) {
                if (CFGetTypeID(subRef) == CFStringGetTypeID()) subrole = (__bridge NSString *)subRef;
            }
            BOOL okSub = (!subrole ||
                          [subrole isEqualToString:(__bridge NSString *)kAXStandardWindowSubrole] ||
                          [subrole isEqualToString:(__bridge NSString *)kAXDialogSubrole] ||
                          [subrole isEqualToString:(__bridge NSString *)kAXSystemDialogSubrole] ||
                          [subrole isEqualToString:(__bridge NSString *)kAXFloatingWindowSubrole]);
            if (subRef) CFRelease(subRef);
            if (!okSub) continue;

            CFTypeRef szRef = NULL;
            BOOL nonTiny = YES;
            if (AXUIElementCopyAttributeValue(win, kAXSizeAttribute, &szRef) == kAXErrorSuccess && szRef) {
                CGSize sz = CGSizeZero;
                if (CFGetTypeID(szRef) == AXValueGetTypeID() &&
                    AXValueGetValue((AXValueRef)szRef, kAXValueTypeCGSize, &sz)) {
                    if (sz.width < 40.0 || sz.height < 40.0) nonTiny = NO;
                }
                CFRelease(szRef);
            }
            if (nonTiny) realCount++;
        }
    }
    CFRelease(winsRef);
    return realCount;
}

- (void)setupCloseButtonMonitors {
    if (_mouseDownMonitor) return;
    __weak __typeof__(self) weakSelf = self;
    _mouseDownMonitor = [NSEvent addGlobalMonitorForEventsMatchingMask:NSEventMaskLeftMouseDown handler:^(NSEvent * _Nonnull ev) {
        (void)ev;
        [weakSelf handleGlobalLeftMouseDown];
    }];
    _mouseUpMonitor = [NSEvent addGlobalMonitorForEventsMatchingMask:NSEventMaskLeftMouseUp handler:^(NSEvent * _Nonnull ev) {
        (void)ev;
        [weakSelf handleGlobalLeftMouseUp];
    }];
}

- (BOOL)isElementCloseButton:(AXUIElementRef)elem outPID:(pid_t *)outPID {
    if (!elem) return NO;
    AXUIElementRef cur = (AXUIElementRef)CFRetain(elem);
    for (int depth = 0; depth < 3 && cur != NULL; depth++) {
        CFTypeRef subRef = NULL;
        BOOL isClose = NO;
        if (AXUIElementCopyAttributeValue(cur, kAXSubroleAttribute, &subRef) == kAXErrorSuccess && subRef) {
            if (CFGetTypeID(subRef) == CFStringGetTypeID() &&
                [(__bridge NSString *)subRef isEqualToString:(__bridge NSString *)kAXCloseButtonSubrole]) {
                isClose = YES;
            }
            CFRelease(subRef);
        }
        if (isClose) {
            pid_t pid = 0;
            if (AXUIElementGetPid(cur, &pid) == kAXErrorSuccess && pid > 0) {
                if (outPID) *outPID = pid;
                CFRelease(cur);
                return YES;
            }
        }
        CFTypeRef parentRef = NULL;
        if (AXUIElementCopyAttributeValue(cur, kAXParentAttribute, &parentRef) == kAXErrorSuccess && parentRef) {
            CFRelease(cur);
            cur = (AXUIElementRef)parentRef;
        } else {
            CFRelease(cur);
            cur = NULL;
        }
    }
    if (cur) CFRelease(cur);
    return NO;
}

- (void)handleGlobalLeftMouseDown {
    if (!AXIsProcessTrusted() || isSessionLockedOrOffConsole()) return;
    NSPoint loc = NSEvent.mouseLocation;
    NSScreen *mainScr = NSScreen.screens.firstObject;
    if (!mainScr) return;
    float x = (float)loc.x;
    float y = (float)(mainScr.frame.size.height - loc.y);
    AXUIElementRef sys = AXUIElementCreateSystemWide();
    AXUIElementRef elem = NULL;
    if (AXUIElementCopyElementAtPosition(sys, x, y, &elem) == kAXErrorSuccess && elem) {
        pid_t pid = 0;
        if ([self isElementCloseButton:elem outPID:&pid]) {
            NSRunningApplication *app = [NSRunningApplication runningApplicationWithProcessIdentifier:pid];
            if ([self shouldTrackApp:app]) {
                _closeBtnDownPID = pid;
                _closeBtnDownTime = monotonicNowSec();
                [self noteWindowSeenForPID:pid];
                winHabitsLog(@"[baldur-winhabits] close-button down on %@ (pid=%d)",
                             app.bundleIdentifier ?: @"?", pid);
            }
        }
        CFRelease(elem);
    }
    CFRelease(sys);
}

- (void)handleGlobalLeftMouseUp {
    if (_closeBtnDownPID <= 0) return;
    pid_t pid = _closeBtnDownPID;
    double elapsed = monotonicNowSec() - _closeBtnDownTime;
    _closeBtnDownPID = 0;
    if (elapsed <= 2.0) {
        [self scheduleQuitCheckForPID:pid requireSeenWindow:NO delaySec:0.25];
    }
}

- (void)scheduleQuitCheckForPID:(pid_t)pid requireSeenWindow:(BOOL)reqSeen delaySec:(double)delaySec {
    if (pid <= 0) return;
    if (reqSeen && ![_hadWindowPIDs containsObject:@(pid)]) return;
    NSNumber *key = @(pid);
    dispatch_block_t old = _pendingChecks[key];
    if (old) dispatch_block_cancel(old);

    __weak __typeof__(self) weakSelf = self;
    dispatch_block_t blk = dispatch_block_create((dispatch_block_flags_t)0, ^{
        BaldurWinHabitsDaemon *s = weakSelf;
        if (!s) return;
        [s->_pendingChecks removeObjectForKey:key];
        [s evaluateQuitForPID:pid];
    });
    _pendingChecks[key] = blk;
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(delaySec * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), blk);
}

- (void)evaluateQuitForPID:(pid_t)pid {
    NSRunningApplication *app = [NSRunningApplication runningApplicationWithProcessIdentifier:pid];
    if (!app || app.terminated || ![self shouldTrackApp:app]) return;
    int realWins = [self countRealWindowsForPID:pid];
    if (realWins == 0) {
        winHabitsLog(@"[baldur-winhabits] terminating last-window-closed app: %@ (pid=%d)",
                     app.bundleIdentifier ?: @"?", pid);
        [app terminate];
    }
}

@end

int main(int argc, const char *argv[]) {
    (void)argc;
    (void)argv;
    @autoreleasepool {
        NSApplication *app = [NSApplication sharedApplication];
        [app setActivationPolicy:NSApplicationActivationPolicyAccessory];
        BaldurWinHabitsDaemon *daemon = [[BaldurWinHabitsDaemon alloc] init];
        [daemon start];
        [app run];
        [daemon stop];
    }
    return 0;
}
