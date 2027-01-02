// SPDX-License-Identifier: BSD-2-Clause-Patent
// BaldurHidBridge — Lean Zero-TCC IOKit HID Bridge for BALDUR Virtual Keyboard.
//
// Interfaces directly with BaldurTouch.kext:
//   - Vendor Control HID (0x1af4:0x544b, UsagePage 0xFF00 / Usage 0x01):
//       Feature Report ID 7 (BaldurKbdProto.h) -> 6KRO keys, Consumer taps, 2D DirectRect
//   - Native TouchScreen HID (0x1af4:0x5453, Report ID 1, 49 bytes):
//       Zero-TCC 0->1 / 1->0 single-finger touch edge observer for double-tap summoning
//   - External USB/BT Keyboard monitor (UsagePage 0x01 / Usage 0x06):
//       Excludes our own Virtual HID Keyboard (0x0627:0x0001 / "BALDUR Virtual Keyboard")
//   - External USB/BT Mouse/Pointer monitor (UsagePage 0x01 / Usage 0x02):
//       Excludes built-in TouchScreen, Legacy Touch Pointer, Vendor Control, Physical Buttons,
//       Virtual Keyboard, Built-In devices, and Virtual/SPMI/SPI transports.

#import "BaldurHidBridge.h"
#import <AppKit/AppKit.h>
#import <CoreGraphics/CoreGraphics.h>
#import <IOKit/hid/IOHIDManager.h>
#import <CoreFoundation/CoreFoundation.h>

#include <dlfcn.h>
#include <math.h>
#include <vector>
#include "BaldurKbdProto.h"

namespace {
struct SkyLightSpaceAPI {
    bool loaded = false;
    bool available = false;
    uint32_t (*mainConnectionID)(void) = nullptr;
    uint64_t (*spaceCreate)(uint32_t cid, int32_t flags, CFDictionaryRef options) = nullptr;
    int32_t  (*spaceSetAbsoluteLevel)(uint32_t cid, uint64_t sid, int32_t level) = nullptr;
    void     (*showSpaces)(uint32_t cid, CFArrayRef spaces) = nullptr;
    void     (*hideSpaces)(uint32_t cid, CFArrayRef spaces) = nullptr;
    int32_t  (*spaceDestroy)(uint32_t cid, uint64_t sid) = nullptr;
    int32_t  (*spaceAddWindowsAndRemoveFromSpaces)(uint32_t cid, uint64_t sid, CFArrayRef windows, int32_t flags) = nullptr;
    int32_t  (*removeWindowsFromSpaces)(uint32_t cid, CFArrayRef windows, CFArrayRef spaces) = nullptr;
    int32_t  (*addWindowsToSpaces)(uint32_t cid, CFArrayRef windows, CFArrayRef spaces) = nullptr;
    uint64_t (*getActiveSpace)(uint32_t cid) = nullptr;
};

static SkyLightSpaceAPI &skyLightSpaceAPI() {
    static SkyLightSpaceAPI api;
    if (!api.loaded) {
        api.loaded = true;
        void *handle = dlopen("/System/Library/PrivateFrameworks/SkyLight.framework/SkyLight", RTLD_LAZY);
        if (!handle) {
            handle = dlopen("/System/Library/Frameworks/CoreGraphics.framework/CoreGraphics", RTLD_LAZY);
        }
        if (handle) {
            api.mainConnectionID = reinterpret_cast<uint32_t (*)(void)>(dlsym(handle, "SLSMainConnectionID"));
            api.spaceCreate = reinterpret_cast<uint64_t (*)(uint32_t, int32_t, CFDictionaryRef)>(dlsym(handle, "SLSSpaceCreate"));
            api.spaceSetAbsoluteLevel = reinterpret_cast<int32_t (*)(uint32_t, uint64_t, int32_t)>(dlsym(handle, "SLSSpaceSetAbsoluteLevel"));
            api.showSpaces = reinterpret_cast<void (*)(uint32_t, CFArrayRef)>(dlsym(handle, "SLSShowSpaces"));
            api.hideSpaces = reinterpret_cast<void (*)(uint32_t, CFArrayRef)>(dlsym(handle, "SLSHideSpaces"));
            api.spaceDestroy = reinterpret_cast<int32_t (*)(uint32_t, uint64_t)>(dlsym(handle, "SLSSpaceDestroy"));
            api.spaceAddWindowsAndRemoveFromSpaces = reinterpret_cast<int32_t (*)(uint32_t, uint64_t, CFArrayRef, int32_t)>(dlsym(handle, "SLSSpaceAddWindowsAndRemoveFromSpaces"));
            api.removeWindowsFromSpaces = reinterpret_cast<int32_t (*)(uint32_t, CFArrayRef, CFArrayRef)>(dlsym(handle, "SLSRemoveWindowsFromSpaces"));
            api.addWindowsToSpaces = reinterpret_cast<int32_t (*)(uint32_t, CFArrayRef, CFArrayRef)>(dlsym(handle, "SLSAddWindowsToSpaces"));
            api.getActiveSpace = reinterpret_cast<uint64_t (*)(uint32_t)>(dlsym(handle, "SLSGetActiveSpace"));
            api.available = (api.mainConnectionID && api.spaceCreate && api.spaceSetAbsoluteLevel &&
                             api.showSpaces && api.hideSpaces && api.spaceDestroy &&
                             api.spaceAddWindowsAndRemoveFromSpaces &&
                             api.removeWindowsFromSpaces && api.addWindowsToSpaces);
        }
    }
    return api;
}
} // namespace

static NSString *const kNotifToggleKeyboard = @"org.baldur.keyboard.Toggle";

static constexpr uint32_t kCtrlUsagePage   = 0xFF00u;
static constexpr uint32_t kCtrlUsage       = 0x01u;

static constexpr uint32_t kTouchReportId   = 1u;
static constexpr uint32_t kTouchSlots      = 8u;
static constexpr uint32_t kTouchSlotBytes  = 6u;
static constexpr uint32_t kTouchPayloadLen = kTouchSlots * kTouchSlotBytes; // 48
static constexpr uint32_t kTouchReportLen  = 1u + kTouchPayloadLen;         // 49
static constexpr uint8_t  kTouchFlagTip    = 0x01u;
static constexpr double   kTouchLogicalMax = 32767.0;

static constexpr uint32_t kTouchLegacyPtrVendorId  = 0x1af4u;
static constexpr uint32_t kTouchLegacyPtrProductId = 0x5054u;
static constexpr uint32_t kPhysButtonsVendorId     = 0x17efu;
static constexpr uint32_t kPhysButtonsProductId    = 0xb002u;

static BOOL readIntProperty(IOHIDDeviceRef dev, CFStringRef key, int *outVal) {
    if (!dev || !outVal) return NO;
    CFTypeRef ref = IOHIDDeviceGetProperty(dev, key);
    if (!ref || CFGetTypeID(ref) != CFNumberGetTypeID()) return NO;
    return CFNumberGetValue((CFNumberRef)ref, kCFNumberIntType, outVal) ? YES : NO;
}

static BOOL readBoolProperty(IOHIDDeviceRef dev, CFStringRef key, BOOL *outVal) {
    if (!dev || !outVal) return NO;
    CFTypeRef ref = IOHIDDeviceGetProperty(dev, key);
    if (!ref) return NO;
    if (CFGetTypeID(ref) == CFBooleanGetTypeID()) {
        *outVal = CFBooleanGetValue((CFBooleanRef)ref) ? YES : NO;
        return YES;
    }
    if (CFGetTypeID(ref) == CFNumberGetTypeID()) {
        int v = 0;
        if (CFNumberGetValue((CFNumberRef)ref, kCFNumberIntType, &v)) {
            *outVal = (v != 0) ? YES : NO;
            return YES;
        }
    }
    return NO;
}

static BOOL isValidControlDevice(IOHIDDeviceRef dev) {
    if (!dev) return NO;
    int vid = 0, pid = 0, up = 0, u = 0;
    if (!readIntProperty(dev, CFSTR(kIOHIDVendorIDKey), &vid)) return NO;
    if (!readIntProperty(dev, CFSTR(kIOHIDProductIDKey), &pid)) return NO;
    if (!readIntProperty(dev, CFSTR(kIOHIDPrimaryUsagePageKey), &up)) return NO;
    if (!readIntProperty(dev, CFSTR(kIOHIDPrimaryUsageKey), &u)) return NO;
    return ((uint32_t)vid == baldur_kbd::kCtrlVendorId &&
            (uint32_t)pid == baldur_kbd::kCtrlProductId &&
            (uint32_t)up  == kCtrlUsagePage &&
            (uint32_t)u   == kCtrlUsage);
}

static BOOL isLengthOrFormatHidError(IOReturn rc) {
    return (rc == kIOReturnBadArgument ||
            rc == kIOReturnMessageTooLarge ||
            rc == kIOReturnUnsupported ||
            rc == kIOReturnOverrun);
}

static BOOL isDisconnectHidError(IOReturn rc) {
    return (rc == kIOReturnNotOpen ||
            rc == kIOReturnNotAttached ||
            rc == kIOReturnNoDevice ||
            rc == kIOReturnOffline);
}

static int32_t readCurrentDisplayRotationDeg(void) {
    double r = CGDisplayRotation(CGMainDisplayID());
    return (int32_t)baldur_kbd::normalizeRotationDeg((int)llround(r));
}

static BOOL isSelfVirtualKeyboard(IOHIDDeviceRef dev) {
    if (!dev) return YES;
    int vid = 0, pid = 0;
    (void)readIntProperty(dev, CFSTR(kIOHIDVendorIDKey), &vid);
    (void)readIntProperty(dev, CFSTR(kIOHIDProductIDKey), &pid);
    if ((uint32_t)vid == baldur_kbd::kKbdVendorId && (uint32_t)pid == baldur_kbd::kKbdProductId) {
        return YES;
    }
    CFTypeRef prodRef = IOHIDDeviceGetProperty(dev, CFSTR(kIOHIDProductKey));
    if (prodRef && CFGetTypeID(prodRef) == CFStringGetTypeID()) {
        if (CFStringCompare((CFStringRef)prodRef, CFSTR("BALDUR Virtual Keyboard"), kCFCompareCaseInsensitive) == kCFCompareEqualTo) {
            return YES;
        }
    }
    return NO;
}

static BOOL isSelfOrBuiltinPointerDevice(IOHIDDeviceRef dev) {
    if (!dev) return YES;
    int vid = 0, pid = 0;
    BOOL hasVid = readIntProperty(dev, CFSTR(kIOHIDVendorIDKey), &vid);
    BOOL hasPid = readIntProperty(dev, CFSTR(kIOHIDProductIDKey), &pid);
    if (hasVid && hasPid) {
        uint32_t uvid = (uint32_t)vid;
        uint32_t upid = (uint32_t)pid;
        // Virtual keyboard (0x0627:0x0001)
        if (uvid == baldur_kbd::kKbdVendorId && upid == baldur_kbd::kKbdProductId) return YES;
        // Built-in TouchScreen (0x1af4:0x5453)
        if (uvid == baldur_kbd::kTouchVendorId && upid == baldur_kbd::kTouchProductId) return YES;
        // Built-in Legacy Touch Pointer (0x1af4:0x5054)
        if (uvid == kTouchLegacyPtrVendorId && upid == kTouchLegacyPtrProductId) return YES;
        // Vendor Control HID (0x1af4:0x544b)
        if (uvid == baldur_kbd::kCtrlVendorId && upid == baldur_kbd::kCtrlProductId) return YES;
        // Physical buttons (0x17ef:0xb002)
        if (uvid == kPhysButtonsVendorId && upid == kPhysButtonsProductId) return YES;
    }
    CFTypeRef prodRef = IOHIDDeviceGetProperty(dev, CFSTR(kIOHIDProductKey));
    if (prodRef && CFGetTypeID(prodRef) == CFStringGetTypeID()) {
        if (CFStringCompare((CFStringRef)prodRef, CFSTR("BALDUR Virtual Keyboard"), kCFCompareCaseInsensitive) == kCFCompareEqualTo) {
            return YES;
        }
    }
    BOOL builtIn = NO;
    if (readBoolProperty(dev, CFSTR(kIOHIDBuiltInKey), &builtIn) && builtIn) {
        return YES;
    }
    CFTypeRef transportRef = IOHIDDeviceGetProperty(dev, CFSTR(kIOHIDTransportKey));
    if (transportRef && CFGetTypeID(transportRef) == CFStringGetTypeID()) {
        CFStringRef tr = (CFStringRef)transportRef;
        if (CFStringCompare(tr, CFSTR("Virtual"), kCFCompareCaseInsensitive) == kCFCompareEqualTo ||
            CFStringCompare(tr, CFSTR("SPMI"), kCFCompareCaseInsensitive) == kCFCompareEqualTo ||
            CFStringCompare(tr, CFSTR("SPI"), kCFCompareCaseInsensitive) == kCFCompareEqualTo) {
            return YES;
        }
    }
    return NO;
}

@interface BaldurHidBridge ()
- (void)notifyStateChanged;
- (void)setupControlHidManager;
- (void)reconnectControlHidIfNeeded;
- (void)attachControlDevice:(IOHIDDeviceRef)dev;
- (void)handleControlDeviceRemoved:(IOHIDDeviceRef)dev;
- (void)handleAsyncSendDisconnectForGeneration:(uint64_t)gen;
- (void)setupTouchEdgeObserver;
- (void)handleRawTouchReport:(const uint8_t *)report length:(size_t)length;
- (void)setupExternalKeyboardMonitor;
- (void)handleExternalKeyboardDevice:(IOHIDDeviceRef)dev added:(BOOL)added;
- (void)setupExternalMouseMonitor;
- (void)handleExternalMouseDevice:(IOHIDDeviceRef)dev added:(BOOL)added;
@end

@implementation BaldurHidBridge {
    IOHIDManagerRef          _hidMgr;
    IOHIDDeviceRef           _ctrlDev;
    uint64_t                 _ctrlGen;
    IOHIDManagerRef          _touchMgr;
    uint32_t                 _prevTouchMask;
    BOOL                     _emittedSingleDown;
    double                   _lastTouchNormX;
    double                   _lastTouchNormY;
    IOHIDManagerRef          _extKbdMgr;
    NSMutableSet<NSValue *> *_extKbdSet;
    IOHIDManagerRef          _extMouseMgr;
    NSMutableSet<NSValue *> *_extMouseSet;
    NSTimer                 *_reconnectTimer;
    dispatch_queue_t         _hidIoQueue;

    BOOL                     _hasCachedPrimaryRect;
    baldur_kbd::KbdDirectRect _cachedPrimaryRect;
    uint8_t                  _cachedPrimaryFlags;
    BOOL                     _hasCachedSecondaryRect;
    baldur_kbd::KbdDirectRect _cachedSecondaryRect;
    uint8_t                  _cachedSecondaryFlags;

    BOOL                     _hidConnected;
    BOOL                     _hasExternalHardwareKeyboard;
    BOOL                     _hasExternalHardwareMouse;
    int32_t                  _displayRotDeg;
    BOOL                     _started;

    uint64_t                 _lockSpaceID;
    NSMutableSet<NSNumber *> *_lockSpaceWindows;
}

static void onCtrlDeviceMatched(void *ctx, IOReturn res, void *sender, IOHIDDeviceRef dev) {
    (void)res; (void)sender;
    BaldurHidBridge *self = (__bridge BaldurHidBridge *)ctx;
    if (self && isValidControlDevice(dev)) {
        [self attachControlDevice:dev];
    }
}

static void onCtrlDeviceRemoved(void *ctx, IOReturn res, void *sender, IOHIDDeviceRef dev) {
    (void)res; (void)sender;
    BaldurHidBridge *self = (__bridge BaldurHidBridge *)ctx;
    if (self) [self handleControlDeviceRemoved:dev];
}

static void onExtKbdMatched(void *ctx, IOReturn res, void *sender, IOHIDDeviceRef dev) {
    (void)res; (void)sender;
    BaldurHidBridge *self = (__bridge BaldurHidBridge *)ctx;
    if (!self || isSelfVirtualKeyboard(dev)) return;
    [self handleExternalKeyboardDevice:dev added:YES];
}

static void onExtKbdRemoved(void *ctx, IOReturn res, void *sender, IOHIDDeviceRef dev) {
    (void)res; (void)sender;
    BaldurHidBridge *self = (__bridge BaldurHidBridge *)ctx;
    if (!self) return;
    [self handleExternalKeyboardDevice:dev added:NO];
}

static void onExtMouseMatched(void *ctx, IOReturn res, void *sender, IOHIDDeviceRef dev) {
    (void)res; (void)sender;
    BaldurHidBridge *self = (__bridge BaldurHidBridge *)ctx;
    if (!self || isSelfOrBuiltinPointerDevice(dev)) return;
    [self handleExternalMouseDevice:dev added:YES];
}

static void onExtMouseRemoved(void *ctx, IOReturn res, void *sender, IOHIDDeviceRef dev) {
    (void)res; (void)sender;
    BaldurHidBridge *self = (__bridge BaldurHidBridge *)ctx;
    if (!self) return;
    [self handleExternalMouseDevice:dev added:NO];
}

static void onTouchScreenReport(void *ctx, IOReturn result, void *sender,
                                IOHIDReportType type, uint32_t reportID,
                                uint8_t *report, CFIndex length) {
    (void)sender;
    if (result != kIOReturnSuccess || type != kIOHIDReportTypeInput) {
        return;
    }
    if (reportID != kTouchReportId || !report || length <= 0) {
        return;
    }
    BaldurHidBridge *self = (__bridge BaldurHidBridge *)ctx;
    if (self) [self handleRawTouchReport:report length:(size_t)length];
}

- (instancetype)init {
    self = [super init];
    if (self) {
        dispatch_queue_attr_t hiAttr = dispatch_queue_attr_make_with_qos_class(
            DISPATCH_QUEUE_SERIAL, QOS_CLASS_USER_INTERACTIVE, 0);
        _hidIoQueue = dispatch_queue_create("org.baldur.keyboard.hidio", hiAttr);
        _extKbdSet = [NSMutableSet set];
        _extMouseSet = [NSMutableSet set];
        _lockSpaceWindows = [NSMutableSet set];
        _displayRotDeg = readCurrentDisplayRotationDeg();
    }
    return self;
}

- (void)dealloc {
    [self stop];
}

- (uint32_t)mode {
    return 1u; // Direct touch on BALDUR
}

- (BOOL)hidConnected {
    return _hidConnected;
}

- (BOOL)hasExternalHardwareKeyboard {
    return _hasExternalHardwareKeyboard;
}

- (BOOL)hasExternalHardwareMouse {
    return _hasExternalHardwareMouse;
}

- (BOOL)hasExternalPointerOrKeyboard {
    return _hasExternalHardwareKeyboard || _hasExternalHardwareMouse;
}

- (int32_t)displayRotationDeg {
    return _displayRotDeg;
}

- (void)notifyStateChanged {
    void (^cb)(void) = self.onStateChanged;
    if (cb) cb();
}

- (void)start {
    if (_started) return;
    _started = YES;
    _displayRotDeg = readCurrentDisplayRotationDeg();

    [self setupControlHidManager];
    [self setupTouchEdgeObserver];
    [self setupExternalKeyboardMonitor];
    [self setupExternalMouseMonitor];

    [[NSNotificationCenter defaultCenter] addObserver:self
                                             selector:@selector(onScreenParametersChanged:)
                                                 name:NSApplicationDidChangeScreenParametersNotification
                                               object:nil];
    [[NSDistributedNotificationCenter defaultCenter] addObserver:self
                                                        selector:@selector(onExternalToggleKeyboard:)
                                                            name:kNotifToggleKeyboard
                                                          object:nil];

    [self clearAllKeys];
    [self clearDirectTouchRect];
    [self notifyStateChanged];

    __weak __typeof__(self) weakSelf = self;
    _reconnectTimer = [NSTimer scheduledTimerWithTimeInterval:2.0 repeats:YES block:^(NSTimer * _Nonnull t) {
        (void)t;
        BaldurHidBridge *s = weakSelf;
        if (!s) return;
        if (!s->_hidConnected) {
            [s reconnectControlHidIfNeeded];
        }
    }];
}

- (void)stop {
    if (_lockSpaceID != 0u) {
        [self detachWindowsFromLockScreenSpace:@[]];
    }
    if (!_started && !_hidMgr && !_touchMgr && !_extKbdMgr && !_extMouseMgr && !_ctrlDev) return;
    _started = NO;

    [_reconnectTimer invalidate];
    _reconnectTimer = nil;

    [[NSNotificationCenter defaultCenter] removeObserver:self];
    [[NSDistributedNotificationCenter defaultCenter] removeObserver:self];

    if (_ctrlDev && _hidConnected) {
        [self clearAllKeys];
        [self clearDirectTouchRect];
        // Drain pending clear packets so exit/SIGTERM never leaves stuck keys in the kernel.
        dispatch_sync(_hidIoQueue, ^{});
    }
    _ctrlGen += 1u;
    if (_ctrlDev) {
        IOHIDDeviceClose(_ctrlDev, kIOHIDOptionsTypeNone);
        CFRelease(_ctrlDev);
        _ctrlDev = NULL;
    }
    _hidConnected = NO;

    if (_extKbdMgr) {
        IOHIDManagerRegisterDeviceMatchingCallback(_extKbdMgr, NULL, NULL);
        IOHIDManagerRegisterDeviceRemovalCallback(_extKbdMgr, NULL, NULL);
        IOHIDManagerUnscheduleFromRunLoop(_extKbdMgr, CFRunLoopGetMain(), kCFRunLoopCommonModes);
        IOHIDManagerClose(_extKbdMgr, kIOHIDOptionsTypeNone);
        CFRelease(_extKbdMgr);
        _extKbdMgr = NULL;
    }
    [_extKbdSet removeAllObjects];
    _hasExternalHardwareKeyboard = NO;

    if (_extMouseMgr) {
        IOHIDManagerRegisterDeviceMatchingCallback(_extMouseMgr, NULL, NULL);
        IOHIDManagerRegisterDeviceRemovalCallback(_extMouseMgr, NULL, NULL);
        IOHIDManagerUnscheduleFromRunLoop(_extMouseMgr, CFRunLoopGetMain(), kCFRunLoopCommonModes);
        IOHIDManagerClose(_extMouseMgr, kIOHIDOptionsTypeNone);
        CFRelease(_extMouseMgr);
        _extMouseMgr = NULL;
    }
    [_extMouseSet removeAllObjects];
    _hasExternalHardwareMouse = NO;

    if (_touchMgr) {
        IOHIDManagerRegisterInputReportCallback(_touchMgr, NULL, NULL);
        IOHIDManagerUnscheduleFromRunLoop(_touchMgr, CFRunLoopGetMain(), kCFRunLoopCommonModes);
        IOHIDManagerClose(_touchMgr, kIOHIDOptionsTypeNone);
        CFRelease(_touchMgr);
        _touchMgr = NULL;
    }
    _prevTouchMask = 0u;
    _emittedSingleDown = NO;

    if (_hidMgr) {
        IOHIDManagerRegisterDeviceMatchingCallback(_hidMgr, NULL, NULL);
        IOHIDManagerRegisterDeviceRemovalCallback(_hidMgr, NULL, NULL);
        IOHIDManagerUnscheduleFromRunLoop(_hidMgr, CFRunLoopGetMain(), kCFRunLoopCommonModes);
        IOHIDManagerClose(_hidMgr, kIOHIDOptionsTypeNone);
        CFRelease(_hidMgr);
        _hidMgr = NULL;
    }
}

- (void)onScreenParametersChanged:(NSNotification *)note {
    (void)note;
    int32_t nowDeg = readCurrentDisplayRotationDeg();
    if (nowDeg != _displayRotDeg) {
        _displayRotDeg = nowDeg;
        [self notifyStateChanged];
    }
}

- (void)onExternalToggleKeyboard:(NSNotification *)note {
    (void)note;
    void (^cb)(void) = self.onToggleKeyboardRequested;
    if (cb) cb();
}

// -----------------------------------------------------------------------------
// Vendor Control HID (0x1af4:0x544b, UsagePage 0xFF00 / Usage 0x01, Report ID 7)
// -----------------------------------------------------------------------------
- (void)setupControlHidManager {
    if (_hidMgr) return;
    _hidMgr = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
    if (!_hidMgr) return;
    NSDictionary *match = @{
        @(kIOHIDVendorIDKey):         @(baldur_kbd::kCtrlVendorId),
        @(kIOHIDProductIDKey):        @(baldur_kbd::kCtrlProductId),
        @(kIOHIDPrimaryUsagePageKey): @(kCtrlUsagePage),
        @(kIOHIDPrimaryUsageKey):     @(kCtrlUsage),
    };
    IOHIDManagerSetDeviceMatching(_hidMgr, (__bridge CFDictionaryRef)match);
    IOHIDManagerRegisterDeviceMatchingCallback(_hidMgr, onCtrlDeviceMatched, (__bridge void *)self);
    IOHIDManagerRegisterDeviceRemovalCallback(_hidMgr, onCtrlDeviceRemoved, (__bridge void *)self);
    IOHIDManagerScheduleWithRunLoop(_hidMgr, CFRunLoopGetMain(), kCFRunLoopCommonModes);
    IOReturn openRC = IOHIDManagerOpen(_hidMgr, kIOHIDOptionsTypeNone);
    if (openRC != kIOReturnSuccess) {
        IOHIDManagerRegisterDeviceMatchingCallback(_hidMgr, NULL, NULL);
        IOHIDManagerRegisterDeviceRemovalCallback(_hidMgr, NULL, NULL);
        IOHIDManagerUnscheduleFromRunLoop(_hidMgr, CFRunLoopGetMain(), kCFRunLoopCommonModes);
        CFRelease(_hidMgr);
        _hidMgr = NULL;
        _hidConnected = NO;
        return;
    }

    [self reconnectControlHidIfNeeded];
}

- (void)reconnectControlHidIfNeeded {
    if (!_started) return;
    if (!_hidMgr) {
        [self setupControlHidManager];
        return;
    }
    if (_ctrlDev && _hidConnected) return;
    CFSetRef devs = IOHIDManagerCopyDevices(_hidMgr);
    if (!devs) return;
    CFIndex cnt = CFSetGetCount(devs);
    if (cnt > 0) {
        std::vector<IOHIDDeviceRef> arr((size_t)cnt, NULL);
        CFSetGetValues(devs, (const void **)arr.data());
        for (IOHIDDeviceRef d : arr) {
            if (d && isValidControlDevice(d)) {
                [self attachControlDevice:d];
                if (_hidConnected) break;
            }
        }
    }
    CFRelease(devs);
}

- (void)attachControlDevice:(IOHIDDeviceRef)dev {
    if (!dev || !isValidControlDevice(dev)) return;
    if (_ctrlDev == dev && _hidConnected) return;

    _ctrlGen += 1u;
    if (_ctrlDev && _ctrlDev != dev) {
        IOHIDDeviceClose(_ctrlDev, kIOHIDOptionsTypeNone);
        CFRelease(_ctrlDev);
        _ctrlDev = NULL;
    }

    IOReturn rc = IOHIDDeviceOpen(dev, kIOHIDOptionsTypeNone);
    if (rc == kIOReturnSuccess) {
        if (_ctrlDev != dev) {
            CFRetain(dev);
            _ctrlDev = dev;
        }
        _hidConnected = YES;
        // Clear any stale kernel key state and re-sync cached direct-touch rects after attach/reconnect.
        [self clearAllKeys];
        if (_hasCachedPrimaryRect) {
            [self setDirectTouchRectX0:_cachedPrimaryRect.x0
                                    y0:_cachedPrimaryRect.y0
                                    x1:_cachedPrimaryRect.x1
                                    y1:_cachedPrimaryRect.y1
                                 flags:_cachedPrimaryFlags];
        } else {
            [self clearDirectTouchRect];
        }
        if (_hasCachedSecondaryRect) {
            [self setDirectTouchRectX0:_cachedSecondaryRect.x0
                                    y0:_cachedSecondaryRect.y0
                                    x1:_cachedSecondaryRect.x1
                                    y1:_cachedSecondaryRect.y1
                                 flags:_cachedSecondaryFlags];
        }
        [self notifyStateChanged];
        void (^reconCb)(void) = self.onControlReconnected;
        if (reconCb) reconCb();
    } else {
        if (_ctrlDev == dev) {
            CFRelease(_ctrlDev);
            _ctrlDev = NULL;
        }
        BOOL wasConnected = _hidConnected;
        _hidConnected = NO;
        if (wasConnected) {
            [self notifyStateChanged];
        }
    }
}

- (void)handleControlDeviceRemoved:(IOHIDDeviceRef)dev {
    if (_ctrlDev != dev) return;
    _ctrlGen += 1u;
    CFRelease(_ctrlDev);
    _ctrlDev = NULL;
    BOOL wasConnected = _hidConnected;
    _hidConnected = NO;
    if (wasConnected) {
        [self notifyStateChanged];
    }
}

- (void)handleAsyncSendDisconnectForGeneration:(uint64_t)gen {
    if (!_started || gen != _ctrlGen) return;
    _ctrlGen += 1u;
    if (_ctrlDev) {
        IOHIDDeviceClose(_ctrlDev, kIOHIDOptionsTypeNone);
        CFRelease(_ctrlDev);
        _ctrlDev = NULL;
    }
    BOOL wasConnected = _hidConnected;
    _hidConnected = NO;
    if (wasConnected) {
        [self notifyStateChanged];
    }
    __weak __typeof__(self) weakSelf = self;
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(0.5 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{
        BaldurHidBridge *s = weakSelf;
        if (s && s->_started && !s->_hidConnected) {
            [s reconnectControlHidIfNeeded];
        }
    });
}

// -----------------------------------------------------------------------------
// Zero-TCC TouchScreen Edge Observer (0x1af4:0x5453, Report ID 1, 49 bytes)
// BaldurTouch.cpp already rotates X/Y into upright logical space [0..32767].
// -----------------------------------------------------------------------------
- (void)setupTouchEdgeObserver {
    _touchMgr = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
    if (!_touchMgr) return;
    NSDictionary *tMatch = @{
        @(kIOHIDVendorIDKey):  @(baldur_kbd::kTouchVendorId),
        @(kIOHIDProductIDKey): @(baldur_kbd::kTouchProductId),
    };
    IOHIDManagerSetDeviceMatching(_touchMgr, (__bridge CFDictionaryRef)tMatch);
    IOHIDManagerRegisterInputReportCallback(_touchMgr, onTouchScreenReport, (__bridge void *)self);
    IOHIDManagerScheduleWithRunLoop(_touchMgr, CFRunLoopGetMain(), kCFRunLoopCommonModes);
    IOReturn openRC = IOHIDManagerOpen(_touchMgr, kIOHIDOptionsTypeNone);
    if (openRC != kIOReturnSuccess) {
        IOHIDManagerRegisterInputReportCallback(_touchMgr, NULL, NULL);
        IOHIDManagerUnscheduleFromRunLoop(_touchMgr, CFRunLoopGetMain(), kCFRunLoopCommonModes);
        CFRelease(_touchMgr);
        _touchMgr = NULL;
    }
}

- (void)handleRawTouchReport:(const uint8_t *)report length:(size_t)length {
    const uint8_t *base = NULL;
    if (length == kTouchReportLen && report[0] == kTouchReportId) {
        base = report + 1u;
    } else if (length == kTouchPayloadLen) {
        base = report;
    } else {
        return;
    }

    uint32_t mask = 0u;
    uint16_t firstX = 0u, firstY = 0u;
    BOOL haveFirst = NO;
    for (uint32_t i = 0u; i < kTouchSlots; ++i) {
        const uint8_t *slot = base + i * kTouchSlotBytes;
        const uint8_t flags = slot[0];
        if ((flags & kTouchFlagTip) != 0u) {
            mask |= (1u << i);
            if (!haveFirst) {
                firstX = (uint16_t)slot[2] | ((uint16_t)slot[3] << 8);
                firstY = (uint16_t)slot[4] | ((uint16_t)slot[5] << 8);
                haveFirst = YES;
            }
        }
    }

    const uint32_t prev = _prevTouchMask;
    _prevTouchMask = mask;

    if (prev == 0u && mask != 0u && (mask & (mask - 1u)) == 0u && haveFirst) {
        double nx = (double)firstX / kTouchLogicalMax;
        double ny = (double)firstY / kTouchLogicalMax;
        if (nx < 0.0) nx = 0.0; else if (nx > 1.0) nx = 1.0;
        if (ny < 0.0) ny = 0.0; else if (ny > 1.0) ny = 1.0;
        // BaldurTouch outputs coordinates in the HID descriptor's logical orientation
        // (portrait when baldur-rotate=0). macOS WindowServer applies CGDisplayRotation
        // on top of HID coordinates, so apply _displayRotDeg here to match upright screen space.
        double lx = nx;
        double ly = ny;
        switch (baldur_kbd::normalizeRotationDeg((int)_displayRotDeg)) {
            case 90:
                lx = 1.0 - ny;
                ly = nx;
                break;
            case 180:
                lx = 1.0 - nx;
                ly = 1.0 - ny;
                break;
            case 270:
                lx = ny;
                ly = 1.0 - nx;
                break;
            default:
                break;
        }
        _lastTouchNormX = lx;
        _lastTouchNormY = ly;
        _emittedSingleDown = YES;
        void (^cb)(BOOL, double, double) = self.onTouchScreenEdge;
        if (cb) cb(YES, _lastTouchNormX, _lastTouchNormY);
    } else if (prev != 0u && mask == 0u) {
        if (_emittedSingleDown) {
            _emittedSingleDown = NO;
            void (^cb)(BOOL, double, double) = self.onTouchScreenEdge;
            if (cb) cb(NO, _lastTouchNormX, _lastTouchNormY);
        }
    }
}

// -----------------------------------------------------------------------------
// External Physical Keyboard Monitor (excludes self 0x0627:0x0001)
// -----------------------------------------------------------------------------
- (void)setupExternalKeyboardMonitor {
    _extKbdMgr = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
    if (!_extKbdMgr) return;
    NSDictionary *match = @{
        @(kIOHIDDeviceUsagePageKey): @(0x01), // Generic Desktop
        @(kIOHIDDeviceUsageKey):     @(0x06), // Keyboard
    };
    IOHIDManagerSetDeviceMatching(_extKbdMgr, (__bridge CFDictionaryRef)match);
    IOHIDManagerRegisterDeviceMatchingCallback(_extKbdMgr, onExtKbdMatched, (__bridge void *)self);
    IOHIDManagerRegisterDeviceRemovalCallback(_extKbdMgr, onExtKbdRemoved, (__bridge void *)self);
    IOHIDManagerScheduleWithRunLoop(_extKbdMgr, CFRunLoopGetMain(), kCFRunLoopCommonModes);
    IOReturn openRC = IOHIDManagerOpen(_extKbdMgr, kIOHIDOptionsTypeNone);
    if (openRC != kIOReturnSuccess) {
        IOHIDManagerRegisterDeviceMatchingCallback(_extKbdMgr, NULL, NULL);
        IOHIDManagerRegisterDeviceRemovalCallback(_extKbdMgr, NULL, NULL);
        IOHIDManagerUnscheduleFromRunLoop(_extKbdMgr, CFRunLoopGetMain(), kCFRunLoopCommonModes);
        CFRelease(_extKbdMgr);
        _extKbdMgr = NULL;
        _hasExternalHardwareKeyboard = NO;
        return;
    }

    CFSetRef devs = IOHIDManagerCopyDevices(_extKbdMgr);
    if (devs) {
        CFIndex cnt = CFSetGetCount(devs);
        if (cnt > 0) {
            std::vector<IOHIDDeviceRef> arr((size_t)cnt, NULL);
            CFSetGetValues(devs, (const void **)arr.data());
            for (IOHIDDeviceRef d : arr) {
                if (d && !isSelfVirtualKeyboard(d)) {
                    [_extKbdSet addObject:[NSValue valueWithPointer:d]];
                }
            }
        }
        CFRelease(devs);
    }
    _hasExternalHardwareKeyboard = (_extKbdSet.count > 0);
}

- (void)handleExternalKeyboardDevice:(IOHIDDeviceRef)dev added:(BOOL)added {
    NSValue *key = [NSValue valueWithPointer:dev];
    if (added) [_extKbdSet addObject:key];
    else       [_extKbdSet removeObject:key];
    BOOL nowHas = (_extKbdSet.count > 0);
    if (nowHas != _hasExternalHardwareKeyboard) {
        _hasExternalHardwareKeyboard = nowHas;
        void (^cb)(BOOL) = self.onExternalKeyboardChanged;
        if (cb) cb(nowHas);
        void (^inputCb)(BOOL, BOOL) = self.onExternalInputDeviceChanged;
        if (inputCb) inputCb(_hasExternalHardwareKeyboard, _hasExternalHardwareMouse);
        [self notifyStateChanged];
    }
}

// -----------------------------------------------------------------------------
// External Physical Mouse / Trackpad Monitor (UsagePage 0x01 / Usage 0x02)
// Excludes built-in touch, pointer, buttons, virtual keyboard, and virtual/SPI/SPMI.
// -----------------------------------------------------------------------------
- (void)setupExternalMouseMonitor {
    _extMouseMgr = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
    if (!_extMouseMgr) return;
    NSDictionary *match = @{
        @(kIOHIDDeviceUsagePageKey): @(0x01), // Generic Desktop
        @(kIOHIDDeviceUsageKey):     @(0x02), // Mouse
    };
    IOHIDManagerSetDeviceMatching(_extMouseMgr, (__bridge CFDictionaryRef)match);
    IOHIDManagerRegisterDeviceMatchingCallback(_extMouseMgr, onExtMouseMatched, (__bridge void *)self);
    IOHIDManagerRegisterDeviceRemovalCallback(_extMouseMgr, onExtMouseRemoved, (__bridge void *)self);
    IOHIDManagerScheduleWithRunLoop(_extMouseMgr, CFRunLoopGetMain(), kCFRunLoopCommonModes);
    IOReturn openRC = IOHIDManagerOpen(_extMouseMgr, kIOHIDOptionsTypeNone);
    if (openRC != kIOReturnSuccess) {
        IOHIDManagerRegisterDeviceMatchingCallback(_extMouseMgr, NULL, NULL);
        IOHIDManagerRegisterDeviceRemovalCallback(_extMouseMgr, NULL, NULL);
        IOHIDManagerUnscheduleFromRunLoop(_extMouseMgr, CFRunLoopGetMain(), kCFRunLoopCommonModes);
        CFRelease(_extMouseMgr);
        _extMouseMgr = NULL;
        _hasExternalHardwareMouse = NO;
        return;
    }

    CFSetRef devs = IOHIDManagerCopyDevices(_extMouseMgr);
    if (devs) {
        CFIndex cnt = CFSetGetCount(devs);
        if (cnt > 0) {
            std::vector<IOHIDDeviceRef> arr((size_t)cnt, NULL);
            CFSetGetValues(devs, (const void **)arr.data());
            for (IOHIDDeviceRef d : arr) {
                if (d && !isSelfOrBuiltinPointerDevice(d)) {
                    [_extMouseSet addObject:[NSValue valueWithPointer:d]];
                }
            }
        }
        CFRelease(devs);
    }
    _hasExternalHardwareMouse = (_extMouseSet.count > 0);
}

- (void)handleExternalMouseDevice:(IOHIDDeviceRef)dev added:(BOOL)added {
    NSValue *key = [NSValue valueWithPointer:dev];
    if (added) [_extMouseSet addObject:key];
    else       [_extMouseSet removeObject:key];
    BOOL nowHas = (_extMouseSet.count > 0);
    if (nowHas != _hasExternalHardwareMouse) {
        _hasExternalHardwareMouse = nowHas;
        void (^inputCb)(BOOL, BOOL) = self.onExternalInputDeviceChanged;
        if (inputCb) inputCb(_hasExternalHardwareKeyboard, _hasExternalHardwareMouse);
        [self notifyStateChanged];
    }
}

// -----------------------------------------------------------------------------
// Zero-TCC Feature Report ID 7 Injection (Offloaded to High-QoS Serial Queue)
// -----------------------------------------------------------------------------
- (BOOL)sendKbdInjectPacket:(const uint8_t[baldur_kbd::kKbdInjectReportLen])pkt {
    if (!_ctrlDev || !_hidConnected) {
        [self reconnectControlHidIfNeeded];
        if (!_ctrlDev || !_hidConnected) return NO;
    }
    IOHIDDeviceRef dev = _ctrlDev;
    uint64_t gen = _ctrlGen;
    CFRetain(dev);
    NSData *payload = [NSData dataWithBytes:pkt length:baldur_kbd::kKbdInjectReportLen];
    __weak __typeof__(self) weakSelf = self;
    dispatch_async(_hidIoQueue, ^{
        const uint8_t *bytes = (const uint8_t *)payload.bytes;
        IOReturn rc = IOHIDDeviceSetReport(dev, kIOHIDReportTypeFeature,
                                           baldur_kbd::kKbdInjectReportId,
                                           bytes, baldur_kbd::kKbdInjectReportLen);
        if (isLengthOrFormatHidError(rc)) {
            rc = IOHIDDeviceSetReport(dev, kIOHIDReportTypeFeature,
                                      baldur_kbd::kKbdInjectReportId,
                                      bytes + 1, baldur_kbd::kKbdInjectReportLen - 1);
        }
        if (rc != kIOReturnSuccess) {
            BOOL disconnected = isDisconnectHidError(rc);
            dispatch_async(dispatch_get_main_queue(), ^{
                BaldurHidBridge *s = weakSelf;
                if (!s || !s->_started || gen != s->_ctrlGen) return;
                if (disconnected) {
                    [s handleAsyncSendDisconnectForGeneration:gen];
                }
                void (^failCb)(void) = s.onKeyReportDeliveryFailed;
                if (failCb) failCb();
            });
        }
        CFRelease(dev);
    });
    return YES;
}

- (BOOL)sendKeyStateMods:(uint8_t)mods keys:(nullable const uint8_t *)keys count:(uint32_t)count {
    uint8_t pkt[baldur_kbd::kKbdInjectReportLen] = {0};
    baldur_kbd::encodeKbdSetKeyState(mods, keys, count, pkt);
    return [self sendKbdInjectPacket:pkt];
}

- (BOOL)sendConsumerTap:(uint16_t)usage {
    uint8_t pkt[baldur_kbd::kKbdInjectReportLen] = {0};
    baldur_kbd::encodeKbdConsumerTap(usage, pkt);
    return [self sendKbdInjectPacket:pkt];
}

- (BOOL)clearAllKeys {
    uint8_t pkt[baldur_kbd::kKbdInjectReportLen] = {0};
    baldur_kbd::encodeKbdClearAll(pkt);
    return [self sendKbdInjectPacket:pkt];
}

- (BOOL)setDirectTouchRectX0:(uint16_t)x0 y0:(uint16_t)y0 x1:(uint16_t)x1 y1:(uint16_t)y1 flags:(uint8_t)flags {
    baldur_kbd::KbdDirectRect r = { x0, y0, x1, y1 };
    if ((flags & baldur_kbd::kKbdRectFlagSecondary) != 0u) {
        _hasCachedSecondaryRect = YES;
        _cachedSecondaryRect = r;
        _cachedSecondaryFlags = flags;
    } else {
        _hasCachedPrimaryRect = YES;
        _cachedPrimaryRect = r;
        _cachedPrimaryFlags = flags;
    }
    uint8_t pkt[baldur_kbd::kKbdInjectReportLen] = {0};
    baldur_kbd::encodeKbdSetDirectRect(r, flags, pkt);
    return [self sendKbdInjectPacket:pkt];
}

- (BOOL)syncLogicalPanelFrame:(NSRect)panelFrame inScreenFrame:(NSRect)screenFrame rotationDeg:(int32_t)rotationDeg {
    if (NSIsEmptyRect(panelFrame) || screenFrame.size.width <= 1.0 || screenFrame.size.height <= 1.0) {
        return [self clearDirectTouchRect];
    }
    // Convert AppKit bottom-left origin coordinates to Quartz top-down normalized [0..1]
    baldur_kbd::NormRect nr;
    nr.x0 = (panelFrame.origin.x - screenFrame.origin.x) / screenFrame.size.width;
    nr.x1 = (NSMaxX(panelFrame) - screenFrame.origin.x) / screenFrame.size.width;
    nr.y0 = (NSMaxY(screenFrame) - NSMaxY(panelFrame)) / screenFrame.size.height;
    nr.y1 = (NSMaxY(screenFrame) - panelFrame.origin.y) / screenFrame.size.height;

    baldur_kbd::KbdDirectRect sr = baldur_kbd::logicalRectToSensorRect(
        nr, (int)rotationDeg, baldur_kbd::kSensorWidth, baldur_kbd::kSensorHeight);
    uint8_t rotCode = (uint8_t)(baldur_kbd::normalizeRotationDeg((int)rotationDeg) / 90);
    return [self setDirectTouchRectX0:sr.x0 y0:sr.y0 x1:sr.x1 y1:sr.y1 flags:rotCode];
}

- (BOOL)syncSecondaryLogicalPanelFrame:(NSRect)panelFrame inScreenFrame:(NSRect)screenFrame rotationDeg:(int32_t)rotationDeg {
    if (NSIsEmptyRect(panelFrame) || screenFrame.size.width <= 1.0 || screenFrame.size.height <= 1.0) {
        return [self setDirectTouchRectX0:0 y0:0 x1:0 y1:0 flags:baldur_kbd::kKbdRectFlagSecondary];
    }
    baldur_kbd::NormRect nr;
    nr.x0 = (panelFrame.origin.x - screenFrame.origin.x) / screenFrame.size.width;
    nr.x1 = (NSMaxX(panelFrame) - screenFrame.origin.x) / screenFrame.size.width;
    nr.y0 = (NSMaxY(screenFrame) - NSMaxY(panelFrame)) / screenFrame.size.height;
    nr.y1 = (NSMaxY(screenFrame) - panelFrame.origin.y) / screenFrame.size.height;

    baldur_kbd::KbdDirectRect sr = baldur_kbd::logicalRectToSensorRect(
        nr, (int)rotationDeg, baldur_kbd::kSensorWidth, baldur_kbd::kSensorHeight);
    uint8_t rotCode = (uint8_t)(baldur_kbd::normalizeRotationDeg((int)rotationDeg) / 90) | baldur_kbd::kKbdRectFlagSecondary;
    return [self setDirectTouchRectX0:sr.x0 y0:sr.y0 x1:sr.x1 y1:sr.y1 flags:rotCode];
}

- (BOOL)clearDirectTouchRect {
    (void)[self setDirectTouchRectX0:0 y0:0 x1:0 y1:0 flags:baldur_kbd::kKbdRectFlagSecondary];
    return [self setDirectTouchRectX0:0 y0:0 x1:0 y1:0 flags:0];
}

// -----------------------------------------------------------------------------
// SkyLight Lock-Screen / LoginWindow Space Bridge (absLevel=500 > ScreenLock=300)
// -----------------------------------------------------------------------------
- (BOOL)attachWindowsToLockScreenSpace:(NSArray<NSNumber *> *)windowNumbers {
    SkyLightSpaceAPI &api = skyLightSpaceAPI();
    if (!api.available) return NO;

    uint32_t cid = api.mainConnectionID();
    if (cid == 0u) return NO;

    NSMutableArray<NSNumber *> *validWids = [NSMutableArray arrayWithCapacity:windowNumbers.count];
    for (NSNumber *num in windowNumbers) {
        int32_t wid = num.intValue;
        if (wid > 0) {
            NSNumber *boxed = @(wid);
            [validWids addObject:boxed];
            [_lockSpaceWindows addObject:boxed];
        }
    }

    if (_lockSpaceID == 0u) {
        uint64_t sid = api.spaceCreate(cid, 1, NULL);
        if (sid == 0u) return NO;
        // kCGSSpaceAbsoluteLevelScreenLock = 300, VoiceOver = 400 -> use 500 (fallback 400)
        int32_t lvlRc = api.spaceSetAbsoluteLevel(cid, sid, 500);
        if (lvlRc != 0) {
            (void)api.spaceSetAbsoluteLevel(cid, sid, 400);
        }
        _lockSpaceID = sid;
    }

    NSArray<NSNumber *> *spaces = @[@(_lockSpaceID)];
    api.showSpaces(cid, (__bridge CFArrayRef)spaces);

    if (validWids.count > 0) {
        // flags=7 removes windows from User Space 1 while pinning them into _lockSpaceID.
        (void)api.spaceAddWindowsAndRemoveFromSpaces(cid, _lockSpaceID, (__bridge CFArrayRef)validWids, 7);
    }
    return YES;
}

- (void)detachWindowsFromLockScreenSpace:(NSArray<NSNumber *> *)windowNumbers {
    if (_lockSpaceID == 0u) {
        [_lockSpaceWindows removeAllObjects];
        return;
    }
    SkyLightSpaceAPI &api = skyLightSpaceAPI();
    uint64_t sid = _lockSpaceID;
    _lockSpaceID = 0u;

    NSMutableSet<NSNumber *> *allWids = [NSMutableSet setWithSet:_lockSpaceWindows];
    for (NSNumber *num in windowNumbers) {
        if (num.intValue > 0) {
            [allWids addObject:@(num.intValue)];
        }
    }
    [_lockSpaceWindows removeAllObjects];

    if (!api.available) return;
    uint32_t cid = api.mainConnectionID();
    if (cid == 0u) return;

    NSArray<NSNumber *> *spaces = @[@(sid)];
    NSArray<NSNumber *> *widList = allWids.allObjects;
    if (widList.count > 0) {
        (void)api.removeWindowsFromSpaces(cid, (__bridge CFArrayRef)widList, (__bridge CFArrayRef)spaces);
        uint64_t activeSpace = api.getActiveSpace ? api.getActiveSpace(cid) : 0u;
        if (activeSpace != 0u && activeSpace != sid) {
            (void)api.addWindowsToSpaces(cid, (__bridge CFArrayRef)widList, (__bridge CFArrayRef)@[@(activeSpace)]);
        }
    }
    api.hideSpaces(cid, (__bridge CFArrayRef)spaces);
    (void)api.spaceDestroy(cid, sid);
}

+ (BOOL)catchObjCException:(NS_NOESCAPE void (^)(void))block
                     error:(NSError * _Nullable * _Nullable)outError {
    @try {
        if (block) block();
        return YES;
    } @catch (NSException *ex) {
        if (outError) {
            NSString *msg = [NSString stringWithFormat:@"%@: %@",
                             ex.name ?: @"NSException",
                             ex.reason ?: @"unknown"];
            *outError = [NSError errorWithDomain:@"org.baldur.keyboard.objcException"
                                            code:1
                                        userInfo:@{ NSLocalizedDescriptionKey: msg }];
        }
        return NO;
    }
}

@end
