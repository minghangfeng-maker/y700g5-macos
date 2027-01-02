// SPDX-License-Identifier: BSD-2-Clause-Patent
// Objective-C bridging interface between SwiftUI/AppKit Liquid Glass Virtual Keyboard
// and the BALDUR Zero-TCC IOKit HID Feature Report ID 7 kernel bridge (BaldurKbdProto.h).
//
// Threading Contract:
//   All methods, properties, and callbacks on BaldurHidBridge MUST be accessed on the
//   main thread (matching @MainActor callers and CFRunLoopGetMain() HID callbacks).

#import <Foundation/Foundation.h>

NS_ASSUME_NONNULL_BEGIN

@interface BaldurHidBridge : NSObject

@property (nonatomic, readonly) uint32_t mode; // 1 = direct touch on BALDUR
@property (nonatomic, readonly) BOOL hidConnected;
@property (nonatomic, readonly) BOOL hasExternalHardwareKeyboard;
@property (nonatomic, readonly) BOOL hasExternalHardwareMouse;
@property (nonatomic, readonly) BOOL hasExternalPointerOrKeyboard;
@property (nonatomic, readonly) int32_t displayRotationDeg; // 0, 90, 180, 270

@property (nonatomic, copy, nullable) void (^onStateChanged)(void);
@property (nonatomic, copy, nullable) void (^onExternalKeyboardChanged)(BOOL connected);
@property (nonatomic, copy, nullable) void (^onExternalInputDeviceChanged)(BOOL hasKeyboard, BOOL hasMouse);
@property (nonatomic, copy, nullable) void (^onToggleKeyboardRequested)(void);
@property (nonatomic, copy, nullable) void (^onKeyReportDeliveryFailed)(void);
@property (nonatomic, copy, nullable) void (^onControlReconnected)(void);

// Zero-TCC 0->1 / 1->0 single-finger touch edge observer for BALDUR TouchScreen (0x1af4:0x5453).
// Coordinates are normalized [0, 1] in upright display-logical space (top-left origin).
@property (nonatomic, copy, nullable) void (^onTouchScreenEdge)(BOOL isDown, double normX, double normY);

- (void)start;
- (void)stop;

// Virtual Keyboard zero-TCC Feature Report ID 7 injection & 2D physical sensor direct-touch rect
- (BOOL)sendKeyStateMods:(uint8_t)mods keys:(nullable const uint8_t *)keys count:(uint32_t)count;
- (BOOL)sendConsumerTap:(uint16_t)usage;
- (BOOL)clearAllKeys;
- (BOOL)setDirectTouchRectX0:(uint16_t)x0 y0:(uint16_t)y0 x1:(uint16_t)x1 y1:(uint16_t)y1 flags:(uint8_t)flags;
- (BOOL)syncLogicalPanelFrame:(NSRect)panelFrame
                inScreenFrame:(NSRect)screenFrame
                  rotationDeg:(int32_t)rotationDeg
    NS_SWIFT_NAME(syncLogicalPanelFrame(_:inScreenFrame:rotationDeg:));
- (BOOL)syncSecondaryLogicalPanelFrame:(NSRect)panelFrame
                         inScreenFrame:(NSRect)screenFrame
                           rotationDeg:(int32_t)rotationDeg
    NS_SWIFT_NAME(syncSecondaryLogicalPanelFrame(_:inScreenFrame:rotationDeg:));
- (BOOL)clearDirectTouchRect;

// SkyLight Lock-Screen / LoginWindow Space bridge (macOS 14-27 hides User Space 1
// behind kCGSSpaceAbsoluteLevelScreenLock=300; placing keyboard panels into a dedicated
// absLevel=500 space makes them visible above the Lock Screen and restores them on unlock).
- (BOOL)attachWindowsToLockScreenSpace:(NSArray<NSNumber *> *)windowNumbers;
- (void)detachWindowsFromLockScreenSpace:(NSArray<NSNumber *> *)windowNumbers;

// Safe Objective-C NSException trap for Swift callers (e.g. AVAudioPlayerNode.play()
// throwing 'player did not see an IO cycle.' during macOS sleep/wake or audio HAL suspend).
+ (BOOL)catchObjCException:(NS_NOESCAPE void (^)(void))block
                     error:(NSError * _Nullable * _Nullable)outError;

@end

NS_ASSUME_NONNULL_END
