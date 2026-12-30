// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-userland Route C2 external-display-only ("Mac mini") mode controller
// for Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur) on macOS 27.3.
//
// Uses only public CoreGraphics session-scoped mirroring (kCGConfigureForSession)
// and DisplayServices hardware WLED backlight cutoff (DisplayServicesSetBrightness),
// with four-layer anti-lockout safeguards (session-only config, 15s auto-rollback
// confirmation panel + CG reconfiguration & workspace/signal hooks, 1s watchdog
// polling CG displays + kern.wuji_dp HPD, and launchd KeepAlive(Crashed) /tmp recovery).
#import <CoreGraphics/CoreGraphics.h>
#import <Foundation/Foundation.h>

NS_ASSUME_NONNULL_BEGIN

typedef NS_ENUM(NSInteger, BaldurDisplayModeState) {
    BaldurDisplayModeStateNormal = 0,
    BaldurDisplayModeStatePendingConfirm = 1,
    BaldurDisplayModeStateExternalOnly = 2,
};

typedef struct {
    BaldurDisplayModeState state;
    BOOL hasBuiltinDisplay;
    BOOL hasExternalDisplay;
    CGDirectDisplayID builtinDisplayID;
    CGDirectDisplayID externalDisplayID;
    uint32_t externalCount;
    size_t externalWidth;
    size_t externalHeight;
    BOOL dpSysctlAvailable;
    BOOL dpHpdHigh;
    BOOL displayServicesAvailable;
    int confirmSecondsRemaining;
} BaldurDisplayModeSnapshot;

typedef void (^BaldurDisplayModeChangeBlock)(BaldurDisplayModeSnapshot snapshot,
                                             NSString * _Nullable notice,
                                             BOOL isError);

@interface BaldurDisplayMode : NSObject

+ (instancetype)sharedManager;

@property (nonatomic, copy, nullable) BaldurDisplayModeChangeBlock onStateChange;
@property (nonatomic, readonly) BaldurDisplayModeState state;
@property (nonatomic, readonly) BOOL isExternalOnlyActive;

// Call once on main queue at application launch. Registers the display
// reconfiguration callback and performs L4 crash-recovery if a stale /tmp state
// file is present.
- (void)startMonitoringAndRecoverIfNeeded;

// Reads current online displays, kern.wuji_dp HPD status, and mode state.
- (BaldurDisplayModeSnapshot)currentSnapshot;

// Enters Route C2 external-only mode (WLED 0.0f + mirror built-in -> external,
// session-only) and opens the 15-second confirmation countdown panel.
- (BOOL)enableExternalOnlyModeWithError:(NSString * _Nullable * _Nullable)errorOut;

// Restores the built-in display topology and backlight (with 250ms retry) and
// cleans up /tmp state, countdown panel, and watchdog timer.
- (void)restoreInternalDisplayWithReason:(NSString * _Nullable)reason;

// Synchronous restore path for applicationWillTerminate: and SIGTERM/SIGINT.
- (void)restoreSynchronouslyForTerminationWithReason:(NSString * _Nullable)reason;

@end

NS_ASSUME_NONNULL_END
