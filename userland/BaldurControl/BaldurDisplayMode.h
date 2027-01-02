// SPDX-License-Identifier: BSD-2-Clause-Patent
// External-display-only ("Mac mini") mode controller for Lenovo Legion Tab
// Y700 Gen 5 (TB323FU / baldur) on macOS 27.3.
//
// Primary path (Route A, gated on M13.8+ kernel power decoupling via
// kern.baldur_display_recover_seq, independent _guardQueue recovery executor,
// and both SkyLight SLSConfigureDisplayEnabled + SLSGetDisplayList): logically
// disables the built-in display with session-only scope (kCGConfigureForSession)
// and cuts WLED backlight. Falls back to Route C2 (public session-scoped
// CGConfigureDisplayMirrorOfDisplay + WLED cutoff) on older kernels or failure.
//
// Protected by five-layer anti-lockout safeguards running on an independent
// high-priority serial GCD queue (_guardQueue) decoupled from the AppKit main
// thread: L1 session-only config, L2 monotonic 15s rollback deadline + panel +
// CG/workspace/signal hooks, L3 1s watchdog tracking the locked external target
// + kern.wuji_dp HPD + kern.baldur_display_recover_seq, L4 verified recovery +
// bounded backoff retry + continuous orphan scan, and L5 kernel failsafe.
#import <CoreGraphics/CoreGraphics.h>
#import <Foundation/Foundation.h>

NS_ASSUME_NONNULL_BEGIN

typedef NS_ENUM(NSInteger, BaldurDisplayModeState) {
    BaldurDisplayModeStateNormal = 0,
    BaldurDisplayModeStatePendingConfirm = 1,
    BaldurDisplayModeStateExternalOnly = 2,
    BaldurDisplayModeStateRecovering = 3,
};

typedef NS_ENUM(NSInteger, BaldurDisplayModeEngine) {
    BaldurDisplayModeEngineNone = 0,
    BaldurDisplayModeEngineSkyLight = 1,
    BaldurDisplayModeEngineMirrorFallback = 2,
};

typedef struct {
    BaldurDisplayModeState state;
    BaldurDisplayModeEngine engine;
    BOOL kernelDecoupled;
    BOOL buttonsRescueReady;
    BOOL skyLightAvailable;
    BOOL guardQueueReady;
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
    BOOL screenAsleep;
} BaldurDisplayModeSnapshot;

typedef void (^BaldurDisplayModeChangeBlock)(BaldurDisplayModeSnapshot snapshot,
                                             NSString * _Nullable notice,
                                             BOOL isError);

@interface BaldurDisplayMode : NSObject

+ (instancetype)sharedManager;

@property (nonatomic, copy, nullable) BaldurDisplayModeChangeBlock onStateChange;
@property (nonatomic, readonly) BaldurDisplayModeState state;
@property (nonatomic, readonly) BaldurDisplayModeEngine activeEngine;
@property (nonatomic, readonly) BOOL isExternalOnlyActive;
@property (nonatomic, readonly, nullable) dispatch_queue_t guardQueue;
@property (nonatomic, assign) BOOL preferExternalOnlyWhenConnected;

// Call once at application launch. Registers the display reconfiguration
// callback (dispatched directly to _guardQueue) and performs L4 crash/orphan
// recovery with verified completion and bounded backoff retry.
- (void)startMonitoringAndRecoverIfNeeded;

// Notifies the display watchdog of macOS screen sleep/wake transitions so pure
// Display Sleep does not falsely treat an inactive external display as unplug.
// On wake, immediately re-checks active mode health or retries pending recovery.
- (void)setScreenAsleep:(BOOL)asleep;

// Reads current displays, kern.wuji_dp HPD, M13.8 kernel decoupling probe, and mode state.
- (BaldurDisplayModeSnapshot)currentSnapshot;

// Enters external-only mode: prefers Route A (SkyLight logical disable) when
// M13.8 kernel decoupling, _guardQueue, and both SkyLight symbols are available,
// falling back to Route C2 (session-scoped mirror + WLED cutoff), pre-arming
// monotonic 15s timeout (when requireConfirm is YES) and 1s watchdog on
// _guardQueue before showing the panel.
- (BOOL)enableExternalOnlyModeWithConfirm:(BOOL)requireConfirm
                                    error:(NSString * _Nullable * _Nullable)errorOut;
- (BOOL)enableExternalOnlyModeWithError:(NSString * _Nullable * _Nullable)errorOut;

// Restores the built-in display topology and backlight on _guardQueue, verifies
// every step before removing /tmp state, and retries with bounded backoff on failure.
// Calling while already in Recovering triggers an immediate retry attempt.
- (void)restoreInternalDisplayWithReason:(NSString * _Nullable)reason;

// Synchronous restore path for applicationWillTerminate: and SIGTERM/SIGINT
// (safe to invoke directly from _guardQueue even when main queue is blocked).
// Preserves /tmp state file for L4 if recovery cannot be confirmed before exit.
- (void)restoreSynchronouslyForTerminationWithReason:(NSString * _Nullable)reason;

@end

NS_ASSUME_NONNULL_END
