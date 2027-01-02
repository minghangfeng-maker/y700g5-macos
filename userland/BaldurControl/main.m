// SPDX-License-Identifier: BSD-2-Clause-Patent
// BaldurControl: Native macOS 27.3 Menubar Control Center for Lenovo Legion Tab Y700 Gen 5 (TB323FU).
#import <AppKit/AppKit.h>
#import "BaldurDisplayMode.h"
#import "BaldurPopoverController.h"
#import "BaldurPrivileged.h"
#import "BaldurTelemetry.h"
#include <signal.h>
#include <unistd.h>

@interface BaldurControlApp : NSObject <NSApplicationDelegate, NSPopoverDelegate, BaldurPopoverDelegate>
@end

static BaldurControlApp *gAppDelegate = nil;

@implementation BaldurControlApp {
    NSStatusItem *_statusItem;
    NSPopover *_popover;
    BaldurPopoverController *_popoverController;
    NSMenu *_contextMenu;
    NSMenuItem *_restoreDisplayMenuItem;
    NSTimer *_pollTimer;
    dispatch_queue_t _telemetryQueue;
    dispatch_source_t _sigTermSource;
    dispatch_source_t _sigIntSource;
    BOOL _refreshInFlight;
    BOOL _refreshPending;
    BOOL _popoverOpen;
    BOOL _screenAsleep;
    BOOL _didRestoreSavedSettings;
    NSString *_pendingRestoreNotice;
}

- (void)applicationDidFinishLaunching:(NSNotification *)notification {
    (void)notification;
    [NSApp setActivationPolicy:NSApplicationActivationPolicyAccessory];

    _telemetryQueue = dispatch_queue_create("org.baldur.control.telemetry", DISPATCH_QUEUE_SERIAL);

    _statusItem = [[NSStatusBar systemStatusBar] statusItemWithLength:NSVariableStatusItemLength];
    NSStatusBarButton *btn = _statusItem.button;
    btn.target = self;
    btn.action = @selector(onStatusBarClicked:);
    [btn sendActionOn:(NSEventMaskLeftMouseUp | NSEventMaskRightMouseUp)];
    btn.font = [NSFont monospacedDigitSystemFontOfSize:12.0 weight:NSFontWeightMedium];
    btn.title = @"⚡--%";

    _popoverController = [[BaldurPopoverController alloc] init];
    _popoverController.delegate = self;
    // Ensure view hierarchy is loaded before the first telemetry refresh (P2-2).
    (void)_popoverController.view;

    _popover = [[NSPopover alloc] init];
    _popover.contentViewController = _popoverController;
    _popover.behavior = NSPopoverBehaviorTransient;
    _popover.animates = YES;
    _popover.delegate = self;
    [self syncPopoverContentSize];

    _contextMenu = [[NSMenu alloc] initWithTitle:@"Baldur Control"];
    _contextMenu.autoenablesItems = NO;
    [_contextMenu addItemWithTitle:@"打开控制中心" action:@selector(onMenuOpen:) keyEquivalent:@""];
    [_contextMenu addItemWithTitle:@"立即刷新" action:@selector(onMenuRefresh:) keyEquivalent:@""];
    [_contextMenu addItem:[NSMenuItem separatorItem]];
    _restoreDisplayMenuItem = [[NSMenuItem alloc] initWithTitle:@"恢复平板内屏"
                                                         action:@selector(onMenuRestoreInternalDisplay:)
                                                  keyEquivalent:@""];
    _restoreDisplayMenuItem.enabled = NO;
    [_contextMenu addItem:_restoreDisplayMenuItem];
    [_contextMenu addItem:[NSMenuItem separatorItem]];
    [_contextMenu addItemWithTitle:@"退出 Baldur Control" action:@selector(onMenuQuit:) keyEquivalent:@"q"];
    for (NSMenuItem *item in _contextMenu.itemArray) {
        item.target = self;
    }

    __weak typeof(self) weakSelf = self;
    [BaldurDisplayMode sharedManager].onStateChange = ^(BaldurDisplayModeSnapshot snap,
                                                        NSString * _Nullable notice,
                                                        BOOL isError) {
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        strongSelf->_restoreDisplayMenuItem.enabled = (snap.state != BaldurDisplayModeStateNormal);
        [strongSelf->_popoverController refreshDisplayModeUI];
        if (notice.length > 0) {
            [strongSelf->_popoverController showDisplayModeNotice:notice isError:isError];
        }
        [strongSelf syncPopoverContentSize];
    };
    [[BaldurDisplayMode sharedManager] startMonitoringAndRecoverIfNeeded];
    _restoreDisplayMenuItem.enabled = [[BaldurDisplayMode sharedManager] isExternalOnlyActive];
    [self installTerminationSignalHandlers];

    NSNotificationCenter *ws = [NSWorkspace sharedWorkspace].notificationCenter;
    [ws addObserver:self selector:@selector(onScreenSleep:) name:NSWorkspaceScreensDidSleepNotification object:nil];
    [ws addObserver:self selector:@selector(onScreenWake:) name:NSWorkspaceScreensDidWakeNotification object:nil];
    [ws addObserver:self selector:@selector(onSystemWillSleep:) name:NSWorkspaceWillSleepNotification object:nil];
    [ws addObserver:self selector:@selector(onSessionDidResignActive:) name:NSWorkspaceSessionDidResignActiveNotification object:nil];

    [self refreshTelemetry];
    [self rescheduleTimer];
}

- (void)installTerminationSignalHandlers {
    signal(SIGTERM, SIG_IGN);
    signal(SIGINT, SIG_IGN);

    // P0-3 / P1-6: Execute signal recovery directly on _guardQueue so SIGTERM/SIGINT
    // restores the built-in display even if the AppKit main queue is stalled.
    dispatch_queue_t sigQueue = [BaldurDisplayMode sharedManager].guardQueue
        ?: dispatch_get_global_queue(QOS_CLASS_USER_INTERACTIVE, 0);

    _sigTermSource = dispatch_source_create(DISPATCH_SOURCE_TYPE_SIGNAL, (uintptr_t)SIGTERM, 0, sigQueue);
    if (_sigTermSource) {
        dispatch_source_set_event_handler(_sigTermSource, ^{
            [[BaldurDisplayMode sharedManager]
                restoreSynchronouslyForTerminationWithReason:@"收到 SIGTERM，已自动恢复平板内屏"];
            dispatch_async(dispatch_get_main_queue(), ^{
                [NSApp terminate:nil];
            });
            dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(2 * NSEC_PER_SEC)),
                           dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
                _exit(0);
            });
        });
        dispatch_resume(_sigTermSource);
    } else {
        signal(SIGTERM, SIG_DFL);
    }

    _sigIntSource = dispatch_source_create(DISPATCH_SOURCE_TYPE_SIGNAL, (uintptr_t)SIGINT, 0, sigQueue);
    if (_sigIntSource) {
        dispatch_source_set_event_handler(_sigIntSource, ^{
            [[BaldurDisplayMode sharedManager]
                restoreSynchronouslyForTerminationWithReason:@"收到 SIGINT，已自动恢复平板内屏"];
            dispatch_async(dispatch_get_main_queue(), ^{
                [NSApp terminate:nil];
            });
            dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(2 * NSEC_PER_SEC)),
                           dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
                _exit(0);
            });
        });
        dispatch_resume(_sigIntSource);
    } else {
        signal(SIGINT, SIG_DFL);
    }
}

- (void)applicationWillTerminate:(NSNotification *)notification {
    (void)notification;
    [[BaldurDisplayMode sharedManager]
        restoreSynchronouslyForTerminationWithReason:@"BaldurControl 退出，已自动恢复平板内屏"];
}

- (void)rescheduleTimer {
    [_pollTimer invalidate];
    _pollTimer = nil;
    if (_screenAsleep) return;
    NSTimeInterval interval = _popoverOpen ? 1.5 : 4.0;
    _pollTimer = [NSTimer scheduledTimerWithTimeInterval:interval
                                                  target:self
                                                selector:@selector(onPollTimer:)
                                                userInfo:nil
                                                 repeats:YES];
    _pollTimer.tolerance = interval * 0.25;
}

- (void)onPollTimer:(NSTimer *)timer {
    (void)timer;
    [self refreshTelemetry];
}

- (void)applyTelemetrySnapshot:(BaldurTelemetrySnapshot)snap {
    BaldurPopulateMainThreadTelemetry(&snap);
    NSStatusBarButton *btn = _statusItem.button;
    if (snap.valid) {
        NSString *prefix = @"";
        if (snap.bypassActive) prefix = @"🛡";
        else if (snap.charging) prefix = @"⚡";
        else if (snap.acOnline) prefix = @"🔌";
        else prefix = @"🔋";

        if (snap.acOnline && snap.usbPowerMw >= 1000) {
            btn.title = [NSString stringWithFormat:@"%@%d%% %.0fW",
                         prefix, snap.percent, (double)snap.usbPowerMw / 1000.0];
        } else {
            btn.title = [NSString stringWithFormat:@"%@%d%%", prefix, snap.percent];
        }
    } else {
        btn.title = @"Baldur";
    }
    [_popoverController updateWithSnapshot:snap];
    [self syncPopoverContentSize];

    if (!_didRestoreSavedSettings && snap.valid) {
        _didRestoreSavedSettings = YES;
        [self restoreSavedSettingsIfNeededWithSnapshot:snap];
    }
}

- (void)restoreSavedSettingsIfNeededWithSnapshot:(BaldurTelemetrySnapshot)snap {
    NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];

    BOOL hasLimit = [ud boolForKey:kBaldurDefaultsHasSavedChargeLimit];
    int savedLimit = (int)[ud integerForKey:kBaldurDefaultsSavedChargeLimit];
    BOOL validLimit = (savedLimit == 0 || (savedLimit >= 50 && savedLimit <= 100));
    BOOL limitMatchesCurrent = (savedLimit == snap.chargeLimit) ||
                               (savedLimit == 0 && snap.chargeLimit == 100);
    BOOL needLimit = hasLimit && validLimit && snap.kernelBattSupported && !limitMatchesCurrent;

    BOOL hasBypass = [ud boolForKey:kBaldurDefaultsHasSavedBypassCharge];
    BOOL savedBypass = [ud boolForKey:kBaldurDefaultsSavedBypassCharge];
    BOOL needBypass = hasBypass && snap.kernelBattSupported &&
                      (!savedBypass || snap.percent > 20) &&
                      (savedBypass != snap.bypassRequested);

    BOOL hasProfile = [ud boolForKey:kBaldurDefaultsHasSavedPowerProfile];
    int savedProfile = (int)[ud integerForKey:kBaldurDefaultsSavedPowerProfile];
    BOOL validProfile = (savedProfile >= 0 && savedProfile <= 2);
    BOOL needProfile = hasProfile && validProfile &&
                       snap.powerProfileValid && snap.cpuReady &&
                       (savedProfile != snap.powerProfile);

    __block NSInteger remaining = (needLimit ? 1 : 0) + (needBypass ? 1 : 0) + (needProfile ? 1 : 0);
    if (remaining == 0) {
        return;
    }

    __block BOOL anySucceeded = NO;
    __block BOOL anyFailed = NO;
    __weak typeof(self) weakSelf = self;
    BaldurActionCompletion onOneDone = ^(BOOL success, NSString * _Nullable err) {
        (void)err;
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        if (success) {
            anySucceeded = YES;
        } else {
            anyFailed = YES;
        }
        remaining--;
        if (remaining == 0) {
            if (anyFailed) {
                NSString *hint = @"已记住上次设置，运行 install.sh --install-sudoers 可开机自动静默恢复";
                strongSelf->_pendingRestoreNotice = hint;
                if (strongSelf->_popover.isShown) {
                    [strongSelf->_popoverController showDisplayModeNotice:hint isError:NO];
                    [strongSelf syncPopoverContentSize];
                    strongSelf->_pendingRestoreNotice = nil;
                }
            }
            if (anySucceeded) {
                [strongSelf refreshTelemetry];
            }
        }
    };

    if (needLimit) {
        BaldurSetChargeLimitNonInteractiveAsync(savedLimit, onOneDone);
    }
    if (needBypass) {
        BaldurSetBypassChargeNonInteractiveAsync(savedBypass, onOneDone);
    }
    if (needProfile) {
        BaldurSetPowerProfileNonInteractiveAsync(savedProfile, onOneDone);
    }
}

- (void)syncPopoverContentSize {
    NSSize pref = _popoverController.preferredContentSize;
    if (pref.width > 0.0 && pref.height > 0.0) {
        _popover.contentSize = pref;
    }
}

- (void)refreshTelemetry {
    if (_refreshInFlight) {
        _refreshPending = YES;
        return;
    }
    _refreshInFlight = YES;
    __weak typeof(self) weakSelf = self;
    dispatch_async(_telemetryQueue, ^{
        BaldurTelemetrySnapshot snap = BaldurReadTelemetry();
        dispatch_async(dispatch_get_main_queue(), ^{
            typeof(self) strongSelf = weakSelf;
            if (!strongSelf) return;
            [strongSelf applyTelemetrySnapshot:snap];
            strongSelf->_refreshInFlight = NO;
            if (strongSelf->_refreshPending) {
                strongSelf->_refreshPending = NO;
                [strongSelf refreshTelemetry];
            }
        });
    });
}

- (void)togglePopover {
    if (_popover.isShown) {
        [_popover performClose:nil];
        return;
    }
    NSStatusBarButton *btn = _statusItem.button;
    if (!btn) return;
    _popoverOpen = YES;
    [self refreshTelemetry];
    if (_pendingRestoreNotice.length > 0) {
        [_popoverController showDisplayModeNotice:_pendingRestoreNotice isError:NO];
        _pendingRestoreNotice = nil;
    }
    [self syncPopoverContentSize];
    [_popover showRelativeToRect:btn.bounds ofView:btn preferredEdge:NSRectEdgeMinY];
    [NSApp activate];
    [self rescheduleTimer];
}

- (void)onStatusBarClicked:(id)sender {
    (void)sender;
    NSEvent *ev = NSApp.currentEvent;
    if (ev && (ev.type == NSEventTypeRightMouseUp || (ev.modifierFlags & NSEventModifierFlagControl))) {
        if (_popover.isShown) [_popover performClose:nil];
        _restoreDisplayMenuItem.enabled = [[BaldurDisplayMode sharedManager] isExternalOnlyActive];
        NSStatusBarButton *btn = _statusItem.button;
        if (btn) {
            [_contextMenu popUpMenuPositioningItem:nil
                                        atLocation:NSMakePoint(0.0, btn.bounds.size.height)
                                            inView:btn];
        }
        return;
    }
    [self togglePopover];
}

- (void)popoverDidClose:(NSNotification *)notification {
    (void)notification;
    _popoverOpen = NO;
    [self rescheduleTimer];
}

- (void)onScreenSleep:(NSNotification *)notification {
    (void)notification;
    _screenAsleep = YES;
    [[BaldurDisplayMode sharedManager] setScreenAsleep:YES];
    [self rescheduleTimer];
}

- (void)onScreenWake:(NSNotification *)notification {
    (void)notification;
    _screenAsleep = NO;
    [[BaldurDisplayMode sharedManager] setScreenAsleep:NO];
    [self refreshTelemetry];
    [self rescheduleTimer];
}

- (void)onSystemWillSleep:(NSNotification *)notification {
    (void)notification;
    [[BaldurDisplayMode sharedManager] restoreInternalDisplayWithReason:@"系统即将休眠，已自动恢复平板内屏"];
}

- (void)onSessionDidResignActive:(NSNotification *)notification {
    (void)notification;
    [[BaldurDisplayMode sharedManager] restoreInternalDisplayWithReason:@"用户会话切出，已自动恢复平板内屏"];
}

- (void)popoverDidRequestRefresh {
    [self refreshTelemetry];
}

- (void)popoverDidRequestQuit {
    [NSApp terminate:nil];
}

- (void)popoverContentSizeDidChange:(NSSize)size {
    if (size.width > 0.0 && size.height > 0.0) {
        _popover.contentSize = size;
    }
}

- (void)onMenuOpen:(id)sender {
    (void)sender;
    [self togglePopover];
}

- (void)onMenuRefresh:(id)sender {
    (void)sender;
    [self refreshTelemetry];
}

- (void)onMenuRestoreInternalDisplay:(id)sender {
    (void)sender;
    [BaldurDisplayMode sharedManager].preferExternalOnlyWhenConnected = NO;
    [[BaldurDisplayMode sharedManager] restoreInternalDisplayWithReason:@"已通过托盘菜单恢复平板内屏"];
}

- (void)onMenuQuit:(id)sender {
    (void)sender;
    [NSApp terminate:nil];
}

@end

int main(int argc, const char *argv[]) {
    (void)argc;
    (void)argv;
    @autoreleasepool {
        NSApplication *app = [NSApplication sharedApplication];
        gAppDelegate = [[BaldurControlApp alloc] init];
        app.delegate = gAppDelegate;
        [app run];
        gAppDelegate = nil;
    }
    return 0;
}
