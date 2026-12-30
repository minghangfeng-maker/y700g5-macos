// SPDX-License-Identifier: BSD-2-Clause-Patent
// BaldurControl: Native macOS 27.3 Menubar Control Center for Lenovo Legion Tab Y700 Gen 5 (TB323FU).
#import <AppKit/AppKit.h>
#import "BaldurPopoverController.h"
#import "BaldurTelemetry.h"

@interface BaldurControlApp : NSObject <NSApplicationDelegate, NSPopoverDelegate, BaldurPopoverDelegate>
@end

static BaldurControlApp *gAppDelegate = nil;

@implementation BaldurControlApp {
    NSStatusItem *_statusItem;
    NSPopover *_popover;
    BaldurPopoverController *_popoverController;
    NSMenu *_contextMenu;
    NSTimer *_pollTimer;
    dispatch_queue_t _telemetryQueue;
    BOOL _refreshInFlight;
    BOOL _refreshPending;
    BOOL _popoverOpen;
    BOOL _screenAsleep;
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
    [_contextMenu addItemWithTitle:@"打开控制中心" action:@selector(onMenuOpen:) keyEquivalent:@""];
    [_contextMenu addItemWithTitle:@"立即刷新" action:@selector(onMenuRefresh:) keyEquivalent:@""];
    [_contextMenu addItem:[NSMenuItem separatorItem]];
    [_contextMenu addItemWithTitle:@"退出 Baldur Control" action:@selector(onMenuQuit:) keyEquivalent:@"q"];
    for (NSMenuItem *item in _contextMenu.itemArray) {
        item.target = self;
    }

    NSNotificationCenter *ws = [NSWorkspace sharedWorkspace].notificationCenter;
    [ws addObserver:self selector:@selector(onScreenSleep:) name:NSWorkspaceScreensDidSleepNotification object:nil];
    [ws addObserver:self selector:@selector(onScreenWake:) name:NSWorkspaceScreensDidWakeNotification object:nil];

    [self refreshTelemetry];
    [self rescheduleTimer];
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
    [self rescheduleTimer];
}

- (void)onScreenWake:(NSNotification *)notification {
    (void)notification;
    _screenAsleep = NO;
    [self refreshTelemetry];
    [self rescheduleTimer];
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
