// SPDX-License-Identifier: BSD-2-Clause-Patent
#import "BaldurPopoverController.h"
#import "BaldurDisplayMode.h"
#import "BaldurPrivileged.h"
#include <math.h>
#include <string.h>

static const int kLimitPresets[4] = { 0, 60, 80, 90 };

NSString *const kBaldurDefaultsSavedBypassCharge = @"BaldurSavedBypassCharge";
NSString *const kBaldurDefaultsHasSavedBypassCharge = @"BaldurHasSavedBypassCharge";
NSString *const kBaldurDefaultsSavedChargeLimit = @"BaldurSavedChargeLimit";
NSString *const kBaldurDefaultsHasSavedChargeLimit = @"BaldurHasSavedChargeLimit";
NSString *const kBaldurDefaultsSavedPowerProfile = @"BaldurSavedPowerProfile";
NSString *const kBaldurDefaultsHasSavedPowerProfile = @"BaldurHasSavedPowerProfile";

@implementation BaldurPopoverController {
    BaldurTelemetrySnapshot _snap;
    BOOL _busy;
    BOOL _updatingControls;

    NSTextField *_percentLabel;
    NSTextField *_stateBadge;
    NSTextField *_powerLineLabel;
    NSTextField *_detailLineLabel;
    NSTextField *_cpuLineLabel;

    NSSwitch *_bypassSwitch;
    NSTextField *_bypassSubLabel;
    NSTextField *_limitTitleLabel;
    NSSegmentedControl *_limitControl;
    NSTextField *_perfTitleLabel;
    NSSegmentedControl *_profileControl;

    NSTextField *_extDisplayStatusLabel;
    NSSwitch *_extOnlySwitch;
    NSTextField *_extOnlySubLabel;

    NSButton *_keyboardButton;
    NSButton *_switchAndroidButton;
    NSTextField *_sdamStatusLabel;
    NSTextField *_statusMessageLabel;
}

static NSView *makeCardView(NSView *content) {
    NSBox *box = [[NSBox alloc] initWithFrame:NSZeroRect];
    box.boxType = NSBoxCustom;
    box.titlePosition = NSNoTitle;
    box.cornerRadius = 10.0;
    box.borderWidth = 0.5;
    box.borderColor = [NSColor separatorColor];
    box.fillColor = [[NSColor controlBackgroundColor] colorWithAlphaComponent:0.55];
    box.contentViewMargins = NSZeroSize;
    box.translatesAutoresizingMaskIntoConstraints = NO;

    [content setContentCompressionResistancePriority:NSLayoutPriorityRequired
                                      forOrientation:NSLayoutConstraintOrientationVertical];
    [box setContentHuggingPriority:NSLayoutPriorityRequired
                    forOrientation:NSLayoutConstraintOrientationVertical];
    [box setContentCompressionResistancePriority:NSLayoutPriorityRequired
                                  forOrientation:NSLayoutConstraintOrientationVertical];

    NSView *container = box.contentView;
    [container addSubview:content];
    [NSLayoutConstraint activateConstraints:@[
        [content.topAnchor constraintEqualToAnchor:container.topAnchor constant:8.0],
        [content.bottomAnchor constraintEqualToAnchor:container.bottomAnchor constant:-8.0],
        [content.leadingAnchor constraintEqualToAnchor:container.leadingAnchor constant:10.0],
        [content.trailingAnchor constraintEqualToAnchor:container.trailingAnchor constant:-10.0],
    ]];
    return box;
}

static NSTextField *makeLabel(NSString *text, CGFloat size, NSFontWeight weight, NSColor *color) {
    NSTextField *lbl = [NSTextField labelWithString:text];
    lbl.font = [NSFont systemFontOfSize:size weight:weight];
    lbl.textColor = color;
    lbl.lineBreakMode = NSLineBreakByTruncatingTail;
    lbl.translatesAutoresizingMaskIntoConstraints = NO;
    return lbl;
}

static NSStackView *makeVStack(CGFloat spacing) {
    NSStackView *st = [[NSStackView alloc] initWithFrame:NSZeroRect];
    st.orientation = NSUserInterfaceLayoutOrientationVertical;
    st.alignment = NSLayoutAttributeLeading;
    st.spacing = spacing;
    st.translatesAutoresizingMaskIntoConstraints = NO;
    return st;
}

static NSStackView *makeHStack(CGFloat spacing) {
    NSStackView *st = [[NSStackView alloc] initWithFrame:NSZeroRect];
    st.orientation = NSUserInterfaceLayoutOrientationHorizontal;
    st.alignment = NSLayoutAttributeCenterY;
    st.spacing = spacing;
    st.translatesAutoresizingMaskIntoConstraints = NO;
    return st;
}

- (void)loadView {
    NSVisualEffectView *root = [[NSVisualEffectView alloc] initWithFrame:NSMakeRect(0, 0, 336, 460)];
    root.material = NSVisualEffectMaterialPopover;
    root.blendingMode = NSVisualEffectBlendingModeBehindWindow;
    root.state = NSVisualEffectStateActive;

    NSStackView *mainStack = makeVStack(10.0);
    mainStack.distribution = NSStackViewDistributionFill;
    mainStack.detachesHiddenViews = YES;
    mainStack.edgeInsets = NSEdgeInsetsMake(12.0, 12.0, 10.0, 12.0);
    [root addSubview:mainStack];
    [NSLayoutConstraint activateConstraints:@[
        [mainStack.topAnchor constraintEqualToAnchor:root.topAnchor],
        [mainStack.leadingAnchor constraintEqualToAnchor:root.leadingAnchor],
        [mainStack.trailingAnchor constraintEqualToAnchor:root.trailingAnchor],
        [mainStack.bottomAnchor constraintEqualToAnchor:root.bottomAnchor],
        [mainStack.widthAnchor constraintEqualToConstant:336.0],
    ]];

    // ---- 1. Header & Battery Telemetry Card ----
    NSStackView *battCardStack = makeVStack(4.0);
    NSStackView *headerRow = makeHStack(6.0);
    NSTextField *titleLabel = makeLabel(@"Baldur Control", 13.0, NSFontWeightSemibold, [NSColor labelColor]);
    _stateBadge = makeLabel(@"检测中", 11.0, NSFontWeightMedium, [NSColor secondaryLabelColor]);
    _percentLabel = makeLabel(@"--%", 20.0, NSFontWeightBold, [NSColor labelColor]);
    _percentLabel.font = [NSFont monospacedDigitSystemFontOfSize:20.0 weight:NSFontWeightBold];
    [_percentLabel setContentCompressionResistancePriority:NSLayoutPriorityRequired
                                            forOrientation:NSLayoutConstraintOrientationHorizontal];
    NSView *spacer1 = [[NSView alloc] initWithFrame:NSZeroRect];
    spacer1.translatesAutoresizingMaskIntoConstraints = NO;
    [spacer1 setContentHuggingPriority:NSLayoutPriorityDefaultLow forOrientation:NSLayoutConstraintOrientationHorizontal];
    [headerRow addArrangedSubview:titleLabel];
    [headerRow addArrangedSubview:_stateBadge];
    [headerRow addArrangedSubview:spacer1];
    [headerRow addArrangedSubview:_percentLabel];

    _powerLineLabel = makeLabel(@"电源: --", 12.0, NSFontWeightRegular, [NSColor labelColor]);
    _detailLineLabel = makeLabel(@"电池温度: --  ·  电流: --", 11.0, NSFontWeightRegular, [NSColor secondaryLabelColor]);
    _cpuLineLabel = makeLabel(@"SoC: --", 11.0, NSFontWeightRegular, [NSColor secondaryLabelColor]);

    [battCardStack addArrangedSubview:headerRow];
    [battCardStack addArrangedSubview:_powerLineLabel];
    [battCardStack addArrangedSubview:_detailLineLabel];
    [battCardStack addArrangedSubview:_cpuLineLabel];
    [headerRow.widthAnchor constraintEqualToAnchor:battCardStack.widthAnchor].active = YES;

    NSView *battCard = makeCardView(battCardStack);
    [mainStack addArrangedSubview:battCard];
    [battCard.widthAnchor constraintEqualToAnchor:mainStack.widthAnchor constant:-24.0].active = YES;

    // ---- 2. Bypass Charging & Charge Limit Card ----
    NSStackView *chargeStack = makeVStack(8.0);

    NSStackView *bypassRow = makeHStack(8.0);
    NSStackView *bypassTextStack = makeVStack(1.0);
    [bypassTextStack setContentCompressionResistancePriority:NSLayoutPriorityDefaultLow
                                              forOrientation:NSLayoutConstraintOrientationHorizontal];
    NSTextField *bypassTitle = makeLabel(@"旁路限流供电（维持 PD）", 12.5, NSFontWeightMedium, [NSColor labelColor]);
    _bypassSubLabel = makeLabel(@"插电且电量 > 20% 时生效，拔线/重启自动恢复", 10.5, NSFontWeightRegular, [NSColor secondaryLabelColor]);
    [bypassTextStack addArrangedSubview:bypassTitle];
    [bypassTextStack addArrangedSubview:_bypassSubLabel];

    _bypassSwitch = [[NSSwitch alloc] initWithFrame:NSZeroRect];
    _bypassSwitch.controlSize = NSControlSizeSmall;
    _bypassSwitch.target = self;
    _bypassSwitch.action = @selector(onBypassToggled:);
    _bypassSwitch.translatesAutoresizingMaskIntoConstraints = NO;
    [_bypassSwitch setContentHuggingPriority:NSLayoutPriorityRequired
                              forOrientation:NSLayoutConstraintOrientationHorizontal];
    [_bypassSwitch setContentCompressionResistancePriority:NSLayoutPriorityRequired
                                            forOrientation:NSLayoutConstraintOrientationHorizontal];
    NSView *spacer2 = [[NSView alloc] initWithFrame:NSZeroRect];
    spacer2.translatesAutoresizingMaskIntoConstraints = NO;
    [spacer2 setContentHuggingPriority:NSLayoutPriorityDefaultLow forOrientation:NSLayoutConstraintOrientationHorizontal];
    [bypassRow addArrangedSubview:bypassTextStack];
    [bypassRow addArrangedSubview:spacer2];
    [bypassRow addArrangedSubview:_bypassSwitch];

    _limitTitleLabel = makeLabel(@"充电上限", 12.0, NSFontWeightMedium, [NSColor labelColor]);
    _limitControl = [NSSegmentedControl segmentedControlWithLabels:@[@"关闭", @"60%", @"80%", @"90%"]
                                                      trackingMode:NSSegmentSwitchTrackingSelectOne
                                                            target:self
                                                            action:@selector(onLimitChanged:)];
    _limitControl.segmentStyle = NSSegmentStyleRounded;
    _limitControl.translatesAutoresizingMaskIntoConstraints = NO;

    [chargeStack addArrangedSubview:bypassRow];
    [chargeStack addArrangedSubview:_limitTitleLabel];
    [chargeStack addArrangedSubview:_limitControl];
    [bypassRow.widthAnchor constraintEqualToAnchor:chargeStack.widthAnchor].active = YES;
    [_limitControl.widthAnchor constraintEqualToAnchor:chargeStack.widthAnchor].active = YES;

    NSView *chargeCard = makeCardView(chargeStack);
    [mainStack addArrangedSubview:chargeCard];
    [chargeCard.widthAnchor constraintEqualToAnchor:mainStack.widthAnchor constant:-24.0].active = YES;

    // ---- 3. Performance Profile Card ----
    NSStackView *perfStack = makeVStack(6.0);
    _perfTitleLabel = makeLabel(@"性能模式", 12.0, NSFontWeightMedium, [NSColor labelColor]);
    _profileControl = [NSSegmentedControl segmentedControlWithLabels:@[@"均衡", @"性能(外置散热)", @"省电"]
                                                        trackingMode:NSSegmentSwitchTrackingSelectOne
                                                              target:self
                                                              action:@selector(onProfileChanged:)];
    _profileControl.segmentStyle = NSSegmentStyleRounded;
    _profileControl.translatesAutoresizingMaskIntoConstraints = NO;
    [perfStack addArrangedSubview:_perfTitleLabel];
    [perfStack addArrangedSubview:_profileControl];
    [_profileControl.widthAnchor constraintEqualToAnchor:perfStack.widthAnchor].active = YES;

    NSView *perfCard = makeCardView(perfStack);
    [mainStack addArrangedSubview:perfCard];
    [perfCard.widthAnchor constraintEqualToAnchor:mainStack.widthAnchor constant:-24.0].active = YES;

    // ---- 4. External Display (Mac mini Mode, Route A + Route C2 Fallback) Card ----
    NSStackView *extStack = makeVStack(6.0);
    NSTextField *extCardTitle = makeLabel(@"外接显示（小主机模式）", 12.0, NSFontWeightMedium, [NSColor labelColor]);
    _extDisplayStatusLabel = makeLabel(@"检测外接显示器...", 11.0, NSFontWeightRegular, [NSColor secondaryLabelColor]);

    NSStackView *extSwitchRow = makeHStack(8.0);
    NSStackView *extTextStack = makeVStack(1.0);
    [extTextStack setContentCompressionResistancePriority:NSLayoutPriorityDefaultLow
                                           forOrientation:NSLayoutConstraintOrientationHorizontal];
    NSTextField *extToggleTitle = makeLabel(@"仅在显示器 2 显示（关闭平板内屏）", 12.0, NSFontWeightMedium, [NSColor labelColor]);
    _extOnlySubLabel = makeLabel(@"接入外接显示器后可开启，拔线自动亮回", 10.5, NSFontWeightRegular, [NSColor secondaryLabelColor]);
    _extOnlySubLabel.usesSingleLineMode = NO;
    _extOnlySubLabel.maximumNumberOfLines = 0;
    _extOnlySubLabel.lineBreakMode = NSLineBreakByWordWrapping;
    _extOnlySubLabel.preferredMaxLayoutWidth = 236.0;
    [extTextStack addArrangedSubview:extToggleTitle];
    [extTextStack addArrangedSubview:_extOnlySubLabel];

    _extOnlySwitch = [[NSSwitch alloc] initWithFrame:NSZeroRect];
    _extOnlySwitch.controlSize = NSControlSizeSmall;
    _extOnlySwitch.target = self;
    _extOnlySwitch.action = @selector(onExtOnlyToggled:);
    _extOnlySwitch.translatesAutoresizingMaskIntoConstraints = NO;
    [_extOnlySwitch setContentHuggingPriority:NSLayoutPriorityRequired
                               forOrientation:NSLayoutConstraintOrientationHorizontal];
    [_extOnlySwitch setContentCompressionResistancePriority:NSLayoutPriorityRequired
                                             forOrientation:NSLayoutConstraintOrientationHorizontal];
    NSView *spacerExt = [[NSView alloc] initWithFrame:NSZeroRect];
    spacerExt.translatesAutoresizingMaskIntoConstraints = NO;
    [spacerExt setContentHuggingPriority:NSLayoutPriorityDefaultLow
                          forOrientation:NSLayoutConstraintOrientationHorizontal];
    [extSwitchRow addArrangedSubview:extTextStack];
    [extSwitchRow addArrangedSubview:spacerExt];
    [extSwitchRow addArrangedSubview:_extOnlySwitch];

    [extStack addArrangedSubview:extCardTitle];
    [extStack addArrangedSubview:_extDisplayStatusLabel];
    [extStack addArrangedSubview:extSwitchRow];
    [extSwitchRow.widthAnchor constraintEqualToAnchor:extStack.widthAnchor].active = YES;

    NSView *extCard = makeCardView(extStack);
    [mainStack addArrangedSubview:extCard];
    [extCard.widthAnchor constraintEqualToAnchor:mainStack.widthAnchor constant:-24.0].active = YES;

    // ---- 5. System Actions Card (Safe PMIC SDAM one-shot switch, zero boot_a writes) ----
    NSStackView *actionsStack = makeVStack(6.0);
    _keyboardButton = [NSButton buttonWithTitle:@"切换触控键盘" target:self action:@selector(onToggleKeyboard:)];
    _keyboardButton.bezelStyle = NSBezelStylePush;
    _keyboardButton.translatesAutoresizingMaskIntoConstraints = NO;

    _switchAndroidButton = [NSButton buttonWithTitle:@"Switch to Android (PMIC SDAM)"
                                              target:self
                                              action:@selector(onSwitchToAndroid:)];
    _switchAndroidButton.bezelStyle = NSBezelStylePush;
    _switchAndroidButton.translatesAutoresizingMaskIntoConstraints = NO;

    _sdamStatusLabel = makeLabel(@"检测 PMIC SDAM 切换支持...",
                                 10.5, NSFontWeightRegular, [NSColor secondaryLabelColor]);
    _sdamStatusLabel.usesSingleLineMode = NO;
    _sdamStatusLabel.maximumNumberOfLines = 0;
    _sdamStatusLabel.lineBreakMode = NSLineBreakByWordWrapping;
    _sdamStatusLabel.preferredMaxLayoutWidth = 292.0;

    [actionsStack addArrangedSubview:_keyboardButton];
    [actionsStack addArrangedSubview:_switchAndroidButton];
    [actionsStack addArrangedSubview:_sdamStatusLabel];
    [_keyboardButton.widthAnchor constraintEqualToAnchor:actionsStack.widthAnchor].active = YES;
    [_switchAndroidButton.widthAnchor constraintEqualToAnchor:actionsStack.widthAnchor].active = YES;
    [_sdamStatusLabel.widthAnchor constraintEqualToAnchor:actionsStack.widthAnchor].active = YES;

    NSView *actionsCard = makeCardView(actionsStack);
    [mainStack addArrangedSubview:actionsCard];
    [actionsCard.widthAnchor constraintEqualToAnchor:mainStack.widthAnchor constant:-24.0].active = YES;

    // ---- 5. Status & Footer ----
    _statusMessageLabel = makeLabel(@"", 11.0, NSFontWeightRegular, [NSColor systemOrangeColor]);
    _statusMessageLabel.usesSingleLineMode = NO;
    _statusMessageLabel.maximumNumberOfLines = 0;
    _statusMessageLabel.lineBreakMode = NSLineBreakByWordWrapping;
    _statusMessageLabel.preferredMaxLayoutWidth = 312.0;
    _statusMessageLabel.hidden = YES;
    [mainStack addArrangedSubview:_statusMessageLabel];

    NSStackView *footerRow = makeHStack(8.0);
    NSButton *refreshBtn = [NSButton buttonWithTitle:@"刷新" target:self action:@selector(onRefresh:)];
    refreshBtn.bezelStyle = NSBezelStyleAccessoryBar;
    refreshBtn.controlSize = NSControlSizeSmall;
    NSButton *quitBtn = [NSButton buttonWithTitle:@"退出" target:self action:@selector(onQuit:)];
    quitBtn.bezelStyle = NSBezelStyleAccessoryBar;
    quitBtn.controlSize = NSControlSizeSmall;
    NSView *spacer3 = [[NSView alloc] initWithFrame:NSZeroRect];
    spacer3.translatesAutoresizingMaskIntoConstraints = NO;
    [spacer3 setContentHuggingPriority:NSLayoutPriorityDefaultLow forOrientation:NSLayoutConstraintOrientationHorizontal];
    [footerRow addArrangedSubview:refreshBtn];
    [footerRow addArrangedSubview:spacer3];
    [footerRow addArrangedSubview:quitBtn];
    [mainStack addArrangedSubview:footerRow];
    [footerRow.widthAnchor constraintEqualToAnchor:mainStack.widthAnchor constant:-24.0].active = YES;

    self.view = root;
    [self refreshDisplayModeUI];
    [self updatePreferredContentSize];
}

- (void)viewWillAppear {
    [super viewWillAppear];
    [self refreshDisplayModeUI];
    [self updatePreferredContentSize];
}

- (void)updatePreferredContentSize {
    if (!self.isViewLoaded) return;
    [self.view layoutSubtreeIfNeeded];
    NSSize fit = self.view.fittingSize;
    CGFloat height = fmin(fmax(ceil(fit.height), 420.0), 760.0);
    NSSize next = NSMakeSize(336.0, height);
    if (fabs(self.preferredContentSize.width - next.width) > 0.5 ||
        fabs(self.preferredContentSize.height - next.height) > 0.5) {
        self.preferredContentSize = next;
        [self.delegate popoverContentSizeDidChange:next];
    }
}

- (void)showDisplayModeNotice:(NSString *)message isError:(BOOL)isError {
    if (!self.isViewLoaded) return;
    [self showMessage:message isError:isError];
}

- (void)refreshDisplayModeUI {
    if (!self.isViewLoaded) return;
    BaldurDisplayModeSnapshot ds = [[BaldurDisplayMode sharedManager] currentSnapshot];
    BOOL prevUpdating = _updatingControls;
    _updatingControls = YES;

    if (ds.hasExternalDisplay) {
        if (ds.externalWidth > 0 && ds.externalHeight > 0) {
            _extDisplayStatusLabel.stringValue = [NSString stringWithFormat:@"外接显示器在线（%zu×%zu）",
                                                  ds.externalWidth, ds.externalHeight];
        } else {
            _extDisplayStatusLabel.stringValue = @"外接显示器在线";
        }
        _extDisplayStatusLabel.textColor = [NSColor systemGreenColor];
    } else {
        _extDisplayStatusLabel.stringValue = @"未检测到外接显示器";
        _extDisplayStatusLabel.textColor = [NSColor secondaryLabelColor];
    }

    if (ds.state == BaldurDisplayModeStateRecovering) {
        _extOnlySwitch.state = NSControlStateValueOff;
        _extOnlySwitch.enabled = !_busy;
        _extOnlySubLabel.stringValue = @"正在恢复平板内屏并复核状态，可从托盘菜单点击「恢复平板内屏」立即重试";
    } else if (ds.state == BaldurDisplayModeStatePendingConfirm) {
        _extOnlySwitch.state = NSControlStateValueOn;
        _extOnlySwitch.enabled = !_busy;
        if (ds.engine == BaldurDisplayModeEngineSkyLight) {
            _extOnlySubLabel.stringValue = [NSString stringWithFormat:
                @"已请求逻辑关闭平板内屏与背光 · 等待确认（%d 秒）",
                ds.confirmSecondsRemaining];
        } else {
            _extOnlySubLabel.stringValue = [NSString stringWithFormat:
                @"已请求镜像熄屏兼容模式 · 等待确认（%d 秒）",
                ds.confirmSecondsRemaining];
        }
    } else if (ds.state == BaldurDisplayModeStateExternalOnly) {
        _extOnlySwitch.state = NSControlStateValueOn;
        _extOnlySwitch.enabled = !_busy;
        if (ds.engine == BaldurDisplayModeEngineSkyLight) {
            _extOnlySubLabel.stringValue = @"已请求逻辑关闭平板内屏与背光（自动触控静音受内核设置控制）";
        } else {
            _extOnlySubLabel.stringValue = @"已请求镜像熄屏兼容模式与背光关闭（拔线自动恢复）";
        }
    } else {
        _extOnlySwitch.state = NSControlStateValueOff;
        BOOL dpBlocks = (ds.dpSysctlAvailable && !ds.dpHpdHigh);
        BOOL canEnable = (ds.hasBuiltinDisplay && ds.hasExternalDisplay &&
                          ds.displayServicesAvailable && !dpBlocks);
        BOOL preferExtOnly = [BaldurDisplayMode sharedManager].preferExternalOnlyWhenConnected;
        _extOnlySwitch.enabled = !_busy && canEnable;
        if (!ds.displayServicesAvailable) {
            _extOnlySubLabel.stringValue = @"DisplayServices 背光接口不可用";
        } else if (!ds.hasExternalDisplay) {
            _extOnlySubLabel.stringValue = preferExtOnly
                ? @"已记忆：接入外接显示器时自动仅外屏，拔线自动恢复"
                : @"接入外接显示器后可开启，拔线自动亮回";
        } else if (dpBlocks) {
            _extOnlySubLabel.stringValue = preferExtOnly
                ? @"已记忆仅外屏偏好 · 外接 DP 链路无效或 HPD 为 0，暂不可开启"
                : @"外接 DP 链路无效或 HPD 为 0，暂不可开启";
        } else if (ds.kernelDecoupled && ds.buttonsRescueReady && ds.skyLightAvailable && ds.guardQueueReady) {
            _extOnlySubLabel.stringValue = preferExtOnly
                ? @"已记忆仅外屏偏好 · 请求逻辑关闭平板内屏并关闭背光，拔线自动恢复"
                : @"请求逻辑关闭平板内屏并关闭背光，拔线、超时或重启自动恢复";
        } else {
            _extOnlySubLabel.stringValue = preferExtOnly
                ? @"已记忆仅外屏偏好 · 请求镜像熄屏兼容模式并关闭背光，拔线自动恢复"
                : @"请求镜像熄屏兼容模式并关闭背光，拔线、超时或重启自动恢复";
        }
    }

    _updatingControls = prevUpdating;
    [self updatePreferredContentSize];
}

- (void)showMessage:(NSString *)msg isError:(BOOL)isError {
    if (msg.length == 0) {
        _statusMessageLabel.hidden = YES;
        _statusMessageLabel.stringValue = @"";
        [self updatePreferredContentSize];
        return;
    }
    _statusMessageLabel.textColor = isError ? [NSColor systemRedColor] : [NSColor secondaryLabelColor];
    _statusMessageLabel.stringValue = msg;
    _statusMessageLabel.hidden = NO;
    [self updatePreferredContentSize];
}

- (void)setBusy:(BOOL)busy message:(NSString *)msg {
    _busy = busy;
    _bypassSwitch.enabled = !busy && _snap.kernelBattSupported;
    _limitControl.enabled = !busy && _snap.kernelBattSupported;
    _profileControl.enabled = !busy && _snap.powerProfileValid && _snap.cpuReady;
    _switchAndroidButton.enabled = !busy && _snap.sdamSupported;
    BaldurDisplayModeSnapshot ds = [[BaldurDisplayMode sharedManager] currentSnapshot];
    BOOL dpBlocks = (ds.dpSysctlAvailable && !ds.dpHpdHigh);
    BOOL canExtToggle = (ds.state != BaldurDisplayModeStateNormal) ||
                        (ds.hasBuiltinDisplay && ds.hasExternalDisplay &&
                         ds.displayServicesAvailable && !dpBlocks);
    _extOnlySwitch.enabled = !busy && canExtToggle;
    if (msg.length > 0) {
        [self showMessage:msg isError:NO];
    }
}

- (NSString *)stateDisplayText:(const BaldurTelemetrySnapshot *)s {
    if (!s->valid) return @"离线";
    if (strcmp(s->bypassState, "curr_limit") == 0) return @"限流待机 (~100mA)";
    if (strcmp(s->bypassState, "at_limit") == 0) {
        if (s->chargeLimit >= 50 && s->chargeLimit < 100) {
            return [NSString stringWithFormat:@"已达上限 %d%%", s->chargeLimit];
        }
        return @"已达上限";
    }
    if (strcmp(s->bypassState, "pending") == 0 && s->acOnline) return @"等待确认...";
    if (strcmp(s->bypassState, "failed") == 0 && s->acOnline) return @"限流重试中";
    if (strcmp(s->state, "limit") == 0) {
        if (s->chargeLimit >= 50 && s->chargeLimit < 100) {
            return [NSString stringWithFormat:@"已达上限 %d%%", s->chargeLimit];
        }
        return @"已达上限";
    }
    if (strcmp(s->state, "full") == 0 || s->fullyCharged) return @"已充满";
    if (strcmp(s->state, "charging") == 0 || s->charging) return @"充电中";
    if (s->acOnline) return @"已插电";
    return @"电池供电";
}

- (NSColor *)stateBadgeColor:(const BaldurTelemetrySnapshot *)s {
    if (!s->valid) return [NSColor secondaryLabelColor];
    if (strcmp(s->bypassState, "curr_limit") == 0) return [NSColor systemGreenColor];
    if (strcmp(s->bypassState, "at_limit") == 0 || strcmp(s->state, "limit") == 0) return [NSColor systemTealColor];
    if (strcmp(s->bypassState, "pending") == 0 && s->acOnline) return [NSColor systemOrangeColor];
    if (strcmp(s->bypassState, "failed") == 0 && s->acOnline) return [NSColor systemRedColor];
    if (s->charging) return [NSColor systemBlueColor];
    if (s->percent <= 20 && !s->acOnline) return [NSColor systemRedColor];
    return [NSColor secondaryLabelColor];
}

- (void)updateWithSnapshot:(BaldurTelemetrySnapshot)s {
    _snap = s;
    if (!self.isViewLoaded) return;

    _updatingControls = YES;

    _percentLabel.stringValue = s.valid ? [NSString stringWithFormat:@"%d%%", s.percent] : @"--%";
    _stateBadge.stringValue = [self stateDisplayText:&s];
    _stateBadge.textColor = [self stateBadgeColor:&s];

    // Power line: USB-C input or battery discharge/charge watts
    double battW = (double)s.powerMw / 1000.0;
    if (s.acOnline) {
        NSString *usbLabel = BaldurUsbTypeLabel(s.usbType);
        if (s.usbPowerMw > 500) {
            double usbW = (double)s.usbPowerMw / 1000.0;
            double usbV = (double)s.usbVoltageMv / 1000.0;
            _powerLineLabel.stringValue = [NSString stringWithFormat:@"%@ %.1fV · 输入 %.1f W（电池 %+.1f W）",
                                           usbLabel, usbV, usbW, battW];
        } else {
            _powerLineLabel.stringValue = [NSString stringWithFormat:@"%@ · 电池 %+.1f W", usbLabel, battW];
        }
    } else if (s.valid) {
        _powerLineLabel.stringValue = [NSString stringWithFormat:@"电池放电 %.1f W（%.2f V）",
                                       fabs(battW), (double)s.voltageMv / 1000.0];
    } else {
        _powerLineLabel.stringValue = @"未检测到电池遥测";
    }

    NSString *tempStr = s.tempValid ? [NSString stringWithFormat:@"%.1f°C", s.tempC] : @"--";
    if (s.valid) {
        _detailLineLabel.stringValue = [NSString stringWithFormat:@"电池温度 %@ · 电流 %+d mA · 电压 %.2f V",
                                        tempStr, s.currentMa, (double)s.voltageMv / 1000.0];
    } else {
        _detailLineLabel.stringValue = @"电池温度 --";
    }

    if (s.cpuValid) {
        NSString *socTemp = s.socTempValid ? [NSString stringWithFormat:@"%.1f°C", s.socTempC] : @"--";
        NSString *hzStr = (s.panelHz > 0) ? [NSString stringWithFormat:@" · %dHz", s.panelHz] : @"";
        _cpuLineLabel.stringValue = [NSString stringWithFormat:@"SoC %@ · M %dMHz / P %dMHz%@",
                                     socTemp, s.d0MHz, s.d1MHz, hzStr];
    } else {
        _cpuLineLabel.stringValue = @"SoC 遥测不可用";
    }

    // Honest bypass status reflecting verified firmware state (P1-1).
    _bypassSwitch.state = s.bypassRequested ? NSControlStateValueOn : NSControlStateValueOff;
    _bypassSwitch.enabled = !_busy && s.kernelBattSupported;
    if (strcmp(s.bypassState, "curr_limit") == 0) {
        _bypassSubLabel.stringValue = (s.chgLimMa > 0)
            ? [NSString stringWithFormat:@"限流待机 (~%d mA，维持 PD)", s.chgLimMa]
            : @"限流待机 (~100mA)";
    } else if (strcmp(s.bypassState, "at_limit") == 0) {
        _bypassSubLabel.stringValue = (s.chargeLimit >= 50 && s.chargeLimit < 100)
            ? [NSString stringWithFormat:@"已达上限 (%d%%)", s.chargeLimit]
            : @"已达上限";
    } else if (strcmp(s.bypassState, "failed") == 0) {
        _bypassSubLabel.stringValue = [NSString stringWithFormat:@"设置失败，正在重试 (rc=%d)", s.pmicRc];
    } else if (s.bypassRequested && !s.acOnline) {
        _bypassSubLabel.stringValue = @"已请求（未插电，插电且 >20% 时生效）";
    } else if (s.bypassRequested && s.valid && s.percent <= 20) {
        _bypassSubLabel.stringValue = @"电量 <= 20%，安全保护自动恢复充电";
    } else if (strcmp(s.bypassState, "pending") == 0 || s.bypassRequested) {
        _bypassSubLabel.stringValue = @"等待确认...";
    } else {
        _bypassSubLabel.stringValue = @"插电且电量 > 20% 时生效，拔线/重启自动恢复";
    }

    // Exact preset matching; arbitrary custom limits (e.g. 75%, 98%) display exact number without mislabeling (P2-2).
    NSInteger limitIdx = -1;
    if (s.chargeLimit == 0 || s.chargeLimit == 100) limitIdx = 0;
    else if (s.chargeLimit == 60) limitIdx = 1;
    else if (s.chargeLimit == 80) limitIdx = 2;
    else if (s.chargeLimit == 90) limitIdx = 3;
    _limitControl.selectedSegment = limitIdx;
    _limitControl.enabled = !_busy && s.kernelBattSupported;

    NSString *ctrlSuffix = @"";
    if (strcmp(s.ctrlState, "pending") == 0) ctrlSuffix = @" · 等待确认...";
    else if (strcmp(s.ctrlState, "failed") == 0) ctrlSuffix = @" · 重试中";
    if (limitIdx == -1 && s.chargeLimit >= 50 && s.chargeLimit < 100) {
        _limitTitleLabel.stringValue = [NSString stringWithFormat:@"充电上限（自定义 %d%%）%@", s.chargeLimit, ctrlSuffix];
    } else {
        _limitTitleLabel.stringValue = [NSString stringWithFormat:@"充电上限%@", ctrlSuffix];
    }

    NSInteger profIdx = (s.powerProfile >= 0 && s.powerProfile <= 2) ? s.powerProfile : 0;
    _profileControl.selectedSegment = profIdx;
    _profileControl.enabled = !_busy && s.powerProfileValid && s.cpuReady;
    _perfTitleLabel.stringValue = (s.cpuValid && !s.cpuReady) ? @"性能模式（cpufreq 未启用）" : @"性能模式";

    if (s.keyboardInstalled) {
        _keyboardButton.title = s.keyboardRunning ? @"关闭触控键盘 (BaldurKeyboard)" : @"打开触控键盘 (BaldurKeyboard)";
        _keyboardButton.enabled = YES;
    } else {
        _keyboardButton.title = @"触控键盘未安装";
        _keyboardButton.enabled = NO;
    }

    _switchAndroidButton.enabled = !_busy && s.sdamSupported;
    if (!s.sdamSupported) {
        _sdamStatusLabel.stringValue = @"PMIC SDAM 切换不可用（需要 M12b 内核与 Stage 0）";
        _sdamStatusLabel.textColor = [NSColor secondaryLabelColor];
    } else if (s.nextBoot == 1) {
        _sdamStatusLabel.stringValue = @"下次启动已预约：Android（PMIC SDAM 一次性标志）";
        _sdamStatusLabel.textColor = [NSColor systemOrangeColor];
    } else if (s.nextBoot == 2) {
        _sdamStatusLabel.stringValue = @"下次启动已预约：macOS（PMIC SDAM 一次性标志）";
        _sdamStatusLabel.textColor = [NSColor systemTealColor];
    } else if (s.nextBoot == 4) {
        _sdamStatusLabel.stringValue = @"下次启动已预约：UEFI 菜单（PMIC SDAM 一次性标志）";
        _sdamStatusLabel.textColor = [NSColor systemBlueColor];
    } else {
        _sdamStatusLabel.stringValue = @"写入 PMIC SDAM 一次性标志后重启，零修改 boot_a";
        _sdamStatusLabel.textColor = [NSColor secondaryLabelColor];
    }

    if (s.pmicRc != 0 && _statusMessageLabel.hidden) {
        [self showMessage:[NSString stringWithFormat:@"PMIC 最近返回码: %d", s.pmicRc] isError:YES];
    }

    _updatingControls = NO;
    [self refreshDisplayModeUI];
    [self updatePreferredContentSize];
}

- (void)onExtOnlyToggled:(NSSwitch *)sender {
    if (_updatingControls || _busy) return;
    BaldurDisplayMode *mgr = [BaldurDisplayMode sharedManager];
    if (mgr.state == BaldurDisplayModeStateRecovering) {
        _updatingControls = YES;
        sender.state = NSControlStateValueOff;
        _updatingControls = NO;
        [mgr restoreInternalDisplayWithReason:@"已手动触发平板内屏恢复重试"];
        [self refreshDisplayModeUI];
        return;
    }
    BOOL wantOn = (sender.state == NSControlStateValueOn);
    if (wantOn) {
        NSString *err = nil;
        if (![mgr enableExternalOnlyModeWithError:&err]) {
            _updatingControls = YES;
            sender.state = NSControlStateValueOff;
            _updatingControls = NO;
            [self showMessage:err ?: @"无法开启仅外屏模式" isError:YES];
        } else {
            [self showMessage:@"" isError:NO];
        }
    } else {
        mgr.preferExternalOnlyWhenConnected = NO;
        [mgr restoreInternalDisplayWithReason:@"已手动恢复平板内屏"];
    }
    [self refreshDisplayModeUI];
}

- (void)onBypassToggled:(NSSwitch *)sender {
    if (_updatingControls || _busy) return;
    BOOL wantOn = (sender.state == NSControlStateValueOn);
    if (wantOn && _snap.valid && _snap.percent <= 20) {
        sender.state = NSControlStateValueOff;
        [self showMessage:@"电量 <= 20%，出于安全保护拒绝开启旁路供电" isError:YES];
        return;
    }
    [self setBusy:YES message:wantOn ? @"正在请求限流待机..." : @"正在恢复正常充电..."];
    __weak typeof(self) weakSelf = self;
    BaldurSetBypassChargeAsync(wantOn, ^(BOOL success, NSString * _Nullable err) {
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        [strongSelf setBusy:NO message:@""];
        if (!success) {
            [strongSelf showMessage:[NSString stringWithFormat:@"设置旁路供电失败: %@", err ?: @"未知错误"] isError:YES];
        } else {
            NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];
            [ud setBool:wantOn forKey:kBaldurDefaultsSavedBypassCharge];
            [ud setBool:YES forKey:kBaldurDefaultsHasSavedBypassCharge];
            [strongSelf showMessage:@"" isError:NO];
        }
        [strongSelf.delegate popoverDidRequestRefresh];
    });
}

- (void)onLimitChanged:(NSSegmentedControl *)sender {
    if (_updatingControls || _busy) return;
    NSInteger idx = sender.selectedSegment;
    if (idx < 0 || idx >= 4) return;
    int target = kLimitPresets[idx];
    [self setBusy:YES message:(target == 0) ? @"正在关闭充电上限..." : [NSString stringWithFormat:@"正在设置充电上限 %d%%...", target]];
    __weak typeof(self) weakSelf = self;
    BaldurSetChargeLimitAsync(target, ^(BOOL success, NSString * _Nullable err) {
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        [strongSelf setBusy:NO message:@""];
        if (!success) {
            [strongSelf showMessage:[NSString stringWithFormat:@"设置充电上限失败: %@", err ?: @"未知错误"] isError:YES];
        } else {
            NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];
            [ud setInteger:target forKey:kBaldurDefaultsSavedChargeLimit];
            [ud setBool:YES forKey:kBaldurDefaultsHasSavedChargeLimit];
            [strongSelf showMessage:@"" isError:NO];
        }
        [strongSelf.delegate popoverDidRequestRefresh];
    });
}

- (void)onProfileChanged:(NSSegmentedControl *)sender {
    if (_updatingControls || _busy) return;
    int prof = (int)sender.selectedSegment;
    if (prof < 0 || prof > 2) return;
    [self setBusy:YES message:@"正在切换性能模式..."];
    __weak typeof(self) weakSelf = self;
    BaldurSetPowerProfileAsync(prof, ^(BOOL success, NSString * _Nullable err) {
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        [strongSelf setBusy:NO message:@""];
        if (!success) {
            [strongSelf showMessage:[NSString stringWithFormat:@"切换性能模式失败: %@", err ?: @"未知错误"] isError:YES];
        } else {
            NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];
            [ud setInteger:prof forKey:kBaldurDefaultsSavedPowerProfile];
            [ud setBool:YES forKey:kBaldurDefaultsHasSavedPowerProfile];
            [strongSelf showMessage:@"" isError:NO];
        }
        [strongSelf.delegate popoverDidRequestRefresh];
    });
}

- (void)onToggleKeyboard:(id)sender {
    (void)sender;
    NSArray<NSRunningApplication *> *running =
        [NSRunningApplication runningApplicationsWithBundleIdentifier:@"org.baldur.keyboard"];
    if (running.count > 0) {
        for (NSRunningApplication *app in running) {
            [app terminate];
        }
        __weak typeof(self) weakSelf = self;
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(300 * NSEC_PER_MSEC)),
                       dispatch_get_main_queue(), ^{
            [weakSelf.delegate popoverDidRequestRefresh];
        });
        return;
    }
    NSString *path = BaldurKeyboardAppPath();
    if (path.length == 0) {
        [self showMessage:@"未找到 BaldurKeyboard.app" isError:YES];
        return;
    }
    NSWorkspaceOpenConfiguration *cfg = [NSWorkspaceOpenConfiguration configuration];
    __weak typeof(self) weakSelf = self;
    [[NSWorkspace sharedWorkspace] openApplicationAtURL:[NSURL fileURLWithPath:path]
                                          configuration:cfg
                                      completionHandler:^(NSRunningApplication * _Nullable app, NSError * _Nullable err) {
        (void)app;
        dispatch_async(dispatch_get_main_queue(), ^{
            typeof(self) strongSelf = weakSelf;
            if (!strongSelf) return;
            if (err) {
                [strongSelf showMessage:[NSString stringWithFormat:@"启动触控键盘失败: %@", err.localizedDescription] isError:YES];
            }
            [strongSelf.delegate popoverDidRequestRefresh];
        });
    }];
}

- (void)onSwitchToAndroid:(id)sender {
    (void)sender;
    if (_busy) return;
    NSAlert *alert = [[NSAlert alloc] init];
    alert.alertStyle = NSAlertStyleInformational;
    alert.messageText = @"Switch to Android";
    alert.informativeText = @"Set PMIC SDAM one-shot flag and restart into Android? Zero changes to boot_a.";
    [alert addButtonWithTitle:@"Restart into Android"];
    [alert addButtonWithTitle:@"Cancel"];
    if ([alert runModal] != NSAlertFirstButtonReturn) {
        return;
    }

    [self setBusy:YES message:@"正在写入 PMIC SDAM 标志并重启进入 Android..."];
    __weak typeof(self) weakSelf = self;
    BaldurSwitchToAndroidAsync(^(BOOL success, NSString * _Nullable err) {
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        [strongSelf setBusy:NO message:@""];
        if (!success) {
            [strongSelf showMessage:[NSString stringWithFormat:@"切换 Android 失败: %@", err ?: @"未知错误"] isError:YES];
        } else {
            [strongSelf showMessage:@"已设置 PMIC SDAM，正在重启..." isError:NO];
        }
        [strongSelf.delegate popoverDidRequestRefresh];
    });
}

- (void)onRefresh:(id)sender {
    (void)sender;
    [self showMessage:@"" isError:NO];
    [self.delegate popoverDidRequestRefresh];
}

- (void)onQuit:(id)sender {
    (void)sender;
    [self.delegate popoverDidRequestQuit];
}

@end
