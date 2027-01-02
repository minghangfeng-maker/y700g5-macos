// SPDX-License-Identifier: BSD-2-Clause-Patent
// Strictly allowlisted privilege boundary for root-only Baldur kernel sysctls.
// Only invokes the verified root-owned helper at /Library/PrivilegedHelperTools/org.baldur.control.helper.
#import <Foundation/Foundation.h>

NS_ASSUME_NONNULL_BEGIN

typedef void (^BaldurActionCompletion)(BOOL success, NSString * _Nullable errorMessage);

void BaldurSetChargeLimitAsync(int limitPercent, BaldurActionCompletion completion);
void BaldurSetBypassChargeAsync(BOOL enabled, BaldurActionCompletion completion);
void BaldurSetPowerProfileAsync(int profile, BaldurActionCompletion completion);
void BaldurSwitchToAndroidAsync(BaldurActionCompletion completion);

// Strictly non-interactive variants (sudo -n only; never invoke osascript admin prompt).
// Safe for boot-time preference restore and display-mode hardware backlight cutoff.
BOOL BaldurSetInternalBacklightOffSyncNonInteractive(BOOL off);
void BaldurSetChargeLimitNonInteractiveAsync(int limitPercent, BaldurActionCompletion completion);
void BaldurSetBypassChargeNonInteractiveAsync(BOOL enabled, BaldurActionCompletion completion);
void BaldurSetPowerProfileNonInteractiveAsync(int profile, BaldurActionCompletion completion);

NS_ASSUME_NONNULL_END
