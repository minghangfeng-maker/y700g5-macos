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

NS_ASSUME_NONNULL_END
