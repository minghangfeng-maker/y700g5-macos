// SPDX-License-Identifier: BSD-2-Clause-Patent
#import <AppKit/AppKit.h>
#import "BaldurTelemetry.h"

NS_ASSUME_NONNULL_BEGIN

extern NSString *const kBaldurDefaultsSavedBypassCharge;
extern NSString *const kBaldurDefaultsHasSavedBypassCharge;
extern NSString *const kBaldurDefaultsSavedChargeLimit;
extern NSString *const kBaldurDefaultsHasSavedChargeLimit;
extern NSString *const kBaldurDefaultsSavedPowerProfile;
extern NSString *const kBaldurDefaultsHasSavedPowerProfile;

@protocol BaldurPopoverDelegate <NSObject>
- (void)popoverDidRequestRefresh;
- (void)popoverDidRequestQuit;
- (void)popoverContentSizeDidChange:(NSSize)size;
@end

@interface BaldurPopoverController : NSViewController

@property (nonatomic, weak, nullable) id<BaldurPopoverDelegate> delegate;

- (void)updateWithSnapshot:(BaldurTelemetrySnapshot)snapshot;
- (void)refreshDisplayModeUI;
- (void)showDisplayModeNotice:(NSString *)message isError:(BOOL)isError;

@end

NS_ASSUME_NONNULL_END
