// SPDX-License-Identifier: BSD-2-Clause-Patent
#import <AppKit/AppKit.h>
#import "BaldurTelemetry.h"

NS_ASSUME_NONNULL_BEGIN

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
