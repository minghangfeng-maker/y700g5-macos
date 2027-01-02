// SPDX-License-Identifier: BSD-2-Clause-Patent
#import "BaldurPrivileged.h"
#include <sys/stat.h>
#include <unistd.h>

static NSString *const kInstalledHelperPath = @"/Library/PrivilegedHelperTools/org.baldur.control.helper";
static const NSUInteger kMaxStderrBytes = 16384;
static const NSTimeInterval kNonInteractiveTimeoutSec = 5.0;
static const NSTimeInterval kBacklightSyncTimeoutSec = 1.5;
static const NSTimeInterval kInteractivePromptTimeoutSec = 60.0;

static BOOL pathComponentIsRootOwnedSecureDir(const char *path) {
    struct stat st;
    if (lstat(path, &st) != 0) return NO;
    if (!S_ISDIR(st.st_mode)) return NO;  // rejects symlinks and non-directories
    if (st.st_uid != 0) return NO;
    if ((st.st_mode & (S_IWGRP | S_IWOTH)) != 0) return NO;
    return YES;
}

static BOOL helperIsTrustedRootExecutable(void) {
    // Verify every parent directory component is root-owned, non-writable by group/other, and not a symlink.
    if (!pathComponentIsRootOwnedSecureDir("/")) return NO;
    if (!pathComponentIsRootOwnedSecureDir("/Library")) return NO;
    if (!pathComponentIsRootOwnedSecureDir("/Library/PrivilegedHelperTools")) return NO;

    struct stat st;
    if (lstat(kInstalledHelperPath.fileSystemRepresentation, &st) != 0) {
        return NO;
    }
    if (!S_ISREG(st.st_mode)) return NO;  // rejects symlinks and special files
    if (st.st_uid != 0) return NO;
    if ((st.st_mode & (S_IWGRP | S_IWOTH)) != 0) return NO;
    return (st.st_mode & S_IXUSR) != 0;
}

static BOOL runSubprocess(NSString * _Nonnull launchPath,
                          NSArray<NSString *> * _Nonnull args,
                          NSTimeInterval timeoutSec,
                          NSString * _Nullable * _Nullable stderrOut) {
    NSTask *task = [[NSTask alloc] init];
    task.executableURL = [NSURL fileURLWithPath:launchPath];
    task.arguments = args;

    NSPipe *errPipe = [NSPipe pipe];
    task.standardError = errPipe;
    task.standardOutput = [NSFileHandle fileHandleWithNullDevice];

    dispatch_semaphore_t exitSem = dispatch_semaphore_create(0);
    task.terminationHandler = ^(NSTask * _Nonnull finishedTask) {
        (void)finishedTask;
        dispatch_semaphore_signal(exitSem);
    };

    NSError *launchErr = nil;
    if (![task launchAndReturnError:&launchErr]) {
        if (stderrOut) *stderrOut = launchErr.localizedDescription ?: @"无法启动子进程";
        return NO;
    }

    // Close write end in parent so EOF is observed immediately when child exits.
    [[errPipe fileHandleForWriting] closeAndReturnError:NULL];

    // Concurrently read bounded stderr before waiting for exit so full pipes can never deadlock.
    NSFileHandle *errReader = [errPipe fileHandleForReading];
    NSMutableData *capturedErr = [NSMutableData data];
    dispatch_group_t readGroup = dispatch_group_create();
    dispatch_group_async(readGroup, dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
        for (;;) {
            @autoreleasepool {
                NSData *chunk = [errReader readDataUpToLength:4096 error:NULL];
                if (!chunk || chunk.length == 0) break;
                if (capturedErr.length < kMaxStderrBytes) {
                    NSUInteger take = MIN(chunk.length, kMaxStderrBytes - capturedErr.length);
                    [capturedErr appendBytes:chunk.bytes length:take];
                }
            }
        }
        [errReader closeAndReturnError:NULL];
    });

    dispatch_time_t deadline = dispatch_time(DISPATCH_TIME_NOW, (int64_t)(timeoutSec * (double)NSEC_PER_SEC));
    BOOL timedOut = (dispatch_semaphore_wait(exitSem, deadline) != 0);
    if (timedOut) {
        [task terminate];
        dispatch_time_t grace = dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1.0 * (double)NSEC_PER_SEC));
        (void)dispatch_semaphore_wait(exitSem, grace);
    }

    dispatch_time_t drainWait = dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1.0 * (double)NSEC_PER_SEC));
    (void)dispatch_group_wait(readGroup, drainWait);

    if (timedOut) {
        if (stderrOut) *stderrOut = [NSString stringWithFormat:@"命令执行超时（%.0f 秒）", timeoutSec];
        return NO;
    }

    NSString *errStr = capturedErr.length > 0
        ? [[NSString alloc] initWithData:capturedErr encoding:NSUTF8StringEncoding]
        : @"";
    errStr = [errStr stringByTrimmingCharactersInSet:[NSCharacterSet whitespaceAndNewlineCharacterSet]];
    if (task.terminationReason != NSTaskTerminationReasonExit || task.terminationStatus != 0) {
        if (stderrOut) {
            *stderrOut = errStr.length > 0 ? errStr
                : [NSString stringWithFormat:@"退出码 %d", task.terminationStatus];
        }
        return NO;
    }
    return YES;
}

static BOOL runViaAdminPrompt(NSString * _Nonnull shellCommand, NSString * _Nullable * _Nullable errorOut) {
    // Only strictly formatted, static helper path + allowlisted verb + integer argument are passed here.
    NSMutableString *escaped = [shellCommand mutableCopy];
    [escaped replaceOccurrencesOfString:@"\\" withString:@"\\\\" options:0 range:NSMakeRange(0, escaped.length)];
    [escaped replaceOccurrencesOfString:@"\"" withString:@"\\\"" options:0 range:NSMakeRange(0, escaped.length)];
    NSString *script = [NSString stringWithFormat:@"do shell script \"%@\" with administrator privileges", escaped];
    return runSubprocess(@"/usr/bin/osascript", @[@"-e", script], kInteractivePromptTimeoutSec, errorOut);
}

static void runPrivilegedAction(NSString * _Nonnull helperVerb,
                                NSNumber * _Nullable intValue,
                                BOOL allowInteractivePrompt,
                                BaldurActionCompletion _Nonnull completion) {
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
        NSString *err = nil;
        BOOL ok = NO;
        if (!helperIsTrustedRootExecutable()) {
            err = @"未检测到可信的 root Helper（/Library/PrivilegedHelperTools/org.baldur.control.helper），请先运行 install.sh";
        } else if (intValue != nil) {
            NSString *valStr = [NSString stringWithFormat:@"%d", intValue.intValue];
            // Fast path: succeeds when user explicitly opted into --install-sudoers.
            ok = runSubprocess(@"/usr/bin/sudo",
                               @[@"-n", kInstalledHelperPath, helperVerb, valStr],
                               kNonInteractiveTimeoutSec,
                               &err);
            if (!ok && allowInteractivePrompt) {
                // Default safe path (--no-sudoers): prompt for admin credentials to invoke the verified root helper.
                NSString *cmd = [NSString stringWithFormat:@"%@ %@ %d", kInstalledHelperPath, helperVerb, intValue.intValue];
                ok = runViaAdminPrompt(cmd, &err);
            }
        } else {
            ok = runSubprocess(@"/usr/bin/sudo",
                               @[@"-n", kInstalledHelperPath, helperVerb],
                               kNonInteractiveTimeoutSec,
                               &err);
            if (!ok && allowInteractivePrompt) {
                NSString *cmd = [NSString stringWithFormat:@"%@ %@", kInstalledHelperPath, helperVerb];
                ok = runViaAdminPrompt(cmd, &err);
            }
        }
        dispatch_async(dispatch_get_main_queue(), ^{
            completion(ok, ok ? nil : err);
        });
    });
}

void BaldurSetChargeLimitAsync(int limitPercent, BaldurActionCompletion completion) {
    if (limitPercent != 0 && (limitPercent < 50 || limitPercent > 100)) {
        completion(NO, @"充电上限必须为 0（关闭）或 50..100%");
        return;
    }
    runPrivilegedAction(@"set-charge-limit", @(limitPercent), YES, completion);
}

void BaldurSetBypassChargeAsync(BOOL enabled, BaldurActionCompletion completion) {
    runPrivilegedAction(@"set-bypass", @(enabled ? 1 : 0), YES, completion);
}

void BaldurSetPowerProfileAsync(int profile, BaldurActionCompletion completion) {
    if (profile < 0 || profile > 2) {
        completion(NO, @"无效的性能模式");
        return;
    }
    runPrivilegedAction(@"set-profile", @(profile), YES, completion);
}

void BaldurSwitchToAndroidAsync(BaldurActionCompletion completion) {
    runPrivilegedAction(@"switch-android", nil, YES, completion);
}

BOOL BaldurSetInternalBacklightOffSyncNonInteractive(BOOL off) {
    if (!helperIsTrustedRootExecutable()) {
        return NO;
    }
    NSString *valStr = off ? @"1" : @"0";
    return runSubprocess(@"/usr/bin/sudo",
                         @[@"-n", kInstalledHelperPath, @"set-internal-backlight", valStr],
                         kBacklightSyncTimeoutSec,
                         NULL);
}

void BaldurSetChargeLimitNonInteractiveAsync(int limitPercent, BaldurActionCompletion completion) {
    if (limitPercent != 0 && (limitPercent < 50 || limitPercent > 100)) {
        completion(NO, @"充电上限必须为 0（关闭）或 50..100%");
        return;
    }
    runPrivilegedAction(@"set-charge-limit", @(limitPercent), NO, completion);
}

void BaldurSetBypassChargeNonInteractiveAsync(BOOL enabled, BaldurActionCompletion completion) {
    runPrivilegedAction(@"set-bypass", @(enabled ? 1 : 0), NO, completion);
}

void BaldurSetPowerProfileNonInteractiveAsync(int profile, BaldurActionCompletion completion) {
    if (profile < 0 || profile > 2) {
        completion(NO, @"无效的性能模式");
        return;
    }
    runPrivilegedAction(@"set-profile", @(profile), NO, completion);
}
