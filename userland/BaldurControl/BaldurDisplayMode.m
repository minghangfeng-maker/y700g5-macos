// SPDX-License-Identifier: BSD-2-Clause-Patent
#import "BaldurDisplayMode.h"
#import <AppKit/AppKit.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <unistd.h>

static const char *kExtOnlyStatePath = "/tmp/org.baldur.control.extonly.json";
static const char *kDisplayServicesPath =
    "/System/Library/PrivateFrameworks/DisplayServices.framework/DisplayServices";

static const float kMinSavedBrightness = 0.15f;
static const float kDefaultSavedBrightness = 0.50f;
static const float kMinRestoreBrightness = 0.25f;
static const float kDarkBrightnessThreshold = 0.05f;
static const int kConfirmTimeoutSeconds = 15;

typedef int (*BaldurDSGetBrightnessFn)(CGDirectDisplayID display, float *brightness);
typedef int (*BaldurDSSetBrightnessFn)(CGDirectDisplayID display, float brightness);

@interface BaldurConfirmPanel : NSPanel
@property (nonatomic, copy, nullable) dispatch_block_t onCancelAction;
@end

@implementation BaldurConfirmPanel
- (void)cancelOperation:(id)sender {
    (void)sender;
    if (self.onCancelAction) {
        self.onCancelAction();
    }
}
@end

static void queryWujiDpStatus(BOOL *outAvailable, BOOL *outHpdHigh, BOOL *outExplicitHpdZero) {
    if (outAvailable) *outAvailable = NO;
    if (outHpdHigh) *outHpdHigh = NO;
    if (outExplicitHpdZero) *outExplicitHpdZero = NO;

    char buf[1024];
    size_t len = sizeof(buf) - 1;
    if (sysctlbyname("kern.wuji_dp", buf, &len, NULL, 0) != 0) {
        return;
    }
    if (len >= sizeof(buf)) len = sizeof(buf) - 1;
    buf[len] = '\0';

    // Only parse the first line ("off", "link valid 0", or "link valid 1 ... hpd <0|1> ...").
    char *nl = strchr(buf, '\n');
    if (nl) *nl = '\0';

    if (outAvailable) *outAvailable = YES;

    char *saveptr = NULL;
    BOOL seenValid = NO;
    BOOL linkValid = NO;
    BOOL seenHpd = NO;
    long hpdVal = 0;
    char *prev = NULL;

    for (char *tok = strtok_r(buf, " \t\r", &saveptr); tok != NULL;
         tok = strtok_r(NULL, " \t\r", &saveptr)) {
        if (prev != NULL) {
            if (strcmp(prev, "valid") == 0) {
                seenValid = YES;
                linkValid = (strtol(tok, NULL, 10) != 0);
            } else if (strcmp(prev, "hpd") == 0) {
                seenHpd = YES;
                hpdVal = strtol(tok, NULL, 10);
            }
        }
        prev = tok;
    }

    if (seenHpd) {
        if (hpdVal == 0) {
            if (outExplicitHpdZero) *outExplicitHpdZero = YES;
            if (outHpdHigh) *outHpdHigh = NO;
        } else {
            if (outHpdHigh) *outHpdHigh = (!seenValid || linkValid);
        }
    } else {
        // "off" or "link valid 0" indicates DP link is not active.
        if (outHpdHigh) *outHpdHigh = NO;
    }
}

static BOOL writeStateFileAtomically(CGDirectDisplayID builtinID,
                                     CGDirectDisplayID externalID,
                                     float savedBrightness,
                                     BOOL wasMirrored) {
    NSDictionary *payload = @{
        @"active": @YES,
        @"builtinID": @((unsigned int)builtinID),
        @"externalID": @((unsigned int)externalID),
        @"savedBrightness": @((double)savedBrightness),
        @"wasMirrored": @(wasMirrored),
        @"pid": @((int)getpid()),
        @"timestamp": @((long long)[[NSDate date] timeIntervalSince1970]),
    };

    NSError *jsonErr = nil;
    NSData *data = [NSJSONSerialization dataWithJSONObject:payload options:0 error:&jsonErr];
    if (!data || jsonErr) {
        return NO;
    }

    char tmpTemplate[] = "/tmp/org.baldur.control.extonly.XXXXXX";
    int fd = mkstemp(tmpTemplate);
    if (fd < 0) {
        return NO;
    }
    (void)fchmod(fd, 0600);

    const uint8_t *bytes = (const uint8_t *)data.bytes;
    size_t remaining = (size_t)data.length;
    while (remaining > 0) {
        ssize_t written = write(fd, bytes, remaining);
        if (written < 0) {
            if (errno == EINTR) continue;
            close(fd);
            unlink(tmpTemplate);
            return NO;
        }
        bytes += (size_t)written;
        remaining -= (size_t)written;
    }
    (void)fsync(fd);
    if (close(fd) != 0) {
        unlink(tmpTemplate);
        return NO;
    }
    if (rename(tmpTemplate, kExtOnlyStatePath) != 0) {
        unlink(tmpTemplate);
        return NO;
    }
    return YES;
}

static NSDictionary * _Nullable readStateFileIfOwned(void) {
    struct stat st;
    if (lstat(kExtOnlyStatePath, &st) != 0) {
        return nil;
    }
    if (!S_ISREG(st.st_mode) || st.st_uid != getuid() || st.st_size <= 0 || st.st_size > 16384) {
        return nil;
    }
    int fd = open(kExtOnlyStatePath, O_RDONLY | O_NOFOLLOW);
    if (fd < 0) {
        return nil;
    }
    struct stat fst;
    if (fstat(fd, &fst) != 0 || !S_ISREG(fst.st_mode) || fst.st_uid != getuid() ||
        fst.st_size <= 0 || fst.st_size > 16384) {
        close(fd);
        return nil;
    }
    NSMutableData *buf = [NSMutableData dataWithLength:(NSUInteger)fst.st_size];
    uint8_t *dst = (uint8_t *)buf.mutableBytes;
    size_t total = 0;
    size_t target = (size_t)fst.st_size;
    while (total < target) {
        ssize_t n = read(fd, dst + total, target - total);
        if (n < 0) {
            if (errno == EINTR) continue;
            close(fd);
            return nil;
        }
        if (n == 0) break;
        total += (size_t)n;
    }
    close(fd);
    if (total == 0) return nil;
    buf.length = total;

    id parsed = [NSJSONSerialization JSONObjectWithData:buf options:0 error:NULL];
    if (![parsed isKindOfClass:[NSDictionary class]]) {
        return nil;
    }
    return (NSDictionary *)parsed;
}

static void removeStateFile(void) {
    (void)unlink(kExtOnlyStatePath);
}

static float sanitizeRestoreBrightness(float brt) {
    if (!isfinite(brt)) {
        return kDefaultSavedBrightness;
    }
    float clamped = fmaxf(brt, kMinRestoreBrightness);
    if (clamped > 1.0f) {
        return 1.0f;
    }
    return clamped;
}

@interface BaldurDisplayMode ()
- (void)handleDisplayReconfiguration;
@end

@implementation BaldurDisplayMode {
    void *_dsHandle;
    BaldurDSGetBrightnessFn _dsGetBrightness;
    BaldurDSSetBrightnessFn _dsSetBrightness;

    BOOL _monitoringStarted;
    BOOL _transitioning;
    BOOL _reconfigDebounceScheduled;
    NSTimeInterval _suppressReconfigUntil;
    uint64_t _generation;

    BaldurDisplayModeState _state;
    CGDirectDisplayID _builtinDisplayID;
    CGDirectDisplayID _externalDisplayID;
    float _savedBrightness;
    BOOL _wasMirrored;
    BOOL _startedWithDpHpdHigh;

    dispatch_source_t _watchdogTimer;
    dispatch_source_t _confirmTimer;
    int _confirmSecondsRemaining;

    BaldurConfirmPanel *_confirmPanel;
    NSTextField *_confirmBodyLabel;
}

+ (instancetype)sharedManager {
    static BaldurDisplayMode *instance = nil;
    static dispatch_once_t onceToken;
    dispatch_once(&onceToken, ^{
        instance = [[BaldurDisplayMode alloc] init];
    });
    return instance;
}

- (instancetype)init {
    self = [super init];
    if (self) {
        _state = BaldurDisplayModeStateNormal;
        _builtinDisplayID = kCGNullDirectDisplay;
        _externalDisplayID = kCGNullDirectDisplay;
        _savedBrightness = kDefaultSavedBrightness;
        [self loadDisplayServices];
    }
    return self;
}

- (void)loadDisplayServices {
    if (_dsHandle != NULL) return;
    _dsHandle = dlopen(kDisplayServicesPath, RTLD_LAZY | RTLD_LOCAL);
    if (_dsHandle != NULL) {
        _dsGetBrightness = (BaldurDSGetBrightnessFn)dlsym(_dsHandle, "DisplayServicesGetBrightness");
        _dsSetBrightness = (BaldurDSSetBrightnessFn)dlsym(_dsHandle, "DisplayServicesSetBrightness");
    }
}

- (BOOL)isDisplayServicesReady {
    return (_dsSetBrightness != NULL);
}

- (BaldurDisplayModeState)state {
    return _state;
}

- (BOOL)isExternalOnlyActive {
    return (_state != BaldurDisplayModeStateNormal);
}

static void baldurDisplayReconfigCallback(CGDirectDisplayID display,
                                          CGDisplayChangeSummaryFlags flags,
                                          void *userInfo) {
    (void)display;
    // Always ignore pre-configuration notifications to prevent reentrant teardown.
    if ((flags & kCGDisplayBeginConfigurationFlag) != 0) {
        return;
    }
    BaldurDisplayMode *mgr = (__bridge BaldurDisplayMode *)userInfo;
    if (!mgr) return;
    dispatch_async(dispatch_get_main_queue(), ^{
        [mgr handleDisplayReconfiguration];
    });
}

- (void)startMonitoringAndRecoverIfNeeded {
    if (!_monitoringStarted) {
        _monitoringStarted = YES;
        (void)CGDisplayRegisterReconfigurationCallback(baldurDisplayReconfigCallback,
                                                       (__bridge void *)self);
    }
    [self recoverFromCrashStateIfNeeded];
}

- (void)enumerateOnlineDisplaysWithBuiltin:(CGDirectDisplayID *)outBuiltin
                                hasBuiltin:(BOOL *)outHasBuiltin
                                  external:(CGDirectDisplayID *)outExternal
                             externalCount:(uint32_t *)outExtCount
                             externalWidth:(size_t *)outExtWidth
                            externalHeight:(size_t *)outExtHeight {
    if (outBuiltin) *outBuiltin = kCGNullDirectDisplay;
    if (outHasBuiltin) *outHasBuiltin = NO;
    if (outExternal) *outExternal = kCGNullDirectDisplay;
    if (outExtCount) *outExtCount = 0;
    if (outExtWidth) *outExtWidth = 0;
    if (outExtHeight) *outExtHeight = 0;

    CGDirectDisplayID displays[16];
    uint32_t count = 0;
    if (CGGetOnlineDisplayList(16, displays, &count) != kCGErrorSuccess) {
        return;
    }

    uint32_t extCount = 0;
    CGDirectDisplayID preferredExt = kCGNullDirectDisplay;
    CGDirectDisplayID firstExt = kCGNullDirectDisplay;
    CGDirectDisplayID foundBuiltin = kCGNullDirectDisplay;
    BOOL hasBuiltin = NO;

    for (uint32_t i = 0; i < count; i++) {
        CGDirectDisplayID did = displays[i];
        if (!CGDisplayIsOnline(did)) continue;
        if (CGDisplayIsBuiltin(did)) {
            if (!hasBuiltin) {
                foundBuiltin = did;
                hasBuiltin = YES;
            }
        } else {
            extCount++;
            if (firstExt == kCGNullDirectDisplay) {
                firstExt = did;
            }
            if (_externalDisplayID != kCGNullDirectDisplay && did == _externalDisplayID) {
                preferredExt = did;
            }
        }
    }

    CGDirectDisplayID chosenExt = (preferredExt != kCGNullDirectDisplay) ? preferredExt : firstExt;
    if (outBuiltin) *outBuiltin = foundBuiltin;
    if (outHasBuiltin) *outHasBuiltin = hasBuiltin;
    if (outExternal) *outExternal = chosenExt;
    if (outExtCount) *outExtCount = extCount;
    if (chosenExt != kCGNullDirectDisplay) {
        if (outExtWidth) *outExtWidth = CGDisplayPixelsWide(chosenExt);
        if (outExtHeight) *outExtHeight = CGDisplayPixelsHigh(chosenExt);
    }
}

- (BaldurDisplayModeSnapshot)currentSnapshot {
    BaldurDisplayModeSnapshot snap;
    memset(&snap, 0, sizeof(snap));
    snap.state = _state;
    snap.builtinDisplayID = kCGNullDirectDisplay;
    snap.externalDisplayID = kCGNullDirectDisplay;
    snap.displayServicesAvailable = [self isDisplayServicesReady];
    snap.confirmSecondsRemaining = _confirmSecondsRemaining;

    [self enumerateOnlineDisplaysWithBuiltin:&snap.builtinDisplayID
                                  hasBuiltin:&snap.hasBuiltinDisplay
                                    external:&snap.externalDisplayID
                               externalCount:&snap.externalCount
                               externalWidth:&snap.externalWidth
                              externalHeight:&snap.externalHeight];
    snap.hasExternalDisplay = (snap.externalCount > 0 && snap.externalDisplayID != kCGNullDirectDisplay);

    BOOL dpAvail = NO;
    BOOL dpHpd = NO;
    BOOL dpHpdZero = NO;
    queryWujiDpStatus(&dpAvail, &dpHpd, &dpHpdZero);
    snap.dpSysctlAvailable = dpAvail;
    snap.dpHpdHigh = dpHpd;
    return snap;
}

- (void)notifyChangeWithNotice:(NSString * _Nullable)notice isError:(BOOL)isError {
    if (self.onStateChange) {
        BaldurDisplayModeSnapshot snap = [self currentSnapshot];
        self.onStateChange(snap, notice, isError);
    }
}

- (BOOL)setBrightness:(float)value onDisplay:(CGDirectDisplayID)displayID {
    if (!_dsSetBrightness || displayID == kCGNullDirectDisplay) {
        return NO;
    }
    return (_dsSetBrightness(displayID, value) == 0);
}

- (BOOL)readBrightness:(float *)outValue onDisplay:(CGDirectDisplayID)displayID {
    if (!_dsGetBrightness || !outValue || displayID == kCGNullDirectDisplay) {
        return NO;
    }
    float v = 0.0f;
    if (_dsGetBrightness(displayID, &v) != 0 || !isfinite(v)) {
        return NO;
    }
    *outValue = v;
    return YES;
}

- (void)unmirrorDisplayForSession:(CGDirectDisplayID)builtinID {
    if (builtinID == kCGNullDirectDisplay) return;
    CGDisplayConfigRef cfg = NULL;
    if (CGBeginDisplayConfiguration(&cfg) == kCGErrorSuccess && cfg != NULL) {
        CGError err = CGConfigureDisplayMirrorOfDisplay(cfg, builtinID, kCGNullDirectDisplay);
        if (err == kCGErrorSuccess) {
            (void)CGCompleteDisplayConfiguration(cfg, kCGConfigureForSession);
        } else {
            CGCancelDisplayConfiguration(cfg);
        }
    }
}

- (void)recoverFromCrashStateIfNeeded {
    NSDictionary *saved = readStateFileIfOwned();
    if (!saved) return;

    NSNumber *activeNum = [saved[@"active"] isKindOfClass:[NSNumber class]] ? saved[@"active"] : nil;
    NSNumber *builtinNum = [saved[@"builtinID"] isKindOfClass:[NSNumber class]] ? saved[@"builtinID"] : nil;
    NSNumber *brtNum = [saved[@"savedBrightness"] isKindOfClass:[NSNumber class]] ? saved[@"savedBrightness"] : nil;
    NSNumber *wasMirroredNum = [saved[@"wasMirrored"] isKindOfClass:[NSNumber class]] ? saved[@"wasMirrored"] : nil;
    NSNumber *pidNum = [saved[@"pid"] isKindOfClass:[NSNumber class]] ? saved[@"pid"] : nil;

    if (activeNum && !activeNum.boolValue) {
        removeStateFile();
        return;
    }

    BaldurDisplayModeSnapshot snap = [self currentSnapshot];
    CGDirectDisplayID builtinID = snap.hasBuiltinDisplay
        ? snap.builtinDisplayID
        : (builtinNum ? (CGDirectDisplayID)builtinNum.unsignedIntValue : kCGNullDirectDisplay);

    BOOL dpAvail = NO;
    BOOL dpHpd = NO;
    BOOL dpExplicitZero = NO;
    queryWujiDpStatus(&dpAvail, &dpHpd, &dpExplicitZero);

    pid_t prevPid = pidNum ? (pid_t)pidNum.intValue : 0;
    BOOL prevPidAlive = (prevPid > 0 && prevPid != getpid() && kill(prevPid, 0) == 0);

    float curBrt = 0.0f;
    BOOL gotCurBrt = [self readBrightness:&curBrt onDisplay:builtinID];
    BOOL builtinDark = (!gotCurBrt || curBrt < kDarkBrightnessThreshold);

    BOOL noExternal = (!snap.hasExternalDisplay || dpExplicitZero || (dpAvail && !dpHpd));
    BOOL shouldRecover = noExternal || (!prevPidAlive && builtinDark);

    if (shouldRecover && builtinID != kCGNullDirectDisplay) {
        BOOL wasMirrored = wasMirroredNum ? wasMirroredNum.boolValue : NO;
        float restoreBrt = sanitizeRestoreBrightness(brtNum ? brtNum.floatValue : kDefaultSavedBrightness);

        _suppressReconfigUntil = NSProcessInfo.processInfo.systemUptime + 0.6;
        if (!wasMirrored) {
            [self unmirrorDisplayForSession:builtinID];
        }
        (void)[self setBrightness:restoreBrt onDisplay:builtinID];

        uint64_t gen = ++_generation;
        __weak typeof(self) weakSelf = self;
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(250 * NSEC_PER_MSEC)),
                       dispatch_get_main_queue(), ^{
            typeof(self) strongSelf = weakSelf;
            if (!strongSelf || strongSelf->_generation != gen ||
                strongSelf->_state != BaldurDisplayModeStateNormal) {
                return;
            }
            (void)[strongSelf setBrightness:restoreBrt onDisplay:builtinID];
        });
        removeStateFile();
        [self notifyChangeWithNotice:@"检测到上次异常退出残留状态，已自动恢复平板内屏" isError:NO];
    } else if (!prevPidAlive) {
        // Stale state file from an exited instance where the internal display is already lit.
        removeStateFile();
    }
}

- (BOOL)enableExternalOnlyModeWithError:(NSString * _Nullable * _Nullable)errorOut {
    if (_transitioning) {
        if (errorOut) *errorOut = @"显示模式切换正在进行中，请稍候";
        return NO;
    }
    if (_state != BaldurDisplayModeStateNormal) {
        return YES;
    }

    if (![self isDisplayServicesReady]) {
        if (errorOut) *errorOut = @"DisplayServices 背光接口不可用，无法关闭平板内屏 WLED";
        return NO;
    }

    // (a) Pre-check: both built-in display and at least one online external display must exist.
    CGDirectDisplayID builtinID = kCGNullDirectDisplay;
    CGDirectDisplayID externalID = kCGNullDirectDisplay;
    BOOL hasBuiltin = NO;
    uint32_t extCount = 0;
    size_t extW = 0;
    size_t extH = 0;
    [self enumerateOnlineDisplaysWithBuiltin:&builtinID
                                  hasBuiltin:&hasBuiltin
                                    external:&externalID
                               externalCount:&extCount
                               externalWidth:&extW
                              externalHeight:&extH];
    (void)extW;
    (void)extH;

    if (!hasBuiltin || builtinID == kCGNullDirectDisplay) {
        if (errorOut) *errorOut = @"未检测到平板内屏，无法开启仅外屏模式";
        return NO;
    }
    if (extCount == 0 || externalID == kCGNullDirectDisplay) {
        if (errorOut) *errorOut = @"未检测到在线的外接显示器，无法开启仅外屏模式";
        return NO;
    }

    BOOL dpAvail = NO;
    BOOL dpHpd = NO;
    BOOL dpExplicitZero = NO;
    queryWujiDpStatus(&dpAvail, &dpHpd, &dpExplicitZero);
    if (dpExplicitZero) {
        if (errorOut) *errorOut = @"检测到外接 DP HPD 为 0，拒绝开启仅外屏模式";
        return NO;
    }

    _transitioning = YES;
    _generation++;

    // (b) Save current built-in brightness (fallback to 0.50f if read fails or < 0.15f)
    //     and record original mirror topology.
    float rawBrt = 0.0f;
    float savedBrt = kDefaultSavedBrightness;
    if ([self readBrightness:&rawBrt onDisplay:builtinID] &&
        rawBrt >= kMinSavedBrightness && rawBrt <= 1.0f) {
        savedBrt = rawBrt;
    }
    BOOL wasBuiltinMirrored = (CGDisplayMirrorsDisplay(builtinID) != kCGNullDirectDisplay);
    BOOL wasExternalMirrored = (CGDisplayMirrorsDisplay(externalID) != kCGNullDirectDisplay);

    // (c) Atomically write /tmp/org.baldur.control.extonly.json before mutating display state.
    if (!writeStateFileAtomically(builtinID, externalID, savedBrt, wasBuiltinMirrored)) {
        _transitioning = NO;
        if (errorOut) *errorOut = @"无法写入恢复状态文件 /tmp/org.baldur.control.extonly.json";
        return NO;
    }

    // (d) Cut built-in WLED hardware backlight first (DisplayServicesSetBrightness -> 0.0f).
    if (![self setBrightness:0.0f onDisplay:builtinID]) {
        removeStateFile();
        _transitioning = NO;
        if (errorOut) *errorOut = @"关闭平板内屏背光失败，已中止切换";
        return NO;
    }

    // (e) Session-scoped CoreGraphics mirroring: externalID becomes mirror master.
    //     Strictly uses kCGConfigureForSession (never persisted across reboot/WS restart).
    _suppressReconfigUntil = NSProcessInfo.processInfo.systemUptime + 0.8;
    CGDisplayConfigRef cfg = NULL;
    CGError cgErr = CGBeginDisplayConfiguration(&cfg);
    if (cgErr == kCGErrorSuccess && cfg != NULL) {
        if (wasExternalMirrored) {
            (void)CGConfigureDisplayMirrorOfDisplay(cfg, externalID, kCGNullDirectDisplay);
        }
        cgErr = CGConfigureDisplayMirrorOfDisplay(cfg, builtinID, externalID);
        if (cgErr == kCGErrorSuccess) {
            cgErr = CGCompleteDisplayConfiguration(cfg, kCGConfigureForSession);
        } else {
            CGCancelDisplayConfiguration(cfg);
        }
    }

    if (cgErr != kCGErrorSuccess) {
        // Immediate rollback: restore built-in backlight + 250ms retry.
        float rollbackBrt = sanitizeRestoreBrightness(savedBrt);
        (void)[self setBrightness:rollbackBrt onDisplay:builtinID];
        uint64_t gen = ++_generation;
        __weak typeof(self) weakSelf = self;
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(250 * NSEC_PER_MSEC)),
                       dispatch_get_main_queue(), ^{
            typeof(self) strongSelf = weakSelf;
            if (!strongSelf || strongSelf->_generation != gen ||
                strongSelf->_state != BaldurDisplayModeStateNormal) {
                return;
            }
            (void)[strongSelf setBrightness:rollbackBrt onDisplay:builtinID];
        });
        removeStateFile();
        _transitioning = NO;
        if (errorOut) {
            *errorOut = [NSString stringWithFormat:@"配置外屏镜像失败（CGError=%d），已自动恢复内屏",
                         (int)cgErr];
        }
        return NO;
    }

    _builtinDisplayID = builtinID;
    _externalDisplayID = externalID;
    _savedBrightness = savedBrt;
    _wasMirrored = wasBuiltinMirrored;
    _startedWithDpHpdHigh = (dpAvail && dpHpd);
    _state = BaldurDisplayModeStatePendingConfirm;
    _confirmSecondsRemaining = kConfirmTimeoutSeconds;
    _transitioning = NO;

    // Re-assert 0.0f WLED brightness after mirror reconfiguration (plus 250ms follow-up)
    // in case CoreBrightness re-applies cached brightness when the mirror set forms.
    (void)[self setBrightness:0.0f onDisplay:builtinID];
    uint64_t darkGen = _generation;
    __weak typeof(self) weakDarkSelf = self;
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(250 * NSEC_PER_MSEC)),
                   dispatch_get_main_queue(), ^{
        typeof(self) strongSelf = weakDarkSelf;
        if (!strongSelf || strongSelf->_generation != darkGen ||
            strongSelf->_state == BaldurDisplayModeStateNormal) {
            return;
        }
        (void)[strongSelf setBrightness:0.0f onDisplay:builtinID];
    });

    // (f) Start 15s non-blocking confirmation countdown panel on Display 2.
    [self showConfirmationPanelOnDisplay:externalID];
    // (g) Start 1s watchdog polling CG online displays & kern.wuji_dp HPD.
    [self startWatchdogTimer];

    [self notifyChangeWithNotice:nil isError:NO];
    return YES;
}

- (void)confirmExternalOnlyMode {
    if (_state != BaldurDisplayModeStatePendingConfirm) return;
    [self stopConfirmTimer];
    [self closeConfirmPanel];
    _confirmSecondsRemaining = 0;
    _state = BaldurDisplayModeStateExternalOnly;
    [self notifyChangeWithNotice:nil isError:NO];
}

- (void)restoreInternalDisplayWithReason:(NSString * _Nullable)reason {
    [self performRestoreSynchronous:NO reason:reason];
}

- (void)restoreSynchronouslyForTerminationWithReason:(NSString * _Nullable)reason {
    [self performRestoreSynchronous:YES reason:reason];
}

- (void)performRestoreSynchronous:(BOOL)synchronous reason:(NSString * _Nullable)reason {
    if (_transitioning) return;
    if (_state == BaldurDisplayModeStateNormal) {
        // Ensure no stale state file remains.
        removeStateFile();
        return;
    }

    _transitioning = YES;
    uint64_t gen = ++_generation;

    CGDirectDisplayID builtinID = _builtinDisplayID;
    if (builtinID == kCGNullDirectDisplay) {
        BOOL hasBuiltin = NO;
        [self enumerateOnlineDisplaysWithBuiltin:&builtinID
                                      hasBuiltin:&hasBuiltin
                                        external:NULL
                                   externalCount:NULL
                                   externalWidth:NULL
                                  externalHeight:NULL];
        (void)hasBuiltin;
    }
    BOOL wasMirrored = _wasMirrored;
    float restoreBrt = sanitizeRestoreBrightness(_savedBrightness);

    [self stopWatchdogTimer];
    [self stopConfirmTimer];
    [self closeConfirmPanel];

    // (a) Restore display topology FIRST (unmirror built-in display if originally unmirrored).
    _suppressReconfigUntil = NSProcessInfo.processInfo.systemUptime + 0.8;
    if (!wasMirrored && builtinID != kCGNullDirectDisplay) {
        [self unmirrorDisplayForSession:builtinID];
    }

    // (b) Restore backlight brightness (>= 0.25f) and schedule a 250ms confirmation write
    //     so CoreBrightness re-attach cannot overwrite brightness back to 0.
    if (builtinID != kCGNullDirectDisplay) {
        (void)[self setBrightness:restoreBrt onDisplay:builtinID];
        if (synchronous) {
            usleep(150000);
            (void)[self setBrightness:restoreBrt onDisplay:builtinID];
        } else {
            __weak typeof(self) weakSelf = self;
            dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(250 * NSEC_PER_MSEC)),
                           dispatch_get_main_queue(), ^{
                typeof(self) strongSelf = weakSelf;
                if (!strongSelf || strongSelf->_generation != gen ||
                    strongSelf->_state != BaldurDisplayModeStateNormal) {
                    return;
                }
                (void)[strongSelf setBrightness:restoreBrt onDisplay:builtinID];
            });
        }
    }

    // (c) Remove /tmp state file and reset runtime state.
    removeStateFile();
    _state = BaldurDisplayModeStateNormal;
    _confirmSecondsRemaining = 0;
    _builtinDisplayID = kCGNullDirectDisplay;
    _externalDisplayID = kCGNullDirectDisplay;
    _wasMirrored = NO;
    _startedWithDpHpdHigh = NO;
    _transitioning = NO;

    if (!synchronous) {
        [self notifyChangeWithNotice:reason isError:NO];
    }
}

#pragma mark - Watchdog & Reconfiguration Monitoring

- (void)startWatchdogTimer {
    [self stopWatchdogTimer];
    dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());
    dispatch_source_set_timer(timer,
                              dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1 * NSEC_PER_SEC)),
                              (uint64_t)(1 * NSEC_PER_SEC),
                              (uint64_t)(100 * NSEC_PER_MSEC));
    __weak typeof(self) weakSelf = self;
    dispatch_source_set_event_handler(timer, ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        [strongSelf evaluateActiveModeHealthFromSource:@"watchdog"];
    });
    _watchdogTimer = timer;
    dispatch_resume(timer);
}

- (void)stopWatchdogTimer {
    if (_watchdogTimer) {
        dispatch_source_cancel(_watchdogTimer);
        _watchdogTimer = nil;
    }
}

- (void)handleDisplayReconfiguration {
    if (_state == BaldurDisplayModeStateNormal) {
        // Still notify UI so external display connection status refreshes promptly.
        [self notifyChangeWithNotice:nil isError:NO];
        return;
    }

    NSTimeInterval now = NSProcessInfo.processInfo.systemUptime;
    if (_transitioning || now < _suppressReconfigUntil) {
        if (!_reconfigDebounceScheduled) {
            _reconfigDebounceScheduled = YES;
            NSTimeInterval delay = fmax(0.2, (_suppressReconfigUntil - now) + 0.05);
            __weak typeof(self) weakSelf = self;
            dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(delay * (double)NSEC_PER_SEC)),
                           dispatch_get_main_queue(), ^{
                typeof(self) strongSelf = weakSelf;
                if (!strongSelf) return;
                strongSelf->_reconfigDebounceScheduled = NO;
                [strongSelf evaluateActiveModeHealthFromSource:@"reconfig-debounced"];
            });
        }
        return;
    }

    if (_reconfigDebounceScheduled) {
        return;
    }
    _reconfigDebounceScheduled = YES;
    __weak typeof(self) weakSelf = self;
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(150 * NSEC_PER_MSEC)),
                   dispatch_get_main_queue(), ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        strongSelf->_reconfigDebounceScheduled = NO;
        [strongSelf evaluateActiveModeHealthFromSource:@"reconfig"];
    });
}

- (void)evaluateActiveModeHealthFromSource:(NSString *)source {
    (void)source;
    if (_state == BaldurDisplayModeStateNormal || _transitioning) {
        return;
    }

    CGDirectDisplayID curBuiltin = kCGNullDirectDisplay;
    CGDirectDisplayID curExt = kCGNullDirectDisplay;
    BOOL hasBuiltin = NO;
    uint32_t extCount = 0;
    [self enumerateOnlineDisplaysWithBuiltin:&curBuiltin
                                  hasBuiltin:&hasBuiltin
                                    external:&curExt
                               externalCount:&extCount
                               externalWidth:NULL
                              externalHeight:NULL];
    (void)curExt;

    BOOL dpAvail = NO;
    BOOL dpHpd = NO;
    BOOL dpExplicitZero = NO;
    queryWujiDpStatus(&dpAvail, &dpHpd, &dpExplicitZero);

    if (dpExplicitZero || (_startedWithDpHpdHigh && dpAvail && !dpHpd)) {
        [self restoreInternalDisplayWithReason:@"检测到外接显示器 DP HPD 断开，已自动恢复平板内屏"];
        return;
    }

    if (extCount == 0) {
        [self restoreInternalDisplayWithReason:@"外接显示器已断开，已自动恢复平板内屏"];
        return;
    }

    CGDirectDisplayID checkBuiltin = hasBuiltin ? curBuiltin : _builtinDisplayID;
    if (checkBuiltin != kCGNullDirectDisplay && !CGDisplayIsInMirrorSet(checkBuiltin)) {
        if (_externalDisplayID == kCGNullDirectDisplay || !CGDisplayIsOnline(_externalDisplayID)) {
            [self restoreInternalDisplayWithReason:@"外接主镜像屏已离线且内屏退出镜像，已自动恢复平板内屏"];
            return;
        }
        if (NSProcessInfo.processInfo.systemUptime > _suppressReconfigUntil + 1.0) {
            [self restoreInternalDisplayWithReason:@"内屏已退出镜像状态，已自动恢复平板内屏"];
            return;
        }
    }
}

#pragma mark - 15-Second Non-Blocking Confirmation Panel

- (NSScreen * _Nullable)screenForDisplayID:(CGDirectDisplayID)displayID {
    NSArray<NSScreen *> *screens = [NSScreen screens];
    for (NSScreen *scr in screens) {
        NSNumber *num = scr.deviceDescription[@"NSScreenNumber"];
        if (num && (CGDirectDisplayID)num.unsignedIntValue == displayID) {
            return scr;
        }
    }
    return [NSScreen mainScreen] ?: screens.firstObject;
}

- (void)showConfirmationPanelOnDisplay:(CGDirectDisplayID)externalID {
    [self closeConfirmPanel];
    [self stopConfirmTimer];

    NSRect frame = NSMakeRect(0, 0, 390, 152);
    BaldurConfirmPanel *panel = [[BaldurConfirmPanel alloc]
        initWithContentRect:frame
                  styleMask:NSWindowStyleMaskTitled
                    backing:NSBackingStoreBuffered
                      defer:NO];
    panel.title = @"仅在外接显示器显示";
    panel.level = NSFloatingWindowLevel;
    panel.hidesOnDeactivate = NO;
    panel.releasedWhenClosed = NO;
    panel.collectionBehavior =
        (NSWindowCollectionBehaviorCanJoinAllSpaces |
         NSWindowCollectionBehaviorMoveToActiveSpace |
         NSWindowCollectionBehaviorFullScreenAuxiliary);

    __weak typeof(self) weakSelf = self;
    panel.onCancelAction = ^{
        [weakSelf restoreInternalDisplayWithReason:@"已取消并恢复平板内屏"];
    };

    NSView *content = [[NSView alloc] initWithFrame:frame];
    NSStackView *stack = [[NSStackView alloc] initWithFrame:NSZeroRect];
    stack.orientation = NSUserInterfaceLayoutOrientationVertical;
    stack.alignment = NSLayoutAttributeLeading;
    stack.spacing = 10.0;
    stack.edgeInsets = NSEdgeInsetsMake(14.0, 16.0, 14.0, 16.0);
    stack.translatesAutoresizingMaskIntoConstraints = NO;

    NSTextField *heading = [NSTextField labelWithString:@"是否保留仅外屏显示（小主机模式）？"];
    heading.font = [NSFont systemFontOfSize:13.5 weight:NSFontWeightSemibold];
    heading.textColor = [NSColor labelColor];
    heading.translatesAutoresizingMaskIntoConstraints = NO;

    NSTextField *body = [NSTextField labelWithString:[self confirmBodyText]];
    body.font = [NSFont systemFontOfSize:12.0 weight:NSFontWeightRegular];
    body.textColor = [NSColor secondaryLabelColor];
    body.usesSingleLineMode = NO;
    body.maximumNumberOfLines = 0;
    body.lineBreakMode = NSLineBreakByWordWrapping;
    body.preferredMaxLayoutWidth = 356.0;
    body.translatesAutoresizingMaskIntoConstraints = NO;
    _confirmBodyLabel = body;

    NSStackView *btnRow = [[NSStackView alloc] initWithFrame:NSZeroRect];
    btnRow.orientation = NSUserInterfaceLayoutOrientationHorizontal;
    btnRow.alignment = NSLayoutAttributeCenterY;
    btnRow.spacing = 10.0;
    btnRow.translatesAutoresizingMaskIntoConstraints = NO;

    NSView *spacer = [[NSView alloc] initWithFrame:NSZeroRect];
    spacer.translatesAutoresizingMaskIntoConstraints = NO;
    [spacer setContentHuggingPriority:NSLayoutPriorityDefaultLow
                       forOrientation:NSLayoutConstraintOrientationHorizontal];

    // Secondary button: explicit click required to keep external-only mode.
    NSButton *keepBtn = [NSButton buttonWithTitle:@"保留仅外屏模式"
                                           target:self
                                           action:@selector(onConfirmKeepClicked:)];
    keepBtn.bezelStyle = NSBezelStylePush;
    keepBtn.translatesAutoresizingMaskIntoConstraints = NO;

    // Default button (Return key): safely cancels and restores the built-in display.
    NSButton *cancelBtn = [NSButton buttonWithTitle:@"取消并恢复内屏"
                                             target:self
                                             action:@selector(onConfirmCancelClicked:)];
    cancelBtn.bezelStyle = NSBezelStylePush;
    cancelBtn.keyEquivalent = @"\r";
    cancelBtn.translatesAutoresizingMaskIntoConstraints = NO;

    [btnRow addArrangedSubview:spacer];
    [btnRow addArrangedSubview:keepBtn];
    [btnRow addArrangedSubview:cancelBtn];

    [stack addArrangedSubview:heading];
    [stack addArrangedSubview:body];
    [stack addArrangedSubview:btnRow];
    [btnRow.widthAnchor constraintEqualToAnchor:stack.widthAnchor constant:-32.0].active = YES;

    [content addSubview:stack];
    [NSLayoutConstraint activateConstraints:@[
        [stack.topAnchor constraintEqualToAnchor:content.topAnchor],
        [stack.leadingAnchor constraintEqualToAnchor:content.leadingAnchor],
        [stack.trailingAnchor constraintEqualToAnchor:content.trailingAnchor],
        [stack.bottomAnchor constraintEqualToAnchor:content.bottomAnchor],
        [stack.widthAnchor constraintEqualToConstant:390.0],
    ]];

    panel.contentView = content;
    [content layoutSubtreeIfNeeded];
    NSSize fit = content.fittingSize;
    CGFloat w = fmax(ceil(fit.width), 390.0);
    CGFloat h = fmax(ceil(fit.height), 140.0);
    [panel setContentSize:NSMakeSize(w, h)];

    NSScreen *targetScreen = [self screenForDisplayID:externalID];
    if (targetScreen) {
        NSRect vis = targetScreen.visibleFrame;
        NSRect pf = panel.frame;
        CGFloat x = vis.origin.x + floor((vis.size.width - pf.size.width) * 0.5);
        CGFloat y = vis.origin.y + floor((vis.size.height - pf.size.height) * 0.5);
        [panel setFrameOrigin:NSMakePoint(x, y)];
    } else {
        [panel center];
    }

    _confirmPanel = panel;
    [panel makeKeyAndOrderFront:nil];
    [NSApp activate];

    dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());
    dispatch_source_set_timer(timer,
                              dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1 * NSEC_PER_SEC)),
                              (uint64_t)(1 * NSEC_PER_SEC),
                              (uint64_t)(50 * NSEC_PER_MSEC));
    dispatch_source_set_event_handler(timer, ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf || strongSelf->_state != BaldurDisplayModeStatePendingConfirm) return;
        strongSelf->_confirmSecondsRemaining--;
        if (strongSelf->_confirmSecondsRemaining <= 0) {
            [strongSelf restoreInternalDisplayWithReason:@"15 秒未确认，已自动恢复平板内屏"];
            return;
        }
        strongSelf->_confirmBodyLabel.stringValue = [strongSelf confirmBodyText];
        [strongSelf notifyChangeWithNotice:nil isError:NO];
    });
    _confirmTimer = timer;
    dispatch_resume(timer);
}

- (NSString *)confirmBodyText {
    return [NSString stringWithFormat:
            @"平板内屏 WLED 背光已关闭并镜像至外接显示器。\n"
            @"若未点击保留，将在 %d 秒后自动恢复平板内屏（按 Enter/Esc 立即恢复）。",
            _confirmSecondsRemaining];
}

- (void)onConfirmKeepClicked:(id)sender {
    (void)sender;
    [self confirmExternalOnlyMode];
}

- (void)onConfirmCancelClicked:(id)sender {
    (void)sender;
    [self restoreInternalDisplayWithReason:@"已取消并恢复平板内屏"];
}

- (void)stopConfirmTimer {
    if (_confirmTimer) {
        dispatch_source_cancel(_confirmTimer);
        _confirmTimer = nil;
    }
}

- (void)closeConfirmPanel {
    if (_confirmPanel) {
        _confirmPanel.onCancelAction = nil;
        [_confirmPanel orderOut:nil];
        _confirmPanel = nil;
        _confirmBodyLabel = nil;
    }
}

@end
