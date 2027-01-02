// SPDX-License-Identifier: BSD-2-Clause-Patent
#import "BaldurDisplayMode.h"
#import "BaldurPrivileged.h"
#import <AppKit/AppKit.h>
#include <IOKit/pwr_mgt/IOPMLib.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>

static const char *kExtOnlyStatePath = "/tmp/org.baldur.control.extonly.json";
static const char *kExtOnlyLockPath = "/tmp/org.baldur.control.extonly.lock";
static const char *kDisplayServicesPath =
    "/System/Library/PrivateFrameworks/DisplayServices.framework/DisplayServices";
static const char *kSkyLightPath =
    "/System/Library/PrivateFrameworks/SkyLight.framework/SkyLight";

static const float kMinSavedBrightness = 0.15f;
static const float kDefaultSavedBrightness = 0.50f;
static const float kMinRestoreBrightness = 0.25f;
static const float kMinVerifiedBrightness = 0.20f;
static const int kConfirmTimeoutSeconds = 15;
static const uint32_t kMaxAutoRecoveryRetries = 20u;
static const uint32_t kMaxStartupScanRetries = 8u;
static const uint64_t kRecoveryMonitorIntervalSec = 2u;
static const double kAutoExtOnlyDebounceSec = 1.0;
static const double kAutoExtOnlyFailureWindowSec = 5.0;
static const double kAutoExtOnlyCooldownSec = 10.0;
static const void *kGuardQueueKey = &kGuardQueueKey;
static NSString *const kBaldurDefaultsPreferExternalOnly = @"BaldurPreferExternalOnly";

typedef int (*BaldurDSGetBrightnessFn)(CGDirectDisplayID display, float *brightness);
typedef int (*BaldurDSSetBrightnessFn)(CGDirectDisplayID display, float brightness);
typedef CGError (*BaldurSLSConfigureDisplayEnabledFn)(CGDisplayConfigRef config,
                                                      CGDirectDisplayID display,
                                                      bool enabled);
typedef CGError (*BaldurSLSGetDisplayListFn)(uint32_t maxDisplays,
                                             CGDirectDisplayID *displays,
                                             uint32_t *displayCount);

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

static double monotonicNowSeconds(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
        return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
    }
    return NSProcessInfo.processInfo.systemUptime;
}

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

static BOOL queryInternalBacklightOffSysctl(int *outVal) {
    int val = 0;
    size_t len = sizeof(val);
    if (sysctlbyname("kern.baldur_internal_backlight_off", &val, &len, NULL, 0) != 0 ||
        len != sizeof(val)) {
        return NO;
    }
    if (outVal) *outVal = val;
    return YES;
}

static BOOL queryDisplayRecoverSeq(uint32_t *outSeq) {
    uint32_t seq = 0;
    size_t len = sizeof(seq);
    if (sysctlbyname("kern.baldur_display_recover_seq", &seq, &len, NULL, 0) != 0 ||
        len != sizeof(seq)) {
        return NO;
    }
    if (outSeq) *outSeq = seq;
    return YES;
}

static BOOL queryButtonsRescueReady(BOOL *outReady) {
    if (outReady) *outReady = NO;
    uint32_t ready = 0;
    size_t len = sizeof(ready);
    if (sysctlbyname("kern.baldur_buttons_rescue_ready", &ready, &len, NULL, 0) != 0 ||
        len != sizeof(ready)) {
        return NO;
    }
    if (outReady) *outReady = (ready == 1u);
    return YES;
}

static int acquireStateFileLock(void) {
    int fd = open(kExtOnlyLockPath, O_CREAT | O_RDWR | O_NOFOLLOW, 0600);
    if (fd < 0) {
        return -1;
    }
    struct stat st;
    if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_uid != getuid()) {
        close(fd);
        return -1;
    }
    while (flock(fd, LOCK_EX) != 0) {
        if (errno == EINTR) continue;
        close(fd);
        return -1;
    }
    return fd;
}

static void releaseStateFileLock(int fd) {
    if (fd >= 0) {
        (void)flock(fd, LOCK_UN);
        close(fd);
    }
}

static NSDictionary * _Nullable readStateFileUnlocked(void) {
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

static NSDictionary * _Nullable readStateFileIfOwned(void) {
    int lockFd = acquireStateFileLock();
    if (lockFd < 0) {
        return readStateFileUnlocked();
    }
    NSDictionary *saved = readStateFileUnlocked();
    releaseStateFileLock(lockFd);
    return saved;
}

static BOOL stateFileOwnedByOtherLiveInstance(NSDictionary * _Nullable saved, NSString *selfUUID) {
    if (!saved) return NO;
    NSString *fileUUID = [saved[@"instanceUUID"] isKindOfClass:[NSString class]] ? saved[@"instanceUUID"] : nil;
    if (fileUUID.length > 0 && [fileUUID isEqualToString:selfUUID]) {
        return NO;
    }
    NSNumber *pidNum = [saved[@"pid"] isKindOfClass:[NSNumber class]] ? saved[@"pid"] : nil;
    pid_t filePid = pidNum ? (pid_t)pidNum.intValue : 0;
    if (filePid <= 0 || filePid == getpid()) {
        return NO;
    }
    return (kill(filePid, 0) == 0);
}

static BOOL writeStateFileAtomically(CGDirectDisplayID builtinID,
                                     CGDirectDisplayID externalID,
                                     float savedBrightness,
                                     CGDirectDisplayID builtinMirrorTarget,
                                     CGDirectDisplayID externalMirrorTarget,
                                     NSString *engineName,
                                     NSString *instanceUUID,
                                     BOOL recovering,
                                     BOOL * _Nullable outBlockedByOtherLive) {
    if (outBlockedByOtherLive) *outBlockedByOtherLive = NO;
    int lockFd = acquireStateFileLock();
    if (lockFd < 0) {
        return NO;
    }

    // Re-check ownership atomically under flock before overwriting.
    NSDictionary *existing = readStateFileUnlocked();
    if (stateFileOwnedByOtherLiveInstance(existing, instanceUUID)) {
        if (outBlockedByOtherLive) *outBlockedByOtherLive = YES;
        releaseStateFileLock(lockFd);
        return NO;
    }

    NSDictionary *payload = @{
        @"active": @YES,
        @"recovering": @(recovering),
        @"engine": engineName ?: @"mirror",
        @"instanceUUID": instanceUUID ?: @"",
        @"builtinID": @((unsigned int)builtinID),
        @"externalID": @((unsigned int)externalID),
        @"savedBrightness": @((double)savedBrightness),
        @"wasMirrored": @(builtinMirrorTarget != kCGNullDirectDisplay),
        @"builtinMirrorTarget": @((unsigned int)builtinMirrorTarget),
        @"externalMirrorTarget": @((unsigned int)externalMirrorTarget),
        @"pid": @((int)getpid()),
        @"timestamp": @((long long)[[NSDate date] timeIntervalSince1970]),
    };

    NSError *jsonErr = nil;
    NSData *data = [NSJSONSerialization dataWithJSONObject:payload options:0 error:&jsonErr];
    if (!data || jsonErr) {
        releaseStateFileLock(lockFd);
        return NO;
    }

    char tmpTemplate[] = "/tmp/org.baldur.control.extonly.XXXXXX";
    int fd = mkstemp(tmpTemplate);
    if (fd < 0) {
        releaseStateFileLock(lockFd);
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
            releaseStateFileLock(lockFd);
            return NO;
        }
        bytes += (size_t)written;
        remaining -= (size_t)written;
    }
    (void)fsync(fd);
    if (close(fd) != 0) {
        unlink(tmpTemplate);
        releaseStateFileLock(lockFd);
        return NO;
    }
    if (rename(tmpTemplate, kExtOnlyStatePath) != 0) {
        unlink(tmpTemplate);
        releaseStateFileLock(lockFd);
        return NO;
    }
    releaseStateFileLock(lockFd);
    return YES;
}

static BOOL removeStateFileWithLock(NSString *selfUUID, BOOL allowDeadOwnerTakeover) {
    int lockFd = acquireStateFileLock();
    if (lockFd < 0) {
        return NO;
    }
    NSDictionary *saved = readStateFileUnlocked();
    if (!saved) {
        releaseStateFileLock(lockFd);
        return YES;
    }
    NSString *fileUUID = [saved[@"instanceUUID"] isKindOfClass:[NSString class]] ? saved[@"instanceUUID"] : nil;
    BOOL sameUUID = (fileUUID.length > 0 && [fileUUID isEqualToString:selfUUID]);
    BOOL deadTakeover = (allowDeadOwnerTakeover && !stateFileOwnedByOtherLiveInstance(saved, selfUUID));
    BOOL removed = NO;
    if (sameUUID || deadTakeover) {
        removed = (unlink(kExtOnlyStatePath) == 0 || errno == ENOENT);
    }
    releaseStateFileLock(lockFd);
    return removed;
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
- (void)handleDisplayReconfigurationOnGuardQueue;
@end

@implementation BaldurDisplayMode {
    dispatch_queue_t _guardQueue;
    BOOL _guardQueueReady;
    NSString *_instanceUUID;

    void *_dsHandle;
    BaldurDSGetBrightnessFn _dsGetBrightness;
    BaldurDSSetBrightnessFn _dsSetBrightness;

    void *_slHandle;
    BaldurSLSConfigureDisplayEnabledFn _slsConfigureDisplayEnabled;
    BaldurSLSGetDisplayListFn _slsGetDisplayList;

    // All fields below are serialized exclusively on _guardQueue.
    BOOL _monitoringStarted;
    BOOL _transitioning;
    BOOL _reconfigDebounceScheduled;
    BOOL _screenAsleep;
    BOOL _ownsStateFile;
    double _suppressReconfigUntilMono;
    double _confirmDeadlineMono;
    uint64_t _generation;

    BaldurDisplayModeState _state;
    BaldurDisplayModeEngine _activeEngine;
    CGDirectDisplayID _builtinDisplayID;
    CGDirectDisplayID _externalDisplayID;
    CGDirectDisplayID _origBuiltinMirrorTarget;
    CGDirectDisplayID _origExternalMirrorTarget;
    float _savedBrightness;
    BOOL _startedWithDpSysctlAvailable;
    BOOL _startedWithDpHpdHigh;
    BOOL _hasInitialRecoverSeq;
    uint32_t _initialRecoverSeq;
    uint32_t _recoveryAttemptCount;
    uint32_t _startupScanAttemptCount;
    double _lastRecoveryAttemptMono;
    NSString *_pendingRecoveryReason;

    dispatch_source_t _watchdogTimer;
    dispatch_source_t _confirmTimer;
    dispatch_source_t _recoveryRetryTimer;
    dispatch_source_t _recoveryMonitorTimer;
    dispatch_source_t _postRecoveryVerifyTimer;
    dispatch_source_t _startupScanTimer;
    dispatch_source_t _autoExtOnlyTimer;
    BOOL _postRecoveryVerifyPending;
    int _confirmSecondsRemaining;

    BOOL _preferExternalOnly;
    BOOL _lastEntryWasAuto;
    double _lastAutoEntryMono;
    double _autoExtOnlyCooldownUntilMono;
    BOOL _suppressAutoExtOnlyUntilUnplug;

    // AppKit UI state (accessed strictly on the main queue).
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
        dispatch_queue_attr_t attr = dispatch_queue_attr_make_with_qos_class(
            DISPATCH_QUEUE_SERIAL, QOS_CLASS_USER_INTERACTIVE, 0);
        _guardQueue = dispatch_queue_create("org.baldur.control.displayguard", attr);
        if (_guardQueue != NULL) {
            dispatch_queue_set_specific(_guardQueue, kGuardQueueKey, (void *)1, NULL);
            _guardQueueReady = YES;
        }
        _instanceUUID = [[NSUUID UUID] UUIDString];
        _state = BaldurDisplayModeStateNormal;
        _activeEngine = BaldurDisplayModeEngineNone;
        _builtinDisplayID = kCGNullDirectDisplay;
        _externalDisplayID = kCGNullDirectDisplay;
        _origBuiltinMirrorTarget = kCGNullDirectDisplay;
        _origExternalMirrorTarget = kCGNullDirectDisplay;
        _savedBrightness = kDefaultSavedBrightness;
        _preferExternalOnly = [[NSUserDefaults standardUserDefaults] boolForKey:kBaldurDefaultsPreferExternalOnly];
        [self loadDisplayServices];
        [self loadSkyLight];
    }
    return self;
}

- (void)runOnGuardQueueSync:(dispatch_block_t)block {
    if (!block) return;
    if (dispatch_get_specific(kGuardQueueKey) != NULL || _guardQueue == NULL) {
        block();
    } else {
        dispatch_sync(_guardQueue, block);
    }
}

- (void)runOnGuardQueueAsync:(dispatch_block_t)block {
    if (!block) return;
    if (_guardQueue != NULL) {
        dispatch_async(_guardQueue, block);
    } else {
        block();
    }
}

- (dispatch_queue_t)guardQueue {
    return _guardQueue;
}

- (void)loadDisplayServices {
    if (_dsHandle != NULL) return;
    _dsHandle = dlopen(kDisplayServicesPath, RTLD_LAZY | RTLD_LOCAL);
    if (_dsHandle != NULL) {
        _dsGetBrightness = (BaldurDSGetBrightnessFn)dlsym(_dsHandle, "DisplayServicesGetBrightness");
        _dsSetBrightness = (BaldurDSSetBrightnessFn)dlsym(_dsHandle, "DisplayServicesSetBrightness");
    }
}

- (void)loadSkyLight {
    if (_slHandle != NULL) return;
    _slHandle = dlopen(kSkyLightPath, RTLD_LAZY | RTLD_LOCAL);
    if (_slHandle != NULL) {
        _slsConfigureDisplayEnabled =
            (BaldurSLSConfigureDisplayEnabledFn)dlsym(_slHandle, "SLSConfigureDisplayEnabled");
        if (_slsConfigureDisplayEnabled == NULL) {
            _slsConfigureDisplayEnabled =
                (BaldurSLSConfigureDisplayEnabledFn)dlsym(_slHandle, "CGSConfigureDisplayEnabled");
        }
        _slsGetDisplayList = (BaldurSLSGetDisplayListFn)dlsym(_slHandle, "SLSGetDisplayList");
        if (_slsGetDisplayList == NULL) {
            _slsGetDisplayList = (BaldurSLSGetDisplayListFn)dlsym(_slHandle, "CGSGetDisplayList");
        }
    }
    if (_slsConfigureDisplayEnabled == NULL) {
        _slsConfigureDisplayEnabled =
            (BaldurSLSConfigureDisplayEnabledFn)dlsym(RTLD_DEFAULT, "CGSConfigureDisplayEnabled");
    }
    if (_slsGetDisplayList == NULL) {
        _slsGetDisplayList =
            (BaldurSLSGetDisplayListFn)dlsym(RTLD_DEFAULT, "CGSGetDisplayList");
    }
}

- (BOOL)isDisplayServicesReady {
    return (_dsSetBrightness != NULL && _dsGetBrightness != NULL);
}

// P1-5: Route A requires BOTH SLSConfigureDisplayEnabled and SLSGetDisplayList
// so disabled built-in displays can always be enumerated and re-enabled.
- (BOOL)isSkyLightReady {
    return (_slsConfigureDisplayEnabled != NULL && _slsGetDisplayList != NULL);
}

- (BaldurDisplayModeState)state {
    __block BaldurDisplayModeState st = BaldurDisplayModeStateNormal;
    [self runOnGuardQueueSync:^{
        st = self->_state;
    }];
    return st;
}

- (BaldurDisplayModeEngine)activeEngine {
    __block BaldurDisplayModeEngine eng = BaldurDisplayModeEngineNone;
    [self runOnGuardQueueSync:^{
        eng = self->_activeEngine;
    }];
    return eng;
}

- (BOOL)isExternalOnlyActive {
    return (self.state != BaldurDisplayModeStateNormal);
}

- (BOOL)preferExternalOnlyWhenConnected {
    __block BOOL prefer = NO;
    [self runOnGuardQueueSync:^{
        prefer = self->_preferExternalOnly;
    }];
    return prefer;
}

- (void)setPreferExternalOnlyWhenConnected:(BOOL)prefer {
    [self runOnGuardQueueSync:^{
        self->_preferExternalOnly = prefer;
        [[NSUserDefaults standardUserDefaults] setBool:prefer forKey:kBaldurDefaultsPreferExternalOnly];
        self->_suppressAutoExtOnlyUntilUnplug = NO;
        if (!prefer) {
            [self stopAutoExtOnlyTimerLocked];
        }
    }];
}

- (BOOL)isExternalDpDisconnectedLocked {
    BOOL dpAvail = NO;
    BOOL dpHpd = NO;
    BOOL dpExplicitZero = NO;
    queryWujiDpStatus(&dpAvail, &dpHpd, &dpExplicitZero);
    return (dpAvail && (!dpHpd || dpExplicitZero)) ||
           (_startedWithDpSysctlAvailable && !dpAvail);
}

- (BOOL)shouldBypassScreenAsleepForRecoveryLocked {
    if ([self isExternalDpDisconnectedLocked]) {
        return YES;
    }
    CGDirectDisplayID builtinID = [self findBuiltinDisplayIDIncludingDisabledLocked:_builtinDisplayID];
    if (builtinID != kCGNullDirectDisplay &&
        (!CGDisplayIsOnline(builtinID) || !CGDisplayIsActive(builtinID))) {
        return YES;
    }
    return NO;
}

- (void)stopAutoExtOnlyTimerLocked {
    if (_autoExtOnlyTimer) {
        dispatch_source_cancel(_autoExtOnlyTimer);
        _autoExtOnlyTimer = nil;
    }
}

- (void)scheduleAutoExternalOnlyIfEligibleLockedWithDelay:(double)delaySec {
    if (_guardQueue == NULL) return;

    CGDirectDisplayID externalID = kCGNullDirectDisplay;
    uint32_t extCount = 0;
    (void)[self enumerateOnlineDisplaysLockedWithBuiltin:NULL
                                              hasBuiltin:NULL
                                                external:&externalID
                                           externalCount:&extCount
                                           externalWidth:NULL
                                          externalHeight:NULL];
    BOOL dpAvail = NO;
    BOOL dpHpd = NO;
    BOOL dpExplicitZero = NO;
    queryWujiDpStatus(&dpAvail, &dpHpd, &dpExplicitZero);
    BOOL dpDown = (dpAvail && (!dpHpd || dpExplicitZero));

    if (extCount == 0 || externalID == kCGNullDirectDisplay || dpDown) {
        _suppressAutoExtOnlyUntilUnplug = NO;
        [self stopAutoExtOnlyTimerLocked];
        return;
    }

    if (_state != BaldurDisplayModeStateNormal ||
        !_preferExternalOnly ||
        _screenAsleep ||
        _transitioning ||
        _suppressAutoExtOnlyUntilUnplug) {
        [self stopAutoExtOnlyTimerLocked];
        return;
    }

    double now = monotonicNowSeconds();
    double remainingCooldown = _autoExtOnlyCooldownUntilMono - now;
    double effectiveDelay = fmax(delaySec, remainingCooldown);
    if (effectiveDelay < 0.1) effectiveDelay = 0.1;

    [self stopAutoExtOnlyTimerLocked];
    dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, _guardQueue);
    if (!timer) return;
    dispatch_source_set_timer(timer,
                              dispatch_time(DISPATCH_TIME_NOW, (int64_t)(effectiveDelay * (double)NSEC_PER_SEC)),
                              DISPATCH_TIME_FOREVER,
                              (uint64_t)(100 * NSEC_PER_MSEC));
    __weak typeof(self) weakSelf = self;
    dispatch_source_set_event_handler(timer, ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        [strongSelf stopAutoExtOnlyTimerLocked];

        if (strongSelf->_state != BaldurDisplayModeStateNormal ||
            !strongSelf->_preferExternalOnly ||
            strongSelf->_screenAsleep ||
            strongSelf->_transitioning ||
            strongSelf->_suppressAutoExtOnlyUntilUnplug) {
            return;
        }
        if (monotonicNowSeconds() < strongSelf->_autoExtOnlyCooldownUntilMono) {
            return;
        }
        if (![strongSelf isDisplayServicesReady] || !strongSelf->_guardQueueReady) {
            return;
        }

        CGDirectDisplayID curBuiltin = kCGNullDirectDisplay;
        CGDirectDisplayID curExternal = kCGNullDirectDisplay;
        BOOL curHasBuiltin = NO;
        uint32_t curExtCount = 0;
        (void)[strongSelf enumerateOnlineDisplaysLockedWithBuiltin:&curBuiltin
                                                        hasBuiltin:&curHasBuiltin
                                                          external:&curExternal
                                                     externalCount:&curExtCount
                                                     externalWidth:NULL
                                                    externalHeight:NULL];
        if (!curHasBuiltin || curBuiltin == kCGNullDirectDisplay || !CGDisplayIsOnline(curBuiltin)) {
            return;
        }
        if (curExtCount == 0 || curExternal == kCGNullDirectDisplay ||
            !CGDisplayIsOnline(curExternal) || !CGDisplayIsActive(curExternal)) {
            return;
        }

        BOOL curDpAvail = NO;
        BOOL curDpHpd = NO;
        BOOL curDpExplicitZero = NO;
        queryWujiDpStatus(&curDpAvail, &curDpHpd, &curDpExplicitZero);
        if (curDpAvail && (!curDpHpd || curDpExplicitZero)) {
            return;
        }

        if (![strongSelf enableExternalOnlyModeWithConfirm:NO error:NULL]) {
            strongSelf->_autoExtOnlyCooldownUntilMono = monotonicNowSeconds() + kAutoExtOnlyCooldownSec;
            strongSelf->_suppressAutoExtOnlyUntilUnplug = YES;
        }
    });
    _autoExtOnlyTimer = timer;
    dispatch_resume(timer);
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
    // Dispatch directly onto _guardQueue — never blocked by AppKit main queue stalls.
    [mgr runOnGuardQueueAsync:^{
        [mgr handleDisplayReconfigurationOnGuardQueue];
    }];
}

- (void)startMonitoringAndRecoverIfNeeded {
    [self runOnGuardQueueSync:^{
        if (!self->_monitoringStarted) {
            CGError regErr = CGDisplayRegisterReconfigurationCallback(baldurDisplayReconfigCallback,
                                                                      (__bridge void *)self);
            if (regErr == kCGErrorSuccess) {
                self->_monitoringStarted = YES;
            }
        }
        [self recoverFromCrashStateIfNeededLocked];
        if (self->_state == BaldurDisplayModeStateNormal &&
            self->_preferExternalOnly &&
            !self->_screenAsleep &&
            !self->_transitioning &&
            !self->_suppressAutoExtOnlyUntilUnplug) {
            [self scheduleAutoExternalOnlyIfEligibleLockedWithDelay:kAutoExtOnlyDebounceSec];
        }
    }];
}

- (void)setScreenAsleep:(BOOL)asleep {
    [self runOnGuardQueueAsync:^{
        BOOL wasAsleep = self->_screenAsleep;
        self->_screenAsleep = asleep;
        if (asleep) {
            [self stopAutoExtOnlyTimerLocked];
            if (self->_state == BaldurDisplayModeStatePendingConfirm ||
                self->_state == BaldurDisplayModeStateExternalOnly) {
                // Immediately check whether ScreensDidSleep was caused by HDMI unplug
                // (0 active displays under Route A) so recovery starts right away.
                [self evaluateActiveModeHealthLockedFromSource:@"screen-sleep"];
            }
        } else if (wasAsleep) {
            // On screen wake, immediately re-verify health or retry pending recovery (P1-6).
            if (self->_state == BaldurDisplayModeStateRecovering) {
                [self stopPostRecoveryVerifyTimerLocked];
                if (![self attemptRecoveryLockedWithReason:self->_pendingRecoveryReason
                                            clearStateFile:YES
                                               synchronous:NO]) {
                    [self scheduleRecoveryRetryLocked];
                }
            } else if (self->_state == BaldurDisplayModeStatePendingConfirm ||
                       self->_state == BaldurDisplayModeStateExternalOnly) {
                [self evaluateActiveModeHealthLockedFromSource:@"screen-wake"];
            } else {
                if (![self scanForOrphanDisabledBuiltinLockedFromSource:@"screen-wake"
                                                          slsEnumFailed:NULL] &&
                    self->_preferExternalOnly &&
                    !self->_suppressAutoExtOnlyUntilUnplug &&
                    !self->_transitioning) {
                    [self scheduleAutoExternalOnlyIfEligibleLockedWithDelay:kAutoExtOnlyDebounceSec];
                }
            }
        }
    }];
}

#pragma mark - Pure C Display Enumeration & Configuration Helpers (_guardQueue)

- (BOOL)isPlausiblePhysicalExternalDisplay:(CGDirectDisplayID)did {
    if (did == kCGNullDirectDisplay) return NO;
    if (CGDisplayIsBuiltin(did)) return NO;
    if (!CGDisplayIsOnline(did)) return NO;
    size_t w = CGDisplayPixelsWide(did);
    size_t h = CGDisplayPixelsHigh(did);
    if (w == 0 || h == 0) return NO;
    return YES;
}

- (BOOL)enumerateOnlineDisplaysLockedWithBuiltin:(CGDirectDisplayID * _Nullable)outBuiltin
                                      hasBuiltin:(BOOL * _Nullable)outHasBuiltin
                                        external:(CGDirectDisplayID * _Nullable)outExternal
                                   externalCount:(uint32_t * _Nullable)outExtCount
                                   externalWidth:(size_t * _Nullable)outExtWidth
                                  externalHeight:(size_t * _Nullable)outExtHeight {
    if (outBuiltin) *outBuiltin = kCGNullDirectDisplay;
    if (outHasBuiltin) *outHasBuiltin = NO;
    if (outExternal) *outExternal = kCGNullDirectDisplay;
    if (outExtCount) *outExtCount = 0;
    if (outExtWidth) *outExtWidth = 0;
    if (outExtHeight) *outExtHeight = 0;

    CGDirectDisplayID displays[16];
    uint32_t count = 0;
    if (CGGetOnlineDisplayList(16, displays, &count) != kCGErrorSuccess) {
        return NO;
    }

    uint32_t extCount = 0;
    CGDirectDisplayID lockedExt = kCGNullDirectDisplay;
    CGDirectDisplayID bestActivePhysExt = kCGNullDirectDisplay;
    CGDirectDisplayID bestPhysExt = kCGNullDirectDisplay;
    CGDirectDisplayID firstExt = kCGNullDirectDisplay;
    CGDirectDisplayID foundBuiltin = kCGNullDirectDisplay;
    BOOL hasBuiltin = NO;

    for (uint32_t i = 0; i < count && i < 16; i++) {
        CGDirectDisplayID did = displays[i];
        if (!CGDisplayIsOnline(did)) continue;
        if (CGDisplayIsBuiltin(did)) {
            if (!hasBuiltin) {
                foundBuiltin = did;
                hasBuiltin = YES;
            }
        } else if ([self isPlausiblePhysicalExternalDisplay:did]) {
            extCount++;
            if (firstExt == kCGNullDirectDisplay) {
                firstExt = did;
            }
            if (_externalDisplayID != kCGNullDirectDisplay && did == _externalDisplayID) {
                lockedExt = did;
            }
            BOOL hasVendor = (CGDisplayVendorNumber(did) != 0);
            if (hasVendor && bestPhysExt == kCGNullDirectDisplay) {
                bestPhysExt = did;
            }
            if (hasVendor && CGDisplayIsActive(did) && bestActivePhysExt == kCGNullDirectDisplay) {
                bestActivePhysExt = did;
            }
        }
    }

    CGDirectDisplayID chosenExt = lockedExt;
    if (chosenExt == kCGNullDirectDisplay) chosenExt = bestActivePhysExt;
    if (chosenExt == kCGNullDirectDisplay) chosenExt = bestPhysExt;
    if (chosenExt == kCGNullDirectDisplay) chosenExt = firstExt;

    if (outBuiltin) *outBuiltin = foundBuiltin;
    if (outHasBuiltin) *outHasBuiltin = hasBuiltin;
    if (outExternal) *outExternal = chosenExt;
    if (outExtCount) *outExtCount = extCount;
    if (chosenExt != kCGNullDirectDisplay) {
        if (outExtWidth) *outExtWidth = CGDisplayPixelsWide(chosenExt);
        if (outExtHeight) *outExtHeight = CGDisplayPixelsHigh(chosenExt);
    }
    return (count > 0);
}

- (uint32_t)activeExternalDisplayCountLocked {
    CGDirectDisplayID displays[16];
    uint32_t count = 0;
    if (CGGetActiveDisplayList(16, displays, &count) != kCGErrorSuccess) {
        return 0;
    }
    uint32_t extCount = 0;
    for (uint32_t i = 0; i < count && i < 16; i++) {
        if (!CGDisplayIsBuiltin(displays[i]) && CGDisplayIsOnline(displays[i])) {
            extCount++;
        }
    }
    return extCount;
}

- (CGDirectDisplayID)findBuiltinDisplayIDIncludingDisabledLocked:(CGDirectDisplayID)fallbackID {
    if (_slsGetDisplayList != NULL) {
        CGDirectDisplayID displays[16];
        uint32_t count = 0;
        if (_slsGetDisplayList(16, displays, &count) == kCGErrorSuccess) {
            for (uint32_t i = 0; i < count && i < 16; i++) {
                if (CGDisplayIsBuiltin(displays[i])) {
                    return displays[i];
                }
            }
        }
    }
    CGDirectDisplayID onlineBuiltin = kCGNullDirectDisplay;
    BOOL hasOnlineBuiltin = NO;
    (void)[self enumerateOnlineDisplaysLockedWithBuiltin:&onlineBuiltin
                                              hasBuiltin:&hasOnlineBuiltin
                                                external:NULL
                                           externalCount:NULL
                                           externalWidth:NULL
                                          externalHeight:NULL];
    if (hasOnlineBuiltin && onlineBuiltin != kCGNullDirectDisplay) {
        return onlineBuiltin;
    }
    return fallbackID;
}

- (BaldurDisplayModeSnapshot)currentSnapshotLocked {
    BaldurDisplayModeSnapshot snap;
    memset(&snap, 0, sizeof(snap));
    snap.state = _state;
    snap.engine = _activeEngine;
    snap.kernelDecoupled = queryDisplayRecoverSeq(NULL);
    BOOL btnReady = NO;
    BOOL btnSysctlOk = queryButtonsRescueReady(&btnReady);
    snap.buttonsRescueReady = (btnSysctlOk && btnReady);
    snap.skyLightAvailable = [self isSkyLightReady];
    snap.guardQueueReady = _guardQueueReady;
    snap.builtinDisplayID = kCGNullDirectDisplay;
    snap.externalDisplayID = kCGNullDirectDisplay;
    snap.displayServicesAvailable = [self isDisplayServicesReady];
    snap.confirmSecondsRemaining = _confirmSecondsRemaining;
    snap.screenAsleep = _screenAsleep;

    (void)[self enumerateOnlineDisplaysLockedWithBuiltin:&snap.builtinDisplayID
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
    snap.dpHpdHigh = (dpHpd && !dpHpdZero);
    return snap;
}

- (BaldurDisplayModeSnapshot)currentSnapshot {
    __block BaldurDisplayModeSnapshot snap;
    memset(&snap, 0, sizeof(snap));
    [self runOnGuardQueueSync:^{
        snap = [self currentSnapshotLocked];
    }];
    return snap;
}

- (void)notifyChangeLockedWithNotice:(NSString * _Nullable)notice isError:(BOOL)isError {
    BaldurDisplayModeSnapshot snap = [self currentSnapshotLocked];
    NSString *noticeCopy = [notice copy];
    __weak typeof(self) weakSelf = self;
    dispatch_async(dispatch_get_main_queue(), ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        BaldurDisplayModeChangeBlock cb = strongSelf.onStateChange;
        if (cb) {
            cb(snap, noticeCopy, isError);
        }
    });
}

- (BOOL)setBrightnessLocked:(float)value onDisplay:(CGDirectDisplayID)displayID {
    BaldurDSSetBrightnessFn fn = _dsSetBrightness;
    if (!fn || displayID == kCGNullDirectDisplay) {
        return NO;
    }
    dispatch_semaphore_t sem = dispatch_semaphore_create(0);
    __block int rc = -1;
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
        rc = fn(displayID, value);
        dispatch_semaphore_signal(sem);
    });
    if (dispatch_semaphore_wait(sem, dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1500 * NSEC_PER_MSEC))) != 0) {
        NSLog(@"BaldurDisplayMode: DisplayServicesSetBrightness timed out after 1500ms (corebrightnessd stalled)");
        return NO;
    }
    return (rc == 0);
}

- (BOOL)readBrightnessLocked:(float *)outValue onDisplay:(CGDirectDisplayID)displayID {
    BaldurDSGetBrightnessFn fn = _dsGetBrightness;
    if (!fn || !outValue || displayID == kCGNullDirectDisplay) {
        return NO;
    }
    dispatch_semaphore_t sem = dispatch_semaphore_create(0);
    __block int rc = -1;
    __block float v = 0.0f;
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
        float tmp = 0.0f;
        rc = fn(displayID, &tmp);
        v = tmp;
        dispatch_semaphore_signal(sem);
    });
    if (dispatch_semaphore_wait(sem, dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1500 * NSEC_PER_MSEC))) != 0) {
        NSLog(@"BaldurDisplayMode: DisplayServicesGetBrightness timed out after 1500ms (corebrightnessd stalled)");
        return NO;
    }
    if (rc != 0 || !isfinite(v)) {
        return NO;
    }
    *outValue = v;
    return YES;
}

// P0-2: Brightness recovery verification requires getter success AND readback >= 0.20f,
// with safe fallback to verified hardware sysctl (kern.baldur_internal_backlight_off == 0)
// if CoreBrightness XPC is temporarily stalled so BaldurControl never deadlocks.
- (BOOL)verifyBrightnessLitLockedOnDisplay:(CGDirectDisplayID)displayID {
    float rb = 0.0f;
    if ([self readBrightnessLocked:&rb onDisplay:displayID]) {
        return (isfinite(rb) && rb >= kMinVerifiedBrightness);
    }
    int blOff = 1;
    if (queryInternalBacklightOffSysctl(&blOff) && blOff == 0 &&
        displayID != kCGNullDirectDisplay && CGDisplayIsOnline(displayID)) {
        return YES;
    }
    return NO;
}

- (BOOL)enableDisplayForSessionLocked:(CGDirectDisplayID)displayID {
    if (!_slsConfigureDisplayEnabled || displayID == kCGNullDirectDisplay) {
        return NO;
    }
    CGDisplayConfigRef cfg = NULL;
    CGError err = CGBeginDisplayConfiguration(&cfg);
    if (err != kCGErrorSuccess || cfg == NULL) {
        return NO;
    }
    err = _slsConfigureDisplayEnabled(cfg, displayID, true);
    if (err != kCGErrorSuccess) {
        CGCancelDisplayConfiguration(cfg);
        return NO;
    }
    err = CGCompleteDisplayConfiguration(cfg, kCGConfigureForSession);
    return (err == kCGErrorSuccess);
}

// P1-7: Strictly verifies the resulting directed mirror / extended-desktop topology.
- (BOOL)verifyDirectedMirrorTopologyLockedForBuiltin:(CGDirectDisplayID)builtinID
                                            external:(CGDirectDisplayID)externalID
                                 builtinMirrorTarget:(CGDirectDisplayID)origBuiltinTarget
                                externalMirrorTarget:(CGDirectDisplayID)origExternalTarget {
    if (builtinID == kCGNullDirectDisplay || !CGDisplayIsOnline(builtinID)) {
        return NO;
    }

    BOOL wantBuiltinMirror = (origBuiltinTarget != kCGNullDirectDisplay &&
                              origBuiltinTarget != builtinID &&
                              CGDisplayIsOnline(origBuiltinTarget));
    BOOL wantExternalMirror = (!wantBuiltinMirror &&
                               externalID != kCGNullDirectDisplay &&
                               origExternalTarget != kCGNullDirectDisplay &&
                               origExternalTarget != externalID &&
                               CGDisplayIsOnline(externalID) &&
                               CGDisplayIsOnline(origExternalTarget));

    if (wantBuiltinMirror) {
        // Target mirror master MUST be active and built-in MUST mirror it.
        return (CGDisplayIsActive(origBuiltinTarget) &&
                CGDisplayMirrorsDisplay(builtinID) == origBuiltinTarget);
    }
    if (wantExternalMirror) {
        return (CGDisplayIsActive(builtinID) &&
                CGDisplayMirrorsDisplay(builtinID) == kCGNullDirectDisplay &&
                CGDisplayIsActive(origExternalTarget) &&
                CGDisplayMirrorsDisplay(externalID) == origExternalTarget);
    }

    // Extended desktop: built-in must be active, unmirrored, AND no online external
    // display may still mirror built-in.
    if (!CGDisplayIsActive(builtinID) ||
        CGDisplayMirrorsDisplay(builtinID) != kCGNullDirectDisplay) {
        return NO;
    }
    if (externalID != kCGNullDirectDisplay && CGDisplayIsOnline(externalID) &&
        CGDisplayMirrorsDisplay(externalID) == builtinID) {
        return NO;
    }
    CGDirectDisplayID online[16];
    uint32_t onlineCount = 0;
    if (CGGetOnlineDisplayList(16, online, &onlineCount) == kCGErrorSuccess) {
        for (uint32_t i = 0; i < onlineCount && i < 16; i++) {
            CGDirectDisplayID did = online[i];
            if (did != builtinID && CGDisplayIsOnline(did) &&
                CGDisplayMirrorsDisplay(did) == builtinID) {
                return NO;
            }
        }
    }
    return YES;
}

// Restores the saved directed mirror relationship (P1-7) and verifies the resulting topology.
- (BOOL)restoreDirectedMirrorTopologyLockedForBuiltin:(CGDirectDisplayID)builtinID
                                             external:(CGDirectDisplayID)externalID
                                  builtinMirrorTarget:(CGDirectDisplayID)origBuiltinTarget
                                 externalMirrorTarget:(CGDirectDisplayID)origExternalTarget {
    if (builtinID == kCGNullDirectDisplay) return NO;

    BOOL wantBuiltinMirror = (origBuiltinTarget != kCGNullDirectDisplay &&
                              origBuiltinTarget != builtinID &&
                              CGDisplayIsOnline(origBuiltinTarget));
    BOOL wantExternalMirror = (!wantBuiltinMirror &&
                               externalID != kCGNullDirectDisplay &&
                               origExternalTarget != kCGNullDirectDisplay &&
                               origExternalTarget != externalID &&
                               CGDisplayIsOnline(externalID) &&
                               CGDisplayIsOnline(origExternalTarget));

    CGDisplayConfigRef cfg = NULL;
    CGError err = CGBeginDisplayConfiguration(&cfg);
    if (err != kCGErrorSuccess || cfg == NULL) {
        return NO;
    }

    if (wantBuiltinMirror) {
        if (CGDisplayMirrorsDisplay(origBuiltinTarget) != kCGNullDirectDisplay) {
            err = CGConfigureDisplayMirrorOfDisplay(cfg, origBuiltinTarget, kCGNullDirectDisplay);
        }
        if (err == kCGErrorSuccess) {
            err = CGConfigureDisplayMirrorOfDisplay(cfg, builtinID, origBuiltinTarget);
        }
    } else if (wantExternalMirror) {
        if (CGDisplayMirrorsDisplay(builtinID) != kCGNullDirectDisplay) {
            err = CGConfigureDisplayMirrorOfDisplay(cfg, builtinID, kCGNullDirectDisplay);
        }
        if (err == kCGErrorSuccess && origExternalTarget != builtinID &&
            CGDisplayMirrorsDisplay(origExternalTarget) != kCGNullDirectDisplay) {
            err = CGConfigureDisplayMirrorOfDisplay(cfg, origExternalTarget, kCGNullDirectDisplay);
        }
        if (err == kCGErrorSuccess) {
            err = CGConfigureDisplayMirrorOfDisplay(cfg, externalID, origExternalTarget);
        }
    } else {
        if (CGDisplayMirrorsDisplay(builtinID) != kCGNullDirectDisplay) {
            err = CGConfigureDisplayMirrorOfDisplay(cfg, builtinID, kCGNullDirectDisplay);
        }
        if (err == kCGErrorSuccess && externalID != kCGNullDirectDisplay &&
            CGDisplayIsOnline(externalID) && CGDisplayMirrorsDisplay(externalID) == builtinID) {
            err = CGConfigureDisplayMirrorOfDisplay(cfg, externalID, kCGNullDirectDisplay);
        }
        if (err == kCGErrorSuccess) {
            CGDirectDisplayID online[16];
            uint32_t onlineCount = 0;
            if (CGGetOnlineDisplayList(16, online, &onlineCount) == kCGErrorSuccess) {
                for (uint32_t i = 0; i < onlineCount && i < 16 && err == kCGErrorSuccess; i++) {
                    CGDirectDisplayID did = online[i];
                    if (did != builtinID && did != externalID && CGDisplayIsOnline(did) &&
                        CGDisplayMirrorsDisplay(did) == builtinID) {
                        err = CGConfigureDisplayMirrorOfDisplay(cfg, did, kCGNullDirectDisplay);
                    }
                }
            }
        }
    }

    if (err != kCGErrorSuccess) {
        CGCancelDisplayConfiguration(cfg);
        return NO;
    }
    err = CGCompleteDisplayConfiguration(cfg, kCGConfigureForSession);
    if (err != kCGErrorSuccess) {
        return NO;
    }

    return [self verifyDirectedMirrorTopologyLockedForBuiltin:builtinID
                                                     external:externalID
                                          builtinMirrorTarget:origBuiltinTarget
                                         externalMirrorTarget:origExternalTarget];
}

- (void)removeStateFileIfOwnedLockedWithDeadTakeover:(BOOL)allowDeadTakeover {
    if (removeStateFileWithLock(_instanceUUID, allowDeadTakeover)) {
        _ownsStateFile = NO;
    }
}

#pragma mark - L4 Crash & Orphan Recovery (_guardQueue)

- (void)stopStartupScanTimerLocked {
    if (_startupScanTimer) {
        dispatch_source_cancel(_startupScanTimer);
        _startupScanTimer = nil;
    }
}

- (void)scheduleStartupScanRetryLocked {
    if (_startupScanAttemptCount >= kMaxStartupScanRetries) {
        return;
    }
    [self stopStartupScanTimerLocked];
    static const uint64_t kDelaysMs[4] = { 500u, 1000u, 2000u, 3000u };
    uint32_t idx = (_startupScanAttemptCount < 4u) ? _startupScanAttemptCount : 3u;
    uint64_t delayNs = kDelaysMs[idx] * NSEC_PER_MSEC;
    _startupScanAttemptCount++;

    dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, _guardQueue);
    if (!timer) return;
    dispatch_source_set_timer(timer,
                              dispatch_time(DISPATCH_TIME_NOW, (int64_t)delayNs),
                              DISPATCH_TIME_FOREVER,
                              (uint64_t)(50 * NSEC_PER_MSEC));
    __weak typeof(self) weakSelf = self;
    dispatch_source_set_event_handler(timer, ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        [strongSelf stopStartupScanTimerLocked];
        if (strongSelf->_state == BaldurDisplayModeStateNormal) {
            [strongSelf recoverFromCrashStateIfNeededLocked];
        }
    });
    _startupScanTimer = timer;
    dispatch_resume(timer);
}

- (BOOL)scanForOrphanDisabledBuiltinLockedFromSource:(NSString *)source
                                       slsEnumFailed:(BOOL * _Nullable)outSlsEnumFailed {
    (void)source;
    if (outSlsEnumFailed) *outSlsEnumFailed = NO;
    if (_state != BaldurDisplayModeStateNormal || _transitioning) {
        return NO;
    }
    if (_slsGetDisplayList == NULL || _slsConfigureDisplayEnabled == NULL) {
        return NO;
    }

    uint32_t activeExtCount = [self activeExternalDisplayCountLocked];
    BOOL dpAvail = NO;
    BOOL dpHpd = NO;
    BOOL dpExplicitZero = NO;
    queryWujiDpStatus(&dpAvail, &dpHpd, &dpExplicitZero);
    BOOL dpDisconnected = (dpAvail && (!dpHpd || dpExplicitZero));
    BOOL noActiveExternal = (activeExtCount == 0) || dpDisconnected;
    // Allow scanning during _screenAsleep when activeExternalDisplayCount == 0 or DP is
    // disconnected (unplugging HDMI while built-in is disabled fires ScreensDidSleep).
    if (!noActiveExternal) {
        return NO;
    }

    CGDirectDisplayID displays[16];
    uint32_t count = 0;
    if (_slsGetDisplayList(16, displays, &count) != kCGErrorSuccess) {
        if (outSlsEnumFailed) *outSlsEnumFailed = YES;
        return NO;
    }

    for (uint32_t i = 0; i < count && i < 16; i++) {
        CGDirectDisplayID did = displays[i];
        if (CGDisplayIsBuiltin(did) && (!CGDisplayIsOnline(did) || !CGDisplayIsActive(did))) {
            _activeEngine = BaldurDisplayModeEngineSkyLight;
            _builtinDisplayID = did;
            _externalDisplayID = kCGNullDirectDisplay;
            _origBuiltinMirrorTarget = kCGNullDirectDisplay;
            _origExternalMirrorTarget = kCGNullDirectDisplay;
            _savedBrightness = kDefaultSavedBrightness;
            _ownsStateFile = NO;
            [self beginRecoveryLockedWithReason:@"检测到无活跃外屏且平板内屏处于禁用状态，已自动拉回内屏"
                                    synchronous:NO
                                allowFromNormal:YES
                                       isUnplug:YES];
            return YES;
        }
    }
    return NO;
}

- (void)recoverFromCrashStateIfNeededLocked {
    NSDictionary *saved = readStateFileIfOwned();
    BOOL startedFileRecovery = NO;

    if (saved) {
        BOOL otherLiveOwner = stateFileOwnedByOtherLiveInstance(saved, _instanceUUID);
        NSNumber *activeNum = [saved[@"active"] isKindOfClass:[NSNumber class]] ? saved[@"active"] : nil;
        NSNumber *recoveringNum = [saved[@"recovering"] isKindOfClass:[NSNumber class]] ? saved[@"recovering"] : nil;
        NSNumber *builtinNum = [saved[@"builtinID"] isKindOfClass:[NSNumber class]] ? saved[@"builtinID"] : nil;
        NSNumber *externalNum = [saved[@"externalID"] isKindOfClass:[NSNumber class]] ? saved[@"externalID"] : nil;
        NSNumber *brtNum = [saved[@"savedBrightness"] isKindOfClass:[NSNumber class]] ? saved[@"savedBrightness"] : nil;
        NSNumber *wasMirroredNum = [saved[@"wasMirrored"] isKindOfClass:[NSNumber class]] ? saved[@"wasMirrored"] : nil;
        NSNumber *bMirrorNum = [saved[@"builtinMirrorTarget"] isKindOfClass:[NSNumber class]] ? saved[@"builtinMirrorTarget"] : nil;
        NSNumber *eMirrorNum = [saved[@"externalMirrorTarget"] isKindOfClass:[NSNumber class]] ? saved[@"externalMirrorTarget"] : nil;
        NSString *engineStr = [saved[@"engine"] isKindOfClass:[NSString class]] ? saved[@"engine"] : nil;
        BOOL isSkyLight = [engineStr isEqualToString:@"skylight"];

        if (activeNum && !activeNum.boolValue) {
            if (!otherLiveOwner) {
                (void)removeStateFileWithLock(_instanceUUID, YES);
            }
        } else {
            CGDirectDisplayID savedBuiltin = builtinNum
                ? (CGDirectDisplayID)builtinNum.unsignedIntValue
                : kCGNullDirectDisplay;
            CGDirectDisplayID savedExternal = externalNum
                ? (CGDirectDisplayID)externalNum.unsignedIntValue
                : kCGNullDirectDisplay;
            CGDirectDisplayID builtinID = [self findBuiltinDisplayIDIncludingDisabledLocked:savedBuiltin];
            CGDirectDisplayID origBMirror = kCGNullDirectDisplay;
            if (bMirrorNum != nil) {
                origBMirror = (CGDirectDisplayID)bMirrorNum.unsignedIntValue;
            } else if (wasMirroredNum && wasMirroredNum.boolValue) {
                origBMirror = savedExternal;
            }
            CGDirectDisplayID origEMirror = eMirrorNum
                ? (CGDirectDisplayID)eMirrorNum.unsignedIntValue
                : kCGNullDirectDisplay;

            BOOL dpAvail = NO;
            BOOL dpHpd = NO;
            BOOL dpExplicitZero = NO;
            queryWujiDpStatus(&dpAvail, &dpHpd, &dpExplicitZero);

            uint32_t activeExtCount = [self activeExternalDisplayCountLocked];
            BOOL lockedExtActive = (savedExternal != kCGNullDirectDisplay &&
                                    CGDisplayIsOnline(savedExternal) &&
                                    CGDisplayIsActive(savedExternal));
            BOOL noUsableExternal = (activeExtCount == 0 ||
                                     (savedExternal != kCGNullDirectDisplay && !lockedExtActive) ||
                                     (dpAvail && (!dpHpd || dpExplicitZero)));

            BOOL wasRecovering = (recoveringNum != nil && recoveringNum.boolValue);

            // P0-2 / P1-7: Reuse full terminal verification (brightness >= 0.20f AND exact
            // directed mirror/extended topology) — never clear state file on a loose >=0.05 check.
            BOOL brtHealthy = [self verifyBrightnessLitLockedOnDisplay:builtinID];
            BOOL topoHealthy = [self verifyDirectedMirrorTopologyLockedForBuiltin:builtinID
                                                                         external:savedExternal
                                                              builtinMirrorTarget:origBMirror
                                                             externalMirrorTarget:origEMirror];
            BOOL terminalStateVerified = (!wasRecovering && !noUsableExternal && brtHealthy && topoHealthy);

            // Never interfere with another healthy live instance unless external output is gone;
            // even then, never hijack/overwrite another live instance's state file UUID.
            BOOL shouldRecover = noUsableExternal || (!otherLiveOwner && !terminalStateVerified);

            if (shouldRecover) {
                _activeEngine = isSkyLight
                    ? BaldurDisplayModeEngineSkyLight
                    : BaldurDisplayModeEngineMirrorFallback;
                _builtinDisplayID = builtinID;
                _externalDisplayID = savedExternal;
                _origBuiltinMirrorTarget = origBMirror;
                _origExternalMirrorTarget = origEMirror;
                _savedBrightness = sanitizeRestoreBrightness(brtNum ? brtNum.floatValue : kDefaultSavedBrightness);
                _ownsStateFile = !otherLiveOwner;
                startedFileRecovery = YES;
                [self beginRecoveryLockedWithReason:@"检测到上次异常退出残留状态，已自动恢复平板内屏"
                                        synchronous:NO
                                    allowFromNormal:YES
                                           isUnplug:noUsableExternal];
            } else if (!otherLiveOwner && terminalStateVerified) {
                // Exited instance whose display topology AND brightness (>= 0.20f) are fully verified.
                (void)removeStateFileWithLock(_instanceUUID, YES);
            }
        }
    }

    if (!startedFileRecovery) {
        BOOL hasAnyOnline = [self enumerateOnlineDisplaysLockedWithBuiltin:NULL
                                                                hasBuiltin:NULL
                                                                  external:NULL
                                                             externalCount:NULL
                                                             externalWidth:NULL
                                                            externalHeight:NULL];
        BOOL slsEnumFailed = NO;
        BOOL foundOrphan = [self scanForOrphanDisabledBuiltinLockedFromSource:@"startup"
                                                                slsEnumFailed:&slsEnumFailed];
        // P1-5: Also retry startup scan when SLS enumeration failed even if online displays exist.
        if (!foundOrphan &&
            (!_screenAsleep || [self shouldBypassScreenAsleepForRecoveryLocked]) &&
            (!hasAnyOnline || slsEnumFailed)) {
            [self scheduleStartupScanRetryLocked];
        }
    }
}

#pragma mark - Enter External-Only Mode

- (BOOL)canSafelyAssertC2DarkLockedForGeneration:(uint64_t)expectedGen {
    if (_generation != expectedGen) return NO;
    if (_state != BaldurDisplayModeStatePendingConfirm &&
        _state != BaldurDisplayModeStateExternalOnly) {
        return NO;
    }
    if (_screenAsleep) return NO;
    if (_externalDisplayID == kCGNullDirectDisplay ||
        !CGDisplayIsOnline(_externalDisplayID) ||
        !CGDisplayIsActive(_externalDisplayID)) {
        return NO;
    }
    if (_builtinDisplayID == kCGNullDirectDisplay ||
        CGDisplayMirrorsDisplay(_builtinDisplayID) != _externalDisplayID) {
        return NO;
    }

    // P0-4: If kern.wuji_dp was previously readable and becomes unreadable (or reports link/HPD down),
    // skip writing zero brightness so we never black out during transient/unverified DP loss.
    BOOL curDpAvail = NO, curDpHpd = NO, curDpZero = NO;
    queryWujiDpStatus(&curDpAvail, &curDpHpd, &curDpZero);
    if (_startedWithDpSysctlAvailable && !curDpAvail) {
        return NO;
    }
    if (curDpAvail && (!curDpHpd || curDpZero)) {
        return NO;
    }

    // P0-4: If kern.baldur_display_recover_seq was previously readable and becomes unreadable
    // or incremented, skip writing zero brightness.
    if (_hasInitialRecoverSeq) {
        uint32_t curSeq = 0;
        if (!queryDisplayRecoverSeq(&curSeq) || curSeq != _initialRecoverSeq) {
            return NO;
        }
    }
    return YES;
}

- (BOOL)enableExternalOnlyModeWithError:(NSString * _Nullable * _Nullable)errorOut {
    return [self enableExternalOnlyModeWithConfirm:YES error:errorOut];
}

- (BOOL)enableExternalOnlyModeWithConfirm:(BOOL)requireConfirm
                                    error:(NSString * _Nullable * _Nullable)errorOut {
    __block BOOL entryCommitted = NO;
    __block NSString *localError = nil;
    __block CGDirectDisplayID targetExternalID = kCGNullDirectDisplay;
    __block uint64_t entryGeneration = 0;

    [self runOnGuardQueueSync:^{
        [self stopAutoExtOnlyTimerLocked];
        if (self->_transitioning) {
            localError = @"显示模式切换正在进行中，请稍候";
            return;
        }
        if (self->_state == BaldurDisplayModeStateRecovering) {
            localError = @"正在恢复平板内屏，请等待恢复完成";
            return;
        }
        if (self->_state != BaldurDisplayModeStateNormal) {
            entryCommitted = YES;
            return;
        }
        if (![self isDisplayServicesReady]) {
            localError = @"DisplayServices 背光接口不可用，无法关闭平板内屏背光";
            return;
        }
        if (!self->_guardQueueReady || self->_guardQueue == NULL) {
            localError = @"独立守护队列未就绪，拒绝开启仅外屏模式";
            return;
        }

        // P0-1: Verify reconfiguration callback registration BEFORE modifying display state.
        if (!self->_monitoringStarted) {
            CGError regErr = CGDisplayRegisterReconfigurationCallback(baldurDisplayReconfigCallback,
                                                                      (__bridge void *)self);
            if (regErr != kCGErrorSuccess) {
                localError = @"无法注册显示器重配置回调，保护未就绪，拒绝开启仅外屏模式";
                return;
            }
            self->_monitoringStarted = YES;
        }

        // Check for another live instance holding the external-only state file.
        NSDictionary *existingState = readStateFileIfOwned();
        if (stateFileOwnedByOtherLiveInstance(existingState, self->_instanceUUID)) {
            localError = @"检测到另一个 BaldurControl 实例正在管理仅外屏模式，拒绝重复切换";
            return;
        }

        // (a) Pre-check: built-in display and a stable physical external display must be online.
        CGDirectDisplayID builtinID = kCGNullDirectDisplay;
        CGDirectDisplayID externalID = kCGNullDirectDisplay;
        BOOL hasBuiltin = NO;
        uint32_t extCount = 0;
        (void)[self enumerateOnlineDisplaysLockedWithBuiltin:&builtinID
                                                  hasBuiltin:&hasBuiltin
                                                    external:&externalID
                                               externalCount:&extCount
                                               externalWidth:NULL
                                              externalHeight:NULL];
        if (!hasBuiltin || builtinID == kCGNullDirectDisplay) {
            localError = @"未检测到平板内屏，无法开启仅外屏模式";
            return;
        }
        if (extCount == 0 || externalID == kCGNullDirectDisplay) {
            localError = @"未检测到可用的外接显示器，无法开启仅外屏模式";
            return;
        }
        if (!CGDisplayIsActive(externalID) && CGDisplayMirrorsDisplay(externalID) != builtinID) {
            localError = @"目标外接显示器未处于活跃输出或已知镜像状态，拒绝开启仅外屏模式";
            return;
        }

        // P1-4: Whenever kern.wuji_dp is present, refuse entry unless DP link is valid & HPD high.
        BOOL dpAvail = NO;
        BOOL dpHpd = NO;
        BOOL dpExplicitZero = NO;
        queryWujiDpStatus(&dpAvail, &dpHpd, &dpExplicitZero);
        if (dpAvail && (!dpHpd || dpExplicitZero)) {
            localError = @"检测到外接 DP 链路无效或 HPD 为 0，拒绝开启仅外屏模式";
            return;
        }

        self->_transitioning = YES;

        // P0-1: Pre-create and validate monotonic confirm timer (when requireConfirm) AND
        // 1s watchdog timer BEFORE touching brightness or display topology; refuse entry if either fails.
        BOOL confirmArmed = requireConfirm ? [self startConfirmDeadlineTimerLocked] : YES;
        BOOL watchdogArmed = confirmArmed && [self startWatchdogTimerLocked];
        if (!confirmArmed || !watchdogArmed) {
            [self stopConfirmTimerLocked];
            [self stopWatchdogTimerLocked];
            self->_transitioning = NO;
            localError = @"无法初始化确认超时定时器或看门狗，保护未就绪，拒绝开启仅外屏模式";
            return;
        }

        self->_generation++;
        entryGeneration = self->_generation;

        // (b) Prefer Route C2 (mirror onto external master + hardware AW99706A backlight cutoff
        // via kern.baldur_internal_backlight_off=1). On macOS 27.3, disabling Display 1 via private
        // SLSConfigureDisplayEnabled(false) deadlocks corebrightnessd and breaks System Settings -> Displays.
        // Keep Route A opt-in via BaldurAllowSkyLightDisableBuiltin while retaining full Route A recovery.
        uint32_t startRecoverSeq = 0;
        BOOL kernelDecoupled = queryDisplayRecoverSeq(&startRecoverSeq);
        BOOL buttonsRescueReady = NO;
        BOOL buttonsRescueSysctlOk = queryButtonsRescueReady(&buttonsRescueReady);
        BOOL allowRouteAOptIn = [[NSUserDefaults standardUserDefaults] boolForKey:@"BaldurAllowSkyLightDisableBuiltin"];
        BOOL tryRouteA = allowRouteAOptIn && kernelDecoupled && buttonsRescueSysctlOk &&
                         buttonsRescueReady && self->_guardQueueReady && [self isSkyLightReady];

        float rawBrt = 0.0f;
        float savedBrt = kDefaultSavedBrightness;
        if ([self readBrightnessLocked:&rawBrt onDisplay:builtinID] &&
            rawBrt >= kMinSavedBrightness && rawBrt <= 1.0f) {
            savedBrt = rawBrt;
        }

        // P1-7: Capture complete directed original mirror topology for both displays.
        CGDirectDisplayID origBuiltinMirror = CGDisplayMirrorsDisplay(builtinID);
        CGDirectDisplayID origExternalMirror = CGDisplayMirrorsDisplay(externalID);

        // (c) Atomically write /tmp state file under flock with instanceUUID and directed mirror targets.
        BOOL blockedByOtherLive = NO;
        if (!writeStateFileAtomically(builtinID, externalID, savedBrt,
                                      origBuiltinMirror, origExternalMirror,
                                      tryRouteA ? @"skylight" : @"mirror",
                                      self->_instanceUUID, NO, &blockedByOtherLive)) {
            [self stopConfirmTimerLocked];
            [self stopWatchdogTimerLocked];
            self->_transitioning = NO;
            localError = blockedByOtherLive
                ? @"检测到另一个 BaldurControl 实例正在管理仅外屏模式，拒绝重复切换"
                : @"无法写入恢复状态文件 /tmp/org.baldur.control.extonly.json";
            return;
        }
        self->_ownsStateFile = YES;

        // (d) Cut built-in WLED hardware backlight while Display 1 is still online.
        // Allow hardware sysctl cutoff to proceed even if CoreBrightness XPC is momentarily slow.
        BOOL dsCutOk = [self setBrightnessLocked:0.0f onDisplay:builtinID];
        int blSysctlVal = 0;
        BOOL hasHwBacklightCutoff = queryInternalBacklightOffSysctl(&blSysctlVal);
        if (!dsCutOk && !hasHwBacklightCutoff) {
            [self stopConfirmTimerLocked];
            [self stopWatchdogTimerLocked];
            [self removeStateFileIfOwnedLockedWithDeadTakeover:NO];
            self->_transitioning = NO;
            localError = @"关闭平板内屏背光失败，已中止切换";
            return;
        }

        // (e) Session-scoped display topology transition (strictly kCGConfigureForSession).
        self->_suppressReconfigUntilMono = monotonicNowSeconds() + 0.8;
        BaldurDisplayModeEngine activeEngine = BaldurDisplayModeEngineNone;
        CGError cgErr = kCGErrorFailure;
        BOOL allowC2Fallback = YES;

        if (tryRouteA) {
            CGDisplayConfigRef cfg = NULL;
            BOOL committed = NO;
            cgErr = CGBeginDisplayConfiguration(&cfg);
            if (cgErr == kCGErrorSuccess && cfg != NULL) {
                if (origBuiltinMirror != kCGNullDirectDisplay) {
                    cgErr = CGConfigureDisplayMirrorOfDisplay(cfg, builtinID, kCGNullDirectDisplay);
                }
                if (cgErr == kCGErrorSuccess && origExternalMirror != kCGNullDirectDisplay) {
                    cgErr = CGConfigureDisplayMirrorOfDisplay(cfg, externalID, kCGNullDirectDisplay);
                }
                if (cgErr == kCGErrorSuccess) {
                    cgErr = self->_slsConfigureDisplayEnabled(cfg, builtinID, false);
                }
                if (cgErr == kCGErrorSuccess) {
                    cgErr = CGCompleteDisplayConfiguration(cfg, kCGConfigureForSession);
                    committed = (cgErr == kCGErrorSuccess);
                } else {
                    CGCancelDisplayConfiguration(cfg);
                }
            }
            if (committed) {
                // P1-4: Verify locked external is online+active and built-in is actually inactive.
                BOOL extAlive = CGDisplayIsOnline(externalID) && CGDisplayIsActive(externalID);
                BOOL builtinInactive = !CGDisplayIsActive(builtinID);
                if (extAlive && builtinInactive) {
                    activeEngine = BaldurDisplayModeEngineSkyLight;
                } else {
                    // P1-4: Route A committed with unexpected topology — MUST confirm safe baseline
                    // rollback succeeds before considering fallback to Route C2.
                    BOOL reEnabled = [self enableDisplayForSessionLocked:builtinID];
                    BOOL topoRestored = reEnabled &&
                                        [self restoreDirectedMirrorTopologyLockedForBuiltin:builtinID
                                                                                   external:externalID
                                                                        builtinMirrorTarget:origBuiltinMirror
                                                                       externalMirrorTarget:origExternalMirror];
                    BOOL baselineSafe = topoRestored && CGDisplayIsOnline(builtinID);
                    allowC2Fallback = baselineSafe;
                    cgErr = kCGErrorFailure;
                }
            }
        }

        if (activeEngine == BaldurDisplayModeEngineNone && allowC2Fallback) {
            // Fallback to Route C2 (session-scoped mirror onto locked external master).
            BOOL stateUpdated = YES;
            if (tryRouteA) {
                stateUpdated = writeStateFileAtomically(builtinID, externalID, savedBrt,
                                                        origBuiltinMirror, origExternalMirror,
                                                        @"mirror", self->_instanceUUID, NO, NULL);
                if (!stateUpdated) {
                    cgErr = kCGErrorFailure;
                }
            }
            BOOL extStillOnline = CGDisplayIsOnline(externalID);
            if (stateUpdated && extStillOnline) {
                CGDisplayConfigRef cfg = NULL;
                BOOL committed = NO;
                cgErr = CGBeginDisplayConfiguration(&cfg);
                if (cgErr == kCGErrorSuccess && cfg != NULL) {
                    if (origExternalMirror != kCGNullDirectDisplay) {
                        cgErr = CGConfigureDisplayMirrorOfDisplay(cfg, externalID, kCGNullDirectDisplay);
                    }
                    if (cgErr == kCGErrorSuccess) {
                        cgErr = CGConfigureDisplayMirrorOfDisplay(cfg, builtinID, externalID);
                    }
                    if (cgErr == kCGErrorSuccess) {
                        cgErr = CGCompleteDisplayConfiguration(cfg, kCGConfigureForSession);
                        committed = (cgErr == kCGErrorSuccess);
                    } else {
                        CGCancelDisplayConfiguration(cfg);
                    }
                }
                if (committed) {
                    BOOL extAlive = CGDisplayIsOnline(externalID) && CGDisplayIsActive(externalID);
                    BOOL builtinMirroredToExt = (CGDisplayMirrorsDisplay(builtinID) == externalID);
                    if (extAlive && builtinMirroredToExt) {
                        activeEngine = BaldurDisplayModeEngineMirrorFallback;
                    } else {
                        cgErr = kCGErrorFailure;
                    }
                }
            }
        }

        if (activeEngine == BaldurDisplayModeEngineNone) {
            // Both routes failed (or Route A baseline rollback unconfirmed): run verified rollback pipeline!
            [self stopConfirmTimerLocked];
            [self stopWatchdogTimerLocked];
            (void)BaldurSetInternalBacklightOffSyncNonInteractive(NO);
            self->_activeEngine = tryRouteA
                ? BaldurDisplayModeEngineSkyLight
                : BaldurDisplayModeEngineMirrorFallback;
            self->_builtinDisplayID = builtinID;
            self->_externalDisplayID = externalID;
            self->_origBuiltinMirrorTarget = origBuiltinMirror;
            self->_origExternalMirrorTarget = origExternalMirror;
            self->_savedBrightness = savedBrt;
            self->_transitioning = NO;
            self->_autoExtOnlyCooldownUntilMono = monotonicNowSeconds() + kAutoExtOnlyCooldownSec;
            self->_suppressAutoExtOnlyUntilUnplug = YES;
            [self beginRecoveryLockedWithReason:
                [NSString stringWithFormat:@"配置仅外屏显示失败（CGError=%d），正在恢复平板内屏", (int)cgErr]
                                    synchronous:NO
                                allowFromNormal:YES
                                       isUnplug:NO];
            localError = [NSString stringWithFormat:@"配置仅外屏显示失败（CGError=%d），已触发恢复内屏", (int)cgErr];
            return;
        }

        // Physically cut AW99706A WLED backlight (STR_EN=0x00) for both Route A and Route C2
        // alongside DisplayServicesSetBrightness(0.0f) compatibility cutoff.
        (void)BaldurSetInternalBacklightOffSyncNonInteractive(YES);

        self->_activeEngine = activeEngine;
        self->_builtinDisplayID = builtinID;
        self->_externalDisplayID = externalID;
        self->_origBuiltinMirrorTarget = origBuiltinMirror;
        self->_origExternalMirrorTarget = origExternalMirror;
        self->_savedBrightness = savedBrt;
        self->_startedWithDpSysctlAvailable = dpAvail;
        self->_startedWithDpHpdHigh = (dpAvail && dpHpd);
        self->_hasInitialRecoverSeq = kernelDecoupled;
        self->_initialRecoverSeq = startRecoverSeq;
        if (requireConfirm) {
            self->_state = BaldurDisplayModeStatePendingConfirm;
            self->_confirmDeadlineMono = monotonicNowSeconds() + (double)kConfirmTimeoutSeconds;
            self->_confirmSecondsRemaining = kConfirmTimeoutSeconds;
            self->_lastEntryWasAuto = NO;
            self->_lastAutoEntryMono = 0.0;
            self->_suppressAutoExtOnlyUntilUnplug = NO;
        } else {
            self->_state = BaldurDisplayModeStateExternalOnly;
            self->_confirmDeadlineMono = 0.0;
            self->_confirmSecondsRemaining = 0;
            self->_lastEntryWasAuto = YES;
            self->_lastAutoEntryMono = monotonicNowSeconds();
        }
        self->_transitioning = NO;

        // Route C2 immediate + 250ms dark re-assert both run full safety re-verification
        // (including skipping write-zero if previously readable DP or recover_seq sysctl becomes unreadable).
        if (activeEngine == BaldurDisplayModeEngineMirrorFallback) {
            uint64_t darkGen = self->_generation;
            if ([self canSafelyAssertC2DarkLockedForGeneration:darkGen]) {
                (void)[self setBrightnessLocked:0.0f onDisplay:builtinID];
            }
            __weak typeof(self) weakSelf = self;
            dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(250 * NSEC_PER_MSEC)),
                           self->_guardQueue, ^{
                typeof(self) strongSelf = weakSelf;
                if (!strongSelf) return;
                if (![strongSelf canSafelyAssertC2DarkLockedForGeneration:darkGen]) {
                    return;
                }
                (void)[strongSelf setBrightnessLocked:0.0f onDisplay:builtinID];
            });
        }

        targetExternalID = externalID;
        entryCommitted = YES;
    }];

    if (!entryCommitted) {
        if (errorOut) *errorOut = localError ?: @"无法开启仅外屏模式";
        return NO;
    }

    if (!requireConfirm) {
        [self runOnGuardQueueAsync:^{
            [self notifyChangeLockedWithNotice:@"已根据记忆偏好自动开启仅外屏模式（拔线自动恢复）" isError:NO];
        }];
        return YES;
    }

    // (f) Show confirmation panel on main thread inside @try/@catch; any exception or failure
    //     immediately rolls back on _guardQueue (P0-1).
    BOOL panelShown = NO;
    @try {
        panelShown = [self showConfirmationPanelOnDisplay:targetExternalID expectedGeneration:entryGeneration];
    } @catch (NSException *ex) {
        NSLog(@"BaldurDisplayMode: confirmation panel exception %@: %@", ex.name, ex.reason);
        panelShown = NO;
    }

    if (!panelShown) {
        [self restoreInternalDisplayWithReason:@"确认面板显示异常，已发起恢复平板内屏"];
        if (errorOut) *errorOut = @"确认面板显示异常，已发起恢复平板内屏";
        return NO;
    }

    [self runOnGuardQueueAsync:^{
        [self notifyChangeLockedWithNotice:nil isError:NO];
    }];
    return YES;
}

- (void)confirmExternalOnlyMode {
    __block BOOL confirmed = NO;
    [self runOnGuardQueueSync:^{
        if (self->_state != BaldurDisplayModeStatePendingConfirm) return;
        // P1-6: Always re-verify monotonic deadline before accepting Keep!
        if (monotonicNowSeconds() >= self->_confirmDeadlineMono) {
            [self beginRecoveryLockedWithReason:@"15 秒确认窗口已过期，已自动恢复平板内屏"
                                    synchronous:NO];
            return;
        }
        [self stopConfirmTimerLocked];
        self->_confirmSecondsRemaining = 0;
        self->_state = BaldurDisplayModeStateExternalOnly;
        self->_preferExternalOnly = YES;
        self->_suppressAutoExtOnlyUntilUnplug = NO;
        [[NSUserDefaults standardUserDefaults] setBool:YES forKey:kBaldurDefaultsPreferExternalOnly];
        confirmed = YES;
        [self notifyChangeLockedWithNotice:nil isError:NO];
    }];

    if (confirmed) {
        dispatch_async(dispatch_get_main_queue(), ^{
            [self closeConfirmPanelOnMain];
        });
    }
}

#pragma mark - Verified Recovery State Machine (_guardQueue, P0-2 & P0-3)

- (void)restoreInternalDisplayWithReason:(NSString * _Nullable)reason {
    NSString *reasonCopy = [reason copy];
    [self runOnGuardQueueAsync:^{
        [self beginRecoveryLockedWithReason:reasonCopy synchronous:NO allowFromNormal:NO];
    }];
}

- (void)restoreSynchronouslyForTerminationWithReason:(NSString * _Nullable)reason {
    NSString *reasonCopy = [reason copy];
    [self runOnGuardQueueSync:^{
        [self beginRecoveryLockedWithReason:reasonCopy synchronous:YES allowFromNormal:NO];
    }];
}

- (void)beginRecoveryLockedWithReason:(NSString * _Nullable)reason
                          synchronous:(BOOL)synchronous {
    [self beginRecoveryLockedWithReason:reason
                            synchronous:synchronous
                        allowFromNormal:NO
                               isUnplug:NO];
}

- (void)beginRecoveryLockedWithReason:(NSString * _Nullable)reason
                          synchronous:(BOOL)synchronous
                      allowFromNormal:(BOOL)allowFromNormal {
    [self beginRecoveryLockedWithReason:reason
                            synchronous:synchronous
                        allowFromNormal:allowFromNormal
                               isUnplug:NO];
}

- (void)beginRecoveryLockedWithReason:(NSString * _Nullable)reason
                          synchronous:(BOOL)synchronous
                      allowFromNormal:(BOOL)allowFromNormal
                             isUnplug:(BOOL)isUnplug {
    if (_transitioning) return;

    [self stopAutoExtOnlyTimerLocked];

    if (_state == BaldurDisplayModeStateNormal && !allowFromNormal) {
        // Only remove our own stale file under flock, never touch another live instance's state file (P1-5).
        [self removeStateFileIfOwnedLockedWithDeadTakeover:NO];
        return;
    }

    double now = monotonicNowSeconds();
    if (_lastEntryWasAuto && (now - _lastAutoEntryMono) < kAutoExtOnlyFailureWindowSec) {
        _autoExtOnlyCooldownUntilMono = now + kAutoExtOnlyCooldownSec;
        if (!isUnplug) {
            _suppressAutoExtOnlyUntilUnplug = YES;
        }
    }

    [self stopWatchdogTimerLocked];
    [self stopConfirmTimerLocked];
    [self stopRecoveryRetryTimerLocked];
    [self stopRecoveryMonitorTimerLocked];
    [self stopPostRecoveryVerifyTimerLocked];

    dispatch_async(dispatch_get_main_queue(), ^{
        [self closeConfirmPanelOnMain];
    });

    if (reason.length > 0) {
        _pendingRecoveryReason = [reason copy];
    }

    if (_state != BaldurDisplayModeStateRecovering) {
        _state = BaldurDisplayModeStateRecovering;
        _confirmSecondsRemaining = 0;
        _recoveryAttemptCount = 0;
        _generation++;
        if (_ownsStateFile) {
            (void)writeStateFileAtomically(_builtinDisplayID, _externalDisplayID, _savedBrightness,
                                           _origBuiltinMirrorTarget, _origExternalMirrorTarget,
                                           (_activeEngine == BaldurDisplayModeEngineSkyLight) ? @"skylight" : @"mirror",
                                           _instanceUUID, YES, NULL);
        }
    }

    if (synchronous) {
        // Termination path: try up to 3 verified attempts WITHOUT deleting /tmp state yet;
        // perform the 150ms brightness confirmation write & verification BEFORE removing /tmp state.
        // If any verification fails, KEEP /tmp state file intact so L4 recovers on next launch (P0-2).
        BOOL verified = NO;
        for (int attempt = 0; attempt < 3; attempt++) {
            if ([self attemptRecoveryLockedWithReason:_pendingRecoveryReason
                                       clearStateFile:NO
                                          synchronous:YES]) {
                verified = YES;
                break;
            }
            if (attempt < 2) {
                usleep(150000);
            }
        }
        if (verified) {
            CGDirectDisplayID curBuiltin = [self findBuiltinDisplayIDIncludingDisabledLocked:_builtinDisplayID];
            float restoreBrt = sanitizeRestoreBrightness(_savedBrightness);
            usleep(150000);
            BOOL postOk = (curBuiltin != kCGNullDirectDisplay &&
                           CGDisplayIsOnline(curBuiltin) &&
                           ((void)[self setBrightnessLocked:restoreBrt onDisplay:curBuiltin],
                            [self verifyBrightnessLitLockedOnDisplay:curBuiltin]) &&
                           [self verifyDirectedMirrorTopologyLockedForBuiltin:curBuiltin
                                                                     external:_externalDisplayID
                                                          builtinMirrorTarget:_origBuiltinMirrorTarget
                                                         externalMirrorTarget:_origExternalMirrorTarget]);
            if (postOk) {
                [self finalizeRecoverySuccessLockedWithReason:_pendingRecoveryReason];
            }
        }
        return;
    }

    if (![self attemptRecoveryLockedWithReason:_pendingRecoveryReason
                                clearStateFile:YES
                                   synchronous:NO]) {
        [self scheduleRecoveryRetryLocked];
        [self notifyChangeLockedWithNotice:@"正在恢复平板内屏并复核状态，失败将自动重试..." isError:YES];
    }
}

- (void)stopPostRecoveryVerifyTimerLocked {
    _postRecoveryVerifyPending = NO;
    if (_postRecoveryVerifyTimer) {
        dispatch_source_cancel(_postRecoveryVerifyTimer);
        _postRecoveryVerifyTimer = nil;
    }
}

// P0-2: Keep _state == BaldurDisplayModeStateRecovering and /tmp state file intact across the
// 250ms delayed brightness + topology re-verification window so any exit during that window
// runs full synchronous post-verification instead of skipping it!
- (void)schedulePostRecoveryVerifyLockedWithReason:(NSString * _Nullable)reason {
    if (reason.length > 0) {
        _pendingRecoveryReason = [reason copy];
    }
    [self stopRecoveryRetryTimerLocked];
    [self stopRecoveryMonitorTimerLocked];
    [self stopPostRecoveryVerifyTimerLocked];

    if (_state != BaldurDisplayModeStateRecovering || _guardQueue == NULL) {
        return;
    }

    uint64_t verifyGen = ++_generation;
    dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, _guardQueue);
    if (!timer) {
        // Never clear /tmp state file without delayed verification; retry via backoff.
        [self scheduleRecoveryRetryLocked];
        return;
    }
    _postRecoveryVerifyPending = YES;
    _postRecoveryVerifyTimer = timer;
    dispatch_source_set_timer(timer,
                              dispatch_time(DISPATCH_TIME_NOW, (int64_t)(250 * NSEC_PER_MSEC)),
                              DISPATCH_TIME_FOREVER,
                              (uint64_t)(25 * NSEC_PER_MSEC));
    __weak typeof(self) weakSelf = self;
    dispatch_source_set_event_handler(timer, ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        [strongSelf stopPostRecoveryVerifyTimerLocked];
        if (strongSelf->_generation != verifyGen ||
            strongSelf->_state != BaldurDisplayModeStateRecovering ||
            strongSelf->_transitioning) {
            return;
        }
        if (strongSelf->_screenAsleep && ![strongSelf shouldBypassScreenAsleepForRecoveryLocked]) {
            // Keep Recovering + /tmp intact; setScreenAsleep:NO will re-verify on wake.
            return;
        }
        CGDirectDisplayID curBuiltin =
            [strongSelf findBuiltinDisplayIDIncludingDisabledLocked:strongSelf->_builtinDisplayID];
        float restoreBrt = sanitizeRestoreBrightness(strongSelf->_savedBrightness);
        BOOL postOk = (curBuiltin != kCGNullDirectDisplay &&
                       CGDisplayIsOnline(curBuiltin) &&
                       ((void)[strongSelf setBrightnessLocked:restoreBrt onDisplay:curBuiltin],
                        [strongSelf verifyBrightnessLitLockedOnDisplay:curBuiltin]) &&
                       [strongSelf verifyDirectedMirrorTopologyLockedForBuiltin:curBuiltin
                                                                       external:strongSelf->_externalDisplayID
                                                            builtinMirrorTarget:strongSelf->_origBuiltinMirrorTarget
                                                           externalMirrorTarget:strongSelf->_origExternalMirrorTarget]);
        if (postOk) {
            [strongSelf finalizeRecoverySuccessLockedWithReason:strongSelf->_pendingRecoveryReason];
        } else {
            [strongSelf scheduleRecoveryRetryLocked];
            [strongSelf notifyChangeLockedWithNotice:@"恢复后 250ms 复核未通过，正在继续恢复平板内屏..." isError:YES];
        }
    });
    dispatch_resume(timer);
    [self notifyChangeLockedWithNotice:@"已恢复平板内屏，正在进行 250ms 稳定性复核..." isError:NO];
}

- (void)finalizeRecoverySuccessLockedWithReason:(NSString * _Nullable)reason {
    BOOL hadOwnedFile = _ownsStateFile;
    NSString *doneReason = reason ?: _pendingRecoveryReason;

    [self stopRecoveryRetryTimerLocked];
    [self stopRecoveryMonitorTimerLocked];
    [self stopPostRecoveryVerifyTimerLocked];
    [self removeStateFileIfOwnedLockedWithDeadTakeover:hadOwnedFile];

    _state = BaldurDisplayModeStateNormal;
    _activeEngine = BaldurDisplayModeEngineNone;
    _confirmSecondsRemaining = 0;
    _builtinDisplayID = kCGNullDirectDisplay;
    _externalDisplayID = kCGNullDirectDisplay;
    _origBuiltinMirrorTarget = kCGNullDirectDisplay;
    _origExternalMirrorTarget = kCGNullDirectDisplay;
    _startedWithDpSysctlAvailable = NO;
    _startedWithDpHpdHigh = NO;
    _hasInitialRecoverSeq = NO;
    _initialRecoverSeq = 0;
    _recoveryAttemptCount = 0;
    _pendingRecoveryReason = nil;
    _lastEntryWasAuto = NO;
    _lastAutoEntryMono = 0.0;
    _generation++;

    [self notifyChangeLockedWithNotice:doneReason isError:NO];
}

- (BOOL)attemptRecoveryLockedWithReason:(NSString * _Nullable)reason
                         clearStateFile:(BOOL)clearStateFile
                            synchronous:(BOOL)synchronous {
    if (_state != BaldurDisplayModeStateRecovering || _transitioning) {
        return (_state == BaldurDisplayModeStateNormal);
    }
    CGDirectDisplayID builtinID = [self findBuiltinDisplayIDIncludingDisabledLocked:_builtinDisplayID];
    // P1-6 / HDMI-unplug deadlock guard: When Route A (SkyLight) disabled the built-in panel
    // and the external monitor is unplugged, WindowServer has zero active physical displays and
    // posts ScreensDidSleep (_screenAsleep = YES). Never defer recovery while DP is disconnected
    // or the built-in panel itself is offline/disabled.
    if (!synchronous && _screenAsleep && ![self shouldBypassScreenAsleepForRecoveryLocked]) {
        return NO;
    }

    _transitioning = YES;
    _lastRecoveryAttemptMono = monotonicNowSeconds();

    CGDirectDisplayID externalID = _externalDisplayID;
    float restoreBrt = sanitizeRestoreBrightness(_savedBrightness);
    BOOL builtinOnline = NO;
    BOOL visibleOk = NO;
    BOOL topologyOk = NO;
    BOOL wasScreenAsleep = _screenAsleep;
    BOOL wasBuiltinOffline = (builtinID != kCGNullDirectDisplay &&
                              (!CGDisplayIsOnline(builtinID) || !CGDisplayIsActive(builtinID)));

    _suppressReconfigUntilMono = monotonicNowSeconds() + 0.8;

    // Step 1: Re-enable built-in display if Route A or offline/inactive (and not a mirror slave).
    if (builtinID != kCGNullDirectDisplay) {
        BOOL needEnable = !CGDisplayIsOnline(builtinID) ||
                          (!CGDisplayIsActive(builtinID) &&
                           (_activeEngine == BaldurDisplayModeEngineSkyLight || !CGDisplayIsInMirrorSet(builtinID)));
        if (needEnable) {
            (void)[self enableDisplayForSessionLocked:builtinID];
        }
        if (wasScreenAsleep || wasBuiltinOffline) {
            // Wake WindowServer out of screen-sleep after re-enabling the built-in display.
            IOPMAssertionID wakeAid = 0;
            IOReturn wakeRc = IOPMAssertionDeclareUserActivity(
                CFSTR("baldur display unplug recovery"),
                kIOPMUserActiveLocal,
                &wakeAid);
            if (wakeRc == kIOReturnSuccess && wakeAid != 0) {
                (void)IOPMAssertionRelease(wakeAid);
            }
        }
        builtinOnline = CGDisplayIsOnline(builtinID);
    }

    // Restore hardware AW99706A WLED backlight cutoff (kern.baldur_internal_backlight_off=0)
    // before DisplayServices brightness restore so the internal panel can physically light up.
    (void)BaldurSetInternalBacklightOffSyncNonInteractive(NO);

    // Step 2 (Visibility First, P0-2 / P1-7): Always attempt to restore built-in brightness
    // >= 0.25f BEFORE topology restoration so the user gets a visible screen even if mirror restore fails.
    if (builtinOnline) {
        (void)[self setBrightnessLocked:restoreBrt onDisplay:builtinID];
        visibleOk = [self verifyBrightnessLitLockedOnDisplay:builtinID];
    }

    // Step 3: Restore directed original mirror / extended topology and verify result (P1-7).
    if (builtinOnline) {
        topologyOk = [self restoreDirectedMirrorTopologyLockedForBuiltin:builtinID
                                                                external:externalID
                                                     builtinMirrorTarget:_origBuiltinMirrorTarget
                                                    externalMirrorTarget:_origExternalMirrorTarget];
    }

    // Step 4: Re-assert and verify built-in brightness >= 0.20f AFTER topology configuration
    // (regardless of whether topology restore succeeded, prioritizing a lit screen).
    if (builtinOnline && CGDisplayIsOnline(builtinID)) {
        (void)[self setBrightnessLocked:restoreBrt onDisplay:builtinID];
        visibleOk = [self verifyBrightnessLitLockedOnDisplay:builtinID];
    } else {
        visibleOk = NO;
    }

    // Both visibility (>= 0.20f verified readback) AND complete topology restoration MUST pass
    // before state file cleanup is allowed!
    if (!(builtinOnline && visibleOk && topologyOk)) {
        _transitioning = NO;
        return NO;
    }

    _transitioning = NO;
    if (clearStateFile) {
        if (synchronous) {
            [self finalizeRecoverySuccessLockedWithReason:reason];
        } else {
            [self schedulePostRecoveryVerifyLockedWithReason:reason];
        }
    }
    return YES;
}

- (void)stopRecoveryRetryTimerLocked {
    if (_recoveryRetryTimer) {
        dispatch_source_cancel(_recoveryRetryTimer);
        _recoveryRetryTimer = nil;
    }
}

- (void)stopRecoveryMonitorTimerLocked {
    if (_recoveryMonitorTimer) {
        dispatch_source_cancel(_recoveryMonitorTimer);
        _recoveryMonitorTimer = nil;
    }
}

// P0-2: After auto-retry budget is exhausted, keep a low-frequency (2s) monitor listening for
// hardware rescue combo (kern.baldur_display_recover_seq) so recovery remains reachable.
- (void)startRecoveryMonitorTimerLocked {
    [self stopRecoveryMonitorTimerLocked];
    if (_state != BaldurDisplayModeStateRecovering) return;
    dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, _guardQueue);
    if (!timer) return;
    dispatch_source_set_timer(timer,
                              dispatch_time(DISPATCH_TIME_NOW, (int64_t)(kRecoveryMonitorIntervalSec * NSEC_PER_SEC)),
                              (uint64_t)(kRecoveryMonitorIntervalSec * NSEC_PER_SEC),
                              (uint64_t)(200 * NSEC_PER_MSEC));
    __weak typeof(self) weakSelf = self;
    dispatch_source_set_event_handler(timer, ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf || strongSelf->_state != BaldurDisplayModeStateRecovering) {
            if (strongSelf) [strongSelf stopRecoveryMonitorTimerLocked];
            return;
        }
        if ((strongSelf->_screenAsleep && ![strongSelf shouldBypassScreenAsleepForRecoveryLocked]) ||
            strongSelf->_transitioning) {
            return;
        }
        uint32_t curSeq = 0;
        if (queryDisplayRecoverSeq(&curSeq)) {
            if (!strongSelf->_hasInitialRecoverSeq) {
                strongSelf->_hasInitialRecoverSeq = YES;
                strongSelf->_initialRecoverSeq = curSeq;
            } else if (curSeq != strongSelf->_initialRecoverSeq) {
                strongSelf->_initialRecoverSeq = curSeq;
                strongSelf->_recoveryAttemptCount = 0;
                if (![strongSelf attemptRecoveryLockedWithReason:@"检测到硬件紧急恢复组合键，正在重新恢复平板内屏"
                                                  clearStateFile:YES
                                                     synchronous:NO]) {
                    [strongSelf scheduleRecoveryRetryLocked];
                }
            }
        }
    });
    _recoveryMonitorTimer = timer;
    dispatch_resume(timer);
}

- (void)scheduleRecoveryRetryLocked {
    if (_state != BaldurDisplayModeStateRecovering) return;
    if (_recoveryAttemptCount >= kMaxAutoRecoveryRetries) {
        [self stopRecoveryRetryTimerLocked];
        [self startRecoveryMonitorTimerLocked];
        [self notifyChangeLockedWithNotice:@"内屏恢复多次重试未确认，请点击「恢复平板内屏」手动重试或按音量加减组合键" isError:YES];
        return;
    }
    [self stopRecoveryRetryTimerLocked];
    static const uint64_t kBackoffMs[4] = { 200u, 500u, 1000u, 2000u };
    uint32_t idx = (_recoveryAttemptCount < 4u) ? _recoveryAttemptCount : 3u;
    uint64_t delayNs = kBackoffMs[idx] * NSEC_PER_MSEC;
    _recoveryAttemptCount++;

    dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, _guardQueue);
    if (!timer) {
        [self startRecoveryMonitorTimerLocked];
        return;
    }
    dispatch_source_set_timer(timer,
                              dispatch_time(DISPATCH_TIME_NOW, (int64_t)delayNs),
                              DISPATCH_TIME_FOREVER,
                              (uint64_t)(25 * NSEC_PER_MSEC));
    __weak typeof(self) weakSelf = self;
    dispatch_source_set_event_handler(timer, ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        [strongSelf stopRecoveryRetryTimerLocked];
        if (strongSelf->_state != BaldurDisplayModeStateRecovering) return;
        if (strongSelf->_screenAsleep && ![strongSelf shouldBypassScreenAsleepForRecoveryLocked]) {
            // Do not burn retries while screen is asleep; setScreenAsleep:NO will retry on wake.
            return;
        }
        if (![strongSelf attemptRecoveryLockedWithReason:strongSelf->_pendingRecoveryReason
                                          clearStateFile:YES
                                             synchronous:NO]) {
            [strongSelf scheduleRecoveryRetryLocked];
        }
    });
    _recoveryRetryTimer = timer;
    dispatch_resume(timer);
}

#pragma mark - Watchdog, Monotonic Confirm Timer & Reconfiguration (_guardQueue)

- (BOOL)startConfirmDeadlineTimerLocked {
    [self stopConfirmTimerLocked];
    if (_guardQueue == NULL) return NO;
    dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, _guardQueue);
    if (!timer) return NO;
    dispatch_source_set_timer(timer,
                              dispatch_time(DISPATCH_TIME_NOW, (int64_t)(250 * NSEC_PER_MSEC)),
                              (uint64_t)(250 * NSEC_PER_MSEC),
                              (uint64_t)(50 * NSEC_PER_MSEC));
    __weak typeof(self) weakSelf = self;
    dispatch_source_set_event_handler(timer, ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf || strongSelf->_transitioning ||
            strongSelf->_state != BaldurDisplayModeStatePendingConfirm) {
            return;
        }
        double remaining = strongSelf->_confirmDeadlineMono - monotonicNowSeconds();
        if (remaining <= 0.0) {
            [strongSelf beginRecoveryLockedWithReason:@"15 秒未确认，已自动恢复平板内屏"
                                          synchronous:NO];
            return;
        }
        int secs = (int)ceil(remaining);
        if (secs != strongSelf->_confirmSecondsRemaining) {
            strongSelf->_confirmSecondsRemaining = secs;
            NSString *bodyText = [strongSelf confirmBodyTextForEngine:strongSelf->_activeEngine seconds:secs];
            dispatch_async(dispatch_get_main_queue(), ^{
                typeof(self) uiSelf = weakSelf;
                if (uiSelf && uiSelf->_confirmBodyLabel) {
                    uiSelf->_confirmBodyLabel.stringValue = bodyText;
                }
            });
            [strongSelf notifyChangeLockedWithNotice:nil isError:NO];
        }
    });
    _confirmTimer = timer;
    dispatch_resume(timer);
    return YES;
}

- (void)stopConfirmTimerLocked {
    if (_confirmTimer) {
        dispatch_source_cancel(_confirmTimer);
        _confirmTimer = nil;
    }
}

- (BOOL)startWatchdogTimerLocked {
    [self stopWatchdogTimerLocked];
    if (_guardQueue == NULL) return NO;
    dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, _guardQueue);
    if (!timer) return NO;
    dispatch_source_set_timer(timer,
                              dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1 * NSEC_PER_SEC)),
                              (uint64_t)(1 * NSEC_PER_SEC),
                              (uint64_t)(100 * NSEC_PER_MSEC));
    __weak typeof(self) weakSelf = self;
    dispatch_source_set_event_handler(timer, ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        [strongSelf evaluateActiveModeHealthLockedFromSource:@"watchdog"];
    });
    _watchdogTimer = timer;
    dispatch_resume(timer);
    return YES;
}

- (void)stopWatchdogTimerLocked {
    if (_watchdogTimer) {
        dispatch_source_cancel(_watchdogTimer);
        _watchdogTimer = nil;
    }
}

- (void)handleDisplayReconfigurationOnGuardQueue {
    if (_state == BaldurDisplayModeStateNormal) {
        // P1-5 / P1-6: Scan for orphaned disabled built-in displays on reconfiguration.
        if (![self scanForOrphanDisabledBuiltinLockedFromSource:@"reconfig" slsEnumFailed:NULL]) {
            [self scheduleAutoExternalOnlyIfEligibleLockedWithDelay:kAutoExtOnlyDebounceSec];
            [self notifyChangeLockedWithNotice:nil isError:NO];
        }
        return;
    }

    if (_state == BaldurDisplayModeStateRecovering) {
        // P0-2 / P1-6: Coalesce reconfiguration callbacks during Recovering so self-induced
        // config commits never bypass backoff or retry caps, while still honoring genuine
        // external changes (rate-limited to 2s after retry budget exhaustion).
        if ((_screenAsleep && ![self shouldBypassScreenAsleepForRecoveryLocked]) ||
            _reconfigDebounceScheduled) {
            return;
        }
        double now = monotonicNowSeconds();
        double delay = (_transitioning || now < _suppressReconfigUntilMono)
            ? fmax(0.25, (_suppressReconfigUntilMono - now) + 0.05)
            : 0.25;
        _reconfigDebounceScheduled = YES;
        __weak typeof(self) weakSelf = self;
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(delay * (double)NSEC_PER_SEC)),
                       _guardQueue, ^{
            typeof(self) strongSelf = weakSelf;
            if (!strongSelf) return;
            strongSelf->_reconfigDebounceScheduled = NO;
            if (strongSelf->_state != BaldurDisplayModeStateRecovering ||
                (strongSelf->_screenAsleep && ![strongSelf shouldBypassScreenAsleepForRecoveryLocked]) ||
                strongSelf->_transitioning) {
                return;
            }
            if (strongSelf->_recoveryRetryTimer != nil ||
                strongSelf->_postRecoveryVerifyTimer != nil ||
                strongSelf->_postRecoveryVerifyPending) {
                // Backoff or 250ms post-recovery verification already armed; do not bypass.
                return;
            }
            if (strongSelf->_recoveryAttemptCount < kMaxAutoRecoveryRetries) {
                strongSelf->_recoveryAttemptCount++;
                if (![strongSelf attemptRecoveryLockedWithReason:strongSelf->_pendingRecoveryReason
                                                  clearStateFile:YES
                                                     synchronous:NO]) {
                    [strongSelf scheduleRecoveryRetryLocked];
                }
            } else {
                // Auto-retry budget exhausted: allow rate-limited (2s) reconfig-triggered rescue.
                if ((monotonicNowSeconds() - strongSelf->_lastRecoveryAttemptMono) >=
                    (double)kRecoveryMonitorIntervalSec) {
                    (void)[strongSelf attemptRecoveryLockedWithReason:strongSelf->_pendingRecoveryReason
                                                       clearStateFile:YES
                                                          synchronous:NO];
                }
            }
        });
        return;
    }

    double now = monotonicNowSeconds();
    if (_transitioning || now < _suppressReconfigUntilMono) {
        if (!_reconfigDebounceScheduled) {
            _reconfigDebounceScheduled = YES;
            double delay = fmax(0.2, (_suppressReconfigUntilMono - now) + 0.05);
            __weak typeof(self) weakSelf = self;
            dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(delay * (double)NSEC_PER_SEC)),
                           _guardQueue, ^{
                typeof(self) strongSelf = weakSelf;
                if (!strongSelf) return;
                strongSelf->_reconfigDebounceScheduled = NO;
                [strongSelf evaluateActiveModeHealthLockedFromSource:@"reconfig-debounced"];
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
                   _guardQueue, ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        strongSelf->_reconfigDebounceScheduled = NO;
        [strongSelf evaluateActiveModeHealthLockedFromSource:@"reconfig"];
    });
}

- (void)evaluateActiveModeHealthLockedFromSource:(NSString *)source {
    (void)source;
    if (_state == BaldurDisplayModeStateNormal ||
        _state == BaldurDisplayModeStateRecovering ||
        _transitioning) {
        return;
    }

    // 1. Monotonic confirmation timeout check (redundant safety alongside _confirmTimer).
    if (_state == BaldurDisplayModeStatePendingConfirm &&
        monotonicNowSeconds() >= _confirmDeadlineMono) {
        [self beginRecoveryLockedWithReason:@"15 秒未确认，已自动恢复平板内屏" synchronous:NO];
        return;
    }

    // 2. L5 hardware combo-key escape hatch (Vol+ & Vol- held >= 1.5s increments recover_seq).
    if (_hasInitialRecoverSeq) {
        uint32_t curSeq = 0;
        if (queryDisplayRecoverSeq(&curSeq) && curSeq != _initialRecoverSeq) {
            [self beginRecoveryLockedWithReason:@"检测到音量加减紧急恢复组合键，已自动恢复平板内屏"
                                    synchronous:NO];
            return;
        }
    }

    // 3. P1-4 / HDMI-unplug deadlock fix: Check kern.wuji_dp HPD / link validity BEFORE
    // checking _screenAsleep so an HDMI unplug (which causes WindowServer to see 0 displays
    // and immediately fire ScreensDidSleep) is never masked by screen sleep!
    if ([self isExternalDpDisconnectedLocked]) {
        [self beginRecoveryLockedWithReason:@"检测到外接显示器 DP 链路断开或状态不可读，已自动恢复平板内屏"
                                synchronous:NO
                            allowFromNormal:NO
                                   isUnplug:YES];
        return;
    }

    // 4. P1-6: While macOS screens are asleep, do not treat external display sleep/inactive as unplug,
    // EXCEPT when BOTH built-in AND external displays are offline (0 displays — unplug deadlock!).
    if (_screenAsleep) {
        CGDirectDisplayID curBuiltin = [self findBuiltinDisplayIDIncludingDisabledLocked:_builtinDisplayID];
        BOOL builtinOfflineOrDisabled =
            (curBuiltin != kCGNullDirectDisplay &&
             (!CGDisplayIsOnline(curBuiltin) || !CGDisplayIsActive(curBuiltin)));
        BOOL externalOffline =
            (_externalDisplayID == kCGNullDirectDisplay || !CGDisplayIsOnline(_externalDisplayID));
        if (builtinOfflineOrDisabled && externalOffline) {
            [self beginRecoveryLockedWithReason:@"息屏期间检测到外接显示器已离线且平板内屏关闭，已自动恢复平板内屏"
                                    synchronous:NO
                                allowFromNormal:NO
                                       isUnplug:YES];
        }
        return;
    }

    // 5. P1-4: Strictly track the locked _externalDisplayID (never masked by virtual/other displays).
    if (_externalDisplayID == kCGNullDirectDisplay ||
        !CGDisplayIsOnline(_externalDisplayID) ||
        !CGDisplayIsActive(_externalDisplayID)) {
        [self beginRecoveryLockedWithReason:@"锁定外接显示器已离线或无活跃输出，已自动恢复平板内屏"
                                synchronous:NO
                            allowFromNormal:NO
                                   isUnplug:YES];
        return;
    }

    // 6. Detect external topology drift after initial transition grace period.
    double now = monotonicNowSeconds();
    if (_activeEngine == BaldurDisplayModeEngineSkyLight) {
        CGDirectDisplayID curBuiltin = [self findBuiltinDisplayIDIncludingDisabledLocked:_builtinDisplayID];
        if (curBuiltin != kCGNullDirectDisplay && CGDisplayIsOnline(curBuiltin) &&
            CGDisplayIsActive(curBuiltin) && now > _suppressReconfigUntilMono + 1.0) {
            [self beginRecoveryLockedWithReason:@"检测到平板内屏已被系统重新启用，已自动恢复亮度"
                                    synchronous:NO];
            return;
        }
    } else {
        CGDirectDisplayID checkBuiltin = [self findBuiltinDisplayIDIncludingDisabledLocked:_builtinDisplayID];
        if (checkBuiltin != kCGNullDirectDisplay &&
            CGDisplayMirrorsDisplay(checkBuiltin) != _externalDisplayID &&
            now > _suppressReconfigUntilMono + 1.0) {
            [self beginRecoveryLockedWithReason:@"内屏已退出目标镜像关系，已自动恢复平板内屏"
                                    synchronous:NO];
            return;
        }
    }
}

#pragma mark - 15-Second Non-Blocking Confirmation Panel (Main Queue Only)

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

- (NSString *)confirmBodyTextForEngine:(BaldurDisplayModeEngine)engine seconds:(int)seconds {
    if (engine == BaldurDisplayModeEngineSkyLight) {
        return [NSString stringWithFormat:
                @"已请求逻辑关闭平板内屏并关闭内屏背光（自动触控静音受内核设置控制）。\n"
                @"若未点击保留，将在 %d 秒后自动恢复平板内屏（按 Enter/Esc 立即恢复）。",
                seconds];
    }
    return [NSString stringWithFormat:
            @"已请求镜像熄屏兼容模式并关闭内屏背光（拔线或超时自动恢复）。\n"
            @"若未点击保留，将在 %d 秒后自动恢复平板内屏（按 Enter/Esc 立即恢复）。",
            seconds];
}

- (BOOL)showConfirmationPanelOnDisplay:(CGDirectDisplayID)externalID
                    expectedGeneration:(uint64_t)expectedGen {
    [self closeConfirmPanelOnMain];

    __block BaldurDisplayModeEngine engine = BaldurDisplayModeEngineNone;
    __block int remainingSecs = kConfirmTimeoutSeconds;
    __block BOOL stillPending = NO;
    [self runOnGuardQueueSync:^{
        stillPending = (self->_generation == expectedGen &&
                        self->_state == BaldurDisplayModeStatePendingConfirm);
        engine = self->_activeEngine;
        remainingSecs = self->_confirmSecondsRemaining;
    }];
    if (!stillPending) {
        return NO;
    }

    NSRect frame = NSMakeRect(0, 0, 390, 152);
    BaldurConfirmPanel *panel = [[BaldurConfirmPanel alloc]
        initWithContentRect:frame
                  styleMask:NSWindowStyleMaskTitled
                    backing:NSBackingStoreBuffered
                      defer:NO];
    if (!panel) {
        return NO;
    }
    panel.title = @"仅在外接显示器显示";
    panel.level = NSFloatingWindowLevel;
    panel.hidesOnDeactivate = NO;
    panel.releasedWhenClosed = NO;
    // P0-1: CanJoinAllSpaces and MoveToActiveSpace are mutually exclusive in AppKit;
    // keep only CanJoinAllSpaces | FullScreenAuxiliary.
    panel.collectionBehavior =
        (NSWindowCollectionBehaviorCanJoinAllSpaces |
         NSWindowCollectionBehaviorFullScreenAuxiliary);

    __weak typeof(self) weakSelf = self;
    panel.onCancelAction = ^{
        typeof(self) strongSelf = weakSelf;
        if (!strongSelf) return;
        strongSelf.preferExternalOnlyWhenConnected = NO;
        [strongSelf restoreInternalDisplayWithReason:@"已取消并恢复平板内屏"];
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

    NSTextField *body = [NSTextField labelWithString:[self confirmBodyTextForEngine:engine seconds:remainingSecs]];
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
    return YES;
}

- (void)onConfirmKeepClicked:(id)sender {
    (void)sender;
    [self confirmExternalOnlyMode];
}

- (void)onConfirmCancelClicked:(id)sender {
    (void)sender;
    self.preferExternalOnlyWhenConnected = NO;
    [self restoreInternalDisplayWithReason:@"已取消并恢复平板内屏"];
}

- (void)closeConfirmPanelOnMain {
    if (_confirmPanel) {
        _confirmPanel.onCancelAction = nil;
        [_confirmPanel orderOut:nil];
        _confirmPanel = nil;
        _confirmBodyLabel = nil;
    }
}

@end
