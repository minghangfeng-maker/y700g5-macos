// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, NativeKeyStoreEvents contributors. All rights reserved.
//
// Software AppleKeyStore service adapted from UniXNU/AppleKeyStoreState (pins/keystore.lock.toml).
// Provides the device/system keybag (handles 0 and -3) for bluetoothd link keys and one deterministic
// software keybag per user UID (UID >= 500, handles -uid and session alias -2) for secd's Data Protection
// Keychain and applekeystored's user.kb load/unlock lifecycle. All wrapping uses a software 8-byte truncated
// SHA-256 MAC and SHA-256 counter-mode XOR stream keyed from /chosen/unique-chip-id (with UID and class
// domain separation for user bags) — not hardware SEP protection and not RFC 3394 AES Key Wrap.
//
// Every task may open the service: macOS's AppleSEPKeyStore refuses no task at open and checks entitlements
// per selector. What needs no entitlement there needs none here: the lock-state queries (selectors 7, 17, 35,
// allowed for every client in AppleSEPKeyStore's handle check).
// The device keybag locks with the screen (DeviceLock): loginwindow skips the password on wake when a
// password-less unlock succeeds. The configuration (30, 31) holds only the screen-lock grace period.
// Software FileVault / SecureToken operations (selectors 74..78, 84, 85) wrap per-user verifiers and volume
// access tokens using PBKDF2-HMAC-SHA512 and HMAC-SHA256 keyed from /chosen/unique-chip-id, gated on
// com.apple.keystore.filevault (root); device ownership queries return kIOReturnUnsupportedMode (no SEP LocalPolicy).
// Key wrapping, the keybag lifecycle and the system bag's handle, UUID and generation stay behind the
// capability whitelist (kClientPolicy). Unauthorized -uid device-state queries return kIOReturnNotFound
// (matching upstream AppleKeyStoreState) so LocalAuthentication stays on OpenDirectory / acm_fastsim=1.
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/copyio.h>
#include <libkern/crypto/sha2.h>
#include <pexpert/pexpert.h>
#include <mach/mach_time.h>
#include <string.h>
#include <sys/codesign.h>
#include <sys/dirent.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <sys/random.h>
#include <sys/uio.h>
#include <sys/vnode.h>

namespace baldur_aks {
constexpr uint32_t kSelCreateBag = 2, kSelSaveBag = 3, kSelUnloadBag = 4, kSelSetSystem = 5, kSelLoadBag = 6;
constexpr uint32_t kSelLockState = 7, kSelWrapKey = 10, kSelUnwrapKey = 11, kSelUnlockBag = 12, kSelLockBag = 13;
constexpr uint32_t kSelGetSystem = 14, kSelDeviceState = 17, kSelBagUuid = 23, kSelExtendedDeviceState = 35;
constexpr uint32_t kSelSetConfig = 30, kSelGetConfig = 31, kSelGeneration = 40, kSelCacheFlow = 160;
constexpr uint32_t kSelLockDevice = 8, kSelUnlockDevice = 9, kSelChangeSecret = 15, kSelLockDeviceNow = 32;
constexpr uint32_t kSelFvNewVek = 74, kSelFvVerify = 75, kSelFvNewKek = 76;
constexpr uint32_t kSelFvRewrap = 77, kSelFvGetSize = 78, kSelFvSetProtection = 84, kSelFvGetBlobState = 85;

constexpr size_t kMinChipIdBytes = 8, kTagBytes = 8, kMaxKeyBytes = 256, kUserBlobBytes = 24;
constexpr size_t kMaxConfigBytes = 1024;  // a configuration DER: the grace period plus a passcode or ACM handle
constexpr size_t kMaxSecretBytes = 1024;  // loginwindow sends strnlen(password, 1024) bytes to MKBUnlockDevice
constexpr int64_t kMaxGracePeriod = 0x7fffffff;  // MobileKeyBag reads this value as "screen lock off"
constexpr uint64_t kSystemHandle = 0, kLockedState = 1, kUnlockedSinceBoot = 4;
constexpr uint32_t kStateFlags = 4, kUnlockedState = 0, kMinUserUid = 500;
constexpr int64_t kLockingState = 2;  // MobileKeyBag's "locking": a lock requested, its grace period running
constexpr int32_t kStagingHandle = 1, kSessionHandle = -2, kDeviceHandle = -3, kAnyCallerDeviceHandle = -6;
constexpr IOReturn kAksError = static_cast<IOReturn>(0xe00002bc);
constexpr IOReturn kAksAuthError = static_cast<IOReturn>(0xe00002ce);  // kIOReturnNotReadable -> PlistFile invalid credentials
constexpr IOReturn kAksUnsupported = static_cast<IOReturn>(0xe00002e6);  // kIOReturnUnsupportedMode -> ownership not supported
constexpr IOReturn kAksNotFound = static_cast<IOReturn>(0xe00002f0);  // kIOReturnNotFound -> MobileKeyBag -8

// Capabilities granted by kClientPolicy on open(). Lock state needs none.
constexpr uint32_t kCapState = 1u << 0;  // system keybag handle, UUID, generation and cache flow (14, 23, 40, 160)
constexpr uint32_t kCapKeys  = 1u << 1;  // wrap/unwrap keys and own session/user keybag crypto
constexpr uint32_t kCapBags  = 1u << 2;  // create/save/load/set_system/unlock/lock/unload user keybags
constexpr uint32_t kCapDevice = 1u << 3;  // lock and unlock the device keybag, change its password (8, 9, 15, 32)
constexpr uint32_t kCapConfig = 1u << 4;  // change the configuration without a passcode (30)
constexpr uint32_t kCapFileVault = 1u << 5;     // software FileVault / SecureToken operations (74..78, 84, 85)
constexpr uint32_t kCapDomainSelect = 1u << 6;  // console-domain selection in aks_fv_verify_user_opts (opts & 2)

struct ClientRule {
    const char *entitlement;
    const char *requiredAlso;
    bool requireAdmin;
    uint32_t caps;
};

// Entitlement-to-capability policy table (evaluated additively in open(); add rows here without changing structure).
// Verified against macOS 27.3 (26C62) OS volume:
//   - access-keychain-keys: secd (UID 501 / root), securityd_system, coreauthd
//   - domain.select + config.set.user_uuid (root): matches only /usr/libexec/applekeystored
//     (excludes keybagd which lacks domain.select, and opendirectoryd/loginwindow/storagekitd which lack config.set.user_uuid)
//   - BluetoothServices (root): bluetoothd
//   - device: the tasks AppleSEPKeyStore lets lock and unlock the device keybag (client flag 0x10)
//   - config.set: loginwindow
//   - filevault (root): opendirectoryd, storagekitd, authd, coreauthd, keybagd, applekeystored, syspolicyd
//   - domain.select (root): opendirectoryd, applekeystored (console domain opts & 2 in aks_fv_verify_user_opts)
constexpr ClientRule kClientPolicy[] = {
    {"com.apple.keystore.access-keychain-keys", nullptr, false, kCapState | kCapKeys},
    {"com.apple.keystore.domain.select", "com.apple.keystore.config.set.user_uuid", true, kCapState | kCapBags},
    {"com.apple.BluetoothServices", nullptr, true, kCapState},
    {"com.apple.keystore.device", nullptr, false, kCapDevice},
    {"com.apple.keystore.config.set", nullptr, false, kCapConfig},
    {"com.apple.keystore.filevault", nullptr, true, kCapFileVault},
    {"com.apple.keystore.domain.select", nullptr, true, kCapDomainSelect},
};

void wipe(void *buf, size_t n)
{
    volatile uint8_t *p = static_cast<volatile uint8_t *>(buf);
    for (size_t i = 0; i < n; ++i)
        p[i] = 0;
}

bool ctEqual(const uint8_t *a, const uint8_t *b, size_t n)
{
    volatile uint8_t diff = 0;
    for (size_t i = 0; i < n; ++i)
        diff = static_cast<uint8_t>(diff | static_cast<uint8_t>(a[i] ^ b[i]));
    return diff == 0;
}

void putLe32(uint8_t out[4], uint32_t v)
{
    out[0] = static_cast<uint8_t>(v);
    out[1] = static_cast<uint8_t>(v >> 8);
    out[2] = static_cast<uint8_t>(v >> 16);
    out[3] = static_cast<uint8_t>(v >> 24);
}

uint32_t getLe32(const uint8_t in[4])
{
    return static_cast<uint32_t>(in[0]) | (static_cast<uint32_t>(in[1]) << 8) |
           (static_cast<uint32_t>(in[2]) << 16) | (static_cast<uint32_t>(in[3]) << 24);
}

bool normHandle(uint64_t raw, int32_t &out)
{
    uint64_t hi = raw >> 32;
    if (hi != 0 && hi != 0xffffffffULL)
        return false;
    out = static_cast<int32_t>(static_cast<uint32_t>(raw));
    return !(hi == 0xffffffffULL && out >= 0);
}

bool isSystemBag(uint64_t raw)
{
    int32_t h = 0;
    return normHandle(raw, h) && (h == 0 || h == -3);
}

size_t readUniqueChipId(uint8_t *out, size_t capacity)
{
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *data = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    size_t len = data ? data->getLength() : 0;
    const uint8_t *bytes = len ? static_cast<const uint8_t *>(data->getBytesNoCopy()) : nullptr;
    uint8_t nonZero = 0;
    if (bytes && len >= kMinChipIdBytes && len <= capacity) {
        for (size_t i = 0; i < len; ++i) {
            out[i] = bytes[i];
            nonZero |= bytes[i];
        }
    } else {
        len = 0;
    }
    if (chosen)
        chosen->release();
    return nonZero ? len : 0;
}

bool deviceKey(uint8_t key[SHA256_DIGEST_LENGTH])
{
    uint8_t id[32];
    size_t n = readUniqueChipId(id, sizeof(id));
    if (!n)
        return false;
    static const char kDomain[] = "UniXNU AppleKeyStore v1";
    SHA256_CTX ctx;
    SHA256_Init(&ctx);
    SHA256_Update(&ctx, kDomain, sizeof(kDomain) - 1);
    SHA256_Update(&ctx, id, n);
    SHA256_Final(key, &ctx);
    wipe(id, sizeof(id));
    return true;
}

bool userBagUuid(uint32_t uid, uint8_t uuid[16])
{
    uint8_t dev[SHA256_DIGEST_LENGTH], digest[SHA256_DIGEST_LENGTH], ule[4];
    if (!deviceKey(dev))
        return false;
    const uint8_t label = 'V';
    putLe32(ule, uid);
    SHA256_CTX ctx;
    SHA256_Init(&ctx);
    SHA256_Update(&ctx, dev, sizeof(dev));
    SHA256_Update(&ctx, &label, 1);
    SHA256_Update(&ctx, ule, sizeof(ule));
    SHA256_Final(digest, &ctx);
    memcpy(uuid, digest, 16);
    wipe(dev, sizeof(dev));
    wipe(digest, sizeof(digest));
    return true;
}

bool userClassKey(uint32_t uid, uint32_t keyclass, uint8_t key[SHA256_DIGEST_LENGTH])
{
    uint8_t dev[SHA256_DIGEST_LENGTH], uuid[16], ule[4], cle[4];
    if (!deviceKey(dev) || !userBagUuid(uid, uuid)) {
        wipe(dev, sizeof(dev));
        return false;
    }
    const uint8_t label = 'K';
    putLe32(ule, uid);
    putLe32(cle, keyclass);
    SHA256_CTX ctx;
    SHA256_Init(&ctx);
    SHA256_Update(&ctx, dev, sizeof(dev));
    SHA256_Update(&ctx, &label, 1);
    SHA256_Update(&ctx, ule, sizeof(ule));
    SHA256_Update(&ctx, uuid, sizeof(uuid));
    SHA256_Update(&ctx, cle, sizeof(cle));
    SHA256_Final(key, &ctx);
    wipe(dev, sizeof(dev));
    wipe(uuid, sizeof(uuid));
    return true;
}

bool encodeUserBlob(uint32_t uid, uint8_t blob[kUserBlobBytes])
{
    uint8_t dev[SHA256_DIGEST_LENGTH], digest[SHA256_DIGEST_LENGTH];
    if (!deviceKey(dev))
        return false;
    memcpy(blob, "UKB2", 4);
    putLe32(blob + 4, 1);
    putLe32(blob + 8, uid);
    putLe32(blob + 12, 0);
    const uint8_t label = 'B';
    SHA256_CTX ctx;
    SHA256_Init(&ctx);
    SHA256_Update(&ctx, dev, sizeof(dev));
    SHA256_Update(&ctx, &label, 1);
    SHA256_Update(&ctx, blob, 16);
    SHA256_Final(digest, &ctx);
    memcpy(blob + 16, digest, kTagBytes);
    wipe(dev, sizeof(dev));
    wipe(digest, sizeof(digest));
    return true;
}

bool decodeUserBlob(const uint8_t *blob, size_t len, uint32_t &uidOut)
{
    if (!blob || len != kUserBlobBytes || memcmp(blob, "UKB2", 4) != 0 ||
        getLe32(blob + 4) != 1 || getLe32(blob + 12) != 0)
        return false;
    uint32_t uid = getLe32(blob + 8);
    if (uid != 0 && uid < kMinUserUid)
        return false;
    uint8_t expected[kUserBlobBytes];
    if (!encodeUserBlob(uid, expected))
        return false;
    uint8_t diff = 0;
    for (size_t i = 16; i < kUserBlobBytes; ++i)
        diff |= static_cast<uint8_t>(expected[i] ^ blob[i]);
    wipe(expected, sizeof(expected));
    if (diff)
        return false;
    uidOut = uid;
    return true;
}

// Per-UID software keybag table: one node per UID (no fixed bag cap, no dynamic handle pool), plus one fixed
// staging slot (handle 1) for applekeystored's two-step create/load -> set_system -> unload handshake.
class UserBagStore {
    struct Node {
        uint32_t uid;
        bool registered;
        bool unlocked;
        Node *next;
    };
    struct Staging {
        bool active;
        bool unlocked;
        uint32_t uid;
    };
    IOLock *fLock = nullptr;
    Node *fHead = nullptr;
    Staging fStaging{false, false, 0};

    Node *findLocked(uint32_t uid) const
    {
        for (Node *n = fHead; n; n = n->next) {
            if (n->uid == uid)
                return n;
        }
        return nullptr;
    }

    Node *ensureLocked(uint32_t uid, bool defaultUnlocked)
    {
        if (Node *n = findLocked(uid))
            return n;
        Node *n = static_cast<Node *>(IOMallocZero(sizeof(Node)));
        if (!n)
            return nullptr;
        n->uid = uid;
        n->registered = false;
        n->unlocked = defaultUnlocked;
        n->next = fHead;
        fHead = n;
        return n;
    }

public:
    bool init()
    {
        fLock = IOLockAlloc();
        return fLock != nullptr;
    }

    void destroy()
    {
        if (!fLock)
            return;
        IOLockLock(fLock);
        Node *n = fHead;
        fHead = nullptr;
        fStaging = Staging{false, false, 0};
        IOLockUnlock(fLock);
        while (n) {
            Node *next = n->next;
            IOFree(n, sizeof(Node));
            n = next;
        }
        IOLockFree(fLock);
        fLock = nullptr;
    }


    IOReturn createBag(int32_t &handleOut)
    {
        if (!fLock)
            return kAksError;
        uint8_t dev[SHA256_DIGEST_LENGTH];
        if (!deviceKey(dev))
            return kAksError;
        wipe(dev, sizeof(dev));
        IOLockLock(fLock);
        fStaging = Staging{true, true, 0};
        IOLockUnlock(fLock);
        handleOut = kStagingHandle;
        return kIOReturnSuccess;
    }

    IOReturn loadBag(const uint8_t *blob, size_t len, int32_t &handleOut)
    {
        if (!fLock)
            return kAksError;
        uint32_t uid = 0;
        if (!decodeUserBlob(blob, len, uid))
            return kAksError;
        IOLockLock(fLock);
        fStaging = Staging{true, false, uid};
        IOLockUnlock(fLock);
        handleOut = kStagingHandle;
        return kIOReturnSuccess;
    }

    IOReturn saveBag(uint64_t rawHandle, uint8_t blob[kUserBlobBytes])
    {
        int32_t h = 0;
        if (!fLock || !normHandle(rawHandle, h))
            return kAksError;
        uint32_t uid = 0;
        bool ok = false;
        IOLockLock(fLock);
        if (h == kStagingHandle) {
            ok = fStaging.active;
            uid = fStaging.uid;
        } else if (h < -3) {
            int64_t neg = -static_cast<int64_t>(h);
            if (neg >= kMinUserUid && neg <= 0x7fffffffLL) {
                Node *n = findLocked(static_cast<uint32_t>(neg));
                if (n && n->registered) {
                    ok = true;
                    uid = n->uid;
                }
            }
        }
        IOLockUnlock(fLock);
        if (!ok)
            return kAksError;
        return encodeUserBlob(uid, blob) ? kIOReturnSuccess : kAksError;
    }

    IOReturn setSystem(uint64_t rawHandle, uint64_t rawTarget, uint32_t callerUid)
    {
        int32_t h = 0, t = 0;
        if (!fLock || !normHandle(rawHandle, h) || !normHandle(rawTarget, t) || h != kStagingHandle)
            return kAksError;
        uint32_t uid = 0;
        if (t == 0)
            uid = 0;
        else if (t == -3)
            uid = callerUid;
        else if (t >= static_cast<int32_t>(kMinUserUid))
            uid = static_cast<uint32_t>(t);
        else
            return kAksError;
        IOLockLock(fLock);
        if (!fStaging.active || (uid != 0 && fStaging.uid != 0 && fStaging.uid != uid)) {
            IOLockUnlock(fLock);
            return kAksError;
        }
        IOReturn rc = kIOReturnSuccess;
        if (uid >= kMinUserUid) {
            Node *n = ensureLocked(uid, fStaging.unlocked);
            if (!n) {
                rc = kIOReturnNoMemory;
            } else {
                n->registered = true;
                n->unlocked = fStaging.unlocked;
                fStaging.uid = uid;
            }
        }
        IOLockUnlock(fLock);
        return rc;
    }

    IOReturn unloadBag(uint64_t rawHandle)
    {
        int32_t h = 0;
        if (!fLock || !normHandle(rawHandle, h))
            return kAksError;
        bool ok = false;
        IOLockLock(fLock);
        if (h == kStagingHandle) {
            ok = fStaging.active;
            fStaging = Staging{false, false, 0};
        } else if (h < -3) {
            int64_t neg = -static_cast<int64_t>(h);
            if (neg >= kMinUserUid && neg <= 0x7fffffffLL) {
                if (Node *n = findLocked(static_cast<uint32_t>(neg)); n && n->registered) {
                    n->registered = false;
                    n->unlocked = false;
                    ok = true;
                }
            }
        }
        IOLockUnlock(fLock);
        return ok ? kIOReturnSuccess : kAksError;
    }

    IOReturn setUnlocked(uint64_t rawHandle, bool unlocked)
    {
        int32_t h = 0;
        if (!fLock || !normHandle(rawHandle, h))
            return kAksError;
        IOReturn rc = kAksError;
        IOLockLock(fLock);
        if (h == kStagingHandle) {
            if (fStaging.active) {
                fStaging.unlocked = unlocked;
                if (fStaging.uid >= kMinUserUid) {
                    if (Node *n = ensureLocked(fStaging.uid, unlocked))
                        n->unlocked = unlocked;
                }
                rc = kIOReturnSuccess;
            }
        } else if (h < -3) {
            int64_t neg = -static_cast<int64_t>(h);
            if (neg >= kMinUserUid && neg <= 0x7fffffffLL) {
                Node *n = ensureLocked(static_cast<uint32_t>(neg), unlocked);
                if (!n) {
                    rc = kIOReturnNoMemory;
                } else {
                    n->unlocked = unlocked;
                    rc = kIOReturnSuccess;
                }
            }
        }
        IOLockUnlock(fLock);
        return rc;
    }

    bool queryStaging(uint32_t &uidOut, bool &unlockedOut) const
    {
        if (!fLock)
            return false;
        IOLockLock(fLock);
        const bool ok = fStaging.active;
        if (ok) {
            uidOut = fStaging.uid;
            unlockedOut = fStaging.unlocked;
        }
        IOLockUnlock(fLock);
        return ok;
    }

    bool queryUser(uint32_t uid, bool requireRegistered, bool &unlockedOut) const
    {
        if (!fLock || uid < kMinUserUid)
            return false;
        IOLockLock(fLock);
        const Node *n = findLocked(uid);
        bool ok = false;
        if (requireRegistered) {
            if (n && n->registered) {
                unlockedOut = n->unlocked;
                ok = true;
            }
        } else {
            unlockedOut = n ? n->unlocked : true;
            ok = true;
        }
        IOLockUnlock(fLock);
        return ok;
    }
};

// With no Secure Enclave, a password is checked as OpenDirectory checks it (shadowhash_helpers_verify), against
// the SALTED-SHA512-PBKDF2 entry of the user's local record; nothing of it is kept.
constexpr char kUsersDirectory[] = "/private/var/db/dslocal/nodes/Default/users";
constexpr size_t kMaxRecordBytes = 1u << 20;  // a record with its jpegphoto: tens of KiB
constexpr size_t kMaxShadowBytes = 4096;      // SALTED-SHA512-PBKDF2 and SRP-RFC5054-4096-SHA512-PBKDF2: under 1 KiB
// shadowhash_helpers_verify: CCKeyDerivationPBKDF derivedKeyLen 0x80, saltLen 0x20.
constexpr size_t kEntropyBytes = 128, kSaltBytes = 32;
// PBKDF2 needs one (RFC 8018 5.2). OpenDirectory calibrates to 100 ms (CCCalibratePBKDF), about a million on the
// fastest Apple CPUs; ten times that bounds how long a corrupt count holds the caller.
constexpr int64_t kMinIterations = 1, kMaxIterations = 10000000;
constexpr size_t kDirectoryChunk = 8192;

struct ShadowHash {
    uint8_t entropy[kEntropyBytes], salt[kSaltBytes];
    int64_t iterations;
};

// bplist00 reader: every offset, length and reference is bounds-checked; an unexpected object fails the lookup.
class PropertyList {
    const uint8_t *fBytes = nullptr;
    size_t fTable = 0;  // offset table; objects lie in [8, fTable)
    uint64_t fCount = 0, fTop = 0;
    uint8_t fOffsetSize = 0, fRefSize = 0;

    static uint64_t bigEndian(const uint8_t *p, size_t n)
    {
        uint64_t v = 0;
        for (size_t i = 0; i < n; ++i)
            v = (v << 8) | p[i];
        return v;
    }

    static bool validWidth(uint8_t width) { return width == 1 || width == 2 || width == 4 || width == 8; }

    uint64_t refAt(size_t at) const { return bigEndian(fBytes + at, fRefSize); }

    // count: bytes for an integer, elements otherwise.
    bool object(uint64_t ref, uint8_t &type, uint64_t &count, size_t &body) const
    {
        if (ref >= fCount)
            return false;
        const uint64_t at = bigEndian(fBytes + fTable + ref * fOffsetSize, fOffsetSize);
        if (at < 8 || at >= fTable)
            return false;
        type = fBytes[at] >> 4;
        count = fBytes[at] & 0xf;
        body = static_cast<size_t>(at) + 1;
        if (type == 0x1) {
            if (count > 3 || (size_t(1) << count) > fTable - body)
                return false;
            count = size_t(1) << count;
            return true;
        }
        if (count == 0xf) {
            if (body >= fTable || (fBytes[body] >> 4) != 0x1 || (fBytes[body] & 0xf) > 3)
                return false;
            const size_t width = size_t(1) << (fBytes[body] & 0xf);
            if (width > fTable - body - 1)
                return false;
            count = bigEndian(fBytes + body + 1, width);
            body += 1 + width;
        }
        return true;
    }

    bool fits(size_t body, uint64_t count, size_t unit) const { return count <= (fTable - body) / unit; }

    bool typed(uint64_t ref, uint8_t want, size_t unit, uint64_t &count, size_t &body) const
    {
        uint8_t type = 0;
        return object(ref, type, count, body) && type == want && fits(body, count, unit);
    }

public:
    bool open(const uint8_t *bytes, size_t n)
    {
        if (n < 8 + 1 + 32 || memcmp(bytes, "bplist00", 8) != 0)
            return false;
        const uint8_t *trailer = bytes + n - 32;
        const uint64_t table = bigEndian(trailer + 24, 8);
        fOffsetSize = trailer[6];
        fRefSize = trailer[7];
        fCount = bigEndian(trailer + 8, 8);
        fTop = bigEndian(trailer + 16, 8);
        if (!validWidth(fOffsetSize) || !validWidth(fRefSize) || !fCount || fTop >= fCount || table < 9 ||
            table > n - 32 || fCount > (n - 32 - table) / fOffsetSize)
            return false;
        fBytes = bytes;
        fTable = static_cast<size_t>(table);
        return true;
    }

    uint64_t top() const { return fTop; }

    // Every key must be a string; the key must occur once.
    bool lookup(uint64_t dict, const char *key, uint64_t &value) const
    {
        uint64_t count = 0;
        size_t body = 0, found = 0;
        if (!typed(dict, 0xd, 2u * fRefSize, count, body))
            return false;
        const size_t keyLen = strlen(key);
        for (uint64_t i = 0; i < count; ++i) {
            uint8_t type = 0;
            uint64_t chars = 0;
            size_t at = 0;
            if (!object(refAt(body + i * fRefSize), type, chars, at) || (type != 0x5 && type != 0x6) ||
                !fits(at, chars, type == 0x5 ? 1 : 2))
                return false;
            if (type == 0x5 && chars == keyLen && memcmp(fBytes + at, key, keyLen) == 0) {
                value = refAt(body + (count + i) * fRefSize);
                ++found;
            }
        }
        return found == 1;
    }

    bool only(uint64_t array, uint64_t &element) const
    {
        uint64_t count = 0;
        size_t body = 0;
        if (!typed(array, 0xa, fRefSize, count, body) || count != 1)
            return false;
        element = refAt(body);
        return true;
    }

    bool data(uint64_t ref, const uint8_t *&bytes, size_t &len) const
    {
        uint64_t count = 0;
        size_t body = 0;
        if (!typed(ref, 0x4, 1, count, body))
            return false;
        bytes = fBytes + body;
        len = static_cast<size_t>(count);
        return true;
    }

    bool ascii(uint64_t ref, const uint8_t *&chars, size_t &len) const
    {
        uint64_t count = 0;
        size_t body = 0;
        if (!typed(ref, 0x5, 1, count, body))
            return false;
        chars = fBytes + body;
        len = static_cast<size_t>(count);
        return true;
    }

    // Integers of 1, 2 and 4 bytes are unsigned, of 8 bytes signed.
    bool integer(uint64_t ref, int64_t &value) const
    {
        uint64_t width = 0;
        size_t body = 0;
        if (!typed(ref, 0x1, 1, width, body))
            return false;
        value = static_cast<int64_t>(bigEndian(fBytes + body, static_cast<size_t>(width)));
        return true;
    }
};

bool recordUid(const PropertyList &record, uint32_t &uid)
{
    uint64_t array = 0, element = 0;
    const uint8_t *chars = nullptr;
    size_t len = 0;
    if (!record.lookup(record.top(), "uid", array) || !record.only(array, element) ||
        !record.ascii(element, chars, len) || !len || len > 10)
        return false;
    uint64_t value = 0;
    for (size_t i = 0; i < len; ++i) {
        if (chars[i] < '0' || chars[i] > '9')
            return false;
        value = value * 10 + (chars[i] - '0');
    }
    if (value > 0x7fffffff)
        return false;
    uid = static_cast<uint32_t>(value);
    return true;
}

bool recordShadowHash(const PropertyList &record, ShadowHash &hash)
{
    uint64_t array = 0, element = 0, entry = 0, field = 0;
    const uint8_t *bytes = nullptr;
    size_t len = 0;
    PropertyList shadow;
    if (!record.lookup(record.top(), "ShadowHashData", array) || !record.only(array, element) ||
        !record.data(element, bytes, len) || len > kMaxShadowBytes || !shadow.open(bytes, len) ||
        !shadow.lookup(shadow.top(), "SALTED-SHA512-PBKDF2", entry))
        return false;
    if (!shadow.lookup(entry, "entropy", field) || !shadow.data(field, bytes, len) || len != kEntropyBytes)
        return false;
    memcpy(hash.entropy, bytes, kEntropyBytes);
    if (!shadow.lookup(entry, "salt", field) || !shadow.data(field, bytes, len) || len != kSaltBytes)
        return false;
    memcpy(hash.salt, bytes, kSaltBytes);
    return shadow.lookup(entry, "iterations", field) && shadow.integer(field, hash.iterations) &&
           hash.iterations >= kMinIterations && hash.iterations <= kMaxIterations;
}

// Only a root-owned file no one else can write; free with IOFreeData(buffer, len).
uint8_t *readRootFile(const char *path, size_t cap, size_t &len)
{
    vfs_context_t ctx = vfs_context_kernel();
    vnode_t vp = NULLVP;
    if (vnode_open(path, FREAD, 0, VNODE_LOOKUP_NOFOLLOW, &vp, ctx))
        return nullptr;
    struct vnode_attr va;
    VATTR_INIT(&va);
    VATTR_WANTED(&va, va_uid);
    VATTR_WANTED(&va, va_mode);
    VATTR_WANTED(&va, va_data_size);
    uint8_t *buffer = nullptr;
    if (!vnode_getattr(vp, &va, ctx) && VATTR_IS_SUPPORTED(&va, va_uid) && VATTR_IS_SUPPORTED(&va, va_mode) &&
        VATTR_IS_SUPPORTED(&va, va_data_size) && vnode_isreg(vp) && va.va_uid == 0 && !(va.va_mode & 022) &&
        va.va_data_size > 0 && va.va_data_size <= cap) {
        len = static_cast<size_t>(va.va_data_size);
        buffer = static_cast<uint8_t *>(IOMallocData(len));
        int resid = 0;
        if (buffer && (vn_rdwr(UIO_READ, vp, reinterpret_cast<caddr_t>(buffer), static_cast<int>(len), 0,
                               UIO_SYSSPACE, IO_NOAUTH, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx)) ||
                       resid)) {
            wipe(buffer, len);
            IOFreeData(buffer, len);
            buffer = nullptr;
        }
    }
    vnode_close(vp, FREAD, ctx);
    return buffer;
}

// Underscore-named service accounts are skipped; a uid on two records fails.
bool readShadowHash(uint32_t uid, ShadowHash &hash)
{
    vfs_context_t ctx = vfs_context_kernel();
    vnode_t dir = NULLVP;
    if (vnode_open(kUsersDirectory, FREAD, 0, VNODE_LOOKUP_NOFOLLOW, &dir, ctx))
        return false;
    char *entries = static_cast<char *>(IOMallocData(kDirectoryChunk));
    bool ok = entries && vnode_isdir(dir);
    unsigned matches = 0;
    off_t offset = 0;
    for (int eof = 0; ok && !eof;) {
        uio_t uio = uio_create(1, offset, UIO_SYSSPACE, UIO_READ);
        int count = 0;
        ok = uio && !uio_addiov(uio, CAST_USER_ADDR_T(entries), kDirectoryChunk) &&
             !VNOP_READDIR(dir, uio, 0, &eof, &count, ctx);
        const size_t got = ok ? kDirectoryChunk - static_cast<size_t>(uio_resid(uio)) : 0;
        ok = ok && (got || eof) && (eof || uio_offset(uio) != offset);
        offset = uio ? uio_offset(uio) : offset;
        if (uio)
            uio_free(uio);
        constexpr size_t kNameAt = offsetof(struct dirent, d_name);
        for (size_t at = 0; ok && at < got;) {
            const auto *entry = reinterpret_cast<const struct dirent *>(entries + at);
            ok = got - at > kNameAt && entry->d_reclen > kNameAt && entry->d_reclen <= got - at;
            if (!ok)
                break;
            const size_t reclen = entry->d_reclen, nameLen = strnlen(entry->d_name, reclen - kNameAt);
            ok = nameLen < reclen - kNameAt && nameLen <= 255;
            if (ok && nameLen > 6 && entry->d_name[0] != '_' && entry->d_name[0] != '.' &&
                memcmp(entry->d_name + nameLen - 6, ".plist", 6) == 0) {
                char path[sizeof(kUsersDirectory) + 1 + 256];
                memcpy(path, kUsersDirectory, sizeof(kUsersDirectory) - 1);
                path[sizeof(kUsersDirectory) - 1] = '/';
                memcpy(path + sizeof(kUsersDirectory), entry->d_name, nameLen + 1);
                size_t len = 0;
                uint8_t *bytes = readRootFile(path, kMaxRecordBytes, len);
                PropertyList record;
                uint32_t recordUidValue = 0;
                if (bytes && record.open(bytes, len) && recordUid(record, recordUidValue) && recordUidValue == uid) {
                    ++matches;
                    ok = recordShadowHash(record, hash);
                }
                if (bytes) {
                    wipe(bytes, len);
                    IOFreeData(bytes, len);
                }
            }
            at += reclen;
        }
    }
    if (entries)
        IOFreeData(entries, kDirectoryChunk);
    vnode_close(dir, FREAD, ctx);
    return ok && matches == 1;
}

// inner and outer have absorbed the key's padded blocks.
void hmacBlock(const SHA512_CTX &inner, const SHA512_CTX &outer, uint8_t block[SHA512_DIGEST_LENGTH])
{
    SHA512_CTX ctx = inner;
    SHA512_Update(&ctx, block, SHA512_DIGEST_LENGTH);
    SHA512_Final(block, &ctx);
    ctx = outer;
    SHA512_Update(&ctx, block, SHA512_DIGEST_LENGTH);
    SHA512_Final(block, &ctx);
    wipe(&ctx, sizeof(ctx));
}

// PBKDF2-HMAC-SHA512 (RFC 8018 5.2).
void pbkdf2Sha512(const uint8_t *password, size_t len, const uint8_t *salt, size_t saltLen, int64_t iterations,
                  uint8_t *out, size_t outLen)
{
    uint8_t key[SHA512_BLOCK_LENGTH] = {}, pad[SHA512_BLOCK_LENGTH], u[SHA512_DIGEST_LENGTH];
    uint8_t t[SHA512_DIGEST_LENGTH];
    SHA512_CTX inner, outer, ctx;
    if (len > SHA512_BLOCK_LENGTH) {
        SHA512_Init(&ctx);
        SHA512_Update(&ctx, password, len);
        SHA512_Final(key, &ctx);
    } else if (len) {
        memcpy(key, password, len);
    }
    for (size_t i = 0; i < sizeof(pad); ++i)
        pad[i] = key[i] ^ 0x36;
    SHA512_Init(&inner);
    SHA512_Update(&inner, pad, sizeof(pad));
    for (size_t i = 0; i < sizeof(pad); ++i)
        pad[i] = key[i] ^ 0x5c;
    SHA512_Init(&outer);
    SHA512_Update(&outer, pad, sizeof(pad));
    uint32_t block = 1;
    for (size_t off = 0; off < outLen; off += SHA512_DIGEST_LENGTH, ++block) {
        const uint8_t index[4] = {
            static_cast<uint8_t>(block >> 24), static_cast<uint8_t>(block >> 16),
            static_cast<uint8_t>(block >> 8), static_cast<uint8_t>(block),
        };
        ctx = inner;
        if (saltLen)
            SHA512_Update(&ctx, salt, saltLen);
        SHA512_Update(&ctx, index, sizeof(index));
        SHA512_Final(u, &ctx);
        ctx = outer;
        SHA512_Update(&ctx, u, sizeof(u));
        SHA512_Final(u, &ctx);
        memcpy(t, u, sizeof(t));
        for (int64_t round = 1; round < iterations; ++round) {
            hmacBlock(inner, outer, u);
            for (size_t i = 0; i < sizeof(t); ++i)
                t[i] ^= u[i];
        }
        const size_t take = outLen - off < SHA512_DIGEST_LENGTH ? outLen - off : SHA512_DIGEST_LENGTH;
        memcpy(out + off, t, take);
    }
    wipe(key, sizeof(key));
    wipe(pad, sizeof(pad));
    wipe(u, sizeof(u));
    wipe(t, sizeof(t));
    wipe(&inner, sizeof(inner));
    wipe(&outer, sizeof(outer));
    wipe(&ctx, sizeof(ctx));
}

// PBKDF2-HMAC-SHA512 (RFC 8018 5.2), compared in constant time.
bool passwordMatches(const uint8_t *password, size_t len, const ShadowHash &hash)
{
    uint8_t derived[kEntropyBytes];
    pbkdf2Sha512(password, len, hash.salt, kSaltBytes, hash.iterations, derived, sizeof(derived));
    const bool ok = ctEqual(derived, hash.entropy, sizeof(derived));
    wipe(derived, sizeof(derived));
    return ok;
}

constexpr size_t kSha256BlockBytes = 64;

struct ByteSpan {
    const uint8_t *data;
    size_t len;
};

void hmacSha256(const uint8_t *key, size_t keyLen, const ByteSpan *chunks, size_t count,
                uint8_t out[SHA256_DIGEST_LENGTH])
{
    uint8_t k[kSha256BlockBytes] = {}, pad[kSha256BlockBytes], inner[SHA256_DIGEST_LENGTH];
    SHA256_CTX ctx;
    if (keyLen > sizeof(k)) {
        SHA256_Init(&ctx);
        SHA256_Update(&ctx, key, keyLen);
        SHA256_Final(k, &ctx);
    } else if (keyLen) {
        memcpy(k, key, keyLen);
    }
    for (size_t i = 0; i < sizeof(pad); ++i)
        pad[i] = k[i] ^ 0x36;
    SHA256_Init(&ctx);
    SHA256_Update(&ctx, pad, sizeof(pad));
    for (size_t i = 0; i < count; ++i) {
        if (chunks[i].len)
            SHA256_Update(&ctx, chunks[i].data, chunks[i].len);
    }
    SHA256_Final(inner, &ctx);
    for (size_t i = 0; i < sizeof(pad); ++i)
        pad[i] = k[i] ^ 0x5c;
    SHA256_Init(&ctx);
    SHA256_Update(&ctx, pad, sizeof(pad));
    SHA256_Update(&ctx, inner, sizeof(inner));
    SHA256_Final(out, &ctx);
    wipe(k, sizeof(k));
    wipe(pad, sizeof(pad));
    wipe(inner, sizeof(inner));
    wipe(&ctx, sizeof(ctx));
}

// The grace period runs on the continuous clock, which counts sleep; its expiry timer runs on the absolute clock,
// which does not, so a query or unlock also settles it. Changes are announced as AppleSEPKeyStore's are.
constexpr uint32_t kLockStateChangedMessage = 0xe3ffd00d;  // "Sending lock state change"
constexpr uint32_t kFirstUnlockMessage = 0xe3ffd00f;       // "Sending First Unlock notification"

class DeviceLock {
    IOService *fService = nullptr;
    IOLock *fLock = nullptr;
    thread_call_t fExpiry = nullptr;
    bool fLocked = true, fBeenUnlocked = false;
    uint64_t fDeadline = 0;  // continuous time at which a requested lock takes effect; 0 when none is pending

    // With fLock held: a lock whose grace period has run out takes effect; true when that happens now.
    bool settle(uint64_t now)
    {
        if (!fDeadline || now < fDeadline)
            return false;
        fLocked = true;
        fDeadline = 0;
        return true;
    }

    // What a query reports: 0 unlocked, 1 locked, 2 locking.
    uint8_t visible() const { return fLocked ? 1 : fDeadline ? 2 : 0; }

    void announce(uint32_t message)
    {
        int32_t handle = kDeviceHandle;
        fService->messageClients(message, &handle, sizeof(handle));
    }

    static void expire(thread_call_param_t owner, thread_call_param_t)
    {
        static_cast<DeviceLock *>(owner)->state();
    }

public:
    struct State {
        bool locked, locking, beenUnlocked;
    };

    bool init(IOService *service)
    {
        fService = service;
        fLock = IOLockAlloc();
        fExpiry = fLock ? thread_call_allocate(expire, this) : nullptr;
        return fExpiry != nullptr;
    }

    void destroy()
    {
        if (fExpiry) {
            thread_call_cancel(fExpiry);
            thread_call_free(fExpiry);
            fExpiry = nullptr;
        }
        if (fLock) {
            IOLockFree(fLock);
            fLock = nullptr;
        }
    }

    State state()
    {
        IOLockLock(fLock);
        const bool expired = settle(mach_continuous_time());
        const State s{fLocked, fDeadline != 0, fBeenUnlocked};
        IOLockUnlock(fLock);
        if (expired)
            announce(kLockStateChangedMessage);
        return s;
    }

    // gracePeriod in seconds; kMaxGracePeriod (screen lock off) leaves the keybag unlocked.
    void lock(bool now, int64_t gracePeriod)
    {
        uint64_t interval = 0;
        IOLockLock(fLock);
        const uint64_t at = mach_continuous_time();
        const bool expired = settle(at);
        const uint8_t before = visible();
        if (now || gracePeriod == 0) {
            fLocked = true;
            fDeadline = 0;
        } else if (!fLocked && !fDeadline && gracePeriod < kMaxGracePeriod) {
            nanoseconds_to_absolutetime(static_cast<uint64_t>(gracePeriod) * NSEC_PER_SEC, &interval);
            fDeadline = at + interval;
        }
        const bool changed = expired || visible() != before;
        IOLockUnlock(fLock);
        if (interval)
            thread_call_enter1_delayed(fExpiry, nullptr, mach_absolute_time() + interval);
        if (changed)
            announce(kLockStateChangedMessage);
    }

    // withPassword: already checked. Without, it succeeds only while unlocked.
    IOReturn unlock(bool withPassword)
    {
        IOReturn rc = kIOReturnSuccess;
        bool first = false;
        IOLockLock(fLock);
        const bool expired = settle(mach_continuous_time());
        const uint8_t before = visible();
        if (withPassword) {
            first = !fBeenUnlocked;
            fLocked = false;
            fBeenUnlocked = true;
        } else if (fLocked) {
            rc = kIOReturnNotPermitted;
        }
        if (rc == kIOReturnSuccess)
            fDeadline = 0;
        const uint8_t after = visible();
        IOLockUnlock(fLock);
        if (expired)
            announce(kLockStateChangedMessage);
        if (after != before)
            announce(kLockStateChangedMessage);
        if (first)
            announce(kFirstUnlockMessage);
        return rc;
    }
};

// Kept in NVRAM, which the image saves across restarts, and written only on a change: the image saves only
// variables first set after it starts. IODTNVRAM checks the current task, so access runs on a kernel thread call.
// ConfigFlags bit 0 (kMKBConfigFlagGracePeriodSet) is always set: without it loginwindow resets the period from
// the screen saver preferences, also at boot before the image restores the variable.
constexpr char kGracePeriodVariable[] = "baldur-keystore-grace-period";
constexpr int64_t kConfigFlagGracePeriodSet = 1;
constexpr size_t kMaxGracePeriodDigits = 10;  // kMaxGracePeriod in decimal

class GracePeriodStore {
    IOLock *fLock = nullptr;
    thread_call_t fCall = nullptr;
    bool fBusy = false, fDone = false, fWrite = false, fOk = false;
    int64_t fValue = 0;

    // A stored period: one to kMaxGracePeriodDigits decimal digits, at most kMaxGracePeriod.
    static bool parse(const OSData *data, int64_t &value)
    {
        const size_t n = data ? data->getLength() : 0;
        const uint8_t *text = n ? static_cast<const uint8_t *>(data->getBytesNoCopy()) : nullptr;
        value = 0;
        if (!text || n > kMaxGracePeriodDigits)
            return false;
        int64_t parsed = 0;
        for (size_t i = 0; i < n; ++i) {
            if (text[i] < '0' || text[i] > '9')
                return false;
            parsed = parsed * 10 + (text[i] - '0');
        }
        if (parsed > kMaxGracePeriod)
            return false;
        value = parsed;
        return true;
    }

    static void run(thread_call_param_t owner, thread_call_param_t)
    {
        auto *self = static_cast<GracePeriodStore *>(owner);
        IOLockLock(self->fLock);
        const bool write = self->fWrite;
        int64_t value = self->fValue;
        IOLockUnlock(self->fLock);
        bool ok = false;
        IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane);
        if (options && write) {
            char text[kMaxGracePeriodDigits];
            size_t n = 0;
            for (int64_t v = value; n == 0 || v; v /= 10)
                text[n++] = static_cast<char>('0' + v % 10);
            for (size_t i = 0; i < n / 2; ++i) {
                const char c = text[i];
                text[i] = text[n - 1 - i];
                text[n - 1 - i] = c;
            }
            OSData *data = OSData::withBytes(text, static_cast<unsigned>(n));
            ok = data && options->setProperty(kGracePeriodVariable, data);
            if (data)
                data->release();
        } else if (options) {
            OSObject *object = options->copyProperty(kGracePeriodVariable);
            ok = parse(OSDynamicCast(OSData, object), value);
            if (object)
                object->release();
        }
        if (options)
            options->release();
        IOLockLock(self->fLock);
        self->fValue = value;
        self->fOk = ok;
        self->fDone = true;
        IOLockWakeup(self->fLock, &self->fDone, false);
        IOLockUnlock(self->fLock);
    }

    bool access(bool write, int64_t &value)
    {
        uint64_t waitTicks = 0;
        nanoseconds_to_absolutetime(5000000000ULL, &waitTicks);
        IOLockLock(fLock);
        const uint64_t busyDeadline = mach_absolute_time() + waitTicks;
        while (fBusy) {
            if (mach_absolute_time() >= busyDeadline) {
                IOLockUnlock(fLock);
                value = 0;
                return false;
            }
            IOLockSleepDeadline(fLock, &fBusy, busyDeadline, THREAD_UNINT);
        }
        fBusy = true;
        fDone = false;
        fWrite = write;
        fValue = value;
        IOLockUnlock(fLock);
        thread_call_enter(fCall);
        IOLockLock(fLock);
        const uint64_t doneDeadline = mach_absolute_time() + waitTicks;
        while (!fDone) {
            if (mach_absolute_time() >= doneDeadline) {
                /* Wait for in-flight call to complete or fail cleanly; keep fBusy until done. */
                break;
            }
            IOLockSleepDeadline(fLock, &fDone, doneDeadline, THREAD_UNINT);
        }
        const bool completed = fDone;
        value = completed ? fValue : 0;
        const bool ok = completed && fOk;
        if (completed) {
            fBusy = false;
            IOLockWakeup(fLock, &fBusy, false);
        }
        IOLockUnlock(fLock);
        return ok;
    }

public:
    bool init()
    {
        fLock = IOLockAlloc();
        fCall = fLock ? thread_call_allocate(run, this) : nullptr;
        return fCall != nullptr;
    }

    void destroy()
    {
        if (fCall) {
            thread_call_cancel_wait(fCall);
            thread_call_free(fCall);
            fCall = nullptr;
        }
        if (fLock) {
            IOLockFree(fLock);
            fLock = nullptr;
        }
    }

    // The period, 0 when none is stored.
    int64_t read()
    {
        int64_t value = 0;
        access(false, value);
        return value;
    }

    bool write(int64_t value) { return access(true, value); }
};

// Software key wrapping: 8-byte truncated SHA-256 MAC + SHA-256 counter-mode XOR stream.
void wrapTag(const uint8_t key[SHA256_DIGEST_LENGTH], const uint8_t *plain, size_t n, uint8_t tag[kTagBytes])
{
    uint8_t digest[SHA256_DIGEST_LENGTH];
    const uint8_t label = 'T';
    SHA256_CTX ctx;
    SHA256_Init(&ctx);
    SHA256_Update(&ctx, key, SHA256_DIGEST_LENGTH);
    SHA256_Update(&ctx, &label, 1);
    SHA256_Update(&ctx, plain, n);
    SHA256_Final(digest, &ctx);
    memcpy(tag, digest, kTagBytes);
    wipe(digest, sizeof(digest));
}

void wrapStream(const uint8_t key[SHA256_DIGEST_LENGTH], const uint8_t tag[kTagBytes],
                const uint8_t *in, uint8_t *out, size_t n)
{
    const uint8_t label = 'S';
    uint8_t digest[SHA256_DIGEST_LENGTH];
    for (size_t at = 0; at < n; at += SHA256_DIGEST_LENGTH) {
        uint8_t counter[4] = {
            static_cast<uint8_t>(at >> 5), static_cast<uint8_t>(at >> 13),
            static_cast<uint8_t>(at >> 21), static_cast<uint8_t>(at >> 29),
        };
        SHA256_CTX ctx;
        SHA256_Init(&ctx);
        SHA256_Update(&ctx, key, SHA256_DIGEST_LENGTH);
        SHA256_Update(&ctx, &label, 1);
        SHA256_Update(&ctx, tag, kTagBytes);
        SHA256_Update(&ctx, counter, sizeof(counter));
        SHA256_Final(digest, &ctx);
        for (size_t i = 0; i < SHA256_DIGEST_LENGTH && at + i < n; ++i)
            out[at + i] = in[at + i] ^ digest[i];
    }
    wipe(digest, sizeof(digest));
}

IOReturn readInput(IOExternalMethodArguments *args, uint8_t *buf, size_t cap, size_t &outLen)
{
    if (args->structureInputDescriptor) {
        size_t n = args->structureInputDescriptor->getLength();
        if (!n || n > cap)
            return kIOReturnBadArgument;
        IOReturn rc = args->structureInputDescriptor->prepare();
        if (rc != kIOReturnSuccess)
            return rc;
        IOByteCount got = args->structureInputDescriptor->readBytes(0, buf, n);
        args->structureInputDescriptor->complete();
        if (got != n)
            return kIOReturnVMError;
        outLen = n;
        return kIOReturnSuccess;
    }
    size_t n = args->structureInputSize;
    if (!args->structureInput || !n || n > cap)
        return kIOReturnBadArgument;
    memcpy(buf, args->structureInput, n);
    outLen = n;
    return kIOReturnSuccess;
}

IOReturn writeOutput(IOExternalMethodArguments *args, const uint8_t *data, size_t n)
{
    if (args->structureOutputDescriptor) {
        if (n > args->structureOutputDescriptor->getLength())
            return kIOReturnNoSpace;
        IOReturn rc = args->structureOutputDescriptor->prepare();
        if (rc != kIOReturnSuccess)
            return rc;
        IOByteCount written = args->structureOutputDescriptor->writeBytes(0, data, n);
        args->structureOutputDescriptor->complete();
        if (written != n)
            return kIOReturnVMError;
        args->structureOutputDescriptorSize = static_cast<uint32_t>(n);
        return kIOReturnSuccess;
    }
    if (!args->structureOutput || n > args->structureOutputSize)
        return kIOReturnNoSpace;
    memcpy(args->structureOutput, data, n);
    args->structureOutputSize = static_cast<uint32_t>(n);
    return kIOReturnSuccess;
}

struct DerWriter {
    uint8_t *p;
    size_t cap, n = 0;
    bool ok = true;
    void put(uint8_t b) { if (n < cap) p[n++] = b; else ok = false; }
    void putBytes(const uint8_t *s, size_t l) { for (size_t i = 0; i < l; ++i) put(s[i]); }
    static size_t lenWidth(size_t l) { return l < 0x80 ? 1 : 2; }
    void len(size_t l)
    {
        if (l < 0x80) {
            put(static_cast<uint8_t>(l));
        } else if (l < 0x100) {
            put(0x81);
            put(static_cast<uint8_t>(l));
        } else {
            ok = false;
        }
    }
};

// Minimal big-endian two's-complement ASN.1 DER INTEGER content for signed 64-bit values (including negative -uid handles).
size_t derIntegerContent(int64_t v, uint8_t out[9])
{
    uint64_t u = static_cast<uint64_t>(v);
    uint8_t raw[8];
    for (int i = 0; i < 8; ++i)
        raw[i] = static_cast<uint8_t>(u >> (56 - 8 * i));
    size_t start = 0;
    if (v >= 0) {
        while (start < 7 && raw[start] == 0)
            ++start;
        size_t n = 0;
        if (raw[start] & 0x80)
            out[n++] = 0;
        while (start < 8)
            out[n++] = raw[start++];
        return n;
    }
    while (start < 7 && raw[start] == 0xff && (raw[start + 1] & 0x80))
        ++start;
    size_t n = 0;
    while (start < 8)
        out[n++] = raw[start++];
    return n;
}

struct DerEntry {
    const char *key;
    int64_t value = 0;
    const uint8_t *bytes = nullptr;
    size_t len = 0;
};

// libaks dictionary: SET { SEQUENCE { UTF8String key, INTEGER | OCTET STRING value } ... }.
template <size_t N>
size_t encodeDerDict(const DerEntry (&entries)[N], uint8_t *out, size_t capacity)
{
    size_t total = 0;
    for (const DerEntry &e : entries) {
        uint8_t c[9];
        const size_t kl = strlen(e.key);
        const size_t vl = e.bytes ? e.len : derIntegerContent(e.value, c);
        const size_t body = (1 + DerWriter::lenWidth(kl) + kl) + (1 + DerWriter::lenWidth(vl) + vl);
        total += 1 + DerWriter::lenWidth(body) + body;
    }
    DerWriter w{out, capacity};
    w.put(0x31);
    w.len(total);
    for (const DerEntry &e : entries) {
        uint8_t c[9];
        const size_t kl = strlen(e.key);
        const size_t vl = e.bytes ? e.len : derIntegerContent(e.value, c);
        const size_t body = (1 + DerWriter::lenWidth(kl) + kl) + (1 + DerWriter::lenWidth(vl) + vl);
        w.put(0x30);
        w.len(body);
        w.put(0x0c);
        w.len(kl);
        w.putBytes(reinterpret_cast<const uint8_t *>(e.key), kl);
        w.put(e.bytes ? 0x04 : 0x02);
        w.len(vl);
        w.putBytes(e.bytes ? e.bytes : c, vl);
    }
    return w.ok ? w.n : 0;
}

size_t encodeDeviceState(uint8_t *out, size_t capacity, int64_t ss, int64_t sls, int64_t bh)
{
    const DerEntry entries[] = {{"ss", ss}, {"sls", sls}, {"sb", 0}, {"sfa", 0}, {"sgs", 0},
                                {"sas", 0}, {"sgpe", 0}, {"srcd", 0}, {"sms", 0}, {"bh", bh}};
    return encodeDerDict(entries, out, capacity);
}

// One canonical DER tag and length at p[at], short form or 1/2-byte definite length; at moves to the contents.
bool derHeader(const uint8_t *p, size_t end, size_t &at, uint8_t &tag, size_t &len)
{
    if (end - at < 2)
        return false;
    tag = p[at++];
    const uint8_t first = p[at++];
    if (first < 0x80) {
        len = first;
    } else if (first == 0x81 && end - at >= 1) {
        len = p[at++];
        if (len < 0x80)
            return false;
    } else if (first == 0x82 && end - at >= 2) {
        len = (static_cast<size_t>(p[at]) << 8) | p[at + 1];
        at += 2;
        if (len < 0x100)
            return false;
    } else {
        return false;
    }
    return len <= end - at;
}

bool derKeyIs(const uint8_t *key, size_t len, const char *name)
{
    return len == strlen(name) && memcmp(key, name, len) == 0;
}

// What aks_set_configuration sends for MKBDeviceSetGracePeriod: "gp" (INTEGER) and, when the caller has
// one, the passcode "p" or the ACM context "acmh" (OCTET STRING).
struct ConfigChange {
    bool hasGracePeriod = false, hasCredential = false, hasOther = false;
    int64_t gracePeriod = 0;
    const uint8_t *passcode = nullptr;  // "p", inside the parsed DER
    size_t passcodeLen = 0;
};

bool parseConfigChange(const uint8_t *p, size_t n, ConfigChange &change)
{
    size_t at = 0, len = 0;
    uint8_t tag = 0;
    if (!derHeader(p, n, at, tag, len) || tag != 0x31 || at + len != n)
        return false;
    while (at < n) {
        if (!derHeader(p, n, at, tag, len) || tag != 0x30)
            return false;
        const size_t end = at + len;
        size_t keyLen = 0, valueLen = 0;
        uint8_t valueTag = 0;
        if (!derHeader(p, end, at, tag, keyLen) || tag != 0x0c)
            return false;
        const uint8_t *key = p + at;
        at += keyLen;
        if (!derHeader(p, end, at, valueTag, valueLen) || at + valueLen != end)
            return false;
        const uint8_t *value = p + at;
        at = end;
        if (derKeyIs(key, keyLen, "gp")) {
            if (valueTag != 0x02 || valueLen == 0 || valueLen > 8)
                return false;
            uint64_t v = static_cast<uint64_t>(static_cast<int64_t>(static_cast<int8_t>(value[0])));
            for (size_t i = 1; i < valueLen; ++i)
                v = (v << 8) | value[i];
            change.gracePeriod = static_cast<int64_t>(v);
            change.hasGracePeriod = true;
        } else if (derKeyIs(key, keyLen, "p") || derKeyIs(key, keyLen, "acmh")) {
            if (valueTag == 0x04 && valueLen != 0)
                change.hasCredential = true;
            if (derKeyIs(key, keyLen, "p") && valueLen != 0) {
                if (change.passcode)
                    return false;
                change.passcode = value;
                change.passcodeLen = valueLen;
            }
        } else {
            change.hasOther = true;
        }
    }
    return true;
}

// Software FileVault / SecureToken verifier (KEK) and access token (VEK) blobs, 128 bytes fixed:
//   [0..3]     magic ("EFV1" verifier, "EFT1" access token)
//   [4..7]     key type (1 = access token, 2 = verifier)
//   [8..11]    flags (bit 27 = unbound on an unbound access token; 0 otherwise)
//   [12..15]   version (1)
//   [16..31]   id (user UUID or access-token UUID)
//   [32..47]   kid (random key UUID)
//   [48..63]   salt (16-byte random salt; first 8 bytes reported as "sr")
//   [64..95]   wrapped 32-byte key (KEK in verifier, VEK in access token)
//   [96..111]  16-byte Encrypt-then-MAC inner HMAC-SHA256 over [0..95] (under PBKDF2 password key or token binding key)
//   [112..127] 16-byte outer device HMAC-SHA256 over [0..111] (under deviceKey for passwordless blob validation)
constexpr uint32_t kFvTypeAccessToken = 1, kFvTypeVerifier = 2;
constexpr uint32_t kFvOpBindAccessToken = 3, kFvOpGrantOwnership = 16, kFvOpOwnersExist = 17;
constexpr uint32_t kFvFlagUnbound = 1u << 27;
constexpr uint32_t kFvVerifyOptConsoleDomain = 1u << 1;
constexpr uint32_t kFvBlobVersion = 1;
constexpr size_t kFvUuidBytes = 16, kFvSaltBytes = 16, kFvSrBytes = 8, kFvKeyBytes = 32, kFvMacBytes = 16;
constexpr size_t kFvIdOff = 16, kFvKidOff = 32, kFvSaltOff = 48, kFvWrappedOff = 64;
constexpr size_t kFvInnerTagOff = 96, kFvDevTagOff = 112, kFvBlobBytes = 128;
constexpr size_t kFvParamsBytes = 24;   // sizeof(aks_fv_param_s)
constexpr size_t kMaxFvDerBytes = 4096;  // AppleKeyStore.framework aks_fv_* DER buffer cap
constexpr int64_t kFvPbkdf2Iterations = 100000;  // no stock value: the shadow hash's cost, so a verifier is no cheaper to attack

struct DerSlice {
    const uint8_t *data = nullptr;
    size_t len = 0;
};

// Parses SEQUENCE { OCTET_STRING[0], ..., OCTET_STRING[count - 1] } consuming all n bytes.
bool parseDerOctetSeq(const uint8_t *p, size_t n, DerSlice *items, size_t count)
{
    size_t at = 0, seqLen = 0;
    uint8_t tag = 0;
    if (!p || !derHeader(p, n, at, tag, seqLen) || tag != 0x30 || at + seqLen != n)
        return false;
    for (size_t i = 0; i < count; ++i) {
        size_t len = 0;
        if (!derHeader(p, n, at, tag, len) || tag != 0x04)
            return false;
        items[i] = DerSlice{p + at, len};
        at += len;
    }
    return at == n;
}

// AppleSEPKeyStore::_der_utils_decode_fv_params accepts <= sizeof(aks_fv_param_s) and zero-pads shorter inputs.
bool validFvParams(const DerSlice &params)
{
    return params.len <= kFvParamsBytes;
}

size_t encodeDerOctetSeq1(const uint8_t *item, size_t itemLen, uint8_t *out, size_t cap)
{
    const size_t inner = 1 + DerWriter::lenWidth(itemLen) + itemLen;
    DerWriter w{out, cap};
    w.put(0x30);
    w.len(inner);
    w.put(0x04);
    w.len(itemLen);
    w.putBytes(item, itemLen);
    return w.ok ? w.n : 0;
}

void fvXorKey(const uint8_t key[SHA256_DIGEST_LENGTH], const uint8_t salt[kFvSaltBytes],
              const uint8_t in[kFvKeyBytes], uint8_t out[kFvKeyBytes])
{
    static const uint8_t kDomain[] = "FV-XOR";
    const ByteSpan chunks[] = {{kDomain, sizeof(kDomain) - 1}, {salt, kFvSaltBytes}};
    uint8_t mask[SHA256_DIGEST_LENGTH];
    hmacSha256(key, SHA256_DIGEST_LENGTH, chunks, 2, mask);
    for (size_t i = 0; i < kFvKeyBytes; ++i)
        out[i] = in[i] ^ mask[i];
    wipe(mask, sizeof(mask));
}

void fvDeviceMac(const uint8_t devKey[SHA256_DIGEST_LENGTH], const uint8_t blob[kFvDevTagOff],
                 uint8_t tagOut[kFvMacBytes])
{
    static const uint8_t kDomain[] = "FV-DMAC";
    const ByteSpan chunks[] = {{kDomain, sizeof(kDomain) - 1}, {blob, kFvDevTagOff}};
    uint8_t digest[SHA256_DIGEST_LENGTH];
    hmacSha256(devKey, SHA256_DIGEST_LENGTH, chunks, 2, digest);
    memcpy(tagOut, digest, kFvMacBytes);
    wipe(digest, sizeof(digest));
}

void fvDerivePasswordKey(const uint8_t devKey[SHA256_DIGEST_LENGTH], const uint8_t uuid[kFvUuidBytes],
                         const uint8_t salt[kFvSaltBytes], const uint8_t *passcode, size_t pwLen,
                         uint8_t outKey[SHA256_DIGEST_LENGTH])
{
    static const uint8_t kDomain[] = "FV-SALT";
    const ByteSpan chunks[] = {{kDomain, sizeof(kDomain) - 1}, {uuid, kFvUuidBytes}, {salt, kFvSaltBytes}};
    uint8_t salted[SHA256_DIGEST_LENGTH];
    hmacSha256(devKey, SHA256_DIGEST_LENGTH, chunks, 3, salted);
    pbkdf2Sha512(passcode, pwLen, salted, sizeof(salted), kFvPbkdf2Iterations, outKey, SHA256_DIGEST_LENGTH);
    wipe(salted, sizeof(salted));
}

void fvDeriveTokenKey(const uint8_t devKey[SHA256_DIGEST_LENGTH], const uint8_t *kek,
                      const uint8_t uuid[kFvUuidBytes], const uint8_t kid[kFvUuidBytes],
                      uint8_t outKey[SHA256_DIGEST_LENGTH])
{
    if (kek) {
        static const uint8_t kDomain[] = "FV-BIND";
        const ByteSpan chunks[] = {{kDomain, sizeof(kDomain) - 1}, {kek, kFvKeyBytes},
                                   {uuid, kFvUuidBytes}, {kid, kFvUuidBytes}};
        hmacSha256(devKey, SHA256_DIGEST_LENGTH, chunks, 4, outKey);
    } else {
        static const uint8_t kDomain[] = "FV-UNBD";
        const ByteSpan chunks[] = {{kDomain, sizeof(kDomain) - 1}, {uuid, kFvUuidBytes}, {kid, kFvUuidBytes}};
        hmacSha256(devKey, SHA256_DIGEST_LENGTH, chunks, 3, outKey);
    }
}

void fvInnerMac(const uint8_t key[SHA256_DIGEST_LENGTH], const char *domain, const uint8_t blob[kFvInnerTagOff],
                uint8_t tagOut[kFvMacBytes])
{
    const ByteSpan chunks[] = {{reinterpret_cast<const uint8_t *>(domain), strlen(domain)}, {blob, kFvInnerTagOff}};
    uint8_t digest[SHA256_DIGEST_LENGTH];
    hmacSha256(key, SHA256_DIGEST_LENGTH, chunks, 2, digest);
    memcpy(tagOut, digest, kFvMacBytes);
    wipe(digest, sizeof(digest));
}

bool fvValidateBlob(const uint8_t devKey[SHA256_DIGEST_LENGTH], const uint8_t *blob, size_t len, uint32_t expectedType)
{
    if (!blob || len != kFvBlobBytes)
        return false;
    const uint32_t type = getLe32(blob + 4);
    const uint32_t flags = getLe32(blob + 8);
    const uint32_t version = getLe32(blob + 12);
    if (version != kFvBlobVersion || (expectedType && type != expectedType))
        return false;
    if (type == kFvTypeVerifier) {
        if (memcmp(blob, "EFV1", 4) != 0 || flags != 0)
            return false;
    } else if (type == kFvTypeAccessToken) {
        if (memcmp(blob, "EFT1", 4) != 0 || (flags != 0 && flags != kFvFlagUnbound))
            return false;
    } else {
        return false;
    }
    uint8_t expected[kFvMacBytes];
    fvDeviceMac(devKey, blob, expected);
    const bool ok = ctEqual(expected, blob + kFvDevTagOff, kFvMacBytes);
    wipe(expected, sizeof(expected));
    return ok;
}

void fvEncodeVerifier(const uint8_t devKey[SHA256_DIGEST_LENGTH], const uint8_t uuid[kFvUuidBytes],
                      const uint8_t kid[kFvUuidBytes], const uint8_t *passcode, size_t pwLen,
                      const uint8_t kek[kFvKeyBytes], uint8_t out[kFvBlobBytes])
{
    memcpy(out, "EFV1", 4);
    putLe32(out + 4, kFvTypeVerifier);
    putLe32(out + 8, 0);
    putLe32(out + 12, kFvBlobVersion);
    memcpy(out + kFvIdOff, uuid, kFvUuidBytes);
    memcpy(out + kFvKidOff, kid, kFvUuidBytes);
    read_random(out + kFvSaltOff, static_cast<unsigned int>(kFvSaltBytes));
    uint8_t pwKey[SHA256_DIGEST_LENGTH];
    fvDerivePasswordKey(devKey, uuid, out + kFvSaltOff, passcode, pwLen, pwKey);
    fvXorKey(pwKey, out + kFvSaltOff, kek, out + kFvWrappedOff);
    fvInnerMac(pwKey, "FV-VTAG", out, out + kFvInnerTagOff);
    wipe(pwKey, sizeof(pwKey));
    fvDeviceMac(devKey, out, out + kFvDevTagOff);
}

IOReturn fvUnwrapVerifier(const uint8_t devKey[SHA256_DIGEST_LENGTH], const uint8_t *blob, size_t len,
                          const uint8_t *passcode, size_t pwLen, uint8_t kekOut[kFvKeyBytes])
{
    if (!fvValidateBlob(devKey, blob, len, kFvTypeVerifier))
        return kAksError;
    uint8_t pwKey[SHA256_DIGEST_LENGTH], tag[kFvMacBytes];
    fvDerivePasswordKey(devKey, blob + kFvIdOff, blob + kFvSaltOff, passcode, pwLen, pwKey);
    fvInnerMac(pwKey, "FV-VTAG", blob, tag);
    const bool ok = ctEqual(tag, blob + kFvInnerTagOff, kFvMacBytes);
    if (ok)
        fvXorKey(pwKey, blob + kFvSaltOff, blob + kFvWrappedOff, kekOut);
    wipe(pwKey, sizeof(pwKey));
    wipe(tag, sizeof(tag));
    return ok ? kIOReturnSuccess : kAksAuthError;
}

void fvEncodeAccessToken(const uint8_t devKey[SHA256_DIGEST_LENGTH], const uint8_t uuid[kFvUuidBytes],
                         const uint8_t kid[kFvUuidBytes], const uint8_t *kek, const uint8_t vek[kFvKeyBytes],
                         uint8_t out[kFvBlobBytes])
{
    memcpy(out, "EFT1", 4);
    putLe32(out + 4, kFvTypeAccessToken);
    putLe32(out + 8, kek ? 0 : kFvFlagUnbound);
    putLe32(out + 12, kFvBlobVersion);
    memcpy(out + kFvIdOff, uuid, kFvUuidBytes);
    memcpy(out + kFvKidOff, kid, kFvUuidBytes);
    read_random(out + kFvSaltOff, static_cast<unsigned int>(kFvSaltBytes));
    uint8_t bindKey[SHA256_DIGEST_LENGTH];
    fvDeriveTokenKey(devKey, kek, uuid, kid, bindKey);
    fvXorKey(bindKey, out + kFvSaltOff, vek, out + kFvWrappedOff);
    fvInnerMac(bindKey, kek ? "FV-BTAG" : "FV-UTAG", out, out + kFvInnerTagOff);
    wipe(bindKey, sizeof(bindKey));
    fvDeviceMac(devKey, out, out + kFvDevTagOff);
}

// Verifies (and when vekOut != nullptr, unwraps) a bound (kek != nullptr) or unbound (kek == nullptr) access token.
IOReturn fvUnwrapAccessToken(const uint8_t devKey[SHA256_DIGEST_LENGTH], const uint8_t *blob, size_t len,
                             const uint8_t *kek, uint8_t *vekOut)
{
    if (!fvValidateBlob(devKey, blob, len, kFvTypeAccessToken))
        return kAksError;
    const uint32_t wantFlags = kek ? 0 : kFvFlagUnbound;
    const IOReturn mismatchErr = kek ? kAksAuthError : kAksError;
    if (getLe32(blob + 8) != wantFlags)
        return mismatchErr;
    uint8_t tokKey[SHA256_DIGEST_LENGTH], tag[kFvMacBytes];
    fvDeriveTokenKey(devKey, kek, blob + kFvIdOff, blob + kFvKidOff, tokKey);
    fvInnerMac(tokKey, kek ? "FV-BTAG" : "FV-UTAG", blob, tag);
    const bool ok = ctEqual(tag, blob + kFvInnerTagOff, kFvMacBytes);
    if (ok && vekOut)
        fvXorKey(tokKey, blob + kFvSaltOff, blob + kFvWrappedOff, vekOut);
    wipe(tokKey, sizeof(tokKey));
    wipe(tag, sizeof(tag));
    return ok ? kIOReturnSuccess : mismatchErr;
}

IOReturn fvBindAccessToken(const uint8_t devKey[SHA256_DIGEST_LENGTH], const uint8_t *unboundBlob, size_t len,
                           const uint8_t kek[kFvKeyBytes], uint8_t boundOut[kFvBlobBytes])
{
    uint8_t vek[kFvKeyBytes];
    const IOReturn rc = fvUnwrapAccessToken(devKey, unboundBlob, len, nullptr, vek);
    if (rc == kIOReturnSuccess)
        fvEncodeAccessToken(devKey, unboundBlob + kFvIdOff, unboundBlob + kFvKidOff, kek, vek, boundOut);
    wipe(vek, sizeof(vek));
    return rc;
}

// Encodes decode_fv_blob_state's DER SET dictionary for a validated FileVault blob.
size_t encodeFvBlobState(const uint8_t blob[kFvBlobBytes], uint8_t *out, size_t cap)
{
    const DerEntry entries[] = {
        {"kt", static_cast<int64_t>(getLe32(blob + 4))},
        {"kid", 0, blob + kFvKidOff, kFvUuidBytes},
        {"id", 0, blob + kFvIdOff, kFvUuidBytes},
        {"f", static_cast<int64_t>(getLe32(blob + 8))},
        {"kv", static_cast<int64_t>(getLe32(blob + 12))},
        {"sr", 0, blob + kFvSaltOff, kFvSrBytes},
        {"sfa", 0}, {"sfao", 0}, {"mua", 0}, {"sb", 0}, {"sbo", 0}, {"vgsg", 0},
    };
    return encodeDerDict(entries, out, cap);
}

struct FvDerBuf {
    uint8_t *data = nullptr;
    size_t len = 0;

    FvDerBuf() = default;
    FvDerBuf(const FvDerBuf &) = delete;
    FvDerBuf &operator=(const FvDerBuf &) = delete;
    ~FvDerBuf()
    {
        if (data) {
            wipe(data, len);
            IOFreeData(data, len);
        }
    }

    IOReturn copyinFrom(uint64_t addr, uint64_t ulen)
    {
        if (!ulen || ulen > kMaxFvDerBytes)
            return kIOReturnBadArgument;
        data = static_cast<uint8_t *>(IOMallocData(static_cast<size_t>(ulen)));
        if (!data)
            return kIOReturnNoMemory;
        len = static_cast<size_t>(ulen);
        if (copyin(static_cast<user_addr_t>(addr), data, len) != 0)
            return kIOReturnBadArgument;
        return kIOReturnSuccess;
    }

    IOReturn readFromArgs(IOExternalMethodArguments *args)
    {
        const size_t n = args->structureInputDescriptor ? args->structureInputDescriptor->getLength()
                                                        : args->structureInputSize;
        if (!n || n > kMaxFvDerBytes)
            return kIOReturnBadArgument;
        data = static_cast<uint8_t *>(IOMallocData(n));
        if (!data)
            return kIOReturnNoMemory;
        len = n;
        size_t got = 0;
        const IOReturn rc = readInput(args, data, len, got);
        if (rc != kIOReturnSuccess || got != len)
            return rc != kIOReturnSuccess ? rc : kIOReturnBadArgument;
        return kIOReturnSuccess;
    }
};

bool hasEntitlement(task_t task, const char *name)
{
    if (!task)
        return false;
    OSObject *value = IOUserClient::copyClientEntitlement(task, name);
    const bool ok = value == kOSBooleanTrue;
    if (value)
        value->release();
    return ok;
}
}  // namespace baldur_aks
using namespace baldur_aks;

class AppleKeyStoreUserClient final : public IOUserClient {
    OSDeclareDefaultStructors(AppleKeyStoreUserClient)
    UserBagStore *fStore = nullptr;
    DeviceLock *fDevice = nullptr;
    GracePeriodStore *fGrace = nullptr;
    uint32_t fCaps = 0;
    uint32_t fUid = 0;

    bool hasCap(uint32_t cap) const { return (fCaps & cap) != 0; }

    // -3 is the caller's session user's bag (evaluate_session_keybag_handle); a task outside a session gets
    // the system bag. -6 is the device bag for any caller, as AppleSEPKeyStore's ImplicitHandleTranslate allows for
    // selectors 7, 17 and 35 only: MKBGetDeviceLockState(DeviceHandle 6) from daemons without a session.
    bool readsDeviceLock(uint64_t raw) const
    {
        int32_t h = 0;
        return normHandle(raw, h) && ((h == kDeviceHandle && fUid >= kMinUserUid) || h == kAnyCallerDeviceHandle);
    }

    // MKBLockDevice and MKBUnlockDevice name the session keybag (-3), or a user's (-uid) when given a user ID.
    static bool isDeviceBag(uint64_t raw)
    {
        int32_t h = 0;
        return normHandle(raw, h) && (h == kDeviceHandle || -static_cast<int64_t>(h) >= kMinUserUid);
    }

    // For -3 the caller's audit session user, as AppleSEPKeyStore's get_session_uid reads it.
    static bool deviceBagUser(uint64_t raw, uint32_t &uid)
    {
        int32_t h = 0;
        if (!normHandle(raw, h))
            return false;
        if (h == kDeviceHandle)
            return sessionUser(uid);
        uid = static_cast<uint32_t>(-static_cast<int64_t>(h));
        return uid >= kMinUserUid && uid <= 0x7fffffff;
    }

    static bool sessionUser(uint32_t &uid)
    {
        audit_token_t token;
        vfs_context_t ctx = vfs_context_create(nullptr);
        const bool ok = ctx && !vfs_context_copy_audit_token(ctx, &token);
        if (ctx)
            vfs_context_rele(ctx);
        if (!ok)
            return false;
        uid = token.val[0];
        return uid >= kMinUserUid && uid <= 0x7fffffff;
    }

    // The calling session user's password, checked against the shadow hash with no lock held.
    static IOReturn checkSessionPassword(const uint8_t *password, size_t len, const char *what)
    {
        uint32_t uid = 0;
        ShadowHash hash;
        const bool found = sessionUser(uid) && readShadowHash(uid, hash);
        const bool matched = found && passwordMatches(password, len, hash);
        wipe(&hash, sizeof(hash));
        if (!matched)
            IOLog("AppleKeyStore: %s for uid %u refused: %s\n", what, uid,
                  found ? "the password does not match" : "no usable password record");
        return matched ? kIOReturnSuccess : kIOReturnNotPermitted;
    }

    // No kernel caller shows which AppleCredentialManager policy proves a passcode, so an ACM context cannot be
    // checked; it is taken only from a platform binary (Lock Screen settings, sysadminctl).
    static bool callerIsPlatformBinary()
    {
        proc_t process = current_proc();
        return process && csproc_get_platform_binary(process);
    }

    // aks_lock_device: scalar bag; selector 32 locks at once.
    IOReturn lockDevice(IOExternalMethodArguments *args, bool now) const
    {
        if (!hasCap(kCapDevice))
            return kIOReturnNotPermitted;
        if (args->scalarInputCount != 1 || !args->scalarInput || args->scalarOutputCount != 0)
            return kIOReturnBadArgument;
        if (!isDeviceBag(args->scalarInput[0]))
            return kAksError;
        fDevice->lock(now, now ? 0 : fGrace->read());
        return kIOReturnSuccess;
    }

    // aks_unlock_device: scalars (bag, address and length of the password, and whether it is an ACM context).
    IOReturn unlockDevice(IOExternalMethodArguments *args) const
    {
        if (!hasCap(kCapDevice))
            return kIOReturnNotPermitted;
        if ((args->scalarInputCount != 3 && args->scalarInputCount != 4) || !args->scalarInput ||
            args->scalarOutputCount != 0)
            return kIOReturnBadArgument;
        if (!isDeviceBag(args->scalarInput[0]))
            return kAksError;
        // Only the Secure Enclave can ask AppleCredentialManager whether an ACM context holds the password.
        if (args->scalarInputCount == 4 && args->scalarInput[3])
            return kIOReturnNotPermitted;
        const uint64_t len = args->scalarInput[2];
        if (len > kMaxSecretBytes)
            return kIOReturnBadArgument;
        uint8_t secret[kMaxSecretBytes];
        if (len && copyin(static_cast<user_addr_t>(args->scalarInput[1]), secret, static_cast<size_t>(len)) != 0)
            return kIOReturnBadArgument;
        uint32_t uid = 0;
        bool matched = false;
        if (len) {
            ShadowHash hash;
            const bool found = deviceBagUser(args->scalarInput[0], uid) && readShadowHash(uid, hash);
            matched = found && passwordMatches(secret, static_cast<size_t>(len), hash);
            wipe(&hash, sizeof(hash));
            wipe(secret, static_cast<size_t>(len));
            if (!matched) {
                IOLog("AppleKeyStore: device keybag unlock for uid %u refused: %s\n", uid,
                      found ? "the password does not match" : "no usable password record");
                return kIOReturnNotPermitted;
            }
        }
        return fDevice->unlock(matched);
    }

    // aks_change_secret: bag, generation, flags byte, old and new password, KEK, further secret, [option flags];
    // one out. Nothing is stored: the new password, or the old one before OpenDirectory writes the hash, matches.
    IOReturn changeDeviceSecret(IOExternalMethodArguments *args) const
    {
        if (!hasCap(kCapDevice))
            return kIOReturnNotPermitted;
        if ((args->scalarInputCount != 11 && args->scalarInputCount != 12) || !args->scalarInput ||
            args->scalarOutputCount != 1 || !args->scalarOutput)
            return kIOReturnBadArgument;
        if (!isDeviceBag(args->scalarInput[0]))
            return kAksError;
        const uint64_t oldLen = args->scalarInput[4], newLen = args->scalarInput[6];
        if (!oldLen || !newLen || oldLen > kMaxSecretBytes || newLen > kMaxSecretBytes)
            return kIOReturnBadArgument;
        uint8_t oldSecret[kMaxSecretBytes], newSecret[kMaxSecretBytes];
        IOReturn rc = kIOReturnBadArgument;
        if (copyin(static_cast<user_addr_t>(args->scalarInput[3]), oldSecret, static_cast<size_t>(oldLen)) == 0 &&
            copyin(static_cast<user_addr_t>(args->scalarInput[5]), newSecret, static_cast<size_t>(newLen)) == 0) {
            uint32_t uid = 0;
            ShadowHash hash;
            const bool found = deviceBagUser(args->scalarInput[0], uid) && readShadowHash(uid, hash);
            rc = found && (passwordMatches(newSecret, static_cast<size_t>(newLen), hash) ||
                           passwordMatches(oldSecret, static_cast<size_t>(oldLen), hash))
                     ? kIOReturnSuccess
                     : kIOReturnNotPermitted;
            wipe(&hash, sizeof(hash));
            if (rc != kIOReturnSuccess)
                IOLog("AppleKeyStore: device keybag password change for uid %u refused: %s\n", uid,
                      found ? "neither password matches" : "no usable password record");
        }
        wipe(oldSecret, sizeof(oldSecret));
        wipe(newSecret, sizeof(newSecret));
        if (rc == kIOReturnSuccess)
            args->scalarOutput[0] = 0;
        return rc;
    }

    // Resolves a non-system user-bag handle into (uid, canonical handle, unlocked state).
    // Returns kIOReturnSuccess, kAksNotFound (unregistered or unauthorized -uid), or kAksError.
    IOReturn resolveUser(uint64_t raw, bool forCrypto, uint32_t &uidOut, int32_t &canonOut, bool &unlockedOut) const
    {
        int32_t h = 0;
        if (!fStore || !normHandle(raw, h))
            return kAksError;
        if (h == kStagingHandle) {
            if (!hasCap(kCapBags) || forCrypto)
                return kAksError;
            uint32_t uid = 0;
            bool unlocked = false;
            if (!fStore->queryStaging(uid, unlocked))
                return kAksError;
            uidOut = uid;
            canonOut = kStagingHandle;
            unlockedOut = unlocked;
            return kIOReturnSuccess;
        }
        if (h == kSessionHandle) {
            if (!hasCap(kCapKeys) || fUid < kMinUserUid)
                return kAksError;
            bool unlocked = false;
            if (!fStore->queryUser(fUid, false, unlocked))
                return kAksError;
            uidOut = fUid;
            canonOut = -static_cast<int32_t>(fUid);
            unlockedOut = unlocked;
            return kIOReturnSuccess;
        }
        if (h < -3) {
            int64_t neg = -static_cast<int64_t>(h);
            if (neg < kMinUserUid || neg > 0x7fffffffLL)
                return kAksNotFound;
            uint32_t uid = static_cast<uint32_t>(neg);
            if (hasCap(kCapBags) && !forCrypto) {
                bool unlocked = false;
                if (!fStore->queryUser(uid, true, unlocked))
                    return kAksNotFound;
                uidOut = uid;
                canonOut = h;
                unlockedOut = unlocked;
                return kIOReturnSuccess;
            }
            if (hasCap(kCapKeys) && fUid >= kMinUserUid && uid == fUid) {
                bool unlocked = false;
                if (!fStore->queryUser(uid, false, unlocked))
                    return kAksError;
                uidOut = uid;
                canonOut = h;
                unlockedOut = unlocked;
                return kIOReturnSuccess;
            }
            return kAksNotFound;
        }
        return kAksError;
    }

    bool resolveCryptoKey(uint64_t handle, uint64_t keyclass, uint8_t key[SHA256_DIGEST_LENGTH]) const
    {
        if (isSystemBag(handle))
            return deviceKey(key);
        uint32_t uid = 0;
        int32_t canon = 0;
        bool unlocked = false;
        return resolveUser(handle, true, uid, canon, unlocked) == kIOReturnSuccess && unlocked &&
               userClassKey(uid, static_cast<uint32_t>(keyclass), key);
    }

    IOReturn wrapKey(IOExternalMethodArguments *args) const
    {
        if (args->scalarInputCount != 2 || !args->scalarInput || !args->scalarOutput || args->scalarOutputCount != 1)
            return kIOReturnBadArgument;
        uint8_t plain[kMaxKeyBytes], key[SHA256_DIGEST_LENGTH], blob[kTagBytes + kMaxKeyBytes];
        size_t n = 0;
        IOReturn rc = readInput(args, plain, sizeof(plain), n);
        if (rc != kIOReturnSuccess)
            return rc;
        if (!resolveCryptoKey(args->scalarInput[0], args->scalarInput[1], key)) {
            wipe(plain, sizeof(plain));
            return kAksError;
        }
        wrapTag(key, plain, n, blob);
        wrapStream(key, blob, plain, blob + kTagBytes, n);
        wipe(key, sizeof(key));
        wipe(plain, sizeof(plain));
        rc = writeOutput(args, blob, kTagBytes + n);
        wipe(blob, sizeof(blob));
        if (rc == kIOReturnSuccess)
            args->scalarOutput[0] = args->scalarInput[1];
        return rc;
    }

    IOReturn unwrapKey(IOExternalMethodArguments *args) const
    {
        if (args->scalarInputCount != 2 || !args->scalarInput || args->scalarOutputCount != 0)
            return kIOReturnBadArgument;
        uint8_t blob[kTagBytes + kMaxKeyBytes], plain[kMaxKeyBytes], key[SHA256_DIGEST_LENGTH], tag[kTagBytes];
        size_t n = 0;
        IOReturn rc = readInput(args, blob, sizeof(blob), n);
        if (rc != kIOReturnSuccess)
            return rc;
        if (n <= kTagBytes) {
            wipe(blob, sizeof(blob));
            return kIOReturnBadArgument;
        }
        if (!resolveCryptoKey(args->scalarInput[0], args->scalarInput[1], key)) {
            wipe(blob, sizeof(blob));
            return kAksError;
        }
        n -= kTagBytes;
        wrapStream(key, blob, blob + kTagBytes, plain, n);
        wrapTag(key, plain, n, tag);
        uint8_t diff = 0;
        for (size_t i = 0; i < kTagBytes; ++i)
            diff |= static_cast<uint8_t>(tag[i] ^ blob[i]);
        rc = diff ? kAksError : writeOutput(args, plain, n);
        wipe(key, sizeof(key));
        wipe(plain, sizeof(plain));
        wipe(blob, sizeof(blob));
        return rc;
    }

    IOReturn bagUuid(IOExternalMethodArguments *args) const
    {
        if (args->scalarInputCount != 1 || !args->scalarInput)
            return kIOReturnBadArgument;
        if (!isSystemBag(args->scalarInput[0])) {
            uint32_t uid = 0;
            int32_t canon = 0;
            bool unlocked = false;
            if (resolveUser(args->scalarInput[0], false, uid, canon, unlocked) != kIOReturnSuccess)
                return kAksError;
            uint8_t uuid[16];
            if (!userBagUuid(uid, uuid))
                return kAksError;
            args->scalarOutputCount = 0;
            IOReturn rc = writeOutput(args, uuid, sizeof(uuid));
            wipe(uuid, sizeof(uuid));
            return rc;
        }
        uint8_t key[SHA256_DIGEST_LENGTH], digest[SHA256_DIGEST_LENGTH];
        if (!deviceKey(key))
            return kAksError;
        const uint8_t label = 'U';
        SHA256_CTX ctx;
        SHA256_Init(&ctx);
        SHA256_Update(&ctx, key, SHA256_DIGEST_LENGTH);
        SHA256_Update(&ctx, &label, 1);
        SHA256_Final(digest, &ctx);
        wipe(key, sizeof(key));
        args->scalarOutputCount = 0;
        IOReturn rc = writeOutput(args, digest, 16);
        wipe(digest, sizeof(digest));
        return rc;
    }

    // The configuration belongs to the device keybag; a -uid handle answers like the device-state queries.
    IOReturn configBag(uint64_t handle) const
    {
        if (!fStore)
            return kAksError;
        if (isSystemBag(handle))
            return kIOReturnSuccess;
        uint32_t uid = 0;
        int32_t canon = 0;
        bool unlocked = false;
        return resolveUser(handle, false, uid, canon, unlocked);
    }

    // aks_set_configuration: scalars (bag, address and length of the DER in the caller's memory).
    IOReturn setConfiguration(IOExternalMethodArguments *args) const
    {
        if (args->scalarInputCount != 3 || !args->scalarInput || args->scalarOutputCount != 0)
            return kIOReturnBadArgument;
        IOReturn rc = configBag(args->scalarInput[0]);
        if (rc != kIOReturnSuccess)
            return rc;
        const uint64_t len = args->scalarInput[2];
        if (!len || len > kMaxConfigBytes)
            return kIOReturnBadArgument;
        uint8_t der[kMaxConfigBytes];
        if (copyin(static_cast<user_addr_t>(args->scalarInput[1]), der, static_cast<size_t>(len)) != 0)
            return kIOReturnBadArgument;
        ConfigChange change;
        const bool parsed = parseConfigChange(der, static_cast<size_t>(len), change);
        rc = kIOReturnSuccess;
        if (!parsed || !change.hasGracePeriod || change.gracePeriod < 0 || change.gracePeriod > kMaxGracePeriod)
            rc = kIOReturnBadArgument;
        else if (change.hasOther || (!change.hasCredential && !hasCap(kCapConfig)))
            rc = kIOReturnNotPermitted;
        else if (change.passcode)
            rc = checkSessionPassword(change.passcode, change.passcodeLen, "grace period change");
        else if (change.hasCredential && !hasCap(kCapConfig) && !callerIsPlatformBinary())
            rc = kIOReturnNotPermitted;
        wipe(der, sizeof(der));
        if (rc != kIOReturnSuccess)
            return rc;
        return fGrace->write(change.gracePeriod) ? kIOReturnSuccess : kAksError;
    }

    // aks_get_configuration: scalar bag; struct out: the DER dictionary MKBGetDeviceConfigurations reads.
    IOReturn getConfiguration(IOExternalMethodArguments *args) const
    {
        if (args->scalarInputCount != 1 || !args->scalarInput || args->scalarOutputCount != 0)
            return kIOReturnBadArgument;
        IOReturn rc = configBag(args->scalarInput[0]);
        if (rc != kIOReturnSuccess)
            return rc;
        const DerEntry entries[] = {{"cf", kConfigFlagGracePeriodSet}, {"gp", fGrace->read()}};
        uint8_t der[32];
        size_t n = encodeDerDict(entries, der, sizeof(der));
        return n ? writeOutput(args, der, n) : kIOReturnNoSpace;
    }

    static IOReturn writeFvBlobOut(IOExternalMethodArguments *args, const uint8_t blob[kFvBlobBytes])
    {
        uint8_t der[kFvBlobBytes + 16];
        const size_t n = encodeDerOctetSeq1(blob, kFvBlobBytes, der, sizeof(der));
        const IOReturn rc = n ? writeOutput(args, der, n) : kIOReturnNoSpace;
        wipe(der, sizeof(der));
        return rc;
    }

    // aks_fv_get_size (78): scalar type (1 = access token, 2 = verifier); struct in: SEQUENCE { params }; scalar out: size.
    IOReturn fvGetSize(IOExternalMethodArguments *args) const
    {
        if (!hasCap(kCapFileVault))
            return kIOReturnNotPermitted;
        if (args->scalarInputCount != 1 || !args->scalarInput || args->scalarOutputCount != 1 || !args->scalarOutput)
            return kIOReturnBadArgument;
        uint8_t inBuf[64];
        size_t inLen = 0;
        IOReturn rc = readInput(args, inBuf, sizeof(inBuf), inLen);
        if (rc != kIOReturnSuccess)
            return rc;
        DerSlice items[1];
        if (!parseDerOctetSeq(inBuf, inLen, items, 1) || !validFvParams(items[0]))
            return kIOReturnBadArgument;
        const uint64_t type = args->scalarInput[0];
        if (type != kFvTypeAccessToken && type != kFvTypeVerifier)
            return kIOReturnBadArgument;
        args->scalarOutput[0] = kFvBlobBytes;
        return kIOReturnSuccess;
    }

    // aks_fv_new_kek / aks_fv_new_verifier (76): scalars (opts, der_addr, der_len);
    // DER: SEQUENCE { params, passcode, uuid(16) }; struct out: SEQUENCE { verifier_blob }.
    // Low 32 bits of opts (key options such as protection class) are not enforced on unencrypted volumes.
    IOReturn fvNewKek(IOExternalMethodArguments *args) const
    {
        if (!hasCap(kCapFileVault))
            return kIOReturnNotPermitted;
        if (args->scalarInputCount != 3 || !args->scalarInput || args->scalarOutputCount != 0 ||
            (args->scalarInput[0] >> 32) != 0)
            return kIOReturnBadArgument;
        FvDerBuf der;
        IOReturn rc = der.copyinFrom(args->scalarInput[1], args->scalarInput[2]);
        if (rc != kIOReturnSuccess)
            return rc;
        DerSlice items[3];
        uint8_t dev[SHA256_DIGEST_LENGTH], kek[kFvKeyBytes], kid[kFvUuidBytes], blob[kFvBlobBytes];
        if (!parseDerOctetSeq(der.data, der.len, items, 3) || !validFvParams(items[0]) ||
            items[1].len > kMaxSecretBytes || items[2].len != kFvUuidBytes) {
            rc = kIOReturnBadArgument;
        } else if (!deviceKey(dev)) {
            rc = kAksError;
        } else {
            read_random(kek, static_cast<unsigned int>(sizeof(kek)));
            read_random(kid, static_cast<unsigned int>(sizeof(kid)));
            fvEncodeVerifier(dev, items[2].data, kid, items[1].data, items[1].len, kek, blob);
            rc = writeFvBlobOut(args, blob);
        }
        wipe(dev, sizeof(dev));
        wipe(kek, sizeof(kek));
        wipe(kid, sizeof(kid));
        wipe(blob, sizeof(blob));
        return rc;
    }

    // aks_fv_new_vek / aks_fv_new_access_token (74): scalars (der_addr, der_len);
    // DER: SEQUENCE { params, passcode, verifier_or_empty, token_uuid(16) }; struct out: SEQUENCE { token_blob }.
    // Raw VEK key bytes are intentionally omitted (FileVault volume encryption is unsupported; SecureToken callers pass key_out == NULL).
    IOReturn fvNewVek(IOExternalMethodArguments *args) const
    {
        if (!hasCap(kCapFileVault))
            return kIOReturnNotPermitted;
        if (args->scalarInputCount != 2 || !args->scalarInput || args->scalarOutputCount != 0)
            return kIOReturnBadArgument;
        FvDerBuf der;
        IOReturn rc = der.copyinFrom(args->scalarInput[0], args->scalarInput[1]);
        if (rc != kIOReturnSuccess)
            return rc;
        DerSlice items[4];
        uint8_t dev[SHA256_DIGEST_LENGTH], kek[kFvKeyBytes], vek[kFvKeyBytes], kid[kFvUuidBytes], blob[kFvBlobBytes];
        if (!parseDerOctetSeq(der.data, der.len, items, 4) || !validFvParams(items[0]) ||
            items[1].len > kMaxSecretBytes || items[3].len != kFvUuidBytes ||
            (items[2].len == 0 && items[1].len != 0)) {
            rc = kIOReturnBadArgument;
        } else if (!deviceKey(dev)) {
            rc = kAksError;
        } else {
            const uint8_t *bindKek = nullptr;
            rc = kIOReturnSuccess;
            if (items[2].len != 0) {
                rc = fvUnwrapVerifier(dev, items[2].data, items[2].len, items[1].data, items[1].len, kek);
                bindKek = kek;
            }
            if (rc == kIOReturnSuccess) {
                read_random(vek, static_cast<unsigned int>(sizeof(vek)));
                read_random(kid, static_cast<unsigned int>(sizeof(kid)));
                fvEncodeAccessToken(dev, items[3].data, kid, bindKek, vek, blob);
                rc = writeFvBlobOut(args, blob);
            }
        }
        wipe(dev, sizeof(dev));
        wipe(kek, sizeof(kek));
        wipe(vek, sizeof(vek));
        wipe(kid, sizeof(kid));
        wipe(blob, sizeof(blob));
        return rc;
    }

    // aks_fv_rewrap_verifier (77): scalars (der_addr, der_len);
    // DER: SEQUENCE { params, old_passcode, old_verifier, new_uuid(16), new_passcode }; struct out: SEQUENCE { new_verifier }.
    IOReturn fvRewrap(IOExternalMethodArguments *args) const
    {
        if (!hasCap(kCapFileVault))
            return kIOReturnNotPermitted;
        if (args->scalarInputCount != 2 || !args->scalarInput || args->scalarOutputCount != 0)
            return kIOReturnBadArgument;
        FvDerBuf der;
        IOReturn rc = der.copyinFrom(args->scalarInput[0], args->scalarInput[1]);
        if (rc != kIOReturnSuccess)
            return rc;
        DerSlice items[5];
        uint8_t dev[SHA256_DIGEST_LENGTH], kek[kFvKeyBytes], kid[kFvUuidBytes], blob[kFvBlobBytes];
        if (!parseDerOctetSeq(der.data, der.len, items, 5) || !validFvParams(items[0]) ||
            items[1].len > kMaxSecretBytes || items[3].len != kFvUuidBytes || items[4].len > kMaxSecretBytes) {
            rc = kIOReturnBadArgument;
        } else if (!deviceKey(dev)) {
            rc = kAksError;
        } else {
            rc = fvUnwrapVerifier(dev, items[2].data, items[2].len, items[1].data, items[1].len, kek);
            if (rc == kIOReturnSuccess) {
                read_random(kid, static_cast<unsigned int>(sizeof(kid)));
                fvEncodeVerifier(dev, items[3].data, kid, items[4].data, items[4].len, kek, blob);
                rc = writeFvBlobOut(args, blob);
            }
        }
        wipe(dev, sizeof(dev));
        wipe(kek, sizeof(kek));
        wipe(kid, sizeof(kid));
        wipe(blob, sizeof(blob));
        return rc;
    }

    // aks_fv_verify_user_opts (75): scalars (der_addr, der_len, opts);
    // DER: SEQUENCE { params, passcode, verifier, access_token, acm_data }; struct out: empty SEQUENCE {} (no raw VEK export).
    IOReturn fvVerify(IOExternalMethodArguments *args) const
    {
        if (!hasCap(kCapFileVault))
            return kIOReturnNotPermitted;
        if (args->scalarInputCount != 3 || !args->scalarInput || args->scalarOutputCount != 0 ||
            (args->scalarInput[2] >> 32) != 0)
            return kIOReturnBadArgument;
        if ((args->scalarInput[2] & kFvVerifyOptConsoleDomain) != 0 && !hasCap(kCapDomainSelect))
            return kIOReturnNotPermitted;
        FvDerBuf der;
        IOReturn rc = der.copyinFrom(args->scalarInput[0], args->scalarInput[1]);
        if (rc != kIOReturnSuccess)
            return rc;
        DerSlice items[5];
        uint8_t dev[SHA256_DIGEST_LENGTH], kek[kFvKeyBytes];
        if (!parseDerOctetSeq(der.data, der.len, items, 5) || !validFvParams(items[0]) ||
            items[1].len > kMaxSecretBytes) {
            rc = kIOReturnBadArgument;
        } else if (items[4].len != 0) {
            // Only the Secure Enclave can validate an ACM context (matches unlockDevice).
            rc = kIOReturnNotPermitted;
        } else if (!deviceKey(dev)) {
            rc = kAksError;
        } else {
            rc = fvUnwrapVerifier(dev, items[2].data, items[2].len, items[1].data, items[1].len, kek);
            if (rc == kIOReturnSuccess)
                rc = fvUnwrapAccessToken(dev, items[3].data, items[3].len, kek, nullptr);
            if (rc == kIOReturnSuccess) {
                static const uint8_t kEmptySeq[2] = {0x30, 0x00};
                rc = writeOutput(args, kEmptySeq, sizeof(kEmptySeq));
            }
        }
        wipe(dev, sizeof(dev));
        wipe(kek, sizeof(kek));
        return rc;
    }

    // aks_fv_set_protection (84): scalars (op, flags, der_addr, der_len);
    // DER: SEQUENCE { params, arg3, arg4, arg5 }.
    // op 3 (aks_fv_bind_access_token, flags=0): arg3 = passcode, arg4 = verifier, arg5 = unbound access token.
    // op 16/17 (aks_fv_grant_ownership / aks_fv_owners_exist): return kAksUnsupported (no SEP LocalPolicy).
    IOReturn fvSetProtection(IOExternalMethodArguments *args) const
    {
        if (!hasCap(kCapFileVault))
            return kIOReturnNotPermitted;
        if (args->scalarInputCount != 4 || !args->scalarInput || args->scalarOutputCount != 0 ||
            (args->scalarInput[0] >> 32) != 0 || (args->scalarInput[1] >> 32) != 0)
            return kIOReturnBadArgument;
        FvDerBuf der;
        IOReturn rc = der.copyinFrom(args->scalarInput[2], args->scalarInput[3]);
        if (rc != kIOReturnSuccess)
            return rc;
        DerSlice items[4];
        uint8_t dev[SHA256_DIGEST_LENGTH], kek[kFvKeyBytes], bound[kFvBlobBytes];
        const uint64_t op = args->scalarInput[0], flags = args->scalarInput[1];
        if (!parseDerOctetSeq(der.data, der.len, items, 4) || !validFvParams(items[0])) {
            rc = kIOReturnBadArgument;
        } else if (op == kFvOpBindAccessToken) {
            if (flags != 0 || items[1].len > kMaxSecretBytes) {
                rc = kIOReturnBadArgument;
            } else if (!deviceKey(dev)) {
                rc = kAksError;
            } else {
                rc = fvUnwrapVerifier(dev, items[2].data, items[2].len, items[1].data, items[1].len, kek);
                if (rc == kIOReturnSuccess)
                    rc = fvBindAccessToken(dev, items[3].data, items[3].len, kek, bound);
                if (rc == kIOReturnSuccess)
                    rc = writeFvBlobOut(args, bound);
            }
        } else if (op == kFvOpGrantOwnership || op == kFvOpOwnersExist) {
            rc = kAksUnsupported;
        } else {
            rc = kAksError;
        }
        wipe(dev, sizeof(dev));
        wipe(kek, sizeof(kek));
        wipe(bound, sizeof(bound));
        return rc;
    }

    // aks_fv_get_blob_state (85): no scalars; struct in: SEQUENCE { params, blob }; struct out: libaks DER SET dict.
    IOReturn fvGetBlobState(IOExternalMethodArguments *args) const
    {
        if (!hasCap(kCapFileVault))
            return kIOReturnNotPermitted;
        if (args->scalarInputCount != 0 || args->scalarOutputCount != 0)
            return kIOReturnBadArgument;
        FvDerBuf inDer;
        IOReturn rc = inDer.readFromArgs(args);
        if (rc != kIOReturnSuccess)
            return rc;
        DerSlice items[2];
        uint8_t dev[SHA256_DIGEST_LENGTH], outDer[256];
        if (!parseDerOctetSeq(inDer.data, inDer.len, items, 2) || !validFvParams(items[0])) {
            rc = kIOReturnBadArgument;
        } else if (!deviceKey(dev) || !fvValidateBlob(dev, items[1].data, items[1].len, 0)) {
            rc = kAksError;
        } else {
            const size_t n = encodeFvBlobState(items[1].data, outDer, sizeof(outDer));
            rc = n ? writeOutput(args, outDer, n) : kIOReturnNoSpace;
        }
        wipe(dev, sizeof(dev));
        wipe(outDer, sizeof(outDer));
        return rc;
    }

public:
    void configure(UserBagStore *store, DeviceLock *device, GracePeriodStore *grace, uint32_t caps, uint32_t uid)
    {
        fStore = store;
        fDevice = device;
        fGrace = grace;
        fCaps = caps;
        fUid = uid;
    }

    IOReturn clientClose() override { terminate(); return kIOReturnSuccess; }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *,
                            OSObject *, void *) override
    {
        if (!args)
            return kAksError;
        switch (selector) {
        case 0: case 26: case 27: case 55: case 101: case 102:
            args->scalarOutputCount = 0;
            return kIOReturnSuccess;
        case kSelLockDevice:
            return lockDevice(args, false);
        case kSelLockDeviceNow:
            return lockDevice(args, true);
        case kSelUnlockDevice:
            return unlockDevice(args);
        case kSelChangeSecret:
            return changeDeviceSecret(args);
        case kSelCreateBag: {
            if (!hasCap(kCapBags))
                return kIOReturnNotPermitted;
            if (args->scalarInputCount > 7 || !args->scalarOutput || args->scalarOutputCount != 1)
                return kIOReturnBadArgument;
            int32_t handle = 0;
            IOReturn rc = fStore ? fStore->createBag(handle) : kAksError;
            if (rc == kIOReturnSuccess)
                args->scalarOutput[0] = static_cast<uint64_t>(static_cast<int64_t>(handle));
            return rc;
        }
        case kSelSaveBag: {
            if (!hasCap(kCapBags))
                return kIOReturnNotPermitted;
            if (args->scalarInputCount != 1 || !args->scalarInput || args->scalarOutputCount != 0)
                return kIOReturnBadArgument;
            uint8_t blob[kUserBlobBytes];
            IOReturn rc = fStore ? fStore->saveBag(args->scalarInput[0], blob) : kAksError;
            if (rc == kIOReturnSuccess)
                rc = writeOutput(args, blob, sizeof(blob));
            wipe(blob, sizeof(blob));
            return rc;
        }
        case kSelUnloadBag:
            if (!hasCap(kCapBags))
                return kIOReturnNotPermitted;
            if (args->scalarInputCount != 1 || !args->scalarInput || args->scalarOutputCount != 0)
                return kIOReturnBadArgument;
            return fStore ? fStore->unloadBag(args->scalarInput[0]) : kAksError;
        case kSelSetSystem:
            if (!hasCap(kCapBags))
                return kIOReturnNotPermitted;
            if (args->scalarInputCount < 2 || args->scalarInputCount > 5 || !args->scalarInput ||
                args->scalarOutputCount != 0)
                return kIOReturnBadArgument;
            return fStore ? fStore->setSystem(args->scalarInput[0], args->scalarInput[1], fUid) : kAksError;
        case kSelLoadBag: {
            if (!hasCap(kCapBags))
                return kIOReturnNotPermitted;
            if (args->scalarInputCount != 0 || !args->scalarOutput || args->scalarOutputCount != 1)
                return kIOReturnBadArgument;
            uint8_t blob[kUserBlobBytes];
            size_t n = 0;
            IOReturn rc = readInput(args, blob, sizeof(blob), n);
            if (rc != kIOReturnSuccess)
                return rc;
            int32_t handle = 0;
            rc = fStore ? fStore->loadBag(blob, n, handle) : kAksError;
            wipe(blob, sizeof(blob));
            if (rc == kIOReturnSuccess)
                args->scalarOutput[0] = static_cast<uint64_t>(static_cast<int64_t>(handle));
            return rc;
        }
        case kSelUnlockBag:
            if (!hasCap(kCapBags))
                return kIOReturnNotPermitted;
            if (args->scalarInputCount < 1 || args->scalarInputCount > 5 || !args->scalarInput ||
                args->scalarOutputCount != 0)
                return kIOReturnBadArgument;
            return fStore ? fStore->setUnlocked(args->scalarInput[0], true) : kAksError;
        case kSelLockBag:
            if (!hasCap(kCapBags))
                return kIOReturnNotPermitted;
            if (args->scalarInputCount != 1 || !args->scalarInput || args->scalarOutputCount != 0)
                return kIOReturnBadArgument;
            return fStore ? fStore->setUnlocked(args->scalarInput[0], false) : kAksError;
        case kSelCacheFlow: {
            if (!hasCap(kCapState))
                return kIOReturnNotPermitted;
            if (args->scalarInputCount > 0) {
                if (!args->scalarInput)
                    return kAksError;
                uint32_t uid = 0;
                int32_t canon = 0;
                bool unlocked = false;
                if (!isSystemBag(args->scalarInput[0]) &&
                    resolveUser(args->scalarInput[0], false, uid, canon, unlocked) != kIOReturnSuccess)
                    return kAksError;
            }
            args->scalarOutputCount = 0;
            return kIOReturnSuccess;
        }
        case kSelGetSystem: {
            if (!hasCap(kCapState))
                return kIOReturnNotPermitted;
            if (args->scalarOutputCount < 1 || !args->scalarOutput)
                return kIOReturnBadArgument;
            if (args->scalarInputCount == 0) {
                args->scalarOutput[0] = kSystemHandle;
                args->scalarOutputCount = 1;
                return kIOReturnSuccess;
            }
            if (args->scalarInputCount != 1 || !args->scalarInput)
                return kIOReturnBadArgument;
            int32_t req = 0;
            if (!normHandle(args->scalarInput[0], req))
                return kAksError;
            if (req == 0 || (req == -3 && fUid == 0)) {
                args->scalarOutput[0] = kSystemHandle;
                args->scalarOutputCount = 1;
                return kIOReturnSuccess;
            }
            uint32_t targetUid = 0;
            if (req == -3 && fUid >= kMinUserUid)
                targetUid = fUid;
            else if (req >= static_cast<int32_t>(kMinUserUid))
                targetUid = static_cast<uint32_t>(req);
            else
                return kAksError;
            bool unlocked = false;
            bool ok = false;
            if (hasCap(kCapBags))
                ok = fStore && fStore->queryUser(targetUid, true, unlocked);
            else if (hasCap(kCapKeys) && fUid >= kMinUserUid && targetUid == fUid)
                ok = fStore && fStore->queryUser(targetUid, false, unlocked);
            if (!ok)
                return kAksNotFound;
            args->scalarOutput[0] = static_cast<uint64_t>(static_cast<int64_t>(-static_cast<int32_t>(targetUid)));
            args->scalarOutputCount = 1;
            return kIOReturnSuccess;
        }
        case kSelLockState: {
            if (args->scalarInputCount != 1 || !args->scalarInput || args->scalarOutputCount != 1 || !args->scalarOutput)
                return kIOReturnBadArgument;
            if (readsDeviceLock(args->scalarInput[0])) {
                const DeviceLock::State s = fDevice->state();
                args->scalarOutput[0] = (s.locked ? kLockedState : 0) | (s.beenUnlocked ? kUnlockedSinceBoot : 0);
                return kIOReturnSuccess;
            }
            if (isSystemBag(args->scalarInput[0])) {
                args->scalarOutput[0] = kUnlockedSinceBoot;
                return kIOReturnSuccess;
            }
            uint32_t uid = 0;
            int32_t canon = 0;
            bool unlocked = false;
            if (resolveUser(args->scalarInput[0], false, uid, canon, unlocked) != kIOReturnSuccess)
                return kAksError;
            args->scalarOutput[0] = unlocked ? kUnlockedSinceBoot : kLockedState;
            return kIOReturnSuccess;
        }
        case kSelDeviceState:
        case kSelExtendedDeviceState: {
            if (args->scalarInputCount > 1 || args->scalarOutputCount != 0)
                return kIOReturnBadArgument;
            int64_t ss = kStateFlags, sls = kUnlockedState, bh = 0;
            if (args->scalarInputCount == 1) {
                if (!args->scalarInput)
                    return kAksError;
                if (readsDeviceLock(args->scalarInput[0])) {
                    const DeviceLock::State s = fDevice->state();
                    ss = s.beenUnlocked ? kStateFlags : 0;
                    sls = s.locked ? kLockedState : s.locking ? kLockingState : kUnlockedState;
                } else if (!isSystemBag(args->scalarInput[0])) {
                    uint32_t uid = 0;
                    int32_t canon = 0;
                    bool unlocked = false;
                    IOReturn rc = resolveUser(args->scalarInput[0], false, uid, canon, unlocked);
                    if (rc != kIOReturnSuccess)
                        return rc;
                    sls = unlocked ? kUnlockedState : kLockedState;
                    bh = canon;
                }
            }
            uint8_t der[160];
            size_t n = encodeDeviceState(der, sizeof(der), ss, sls, bh);
            return n ? writeOutput(args, der, n) : kIOReturnNoSpace;
        }
        case kSelWrapKey:
            return hasCap(kCapKeys) ? wrapKey(args) : kIOReturnNotPermitted;
        case kSelUnwrapKey:
            return hasCap(kCapKeys) ? unwrapKey(args) : kIOReturnNotPermitted;
        case kSelBagUuid:
            return hasCap(kCapState) ? bagUuid(args) : kIOReturnNotPermitted;
        case kSelSetConfig:
            return setConfiguration(args);
        case kSelGetConfig:
            return getConfiguration(args);
        case kSelFvNewVek:
            return fvNewVek(args);
        case kSelFvVerify:
            return fvVerify(args);
        case kSelFvNewKek:
            return fvNewKek(args);
        case kSelFvRewrap:
            return fvRewrap(args);
        case kSelFvGetSize:
            return fvGetSize(args);
        case kSelFvSetProtection:
            return fvSetProtection(args);
        case kSelFvGetBlobState:
            return fvGetBlobState(args);
        case kSelGeneration: {
            if (!hasCap(kCapState))
                return kIOReturnNotPermitted;
            if (args->scalarInputCount != 2 || !args->scalarInput || !args->scalarOutput || args->scalarOutputCount != 1)
                return kIOReturnBadArgument;
            if (!isSystemBag(args->scalarInput[0])) {
                uint32_t uid = 0;
                int32_t canon = 0;
                bool unlocked = false;
                if (resolveUser(args->scalarInput[0], false, uid, canon, unlocked) != kIOReturnSuccess)
                    return kAksError;
            }
            args->scalarOutput[0] = 0;
            return kIOReturnSuccess;
        }
        default:
            return kAksError;
        }
    }
};
OSDefineMetaClassAndStructors(AppleKeyStoreUserClient, IOUserClient)

class AppleKeyStore final : public IOService {
    OSDeclareDefaultStructors(AppleKeyStore)
    UserBagStore fStore;
    DeviceLock fDevice;
    GracePeriodStore fGrace;

    void destroy()
    {
        fStore.destroy();
        fDevice.destroy();
        fGrace.destroy();
    }

    IOReturn open(task_t task, void *security, UInt32 type, OSDictionary *properties, IOUserClient **out)
    {
        if (out)
            *out = nullptr;
        if (!out || !task)
            return kIOReturnNotReady;
        const bool isAdmin =
            IOUserClient::clientHasPrivilege(security, kIOClientPrivilegeAdministrator) == kIOReturnSuccess;
        uint32_t caps = 0;
        for (const ClientRule &rule : kClientPolicy) {
            if (rule.requireAdmin && !isAdmin)
                continue;
            if (!hasEntitlement(task, rule.entitlement))
                continue;
            if (rule.requiredAlso && !hasEntitlement(task, rule.requiredAlso))
                continue;
            caps |= rule.caps;
        }
        AppleKeyStoreUserClient *client = new AppleKeyStoreUserClient;
        if (!client)
            return kIOReturnNoMemory;
        client->configure(&fStore, &fDevice, &fGrace, caps, static_cast<uint32_t>(kauth_getuid()));
        if (!client->initWithTask(task, security, type, properties) || !client->attach(this)) {
            client->release();
            return kIOReturnError;
        }
        if (!client->start(this)) {
            client->detach(this);
            client->release();
            return kIOReturnError;
        }
        *out = client;
        return kIOReturnSuccess;
    }

public:
    // libaks opens IOService:/IOResources/AppleKeyStore by path, which finds this object before start().
    bool init(OSDictionary *dictionary = nullptr) override
    {
        if (!IOService::init(dictionary))
            return false;
        if (!fStore.init() || !fDevice.init(this) || !fGrace.init()) {
            destroy();
            return false;
        }
        return true;
    }

    bool start(IOService *provider) override
    {
        if (!IOService::start(provider))
            return false;
        /* Keep registry node name as "AppleKeyStore" so IOService:/IOResources/AppleKeyStore
         * path lookup in libaks resolves cleanly (do NOT override via setName()). */
        if (!setProperty("BaldurKeyStoreDescription", "Native keystore state service") ||
            !setProperty("NativeKeyStoreEvents", true) || !setProperty("KeyOperationsAvailable", true)) {
            IOService::stop(provider);
            return false;
        }
        registerService();
        return true;
    }

    void free() override
    {
        destroy();
        IOService::free();
    }

    IOReturn newUserClient(task_t t, void *s, UInt32 type, OSDictionary *p, IOUserClient **out) override
    {
        return open(t, s, type, p, out);
    }

    IOReturn newUserClient(task_t t, void *s, UInt32 type, IOUserClient **out) override
    {
        return open(t, s, type, nullptr, out);
    }
};
OSDefineMetaClassAndStructors(AppleKeyStore, IOService)

extern "C" IOService *native_keyevents_allocate(void)
{
    unsigned v = 0;
    if (!PE_parse_boot_argn("aks", &v, sizeof(v)) || v != 1u) {
        return nullptr;
    }
    return OSTypeAlloc(AppleKeyStore);
}
