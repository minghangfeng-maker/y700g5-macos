// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) FairPlayIOKit & IOPlatformExpertDevice identity bridge.
// Adapted from UniXNU-sheng package/FairPlayIdentity.cpp:
//   - Hooks unixnu_dt_property_fallback() (iokit-dt-property-miss-report.patch) so
//     FairPlayIOKit receives /chosen/unique-device-id, /product/product-id (K114cAP),
//     and root serial-number / mlb-serial-number without exposing product-id globally.
//   - Publishes deterministic root serial-number / mlb-serial-number on IOPlatformExpertDevice
//     and publishes 4D1EDE05-38C7-4A6A-9CC6-4BCCA8B38C14:MLB (17 B) & :ROM (6 B) natively
//     via IODTNVRAM (/options) so XNU stores them under the exact full Apple GUID without
//     CHRP common-partition GUID double-prefixing.
//   - fp-identity=0 disables all fallback answers; platform-serial=0 restricts root
//     serial-number / mlb-serial-number to FairPlayIOKit only.
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <libkern/OSAtomic.h>
#include <libkern/OSKextLibPrivate.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/crypto/sha2.h>
#include <pexpert/device_tree.h>
#include <pexpert/pexpert.h>
#include <string.h>

#include "BaldurFairPlayIdentity.h"

extern "C" boolean_t preemption_enabled(void);

namespace {

OSData *volatile gAnswer[5];
uint32_t gNvramThreadStarted = 0u;

constexpr char kAppleMlbNvramKey[] = "4D1EDE05-38C7-4A6A-9CC6-4BCCA8B38C14:MLB";
constexpr char kAppleRomNvramKey[] = "4D1EDE05-38C7-4A6A-9CC6-4BCCA8B38C14:ROM";

bool enabled()
{
    static int cached = -1;
    if (cached < 0) {
        unsigned value = 1;
        if (!PE_parse_boot_argn("fp-identity", &value, sizeof(value))) {
            value = 1;
        }
        cached = value ? 1 : 0;
    }
    return cached > 0;
}

bool platformSerialEnabled()
{
    static int cached = -1;
    if (cached < 0) {
        unsigned value = 1;
        if (!PE_parse_boot_argn("platform-serial", &value, sizeof(value))) {
            value = 1;
        }
        cached = value ? 1 : 0;
    }
    return cached > 0;
}

bool chipId(uint64_t *chip)
{
    DTEntry chosen = nullptr;
    void const *value = nullptr;
    unsigned int size = 0;
    if (SecureDTLookupEntry(nullptr, "/chosen", &chosen) != kSuccess ||
        SecureDTGetProperty(chosen, "unique-chip-id", &value, &size) != kSuccess ||
        !value || size < sizeof(*chip)) {
        return false;
    }
    memcpy(chip, value, sizeof(*chip));
    return *chip != 0;
}

bool wifiMac(uint8_t out[6])
{
    DTEntry chosen = nullptr;
    void const *value = nullptr;
    unsigned int size = 0;
    if (SecureDTLookupEntry(nullptr, "/chosen", &chosen) != kSuccess ||
        SecureDTGetProperty(chosen, "mac-address-wifi0", &value, &size) != kSuccess ||
        !value || size < 6u) {
        return false;
    }
    memcpy(out, value, 6u);
    return (out[0] | out[1] | out[2] | out[3] | out[4] | out[5]) != 0u;
}

OSData *answer(enum baldur_fp_answer kind)
{
    if (OSData *ready = __atomic_load_n(&gAnswer[kind], __ATOMIC_ACQUIRE)) {
        return ready;
    }
    if (kind == BALDUR_FP_PRODUCT_ID) {
        OSData *made = OSData::withBytes(baldur_fp_product_id, sizeof(baldur_fp_product_id));
        if (made && !OSCompareAndSwapPtr(nullptr, made, (void *volatile *)&gAnswer[kind])) {
            made->release();
        }
        return __atomic_load_n(&gAnswer[kind], __ATOMIC_ACQUIRE);
    }
    uint64_t chip = 0;
    if (!chipId(&chip)) {
        return nullptr;
    }
    const char *label = baldur_fp_device_id_label;
    size_t labelBytes = sizeof(baldur_fp_device_id_label) - 1;
    if (kind == BALDUR_FP_SERIAL) {
        label = baldur_fp_serial_label;
        labelBytes = sizeof(baldur_fp_serial_label) - 1;
    } else if (kind == BALDUR_FP_MLB) {
        label = baldur_fp_mlb_label;
        labelBytes = sizeof(baldur_fp_mlb_label) - 1;
    }
    uint8_t digest[SHA256_DIGEST_LENGTH];
    SHA256_CTX context;
    SHA256_Init(&context);
    SHA256_Update(&context, label, labelBytes);
    SHA256_Update(&context, &chip, sizeof(chip));
    SHA256_Final(digest, &context);
    uint8_t value[BALDUR_FP_SERIAL_BYTES];
    unsigned length = BALDUR_FP_DEVICE_ID_BYTES;
    if (kind == BALDUR_FP_SERIAL) {
        baldur_fp_serial_from_digest(digest, value);
        length = BALDUR_FP_SERIAL_BYTES;
    } else if (kind == BALDUR_FP_MLB) {
        baldur_fp_mlb_from_digest(digest, value);
        length = BALDUR_FP_MLB_BYTES;
    } else {
        baldur_fp_device_id_from_digest(digest, value);
    }
    memset(digest, 0, sizeof(digest));
    OSData *made = OSData::withBytes(value, length);
    memset(value, 0, sizeof(value));
    if (!made) {
        return nullptr;
    }
    if (!OSCompareAndSwapPtr(nullptr, made, (void *volatile *)&gAnswer[kind])) {
        made->release();
    }
    return __atomic_load_n(&gAnswer[kind], __ATOMIC_ACQUIRE);
}

bool entryHasName(const IORegistryEntry *entry, const char *want)
{
    if (!entry || !want) {
        return false;
    }
    const char *name = entry->getName(gIODTPlane);
    if (!name) {
        name = entry->getName();
    }
    return name && strcmp(name, want) == 0;
}

void publishNvramIdentityWorker(void *, wait_result_t)
{
    /* Wait for IODTNVRAM (/options) to register and publish 4D1EDE05-...:MLB (17B) & :ROM (6B)
     * via the native IODTNVRAM property API so XNU stores exact GUID-qualified keys. */
    IORegistryEntry *options = nullptr;
    for (unsigned tries = 0; tries < 40u; ++tries) {
        options = IORegistryEntry::fromPath("/options", gIODTPlane);
        if (options) {
            break;
        }
        IOSleep(250);
    }
    if (!options) {
        printf("BALDUR FairPlayIdentity: /options (IODTNVRAM) unavailable\n");
        thread_terminate(current_thread());
        return;
    }

    bool mlbOk = false;
    bool romOk = false;
    if (OSData *mlbFull = answer(BALDUR_FP_MLB)) {
        if (mlbFull->getLength() >= BALDUR_FP_MLB_CHARS) {
            OSData *mlb17 = OSData::withBytes(mlbFull->getBytesNoCopy(), BALDUR_FP_MLB_CHARS);
            if (mlb17) {
                (void)options->setProperty(kAppleMlbNvramKey, mlb17);
                mlb17->release();
                if (OSObject *rb = options->copyProperty(kAppleMlbNvramKey)) {
                    OSData *rbData = OSDynamicCast(OSData, rb);
                    mlbOk = (rbData && rbData->getLength() == BALDUR_FP_MLB_CHARS);
                    rb->release();
                }
            }
        }
    }
    uint8_t mac[6] = {};
    if (wifiMac(mac)) {
        OSData *rom6 = OSData::withBytes(mac, sizeof(mac));
        if (rom6) {
            (void)options->setProperty(kAppleRomNvramKey, rom6);
            rom6->release();
            if (OSObject *rb = options->copyProperty(kAppleRomNvramKey)) {
                OSData *rbData = OSDynamicCast(OSData, rb);
                romOk = (rbData && rbData->getLength() == sizeof(mac));
                rb->release();
            }
        }
    }
    options->release();
    printf("BALDUR FairPlayIdentity: IODTNVRAM GUID publish verified mlb17=%u rom6=%u\n",
           mlbOk ? 1u : 0u, romOk ? 1u : 0u);
    thread_terminate(current_thread());
}

}  // namespace

extern "C" void baldur_fp_publish_platform_properties(void)
{
    if (!enabled()) {
        return;
    }
    /* Pre-populate all cached OSData answers while preemption is enabled so
     * unixnu_dt_property_fallback() never allocates under preemption-disabled paths. */
    (void)answer(BALDUR_FP_SERIAL);
    (void)answer(BALDUR_FP_MLB);
    (void)answer(BALDUR_FP_DEVICE_ID);
    (void)answer(BALDUR_FP_PRODUCT_ID);

    if (!platformSerialEnabled()) {
        return;
    }
    IORegistryEntry *root = IORegistryEntry::fromPath("/", gIODTPlane);
    if (!root) {
        root = IOService::getPlatform();
        if (root) {
            root->retain();
        }
    }
    bool pubSerial = false;
    bool pubMlb = false;
    if (root) {
        if (const OSSymbol *serialSym = OSSymbol::withCString("serial-number")) {
            if (!root->getProperty(serialSym)) {
                if (OSData *serial = answer(BALDUR_FP_SERIAL)) {
                    pubSerial = root->setProperty(serialSym, serial);
                }
            }
            serialSym->release();
        }
        if (const OSSymbol *mlbSym = OSSymbol::withCString("mlb-serial-number")) {
            if (!root->getProperty(mlbSym)) {
                if (OSData *mlb = answer(BALDUR_FP_MLB)) {
                    pubMlb = root->setProperty(mlbSym, mlb);
                }
            }
            mlbSym->release();
        }
        root->release();
    }
    if (pubSerial || pubMlb) {
        printf("BALDUR FairPlayIdentity: published root serial=%u mlb=%u\n",
               pubSerial ? 1u : 0u, pubMlb ? 1u : 0u);
    }
    if (!__atomic_exchange_n(&gNvramThreadStarted, 1u, __ATOMIC_ACQ_REL)) {
        thread_t thread = nullptr;
        if (kernel_thread_start(publishNvramIdentityWorker, nullptr, &thread) == KERN_SUCCESS) {
            thread_deallocate(thread);
        }
    }
}

extern "C" OSObject *unixnu_dt_property_fallback(const IORegistryEntry *entry, const char *key, const void *caller)
{
    if (!entry || !caller || !baldur_fp_key_wanted(key) || !enabled()) {
        return nullptr;
    }
    const int isRoot = OSDynamicCast(IOPlatformExpertDevice, entry) != nullptr;
    if (baldur_fp_public_serial(key, isRoot, platformSerialEnabled() ? 1 : 0)) {
        if (OSData *cached = __atomic_load_n(&gAnswer[BALDUR_FP_SERIAL], __ATOMIC_ACQUIRE)) {
            return cached;
        }
        return answer(BALDUR_FP_SERIAL);
    }
    if (baldur_fp_public_mlb(key, isRoot, platformSerialEnabled() ? 1 : 0)) {
        if (OSData *cached = __atomic_load_n(&gAnswer[BALDUR_FP_MLB], __ATOMIC_ACQUIRE)) {
            return cached;
        }
        return answer(BALDUR_FP_MLB);
    }
    if (!preemption_enabled()) {
        return nullptr;
    }
    OSKextLoadedKextSummary summary;
    if (OSKextGetLoadedKextSummaryForAddress(caller, &summary) != KERN_SUCCESS) {
        return nullptr;
    }
    const enum baldur_fp_answer kind = baldur_fp_answer_for(key, isRoot, summary.name, sizeof(summary.name));
    if (kind == BALDUR_FP_DEVICE_ID && !entryHasName(entry, "chosen")) {
        return nullptr;
    }
    if (kind == BALDUR_FP_PRODUCT_ID && !entryHasName(entry, "product")) {
        return nullptr;
    }
    return kind == BALDUR_FP_NONE ? nullptr : answer(kind);
}
