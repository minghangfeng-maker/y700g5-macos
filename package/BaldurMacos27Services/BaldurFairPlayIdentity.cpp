// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) FairPlayIOKit & IOPlatformExpertDevice identity bridge.
// Adapted from UniXNU-sheng package/FairPlayIdentity.cpp:
//   - Hooks unixnu_dt_property_fallback() (iokit-dt-property-miss-report.patch) so
//     FairPlayIOKit receives /chosen/unique-device-id, /product/product-id (K114cAP),
//     and root serial-number / mlb-serial-number without exposing product-id globally.
//   - Publishes deterministic root serial-number / mlb-serial-number on IOPlatformExpertDevice
//     for apsd / akd / App Store / iCloud NAC validation.
//   - fp-identity=0 disables all fallback answers; platform-serial=0 restricts root
//     serial-number / mlb-serial-number to FairPlayIOKit only.
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <libkern/OSAtomic.h>
#include <libkern/OSKextLibPrivate.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/crypto/sha2.h>
#include <pexpert/device_tree.h>
#include <pexpert/pexpert.h>

#include "BaldurFairPlayIdentity.h"

extern "C" boolean_t preemption_enabled(void);

namespace {

OSData *volatile gAnswer[5];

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

OSData *answer(enum baldur_fp_answer kind)
{
    if (OSData *ready = gAnswer[kind]) {
        return ready;
    }
    if (kind == BALDUR_FP_PRODUCT_ID) {
        OSData *made = OSData::withBytes(baldur_fp_product_id, sizeof(baldur_fp_product_id));
        if (made && !OSCompareAndSwapPtr(nullptr, made, (void *volatile *)&gAnswer[kind])) {
            made->release();
        }
        return gAnswer[kind];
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
    return gAnswer[kind];
}

}  // namespace

extern "C" void baldur_fp_publish_platform_properties(void)
{
    if (!enabled() || !platformSerialEnabled()) {
        return;
    }
    IOPlatformExpert *root = IOService::getPlatform();
    if (!root) {
        return;
    }
    bool pubSerial = false;
    bool pubMlb = false;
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
    if (pubSerial || pubMlb) {
        printf("BALDUR FairPlayIdentity: published root serial=%u mlb=%u\n",
               pubSerial ? 1u : 0u, pubMlb ? 1u : 0u);
    }
}

extern "C" OSObject *unixnu_dt_property_fallback(const IORegistryEntry *entry, const char *key, const void *caller)
{
    if (!entry || !caller || !baldur_fp_key_wanted(key) || !enabled()) {
        return nullptr;
    }
    const int isRoot = OSDynamicCast(IOPlatformExpertDevice, entry) != nullptr;
    if (baldur_fp_public_serial(key, isRoot, platformSerialEnabled() ? 1 : 0)) {
        return answer(BALDUR_FP_SERIAL);
    }
    if (baldur_fp_public_mlb(key, isRoot, platformSerialEnabled() ? 1 : 0)) {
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
    return kind == BALDUR_FP_NONE ? nullptr : answer(kind);
}
