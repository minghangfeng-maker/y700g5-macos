// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) deterministic FairPlay & platform identity helpers.
// Adapted from UniXNU-sheng package/FairPlayIdentity.h:
//   - Derives deterministic 10-char serial-number, 17-char mlb-serial-number, and
//     16-byte unique-device-id from SHA-256(label || /chosen/unique-chip-id).
//   - Keeps /chosen/unique-device-id and /product/product-id (K114cAP) strictly
//     scoped to com.apple.driver.FairPlayIOKit so MobileGestalt never turns on
//     unsupported XDR HDR render paths.
#ifndef BALDUR_FAIRPLAY_IDENTITY_H
#define BALDUR_FAIRPLAY_IDENTITY_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum {
    BALDUR_FP_SERIAL_BYTES = 32,     // Mac root serial-number: 10 ASCII chars zero-padded to 32 bytes
    BALDUR_FP_SERIAL_CHARS = 10,
    BALDUR_FP_MLB_BYTES = 32,        // Mac root mlb-serial-number: 17 ASCII chars zero-padded to 32 bytes
    BALDUR_FP_MLB_CHARS = 17,
    BALDUR_FP_DEVICE_ID_BYTES = 16,  // /chosen unique-device-id (FairPlayIOKit-only)
    BALDUR_FP_PRODUCT_ID_BYTES = 20, // /product product-id (FairPlayIOKit::GetProductID requires 20 bytes)
};

enum baldur_fp_answer {
    BALDUR_FP_NONE = 0,
    BALDUR_FP_SERIAL = 1,
    BALDUR_FP_DEVICE_ID = 2,
    BALDUR_FP_PRODUCT_ID = 3,
    BALDUR_FP_MLB = 4,
};

static const char baldur_fp_bundle[] = "com.apple.driver.FairPlayIOKit";
static const char baldur_fp_serial_label[] = "UniXNU FairPlay serial-number";
static const char baldur_fp_mlb_label[] = "UniXNU FairPlay mlb-serial-number";
static const char baldur_fp_device_id_label[] = "UniXNU FairPlay unique-device-id";

// K114cAP (Mac17,11) 20-byte model constant for FairPlayIOKit::GetProductID.
static const uint8_t baldur_fp_product_id[BALDUR_FP_PRODUCT_ID_BYTES] = {
    0xd7, 0xd8, 0xc5, 0x29, 0xda, 0x92, 0xe0, 0x37, 0xb5, 0xc4,
    0xef, 0x4d, 0x7b, 0x51, 0x76, 0x5b, 0x65, 0x7f, 0x1d, 0xe5,
};

// Base-34 alphabet: 0-9 and A-Z excluding I and O.
static const char baldur_fp_serial_alphabet[] = "0123456789ABCDEFGHJKLMNPQRSTUVWXYZ";

static inline int baldur_fp_key_wanted(const char *key)
{
    return key && (!strcmp(key, "serial-number") || !strcmp(key, "mlb-serial-number") ||
                   !strcmp(key, "unique-device-id") || !strcmp(key, "product-id"));
}

static inline int baldur_fp_public_serial(const char *key, int entry_is_root, int platform_serial_enabled)
{
    return platform_serial_enabled != 0 && entry_is_root != 0 && key && !strcmp(key, "serial-number");
}

static inline int baldur_fp_public_mlb(const char *key, int entry_is_root, int platform_serial_enabled)
{
    return platform_serial_enabled != 0 && entry_is_root != 0 && key && !strcmp(key, "mlb-serial-number");
}

static inline enum baldur_fp_answer baldur_fp_answer_for(const char *key, int entry_is_root,
                                                         const char *bundle, size_t capacity)
{
    if (!key || !bundle) {
        return BALDUR_FP_NONE;
    }
    const size_t want = sizeof(baldur_fp_bundle) - 1;
    size_t length = 0;
    while (length < capacity && bundle[length]) {
        ++length;
    }
    if (length != want || length == capacity || memcmp(bundle, baldur_fp_bundle, want) != 0) {
        return BALDUR_FP_NONE;
    }
    if (!strcmp(key, "serial-number")) {
        return entry_is_root ? BALDUR_FP_SERIAL : BALDUR_FP_NONE;
    }
    if (!strcmp(key, "mlb-serial-number")) {
        return entry_is_root ? BALDUR_FP_MLB : BALDUR_FP_NONE;
    }
    if (!strcmp(key, "unique-device-id")) {
        return BALDUR_FP_DEVICE_ID;
    }
    if (!strcmp(key, "product-id")) {
        return BALDUR_FP_PRODUCT_ID;
    }
    return BALDUR_FP_NONE;
}

static inline void baldur_fp_serial_from_digest(const uint8_t digest[32], uint8_t out[BALDUR_FP_SERIAL_BYTES])
{
    memset(out, 0, BALDUR_FP_SERIAL_BYTES);
    for (unsigned i = 0; i < BALDUR_FP_SERIAL_CHARS; ++i) {
        out[i] = (uint8_t)baldur_fp_serial_alphabet[digest[i] % (sizeof(baldur_fp_serial_alphabet) - 1)];
    }
}

static inline void baldur_fp_mlb_from_digest(const uint8_t digest[32], uint8_t out[BALDUR_FP_MLB_BYTES])
{
    memset(out, 0, BALDUR_FP_MLB_BYTES);
    for (unsigned i = 0; i < BALDUR_FP_MLB_CHARS; ++i) {
        out[i] = (uint8_t)baldur_fp_serial_alphabet[digest[i] % (sizeof(baldur_fp_serial_alphabet) - 1)];
    }
}

static inline void baldur_fp_device_id_from_digest(const uint8_t digest[32], uint8_t out[BALDUR_FP_DEVICE_ID_BYTES])
{
    memcpy(out, digest, BALDUR_FP_DEVICE_ID_BYTES);
}

#endif
