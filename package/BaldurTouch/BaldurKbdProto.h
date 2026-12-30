// SPDX-License-Identifier: BSD-2-Clause-Patent
// Zero-kernel-dependency Virtual Keyboard 6KRO Injection & 2D Sensor Direct-Touch
// Rectangle Protocol for BALDUR (Lenovo Legion Tab Y700 Gen 5, TB323FU 1904x3040 NT36536).
//
// Shared directly between:
//   - Kernel driver: package/BaldurTouch/BaldurKbd.cpp (Vendor Control Feature Report ID 7)
//   - Userland app:  userland/BaldurKeyboard/
//   - Host test:     package/BaldurTouch/tests/baldur_kbd_host_test.cpp

#pragma once

#include <stdint.h>
#include <string.h>

namespace baldur_kbd {

// Pre-seeded ANSI USB keyboard VID/PID in macOS -> skips Keyboard Setup Assistant.
constexpr uint32_t kKbdVendorId          = 0x0627u;
constexpr uint32_t kKbdProductId         = 0x0001u;
constexpr uint32_t kKbdLocationId        = 0x42444b00u;

// Dedicated Vendor Control HID (UsagePage 0xFF00 / Usage 0x01, Feature Report ID 7).
// Unique PID 'TK' distinct from Touch (0x5453) and Pointer (0x5054).
constexpr uint32_t kCtrlVendorId         = 0x1af4u;
constexpr uint32_t kCtrlProductId        = 0x544bu;
constexpr uint32_t kCtrlLocationId       = 0x42444300u;

// TouchScreen VID/PID for userland edge observer matching.
constexpr uint32_t kTouchVendorId        = 0x1af4u;
constexpr uint32_t kTouchProductId       = 0x5453u;

// Physical portrait NT36536 sensor geometry for TB323FU.
constexpr uint16_t kSensorWidth          = 1904u;
constexpr uint16_t kSensorHeight         = 3040u;
constexpr uint16_t kSensorMaxX           = kSensorWidth - 1u;  // 1903
constexpr uint16_t kSensorMaxY           = kSensorHeight - 1u; // 3039

// Input report IDs & lengths for the virtual HID Keyboard + Consumer Control device.
constexpr uint8_t  kKbdReportId          = 0x03u;
constexpr uint32_t kKbdReportLen         = 9u;    // [id=3, mods, 0, k0..k5]
constexpr uint8_t  kConsumerReportId     = 0x04u;
constexpr uint32_t kConsumerReportLen    = 3u;    // [id=4, usage_lo, usage_hi]

// Vendor Control Feature Report ID 7 protocol parameters.
constexpr uint8_t  kKbdInjectReportId    = 0x07u;
constexpr uint32_t kKbdInjectReportLen   = 12u;   // [id=7, ver|op, payload(9), csum]
constexpr uint8_t  kKbdInjectVersion     = 1u;
constexpr uint32_t kKbdMaxKeys           = 6u;    // USB HID Boot Keyboard 6KRO
constexpr uint8_t  kKbdChecksumSeed      = 0x5Au;
constexpr uint32_t kKbdWatchdogTimeoutMs = 3000u; // Auto-release stuck keys & clear rect
constexpr uint16_t kMaxConsumerUsage     = 0x03FFu;

// Feature Report ID 7 rectFlags bit7 selects the secondary direct-touch rectangle
// (used by Split Keyboard layouts so left & right halves stay direct-touch).
constexpr uint8_t  kKbdRectFlagSecondary = 0x80u;

// Feature Report ID 7 HID descriptor item (11 data bytes + 1 byte Report ID = 12 bytes).
#define BALDUR_KBD_INJECT_FEATURE_ITEM \
    0x85, baldur_kbd::kKbdInjectReportId, /* Report ID (7) */ \
    0x09, 0x03,                           /*   Usage (0x03 - Virtual Keyboard Inject & Rect) */ \
    0x15, 0x00,                           /*   Logical Minimum (0) */ \
    0x26, 0xff, 0x00,                     /*   Logical Maximum (255) */ \
    0x75, 0x08,                           /*   Report Size (8) */ \
    0x95, 0x0b,                           /*   Report Count (11) */ \
    0xb1, 0x02,                           /*   Feature (Data, Var, Abs) */

// Dedicated Vendor Control HID Descriptor (VID 0x1af4, PID 0x544b, UsagePage 0xFF00, Usage 0x01)
// carrying Feature Report ID 7 (11 data bytes: KbdInjectPacket v1).
// Exposed directly via IOHIDLibUserClient for zero-TCC non-root userland access.
#define BALDUR_VENDOR_CTRL_KBD_DESC \
    0x06, 0x00, 0xff,                     /* Usage Page (Vendor Defined 0xFF00) */ \
    0x09, 0x01,                           /* Usage (0x01 - BALDUR Virtual Keyboard Control) */ \
    0xa1, 0x01,                           /* Collection (Application) */ \
    BALDUR_KBD_INJECT_FEATURE_ITEM \
    0xc0,                                 /* End Collection (Application) */

enum KbdInjectOp : uint8_t {
    kKbdOpSetKeyState   = 1u, // Real-time 6KRO state: mods + keys[6]
    kKbdOpConsumerTap   = 2u, // Consumer Control tap (e.g., 0x029D Globe / volume / brightness)
    kKbdOpClearAll      = 3u, // Immediately release all modifiers & keys
    kKbdOpSetDirectRect = 4u, // 2D physical sensor direct-touch rect [x0, y0, x1, y1]
};

// Standard USB HID Modifier bitmask (Report byte 1)
constexpr uint8_t kModLCtrl  = 1u << 0;
constexpr uint8_t kModLShift = 1u << 1;
constexpr uint8_t kModLOpt   = 1u << 2;
constexpr uint8_t kModLCmd   = 1u << 3;
constexpr uint8_t kModRCtrl  = 1u << 4;
constexpr uint8_t kModRShift = 1u << 5;
constexpr uint8_t kModROpt   = 1u << 6;
constexpr uint8_t kModRCmd   = 1u << 7;

// 2D physical sensor rectangle in NT36536 native 1904x3040 coordinates.
// Disabled when x0 == x1 && y0 == y1 (canonically {0, 0, 0, 0}).
struct KbdDirectRect {
    uint16_t x0;
    uint16_t y0;
    uint16_t x1;
    uint16_t y1;
};

struct KbdInjectDecoded {
    uint8_t       version;
    KbdInjectOp   op;
    uint8_t       mods;
    uint8_t       keys[kKbdMaxKeys];
    uint16_t      consumerUsage;
    KbdDirectRect rect;
    uint8_t       rectFlags;
};

struct KbdWatchdogState {
    uint8_t       activeMods;
    uint8_t       activeKeys[kKbdMaxKeys];
    KbdDirectRect directRect;
    bool          hasActiveInput;
    uint64_t      lastStateMs;
    uint32_t      watchdogReleases;
};

inline bool isValidKbdKeyUsage(uint8_t usage) {
    // USB HID Usage Page 0x07:
    //   0x00 = NoEvent, 0x01..0x03 = ErrorRollOver/POSTFail/ErrorUndefined (FORBIDDEN),
    //   0x04..0xDF = Letters/Digits/F-keys/Keypad/LANG1..5,
    //   0xE0..0xE7 = Modifiers (carried in mods bitmask), 0xE8..0xFF = Reserved.
    return usage >= 0x04u && usage <= 0xDFu;
}

// Normalize, filter illegal usages, and deduplicate a 6KRO key array into out[6],
// tightly packed from index 0 with trailing zeros. Returns the number of valid unique keys.
inline uint32_t normalizeKeyArray(const uint8_t *in, uint32_t inCount, uint8_t out[kKbdMaxKeys]) {
    memset(out, 0, kKbdMaxKeys);
    if (!in || inCount == 0u) return 0u;
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < inCount && n < kKbdMaxKeys; ++i) {
        const uint8_t u = in[i];
        if (!isValidKbdKeyUsage(u)) continue;
        bool dup = false;
        for (uint32_t j = 0u; j < n; ++j) {
            if (out[j] == u) {
                dup = true;
                break;
            }
        }
        if (!dup) out[n++] = u;
    }
    return n;
}

inline bool isDirectRectEnabled(const KbdDirectRect &r) {
    return (r.x1 > r.x0) && (r.y1 > r.y0) && (r.x1 < kSensorWidth) && (r.y1 < kSensorHeight);
}

inline bool directRectContains(const KbdDirectRect &r, int32_t px, int32_t py) {
    if (!isDirectRectEnabled(r)) return false;
    return px >= static_cast<int32_t>(r.x0) && px <= static_cast<int32_t>(r.x1) &&
           py >= static_cast<int32_t>(r.y0) && py <= static_cast<int32_t>(r.y1);
}

inline uint64_t packDirectRect(const KbdDirectRect &r) {
    return static_cast<uint64_t>(r.x0) |
           (static_cast<uint64_t>(r.y0) << 16) |
           (static_cast<uint64_t>(r.x1) << 32) |
           (static_cast<uint64_t>(r.y1) << 48);
}

inline KbdDirectRect unpackDirectRect(uint64_t packed) {
    KbdDirectRect r;
    r.x0 = static_cast<uint16_t>(packed & 0xffffu);
    r.y0 = static_cast<uint16_t>((packed >> 16) & 0xffffu);
    r.x1 = static_cast<uint16_t>((packed >> 32) & 0xffffu);
    r.y1 = static_cast<uint16_t>((packed >> 48) & 0xffffu);
    return r;
}

inline uint64_t packKeys6(const uint8_t keys[kKbdMaxKeys]) {
    uint64_t v = 0;
    if (!keys) return 0;
    for (uint32_t i = 0; i < kKbdMaxKeys; ++i) {
        v |= static_cast<uint64_t>(keys[i]) << (i * 8u);
    }
    return v;
}

inline void unpackKeys6(uint64_t packed, uint8_t out[kKbdMaxKeys]) {
    for (uint32_t i = 0; i < kKbdMaxKeys; ++i) {
        out[i] = static_cast<uint8_t>((packed >> (i * 8u)) & 0xffu);
    }
}

inline void encodeHidKeyboardReport6(
    uint8_t mods,
    const uint8_t *keys,
    uint8_t out[kKbdReportLen]
) {
    if (!out) return;
    memset(out, 0, kKbdReportLen);
    out[0] = kKbdReportId;
    out[1] = mods;
    out[2] = 0u;
    if (keys) {
        normalizeKeyArray(keys, kKbdMaxKeys, out + 3);
    }
}

inline void encodeHidConsumerReport(
    uint16_t usage,
    uint8_t out[kConsumerReportLen]
) {
    if (!out) return;
    out[0] = kConsumerReportId;
    out[1] = static_cast<uint8_t>(usage & 0xffu);
    out[2] = static_cast<uint8_t>((usage >> 8) & 0xffu);
}

inline uint8_t computeKbdChecksum(const uint8_t buf[kKbdInjectReportLen]) {
    uint8_t x = kKbdChecksumSeed;
    for (uint32_t i = 0; i < kKbdInjectReportLen - 1u; ++i) {
        x ^= buf[i];
    }
    return x;
}

inline void encodeKbdSetKeyState(
    uint8_t mods,
    const uint8_t *keys,
    uint32_t keyCount,
    uint8_t out[kKbdInjectReportLen]
) {
    memset(out, 0, kKbdInjectReportLen);
    out[0] = kKbdInjectReportId;
    out[1] = static_cast<uint8_t>((kKbdInjectVersion << 4) | static_cast<uint8_t>(kKbdOpSetKeyState));
    out[2] = mods;
    uint8_t norm[kKbdMaxKeys] = {};
    normalizeKeyArray(keys, keyCount, norm);
    memcpy(out + 3, norm, kKbdMaxKeys);
    out[11] = computeKbdChecksum(out);
}

inline void encodeKbdConsumerTap(
    uint16_t consumerUsage,
    uint8_t out[kKbdInjectReportLen]
) {
    memset(out, 0, kKbdInjectReportLen);
    out[0] = kKbdInjectReportId;
    out[1] = static_cast<uint8_t>((kKbdInjectVersion << 4) | static_cast<uint8_t>(kKbdOpConsumerTap));
    out[9]  = static_cast<uint8_t>(consumerUsage & 0xffu);
    out[10] = static_cast<uint8_t>((consumerUsage >> 8) & 0xffu);
    out[11] = computeKbdChecksum(out);
}

inline void encodeKbdClearAll(uint8_t out[kKbdInjectReportLen]) {
    memset(out, 0, kKbdInjectReportLen);
    out[0] = kKbdInjectReportId;
    out[1] = static_cast<uint8_t>((kKbdInjectVersion << 4) | static_cast<uint8_t>(kKbdOpClearAll));
    out[11] = computeKbdChecksum(out);
}

inline void encodeKbdSetDirectRect(
    const KbdDirectRect &rect,
    uint8_t rectFlags,
    uint8_t out[kKbdInjectReportLen]
) {
    memset(out, 0, kKbdInjectReportLen);
    out[0]  = kKbdInjectReportId;
    out[1]  = static_cast<uint8_t>((kKbdInjectVersion << 4) | static_cast<uint8_t>(kKbdOpSetDirectRect));
    out[2]  = static_cast<uint8_t>(rect.x0 & 0xffu);
    out[3]  = static_cast<uint8_t>((rect.x0 >> 8) & 0xffu);
    out[4]  = static_cast<uint8_t>(rect.y0 & 0xffu);
    out[5]  = static_cast<uint8_t>((rect.y0 >> 8) & 0xffu);
    out[6]  = static_cast<uint8_t>(rect.x1 & 0xffu);
    out[7]  = static_cast<uint8_t>((rect.x1 >> 8) & 0xffu);
    out[8]  = static_cast<uint8_t>(rect.y1 & 0xffu);
    out[9]  = static_cast<uint8_t>((rect.y1 >> 8) & 0xffu);
    out[10] = rectFlags;
    out[11] = computeKbdChecksum(out);
}

// Generic encoder dispatching by KbdInjectDecoded.op.
inline bool encodeKbdInjectReport(
    const KbdInjectDecoded &in,
    uint8_t out[kKbdInjectReportLen]
) {
    if (!out) return false;
    switch (in.op) {
        case kKbdOpSetKeyState:
            encodeKbdSetKeyState(in.mods, in.keys, kKbdMaxKeys, out);
            return true;
        case kKbdOpConsumerTap:
            if (in.consumerUsage == 0u || in.consumerUsage > kMaxConsumerUsage) return false;
            encodeKbdConsumerTap(in.consumerUsage, out);
            return true;
        case kKbdOpClearAll:
            encodeKbdClearAll(out);
            return true;
        case kKbdOpSetDirectRect:
            encodeKbdSetDirectRect(in.rect, in.rectFlags, out);
            return true;
        default:
            return false;
    }
}

// Decode & strictly validate a 12-byte Feature Report ID 7 packet.
inline bool decodeKbdInjectReport(
    const uint8_t in[kKbdInjectReportLen],
    KbdInjectDecoded &out
) {
    if (!in) return false;
    memset(&out, 0, sizeof(out));
    if (in[0] != kKbdInjectReportId) return false;
    if (computeKbdChecksum(in) != in[11]) return false;

    const uint8_t ver = static_cast<uint8_t>((in[1] >> 4) & 0x0fu);
    const uint8_t op  = static_cast<uint8_t>(in[1] & 0x0fu);
    if (ver != kKbdInjectVersion) return false;

    out.version = ver;
    switch (op) {
        case kKbdOpSetKeyState: {
            out.op   = kKbdOpSetKeyState;
            out.mods = in[2];
            for (uint32_t i = 0; i < kKbdMaxKeys; ++i) {
                const uint8_t u = in[3 + i];
                if (u != 0u && !isValidKbdKeyUsage(u)) return false;
            }
            normalizeKeyArray(in + 3, kKbdMaxKeys, out.keys);
            return true;
        }
        case kKbdOpConsumerTap: {
            out.op = kKbdOpConsumerTap;
            const uint16_t cu = static_cast<uint16_t>(
                static_cast<uint32_t>(in[9]) | (static_cast<uint32_t>(in[10]) << 8));
            if (cu == 0u || cu > kMaxConsumerUsage) return false;
            out.consumerUsage = cu;
            return true;
        }
        case kKbdOpClearAll: {
            out.op = kKbdOpClearAll;
            return true;
        }
        case kKbdOpSetDirectRect: {
            out.op = kKbdOpSetDirectRect;
            const uint16_t x0 = static_cast<uint16_t>(static_cast<uint32_t>(in[2]) | (static_cast<uint32_t>(in[3]) << 8));
            const uint16_t y0 = static_cast<uint16_t>(static_cast<uint32_t>(in[4]) | (static_cast<uint32_t>(in[5]) << 8));
            const uint16_t x1 = static_cast<uint16_t>(static_cast<uint32_t>(in[6]) | (static_cast<uint32_t>(in[7]) << 8));
            const uint16_t y1 = static_cast<uint16_t>(static_cast<uint32_t>(in[8]) | (static_cast<uint32_t>(in[9]) << 8));
            out.rectFlags = in[10];
            if (x0 == x1 && y0 == y1) {
                // Canonical disabled rect
                out.rect = { 0u, 0u, 0u, 0u };
                return true;
            }
            if (x0 >= x1 || y0 >= y1) return false;
            if (x1 >= kSensorWidth || y1 >= kSensorHeight) return false;
            out.rect = { x0, y0, x1, y1 };
            return true;
        }
        default:
            return false;
    }
}

// ============================================================================
// Pure-integer 4-way rotation inverse mapping (kernel & userland safe)
// ============================================================================
// Maps a normalized logical screen rectangle in Q16 [0..65536] (top-left origin:
// u0..u1 left->right, v0..v1 top->bottom) into NT36536 physical sensor coordinates
// [0..sensorW-1] x [0..sensorH-1] for display rotation in {0, 90, 180, 270} deg.
//
// Exact inverse of baldurtouch::rotateTouchPoint in BaldurTouchHid.h:
//   0 deg   (Portrait):            u = su,      v = sv       <-> su = u,       sv = v
//   90 deg  (Landscape):           u = 1 - sv,  v = su       <-> su = v,       sv = 1 - u
//   180 deg (Portrait inverted):   u = 1 - su,  v = 1 - sv   <-> su = 1 - u,   sv = 1 - v
//   270 deg (Landscape):           u = sv,      v = 1 - su   <-> su = 1 - v,   sv = u
inline int normalizeRotationDeg(int deg) {
    int r = deg % 360;
    if (r < 0) r += 360;
    if (r >= 45 && r < 135)  return 90;
    if (r >= 135 && r < 225) return 180;
    if (r >= 225 && r < 315) return 270;
    return 0;
}

inline KbdDirectRect logicalRectQ16ToSensorRect(
    int32_t u0Q16, int32_t v0Q16, int32_t u1Q16, int32_t v1Q16,
    int rotationDeg,
    uint16_t sensorW = kSensorWidth,
    uint16_t sensorH = kSensorHeight
) {
    constexpr int32_t kOne = 65536;
    if (sensorW < 2u || sensorH < 2u) return { 0u, 0u, 0u, 0u };
    if (u0Q16 < 0) u0Q16 = 0; else if (u0Q16 > kOne) u0Q16 = kOne;
    if (v0Q16 < 0) v0Q16 = 0; else if (v0Q16 > kOne) v0Q16 = kOne;
    if (u1Q16 < 0) u1Q16 = 0; else if (u1Q16 > kOne) u1Q16 = kOne;
    if (v1Q16 < 0) v1Q16 = 0; else if (v1Q16 > kOne) v1Q16 = kOne;
    if (u1Q16 <= u0Q16 || v1Q16 <= v0Q16) return { 0u, 0u, 0u, 0u };

    int32_t su0 = 0, su1 = 0, sv0 = 0, sv1 = 0;
    switch (normalizeRotationDeg(rotationDeg)) {
        case 90:
            su0 = v0Q16;
            su1 = v1Q16;
            sv0 = kOne - u1Q16;
            sv1 = kOne - u0Q16;
            break;
        case 180:
            su0 = kOne - u1Q16;
            su1 = kOne - u0Q16;
            sv0 = kOne - v1Q16;
            sv1 = kOne - v0Q16;
            break;
        case 270:
            su0 = kOne - v1Q16;
            su1 = kOne - v0Q16;
            sv0 = u0Q16;
            sv1 = u1Q16;
            break;
        default: // 0 deg
            su0 = u0Q16;
            su1 = u1Q16;
            sv0 = v0Q16;
            sv1 = v1Q16;
            break;
    }

    const uint64_t maxX = static_cast<uint64_t>(sensorW - 1u);
    const uint64_t maxY = static_cast<uint64_t>(sensorH - 1u);
    auto scaleAxis = [](int32_t q16, uint64_t maxVal) -> uint16_t {
        if (q16 <= 0) return 0u;
        if (q16 >= kOne) return static_cast<uint16_t>(maxVal);
        uint64_t v = (static_cast<uint64_t>(q16) * maxVal + (kOne / 2)) / static_cast<uint64_t>(kOne);
        if (v > maxVal) v = maxVal;
        return static_cast<uint16_t>(v);
    };

    KbdDirectRect r;
    r.x0 = scaleAxis(su0, maxX);
    r.y0 = scaleAxis(sv0, maxY);
    r.x1 = scaleAxis(su1, maxX);
    r.y1 = scaleAxis(sv1, maxY);
    if (r.x1 <= r.x0 || r.y1 <= r.y0) return { 0u, 0u, 0u, 0u };
    return r;
}

#ifndef KERNEL
struct NormRect {
    double x0; // [0..1] left
    double y0; // [0..1] top (Quartz / top-down logical coordinates)
    double x1; // [0..1] right
    double y1; // [0..1] bottom
};

inline KbdDirectRect logicalRectToSensorRect(
    const NormRect &normRect,
    int rotationDeg,
    uint16_t sensorW = kSensorWidth,
    uint16_t sensorH = kSensorHeight
) {
    auto toQ16 = [](double v) -> int32_t {
        if (v <= 0.0) return 0;
        if (v >= 1.0) return 65536;
        return static_cast<int32_t>(v * 65536.0 + 0.5);
    };
    return logicalRectQ16ToSensorRect(
        toQ16(normRect.x0), toQ16(normRect.y0),
        toQ16(normRect.x1), toQ16(normRect.y1),
        rotationDeg, sensorW, sensorH
    );
}
#endif

// ============================================================================
// Stuck-Key Watchdog State Machine (shared between kernel worker & host tests)
// ============================================================================
inline void initKbdWatchdog(KbdWatchdogState &st) {
    memset(&st, 0, sizeof(st));
}

inline void kbdWatchdogOnKeyState(
    KbdWatchdogState &st,
    uint8_t mods,
    const uint8_t keys[kKbdMaxKeys],
    uint64_t nowMs
) {
    st.activeMods = mods;
    normalizeKeyArray(keys, kKbdMaxKeys, st.activeKeys);
    st.hasActiveInput = (st.activeMods != 0u) || (st.activeKeys[0] != 0u);
    st.lastStateMs = nowMs;
}

inline void kbdWatchdogOnClear(KbdWatchdogState &st) {
    st.activeMods = 0u;
    memset(st.activeKeys, 0, kKbdMaxKeys);
    st.hasActiveInput = false;
}

inline void kbdWatchdogOnSetRect(KbdWatchdogState &st, const KbdDirectRect &r) {
    st.directRect = isDirectRectEnabled(r) ? r : KbdDirectRect{ 0u, 0u, 0u, 0u };
}

inline bool kbdWatchdogIsTimedOut(
    const KbdWatchdogState &st,
    uint64_t nowMs,
    uint32_t timeoutMs = kKbdWatchdogTimeoutMs
) {
    if (!st.hasActiveInput) return false;
    if (nowMs < st.lastStateMs) return false;
    return (nowMs - st.lastStateMs) >= static_cast<uint64_t>(timeoutMs);
}

inline void kbdWatchdogCommitTimeout(KbdWatchdogState &st) {
    st.activeMods = 0u;
    memset(st.activeKeys, 0, kKbdMaxKeys);
    st.directRect = { 0u, 0u, 0u, 0u };
    st.hasActiveInput = false;
    st.watchdogReleases++;
}

// Returns true if a stuck-key timeout occurred and commits the release state.
// Callers that must guarantee HID delivery before clearing state should use
// kbdWatchdogIsTimedOut() -> send zero report -> kbdWatchdogCommitTimeout().
inline bool kbdWatchdogCheckTimeout(
    KbdWatchdogState &st,
    uint64_t nowMs,
    uint32_t timeoutMs = kKbdWatchdogTimeoutMs
) {
    if (!kbdWatchdogIsTimedOut(st, nowMs, timeoutMs)) return false;
    kbdWatchdogCommitTimeout(st);
    return true;
}

} // namespace baldur_kbd
