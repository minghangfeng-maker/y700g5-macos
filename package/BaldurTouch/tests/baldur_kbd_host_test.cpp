// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit test for BALDUR Virtual Keyboard 6KRO injection protocol,
// 4-way rotation 2D sensor rect inverse mapping (1904x3040 NT36536), and
// 3000 ms stuck-key watchdog state machine.

#include "BaldurKbdProto.h"
#include "BaldurTouchHid.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

using namespace baldur_kbd;

static void testDescriptorLayout() {
    const uint8_t desc[] = { BALDUR_VENDOR_CTRL_KBD_DESC };
    bool foundVendorPage = false;
    bool foundUsage1 = false;
    bool foundRep7 = false;
    bool foundUsage3 = false;
    bool foundCount11 = false;
    bool foundFeature = false;

    for (size_t i = 0; i + 2 < sizeof(desc); ++i) {
        if (desc[i] == 0x06 && desc[i + 1] == 0x00 && desc[i + 2] == 0xff) {
            foundVendorPage = true;
        }
    }
    for (size_t i = 0; i + 1 < sizeof(desc); ++i) {
        if (desc[i] == 0x09 && desc[i + 1] == 0x01) foundUsage1 = true;
        if (desc[i] == 0x85 && desc[i + 1] == kKbdInjectReportId) foundRep7 = true;
        if (desc[i] == 0x09 && desc[i + 1] == 0x03) foundUsage3 = true;
        if (desc[i] == 0x95 && desc[i + 1] == 0x0b) foundCount11 = true;
        if (desc[i] == 0xb1 && desc[i + 1] == 0x02) foundFeature = true;
    }
    assert(foundVendorPage && foundUsage1 && foundRep7 && foundUsage3 && foundCount11 && foundFeature);
    assert(desc[sizeof(desc) - 1] == 0xc0);
}

static void testConstantsMatchPanelAndIds() {
    assert(kKbdVendorId == 0x0627u && kKbdProductId == 0x0001u);
    assert(kCtrlVendorId == 0x1af4u && kCtrlProductId == 0x544bu);
    assert(kTouchVendorId == baldurtouch::kScreenVendorId);
    assert(kTouchProductId == baldurtouch::kScreenProductId);
    assert(kCtrlProductId != baldurtouch::kScreenProductId);
    assert(kCtrlProductId != baldurtouch::kProductId);
    assert(kSensorWidth == static_cast<uint16_t>(baldurtouch::kPanelWidth));
    assert(kSensorHeight == static_cast<uint16_t>(baldurtouch::kPanelHeight));
    assert(kSensorMaxX == 1903u && kSensorMaxY == 3039u);
}

static void testEncodeDecodeRoundTripAndChecksumRejection() {
    // 1. SetKeyState 6KRO round-trip
    uint8_t pkt[kKbdInjectReportLen] = {};
    const uint8_t keys6[6] = { 0x04, 0x05, 0x06, 0x07, 0x08, 0x09 }; // a b c d e f
    encodeKbdSetKeyState(kModLShift | kModLCmd, keys6, 6, pkt);
    assert(pkt[0] == kKbdInjectReportId);
    assert(pkt[1] == ((kKbdInjectVersion << 4) | kKbdOpSetKeyState));

    KbdInjectDecoded dec = {};
    assert(decodeKbdInjectReport(pkt, dec));
    assert(dec.version == kKbdInjectVersion);
    assert(dec.op == kKbdOpSetKeyState);
    assert(dec.mods == (kModLShift | kModLCmd));
    for (uint32_t i = 0; i < 6; ++i) assert(dec.keys[i] == keys6[i]);

    // Generic encoder round-trip
    uint8_t pkt2[kKbdInjectReportLen] = {};
    assert(encodeKbdInjectReport(dec, pkt2));
    assert(memcmp(pkt, pkt2, kKbdInjectReportLen) == 0);

    // Corrupted checksum MUST be rejected
    pkt[11] ^= 0x01u;
    assert(!decodeKbdInjectReport(pkt, dec));
    pkt[11] ^= 0x01u;

    // Corrupted payload byte MUST be rejected
    pkt[4] ^= 0x04u;
    assert(!decodeKbdInjectReport(pkt, dec));
    pkt[4] ^= 0x04u;

    // Wrong report ID MUST be rejected
    pkt[0] = 0x06u;
    pkt[11] = computeKbdChecksum(pkt);
    assert(!decodeKbdInjectReport(pkt, dec));

    // Wrong version MUST be rejected
    pkt[0] = kKbdInjectReportId;
    pkt[1] = static_cast<uint8_t>((2u << 4) | kKbdOpSetKeyState);
    pkt[11] = computeKbdChecksum(pkt);
    assert(!decodeKbdInjectReport(pkt, dec));

    // Unknown op MUST be rejected
    pkt[1] = static_cast<uint8_t>((kKbdInjectVersion << 4) | 9u);
    pkt[11] = computeKbdChecksum(pkt);
    assert(!decodeKbdInjectReport(pkt, dec));

    // 2. ConsumerTap round-trip + range check
    encodeKbdConsumerTap(0x029Du, pkt); // AC Next Keyboard Layout / Globe
    assert(decodeKbdInjectReport(pkt, dec));
    assert(dec.op == kKbdOpConsumerTap);
    assert(dec.consumerUsage == 0x029Du);
    assert(encodeKbdInjectReport(dec, pkt2));
    assert(memcmp(pkt, pkt2, kKbdInjectReportLen) == 0);

    encodeKbdConsumerTap(0x0000u, pkt); // zero usage rejected
    assert(!decodeKbdInjectReport(pkt, dec));
    encodeKbdConsumerTap(0x0400u, pkt); // > 0x03FF rejected
    assert(!decodeKbdInjectReport(pkt, dec));

    KbdInjectDecoded badCons = {};
    badCons.op = kKbdOpConsumerTap;
    badCons.consumerUsage = 0u;
    assert(!encodeKbdInjectReport(badCons, pkt2));
    badCons.consumerUsage = 0x0400u;
    assert(!encodeKbdInjectReport(badCons, pkt2));

    // 3. ClearAll round-trip
    encodeKbdClearAll(pkt);
    assert(decodeKbdInjectReport(pkt, dec));
    assert(dec.op == kKbdOpClearAll);
    assert(encodeKbdInjectReport(dec, pkt2));
    assert(memcmp(pkt, pkt2, kKbdInjectReportLen) == 0);

    // 4. SetDirectRect round-trip + secondary flag + disabled + out-of-bounds rejection
    KbdDirectRect r = { 0u, 1975u, 1903u, 3039u };
    encodeKbdSetDirectRect(r, kKbdRectFlagSecondary | 0x02u, pkt);
    assert(decodeKbdInjectReport(pkt, dec));
    assert(dec.op == kKbdOpSetDirectRect);
    assert(dec.rect.x0 == 0u && dec.rect.y0 == 1975u && dec.rect.x1 == 1903u && dec.rect.y1 == 3039u);
    assert(dec.rectFlags == (kKbdRectFlagSecondary | 0x02u));
    assert(isDirectRectEnabled(dec.rect));
    assert(directRectContains(dec.rect, 952, 2400));
    assert(!directRectContains(dec.rect, 952, 1974));
    assert(encodeKbdInjectReport(dec, pkt2));
    assert(memcmp(pkt, pkt2, kKbdInjectReportLen) == 0);

    // Disabled rect (x0==x1 && y0==y1) canonicalizes to {0,0,0,0}
    encodeKbdSetDirectRect({ 50u, 50u, 50u, 50u }, 0u, pkt);
    assert(decodeKbdInjectReport(pkt, dec));
    assert(!isDirectRectEnabled(dec.rect));
    assert(dec.rect.x0 == 0 && dec.rect.y0 == 0 && dec.rect.x1 == 0 && dec.rect.y1 == 0);
    assert(!directRectContains(dec.rect, 50, 50));

    // Out-of-bounds x1 >= 1904 or y1 >= 3040 MUST be rejected
    encodeKbdSetDirectRect({ 0u, 1000u, 1904u, 3039u }, 0u, pkt);
    assert(!decodeKbdInjectReport(pkt, dec));
    encodeKbdSetDirectRect({ 0u, 1000u, 1903u, 3040u }, 0u, pkt);
    assert(!decodeKbdInjectReport(pkt, dec));
    // Inverted rect MUST be rejected
    encodeKbdSetDirectRect({ 900u, 1000u, 800u, 2000u }, 0u, pkt);
    assert(!decodeKbdInjectReport(pkt, dec));
    encodeKbdSetDirectRect({ 100u, 2000u, 800u, 1000u }, 0u, pkt);
    assert(!decodeKbdInjectReport(pkt, dec));
}

static void test6KroNormalizationAndIllegalUsageFiltering() {
    // Dedup + filter 0x00, 0x01 (RollOver), 0x02 (POSTFail), 0x03 (ErrorUndefined), 0xE0 (LCtrl), 0xFF
    const uint8_t dirty[10] = { 0x00, 0x01, 0x04, 0x02, 0x04, 0xE0, 0x05, 0x03, 0xFF, 0x4C };
    uint8_t norm[6] = {};
    uint32_t n = normalizeKeyArray(dirty, 10, norm);
    assert(n == 3u);
    assert(norm[0] == 0x04u && norm[1] == 0x05u && norm[2] == 0x4Cu);
    assert(norm[3] == 0u && norm[4] == 0u && norm[5] == 0u);

    // 7 distinct valid keys clamp cleanly to 6KRO
    const uint8_t seven[7] = { 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A };
    n = normalizeKeyArray(seven, 7, norm);
    assert(n == 6u);
    assert(norm[5] == 0x09u);

    // Raw packet containing illegal usage 0x01 (ErrorRollOver) or 0xE1 MUST be rejected by decoder
    uint8_t pkt[kKbdInjectReportLen] = {};
    encodeKbdSetKeyState(0, norm, 6, pkt);
    pkt[3] = 0x01u;
    pkt[11] = computeKbdChecksum(pkt);
    KbdInjectDecoded dec = {};
    assert(!decodeKbdInjectReport(pkt, dec));

    pkt[3] = 0xE1u; // Shift usage belongs in mods bitmask, not keys[]
    pkt[11] = computeKbdChecksum(pkt);
    assert(!decodeKbdInjectReport(pkt, dec));

    // Pack / unpack 6 keys & direct rect round-trip
    uint64_t pk = packKeys6(norm);
    uint8_t unp[6] = {};
    unpackKeys6(pk, unp);
    for (uint32_t i = 0; i < 6; ++i) assert(unp[i] == norm[i]);

    KbdDirectRect r0 = { 123u, 456u, 1800u, 2900u };
    KbdDirectRect r1 = unpackDirectRect(packDirectRect(r0));
    assert(r1.x0 == r0.x0 && r1.y0 == r0.y0 && r1.x1 == r0.x1 && r1.y1 == r0.y1);
}

static void assertNear(uint16_t got, uint16_t expect, uint16_t tol) {
    int diff = static_cast<int>(got) - static_cast<int>(expect);
    if (diff < 0) diff = -diff;
    assert(diff <= static_cast<int>(tol));
}

static void testFourWayRotationDockedAndFloatingRects() {
    // Bottom docked keyboard occupying bottom 35% of logical screen: u=[0..1], v=[0.65..1.0]
    const NormRect docked = { 0.0, 0.65, 1.0, 1.0 };

    // 0 deg (Portrait upright): physical bottom strip x=[0..1903], y=[~1975..3039]
    KbdDirectRect r0 = logicalRectToSensorRect(docked, 0);
    assert(isDirectRectEnabled(r0));
    assert(r0.x0 == 0u && r0.x1 == 1903u);
    assertNear(r0.y0, 1975u, 2u);
    assert(r0.y1 == 3039u);
    assert(directRectContains(r0, 952, 2500));
    assert(!directRectContains(r0, 952, 1000));

    // 90 deg (Landscape): su = v, sv = 1 - u -> x=[~1237..1903], y=[0..3039]
    KbdDirectRect r90 = logicalRectToSensorRect(docked, 90);
    assert(isDirectRectEnabled(r90));
    assertNear(r90.x0, 1237u, 2u);
    assert(r90.x1 == 1903u);
    assert(r90.y0 == 0u && r90.y1 == 3039u);
    assert(directRectContains(r90, 1600, 1520));
    assert(!directRectContains(r90, 200, 1520));

    // 180 deg (Portrait inverted): logical bottom -> physical TOP strip x=[0..1903], y=[0..~1064]
    KbdDirectRect r180 = logicalRectToSensorRect(docked, 180);
    assert(isDirectRectEnabled(r180));
    assert(r180.x0 == 0u && r180.x1 == 1903u);
    assert(r180.y0 == 0u);
    assertNear(r180.y1, 1064u, 2u);
    assert(directRectContains(r180, 952, 500));
    assert(!directRectContains(r180, 952, 2500));

    // 270 deg (Landscape): su = 1 - v, sv = u -> x=[0..~666], y=[0..3039]
    KbdDirectRect r270 = logicalRectToSensorRect(docked, 270);
    assert(isDirectRectEnabled(r270));
    assert(r270.x0 == 0u);
    assertNear(r270.x1, 666u, 2u);
    assert(r270.y0 == 0u && r270.y1 == 3039u);
    assert(directRectContains(r270, 300, 1520));
    assert(!directRectContains(r270, 1600, 1520));

    // Floating mini keyboard placed in logical bottom-right quadrant: u=[0.60..0.95], v=[0.60..0.90]
    const NormRect floating = { 0.60, 0.60, 0.95, 0.90 };
    KbdDirectRect f0 = logicalRectToSensorRect(floating, 0);
    assertNear(f0.x0, 1142u, 2u); assertNear(f0.x1, 1808u, 2u);
    assertNear(f0.y0, 1823u, 2u); assertNear(f0.y1, 2735u, 2u);

    // Under 90 deg (su = v, sv = 1 - u): su=[0.60..0.90], sv=[0.05..0.40]
    KbdDirectRect f90 = logicalRectToSensorRect(floating, 90);
    assertNear(f90.x0, 1142u, 2u); assertNear(f90.x1, 1713u, 2u);
    assertNear(f90.y0, 152u, 2u);  assertNear(f90.y1, 1216u, 2u);

    // Under 180 deg: su=[0.05..0.40], sv=[0.10..0.40]
    KbdDirectRect f180 = logicalRectToSensorRect(floating, 180);
    assertNear(f180.x0, 95u, 2u);  assertNear(f180.x1, 761u, 2u);
    assertNear(f180.y0, 304u, 2u); assertNear(f180.y1, 1216u, 2u);

    // Under 270 deg (also test negative -90 deg normalization; su = 1 - v, sv = u): su=[0.10..0.40], sv=[0.60..0.95]
    KbdDirectRect f270 = logicalRectToSensorRect(floating, -90);
    assertNear(f270.x0, 190u, 2u);  assertNear(f270.x1, 761u, 2u);
    assertNear(f270.y0, 1823u, 2u); assertNear(f270.y1, 2887u, 2u);

    // Cross-verify exact inverse against baldurtouch::rotateTouchPoint for all 4 rotations!
    const int rots[4] = { 0, 90, 180, 270 };
    for (int ri = 0; ri < 4; ++ri) {
        const int deg = rots[ri];
        const KbdDirectRect sr = logicalRectToSensorRect(floating, deg);
        assert(isDirectRectEnabled(sr));
        // Center of sensor rect MUST map back into the logical floating rect!
        const int32_t midPx = static_cast<int32_t>((sr.x0 + sr.x1) / 2u);
        const int32_t midPy = static_cast<int32_t>((sr.y0 + sr.y1) / 2u);
        const baldurtouch::LogicalPoint lp = baldurtouch::rotateTouchPoint(static_cast<uint32_t>(deg), midPx, midPy);
        const double lu = static_cast<double>(lp.x) / static_cast<double>(lp.width - 1);
        const double lv = static_cast<double>(lp.y) / static_cast<double>(lp.height - 1);
        assert(lu >= 0.76 && lu <= 0.79); // midpoint of [0.60..0.95] = 0.775
        assert(lv >= 0.73 && lv <= 0.77); // midpoint of [0.60..0.90] = 0.750
    }

    // Out-of-bounds clamping (floating dragged slightly past screen edge)
    const NormRect overshoot = { -0.2, 0.8, 0.4, 1.3 };
    KbdDirectRect fc = logicalRectToSensorRect(overshoot, 0);
    assert(fc.x0 == 0u && fc.y1 == 3039u);
    assert(isDirectRectEnabled(fc));

    // Degenerate / empty rect returns disabled {0,0,0,0}
    KbdDirectRect empty = logicalRectToSensorRect({ 0.5, 0.5, 0.5, 0.8 }, 0);
    assert(!isDirectRectEnabled(empty));
}

static void testStuckKeyWatchdogStateMachine() {
    KbdWatchdogState wd;
    initKbdWatchdog(wd);

    // Set active direct rect, no keys held -> watchdog MUST NOT trigger
    KbdDirectRect kbRect = { 0u, 1975u, 1903u, 3039u };
    kbdWatchdogOnSetRect(wd, kbRect);
    assert(isDirectRectEnabled(wd.directRect));
    assert(!kbdWatchdogCheckTimeout(wd, 10000));
    assert(isDirectRectEnabled(wd.directRect));
    assert(wd.watchdogReleases == 0u);

    // Press Shift + 'a' at t=1000 ms
    const uint8_t kA[6] = { 0x04u, 0, 0, 0, 0, 0 };
    kbdWatchdogOnKeyState(wd, kModLShift, kA, 1000);
    assert(wd.hasActiveInput);
    assert(wd.activeMods == kModLShift && wd.activeKeys[0] == 0x04u);

    // At t=3999 ms (2999 ms elapsed) -> still held, no timeout
    assert(!kbdWatchdogCheckTimeout(wd, 3999));
    assert(wd.hasActiveInput);

    // Heartbeat renewal at t=3999 ms extends window another 3000 ms
    kbdWatchdogOnKeyState(wd, kModLShift, kA, 3999);
    assert(!kbdWatchdogCheckTimeout(wd, 6998));

    // App crashes -> no heartbeat -> at t=6999 ms (3000 ms since renewal) watchdog fires!
    assert(kbdWatchdogCheckTimeout(wd, 6999));
    assert(!wd.hasActiveInput);
    assert(wd.activeMods == 0u && wd.activeKeys[0] == 0u);
    assert(!isDirectRectEnabled(wd.directRect));
    assert(wd.watchdogReleases == 1u);

    // Subsequent checks do not double-fire
    assert(!kbdWatchdogCheckTimeout(wd, 20000));
    assert(wd.watchdogReleases == 1u);

    // Normal press + explicit ClearAll -> does NOT wipe directRect or increment watchdogReleases
    kbdWatchdogOnSetRect(wd, kbRect);
    const uint8_t zero[6] = {};
    kbdWatchdogOnKeyState(wd, kModLCmd, zero, 25000); // modifier-only hold ALSO guarded!
    assert(wd.hasActiveInput);
    kbdWatchdogOnClear(wd);
    assert(!wd.hasActiveInput);
    assert(isDirectRectEnabled(wd.directRect));
    assert(!kbdWatchdogCheckTimeout(wd, 35000));
    assert(wd.watchdogReleases == 1u);

    // Modifier-only stuck key (e.g. stuck Cmd) MUST also be released by watchdog!
    kbdWatchdogOnKeyState(wd, kModLCmd, zero, 40000);
    assert(kbdWatchdogCheckTimeout(wd, 43000));
    assert(wd.activeMods == 0u && !isDirectRectEnabled(wd.directRect));
    assert(wd.watchdogReleases == 2u);
}

static void testHidInputReportEncoders() {
    // 1. 6KRO keyboard report with valid keys + modifiers
    uint8_t kbdRep[kKbdReportLen] = {};
    const uint8_t keys6[kKbdMaxKeys] = { 0x04u, 0x05u, 0x06u, 0x07u, 0x08u, 0x09u };
    encodeHidKeyboardReport6(kModLShift | kModLCmd, keys6, kbdRep);
    assert(kbdRep[0] == kKbdReportId);
    assert(kbdRep[1] == (kModLShift | kModLCmd));
    assert(kbdRep[2] == 0u);
    for (uint32_t i = 0; i < kKbdMaxKeys; ++i) {
        assert(kbdRep[3 + i] == keys6[i]);
    }

    // 2. Null key pointer emits clean all-zero key array (no narrowing or crash)
    memset(kbdRep, 0xAA, sizeof(kbdRep));
    encodeHidKeyboardReport6(0u, nullptr, kbdRep);
    assert(kbdRep[0] == kKbdReportId);
    assert(kbdRep[1] == 0u && kbdRep[2] == 0u);
    for (uint32_t i = 0; i < kKbdMaxKeys; ++i) {
        assert(kbdRep[3 + i] == 0u);
    }

    // 3. Dirty key array (illegal usages + duplicates) is normalized & tightly packed
    const uint8_t dirty[kKbdMaxKeys] = { 0x01u, 0x04u, 0xE1u, 0x04u, 0x05u, 0xFFu };
    encodeHidKeyboardReport6(kModLCtrl, dirty, kbdRep);
    assert(kbdRep[0] == kKbdReportId);
    assert(kbdRep[1] == kModLCtrl);
    assert(kbdRep[2] == 0u);
    assert(kbdRep[3] == 0x04u && kbdRep[4] == 0x05u);
    assert(kbdRep[5] == 0u && kbdRep[6] == 0u && kbdRep[7] == 0u && kbdRep[8] == 0u);

    // 4. Consumer control report encoding (Globe 0x029D, release 0x0000, max 0x03FF)
    uint8_t consRep[kConsumerReportLen] = {};
    encodeHidConsumerReport(0x029Du, consRep);
    assert(consRep[0] == kConsumerReportId);
    assert(consRep[1] == 0x9Du && consRep[2] == 0x02u);

    encodeHidConsumerReport(0x0000u, consRep);
    assert(consRep[0] == kConsumerReportId);
    assert(consRep[1] == 0x00u && consRep[2] == 0x00u);

    encodeHidConsumerReport(kMaxConsumerUsage, consRep);
    assert(consRep[0] == kConsumerReportId);
    assert(consRep[1] == 0xFFu && consRep[2] == 0x03u);
}

static void testTwoPhaseWatchdogFaultInjectionRetry() {
    KbdWatchdogState wd;
    initKbdWatchdog(wd);
    const KbdDirectRect kbRect = { 0u, 1975u, 1903u, 3039u };
    kbdWatchdogOnSetRect(wd, kbRect);

    const uint8_t kA[kKbdMaxKeys] = { 0x04u, 0u, 0u, 0u, 0u, 0u };
    kbdWatchdogOnKeyState(wd, kModLShift, kA, 1000u);
    assert(!kbdWatchdogIsTimedOut(wd, 3999u));

    // At t=4000 ms, watchdog detects timeout; simulate handleReport() FAILURE!
    // Caller MUST NOT commit timeout when sendKeyReport6 fails -> state stays active for 50 ms retry.
    bool releaseRetryPending = false;
    bool injectFail = true;
    auto tryWatchdogRelease = [&](uint64_t nowMs) -> bool {
        if (!kbdWatchdogIsTimedOut(wd, nowMs)) return false;
        uint8_t rep[kKbdReportLen] = {};
        encodeHidKeyboardReport6(0u, nullptr, rep);
        assert(rep[0] == kKbdReportId && rep[1] == 0u && rep[3] == 0u);
        if (injectFail) {
            releaseRetryPending = true;
            return false;
        }
        kbdWatchdogCommitTimeout(wd);
        releaseRetryPending = false;
        return true;
    };

    assert(!tryWatchdogRelease(4000u));
    assert(releaseRetryPending);
    assert(wd.hasActiveInput);
    assert(wd.watchdogReleases == 0u);
    assert(isDirectRectEnabled(wd.directRect));
    assert(kbdWatchdogIsTimedOut(wd, 4050u));

    // 50 ms later, handleReport() recovers -> watchdog commits release cleanly!
    injectFail = false;
    assert(tryWatchdogRelease(4050u));
    assert(!releaseRetryPending);
    assert(!wd.hasActiveInput);
    assert(wd.activeMods == 0u && wd.activeKeys[0] == 0u);
    assert(!isDirectRectEnabled(wd.directRect));
    assert(wd.watchdogReleases == 1u);
    assert(!kbdWatchdogIsTimedOut(wd, 5000u));
}

int main() {
    testDescriptorLayout();
    testConstantsMatchPanelAndIds();
    testEncodeDecodeRoundTripAndChecksumRejection();
    test6KroNormalizationAndIllegalUsageFiltering();
    testFourWayRotationDockedAndFloatingRects();
    testStuckKeyWatchdogStateMachine();
    testHidInputReportEncoders();
    testTwoPhaseWatchdogFaultInjectionRetry();
    printf("PASS: baldur_kbd_host_test (8/8 suites: ReportID7 desc, panel/ID contract, codec+csum, 6KRO norm/filter, 4-way 2D rect + rotateTouchPoint inverse, 3000ms watchdog, HID report encoders, fault-injected release retry)\n");
    return 0;
}
