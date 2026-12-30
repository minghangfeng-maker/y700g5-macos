// SPDX-License-Identifier: BSD-2-Clause-Patent
// Real-Source Swift Automated Unit Test for BaldurKeyboardEngine.swift.
// Compiles production userland/BaldurKeyboard/Keyboard/BaldurKeyboardEngine.swift directly!

import CoreGraphics
import Foundation

func check(_ cond: Bool, _ msg: String, file: StaticString = #file, line: UInt = #line) {
    if !cond {
        fputs("FAIL [\(file):\(line)]: \(msg)\n", stderr)
        exit(1)
    }
}

func buildKeyplane() -> [BaldurEngineKeyRect] {
    var keys: [BaldurEngineKeyRect] = []
    let row1: [(String, String)] = [
        ("q","1"),("w","2"),("e","3"),("r","4"),("t","5"),
        ("y","6"),("u","7"),("i","8"),("o","9"),("p","0")
    ]
    let row2: [(String, String)] = [
        ("a","@"),("s","#"),("d","$"),("f","&"),("g","*"),
        ("h","("),("j",")"),("k","'"),("l","\"")
    ]
    let row3: [(String, String)] = [
        ("z","%"),("x","-"),("c","+"),("v","="),("b","/"),
        ("n",";"),("m",":"),(",","!"),(".","?")
    ]
    for (i, (ch, fl)) in row1.enumerated() {
        keys.append(BaldurEngineKeyRect(
            id: ch, primaryChar: ch, flickChar: fl, isLetter: true,
            hitFrame: CGRect(x: 3.0 + CGFloat(i) * 66.5, y: 7.0, width: 66.5, height: 64.5)
        ))
    }
    keys.append(BaldurEngineKeyRect(
        id: "backspace", primaryChar: "backspace", isBackspace: true,
        hitFrame: CGRect(x: 668.0, y: 7.0, width: 79.0, height: 64.5)
    ))
    for (i, (ch, fl)) in row2.enumerated() {
        keys.append(BaldurEngineKeyRect(
            id: ch, primaryChar: ch, flickChar: fl, isLetter: true,
            hitFrame: CGRect(x: 29.5 + CGFloat(i) * 66.5, y: 71.5, width: 66.5, height: 64.5)
        ))
    }
    keys.append(BaldurEngineKeyRect(
        id: "return", primaryChar: "\n", isReturn: true,
        hitFrame: CGRect(x: 628.0, y: 71.5, width: 119.0, height: 64.5)
    ))
    keys.append(BaldurEngineKeyRect(
        id: "shift", primaryChar: "shift", isShift: true,
        hitFrame: CGRect(x: 3.0, y: 136.0, width: 66.5, height: 64.5)
    ))
    for (i, (ch, fl)) in row3.enumerated() {
        let isL = ch.first?.isLetter == true
        keys.append(BaldurEngineKeyRect(
            id: ch, primaryChar: ch, flickChar: fl, isLetter: isL,
            hitFrame: CGRect(x: 69.5 + CGFloat(i) * 66.5, y: 136.0, width: 66.5, height: 64.5)
        ))
    }
    keys.append(BaldurEngineKeyRect(
        id: "space", primaryChar: " ", isSpace: true,
        hitFrame: CGRect(x: 210.0, y: 200.5, width: 330.0, height: 64.5)
    ))
    return keys
}

func centerOf(_ id: String, in keys: [BaldurEngineKeyRect]) -> CGPoint {
    guard let k = keys.first(where: { $0.id == id }) else { fatalError("missing key \(id)") }
    return CGPoint(x: k.hitFrame.midX, y: k.hitFrame.midY)
}

func replayOverlapping(_ text: String, keys: [BaldurEngineKeyRect], overlapSec: Double = 0.025, stepSec: Double = 0.055) -> String {
    let sm = BaldurKeyStrokeStateMachine(config: BaldurEngineConfig(enableDynamicHitBias: false))
    sm.config.enableDoubleSpacePeriod = false
    var emitted = ""
    func collect(_ acts: [BaldurEngineAction]) {
        for a in acts {
            switch a {
            case let .emitChar(_, c, _, _): emitted.append(c)
            case .emitSpace: emitted.append(" ")
            default: break
            }
        }
    }
    var t = 1.0
    let chars = Array(text)
    for (idx, ch) in chars.enumerated() {
        let id = (ch == " ") ? "space" : String(ch)
        let pt = centerOf(id, in: keys)
        collect(sm.handleTouchDown(touchID: idx + 1, point: pt, timestamp: t, keys: keys))
        if idx > 0 {
            let prevId = (chars[idx - 1] == " ") ? "space" : String(chars[idx - 1])
            collect(sm.handleTouchUp(touchID: idx, point: centerOf(prevId, in: keys), timestamp: t + overlapSec, keys: keys))
        }
        t += stepSec
    }
    if let last = chars.last {
        let lastId = (last == " ") ? "space" : String(last)
        collect(sm.handleTouchUp(touchID: chars.count, point: centerOf(lastId, in: keys), timestamp: t + overlapSec, keys: keys))
    }
    return emitted
}

func testDynamicHitTestingAndDefaults(_ keys: [BaldurEngineKeyRect]) {
    let defCfg = BaldurEngineConfig()
    check(!defCfg.enableDynamicHitBias, "Default BaldurEngineConfig.enableDynamicHitBias must be false")

    let boundaryER = CGPoint(x: 204.0, y: 36.0)
    let hitOff = BaldurDynamicHitTester.hitTest(point: boundaryER, keys: keys, recentContext: "th", config: defCfg)
    check(hitOff?.id == "r", "With bias OFF, expected 'r', got \(hitOff?.id ?? "nil")")

    let onCfg = BaldurEngineConfig(enableDynamicHitBias: true)
    let hitAfterTH = BaldurDynamicHitTester.hitTest(point: boundaryER, keys: keys, recentContext: "th", config: onCfg)
    check(hitAfterTH?.id == "e", "With bias ON, expected 'e' after 'th', got \(hitAfterTH?.id ?? "nil")")

    let clearR = BaldurDynamicHitTester.hitTest(point: centerOf("r", in: keys), keys: keys, recentContext: "th", config: onCfg)
    check(clearR?.id == "r", "Interior tap on 'r' must never be hijacked")

    let boundaryYU = CGPoint(x: 400.5, y: 36.0)
    let hitAfterQ = BaldurDynamicHitTester.hitTest(point: boundaryYU, keys: keys, recentContext: "q", config: onCfg)
    check(hitAfterQ?.id == "u", "With bias ON, expected 'u' after 'q', got \(hitAfterQ?.id ?? "nil")")
}

func testRolloverFastTwoThumbTyping(_ keys: [BaldurEngineKeyRect]) {
    let phrases = [
        "hello",
        "the cat",
        "the quick brown fox",
        "hello world",
        "nihaoshijie",
        "zhongguo",
        "jintiantianqizhenhao",
        "a b c d e f",
        "apple ipad macos",
        "keyboard input test",
    ]
    for p in phrases {
        let got = replayOverlapping(p, keys: keys, overlapSec: 0.030, stepSec: 0.048)
        check(got == p, "Rollover expected '\(p)', got '\(got)'")
    }

    let sm = BaldurKeyStrokeStateMachine()
    var out = ""
    func add(_ acts: [BaldurEngineAction]) {
        for a in acts { if case let .emitChar(_, c, _, _) = a { out.append(c) } }
    }
    add(sm.handleTouchDown(touchID: 1, point: centerOf("t", in: keys), timestamp: 1.00, keys: keys))
    add(sm.handleTouchDown(touchID: 2, point: centerOf("h", in: keys), timestamp: 1.02, keys: keys))
    add(sm.handleTouchDown(touchID: 3, point: centerOf("e", in: keys), timestamp: 1.04, keys: keys))
    add(sm.handleTouchUp(touchID: 1, point: centerOf("t", in: keys), timestamp: 1.06, keys: keys))
    add(sm.handleTouchUp(touchID: 3, point: centerOf("e", in: keys), timestamp: 1.07, keys: keys))
    add(sm.handleTouchUp(touchID: 2, point: centerOf("h", in: keys), timestamp: 1.08, keys: keys))
    check(out == "the", "3-finger rollover expected 'the', got '\(out)'")
}

func testHidStateComposerZeroOverwrite() {
    var comp = BaldurHidStateComposer()
    comp.setHeld(mods: 0x08, keys: [0x04])
    check(comp.effectiveReport() == BaldurHidReport(mods: 0x08, keys: [0x04]), "Held report mismatch")
    comp.beginPulse(mods: 0x00, usage: 0x2C)
    let during = comp.effectiveReport()
    check(during.mods == 0x08 && during.keys == [0x04, 0x2C], "Pulse overwrote held keys: \(during)")
    comp.endPulse()
    check(comp.effectiveReport() == BaldurHidReport(mods: 0x08, keys: [0x04]), "Post-pulse mismatch")
    comp.clearAll()
    check(comp.effectiveReport() == .empty, "ClearAll mismatch")
}

func testChineseTerminalPasswordGuards(_ keys: [BaldurEngineKeyRect]) {
    let aPt = centerOf("a", in: keys)
    let spPt = centerOf("space", in: keys)
    let retPt = centerOf("return", in: keys)
    let bsPt = centerOf("backspace", in: keys)

    for (label, setup) in [
        ("Chinese", { (sm: BaldurKeyStrokeStateMachine) in sm.isChineseActive = true }),
        ("Terminal", { (sm: BaldurKeyStrokeStateMachine) in sm.isTerminalOrCode = true }),
        ("Password", { (sm: BaldurKeyStrokeStateMachine) in sm.isPasswordField = true }),
    ] {
        let sm = BaldurKeyStrokeStateMachine()
        setup(sm)
        _ = sm.handleTouchDown(touchID: 1, point: aPt, timestamp: 1.0, keys: keys)
        _ = sm.handleTouchUp(touchID: 1, point: aPt, timestamp: 1.05, keys: keys)
        _ = sm.handleTouchDown(touchID: 2, point: spPt, timestamp: 1.12, keys: keys)
        _ = sm.handleTouchUp(touchID: 2, point: spPt, timestamp: 1.16, keys: keys)
        _ = sm.handleTouchDown(touchID: 3, point: spPt, timestamp: 1.24, keys: keys)
        let sp2 = sm.handleTouchUp(touchID: 3, point: spPt, timestamp: 1.28, keys: keys)
        check(!sp2.contains(.emitDoubleSpacePeriod), "\(label): double-space must NOT emit period!")
        check(sp2 == [.emitSpace], "\(label): second space must emit .emitSpace")

        _ = sm.handleTouchDown(touchID: 4, point: retPt, timestamp: 1.40, keys: keys)
        let rActs = sm.handleTouchUp(touchID: 4, point: retPt, timestamp: 1.44, keys: keys)
        check(!rActs.contains(.requestAutoCapitalize(true)), "\(label): return must NOT arm auto-cap!")
    }

    let sm = BaldurKeyStrokeStateMachine()
    for (i, ch) in ["h", "e", "l", "x"].enumerated() {
        _ = sm.handleTouchDown(touchID: i + 1, point: centerOf(ch, in: keys), timestamp: Double(i) * 0.1, keys: keys)
        _ = sm.handleTouchUp(touchID: i + 1, point: centerOf(ch, in: keys), timestamp: Double(i) * 0.1 + 0.04, keys: keys)
    }
    check(sm.typedBuffer == "helx", "Expected buffer 'helx'")
    _ = sm.handleTouchDown(touchID: 9, point: bsPt, timestamp: 0.5, keys: keys)
    _ = sm.handleTouchUp(touchID: 9, point: bsPt, timestamp: 0.54, keys: keys)
    check(sm.typedBuffer == "hel", "Backspace must sync typedBuffer to 'hel', got '\(sm.typedBuffer)'")
    sm.replaceTrailingContext(deleteCount: 3, replacement: "hello ")
    check(sm.typedBuffer == "hello ", "replaceTrailingContext mismatch: '\(sm.typedBuffer)'")
    sm.clearContext()
    check(sm.typedBuffer.isEmpty, "clearContext must empty buffer")
}

func testKeyFlickSwipeDeleteAndModifiers(_ keys: [BaldurEngineKeyRect]) {
    let sm = BaldurKeyStrokeStateMachine()
    let qPt = centerOf("q", in: keys)
    let a0 = sm.handleTouchDown(touchID: 10, point: qPt, timestamp: 1.0, keys: keys)
    check(a0.isEmpty, "Touch down must wait before commit")
    let a1 = sm.handleTouchMove(touchID: 10, point: CGPoint(x: qPt.x + 4, y: qPt.y + 18), timestamp: 1.08, keys: keys)
    check(a1 == [.emitChar(keyID: "q", char: "1", isFlick: true, uppercase: false)], "Expected flick '1', got \(a1)")
    let a2 = sm.handleTouchUp(touchID: 10, point: CGPoint(x: qPt.x + 4, y: qPt.y + 20), timestamp: 1.11, keys: keys)
    check(a2.isEmpty, "Already committed flick must not double-emit on up")

    _ = sm.handleTouchDown(touchID: 12, point: qPt, timestamp: 2.0, keys: keys)
    let cancelActs = sm.handleTouchUp(touchID: 12, point: CGPoint(x: qPt.x, y: qPt.y - 110), timestamp: 2.1, keys: keys)
    check(cancelActs.isEmpty, "Slide-off cancel must emit nothing, got \(cancelActs)")

    let bsPt = centerOf("backspace", in: keys)
    sm.setExternalContext("hello world ")
    _ = sm.handleTouchDown(touchID: 15, point: bsPt, timestamp: 3.0, keys: keys)
    let sw1 = sm.handleTouchMove(touchID: 15, point: CGPoint(x: bsPt.x - 36, y: bsPt.y), timestamp: 3.08, keys: keys)
    check(sw1 == [.emitBackspace(wordLevel: true)], "Backspace left-swipe must emit word-level delete, got \(sw1)")
    _ = sm.handleTouchUp(touchID: 15, point: CGPoint(x: bsPt.x - 36, y: bsPt.y), timestamp: 3.12, keys: keys)

    var mt = BaldurModifierTracker()
    check(mt.toggleTap(bit: 0x08, timestamp: 1.0) == .oneShot, "1st tap -> oneShot")
    check(mt.toggleTap(bit: 0x08, timestamp: 1.2) == .locked, "2nd tap within 360ms -> locked")
    check(mt.toggleTap(bit: 0x08, timestamp: 2.0) == .off, "3rd tap -> off")
    _ = mt.toggleTap(bit: 0x02, timestamp: 3.0)
    check(mt.consumeOneShots() && mt.state(for: 0x02) == .off, "consumeOneShots must clear oneShot")
}

func testErgonomicsDoubleSpaceAutoCapAndWordBackspace(_ keys: [BaldurEngineKeyRect]) {
    let sm = BaldurKeyStrokeStateMachine()
    let aPt = centerOf("a", in: keys)
    let spPt = centerOf("space", in: keys)
    let bsPt = centerOf("backspace", in: keys)

    _ = sm.handleTouchDown(touchID: 1, point: aPt, timestamp: 1.0, keys: keys)
    _ = sm.handleTouchUp(touchID: 1, point: aPt, timestamp: 1.05, keys: keys)
    _ = sm.handleTouchDown(touchID: 2, point: spPt, timestamp: 1.12, keys: keys)
    check(sm.handleTouchUp(touchID: 2, point: spPt, timestamp: 1.16, keys: keys) == [.emitSpace], "First space")
    _ = sm.handleTouchDown(touchID: 3, point: spPt, timestamp: 1.28, keys: keys)
    let sp2 = sm.handleTouchUp(touchID: 3, point: spPt, timestamp: 1.32, keys: keys)
    check(sp2.contains(.emitDoubleSpacePeriod) && sp2.contains(.requestAutoCapitalize(true)), "Double-space period")

    _ = sm.handleTouchDown(touchID: 4, point: aPt, timestamp: 1.50, keys: keys)
    let capA = sm.handleTouchUp(touchID: 4, point: aPt, timestamp: 1.55, keys: keys)
    check(capA.contains(.emitChar(keyID: "a", char: "A", isFlick: false, uppercase: true)), "Auto-cap A")
    check(capA.contains(.requestAutoCapitalize(false)), "Auto-cap disarm")

    sm.setLayerIsNonLetters(true)
    _ = sm.handleTouchDown(touchID: 5, point: spPt, timestamp: 2.0, keys: keys)
    check(sm.handleTouchUp(touchID: 5, point: spPt, timestamp: 2.05, keys: keys).contains(.requestReturnToLettersLayer), "123->ABC")

    _ = sm.handleTouchDown(touchID: 6, point: bsPt, timestamp: 3.0, keys: keys)
    check(sm.handleBackspaceRepeatTick(timestamp: 3.5) == .emitBackspace(wordLevel: false), "0.5s char BS")
    check(sm.handleBackspaceRepeatTick(timestamp: 4.3) == .emitBackspace(wordLevel: true), "1.3s word BS")
}

func testFloatingKeyboardQuadrantAvoidance() {
    let screen = CGRect(x: 0, y: 0, width: 672, height: 980)
    let floatSize = CGSize(width: 340, height: 258)

    let brFocus = CGRect(x: 450, y: 40, width: 200, height: 100)
    let flOrigin = BaldurViewportAvoidancePlanner.planFloatingOrigin(focusedFrame: brFocus, floatingSize: floatSize, visibleScreenFrame: screen)
    let flRect = CGRect(origin: flOrigin, size: floatSize)
    check(!flRect.intersects(brFocus), "Floating keyboard must avoid bottom-right focus, got \(flRect)")

    let emptyOrigin = BaldurViewportAvoidancePlanner.planFloatingOrigin(focusedFrame: .zero, floatingSize: floatSize, visibleScreenFrame: screen)
    check(emptyOrigin.x > screen.midX - 50 && emptyOrigin.y <= 20, "Empty focus should prefer bottom-right, got \(emptyOrigin)")
}

func testWCAGContrastAndThreeTiers() {
    let extremeBackdrops: [(String, BaldurRGBA)] = [
        ("white", BaldurRGBA(1, 1, 1)),
        ("black", BaldurRGBA(0, 0, 0)),
        ("green", BaldurRGBA(0, 0.72, 0.25)),
        ("pink",  BaldurRGBA(1, 0.15, 0.45)),
        ("blue",  BaldurRGBA(0.05, 0.35, 1.0)),
    ]
    for isDark in [true, false] {
        for isFloating in [true, false] {
            let pal = BaldurKeyboardPalette.resolve(isDark: isDark, isFloating: isFloating)
            for (bName, wall) in extremeBackdrops {
                let plate = pal.backdropTint.over(wall)
                let stdBg = pal.standardKeyBg.over(plate)
                let fnBg  = pal.functionKeyBg.over(plate)
                let accBg = pal.accentKeyBg.over(plate)
                let cStd = BaldurRGBA.contrastRatio(pal.primaryFg, stdBg)
                let cFn  = BaldurRGBA.contrastRatio(pal.primaryFg, fnBg)
                let cAcc = BaldurRGBA.contrastRatio(pal.accentFg, accBg)
                let tag = "dark=\(isDark) float=\(isFloating) over \(bName)"
                check(cStd >= 4.5, "\(tag) standard key contrast \(cStd) < 4.5")
                check(cFn  >= 4.5, "\(tag) function key contrast \(cFn) < 4.5")
                check(cAcc >= 4.5, "\(tag) accent key contrast \(cAcc) < 4.5")
                let tierDiff = abs(stdBg.relativeLuminance - fnBg.relativeLuminance)
                check(tierDiff >= 0.04, "\(tag) std/fn luminance separation too small: \(tierDiff)")
            }
        }
    }
}

func testVariantsAndDoubleTapHelpers() {
    let eVars = BaldurIPadOSVariants.variants(for: "e")
    check(eVars.contains("é") && eVars.contains("è") && eVars.contains("ê"), "Missing 'e' accents")
    let dotVars = BaldurIPadOSVariants.variants(for: ".")
    check(dotVars.contains("…") && dotVars.contains(".com"), "Missing '.' variants")

    var det = BaldurDoubleTapDetector()
    check(!det.recordMouseDown(timestamp: 1.0, location: CGPoint(x: 100, y: 100), clickCount: 1), "1st tap")
    check(det.recordMouseDown(timestamp: 1.2, location: CGPoint(x: 112, y: 105), clickCount: 1), "2nd tap within threshold")
    check(!det.recordMouseDown(timestamp: 1.3, location: CGPoint(x: 112, y: 105), clickCount: 1), "Reset after match")

    let appKitRect = baldurQuartzToAppKitRect(CGRect(x: 50, y: 100, width: 200, height: 40), primaryScreenMaxY: 1000)
    check(appKitRect == CGRect(x: 50, y: 860, width: 200, height: 40), "Quartz->AppKit conversion mismatch: \(appKitRect)")
    check(baldurPointMatchesFocusedInput(clickPoint: CGPoint(x: 60, y: 870), focusedFrame: appKitRect, tolerance: 20), "Point inside rect")
    check(!baldurPointMatchesFocusedInput(clickPoint: CGPoint(x: 60, y: 100), focusedFrame: appKitRect, tolerance: 20), "Point outside rect")
    check(!baldurPointMatchesFocusedInput(clickPoint: CGPoint(x: 60, y: 870), focusedFrame: .zero, tolerance: 20), "Empty rect must not match")
}

func testStickyShiftOnPunctuationAndPasswordIsolation(_ keys: [BaldurEngineKeyRect]) {
    // 1. Sticky Shift MUST apply to all shiftable punctuation keys, not only letters!
    var punctKeys = keys
    let extraPunct: [(String, String, String)] = [
        ("slash", "/", "?"),
        ("semi", ";", ":"),
        ("quote", "'", "\""),
        ("lbr", "[", "{"),
        ("rbr", "]", "}"),
        ("minus", "-", "_"),
        ("equal", "=", "+"),
    ]
    for (idx, (kid, ch, _)) in extraPunct.enumerated() {
        punctKeys.append(BaldurEngineKeyRect(
            id: kid, primaryChar: ch, flickChar: nil, isLetter: false, isCharacter: true,
            hitFrame: CGRect(x: 10.0 + CGFloat(idx) * 60.0, y: 300.0, width: 55.0, height: 50.0)
        ))
    }

    let shiftCases: [(id: String, expected: String)] = [
        (",", "<"),
        (".", ">"),
        ("slash", "?"),
        ("semi", ":"),
        ("quote", "\""),
        ("lbr", "{"),
        ("rbr", "}"),
        ("minus", "_"),
        ("equal", "+"),
    ]
    let sm = BaldurKeyStrokeStateMachine()
    for (i, c) in shiftCases.enumerated() {
        sm.shiftEngaged = true
        let pt = centerOf(c.id, in: punctKeys)
        let t = 1.0 + Double(i) * 0.2
        _ = sm.handleTouchDown(touchID: 100 + i, point: pt, timestamp: t, keys: punctKeys)
        let acts = sm.handleTouchUp(touchID: 100 + i, point: pt, timestamp: t + 0.04, keys: punctKeys)
        check(
            acts.contains(.emitChar(keyID: c.id, char: c.expected, isFlick: false, uppercase: true)),
            "Sticky Shift on '\(c.id)' must emit '\(c.expected)' with uppercase=true, got \(acts)"
        )
        check(acts.contains(.requestAutoCapitalize(false)), "Sticky Shift on '\(c.id)' must consume shift")
        check(!sm.shiftEngaged, "shiftEngaged must be cleared after '\(c.id)'")
    }

    // 2. Password context isolation: NEVER buffer password characters, clear on enter/exit!
    let pwSm = BaldurKeyStrokeStateMachine()
    pwSm.setExternalContext("normal")
    check(pwSm.typedBuffer == "normal", "Normal context expected")
    pwSm.isPasswordField = true
    check(pwSm.typedBuffer.isEmpty, "Entering password mode must clear typedBuffer")
    for (i, ch) in ["s", "e", "c", "r", "e", "t"].enumerated() {
        let pt = centerOf(ch, in: keys)
        _ = pwSm.handleTouchDown(touchID: 200 + i, point: pt, timestamp: Double(i) * 0.1, keys: keys)
        _ = pwSm.handleTouchUp(touchID: 200 + i, point: pt, timestamp: Double(i) * 0.1 + 0.04, keys: keys)
    }
    check(pwSm.typedBuffer.isEmpty, "Password mode must NEVER record characters into typedBuffer, got '\(pwSm.typedBuffer)'")
    pwSm.setExternalContext("leaked")
    check(pwSm.typedBuffer.isEmpty, "setExternalContext must be ignored in password mode")
    pwSm.replaceTrailingContext(deleteCount: 0, replacement: "leaked")
    check(pwSm.typedBuffer.isEmpty, "replaceTrailingContext must be ignored in password mode")
    pwSm.isPasswordField = false
    check(pwSm.typedBuffer.isEmpty, "Exiting password mode must leave typedBuffer empty")
}

func testNumberRowFlickAndLayoutHidConsistency() {
    let expectedNumFlicks: [(id: String, flick: String, usage: UInt8)] = [
        ("1", "!", BaldurHidKey.num1),
        ("2", "@", BaldurHidKey.num2),
        ("3", "#", BaldurHidKey.num3),
        ("4", "$", BaldurHidKey.num4),
        ("5", "%", BaldurHidKey.num5),
        ("6", "^", BaldurHidKey.num6),
        ("7", "&", BaldurHidKey.num7),
        ("8", "*", BaldurHidKey.num8),
        ("9", "(", BaldurHidKey.num9),
        ("0", ")", BaldurHidKey.num0),
    ]

    let numRows = BaldurKeyboardLayoutBuilder.mainRows(
        layer: .numbers, isChinese: false, compact: false, isSplit: false, isPortrait: true
    )
    let allNumSpecs = numRows.flatMap { $0 }
    for exp in expectedNumFlicks {
        guard let spec = allNumSpecs.first(where: { $0.id == exp.id }),
              case .character(let usage, let primaryShift, let label, _, let flickLabel, let flickUsage, let flickShift, _) = spec.role else {
            check(false, "Missing number key '\(exp.id)' in numbers layer")
            continue
        }
        check(label == exp.id && usage == exp.usage && !primaryShift, "Number key '\(exp.id)' primary mismatch")
        check(flickLabel == exp.flick, "Number key '\(exp.id)' flickLabel expected '\(exp.flick)', got '\(flickLabel ?? "nil")'")
        check(flickUsage == exp.usage && flickShift == true, "Number key '\(exp.id)' flick HID expected (0x\(String(exp.usage, radix: 16)), shift=true), got (\(String(describing: flickUsage)), shift=\(flickShift))")
    }

    // Verify EVERY flickable key across all English layers has non-nil flickUsage matching its ASCII flickLabel.
    for layer in [BaldurKeyboardLayer.letters, .numbers, .symbols] {
        let rows = BaldurKeyboardLayoutBuilder.mainRows(
            layer: layer, isChinese: false, compact: false, isSplit: false, isPortrait: false, landscapeStyle: .pro
        )
        for spec in rows.flatMap({ $0 }) {
            if case .character(_, _, _, _, let flickLabel?, let flickUsage, let flickShift, _) = spec.role {
                check(flickUsage != nil, "Layer \(layer) key '\(spec.id)' has flickLabel '\(flickLabel)' but nil flickUsage")
                if flickLabel.count == 1, let ch = flickLabel.first, let expectedHid = BaldurKeyboardLayoutBuilder.asciiToHidKey(ch) {
                    let expectedShift = (expectedHid.mods & BaldurHidMod.shift) != 0
                    check(
                        flickUsage == expectedHid.usage && flickShift == expectedShift,
                        "Layer \(layer) key '\(spec.id)' flick '\(flickLabel)' HID mismatch: got (\(String(describing: flickUsage)), shift=\(flickShift)), expected (\(expectedHid.usage), shift=\(expectedShift))"
                    )
                }
            }
        }
    }

    // Verify ASCII-to-HID helper used for zero-TCC predictive replacements & quick items.
    guard let comSeq = BaldurKeyboardLayoutBuilder.asciiStringToHidSequence(".com") else {
        check(false, "Expected '.com' to convert to HID sequence")
        return
    }
    check(comSeq.count == 4, "Expected 4 HID events for '.com'")
    check(comSeq[0].mods == 0 && comSeq[0].usage == BaldurHidKey.period, "'.' HID mismatch")
    check(comSeq[1].mods == 0 && comSeq[1].usage == BaldurHidKey.c, "'c' HID mismatch")
    check(BaldurKeyboardLayoutBuilder.asciiStringToHidSequence("café") == nil, "Non-ASCII string must return nil")
    check(BaldurKeyboardLayoutBuilder.asciiStringToHidSequence("中文") == nil, "Chinese string must return nil")
}

@main
struct KbdEngineSwiftTestMain {
    static func main() {
        let keys = buildKeyplane()
        testDynamicHitTestingAndDefaults(keys)
        testRolloverFastTwoThumbTyping(keys)
        testHidStateComposerZeroOverwrite()
        testChineseTerminalPasswordGuards(keys)
        testKeyFlickSwipeDeleteAndModifiers(keys)
        testErgonomicsDoubleSpaceAutoCapAndWordBackspace(keys)
        testFloatingKeyboardQuadrantAvoidance()
        testWCAGContrastAndThreeTiers()
        testVariantsAndDoubleTapHelpers()
        testStickyShiftOnPunctuationAndPasswordIsolation(keys)
        testNumberRowFlickAndLayoutHidConsistency()
        print("PASS: baldur_kbd_swift_test (11/11 suites 100% GREEN)")
    }
}
