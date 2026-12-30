// SPDX-License-Identifier: BSD-2-Clause-Patent
// Apple HI-Aligned 4-Row Virtual Keyboard Layout Builder for BALDUR (8.8" TB323FU Panel).
//
// Orientation & Mode Separation:
//   - Portrait Docked (handheld 2-thumb): minimal 4-row layout — NO left Tab/CapsLock,
//     NO bottom 4 arrow keys, wide spacebar (~45%), spacious letter keys.
//   - Landscape Comfort (default): removes redundant right Cmd and 4 arrow keys.
//   - Landscape Pro (desk/terminal): retains Tab, CapsLock, Ctrl/Opt/Cmd, and arrow cluster.
//   - Floating Mini: compact 4-row layout with prominent bottom Grabber capsule.
//   - Split Thumb: symmetric 40.5% / 19% / 40.5% dual wings.
//
// STRICT VISUAL RULE: ZERO Emoji characters anywhere. Every icon is a native SF Symbol.

import CoreGraphics
import Foundation

enum BaldurKeyboardLayer: Int {
    case letters = 0
    case numbers = 1
    case symbols = 2
}

enum BaldurLandscapeLayoutStyle: Int, CaseIterable {
    case comfort = 0
    case pro = 1

    var label: String {
        switch self {
        case .comfort: return "舒适"
        case .pro:     return "Pro（含方向键）"
        }
    }
}

enum BaldurShortcutBarPage: Int, CaseIterable {
    case quickType = 0
    case daily = 1
    case terminal = 2
    case functionKeys = 3
}

struct BaldurKeyVariant: Equatable {
    let display: String
    let usage: UInt8
    let mods: UInt8
    let unicodeText: String?

    init(display: String, usage: UInt8, mods: UInt8, unicodeText: String? = nil) {
        self.display = display
        self.usage = usage
        self.mods = mods
        self.unicodeText = unicodeText
    }
}

enum BaldurKeyRole: Equatable {
    case character(
        usage: UInt8,
        primaryShift: Bool,
        label: String,
        shiftedLabel: String?,
        flickLabel: String?,
        flickUsage: UInt8?,
        flickShift: Bool,
        variants: [BaldurKeyVariant]
    )
    case modifier(bit: UInt8, symbol: String, compactLabel: String)
    case capsLock
    case backspace
    case forwardDelete
    case enter
    case tab
    case space
    case globe
    case emoji
    case dictation
    case dismiss
    case layerSwitch(target: BaldurKeyboardLayer, label: String)
    case arrow(usage: UInt8, symbol: String)
    case combo(mods: UInt8, usage: UInt8, symbol: String?, label: String)
    case shortcutPage(BaldurShortcutBarPage)
    case quickTypeCandidate(index: Int, text: String)
    case comboDeck
    case literalText(String)
    case spacer
}

enum BaldurKeyStyle: Equatable {
    case standard
    case function
    case accent
    case shortcut
    case spacebar
}

struct BaldurKeySpec: Identifiable, Equatable {
    let id: String
    let role: BaldurKeyRole
    let style: BaldurKeyStyle
    let weight: CGFloat
    let sfSymbol: String?
    let secondaryHint: String?

    init(
        id: String,
        role: BaldurKeyRole,
        style: BaldurKeyStyle = .standard,
        weight: CGFloat = 1.0,
        sfSymbol: String? = nil,
        secondaryHint: String? = nil
    ) {
        self.id = id
        self.role = role
        self.style = style
        self.weight = weight
        self.sfSymbol = sfSymbol
        self.secondaryHint = secondaryHint
    }
}

struct BaldurCustomShortcut: Codable, Equatable, Identifiable {
    let id: String
    var label: String
    var symbol: String?
    var mods: UInt8
    var usage: UInt8

    static let presets: [BaldurCustomShortcut] = [
        BaldurCustomShortcut(id: "newtab",    label: "新标签",  symbol: "plus.square",      mods: BaldurHidMod.cmd,                       usage: 0x17),
        BaldurCustomShortcut(id: "cmdpal",    label: "命令板",  symbol: "command.square",   mods: BaldurHidMod.cmd | BaldurHidMod.shift,  usage: 0x13),
        BaldurCustomShortcut(id: "termback",  label: "终端切换", symbol: "apple.terminal",   mods: BaldurHidMod.ctrl,                      usage: 0x35),
        BaldurCustomShortcut(id: "reload",    label: "刷新",    symbol: "arrow.clockwise",  mods: BaldurHidMod.cmd,                       usage: 0x15),
        BaldurCustomShortcut(id: "back",      label: "返回",    symbol: "chevron.left",     mods: BaldurHidMod.cmd,                       usage: 0x2F),
        BaldurCustomShortcut(id: "forward",   label: "前进",    symbol: "chevron.right",    mods: BaldurHidMod.cmd,                       usage: 0x30),
        BaldurCustomShortcut(id: "quit",      label: "退出",    symbol: "power",            mods: BaldurHidMod.cmd,                       usage: 0x14),
        BaldurCustomShortcut(id: "shot4",     label: "截屏",    symbol: "camera.viewfinder",mods: BaldurHidMod.cmd | BaldurHidMod.shift,  usage: 0x21),
        BaldurCustomShortcut(id: "forcequit", label: "强制退出", symbol: "xmark.octagon",    mods: BaldurHidMod.cmd | BaldurHidMod.opt,    usage: 0x29),
    ]

    static let defaultSlots: [BaldurCustomShortcut] = [presets[0], presets[1], presets[2]]
}

// Standard USB HID Usage Page 0x07 modifier bits & key codes
enum BaldurHidMod {
    static let ctrl:  UInt8 = 0x01
    static let shift: UInt8 = 0x02
    static let opt:   UInt8 = 0x04
    static let cmd:   UInt8 = 0x08
}

enum BaldurHidKey {
    static let a: UInt8 = 0x04
    static let c: UInt8 = 0x06
    static let d: UInt8 = 0x07
    static let e: UInt8 = 0x08
    static let f: UInt8 = 0x09
    static let h: UInt8 = 0x0B
    static let k: UInt8 = 0x0E
    static let l: UInt8 = 0x0F
    static let m: UInt8 = 0x10
    static let n: UInt8 = 0x11
    static let p: UInt8 = 0x13
    static let q: UInt8 = 0x14
    static let r: UInt8 = 0x15
    static let s: UInt8 = 0x16
    static let t: UInt8 = 0x17
    static let v: UInt8 = 0x19
    static let w: UInt8 = 0x1A
    static let x: UInt8 = 0x1B
    static let z: UInt8 = 0x1D

    static let num1: UInt8 = 0x1E
    static let num2: UInt8 = 0x1F
    static let num3: UInt8 = 0x20
    static let num4: UInt8 = 0x21
    static let num5: UInt8 = 0x22
    static let num6: UInt8 = 0x23
    static let num7: UInt8 = 0x24
    static let num8: UInt8 = 0x25
    static let num9: UInt8 = 0x26
    static let num0: UInt8 = 0x27

    static let enter: UInt8 = 0x28
    static let escape: UInt8 = 0x29
    static let backspace: UInt8 = 0x2A
    static let tab: UInt8 = 0x2B
    static let space: UInt8 = 0x2C
    static let minus: UInt8 = 0x2D
    static let equal: UInt8 = 0x2E
    static let lBracket: UInt8 = 0x2F
    static let rBracket: UInt8 = 0x30
    static let backslash: UInt8 = 0x31
    static let semicolon: UInt8 = 0x33
    static let quote: UInt8 = 0x34
    static let grave: UInt8 = 0x35
    static let comma: UInt8 = 0x36
    static let period: UInt8 = 0x37
    static let slash: UInt8 = 0x38
    static let capsLock: UInt8 = 0x39

    static let f1: UInt8 = 0x3A
    static let home: UInt8 = 0x4A
    static let pageUp: UInt8 = 0x4B
    static let forwardDelete: UInt8 = 0x4C
    static let end: UInt8 = 0x4D
    static let pageDown: UInt8 = 0x4E
    static let rightArrow: UInt8 = 0x4F
    static let leftArrow: UInt8 = 0x50
    static let downArrow: UInt8 = 0x51
    static let upArrow: UInt8 = 0x52
}

// MARK: - Top Bar Action Model (Context-Pruned, 3–6 items for normal text)

enum BaldurTopBarAction: Equatable {
    case combo(mods: UInt8, usage: UInt8)
    case literal(String)
    case pasteAndGo
    case clearField
    case quickType(index: Int, text: String)
    case openMoreMenu
    case spacer
}

struct BaldurTopBarItem: Identifiable, Equatable {
    let id: String
    let label: String
    let symbol: String?
    let action: BaldurTopBarAction
    let isEmphasized: Bool
    let isFlexible: Bool
    let minWidth: CGFloat

    init(
        id: String,
        label: String = "",
        symbol: String? = nil,
        action: BaldurTopBarAction,
        isEmphasized: Bool = false,
        isFlexible: Bool = false,
        minWidth: CGFloat = 44.0
    ) {
        self.id = id
        self.label = label
        self.symbol = symbol
        self.action = action
        self.isEmphasized = isEmphasized
        self.isFlexible = isFlexible
        self.minWidth = minWidth
    }
}

struct BaldurGlyphBinding: Equatable {
    let label: String
    let usage: UInt8
    let shift: Bool
}

enum BaldurKeyboardLayoutBuilder {
    /// Pure US-ANSI ASCII -> HID (mods, usage) mapper shared by zero-TCC replacement & layout bindings.
    static func asciiToHidKey(_ ch: Character) -> (mods: UInt8, usage: UInt8)? {
        guard ch.isASCII, let scalar = ch.unicodeScalars.first, ch.unicodeScalars.count == 1 else {
            return nil
        }
        let v = scalar.value
        if v >= 0x61 && v <= 0x7A { // 'a'..'z'
            return (0, UInt8(0x04 + (v - 0x61)))
        }
        if v >= 0x41 && v <= 0x5A { // 'A'..'Z'
            return (BaldurHidMod.shift, UInt8(0x04 + (v - 0x41)))
        }
        if v >= 0x31 && v <= 0x39 { // '1'..'9'
            return (0, UInt8(0x1E + (v - 0x31)))
        }
        if v == 0x30 { // '0'
            return (0, BaldurHidKey.num0)
        }
        switch ch {
        case " ":  return (0, BaldurHidKey.space)
        case "\n": return (0, BaldurHidKey.enter)
        case "\t": return (0, BaldurHidKey.tab)
        case "!":  return (BaldurHidMod.shift, BaldurHidKey.num1)
        case "@":  return (BaldurHidMod.shift, BaldurHidKey.num2)
        case "#":  return (BaldurHidMod.shift, BaldurHidKey.num3)
        case "$":  return (BaldurHidMod.shift, BaldurHidKey.num4)
        case "%":  return (BaldurHidMod.shift, BaldurHidKey.num5)
        case "^":  return (BaldurHidMod.shift, BaldurHidKey.num6)
        case "&":  return (BaldurHidMod.shift, BaldurHidKey.num7)
        case "*":  return (BaldurHidMod.shift, BaldurHidKey.num8)
        case "(":  return (BaldurHidMod.shift, BaldurHidKey.num9)
        case ")":  return (BaldurHidMod.shift, BaldurHidKey.num0)
        case "-":  return (0, BaldurHidKey.minus)
        case "_":  return (BaldurHidMod.shift, BaldurHidKey.minus)
        case "=":  return (0, BaldurHidKey.equal)
        case "+":  return (BaldurHidMod.shift, BaldurHidKey.equal)
        case "[":  return (0, BaldurHidKey.lBracket)
        case "{":  return (BaldurHidMod.shift, BaldurHidKey.lBracket)
        case "]":  return (0, BaldurHidKey.rBracket)
        case "}":  return (BaldurHidMod.shift, BaldurHidKey.rBracket)
        case "\\": return (0, BaldurHidKey.backslash)
        case "|":  return (BaldurHidMod.shift, BaldurHidKey.backslash)
        case ";":  return (0, BaldurHidKey.semicolon)
        case ":":  return (BaldurHidMod.shift, BaldurHidKey.semicolon)
        case "'":  return (0, BaldurHidKey.quote)
        case "\"": return (BaldurHidMod.shift, BaldurHidKey.quote)
        case "`":  return (0, BaldurHidKey.grave)
        case "~":  return (BaldurHidMod.shift, BaldurHidKey.grave)
        case ",":  return (0, BaldurHidKey.comma)
        case "<":  return (BaldurHidMod.shift, BaldurHidKey.comma)
        case ".":  return (0, BaldurHidKey.period)
        case ">":  return (BaldurHidMod.shift, BaldurHidKey.period)
        case "/":  return (0, BaldurHidKey.slash)
        case "?":  return (BaldurHidMod.shift, BaldurHidKey.slash)
        default:   return nil
        }
    }

    /// Converts a pure-ASCII string into an ordered HID keystroke sequence.
    /// Returns nil if ANY character cannot be represented via USB HID US-ANSI keycodes.
    static func asciiStringToHidSequence(_ text: String) -> [(mods: UInt8, usage: UInt8)]? {
        guard !text.isEmpty else { return [] }
        var seq: [(mods: UInt8, usage: UInt8)] = []
        seq.reserveCapacity(text.count)
        for ch in text {
            guard let pair = asciiToHidKey(ch) else { return nil }
            seq.append(pair)
        }
        return seq
    }

    /// Context-pruned top bar items (rendered independently by BaldurTopBarView).
    static func topBarItems(
        context: BaldurInputContextKind,
        isChinese: Bool,
        quickTypeCandidates: [String],
        compact: Bool,
        highlightUndo: Bool = false
    ) -> [BaldurTopBarItem] {
        switch context {
        case .password:
            return [
                BaldurTopBarItem(id: "pw_spacer_l", action: .spacer, isFlexible: true, minWidth: 8),
                BaldurTopBarItem(id: "pw_paste", label: "粘贴", symbol: "doc.on.clipboard", action: .combo(mods: BaldurHidMod.cmd, usage: BaldurHidKey.v), minWidth: 64),
                BaldurTopBarItem(id: "pw_clear", label: "清空", symbol: "xmark.circle", action: .clearField, minWidth: 64),
                BaldurTopBarItem(id: "pw_spacer_r", action: .spacer, isFlexible: true, minWidth: 8),
            ]

        case .url:
            var items: [BaldurTopBarItem] = [
                BaldurTopBarItem(id: "url_com", label: ".com", action: .literal(".com"), minWidth: 48),
                BaldurTopBarItem(id: "url_sl",  label: "/",    action: .literal("/"),    minWidth: 44),
                BaldurTopBarItem(id: "url_col", label: ":",    action: .literal(":"),    minWidth: 44),
                BaldurTopBarItem(id: "url_sp",  action: .spacer, isFlexible: true, minWidth: 8),
                BaldurTopBarItem(id: "url_pg",  label: compact ? "前往" : "粘贴并前往", symbol: "arrow.right.circle", action: .pasteAndGo, isEmphasized: true, minWidth: compact ? 58 : 96),
            ]
            if !compact {
                items.append(BaldurTopBarItem(id: "more", symbol: "ellipsis", action: .openMoreMenu, minWidth: 44))
            }
            return items

        case .email:
            var items: [BaldurTopBarItem] = [
                BaldurTopBarItem(id: "em_at",  label: "@",    action: .literal("@"),    minWidth: 44),
                BaldurTopBarItem(id: "em_com", label: ".com", action: .literal(".com"), minWidth: 48),
                BaldurTopBarItem(id: "em_dot", label: ".",    action: .literal("."),    minWidth: 44),
                BaldurTopBarItem(id: "em_sp",  action: .spacer, isFlexible: true, minWidth: 8),
                BaldurTopBarItem(id: "em_paste", label: "粘贴", symbol: "doc.on.clipboard", action: .combo(mods: BaldurHidMod.cmd, usage: BaldurHidKey.v), minWidth: 56),
            ]
            if !compact {
                items.append(BaldurTopBarItem(id: "more", symbol: "ellipsis", action: .openMoreMenu, minWidth: 44))
            }
            return items

        case .terminal:
            var items: [BaldurTopBarItem] = [
                BaldurTopBarItem(id: "tm_esc", label: "Esc", action: .combo(mods: 0, usage: BaldurHidKey.escape), minWidth: compact ? 38 : 44),
                BaldurTopBarItem(id: "tm_tab", label: "Tab", action: .combo(mods: 0, usage: BaldurHidKey.tab),    minWidth: compact ? 38 : 44),
                BaldurTopBarItem(id: "tm_cc",  label: "⌃C",  action: .combo(mods: BaldurHidMod.ctrl, usage: BaldurHidKey.c), minWidth: compact ? 36 : 44),
                BaldurTopBarItem(id: "tm_cd",  label: "⌃D",  action: .combo(mods: BaldurHidMod.ctrl, usage: BaldurHidKey.d), minWidth: compact ? 36 : 44),
                BaldurTopBarItem(id: "tm_cl",  label: "⌃L",  action: .combo(mods: BaldurHidMod.ctrl, usage: BaldurHidKey.l), minWidth: compact ? 36 : 44),
                BaldurTopBarItem(id: "tm_cr",  label: "⌃R",  action: .combo(mods: BaldurHidMod.ctrl, usage: BaldurHidKey.r), minWidth: compact ? 36 : 44),
            ]
            if !compact {
                items += [
                    BaldurTopBarItem(id: "tm_pipe",  label: "|", action: .literal("|"), minWidth: 44),
                    BaldurTopBarItem(id: "tm_minus", label: "-", action: .literal("-"), minWidth: 44),
                    BaldurTopBarItem(id: "tm_tilde", label: "~", action: .literal("~"), minWidth: 44),
                    BaldurTopBarItem(id: "tm_sp", action: .spacer, isFlexible: true, minWidth: 4),
                ]
            }
            items.append(BaldurTopBarItem(id: "more", symbol: "ellipsis", action: .openMoreMenu, minWidth: compact ? 36 : 44))
            return items

        case .normal, .messaging, .search:
            var items: [BaldurTopBarItem] = [
                BaldurTopBarItem(
                    id: "tb_undo",
                    label: (highlightUndo && !compact) ? "撤销" : "",
                    symbol: "arrow.uturn.backward",
                    action: .combo(mods: BaldurHidMod.cmd, usage: BaldurHidKey.z),
                    isEmphasized: highlightUndo,
                    minWidth: highlightUndo ? (compact ? 44 : 66) : 44
                ),
            ]
            if !compact {
                items.append(BaldurTopBarItem(
                    id: "tb_redo",
                    symbol: "arrow.uturn.forward",
                    action: .combo(mods: BaldurHidMod.cmd | BaldurHidMod.shift, usage: BaldurHidKey.z),
                    minWidth: 44
                ))
            }

            let showQT = !isChinese && !quickTypeCandidates.isEmpty
            if showQT {
                for (idx, cand) in quickTypeCandidates.prefix(3).enumerated() {
                    let display = (idx == 0 && quickTypeCandidates.count > 1) ? "\"\(cand)\"" : cand
                    items.append(BaldurTopBarItem(
                        id: "qt_\(idx)",
                        label: display,
                        action: .quickType(index: idx, text: cand),
                        isFlexible: true,
                        minWidth: 48
                    ))
                }
            } else {
                items.append(BaldurTopBarItem(id: "tb_sp", action: .spacer, isFlexible: true, minWidth: 16))
            }

            if context == .search && !compact {
                items.append(BaldurTopBarItem(id: "tb_clear", symbol: "xmark.circle", action: .clearField, minWidth: 44))
            }
            items.append(BaldurTopBarItem(
                id: "tb_paste",
                label: compact ? "" : "粘贴",
                symbol: "doc.on.clipboard",
                action: .combo(mods: BaldurHidMod.cmd, usage: BaldurHidKey.v),
                minWidth: compact ? 44 : 62
            ))
            items.append(BaldurTopBarItem(id: "more", symbol: "ellipsis", action: .openMoreMenu, minWidth: 44))
            return items
        }
    }

    private static func normalizeSplitRow(left: [BaldurKeySpec], right: [BaldurKeySpec], gapID: String) -> [BaldurKeySpec] {
        let targetWing: CGFloat = 40.5
        let gapWeight: CGFloat = 19.0
        let leftSum = max(0.01, left.reduce(0) { $0 + $1.weight })
        let rightSum = max(0.01, right.reduce(0) { $0 + $1.weight })
        let scaledLeft = left.map { k in
            BaldurKeySpec(id: k.id, role: k.role, style: k.style, weight: k.weight * (targetWing / leftSum), sfSymbol: k.sfSymbol, secondaryHint: k.secondaryHint)
        }
        let scaledRight = right.map { k in
            BaldurKeySpec(id: k.id, role: k.role, style: k.style, weight: k.weight * (targetWing / rightSum), sfSymbol: k.sfSymbol, secondaryHint: k.secondaryHint)
        }
        let gap = BaldurKeySpec(id: gapID, role: .spacer, style: .standard, weight: gapWeight)
        return scaledLeft + [gap] + scaledRight
    }

    /// Build the 4 main keyboard rows (below the independent BaldurTopBarView).
    static func mainRows(
        layer: BaldurKeyboardLayer,
        isChinese: Bool,
        compact: Bool,
        isSplit: Bool = false,
        isPortrait: Bool = true,
        landscapeStyle: BaldurLandscapeLayoutStyle = .comfort,
        contextKind: BaldurInputContextKind = .normal
    ) -> [[BaldurKeySpec]] {
        let showDesktopSideKeys = !compact && !isPortrait && !isSplit && (landscapeStyle == .pro)
        let showArrowCluster = !compact && !isPortrait && !isSplit && (landscapeStyle == .pro)
        let baseRows: [[BaldurKeySpec]]
        switch layer {
        case .letters:
            baseRows = letterRows(isChinese: isChinese, compact: compact, showSideKeys: showDesktopSideKeys, showArrows: showArrowCluster, isPortrait: isPortrait, contextKind: contextKind)
        case .numbers:
            baseRows = numberRows(isChinese: isChinese, compact: compact, showSideKeys: showDesktopSideKeys, showArrows: showArrowCluster, isPortrait: isPortrait, contextKind: contextKind)
        case .symbols:
            baseRows = symbolRows(isChinese: isChinese, compact: compact, showSideKeys: showDesktopSideKeys, showArrows: showArrowCluster, isPortrait: isPortrait, contextKind: contextKind)
        }
        guard isSplit && !compact else { return baseRows }
        return baseRows.enumerated().map { (rIdx, row) in
            let filtered = row.filter { $0.role != .spacer }
            var left: [BaldurKeySpec] = []
            var right: [BaldurKeySpec] = []
            if rIdx == 3 {
                let spaceIdx = filtered.firstIndex(where: { $0.role == .space }) ?? (filtered.count / 2)
                left = Array(filtered.prefix(spaceIdx)) + [BaldurKeySpec(id: "space_l", role: .space, style: .spacebar, weight: 2.3)]
                right = [BaldurKeySpec(id: "space_r", role: .space, style: .spacebar, weight: 2.3)] + Array(filtered.suffix(from: min(filtered.count, spaceIdx + 1)))
            } else {
                let splitIdx = max(1, (filtered.count + 1) / 2)
                left = Array(filtered.prefix(splitIdx))
                right = Array(filtered.suffix(filtered.count - splitIdx))
            }
            return normalizeSplitRow(left: left, right: right, gapID: "split_gap_\(rIdx)")
        }
    }

    private static func returnKey(contextKind: BaldurInputContextKind, compact: Bool, weight: CGFloat) -> BaldurKeySpec {
        let label = compact ? nil : contextKind.returnKeyLabel
        return BaldurKeySpec(
            id: "ret",
            role: .enter,
            style: .accent,
            weight: weight,
            sfSymbol: contextKind.returnKeySymbol,
            secondaryHint: label
        )
    }

    private static func letterRows(
        isChinese: Bool,
        compact: Bool,
        showSideKeys: Bool,
        showArrows: Bool,
        isPortrait: Bool,
        contextKind: BaldurInputContextKind
    ) -> [[BaldurKeySpec]] {
        let r1: [BaldurKeySpec] = (showSideKeys ? [
            BaldurKeySpec(id: "tab", role: .tab, style: .function, weight: 1.25, sfSymbol: "arrow.right.to.line"),
        ] : []) + [
            flick("q", 0x14, "q", "Q", "1", BaldurHidKey.num1, false, [v("1", BaldurHidKey.num1, 0), v("`", BaldurHidKey.grave, 0)]),
            flick("w", 0x1A, "w", "W", "2", BaldurHidKey.num2, false),
            flick("e", 0x08, "e", "E", "3", BaldurHidKey.num3, false, [v("3", BaldurHidKey.num3, 0), v("=", BaldurHidKey.equal, 0)]),
            flick("r", 0x15, "r", "R", "4", BaldurHidKey.num4, false),
            flick("t", 0x17, "t", "T", "5", BaldurHidKey.num5, false),
            flick("y", 0x1C, "y", "Y", "6", BaldurHidKey.num6, false),
            flick("u", 0x18, "u", "U", "7", BaldurHidKey.num7, false),
            flick("i", 0x0C, "i", "I", "8", BaldurHidKey.num8, false),
            flick("o", 0x12, "o", "O", "9", BaldurHidKey.num9, false),
            flick("p", 0x13, "p", "P", "0", BaldurHidKey.num0, false),
        ] + [
            BaldurKeySpec(id: "bs", role: .backspace, style: .function, weight: compact ? 1.35 : (showSideKeys ? 1.45 : 1.30), sfSymbol: "delete.left"),
        ]

        let r2Lead: [BaldurKeySpec]
        if showSideKeys {
            r2Lead = [BaldurKeySpec(id: "caps", role: .capsLock, style: .function, weight: 1.55, sfSymbol: "capslock")]
        } else if !compact {
            r2Lead = [BaldurKeySpec(id: "r2_pad", role: .spacer, style: .standard, weight: 0.42)]
        } else {
            r2Lead = [BaldurKeySpec(id: "r2_pad", role: .spacer, style: .standard, weight: 0.30)]
        }
        let r2: [BaldurKeySpec] = r2Lead + [
            flick("a", 0x04, "a", "A", "@", BaldurHidKey.num2, true),
            flick("s", 0x16, "s", "S", "#", BaldurHidKey.num3, true),
            flick("d", 0x07, "d", "D", "$", BaldurHidKey.num4, true),
            flick("f", 0x09, "f", "F", "&", BaldurHidKey.num7, true),
            flick("g", 0x0A, "g", "G", "*", BaldurHidKey.num8, true),
            flick("h", 0x0B, "h", "H", isChinese ? "（" : "(", BaldurHidKey.num9, true, [v("(", BaldurHidKey.num9, BaldurHidMod.shift), v("[", BaldurHidKey.lBracket, 0), v("{", BaldurHidKey.lBracket, BaldurHidMod.shift)]),
            flick("j", 0x0D, "j", "J", isChinese ? "）" : ")", BaldurHidKey.num0, true, [v(")", BaldurHidKey.num0, BaldurHidMod.shift), v("]", BaldurHidKey.rBracket, 0), v("}", BaldurHidKey.rBracket, BaldurHidMod.shift)]),
            flick("k", 0x0E, "k", "K", "'", BaldurHidKey.quote, false),
            flick("l", 0x0F, "l", "L", isChinese ? "“" : "\"", BaldurHidKey.quote, true),
        ] + [
            returnKey(contextKind: contextKind, compact: compact, weight: compact ? 1.45 : (showSideKeys ? 1.65 : 1.72)),
        ]

        let commaLbl = isChinese ? "，" : ","
        let dotLbl   = isChinese ? "。" : "."
        let exclamLbl = isChinese ? "！" : "!"
        let questLbl  = isChinese ? "？" : "?"

        var r3: [BaldurKeySpec] = [
            BaldurKeySpec(id: "lshift", role: .modifier(bit: BaldurHidMod.shift, symbol: "shift", compactLabel: "⇧"), style: .function, weight: compact ? 1.30 : (showSideKeys ? 1.45 : 1.25), sfSymbol: "shift"),
            flick("z", 0x1D, "z", "Z", "%", BaldurHidKey.num5, true),
            flick("x", 0x1B, "x", "X", "-", BaldurHidKey.minus, false),
            flick("c", 0x06, "c", "C", "+", BaldurHidKey.equal, true),
            flick("v", 0x19, "v", "V", "=", BaldurHidKey.equal, false),
            flick("b", 0x05, "b", "B", isChinese ? "、" : "/", BaldurHidKey.slash, false),
            flick("n", 0x11, "n", "N", isChinese ? "；" : ";", BaldurHidKey.semicolon, false),
            flick("m", 0x10, "m", "M", isChinese ? "：" : ":", BaldurHidKey.semicolon, true),
        ]
        if !compact {
            r3 += [
                BaldurKeySpec(id: "comma", role: .character(usage: BaldurHidKey.comma, primaryShift: false, label: commaLbl, shiftedLabel: isChinese ? "《" : "<", flickLabel: exclamLbl, flickUsage: BaldurHidKey.num1, flickShift: true, variants: [
                    v(commaLbl, BaldurHidKey.comma, 0),
                    v(isChinese ? "《" : "<", BaldurHidKey.comma, BaldurHidMod.shift),
                    v(exclamLbl, BaldurHidKey.num1, BaldurHidMod.shift),
                    v(isChinese ? "；" : ";", BaldurHidKey.semicolon, 0),
                ]), weight: 0.92),
                BaldurKeySpec(id: "dot", role: .character(usage: BaldurHidKey.period, primaryShift: false, label: dotLbl, shiftedLabel: isChinese ? "》" : ">", flickLabel: questLbl, flickUsage: BaldurHidKey.slash, flickShift: true, variants: [
                    v(dotLbl, BaldurHidKey.period, 0),
                    v(isChinese ? "》" : ">", BaldurHidKey.period, BaldurHidMod.shift),
                    v(questLbl, BaldurHidKey.slash, BaldurHidMod.shift),
                    v(isChinese ? "：" : ":", BaldurHidKey.semicolon, BaldurHidMod.shift),
                ]), weight: 0.92),
            ]
        }
        r3.append(BaldurKeySpec(id: "rshift", role: .modifier(bit: BaldurHidMod.shift, symbol: "shift", compactLabel: "⇧"), style: .function, weight: compact ? 1.30 : (showSideKeys ? 1.45 : 1.25), sfSymbol: "shift"))

        let r4 = bottomRow(layer: .letters, compact: compact, isPortrait: isPortrait, showArrows: showArrows, showDesktopMods: !isPortrait && !compact, contextKind: contextKind)
        return [r1, r2, r3, r4]
    }

    private static func numberRows(
        isChinese: Bool,
        compact: Bool,
        showSideKeys: Bool,
        showArrows: Bool,
        isPortrait: Bool,
        contextKind: BaldurInputContextKind
    ) -> [[BaldurKeySpec]] {
        let r1: [BaldurKeySpec] = (showSideKeys ? [
            BaldurKeySpec(id: "tab", role: .tab, style: .function, weight: 1.25, sfSymbol: "arrow.right.to.line"),
        ] : []) + [
            numFlick("1", BaldurHidKey.num1, "!"),
            numFlick("2", BaldurHidKey.num2, "@"),
            numFlick("3", BaldurHidKey.num3, "#"),
            numFlick("4", BaldurHidKey.num4, "$"),
            numFlick("5", BaldurHidKey.num5, "%"),
            numFlick("6", BaldurHidKey.num6, "^"),
            numFlick("7", BaldurHidKey.num7, "&"),
            numFlick("8", BaldurHidKey.num8, "*"),
            numFlick("9", BaldurHidKey.num9, "("),
            numFlick("0", BaldurHidKey.num0, ")"),
        ] + [
            BaldurKeySpec(id: "bs", role: .backspace, style: .function, weight: compact ? 1.35 : 1.35, sfSymbol: "delete.left"),
        ]

        let r2: [BaldurKeySpec] = (showSideKeys ? [
            BaldurKeySpec(id: "sym_sw1", role: .layerSwitch(target: .symbols, label: "#+="), style: .function, weight: 1.55),
        ] : []) + [
            sym("at",     BaldurHidKey.num2,      true,  "@"),
            sym("hash",   BaldurHidKey.num3,      true,  "#"),
            sym("dollar", BaldurHidKey.num4,      true,  isChinese ? "¥" : "$"),
            sym("amp",    BaldurHidKey.num7,      true,  "&"),
            sym("star",   BaldurHidKey.num8,      true,  "*"),
            sym("lparen", BaldurHidKey.num9,      true,  isChinese ? "（" : "("),
            sym("rparen", BaldurHidKey.num0,      true,  isChinese ? "）" : ")"),
            sym("quote",  BaldurHidKey.quote,     false, "'"),
            sym("dquote", BaldurHidKey.quote,     true,  isChinese ? "“”" : "\""),
        ] + [
            returnKey(contextKind: contextKind, compact: compact, weight: compact ? 1.45 : 1.65),
        ]

        var r3: [BaldurKeySpec] = [
            BaldurKeySpec(id: "sym_sw2", role: .layerSwitch(target: .symbols, label: "#+="), style: .function, weight: compact ? 1.30 : 1.30),
            sym("pct",   BaldurHidKey.num5,      true,  "%"),
            sym("minus", BaldurHidKey.minus,     false, "-"),
            sym("plus",  BaldurHidKey.equal,     true,  "+"),
            sym("eq",    BaldurHidKey.equal,     false, "="),
            sym("slash", BaldurHidKey.slash,     false, isChinese ? "、" : "/"),
            sym("semi",  BaldurHidKey.semicolon, false, isChinese ? "；" : ";"),
            sym("colon", BaldurHidKey.semicolon, true,  isChinese ? "：" : ":"),
        ]
        if !compact {
            r3 += [
                sym("bang",  BaldurHidKey.num1,   true,  isChinese ? "！" : "!"),
                sym("quest", BaldurHidKey.slash,  true,  isChinese ? "？" : "?"),
            ]
        }
        r3.append(BaldurKeySpec(id: "sym_sw3", role: .layerSwitch(target: .symbols, label: "#+="), style: .function, weight: compact ? 1.30 : 1.30))

        return [r1, r2, r3, bottomRow(layer: .numbers, compact: compact, isPortrait: isPortrait, showArrows: showArrows, showDesktopMods: !isPortrait && !compact, contextKind: contextKind)]
    }

    private static func symbolRows(
        isChinese: Bool,
        compact: Bool,
        showSideKeys: Bool,
        showArrows: Bool,
        isPortrait: Bool,
        contextKind: BaldurInputContextKind
    ) -> [[BaldurKeySpec]] {
        let r1: [BaldurKeySpec] = (showSideKeys ? [
            BaldurKeySpec(id: "tab", role: .tab, style: .function, weight: 1.25, sfSymbol: "arrow.right.to.line"),
        ] : []) + [
            sym("lb",    BaldurHidKey.lBracket,  false, isChinese ? "【" : "["),
            sym("rb",    BaldurHidKey.rBracket,  false, isChinese ? "】" : "]"),
            sym("lbr",   BaldurHidKey.lBracket,  true,  "{"),
            sym("rbr",   BaldurHidKey.rBracket,  true,  "}"),
            sym("hash2", BaldurHidKey.num3,      true,  "#"),
            sym("pct2",  BaldurHidKey.num5,      true,  "%"),
            sym("caret", BaldurHidKey.num6,      true,  "^"),
            sym("star2", BaldurHidKey.num8,      true,  "*"),
            sym("plus2", BaldurHidKey.equal,     true,  "+"),
            sym("eq2",   BaldurHidKey.equal,     false, "="),
        ] + [
            BaldurKeySpec(id: "bs", role: .backspace, style: .function, weight: compact ? 1.35 : 1.35, sfSymbol: "delete.left"),
        ]

        let r2: [BaldurKeySpec] = (showSideKeys ? [
            BaldurKeySpec(id: "num_sw1", role: .layerSwitch(target: .numbers, label: "123"), style: .function, weight: 1.55),
        ] : []) + [
            sym("under", BaldurHidKey.minus,     true,  "_"),
            sym("bsl",   BaldurHidKey.backslash, false, "\\"),
            sym("pipe",  BaldurHidKey.backslash, true,  "|"),
            sym("tilde", BaldurHidKey.grave,     true,  "~"),
            sym("lt",    BaldurHidKey.comma,     true,  isChinese ? "《" : "<"),
            sym("gt",    BaldurHidKey.period,    true,  isChinese ? "》" : ">"),
            sym("grave", BaldurHidKey.grave,     false, "`"),
            sym("dot2",  BaldurHidKey.period,    false, isChinese ? "。" : "."),
            sym("cma2",  BaldurHidKey.comma,     false, isChinese ? "，" : ","),
        ] + [
            returnKey(contextKind: contextKind, compact: compact, weight: compact ? 1.45 : 1.65),
        ]

        var r3: [BaldurKeySpec] = [
            BaldurKeySpec(id: "num_sw2", role: .layerSwitch(target: .numbers, label: "123"), style: .function, weight: compact ? 1.30 : 1.30),
            sym("s_bang", BaldurHidKey.num1,      true,  isChinese ? "！" : "!"),
            sym("s_qst",  BaldurHidKey.slash,     true,  isChinese ? "？" : "?"),
            sym("s_at",   BaldurHidKey.num2,      true,  "@"),
            sym("s_dlr",  BaldurHidKey.num4,      true,  "$"),
            sym("s_amp",  BaldurHidKey.num7,      true,  "&"),
            sym("s_qt",   BaldurHidKey.quote,     false, "'"),
            sym("s_dqt",  BaldurHidKey.quote,     true,  "\""),
        ]
        if !compact {
            r3 += [
                sym("s_sl",  BaldurHidKey.slash,     false, "/"),
                sym("s_col", BaldurHidKey.semicolon, true,  ":"),
            ]
        }
        r3.append(BaldurKeySpec(id: "num_sw3", role: .layerSwitch(target: .numbers, label: "123"), style: .function, weight: compact ? 1.30 : 1.30))

        return [r1, r2, r3, bottomRow(layer: .symbols, compact: compact, isPortrait: isPortrait, showArrows: showArrows, showDesktopMods: !isPortrait && !compact, contextKind: contextKind)]
    }

    private static func bottomRow(
        layer: BaldurKeyboardLayer,
        compact: Bool,
        isPortrait: Bool,
        showArrows: Bool,
        showDesktopMods: Bool,
        contextKind: BaldurInputContextKind
    ) -> [BaldurKeySpec] {
        let swTarget: BaldurKeyboardLayer = (layer == .letters) ? .numbers : .letters
        let swLabel = (layer == .letters) ? ".?123" : "ABC"

        if compact {
            return [
                BaldurKeySpec(id: "layer_l", role: .layerSwitch(target: swTarget, label: swLabel), style: .function, weight: 1.30),
                BaldurKeySpec(id: "globe",   role: .globe, style: .function, weight: 1.0, sfSymbol: "globe"),
                BaldurKeySpec(id: "cmd_l",   role: .modifier(bit: BaldurHidMod.cmd, symbol: "command", compactLabel: "⌘"), style: .function, weight: 0.95, sfSymbol: "command"),
                BaldurKeySpec(id: "space",   role: .space, style: .spacebar, weight: 4.50),
                BaldurKeySpec(id: "dismiss", role: .dismiss, style: .function, weight: 1.20, sfSymbol: "keyboard.chevron.compact.down"),
            ]
        }

        if isPortrait {
            var row: [BaldurKeySpec] = [
                BaldurKeySpec(id: "layer_l", role: .layerSwitch(target: swTarget, label: swLabel), style: .function, weight: 1.28),
                BaldurKeySpec(id: "globe",   role: .globe, style: .function, weight: 1.00, sfSymbol: "globe"),
                BaldurKeySpec(id: "emoji",   role: .emoji, style: .function, weight: 0.96, sfSymbol: "face.smiling"),
            ]
            if contextKind == .url {
                row.append(BaldurKeySpec(id: "space", role: .space, style: .spacebar, weight: 3.90))
                row.append(BaldurKeySpec(id: "url_sl", role: .literalText("/"), style: .function, weight: 0.95))
            } else {
                row.append(BaldurKeySpec(id: "space", role: .space, style: .spacebar, weight: 5.20))
            }
            row += [
                BaldurKeySpec(id: "cmd_l",   role: .modifier(bit: BaldurHidMod.cmd, symbol: "command", compactLabel: "⌘"), style: .function, weight: 1.00, sfSymbol: "command"),
                BaldurKeySpec(id: "dismiss", role: .dismiss, style: .function, weight: 1.18, sfSymbol: "keyboard.chevron.compact.down"),
            ]
            return row
        }

        var row: [BaldurKeySpec] = [
            BaldurKeySpec(id: "layer_l", role: .layerSwitch(target: swTarget, label: swLabel), style: .function, weight: 1.18),
            BaldurKeySpec(id: "globe",   role: .globe, style: .function, weight: 0.98, sfSymbol: "globe"),
            BaldurKeySpec(id: "emoji",   role: .emoji, style: .function, weight: 0.92, sfSymbol: "face.smiling"),
        ]
        if showDesktopMods {
            row += [
                BaldurKeySpec(id: "ctrl_l", role: .modifier(bit: BaldurHidMod.ctrl, symbol: "control", compactLabel: "⌃"), style: .function, weight: 0.88, sfSymbol: "control"),
                BaldurKeySpec(id: "opt_l",  role: .modifier(bit: BaldurHidMod.opt,  symbol: "option",  compactLabel: "⌥"), style: .function, weight: 0.88, sfSymbol: "option"),
                BaldurKeySpec(id: "cmd_l",  role: .modifier(bit: BaldurHidMod.cmd,  symbol: "command", compactLabel: "⌘"), style: .function, weight: 0.96, sfSymbol: "command"),
            ]
        }
        row.append(BaldurKeySpec(id: "space", role: .space, style: .spacebar, weight: showArrows ? 4.40 : 6.20))
        if showArrows {
            row += [
                BaldurKeySpec(id: "arr_l", role: .arrow(usage: BaldurHidKey.leftArrow,  symbol: "arrow.left"),  style: .function, weight: 0.82, sfSymbol: "arrow.left"),
                BaldurKeySpec(id: "arr_u", role: .arrow(usage: BaldurHidKey.upArrow,    symbol: "arrow.up"),    style: .function, weight: 0.82, sfSymbol: "arrow.up"),
                BaldurKeySpec(id: "arr_d", role: .arrow(usage: BaldurHidKey.downArrow,  symbol: "arrow.down"),  style: .function, weight: 0.82, sfSymbol: "arrow.down"),
                BaldurKeySpec(id: "arr_r", role: .arrow(usage: BaldurHidKey.rightArrow, symbol: "arrow.right"), style: .function, weight: 0.82, sfSymbol: "arrow.right"),
            ]
        }
        row.append(BaldurKeySpec(id: "dismiss", role: .dismiss, style: .function, weight: 1.15, sfSymbol: "keyboard.chevron.compact.down"))
        return row
    }

    private static func mergedIPadVariants(for keyLabel: String, explicit: [BaldurKeyVariant]) -> [BaldurKeyVariant] {
        var out = explicit
        var seen = Set(explicit.map { $0.display })
        for sym in BaldurIPadOSVariants.variants(for: keyLabel) {
            if seen.insert(sym).inserted {
                out.append(BaldurKeyVariant(display: sym, usage: 0, mods: 0, unicodeText: sym))
            }
        }
        return Array(out.prefix(10))
    }

    private static func flick(
        _ id: String,
        _ usage: UInt8,
        _ lower: String,
        _ upper: String,
        _ flickLbl: String,
        _ flickUsage: UInt8,
        _ flickShift: Bool,
        _ variants: [BaldurKeyVariant] = []
    ) -> BaldurKeySpec {
        let allVars = mergedIPadVariants(for: lower, explicit: variants)
        return BaldurKeySpec(
            id: id,
            role: .character(
                usage: usage,
                primaryShift: false,
                label: lower,
                shiftedLabel: upper,
                flickLabel: flickLbl,
                flickUsage: flickUsage,
                flickShift: flickShift,
                variants: allVars
            ),
            style: .standard,
            weight: 1.0
        )
    }

    /// Number row key whose flick label and HID `(usage, shift)` are derived from the same binding.
    private static func numFlick(
        _ digit: String,
        _ usage: UInt8,
        _ flickChar: String
    ) -> BaldurKeySpec {
        let binding = BaldurGlyphBinding(label: flickChar, usage: usage, shift: true)
        return sym(digit, usage, false, digit, flick: binding)
    }

    private static func sym(
        _ id: String,
        _ usage: UInt8,
        _ shift: Bool,
        _ label: String,
        flick: BaldurGlyphBinding? = nil
    ) -> BaldurKeySpec {
        BaldurKeySpec(
            id: id,
            role: .character(
                usage: usage,
                primaryShift: shift,
                label: label,
                shiftedLabel: flick?.label ?? label,
                flickLabel: flick?.label,
                flickUsage: flick?.usage,
                flickShift: flick?.shift ?? false,
                variants: []
            ),
            style: .standard,
            weight: 1.0
        )
    }

    private static func v(_ display: String, _ usage: UInt8, _ mods: UInt8) -> BaldurKeyVariant {
        BaldurKeyVariant(display: display, usage: usage, mods: mods)
    }
}
