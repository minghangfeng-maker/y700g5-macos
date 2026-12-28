// SPDX-License-Identifier: BSD-2-Clause-Patent
// Tablet-grade floating touch keyboard UI for Lenovo Legion Tab Y700 Gen 5 (macOS 27.3).
// Supports:
//   - Chinese 9-Key (中文九宫格 T9 + 左侧拼音音节栏 + Apple libmecabra 智能词句联想)
//   - Chinese 26-Key (中文26键全键盘 + Apple libmecabra 智能词句联想)
//   - English 26-Key (英文全键盘 + Shift/CapsLock + 快捷编辑键)
//   - Symbols & Numbers (数字符号 + 方向键 + ⌘A/⌘C/⌘V/⌘Z)
import Cocoa

enum KeyboardMode: Int {
    case zh9 = 0
    case zh26 = 1
    case en26 = 2
    case sym = 3

    var shortLabel: String {
        switch self {
        case .zh9: return "九宫格"
        case .zh26: return "拼26"
        case .en26: return "EN"
        case .sym: return "符/数"
        }
    }
}

final class KeyButton: NSView {
    let primaryLabel = NSTextField(labelWithString: "")
    let subLabel = NSTextField(labelWithString: "")
    var onTap: (() -> Void)?
    var repeatable: Bool = false
    var isAccent: Bool = false { didSet { updateAppearance(pressed: false) } }
    var isWarning: Bool = false { didSet { updateAppearance(pressed: false) } }
    var isFunctionKey: Bool = false { didSet { updateAppearance(pressed: false) } }
    var isHighlightedKey: Bool = false { didSet { updateAppearance(pressed: false) } }

    private var repeatTimer: Timer?
    private var isPressed = false

    init(title: String, sub: String = "", fontSize: CGFloat = 20, subFontSize: CGFloat = 11,
         functionKey: Bool = false, accent: Bool = false, warning: Bool = false,
         repeatable: Bool = false, onTap: (() -> Void)? = nil) {
        self.isFunctionKey = functionKey
        self.isAccent = accent
        self.isWarning = warning
        self.repeatable = repeatable
        self.onTap = onTap
        super.init(frame: .zero)
        wantsLayer = true
        layer?.cornerRadius = 11
        layer?.masksToBounds = true

        primaryLabel.stringValue = title
        primaryLabel.alignment = .center
        primaryLabel.font = NSFont.systemFont(ofSize: fontSize, weight: .medium)
        primaryLabel.lineBreakMode = .byClipping
        primaryLabel.translatesAutoresizingMaskIntoConstraints = false
        addSubview(primaryLabel)

        if !sub.isEmpty {
            subLabel.stringValue = sub
            subLabel.alignment = .center
            subLabel.font = NSFont.systemFont(ofSize: subFontSize, weight: .regular)
            subLabel.translatesAutoresizingMaskIntoConstraints = false
            addSubview(subLabel)
            NSLayoutConstraint.activate([
                primaryLabel.centerXAnchor.constraint(equalTo: centerXAnchor),
                primaryLabel.centerYAnchor.constraint(equalTo: centerYAnchor, constant: -6),
                subLabel.centerXAnchor.constraint(equalTo: centerXAnchor),
                subLabel.topAnchor.constraint(equalTo: primaryLabel.bottomAnchor, constant: 1)
            ])
        } else {
            NSLayoutConstraint.activate([
                primaryLabel.centerXAnchor.constraint(equalTo: centerXAnchor),
                primaryLabel.centerYAnchor.constraint(equalTo: centerYAnchor)
            ])
        }
        updateAppearance(pressed: false)
    }

    required init?(coder: NSCoder) { fatalError() }

    deinit {
        stopRepeat()
    }

    override func viewDidMoveToWindow() {
        super.viewDidMoveToWindow()
        if window == nil {
            stopRepeat()
        }
    }

    private func stopRepeat() {
        isPressed = false
        repeatTimer?.invalidate()
        repeatTimer = nil
    }

    func setTitle(_ t: String, sub: String? = nil) {
        primaryLabel.stringValue = t
        if let s = sub { subLabel.stringValue = s }
    }

    private func updateAppearance(pressed: Bool) {
        if isWarning {
            layer?.backgroundColor = (pressed ? NSColor.systemOrange.blended(withFraction: 0.25, of: .black) : NSColor.systemOrange)?.cgColor
            primaryLabel.textColor = .white
            subLabel.textColor = NSColor.white.withAlphaComponent(0.9)
        } else if isAccent {
            layer?.backgroundColor = (pressed ? NSColor.systemBlue.blended(withFraction: 0.25, of: .black) : NSColor.systemBlue)?.cgColor
            primaryLabel.textColor = .white
            subLabel.textColor = NSColor.white.withAlphaComponent(0.85)
        } else if isHighlightedKey {
            layer?.backgroundColor = NSColor.controlAccentColor.withAlphaComponent(pressed ? 0.45 : 0.30).cgColor
            primaryLabel.textColor = .labelColor
            subLabel.textColor = .secondaryLabelColor
        } else if isFunctionKey {
            let base = NSColor.labelColor.withAlphaComponent(pressed ? 0.24 : 0.12)
            layer?.backgroundColor = base.cgColor
            primaryLabel.textColor = .labelColor
            subLabel.textColor = .secondaryLabelColor
        } else {
            let base = NSColor.windowBackgroundColor.withAlphaComponent(pressed ? 0.45 : 0.85)
            layer?.backgroundColor = base.cgColor
            primaryLabel.textColor = .labelColor
            subLabel.textColor = .secondaryLabelColor
        }
    }

    override func acceptsFirstMouse(for event: NSEvent?) -> Bool { true }

    override func mouseDown(with event: NSEvent) {
        isPressed = true
        updateAppearance(pressed: true)
        onTap?()
        if repeatable {
            repeatTimer?.invalidate()
            repeatTimer = Timer.scheduledTimer(withTimeInterval: 0.40, repeats: false) { [weak self] t in
                guard let self = self, self.isPressed, self.window != nil else {
                    t.invalidate()
                    return
                }
                self.repeatTimer = Timer.scheduledTimer(withTimeInterval: 0.08, repeats: true) { [weak self] rt in
                    guard let self = self, self.isPressed, self.window != nil else {
                        rt.invalidate()
                        return
                    }
                    self.onTap?()
                }
            }
        }
    }

    override func mouseUp(with event: NSEvent) {
        stopRepeat()
        updateAppearance(pressed: false)
    }

    override func mouseExited(with event: NSEvent) {
        if isPressed {
            stopRepeat()
            updateAppearance(pressed: false)
        }
    }
}

final class KeyboardContentView: NSVisualEffectView {
    private let t9 = T9Engine()
    private let mecabra = MecabraBridge()

    private var mode: KeyboardMode = .zh9
    private var prevTextMode: KeyboardMode = .zh9
    private var shifted = false
    private var capsLock = false

    // Composition state
    private var t9Digits = ""
    private var pinnedSyllables: [String] = []
    private var zh26Buffer = ""
    private var candidates: [MecabraCandidateItem] = []

    // UI containers
    private let axBanner = KeyButton(
        title: "⚠️ 点此开启「辅助功能」权限，开启后即可输入到备忘录并自动弹出 →",
        fontSize: 13,
        functionKey: false,
        warning: true
    )
    private var axBannerHeight: NSLayoutConstraint!
    private var headerTopGap: NSLayoutConstraint!
    private var axPollTimer: Timer?
    private let headerBar = NSView()
    private let compositionLabel = NSTextField(labelWithString: "")
    private let candidateScroll = NSScrollView()
    private let candidateStack = NSStackView()
    private let bodyContainer = NSView()
    private let modeBadge = NSTextField(labelWithString: "九宫格")
    private var shiftButton: KeyButton?
    private var letterButtons: [(Character, KeyButton)] = []
    private var zh9SidebarStack: NSStackView?
    private var zh9ClearButton: KeyButton?
    private let maxCompositionLen = 32

    var onDismiss: (() -> Void)?

    override init(frame frameRect: NSRect) {
        super.init(frame: frameRect)
        material = .hudWindow
        blendingMode = .behindWindow
        state = .active
        wantsLayer = true
        layer?.cornerRadius = 20
        layer?.masksToBounds = true
        layer?.borderWidth = 1
        layer?.borderColor = NSColor.separatorColor.withAlphaComponent(0.35).cgColor

        setupLayout()
        refreshCandidatesUI()
        rebuildBody()
        startAccessibilityWatcher()
    }

    deinit {
        axPollTimer?.invalidate()
    }

    private func startAccessibilityWatcher() {
        axBanner.onTap = {
            let opts = [kAXTrustedCheckOptionPrompt.takeUnretainedValue() as String: true] as CFDictionary
            _ = AXIsProcessTrustedWithOptions(opts)
            if let url = URL(string: "x-apple.systempreferences:com.apple.preference.security?Privacy_Accessibility") {
                NSWorkspace.shared.open(url)
            }
        }
        updateAccessibilityBanner()
        axPollTimer = Timer.scheduledTimer(withTimeInterval: 1.0, repeats: true) { [weak self] _ in
            self?.updateAccessibilityBanner()
        }
    }

    private func updateAccessibilityBanner() {
        let trusted = AXIsProcessTrusted()
        axBanner.isHidden = trusted
        axBannerHeight.constant = trusted ? 0 : 34
        headerTopGap.constant = trusted ? 0 : 4
    }

    required init?(coder: NSCoder) { fatalError() }

    private func setupLayout() {
        axBanner.translatesAutoresizingMaskIntoConstraints = false
        axBanner.layer?.cornerRadius = 10
        addSubview(axBanner)

        // Top bar: drag pill + composition preview + candidate bar + quick dismiss
        headerBar.translatesAutoresizingMaskIntoConstraints = false
        addSubview(headerBar)

        let dragPill = NSView()
        dragPill.wantsLayer = true
        dragPill.layer?.cornerRadius = 2.5
        dragPill.layer?.backgroundColor = NSColor.tertiaryLabelColor.cgColor
        dragPill.translatesAutoresizingMaskIntoConstraints = false
        headerBar.addSubview(dragPill)

        modeBadge.font = NSFont.systemFont(ofSize: 12, weight: .semibold)
        modeBadge.textColor = .secondaryLabelColor
        modeBadge.translatesAutoresizingMaskIntoConstraints = false
        headerBar.addSubview(modeBadge)

        compositionLabel.font = NSFont.monospacedSystemFont(ofSize: 14, weight: .semibold)
        compositionLabel.textColor = .systemBlue
        compositionLabel.translatesAutoresizingMaskIntoConstraints = false
        headerBar.addSubview(compositionLabel)

        candidateScroll.hasHorizontalScroller = false
        candidateScroll.hasVerticalScroller = false
        candidateScroll.drawsBackground = false
        candidateScroll.translatesAutoresizingMaskIntoConstraints = false

        candidateStack.orientation = .horizontal
        candidateStack.spacing = 6
        candidateStack.alignment = .centerY
        candidateStack.translatesAutoresizingMaskIntoConstraints = false

        let docView = NSView()
        docView.translatesAutoresizingMaskIntoConstraints = false
        docView.addSubview(candidateStack)
        candidateScroll.documentView = docView
        headerBar.addSubview(candidateScroll)

        bodyContainer.translatesAutoresizingMaskIntoConstraints = false
        addSubview(bodyContainer)

        let trustedNow = AXIsProcessTrusted()
        axBannerHeight = axBanner.heightAnchor.constraint(equalToConstant: trustedNow ? 0 : 34)
        headerTopGap = headerBar.topAnchor.constraint(equalTo: axBanner.bottomAnchor, constant: trustedNow ? 0 : 4)
        NSLayoutConstraint.activate([
            axBanner.topAnchor.constraint(equalTo: topAnchor, constant: 6),
            axBanner.leadingAnchor.constraint(equalTo: leadingAnchor, constant: 12),
            axBanner.trailingAnchor.constraint(equalTo: trailingAnchor, constant: -12),
            axBannerHeight,

            headerTopGap,
            headerBar.leadingAnchor.constraint(equalTo: leadingAnchor, constant: 12),
            headerBar.trailingAnchor.constraint(equalTo: trailingAnchor, constant: -12),
            headerBar.heightAnchor.constraint(equalToConstant: 56),

            dragPill.topAnchor.constraint(equalTo: headerBar.topAnchor, constant: 1),
            dragPill.centerXAnchor.constraint(equalTo: headerBar.centerXAnchor),
            dragPill.widthAnchor.constraint(equalToConstant: 46),
            dragPill.heightAnchor.constraint(equalToConstant: 5),

            modeBadge.topAnchor.constraint(equalTo: headerBar.topAnchor, constant: 1),
            modeBadge.leadingAnchor.constraint(equalTo: headerBar.leadingAnchor, constant: 2),

            compositionLabel.topAnchor.constraint(equalTo: headerBar.topAnchor, constant: 0),
            compositionLabel.leadingAnchor.constraint(equalTo: modeBadge.trailingAnchor, constant: 10),
            compositionLabel.trailingAnchor.constraint(lessThanOrEqualTo: headerBar.trailingAnchor),

            candidateScroll.topAnchor.constraint(equalTo: headerBar.topAnchor, constant: 19),
            candidateScroll.leadingAnchor.constraint(equalTo: headerBar.leadingAnchor),
            candidateScroll.trailingAnchor.constraint(equalTo: headerBar.trailingAnchor),
            candidateScroll.bottomAnchor.constraint(equalTo: headerBar.bottomAnchor),

            candidateStack.topAnchor.constraint(equalTo: docView.topAnchor),
            candidateStack.bottomAnchor.constraint(equalTo: docView.bottomAnchor),
            candidateStack.leadingAnchor.constraint(equalTo: docView.leadingAnchor),
            candidateStack.trailingAnchor.constraint(equalTo: docView.trailingAnchor),
            docView.heightAnchor.constraint(equalTo: candidateScroll.heightAnchor),

            bodyContainer.topAnchor.constraint(equalTo: headerBar.bottomAnchor, constant: 4),
            bodyContainer.leadingAnchor.constraint(equalTo: leadingAnchor, constant: 10),
            bodyContainer.trailingAnchor.constraint(equalTo: trailingAnchor, constant: -10),
            bodyContainer.bottomAnchor.constraint(equalTo: bottomAnchor, constant: -10)
        ])
    }

    func clearComposition() {
        t9Digits = ""
        pinnedSyllables = []
        zh26Buffer = ""
        candidates = []
        compositionLabel.stringValue = ""
        refreshCandidatesUI()
        if mode == .zh9 {
            refreshZh9Sidebar()
        }
    }

    func switchMode(_ next: KeyboardMode) {
        if mode != .sym { prevTextMode = mode }
        mode = next
        modeBadge.stringValue = next.shortLabel + (mecabra.isReady ? "" : " (无词库)")
        clearComposition()
        rebuildBody()
    }

    private func cycleTextMode() {
        switch mode {
        case .zh9: switchMode(.zh26)
        case .zh26: switchMode(.en26)
        case .en26: switchMode(.zh9)
        case .sym: switchMode(prevTextMode)
        }
    }

    // MARK: - Candidate Engine
    private func updateCandidates() {
        if mode == .zh9 {
            let pinnedLen = pinnedSyllables.reduce(0) { $0 + $1.count }
            let remDigits = String(t9Digits.dropFirst(min(pinnedLen, t9Digits.count)))
            let segs = t9.segment(digits: remDigits, pinned: pinnedSyllables, maxResults: 10)
            if let top = segs.first {
                compositionLabel.stringValue = top.spaced
            } else {
                compositionLabel.stringValue = t9Digits
            }
            candidates = mecabra.queryT9(segmentations: segs, limit: 36)
        } else if mode == .zh26 {
            compositionLabel.stringValue = zh26Buffer
            candidates = mecabra.query(pinyin: zh26Buffer, limit: 36)
        } else {
            compositionLabel.stringValue = ""
            candidates = []
        }
        refreshCandidatesUI()
        if mode == .zh9 {
            refreshZh9Sidebar()
        }
    }

    private func refreshCandidatesUI() {
        for v in candidateStack.arrangedSubviews {
            candidateStack.removeArrangedSubview(v)
            v.removeFromSuperview()
        }
        if candidates.isEmpty {
            // Show quick toolbar when no composition is active
            let quick: [(String, () -> Void)] = [
                ("九宫格", { [weak self] in self?.switchMode(.zh9) }),
                ("拼26键", { [weak self] in self?.switchMode(.zh26) }),
                ("English", { [weak self] in self?.switchMode(.en26) }),
                ("符/数", { [weak self] in self?.switchMode(.sym) }),
                ("全选", { KeySender.sendKeyCode(0, flags: .maskCommand) }),
                ("复制", { KeySender.sendKeyCode(8, flags: .maskCommand) }),
                ("粘贴", { KeySender.sendKeyCode(9, flags: .maskCommand) }),
                ("撤销", { KeySender.sendKeyCode(6, flags: .maskCommand) }),
                ("←", { KeySender.sendKeyCode(KeySender.kLeft) }),
                ("→", { KeySender.sendKeyCode(KeySender.kRight) })
            ]
            for (title, action) in quick {
                let isCur = (title == "九宫格" && mode == .zh9) ||
                            (title == "拼26键" && mode == .zh26) ||
                            (title == "English" && mode == .en26) ||
                            (title == "符/数" && mode == .sym)
                let btn = KeyButton(title: title, fontSize: 13, functionKey: true, accent: isCur, onTap: action)
                btn.translatesAutoresizingMaskIntoConstraints = false
                btn.widthAnchor.constraint(greaterThanOrEqualToConstant: 56).isActive = true
                btn.heightAnchor.constraint(equalToConstant: 32).isActive = true
                candidateStack.addArrangedSubview(btn)
            }
            return
        }

        for (idx, item) in candidates.enumerated() {
            let btn = KeyButton(title: item.surface, fontSize: 19, functionKey: false, accent: idx == 0) { [weak self] in
                self?.commitCandidate(item)
            }
            btn.translatesAutoresizingMaskIntoConstraints = false
            let w = max(48, CGFloat(item.surface.count) * 22 + 22)
            btn.widthAnchor.constraint(equalToConstant: w).isActive = true
            btn.heightAnchor.constraint(equalToConstant: 34).isActive = true
            candidateStack.addArrangedSubview(btn)
        }
    }

    private func commitCandidate(_ item: MecabraCandidateItem) {
        guard KeySender.sendUnicode(item.surface) else {
            updateAccessibilityBanner()
            return
        }
        let consumed = item.analysis.lowercased().filter { $0 >= "a" && $0 <= "z" }.count
        if mode == .zh9 {
            if consumed >= t9Digits.count || consumed == 0 {
                clearComposition()
            } else {
                t9Digits = String(t9Digits.dropFirst(consumed))
                pinnedSyllables = []
                updateCandidates()
            }
        } else if mode == .zh26 {
            if consumed >= zh26Buffer.count || consumed == 0 {
                clearComposition()
            } else {
                zh26Buffer = String(zh26Buffer.dropFirst(consumed))
                updateCandidates()
            }
        }
    }

    private func handleBackspace() {
        if mode == .zh9 && !t9Digits.isEmpty {
            let pinnedLen = pinnedSyllables.reduce(0) { $0 + $1.count }
            if t9Digits.count <= pinnedLen && !pinnedSyllables.isEmpty {
                pinnedSyllables.removeLast()
            } else {
                t9Digits.removeLast()
            }
            if t9Digits.isEmpty {
                clearComposition()
            } else {
                updateCandidates()
            }
        } else if mode == .zh26 && !zh26Buffer.isEmpty {
            zh26Buffer.removeLast()
            if zh26Buffer.isEmpty {
                clearComposition()
            } else {
                updateCandidates()
            }
        } else {
            KeySender.sendKeyCode(KeySender.kBackspace)
        }
    }

    private func handleSpace() {
        if let first = candidates.first {
            commitCandidate(first)
        } else {
            KeySender.sendKeyCode(KeySender.kSpace)
        }
    }

    private func handleReturn() {
        if mode == .zh26 && !zh26Buffer.isEmpty {
            if KeySender.sendUnicode(zh26Buffer) {
                clearComposition()
            } else {
                updateAccessibilityBanner()
            }
        } else if mode == .zh9 && !t9Digits.isEmpty {
            if let first = candidates.first {
                commitCandidate(first)
            } else if KeySender.sendUnicode(t9Digits) {
                clearComposition()
            } else {
                updateAccessibilityBanner()
            }
        } else {
            KeySender.sendKeyCode(KeySender.kReturn)
        }
    }

    // MARK: - Layouts
    private func rebuildBody() {
        for sub in bodyContainer.subviews { sub.removeFromSuperview() }
        letterButtons = []
        shiftButton = nil
        zh9SidebarStack = nil
        zh9ClearButton = nil

        switch mode {
        case .zh9: buildZh9Body()
        case .zh26: buildQwertyBody(chinese: true)
        case .en26: buildQwertyBody(chinese: false)
        case .sym: buildSymbolsBody()
        }
    }

    private func refreshZh9Sidebar() {
        guard let leftStack = zh9SidebarStack else { return }
        for v in leftStack.arrangedSubviews {
            leftStack.removeArrangedSubview(v)
            v.removeFromSuperview()
        }
        zh9ClearButton?.setTitle(t9Digits.isEmpty ? "Tab" : "重输")
        if t9Digits.isEmpty {
            for punct in ["，", "。", "？", "！", "、", "："] {
                let b = KeyButton(title: punct, fontSize: 19, functionKey: true) {
                    KeySender.sendUnicode(punct)
                }
                b.translatesAutoresizingMaskIntoConstraints = false
                b.heightAnchor.constraint(equalToConstant: 36).isActive = true
                leftStack.addArrangedSubview(b)
            }
        } else {
            let pinnedLen = pinnedSyllables.reduce(0) { $0 + $1.count }
            let rem = String(t9Digits.dropFirst(min(pinnedLen, t9Digits.count)))
            let syls = t9.sidebarSyllables(for: rem)
            for s in syls {
                let b = KeyButton(title: s, fontSize: 17, functionKey: true) { [weak self] in
                    guard let self = self else { return }
                    self.pinnedSyllables.append(s)
                    self.updateCandidates()
                }
                b.translatesAutoresizingMaskIntoConstraints = false
                b.heightAnchor.constraint(equalToConstant: 36).isActive = true
                leftStack.addArrangedSubview(b)
            }
        }
    }

    private func buildZh9Body() {
        let root = NSStackView()
        root.orientation = .horizontal
        root.spacing = 8
        root.distribution = .fill
        root.translatesAutoresizingMaskIntoConstraints = false
        bodyContainer.addSubview(root)
        NSLayoutConstraint.activate([
            root.topAnchor.constraint(equalTo: bodyContainer.topAnchor),
            root.bottomAnchor.constraint(equalTo: bodyContainer.bottomAnchor),
            root.leadingAnchor.constraint(equalTo: bodyContainer.leadingAnchor),
            root.trailingAnchor.constraint(equalTo: bodyContainer.trailingAnchor)
        ])

        // 1. Left Sidebar (Pinyin Syllables when typing, Quick Punctuation when idle)
        let leftScroll = NSScrollView()
        leftScroll.hasVerticalScroller = false
        leftScroll.drawsBackground = false
        leftScroll.translatesAutoresizingMaskIntoConstraints = false
        leftScroll.widthAnchor.constraint(equalToConstant: 96).isActive = true

        let leftStack = NSStackView()
        leftStack.orientation = .vertical
        leftStack.spacing = 6
        leftStack.translatesAutoresizingMaskIntoConstraints = false
        let leftDoc = NSView()
        leftDoc.translatesAutoresizingMaskIntoConstraints = false
        leftDoc.addSubview(leftStack)
        leftScroll.documentView = leftDoc
        NSLayoutConstraint.activate([
            leftStack.topAnchor.constraint(equalTo: leftDoc.topAnchor),
            leftStack.bottomAnchor.constraint(equalTo: leftDoc.bottomAnchor),
            leftStack.leadingAnchor.constraint(equalTo: leftDoc.leadingAnchor),
            leftStack.trailingAnchor.constraint(equalTo: leftDoc.trailingAnchor),
            leftDoc.widthAnchor.constraint(equalTo: leftScroll.widthAnchor)
        ])

        zh9SidebarStack = leftStack
        refreshZh9Sidebar()
        root.addArrangedSubview(leftScroll)

        // 2. Center 3x3 T9 Grid + Bottom Bar
        let centerCol = NSStackView()
        centerCol.orientation = .vertical
        centerCol.spacing = 7
        centerCol.distribution = .fillEqually
        centerCol.translatesAutoresizingMaskIntoConstraints = false

        let gridRows: [[(String, String, String)]] = [
            [("1", "，。?!", "1"), ("2", "ABC", "2"), ("3", "DEF", "3")],
            [("4", "GHI", "4"), ("5", "JKL", "5"), ("6", "MNO", "6")],
            [("7", "PQRS", "7"), ("8", "TUV", "8"), ("9", "WXYZ", "9")]
        ]
        for row in gridRows {
            let rStack = NSStackView()
            rStack.orientation = .horizontal
            rStack.spacing = 7
            rStack.distribution = .fillEqually
            for (num, sub, dig) in row {
                let b = KeyButton(title: sub, sub: num, fontSize: 18, subFontSize: 11) { [weak self] in
                    guard let self = self else { return }
                    if dig == "1" {
                        if let first = self.candidates.first {
                            self.commitCandidate(first)
                        }
                        KeySender.sendUnicode("，")
                    } else if self.t9Digits.count < self.maxCompositionLen {
                        self.t9Digits.append(dig)
                        self.updateCandidates()
                    }
                }
                rStack.addArrangedSubview(b)
            }
            centerCol.addArrangedSubview(rStack)
        }

        // Bottom control row
        let botRow = NSStackView()
        botRow.orientation = .horizontal
        botRow.spacing = 7
        botRow.distribution = .fillProportionally

        let symBtn = KeyButton(title: "123", fontSize: 16, functionKey: true) { [weak self] in self?.switchMode(.sym) }
        let modeBtn = KeyButton(title: "🌐 26键", fontSize: 15, functionKey: true) { [weak self] in self?.cycleTextMode() }
        let spaceBtn = KeyButton(title: "空格", fontSize: 16) { [weak self] in self?.handleSpace() }
        let hideBtn = KeyButton(title: "收起 ⌄", fontSize: 15, functionKey: true) { [weak self] in self?.onDismiss?() }

        symBtn.widthAnchor.constraint(equalToConstant: 82).isActive = true
        modeBtn.widthAnchor.constraint(equalToConstant: 96).isActive = true
        hideBtn.widthAnchor.constraint(equalToConstant: 88).isActive = true

        botRow.addArrangedSubview(symBtn)
        botRow.addArrangedSubview(modeBtn)
        botRow.addArrangedSubview(spaceBtn)
        botRow.addArrangedSubview(hideBtn)
        centerCol.addArrangedSubview(botRow)
        root.addArrangedSubview(centerCol)

        // 3. Right Action Column
        let rightCol = NSStackView()
        rightCol.orientation = .vertical
        rightCol.spacing = 7
        rightCol.distribution = .fillEqually
        rightCol.translatesAutoresizingMaskIntoConstraints = false
        rightCol.widthAnchor.constraint(equalToConstant: 102).isActive = true

        let bkspBtn = KeyButton(title: "⌫", fontSize: 22, functionKey: true, repeatable: true) { [weak self] in
            self?.handleBackspace()
        }
        let clearBtn = KeyButton(title: t9Digits.isEmpty ? "Tab" : "重输", fontSize: 16, functionKey: true) { [weak self] in
            guard let self = self else { return }
            if self.t9Digits.isEmpty {
                KeySender.sendKeyCode(KeySender.kTab)
            } else {
                self.clearComposition()
            }
        }
        zh9ClearButton = clearBtn
        let engBtn = KeyButton(title: "中/英", fontSize: 15, functionKey: true) { [weak self] in
            self?.switchMode(.en26)
        }
        let retBtn = KeyButton(title: "换行", fontSize: 17, accent: true) { [weak self] in
            self?.handleReturn()
        }
        rightCol.addArrangedSubview(bkspBtn)
        rightCol.addArrangedSubview(clearBtn)
        rightCol.addArrangedSubview(engBtn)
        rightCol.addArrangedSubview(retBtn)
        root.addArrangedSubview(rightCol)
    }

    private func buildQwertyBody(chinese: Bool) {
        let rows: [[Character]] = [
            Array("qwertyuiop"),
            Array("asdfghjkl"),
            Array("zxcvbnm")
        ]
        let col = NSStackView()
        col.orientation = .vertical
        col.spacing = 7
        col.distribution = .fillEqually
        col.translatesAutoresizingMaskIntoConstraints = false
        bodyContainer.addSubview(col)
        NSLayoutConstraint.activate([
            col.topAnchor.constraint(equalTo: bodyContainer.topAnchor),
            col.bottomAnchor.constraint(equalTo: bodyContainer.bottomAnchor),
            col.leadingAnchor.constraint(equalTo: bodyContainer.leadingAnchor),
            col.trailingAnchor.constraint(equalTo: bodyContainer.trailingAnchor)
        ])

        for (rIdx, letters) in rows.enumerated() {
            let row = NSStackView()
            row.orientation = .horizontal
            row.spacing = 6
            row.distribution = .fillEqually

            if rIdx == 2 {
                let sBtn = KeyButton(title: capsLock ? "⇪" : "⇧", fontSize: 20, functionKey: true) { [weak self] in
                    guard let self = self else { return }
                    if self.shifted && !self.capsLock {
                        self.capsLock = true
                    } else if self.capsLock {
                        self.capsLock = false
                        self.shifted = false
                    } else {
                        self.shifted = true
                    }
                    self.updateShiftVisuals()
                }
                shiftButton = sBtn
                sBtn.isHighlightedKey = shifted || capsLock
                row.addArrangedSubview(sBtn)
            }

            for ch in letters {
                let display = (!chinese && (shifted || capsLock)) ? String(ch).uppercased() : String(ch)
                let btn = KeyButton(title: display, fontSize: 20) { [weak self] in
                    guard let self = self else { return }
                    if chinese {
                        if self.zh26Buffer.count < self.maxCompositionLen {
                            self.zh26Buffer.append(ch)
                            self.updateCandidates()
                        }
                    } else {
                        let isUp = self.shifted || self.capsLock
                        KeySender.sendLetter(ch, shifted: isUp)
                        if self.shifted && !self.capsLock {
                            self.shifted = false
                            self.updateShiftVisuals()
                        }
                    }
                }
                letterButtons.append((ch, btn))
                row.addArrangedSubview(btn)
            }

            if rIdx == 2 {
                let bksp = KeyButton(title: "⌫", fontSize: 20, functionKey: true, repeatable: true) { [weak self] in
                    self?.handleBackspace()
                }
                row.addArrangedSubview(bksp)
            }
            col.addArrangedSubview(row)
        }

        // Bottom row
        let bot = NSStackView()
        bot.orientation = .horizontal
        bot.spacing = 6
        bot.distribution = .fillProportionally

        let symBtn = KeyButton(title: "123", fontSize: 16, functionKey: true) { [weak self] in self?.switchMode(.sym) }
        let modeBtn = KeyButton(title: chinese ? "🌐 英文" : "🌐 九宫格", fontSize: 15, functionKey: true) { [weak self] in
            self?.cycleTextMode()
        }
        let commaBtn = KeyButton(title: chinese ? "，" : ",", fontSize: 18, functionKey: true) {
            KeySender.sendUnicode(chinese ? "，" : ",")
        }
        let spaceBtn = KeyButton(title: chinese ? "空格 (拼音)" : "Space", fontSize: 16) { [weak self] in
            self?.handleSpace()
        }
        let dotBtn = KeyButton(title: chinese ? "。" : ".", fontSize: 18, functionKey: true) {
            KeySender.sendUnicode(chinese ? "。" : ".")
        }
        let retBtn = KeyButton(title: chinese ? "换行" : "Return", fontSize: 16, accent: true) { [weak self] in
            self?.handleReturn()
        }
        let hideBtn = KeyButton(title: "收起 ⌄", fontSize: 15, functionKey: true) { [weak self] in self?.onDismiss?() }

        symBtn.widthAnchor.constraint(equalToConstant: 72).isActive = true
        modeBtn.widthAnchor.constraint(equalToConstant: 96).isActive = true
        commaBtn.widthAnchor.constraint(equalToConstant: 56).isActive = true
        dotBtn.widthAnchor.constraint(equalToConstant: 56).isActive = true
        retBtn.widthAnchor.constraint(equalToConstant: 96).isActive = true
        hideBtn.widthAnchor.constraint(equalToConstant: 82).isActive = true

        for v in [symBtn, modeBtn, commaBtn, spaceBtn, dotBtn, retBtn, hideBtn] {
            bot.addArrangedSubview(v)
        }
        col.addArrangedSubview(bot)
    }

    private func updateShiftVisuals() {
        shiftButton?.setTitle(capsLock ? "⇪" : "⇧")
        shiftButton?.isHighlightedKey = shifted || capsLock
        let up = (mode == .en26) && (shifted || capsLock)
        for (ch, btn) in letterButtons {
            btn.setTitle(up ? String(ch).uppercased() : String(ch))
        }
    }

    private func buildSymbolsBody() {
        let rows: [[String]] = [
            ["1", "2", "3", "4", "5", "6", "7", "8", "9", "0"],
            ["-", "/", ":", ";", "(", ")", "￥", "@", "\"", "。",],
            ["，", "、", "？", "！", ".", "_", "#", "%", "+", "="]
        ]
        let col = NSStackView()
        col.orientation = .vertical
        col.spacing = 7
        col.distribution = .fillEqually
        col.translatesAutoresizingMaskIntoConstraints = false
        bodyContainer.addSubview(col)
        NSLayoutConstraint.activate([
            col.topAnchor.constraint(equalTo: bodyContainer.topAnchor),
            col.bottomAnchor.constraint(equalTo: bodyContainer.bottomAnchor),
            col.leadingAnchor.constraint(equalTo: bodyContainer.leadingAnchor),
            col.trailingAnchor.constraint(equalTo: bodyContainer.trailingAnchor)
        ])

        for rowChars in rows {
            let row = NSStackView()
            row.orientation = .horizontal
            row.spacing = 6
            row.distribution = .fillEqually
            for ch in rowChars {
                let b = KeyButton(title: ch, fontSize: 19) {
                    KeySender.sendUnicode(ch)
                }
                row.addArrangedSubview(b)
            }
            col.addArrangedSubview(row)
        }

        let bot = NSStackView()
        bot.orientation = .horizontal
        bot.spacing = 6
        bot.distribution = .fillEqually

        let backBtn = KeyButton(title: "返回", fontSize: 16, functionKey: true) { [weak self] in
            guard let self = self else { return }
            self.switchMode(self.prevTextMode)
        }
        let escBtn = KeyButton(title: "Esc", fontSize: 15, functionKey: true) { KeySender.sendKeyCode(KeySender.kEscape) }
        let upBtn = KeyButton(title: "↑", fontSize: 18, functionKey: true, repeatable: true) { KeySender.sendKeyCode(KeySender.kUp) }
        let downBtn = KeyButton(title: "↓", fontSize: 18, functionKey: true, repeatable: true) { KeySender.sendKeyCode(KeySender.kDown) }
        let leftBtn = KeyButton(title: "←", fontSize: 18, functionKey: true, repeatable: true) { KeySender.sendKeyCode(KeySender.kLeft) }
        let rightBtn = KeyButton(title: "→", fontSize: 18, functionKey: true, repeatable: true) { KeySender.sendKeyCode(KeySender.kRight) }
        let bkspBtn = KeyButton(title: "⌫", fontSize: 20, functionKey: true, repeatable: true) { KeySender.sendKeyCode(KeySender.kBackspace) }
        let retBtn = KeyButton(title: "换行", fontSize: 16, accent: true) { KeySender.sendKeyCode(KeySender.kReturn) }
        let hideBtn = KeyButton(title: "收起 ⌄", fontSize: 15, functionKey: true) { [weak self] in self?.onDismiss?() }

        for v in [backBtn, escBtn, leftBtn, upBtn, downBtn, rightBtn, bkspBtn, retBtn, hideBtn] {
            bot.addArrangedSubview(v)
        }
        col.addArrangedSubview(bot)
    }
}
