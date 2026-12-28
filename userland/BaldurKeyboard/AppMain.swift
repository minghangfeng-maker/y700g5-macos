// SPDX-License-Identifier: BSD-2-Clause-Patent
// BaldurKeyboard.app entry point: floating non-activating tablet keyboard panel,
// draggable quick-toggle pill, menu bar item, and automatic text-field popup.
import Cocoa

final class NonActivatingPanel: NSPanel {
    override var canBecomeKey: Bool { false }
    override var canBecomeMain: Bool { false }
}

final class TriggerPillView: NSVisualEffectView {
    var onTap: (() -> Void)?
    private var dragStart: NSPoint = .zero
    private var moved = false

    override init(frame frameRect: NSRect) {
        super.init(frame: frameRect)
        material = .hudWindow
        blendingMode = .behindWindow
        state = .active
        wantsLayer = true
        layer?.cornerRadius = 24
        layer?.masksToBounds = true
        layer?.borderWidth = 1
        layer?.borderColor = NSColor.separatorColor.withAlphaComponent(0.45).cgColor

        let lbl = NSTextField(labelWithString: "⌨️")
        lbl.font = NSFont.systemFont(ofSize: 22)
        lbl.alignment = .center
        lbl.translatesAutoresizingMaskIntoConstraints = false
        addSubview(lbl)
        NSLayoutConstraint.activate([
            lbl.centerXAnchor.constraint(equalTo: centerXAnchor),
            lbl.centerYAnchor.constraint(equalTo: centerYAnchor)
        ])
    }

    required init?(coder: NSCoder) { fatalError() }
    override func acceptsFirstMouse(for event: NSEvent?) -> Bool { true }

    override func mouseDown(with event: NSEvent) {
        dragStart = NSEvent.mouseLocation
        moved = false
    }

    override func mouseDragged(with event: NSEvent) {
        let now = NSEvent.mouseLocation
        let dx = now.x - dragStart.x
        let dy = now.y - dragStart.y
        if hypot(dx, dy) > 6 { moved = true }
        if moved, let win = window {
            var o = win.frame.origin
            o.x += dx
            o.y += dy
            win.setFrameOrigin(o)
            dragStart = now
        }
    }

    override func mouseUp(with event: NSEvent) {
        if !moved {
            onTap?()
        }
    }
}

final class AppDelegate: NSObject, NSApplicationDelegate {
    private var panel: NonActivatingPanel!
    private var keyboardView: KeyboardContentView!
    private var pillPanel: NonActivatingPanel!
    private var statusItem: NSStatusItem!
    private let focusWatcher = FocusWatcher()
    private var isVisible = false

    func applicationDidFinishLaunching(_ notification: Notification) {
        NSApp.setActivationPolicy(.accessory)
        let opts = [kAXTrustedCheckOptionPrompt.takeUnretainedValue() as String: true] as CFDictionary
        let trusted = AXIsProcessTrustedWithOptions(opts)
        NSLog("BaldurKeyboard: launched (axTrusted=%d)", trusted ? 1 : 0)
        setupKeyboardPanel()
        setupTriggerPill()
        setupStatusBar()
        setupFocusWatcher()

        NotificationCenter.default.addObserver(
            self,
            selector: #selector(repositionForScreen),
            name: NSApplication.didChangeScreenParametersNotification,
            object: nil
        )
        // Show immediately on launch so the user sees it right away.
        showKeyboard()
    }

    private func keyboardSizeForScreen(_ screen: NSScreen) -> NSSize {
        let vf = screen.visibleFrame
        let w = min(max(vf.width * 0.72, 640), 960)
        let h = min(max(vf.height * 0.36, 310), 368)
        return NSSize(width: floor(w), height: floor(h))
    }

    private func setupKeyboardPanel() {
        let screen = NSScreen.main ?? NSScreen.screens.first!
        let sz = keyboardSizeForScreen(screen)
        let vf = screen.visibleFrame
        let rect = NSRect(x: vf.midX - sz.width / 2, y: vf.minY + 12, width: sz.width, height: sz.height)

        panel = NonActivatingPanel(
            contentRect: rect,
            styleMask: [.borderless, .nonactivatingPanel],
            backing: .buffered,
            defer: false
        )
        panel.isOpaque = false
        panel.backgroundColor = .clear
        panel.hasShadow = true
        panel.level = .statusBar
        panel.isMovableByWindowBackground = true
        panel.hidesOnDeactivate = false
        panel.collectionBehavior = [.canJoinAllSpaces, .fullScreenAuxiliary, .ignoresCycle]

        keyboardView = KeyboardContentView(frame: NSRect(origin: .zero, size: sz))
        keyboardView.autoresizingMask = [.width, .height]
        keyboardView.onDismiss = { [weak self] in
            self?.focusWatcher.markUserDismissed()
            self?.hideKeyboard()
        }
        panel.contentView = keyboardView
    }

    private func setupTriggerPill() {
        let screen = NSScreen.main ?? NSScreen.screens.first!
        let vf = screen.visibleFrame
        let rect = NSRect(x: vf.maxX - 66, y: vf.minY + 26, width: 52, height: 48)
        pillPanel = NonActivatingPanel(
            contentRect: rect,
            styleMask: [.borderless, .nonactivatingPanel],
            backing: .buffered,
            defer: false
        )
        pillPanel.isOpaque = false
        pillPanel.backgroundColor = .clear
        pillPanel.hasShadow = true
        pillPanel.level = .statusBar
        pillPanel.hidesOnDeactivate = false
        pillPanel.collectionBehavior = [.canJoinAllSpaces, .fullScreenAuxiliary, .ignoresCycle]

        let pill = TriggerPillView(frame: NSRect(origin: .zero, size: rect.size))
        pill.onTap = { [weak self] in self?.toggleKeyboard() }
        pillPanel.contentView = pill
        pillPanel.orderFrontRegardless()
    }

    private func setupStatusBar() {
        statusItem = NSStatusBar.system.statusItem(withLength: NSStatusItem.variableLength)
        statusItem.button?.title = "⌨️"
        let menu = NSMenu()
        menu.addItem(NSMenuItem(title: "显示 / 收起触屏键盘", action: #selector(menuToggle), keyEquivalent: ""))
        menu.addItem(NSMenuItem.separator())
        menu.addItem(NSMenuItem(title: "中文九宫格", action: #selector(menuZh9), keyEquivalent: ""))
        menu.addItem(NSMenuItem(title: "中文 26 键", action: #selector(menuZh26), keyEquivalent: ""))
        menu.addItem(NSMenuItem(title: "English 26 键", action: #selector(menuEn26), keyEquivalent: ""))
        menu.addItem(NSMenuItem.separator())
        let autoItem = NSMenuItem(title: "点输入框自动弹出", action: #selector(menuToggleAuto(_:)), keyEquivalent: "")
        autoItem.state = .on
        menu.addItem(autoItem)
        menu.addItem(NSMenuItem.separator())
        menu.addItem(NSMenuItem(title: "退出 BaldurKeyboard", action: #selector(menuQuit), keyEquivalent: "q"))
        statusItem.menu = menu
    }

    private func setupFocusWatcher() {
        focusWatcher.onShouldShow = { [weak self] in
            self?.showKeyboard()
        }
        focusWatcher.onFocusChanged = { [weak self] in
            self?.keyboardView.clearComposition()
        }
        focusWatcher.start()
    }

    @objc private func repositionForScreen() {
        guard let screen = NSScreen.main ?? NSScreen.screens.first else { return }
        let sz = keyboardSizeForScreen(screen)
        let vf = screen.visibleFrame
        panel.setFrame(NSRect(x: vf.midX - sz.width / 2, y: vf.minY + 12, width: sz.width, height: sz.height), display: true)
        pillPanel.setFrameOrigin(NSPoint(x: vf.maxX - 66, y: vf.minY + 26))
    }

    func showKeyboard() {
        if !isVisible {
            repositionForScreen()
            panel.orderFrontRegardless()
            isVisible = true
        }
    }

    func hideKeyboard() {
        panel.orderOut(nil)
        isVisible = false
    }

    func toggleKeyboard() {
        if isVisible {
            focusWatcher.markUserDismissed()
            hideKeyboard()
        } else {
            showKeyboard()
        }
    }

    @objc private func menuToggle() { toggleKeyboard() }
    @objc private func menuZh9() { keyboardView.switchMode(.zh9); showKeyboard() }
    @objc private func menuZh26() { keyboardView.switchMode(.zh26); showKeyboard() }
    @objc private func menuEn26() { keyboardView.switchMode(.en26); showKeyboard() }
    @objc private func menuToggleAuto(_ sender: NSMenuItem) {
        focusWatcher.enabled.toggle()
        sender.state = focusWatcher.enabled ? .on : .off
    }
    @objc private func menuQuit() { NSApp.terminate(nil) }
}

@main
struct BaldurKeyboardEntry {
    static var keepAliveDelegate: AppDelegate?
    static func main() {
        let app = NSApplication.shared
        let delegate = AppDelegate()
        keepAliveDelegate = delegate
        app.delegate = delegate
        app.run()
    }
}
