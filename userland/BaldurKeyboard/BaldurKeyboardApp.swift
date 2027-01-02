// SPDX-License-Identifier: BSD-2-Clause-Patent
// BaldurKeyboard v2 — Zero-TCC iPadOS Liquid Glass Virtual Keyboard for BALDUR (Y700 Gen 5).
//
// Entry point (`@main`, LSUIElement = true, menu bar icon `keyboard.fill`):
//   - Starts BaldurHidBridge (0x1af4:0x544b Feature Report ID 7 + 0x1af4:0x5453 TouchScreen edge)
//   - Runs BaldurKeyboardController (non-activating Liquid Glass docked/floating/split panel)
//   - Runs BaldurFocusMonitor (Layer 0 manual typing requires ZERO TCC; Layer 1 auto-popup activates
//     automatically when Accessibility permission is granted)
//   - Cleanly clears all held keys & direct-touch rects on SIGTERM / SIGINT / applicationWillTerminate

import AppKit
import ApplicationServices
import Darwin
import Foundation

@available(macOS 26.0, *)
@MainActor
final class BaldurAppDelegate: NSObject, NSApplicationDelegate, NSMenuDelegate {
    private let bridge = BaldurHidBridge()
    private var keyboard: BaldurKeyboardController!
    private var focusMonitor: BaldurFocusMonitor!
    private var statusItem: NSStatusItem?
    private var statusMenu: NSMenu?
    private var sigTermSource: DispatchSourceSignal?
    private var sigIntSource: DispatchSourceSignal?

    func applicationDidFinishLaunching(_ notification: Notification) {
        NSApp.setActivationPolicy(.accessory)

        keyboard = BaldurKeyboardController(bridge: bridge)
        focusMonitor = BaldurFocusMonitor(keyboard: keyboard, bridge: bridge)
        keyboard.focusMonitor = focusMonitor

        keyboard.onAutoPopupSettingChanged = { [weak self] _ in
            self?.focusMonitor.refreshSettingAndTrust()
        }
        keyboard.onManualDismiss = { [weak self] in
            self?.focusMonitor.noteManualDismiss()
        }
        keyboard.onVisibilityChanged = { [weak self] _ in
            self?.updateStatusIcon()
        }
        focusMonitor.onSessionStateChanged = { [weak self] state in
            guard let self else { return }
            if baldurIsLoginWindowMode && state == .unlocked {
                baldurKbdPerfLog("[baldur-kbd] loginwindow session unlocked; terminating cleanly for Aqua agent")
                NSApp.terminate(nil)
                return
            }
            self.keyboard.handleSessionLockChanged(state: state)
        }

        bridge.onStateChanged = { [weak self] in
            Task { @MainActor [weak self] in
                self?.updateStatusIcon()
            }
        }
        bridge.onExternalInputDeviceChanged = { [weak self] hasKeyboard, hasMouse in
            Task { @MainActor [weak self] in
                self?.keyboard.notifyExternalInputDeviceChanged(hasKeyboard: hasKeyboard, hasMouse: hasMouse)
                self?.updateStatusIcon()
            }
        }
        bridge.onToggleKeyboardRequested = { [weak self] in
            Task { @MainActor [weak self] in
                self?.keyboard.toggle()
            }
        }

        bridge.start()
        keyboard.start()
        focusMonitor.start()

        if !baldurIsLoginWindowMode {
            setupMenuBar()
        }
        installSignalHandlers()

        if !baldurIsLoginWindowMode && !AXIsProcessTrusted() {
            let opts = [kAXTrustedCheckOptionPrompt.takeUnretainedValue() as String: true] as CFDictionary
            _ = AXIsProcessTrustedWithOptions(opts)
        }

        baldurKbdPerfLog("[baldur-kbd] started hidConnected=\(bridge.hidConnected ? 1 : 0) trusted=\(AXIsProcessTrusted() ? 1 : 0) extKbd=\(bridge.hasExternalHardwareKeyboard ? 1 : 0) extMouse=\(bridge.hasExternalHardwareMouse ? 1 : 0) loginWindow=\(baldurIsLoginWindowMode ? 1 : 0)")
    }

    func applicationWillTerminate(_ notification: Notification) {
        focusMonitor?.stop()
        keyboard?.stop()
        bridge.stop()
    }

    // MARK: - Signal Handlers (Clean Exit -> Clear All Keys & Direct Rect)

    private func installSignalHandlers() {
        signal(SIGTERM, SIG_IGN)
        let term = DispatchSource.makeSignalSource(signal: SIGTERM, queue: .main)
        term.setEventHandler {
            NSApp.terminate(nil)
        }
        term.resume()
        sigTermSource = term

        signal(SIGINT, SIG_IGN)
        let intr = DispatchSource.makeSignalSource(signal: SIGINT, queue: .main)
        intr.setEventHandler {
            NSApp.terminate(nil)
        }
        intr.resume()
        sigIntSource = intr
    }

    // MARK: - Menu Bar UI

    private func setupMenuBar() {
        let item = NSStatusBar.system.statusItem(withLength: NSStatusItem.variableLength)
        statusItem = item
        updateStatusIcon()

        let menu = NSMenu()
        menu.delegate = self
        statusMenu = menu
        item.menu = menu
    }

    private func updateStatusIcon() {
        guard let btn = statusItem?.button else { return }
        let symName = keyboard?.isVisible == true ? "keyboard.fill" : "keyboard"
        let img = NSImage(systemSymbolName: symName, accessibilityDescription: "BaldurKeyboard")
        img?.isTemplate = true
        btn.image = img
        btn.toolTip = bridge.hidConnected
            ? "BaldurKeyboard · 内核虚拟键盘 HID 已连接"
            : "BaldurKeyboard · 内核虚拟键盘 HID 未连接 (0x1af4:0x544b)"
    }

    func menuNeedsUpdate(_ menu: NSMenu) {
        menu.removeAllItems()

        // 1. Toggle show/hide
        let toggleTitle = keyboard.isVisible ? "隐藏键盘" : "显示键盘"
        let toggleItem = NSMenuItem(title: toggleTitle, action: #selector(toggleKeyboardAction), keyEquivalent: "")
        toggleItem.target = self
        menu.addItem(toggleItem)

        menu.addItem(.separator())

        // 2. Presentation mode (Docked / Floating / Split)
        let layoutHeader = NSMenuItem(title: "键盘布局", action: nil, keyEquivalent: "")
        layoutHeader.isEnabled = false
        menu.addItem(layoutHeader)

        let modes: [(BaldurKeyboardPresentationMode, String)] = [
            (.docked,   "贴底全宽 (Docked)"),
            (.floating, "悬浮迷你 (Floating)"),
            (.split,    "分体拇指 (Split)"),
        ]
        for (mode, label) in modes {
            let mi = NSMenuItem(title: label, action: #selector(selectPresentationMode(_:)), keyEquivalent: "")
            mi.target = self
            mi.tag = mode.rawValue
            mi.state = (keyboard.presentationMode == mode) ? .on : .off
            menu.addItem(mi)
        }

        // Landscape layout style submenu
        let landSub = NSMenu()
        for style in BaldurLandscapeLayoutStyle.allCases {
            let si = NSMenuItem(title: style.label, action: #selector(selectLandscapeStyle(_:)), keyEquivalent: "")
            si.target = self
            si.tag = style.rawValue
            si.state = (keyboard.landscapeLayoutStyle == style) ? .on : .off
            landSub.addItem(si)
        }
        let landItem = NSMenuItem(title: "横屏按键布局", action: nil, keyEquivalent: "")
        landItem.submenu = landSub
        menu.addItem(landItem)

        // Theme submenu
        let themeSub = NSMenu()
        for tm in BaldurKeyboardThemeMode.allCases {
            let ti = NSMenuItem(title: tm.label, action: #selector(selectThemeMode(_:)), keyEquivalent: "")
            ti.target = self
            ti.tag = tm.rawValue
            ti.state = (keyboard.themeMode == tm) ? .on : .off
            themeSub.addItem(ti)
        }
        let themeItem = NSMenuItem(title: "外观主题", action: nil, keyEquivalent: "")
        themeItem.submenu = themeSub
        menu.addItem(themeItem)

        menu.addItem(.separator())

        // 3. Behavior toggles
        let capsuleItem = NSMenuItem(title: "显示边缘悬浮呼出球", action: #selector(toggleEdgeCapsuleAction), keyEquivalent: "")
        capsuleItem.target = self
        capsuleItem.state = keyboard.showEdgeCapsule ? .on : .off
        menu.addItem(capsuleItem)

        let autoItem = NSMenuItem(title: "文本框自动弹出", action: #selector(toggleAutoPopupAction), keyEquivalent: "")
        autoItem.target = self
        autoItem.state = keyboard.autoPopupEnabled ? .on : .off
        menu.addItem(autoItem)

        let dblItem = NSMenuItem(title: "双击输入框呼出键盘", action: #selector(toggleDoubleTapAction), keyEquivalent: "")
        dblItem.target = self
        dblItem.state = keyboard.doubleTapToShowEnabled ? .on : .off
        menu.addItem(dblItem)

        let extItem = NSMenuItem(title: "外接键鼠时自动隐藏", action: #selector(toggleExternalSilenceAction), keyEquivalent: "")
        extItem.target = self
        extItem.state = keyboard.silenceOnExternalKeyboard ? .on : .off
        menu.addItem(extItem)

        let soundItem = NSMenuItem(title: "按键音效", action: #selector(toggleKeySoundAction), keyEquivalent: "")
        soundItem.target = self
        soundItem.state = keyboard.keySoundEnabled ? .on : .off
        menu.addItem(soundItem)

        menu.addItem(.separator())

        // 4. Accessibility status (optional, ONLY for auto-popup; typing requires ZERO TCC!)
        let trusted = AXIsProcessTrusted()
        let axText = trusted
            ? "辅助功能权限：已授权（自动弹出已就绪）"
            : "辅助功能权限：未授权（手动打字无需权限，仅自动弹出需要）"
        let axStatusItem = NSMenuItem(title: axText, action: nil, keyEquivalent: "")
        axStatusItem.isEnabled = false
        menu.addItem(axStatusItem)

        if !trusted {
            let openAxItem = NSMenuItem(title: "打开「系统设置 → 辅助功能」…", action: #selector(openAccessibilitySettingsAction), keyEquivalent: "")
            openAxItem.target = self
            menu.addItem(openAxItem)
        }

        // 5. Kernel HID & External Keyboard status
        let hidText = bridge.hidConnected
            ? "内核虚拟键盘 HID：已连接 (0x1af4:0x544b)"
            : "内核虚拟键盘 HID：未连接 (0x1af4:0x544b)"
        let hidStatusItem = NSMenuItem(title: hidText, action: nil, keyEquivalent: "")
        hidStatusItem.isEnabled = false
        menu.addItem(hidStatusItem)

        if bridge.hasExternalHardwareKeyboard {
            let extStatusItem = NSMenuItem(title: "已检测到外接硬件键盘", action: nil, keyEquivalent: "")
            extStatusItem.isEnabled = false
            menu.addItem(extStatusItem)
        }
        if bridge.hasExternalHardwareMouse {
            let extMouseItem = NSMenuItem(title: "已检测到外接鼠标", action: nil, keyEquivalent: "")
            extMouseItem.isEnabled = false
            menu.addItem(extMouseItem)
        }

        menu.addItem(.separator())

        // 6. Quit
        let quitItem = NSMenuItem(title: "退出 BaldurKeyboard", action: #selector(quitAction), keyEquivalent: "q")
        quitItem.target = self
        menu.addItem(quitItem)
    }

    // MARK: - Actions

    @objc private func toggleKeyboardAction() {
        keyboard.toggle()
    }

    @objc private func selectPresentationMode(_ sender: NSMenuItem) {
        if let mode = BaldurKeyboardPresentationMode(rawValue: sender.tag) {
            keyboard.presentationMode = mode
        }
    }

    @objc private func selectLandscapeStyle(_ sender: NSMenuItem) {
        if let style = BaldurLandscapeLayoutStyle(rawValue: sender.tag) {
            keyboard.landscapeLayoutStyle = style
        }
    }

    @objc private func selectThemeMode(_ sender: NSMenuItem) {
        if let tm = BaldurKeyboardThemeMode(rawValue: sender.tag) {
            keyboard.themeMode = tm
        }
    }

    @objc private func toggleEdgeCapsuleAction() {
        keyboard.showEdgeCapsule.toggle()
    }

    @objc private func toggleAutoPopupAction() {
        keyboard.autoPopupEnabled.toggle()
    }

    @objc private func toggleDoubleTapAction() {
        keyboard.doubleTapToShowEnabled.toggle()
    }

    @objc private func toggleExternalSilenceAction() {
        keyboard.silenceOnExternalKeyboard.toggle()
    }

    @objc private func toggleKeySoundAction() {
        keyboard.keySoundEnabled.toggle()
    }

    @objc private func openAccessibilitySettingsAction() {
        if let url = URL(string: "x-apple.systempreferences:com.apple.preference.security?Privacy_Accessibility") {
            NSWorkspace.shared.open(url)
        }
    }

    @objc private func quitAction() {
        NSApp.terminate(nil)
    }
}

@available(macOS 26.0, *)
@main
enum BaldurKeyboardMain {
    @MainActor
    static func main() {
        let app = NSApplication.shared
        let delegate = BaldurAppDelegate()
        app.delegate = delegate
        withExtendedLifetime(delegate) {
            app.run()
        }
    }
}
