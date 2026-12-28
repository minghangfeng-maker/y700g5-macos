// SPDX-License-Identifier: BSD-2-Clause-Patent
// CGEvent text/key synthesis & AXUIElement focused text-field detector.
// Injects Unicode strings and macOS virtual keycodes without stealing focus.
import Cocoa
import ApplicationServices

enum KeySender {
    static var canPostEvents: Bool {
        AXIsProcessTrusted()
    }

    @discardableResult
    static func sendUnicode(_ text: String) -> Bool {
        guard canPostEvents else { return false }
        guard !text.isEmpty else { return true }
        let src = CGEventSource(stateID: .hidSystemState)
        // Chunk on whole Swift Character boundaries (<=16 UTF-16 code units per burst)
        // so emoji/surrogate pairs are never split across events.
        var chunk: [UniChar] = []
        chunk.reserveCapacity(16)

        func flush() -> Bool {
            guard !chunk.isEmpty else { return true }
            var buf = chunk
            chunk.removeAll(keepingCapacity: true)
            guard let down = CGEvent(keyboardEventSource: src, virtualKey: 0, keyDown: true),
                  let up = CGEvent(keyboardEventSource: src, virtualKey: 0, keyDown: false) else {
                return false
            }
            down.keyboardSetUnicodeString(stringLength: buf.count, unicodeString: &buf)
            up.keyboardSetUnicodeString(stringLength: buf.count, unicodeString: &buf)
            down.post(tap: .cghidEventTap)
            up.post(tap: .cghidEventTap)
            return true
        }

        for ch in text {
            let units = Array(ch.utf16)
            if !chunk.isEmpty && chunk.count + units.count > 16 {
                if !flush() { return false }
            }
            if units.count > 16 {
                for u in units {
                    chunk.append(u)
                    if chunk.count == 16 && !flush() { return false }
                }
            } else {
                chunk.append(contentsOf: units)
            }
        }
        return flush()
    }

    @discardableResult
    static func sendKeyCode(_ keyCode: CGKeyCode, flags: CGEventFlags = []) -> Bool {
        guard canPostEvents else { return false }
        let src = CGEventSource(stateID: .hidSystemState)
        guard let down = CGEvent(keyboardEventSource: src, virtualKey: keyCode, keyDown: true),
              let up = CGEvent(keyboardEventSource: src, virtualKey: keyCode, keyDown: false) else {
            return false
        }
        down.flags = flags
        up.flags = flags
        down.post(tap: .cghidEventTap)
        up.post(tap: .cghidEventTap)
        return true
    }

    // Standard macOS virtual keycodes
    static let kReturn: CGKeyCode = 36
    static let kTab: CGKeyCode = 48
    static let kSpace: CGKeyCode = 49
    static let kBackspace: CGKeyCode = 51
    static let kEscape: CGKeyCode = 53
    static let kLeft: CGKeyCode = 123
    static let kRight: CGKeyCode = 124
    static let kDown: CGKeyCode = 125
    static let kUp: CGKeyCode = 126

    static let letterKeyCodes: [Character: CGKeyCode] = [
        "a": 0, "s": 1, "d": 2, "f": 3, "h": 4, "g": 5, "z": 6, "x": 7, "c": 8, "v": 9,
        "b": 11, "q": 12, "w": 13, "e": 14, "r": 15, "y": 16, "t": 17, "1": 18, "2": 19,
        "3": 20, "4": 21, "6": 22, "5": 23, "=": 24, "9": 25, "7": 26, "-": 27, "8": 28,
        "0": 29, "]": 30, "o": 31, "u": 32, "[": 33, "i": 34, "p": 35, "l": 37, "j": 38,
        "'": 39, "k": 40, ";": 41, "\\": 42, ",": 43, "/": 44, "n": 45, "m": 46, ".": 47,
        "`": 50
    ]

    @discardableResult
    static func sendLetter(_ ch: Character, shifted: Bool) -> Bool {
        let lower = Character(String(ch).lowercased())
        if let code = letterKeyCodes[lower] {
            return sendKeyCode(code, flags: shifted ? .maskShift : [])
        } else {
            return sendUnicode(shifted ? String(ch).uppercased() : String(ch))
        }
    }
}

/// Lightweight Accessibility focus watcher for automatic tablet keyboard popup.
/// Compares AXUIElement instances with CFEqual + frontmost PID, skips password fields
/// (AXSecureTextField), and resets dismissed session state whenever focus moves.
final class FocusWatcher {
    private var timer: Timer?
    private var lastElement: AXUIElement?
    private var lastPid: pid_t = 0
    private var dismissedElement: AXUIElement?
    private var dismissedPid: pid_t = 0
    private var lastWasTextInput: Bool = false

    var enabled: Bool = true
    var onShouldShow: (() -> Void)?
    var onFocusChanged: (() -> Void)?

    deinit {
        stop()
    }

    func start() {
        stop()
        timer = Timer.scheduledTimer(withTimeInterval: 0.35, repeats: true) { [weak self] _ in
            self?.poll()
        }
    }

    func stop() {
        timer?.invalidate()
        timer = nil
    }

    func markUserDismissed() {
        dismissedElement = lastElement
        dismissedPid = lastPid
    }

    private func sameElement(_ a: AXUIElement?, _ pidA: pid_t, _ b: AXUIElement?, _ pidB: pid_t) -> Bool {
        guard pidA == pidB, let ea = a, let eb = b else { return false }
        return CFEqual(ea, eb)
    }

    private func poll() {
        guard enabled, AXIsProcessTrusted() else { return }
        let frontPid = NSWorkspace.shared.frontmostApplication?.processIdentifier ?? 0
        let sys = AXUIElementCreateSystemWide()
        AXUIElementSetMessagingTimeout(sys, 0.15)
        var focusedRef: CFTypeRef?
        let rc = AXUIElementCopyAttributeValue(sys, kAXFocusedUIElementAttribute as CFString, &focusedRef)
        guard rc == .success, let ref = focusedRef, CFGetTypeID(ref) == AXUIElementGetTypeID() else {
            if lastWasTextInput {
                lastWasTextInput = false
                lastElement = nil
                lastPid = 0
                dismissedElement = nil
                dismissedPid = 0
                onFocusChanged?()
            }
            return
        }
        let elem = ref as! AXUIElement
        AXUIElementSetMessagingTimeout(elem, 0.15)

        var roleRef: CFTypeRef?
        var subroleRef: CFTypeRef?
        AXUIElementCopyAttributeValue(elem, kAXRoleAttribute as CFString, &roleRef)
        AXUIElementCopyAttributeValue(elem, kAXSubroleAttribute as CFString, &subroleRef)
        let role = (roleRef as? String) ?? ""
        let subrole = (subroleRef as? String) ?? ""

        // Never auto-popup or capture composition for secure password fields.
        if subrole == "AXSecureTextField" {
            if lastWasTextInput {
                lastWasTextInput = false
                lastElement = nil
                lastPid = 0
                onFocusChanged?()
            }
            return
        }

        var isText = (role == "AXTextField" || role == "AXTextArea" || role == "AXSearchField" ||
                      role == "AXComboBox" || subrole == "AXSearchField")
        if !isText && (role == "AXWebArea" || role == "AXGroup") {
            var editableRef: CFTypeRef?
            if AXUIElementCopyAttributeValue(elem, "AXEditable" as CFString, &editableRef) == .success,
               let editable = editableRef as? Bool, editable {
                isText = true
            }
        }

        if isText {
            let changed = !sameElement(elem, frontPid, lastElement, lastPid)
            lastElement = elem
            lastPid = frontPid
            lastWasTextInput = true
            if changed {
                if !sameElement(elem, frontPid, dismissedElement, dismissedPid) {
                    dismissedElement = nil
                    dismissedPid = 0
                    onFocusChanged?()
                    onShouldShow?()
                }
            }
        } else if lastWasTextInput {
            lastWasTextInput = false
            lastElement = nil
            lastPid = 0
            dismissedElement = nil
            dismissedPid = 0
            onFocusChanged?()
        }
    }
}
