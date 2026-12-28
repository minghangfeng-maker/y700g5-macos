// SPDX-License-Identifier: BSD-2-Clause-Patent
// CGEvent text/key synthesis & AXUIElement focused text-field detector.
// Injects Unicode strings and macOS virtual keycodes without stealing focus.
import Cocoa
import ApplicationServices

enum KeySender {
    static func sendUnicode(_ text: String) {
        let utf16 = Array(text.utf16)
        guard !utf16.isEmpty else { return }
        // Chunk in 16-code-unit bursts so CGEventKeyboardSetUnicodeString handles long phrases cleanly.
        let src = CGEventSource(stateID: .hidSystemState)
        var i = 0
        while i < utf16.count {
            let end = min(i + 16, utf16.count)
            var slice = Array(utf16[i..<end])
            if let down = CGEvent(keyboardEventSource: src, virtualKey: 0, keyDown: true),
               let up = CGEvent(keyboardEventSource: src, virtualKey: 0, keyDown: false) {
                down.keyboardSetUnicodeString(stringLength: slice.count, unicodeString: &slice)
                up.keyboardSetUnicodeString(stringLength: slice.count, unicodeString: &slice)
                down.post(tap: .cghidEventTap)
                up.post(tap: .cghidEventTap)
            }
            i = end
        }
    }

    static func sendKeyCode(_ keyCode: CGKeyCode, flags: CGEventFlags = []) {
        let src = CGEventSource(stateID: .hidSystemState)
        if let down = CGEvent(keyboardEventSource: src, virtualKey: keyCode, keyDown: true),
           let up = CGEvent(keyboardEventSource: src, virtualKey: keyCode, keyDown: false) {
            down.flags = flags
            up.flags = flags
            down.post(tap: .cghidEventTap)
            up.post(tap: .cghidEventTap)
        }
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

    static func sendLetter(_ ch: Character, shifted: Bool) {
        let lower = Character(String(ch).lowercased())
        if let code = letterKeyCodes[lower] {
            sendKeyCode(code, flags: shifted ? .maskShift : [])
        } else {
            sendUnicode(shifted ? String(ch).uppercased() : String(ch))
        }
    }
}

/// Lightweight Accessibility focus watcher for automatic tablet keyboard popup.
final class FocusWatcher {
    private var timer: Timer?
    private var lastElementHash: Int = 0
    private var dismissedHash: Int = 0
    private var lastWasTextInput: Bool = false

    var enabled: Bool = true
    var onShouldShow: (() -> Void)?
    var onShouldHide: (() -> Void)?

    func start() {
        timer?.invalidate()
        timer = Timer.scheduledTimer(withTimeInterval: 0.30, repeats: true) { [weak self] _ in
            self?.poll()
        }
    }

    func markUserDismissed() {
        dismissedHash = lastElementHash
    }

    private func poll() {
        guard enabled, AXIsProcessTrusted() else { return }
        let sys = AXUIElementCreateSystemWide()
        var focusedRef: CFTypeRef?
        let rc = AXUIElementCopyAttributeValue(sys, kAXFocusedUIElementAttribute as CFString, &focusedRef)
        guard rc == .success, let ref = focusedRef else {
            if lastWasTextInput {
                lastWasTextInput = false
                lastElementHash = 0
            }
            return
        }
        let elem = ref as! AXUIElement
        let hash = Int(CFHash(elem))

        var roleRef: CFTypeRef?
        var subroleRef: CFTypeRef?
        AXUIElementCopyAttributeValue(elem, kAXRoleAttribute as CFString, &roleRef)
        AXUIElementCopyAttributeValue(elem, kAXSubroleAttribute as CFString, &subroleRef)
        let role = (roleRef as? String) ?? ""
        let subrole = (subroleRef as? String) ?? ""

        var isText = (role == "AXTextField" || role == "AXTextArea" || role == "AXSearchField" ||
                      role == "AXComboBox" || subrole == "AXSearchField" || subrole == "AXSecureTextField")
        if !isText && (role == "AXWebArea" || role == "AXGroup") {
            var editableRef: CFTypeRef?
            if AXUIElementCopyAttributeValue(elem, "AXEditable" as CFString, &editableRef) == .success,
               let editable = editableRef as? Bool, editable {
                isText = true
            }
        }

        if isText {
            let changed = (hash != lastElementHash)
            lastElementHash = hash
            lastWasTextInput = true
            if changed && hash != dismissedHash {
                onShouldShow?()
            }
        } else {
            if lastWasTextInput {
                lastWasTextInput = false
                lastElementHash = 0
                dismissedHash = 0
            }
        }
    }
}
