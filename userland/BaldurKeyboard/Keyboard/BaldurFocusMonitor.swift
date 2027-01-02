// SPDX-License-Identifier: BSD-2-Clause-Patent
// Layer 1 iPadOS-style Auto-Popup / Auto-Dismiss Focus Monitor powered by
// event-driven AXObserver + NSWorkspace + TouchScreen HID edge observer (ZERO polling!).
//
// Graceful Layer 0 degradation: if AXIsProcessTrusted() == false, stays completely
// idle (0% CPU, 0 permission popups) while Layer 0 manual keyboard stays 100% functional.

import AppKit
@preconcurrency import ApplicationServices
import Carbon
import Foundation
import QuartzCore

/// True when launched by the system LoginWindow LaunchAgent (`--loginwindow`).
let baldurIsLoginWindowMode: Bool = CommandLine.arguments.contains("--loginwindow")

/// 3-state console session classifier distinguishing normal unlocked desktop,
/// Lock Screen / Boot LoginWindow on console, and Fast-User-Switch off-console.
enum BaldurConsoleSessionState: Equatable, Sendable {
    case unlocked
    case lockedOnConsole
    case offConsole
}

func currentConsoleSessionState() -> BaldurConsoleSessionState {
    guard let dict = CGSessionCopyCurrentDictionary() as? [String: Any] else {
        return baldurIsLoginWindowMode ? .lockedOnConsole : .offConsole
    }
    if let onConsole = dict[kCGSessionOnConsoleKey as String] as? Bool, !onConsole {
        return .offConsole
    }
    if let onConsoleNum = dict[kCGSessionOnConsoleKey as String] as? Int, onConsoleNum == 0 {
        return .offConsole
    }
    if (dict["CGSSessionScreenIsLocked"] as? Bool) == true
        || (dict["CGSSessionScreenIsLocked"] as? Int) == 1 {
        return .lockedOnConsole
    }
    if let loginDone = dict[kCGSessionLoginDoneKey as String] as? Bool, !loginDone {
        return .lockedOnConsole
    }
    if let loginDoneNum = dict[kCGSessionLoginDoneKey as String] as? Int, loginDoneNum == 0 {
        return .lockedOnConsole
    }
    return .unlocked
}

func isSessionOffConsole() -> Bool {
    currentConsoleSessionState() == .offConsole
}

func isSessionLockedOnConsole() -> Bool {
    currentConsoleSessionState() == .lockedOnConsole
}

/// Unified lock screen & fast-user-switch guard for sensitive features
/// (QuickType, AX read, IME IPC, CGEvent Unicode, popovers, shortcuts, long-press right-click).
func isSessionLockedOrOffConsole() -> Bool {
    currentConsoleSessionState() != .unlocked
}

@available(macOS 26.0, *)
struct BaldurFocusPerfContext {
    let trigger: String
    let pid: pid_t
    let role: String
    let tTapDown: CFTimeInterval
    let tEventStart: CFTimeInterval
    let tAxFetchMs: Double
    let tEditableMs: Double
    var focusedFrameInScreen: NSRect = .zero
    var inputContextKind: BaldurInputContextKind = .normal
}

/// Pure off-main-thread AX inspection result (Sendable across axQueue -> MainActor).
private struct BaldurAXInspectionResult: @unchecked Sendable {
    let editable: Bool
    let role: String
    let pid: pid_t
    let elemHash: UInt
    let tAxMs: Double
    let tEditMs: Double
    let focusedFrameTopLeft: CGRect
    let inputContextKind: BaldurInputContextKind
    let element: AXUIElement?
}

@available(macOS 26.0, *)
@MainActor
final class BaldurFocusMonitor {
    private weak var keyboard: BaldurKeyboardController?
    private weak var bridge: BaldurHidBridge?

    private var activePID: pid_t = 0
    private var observer: AXObserver?
    private var observedApp: AXUIElement?
    private let systemWideElement: AXUIElement = AXUIElementCreateSystemWide()
    private let axQueue = DispatchQueue(label: "org.baldur.keyboard.axfocus", qos: .userInteractive)
    private var evalGeneration: UInt64 = 0
    private var lastFocusedElement: AXUIElement?
    private var lastFocusedPID: pid_t = 0
    private var lastTapScreenLoc: NSPoint?
    private var lastTapScreenLocSequence: UInt64 = 0
    private(set) var lastFocusedFrameInScreen: NSRect = .zero
    private(set) var lastInputContextKind: BaldurInputContextKind = .normal
    var onFocusedElementChanged: ((BaldurInputContextKind) -> Void)?
    var onSessionStateChanged: ((BaldurConsoleSessionState) -> Void)?
    private var lastSessionState: BaldurConsoleSessionState = .unlocked

    private var hideWork: DispatchWorkItem?
    private var mouseDownCheckWork: DispatchWorkItem?
    private var tapFollowupWork: DispatchWorkItem?
    private var doubleTapUpWork: DispatchWorkItem?
    private var doubleTapBurstWorks: [DispatchWorkItem] = []
    private var secureCheckWorks: [DispatchWorkItem] = []
    private var secureWatchTimer: Timer?
    private var workspaceObservers: [NSObjectProtocol] = []
    private var dncObservers: [NSObjectProtocol] = []
    private var mouseDownMonitor: Any?
    private var mouseUpMonitor: Any?
    private var localMouseDownMonitor: Any?
    private var directTouchMonitor: Any?
    private var lastTouchOrMouseDownTime: CFTimeInterval = -1.0
    private var lastHidTouchDownTime: CFTimeInterval = -1.0
    private var lastHidTouchSequence: UInt64 = 0
    private var tapSequence: UInt64 = 0
    private var manualAxEnabledPIDs: Set<pid_t> = []
    #if DEBUG
    var debugLogging: Bool = false
    #endif
    private var doubleTapDetector = BaldurDoubleTapDetector()
    private var pendingDoubleTapUpCheck: Bool = false
    private var pendingDoubleTapIsLocal: Bool = false
    private var doubleTapGeneration: UInt64 = 0

    private var currentFocusedHash: UInt = 0
    private var suppressedElementHash: UInt = 0
    private var isStarted: Bool = false

    private var wasSecureInputActive: Bool = false
    private var openedBySecureInput: Bool = false

    private var lastTapDownTime: CFTimeInterval = 0
    private var lastAutoShowTime: CFTimeInterval = 0

    nonisolated private static let editableRoles: Set<String> = [
        "AXTextField",
        "AXSecureTextField",
        "AXTextArea",
        "AXSearchField",
        "AXComboBox",
        "AXTextView",
    ]

    nonisolated private static let nonEditableControlRoles: Set<String> = [
        "AXApplication",
        "AXWindow",
        "AXSheet",
        "AXDrawer",
        "AXButton",
        "AXCheckBox",
        "AXRadioButton",
        "AXPopUpButton",
        "AXMenuButton",
        "AXMenuItem",
        "AXMenuBarItem",
        "AXSlider",
        "AXImage",
        "AXToolbar",
        "AXTabGroup",
        "AXProgressIndicator",
        "AXSplitter",
        "AXGrowArea",
        "AXColorWell",
    ]

    nonisolated private static let textContainerRoles: Set<String> = [
        "AXWebArea",
        "AXGroup",
        "AXGenericElement",
        "AXStaticText",
        "AXUnknown",
        "AXScrollArea",
        "AXDocument",
        "AXParagraph",
        "AXHeading",
        "AXCell",
        "AXLayoutArea",
        "",
    ]

    init(keyboard: BaldurKeyboardController, bridge: BaldurHidBridge) {
        self.keyboard = keyboard
        self.bridge = bridge
        AXUIElementSetMessagingTimeout(systemWideElement, 0.08)
    }

    func readTextBeforeCursorAsync(completion: @escaping @MainActor (String) -> Void) {
        guard !isSessionLockedOrOffConsole(),
              !IsSecureEventInputEnabled(),
              lastInputContextKind != .password,
              AXIsProcessTrusted(),
              let elem = lastFocusedElement else {
            completion("")
            return
        }
        axQueue.async {
            AXUIElementSetMessagingTimeout(elem, 0.025)
            var valRef: CFTypeRef?
            guard AXUIElementCopyAttributeValue(elem, kAXValueAttribute as CFString, &valRef) == .success,
                  let fullStr = valRef as? String, !fullStr.isEmpty else {
                Task { @MainActor in completion("") }
                return
            }
            var caretEnd = fullStr.utf16.count
            var rangeRef: CFTypeRef?
            if AXUIElementCopyAttributeValue(elem, kAXSelectedTextRangeAttribute as CFString, &rangeRef) == .success,
               let rv = rangeRef, CFGetTypeID(rv) == AXValueGetTypeID() {
                var cfRange = CFRange(location: 0, length: 0)
                if AXValueGetValue(rv as! AXValue, .cfRange, &cfRange), cfRange.location >= 0 {
                    caretEnd = min(fullStr.utf16.count, cfRange.location)
                }
            }
            let startIdx = max(0, caretEnd - 64)
            let ns = fullStr as NSString
            let slice = ns.substring(with: NSRange(location: startIdx, length: max(0, caretEnd - startIdx)))
            Task { @MainActor in completion(slice) }
        }
    }

    var isTrusted: Bool {
        AXIsProcessTrusted()
    }

    func start() {
        guard !isStarted else { return }
        isStarted = true

        let wsnc = NSWorkspace.shared.notificationCenter
        workspaceObservers.append(wsnc.addObserver(
            forName: NSWorkspace.didActivateApplicationNotification,
            object: nil,
            queue: .main
        ) { [weak self] note in
            let app = note.userInfo?[NSWorkspace.applicationUserInfoKey] as? NSRunningApplication
            let pid = app?.processIdentifier ?? 0
            Task { @MainActor [weak self] in
                self?.checkSecureInputTransition(trigger: "activate_secure")
                self?.scheduleSecureInputBurst(trigger: "activate_secure")
                self?.handleFrontAppChanged(pid: pid)
            }
        })
        workspaceObservers.append(wsnc.addObserver(
            forName: NSWorkspace.didDeactivateApplicationNotification,
            object: nil,
            queue: .main
        ) { [weak self] _ in
            Task { @MainActor [weak self] in
                guard let self else { return }
                self.scheduleSecureInputBurst(trigger: "deactivate_secure")
                for delay in [0.08, 0.25, 0.50] {
                    DispatchQueue.main.asyncAfter(deadline: .now() + delay) { [weak self] in
                        guard let self, !isSessionLockedOrOffConsole(), let kbd = self.keyboard, kbd.autoPopupEnabled, !kbd.isVisible, AXIsProcessTrusted() else { return }
                        self.evaluateSystemFocusedElementAsync(trigger: "deactivate_focus", allowHide: false)
                    }
                }
            }
        })

        workspaceObservers.append(wsnc.addObserver(
            forName: NSWorkspace.screensDidWakeNotification,
            object: nil,
            queue: .main
        ) { [weak self] _ in
            Task { @MainActor [weak self] in
                self?.handleScreenOrSystemWake(trigger: "screens_did_wake")
            }
        })
        workspaceObservers.append(wsnc.addObserver(
            forName: NSWorkspace.didWakeNotification,
            object: nil,
            queue: .main
        ) { [weak self] _ in
            Task { @MainActor [weak self] in
                self?.handleScreenOrSystemWake(trigger: "system_did_wake")
            }
        })

        let dnc = DistributedNotificationCenter.default()
        dncObservers.append(dnc.addObserver(
            forName: Notification.Name("com.apple.screenIsLocked"),
            object: nil,
            queue: .main
        ) { [weak self] _ in
            Task { @MainActor [weak self] in
                self?.handleScreenLockNotification(locked: true)
            }
        })
        dncObservers.append(dnc.addObserver(
            forName: Notification.Name("com.apple.screenIsUnlocked"),
            object: nil,
            queue: .main
        ) { [weak self] _ in
            Task { @MainActor [weak self] in
                self?.handleScreenLockNotification(locked: false)
            }
        })

        mouseDownMonitor = NSEvent.addGlobalMonitorForEvents(matching: [.leftMouseDown]) { [weak self] ev in
            let loc = NSEvent.mouseLocation
            let tDown = CACurrentMediaTime()
            let clicks = ev.clickCount
            Task { @MainActor [weak self] in
                self?.handleMouseDown(at: loc, timestamp: tDown, clickCount: clicks, isLocal: false)
            }
        }
        localMouseDownMonitor = NSEvent.addLocalMonitorForEvents(matching: [.leftMouseDown]) { [weak self] ev in
            let loc = NSEvent.mouseLocation
            let tDown = CACurrentMediaTime()
            let clicks = ev.clickCount
            Task { @MainActor [weak self] in
                self?.handleMouseDown(at: loc, timestamp: tDown, clickCount: clicks, isLocal: true)
            }
            return ev
        }

        directTouchMonitor = NSEvent.addGlobalMonitorForEvents(matching: [.directTouch]) { [weak self] ev in
            let began = ev.touches(matching: .began, in: nil)
            let ended = ev.touches(matching: .ended, in: nil)
            let loc = NSEvent.mouseLocation
            let tNow = CACurrentMediaTime()
            if !began.isEmpty && ev.touches(matching: .touching, in: nil).count == 1 {
                Task { @MainActor [weak self] in
                    guard let self else { return }
                    #if DEBUG
                    if self.debugLogging {
                        baldurKbdPerfLog(String(format: "[kbd-focus] directTouch began loc=(%.0f,%.0f) dt=%.3f", loc.x, loc.y, tNow - self.lastTouchOrMouseDownTime))
                    }
                    #endif
                    if (tNow - self.lastTouchOrMouseDownTime) < 0.04 { return }
                    self.handleMouseDown(at: loc, timestamp: tNow, clickCount: 1, isLocal: false, fromHidTouch: true)
                }
            } else if !ended.isEmpty && ev.touches(matching: .touching, in: nil).isEmpty {
                Task { @MainActor [weak self] in
                    guard let self, let kbd = self.keyboard else { return }
                    if self.pendingDoubleTapUpCheck && kbd.doubleTapToShowEnabled && !kbd.isVisible {
                        let isLocal = self.pendingDoubleTapIsLocal
                        self.pendingDoubleTapUpCheck = false
                        self.scheduleDoubleTapUpFollowup(at: loc, allowSelfPid: isLocal)
                    }
                }
            }
        }

        // Zero-TCC kernel TouchScreen HID edge observer (0x1af4:0x5453)
        // Continues delivering raw touch edges on Lock Screen & LoginWindow even while SecureEventInput blocks NSEvent.
        bridge?.onTouchScreenEdge = { [weak self] isDown, normX, normY in
            Task { @MainActor [weak self] in
                guard let self, let scr = (NSScreen.screens.first ?? NSScreen.main)?.frame else { return }
                let loc = NSPoint(x: normX * scr.width, y: scr.height - normY * scr.height)
                let tNow = CACurrentMediaTime()
                if isDown {
                    let state = currentConsoleSessionState()
                    if state == .lockedOnConsole {
                        if let kbd = self.keyboard,
                           !(self.bridge?.hasExternalHardwareKeyboard ?? false),
                           !kbd.containsScreenPoint(loc) {
                            if !kbd.isVisible {
                                kbd.show(animated: true)
                            } else {
                                kbd.reassertLockScreenPresentation()
                            }
                        }
                        return
                    }
                    if state == .offConsole {
                        return
                    }
                    #if DEBUG
                    if self.debugLogging {
                        baldurKbdPerfLog(String(format: "[kbd-focus] hidTouch down loc=(%.0f,%.0f) dt=%.3f", loc.x, loc.y, tNow - self.lastTouchOrMouseDownTime))
                    }
                    #endif
                    self.handleMouseDown(at: loc, timestamp: tNow, clickCount: 1, isLocal: false, fromHidTouch: true)
                } else if !isSessionLockedOrOffConsole(),
                          let kbd = self.keyboard,
                          self.pendingDoubleTapUpCheck,
                          kbd.doubleTapToShowEnabled,
                          !kbd.isVisible {
                    let isLocal = self.pendingDoubleTapIsLocal
                    self.pendingDoubleTapUpCheck = false
                    self.scheduleDoubleTapUpFollowup(at: loc, allowSelfPid: isLocal)
                }
            }
        }

        mouseUpMonitor = NSEvent.addGlobalMonitorForEvents(matching: [.leftMouseUp]) { [weak self] _ in
            let mouseLoc = NSEvent.mouseLocation
            Task { @MainActor [weak self] in
                guard let self, !isSessionLockedOrOffConsole(), let kbd = self.keyboard else { return }
                let loc: NSPoint = mouseLoc
                guard !kbd.containsScreenPoint(loc) else {
                    self.pendingDoubleTapUpCheck = false
                    return
                }
                if self.pendingDoubleTapUpCheck {
                    let isLocal = self.pendingDoubleTapIsLocal
                    self.pendingDoubleTapUpCheck = false
                    if kbd.doubleTapToShowEnabled && !kbd.isVisible {
                        self.scheduleDoubleTapUpFollowup(at: loc, allowSelfPid: isLocal)
                    }
                }
                guard kbd.autoPopupEnabled else { return }
                self.mouseDownCheckWork?.cancel()
                self.mouseDownCheckWork = nil
                self.scheduleSecureInputBurst(trigger: "tap_secure")
                if kbd.isVisible && (CACurrentMediaTime() - self.lastAutoShowTime) < 0.14 {
                    return
                }
                self.reevaluateAfterExternalTap(at: loc)
            }
        }

        let initialState = currentConsoleSessionState()
        lastSessionState = initialState
        wasSecureInputActive = IsSecureEventInputEnabled()
        startSecureInputWatcher()
        if initialState == .unlocked && !baldurIsLoginWindowMode {
            if let front = NSWorkspace.shared.frontmostApplication {
                handleFrontAppChanged(pid: front.processIdentifier)
            }
        } else if initialState == .lockedOnConsole {
            DispatchQueue.main.asyncAfter(deadline: .now() + 0.15) { [weak self] in
                guard let self, self.isStarted, currentConsoleSessionState() == .lockedOnConsole else { return }
                self.onSessionStateChanged?(.lockedOnConsole)
            }
        } else if baldurIsLoginWindowMode && initialState == .unlocked {
            DispatchQueue.main.async { [weak self] in
                guard let self, self.isStarted else { return }
                self.onSessionStateChanged?(.unlocked)
            }
        }
        baldurKbdPerfLog("[kbd-focus] started trusted=\(isTrusted ? 1 : 0) activePID=\(activePID) secure=\(wasSecureInputActive ? 1 : 0) session=\(initialState) loginWindow=\(baldurIsLoginWindowMode ? 1 : 0)")
    }

    func stop() {
        guard isStarted else { return }
        isStarted = false
        stopSecureInputWatcher()
        cancelPendingDebounces()
        detachObserver()
        let wsnc = NSWorkspace.shared.notificationCenter
        for o in workspaceObservers { wsnc.removeObserver(o) }
        workspaceObservers.removeAll()
        let dnc = DistributedNotificationCenter.default()
        for o in dncObservers { dnc.removeObserver(o) }
        dncObservers.removeAll()
        if let m = mouseDownMonitor {
            NSEvent.removeMonitor(m)
            mouseDownMonitor = nil
        }
        if let m = localMouseDownMonitor {
            NSEvent.removeMonitor(m)
            localMouseDownMonitor = nil
        }
        if let m = mouseUpMonitor {
            NSEvent.removeMonitor(m)
            mouseUpMonitor = nil
        }
        if let m = directTouchMonitor {
            NSEvent.removeMonitor(m)
            directTouchMonitor = nil
        }
        bridge?.onTouchScreenEdge = nil
        doubleTapDetector.reset()
        pendingDoubleTapUpCheck = false
        tapSequence &+= 1
        doubleTapGeneration &+= 1
    }

    func noteManualDismiss() {
        suppressedElementHash = currentFocusedHash
        openedBySecureInput = false
        cancelPendingDebounces()
    }

    private func handleScreenLockNotification(locked: Bool) {
        baldurKbdPerfLog("[kbd-focus] dnc screenLock=\(locked ? 1 : 0)")
        checkSecureInputTransition(trigger: locked ? "dnc_lock" : "dnc_unlock")
        if locked {
            for delay in [0.15, 0.45] {
                DispatchQueue.main.asyncAfter(deadline: .now() + delay) { [weak self] in
                    guard let self, self.isStarted, currentConsoleSessionState() == .lockedOnConsole else { return }
                    self.keyboard?.reassertLockScreenPresentation()
                }
            }
        }
    }

    private func handleScreenOrSystemWake(trigger: String) {
        baldurKbdPerfLog("[kbd-focus] wake trigger=\(trigger) session=\(currentConsoleSessionState())")
        checkSecureInputTransition(trigger: trigger)
        if currentConsoleSessionState() == .lockedOnConsole {
            keyboard?.reassertLockScreenPresentation()
        }
        for delay in [0.20, 0.55] {
            DispatchQueue.main.asyncAfter(deadline: .now() + delay) { [weak self] in
                guard let self, self.isStarted else { return }
                self.checkSecureInputTransition(trigger: "\(trigger)_delay")
                if currentConsoleSessionState() == .lockedOnConsole {
                    self.keyboard?.reassertLockScreenPresentation()
                }
            }
        }
    }

    private func scheduleSecureInputBurst(trigger: String) {
        cancelSecureChecks()
        for delay in [0.12, 0.35, 0.75] {
            let work = DispatchWorkItem { [weak self] in
                self?.checkSecureInputTransition(trigger: trigger)
            }
            secureCheckWorks.append(work)
            DispatchQueue.main.asyncAfter(deadline: .now() + delay, execute: work)
        }
    }

    private func cancelSecureChecks() {
        for w in secureCheckWorks { w.cancel() }
        secureCheckWorks.removeAll()
    }

    private func startSecureInputWatcher() {
        stopSecureInputWatcher()
        let t = Timer(timeInterval: 0.5, repeats: true) { [weak self] _ in
            Task { @MainActor [weak self] in
                self?.checkSecureInputTransition(trigger: "secure_watch")
            }
        }
        t.tolerance = 0.25
        RunLoop.main.add(t, forMode: .common)
        secureWatchTimer = t
    }

    private func stopSecureInputWatcher() {
        secureWatchTimer?.invalidate()
        secureWatchTimer = nil
    }

    private func checkSecureInputTransition(trigger: String) {
        let nowSecure = IsSecureEventInputEnabled()
        let state = currentConsoleSessionState()
        let prevState = lastSessionState
        lastSessionState = state
        if state != .unlocked {
            wasSecureInputActive = nowSecure
            cancelPendingDebounces()
            if prevState != state {
                onSessionStateChanged?(state)
            } else if state == .offConsole && keyboard?.isVisible == true {
                onSessionStateChanged?(.offConsole)
            }
            return
        }
        if prevState != .unlocked {
            onSessionStateChanged?(.unlocked)
        }
        if baldurIsLoginWindowMode {
            return
        }
        let prev = wasSecureInputActive
        wasSecureInputActive = nowSecure

        if !prev && nowSecure {
            onFocusedElementChanged?(.password)
            guard let kbd = keyboard, kbd.autoPopupEnabled else { return }
            cancelSecureChecks()
            if kbd.isSilencedByExternalInput { return }
            guard !kbd.isVisible else { return }
            openedBySecureInput = true
            let now = CACurrentMediaTime()
            let ctx = BaldurFocusPerfContext(
                trigger: trigger,
                pid: 0,
                role: "SecureEventInput",
                tTapDown: lastTapDownTime,
                tEventStart: now,
                tAxFetchMs: 0.0,
                tEditableMs: 0.0,
                inputContextKind: .password
            )
            lastAutoShowTime = now
            kbd.show(animated: true, perfContext: ctx)
        } else if prev && !nowSecure {
            onFocusedElementChanged?(lastInputContextKind == .password ? .normal : lastInputContextKind)
            if openedBySecureInput {
                openedBySecureInput = false
                if let kbd = keyboard, kbd.isVisible && currentFocusedHash == 0 {
                    scheduleAutoHide()
                }
            }
        }
    }

    func refreshSettingAndTrust() {
        guard isStarted else { return }
        if !(keyboard?.autoPopupEnabled ?? false) {
            cancelPendingDebounces()
            detachObserver()
            return
        }
        if let front = NSWorkspace.shared.frontmostApplication {
            handleFrontAppChanged(pid: front.processIdentifier)
        }
    }

    private func handleFrontAppChanged(pid: pid_t) {
        guard !isSessionLockedOrOffConsole() else {
            detachObserver()
            return
        }
        let myPID = ProcessInfo.processInfo.processIdentifier
        if pid == 0 || pid == myPID { return }

        guard let kbd = keyboard, kbd.autoPopupEnabled else {
            detachObserver()
            return
        }
        guard AXIsProcessTrusted() else {
            detachObserver()
            return
        }

        let switched = (pid != activePID)
        if switched {
            suppressedElementHash = 0
        }

        let foundEditable = evaluateFocusedElement(for: pid, trigger: "activate", allowHide: true)

        if switched {
            attachObserver(to: pid)
        }

        if !foundEditable && !kbd.isVisible {
            scheduleShortFollowupCheck()
        }
    }

    private func attachObserver(to pid: pid_t) {
        detachObserver()
        activePID = pid
        var obs: AXObserver?
        let refcon = Unmanaged.passUnretained(self).toOpaque()
        let err = AXObserverCreate(pid, { _, element, notif, refcon in
            guard let refcon else { return }
            let monitor = Unmanaged<BaldurFocusMonitor>.fromOpaque(refcon).takeUnretainedValue()
            let notifName = notif as String
            let elemCopy = element
            MainActor.assumeIsolated {
                monitor.handleAXNotification(name: notifName, element: elemCopy)
            }
        }, &obs)

        guard err == .success, let obs else { return }
        let appElem = AXUIElementCreateApplication(pid)
        AXUIElementSetMessagingTimeout(appElem, 0.08)
        AXObserverAddNotification(obs, appElem, kAXFocusedUIElementChangedNotification as CFString, refcon)
        AXObserverAddNotification(obs, appElem, kAXFocusedWindowChangedNotification as CFString, refcon)
        CFRunLoopAddSource(CFRunLoopGetMain(), AXObserverGetRunLoopSource(obs), .commonModes)

        observer = obs
        observedApp = appElem
    }

    private func detachObserver() {
        if let obs = observer {
            if let appElem = observedApp {
                AXObserverRemoveNotification(obs, appElem, kAXFocusedUIElementChangedNotification as CFString)
                AXObserverRemoveNotification(obs, appElem, kAXFocusedWindowChangedNotification as CFString)
            }
            CFRunLoopRemoveSource(CFRunLoopGetMain(), AXObserverGetRunLoopSource(obs), .commonModes)
            observer = nil
        }
        observedApp = nil
        activePID = 0
    }

    private func handleAXNotification(name: String, element: AXUIElement) {
        if isSessionLockedOrOffConsole() {
            cancelPendingDebounces()
            return
        }
        guard let kbd = keyboard, kbd.autoPopupEnabled, AXIsProcessTrusted() else { return }
        let t0 = CACurrentMediaTime()
        if name == (kAXFocusedUIElementChangedNotification as String) {
            let allowHide = (lastFocusedPID == 0 || lastFocusedPID == activePID)
            evaluateElementAsync(element, pid: activePID, trigger: "ax_focus", tStart: t0, allowHide: allowHide)
        } else {
            evaluateFocusedElementAsync(for: activePID, trigger: "ax_win", allowHide: true)
        }
    }

    private func handleMouseDown(at loc: NSPoint, timestamp: CFTimeInterval, clickCount: Int, isLocal: Bool, fromHidTouch: Bool = false) {
        if isSessionLockedOrOffConsole() {
            cancelPendingDebounces()
            doubleTapDetector.reset()
            doubleTapGeneration &+= 1
            return
        }
        #if DEBUG
        if debugLogging {
            baldurKbdPerfLog(String(format: "[kbd-focus] mouseDown loc=(%.0f,%.0f) cc=%d local=%d hid=%d vis=%d dt=%.3f", loc.x, loc.y, clickCount, isLocal ? 1 : 0, fromHidTouch ? 1 : 0, (keyboard?.isVisible ?? false) ? 1 : 0, timestamp - lastTouchOrMouseDownTime))
        }
        #endif
        guard timestamp >= lastTouchOrMouseDownTime else { return }
        let nearby = lastTapScreenLocSequence == tapSequence && (lastTapScreenLoc.map {
            hypot($0.x - loc.x, $0.y - loc.y) <= 52.0
        } ?? false)
        // Match at most one nearby WindowServer echo to this HID press. A distant
        // click starts a new sequence even inside the duplicate suppression window.
        if !fromHidTouch && !isLocal && nearby && lastHidTouchSequence == tapSequence &&
            timestamp - lastHidTouchDownTime < 0.14 && !(keyboard?.containsScreenPoint(loc) ?? false) {
            lastHidTouchSequence = 0
            lastTapScreenLoc = loc
            return
        }
        if nearby && (timestamp - lastTouchOrMouseDownTime) < 0.035 && clickCount == 1 {
            return
        }
        lastTouchOrMouseDownTime = timestamp
        if fromHidTouch {
            lastHidTouchDownTime = timestamp
        }
        // A new independent press invalidates the previous double-tap gesture: cancel its pending
        // follow-up checks and any in-flight AX evaluation bound to the previous tap sequence.
        tapSequence &+= 1
        if fromHidTouch {
            lastHidTouchSequence = tapSequence
        }
        doubleTapGeneration &+= 1
        cancelDoubleTapBurst()
        pendingDoubleTapUpCheck = false
        guard let kbd = keyboard else { return }
        if kbd.containsScreenPoint(loc) {
            doubleTapDetector.reset()
            return
        }
        lastTapDownTime = timestamp
        lastTapScreenLoc = loc
        lastTapScreenLocSequence = tapSequence
        if suppressedElementHash != 0 {
            suppressedElementHash = 0
        }

        let maxInterval = min(max(NSEvent.doubleClickInterval, 0.25), 0.60)
        let isDoubleTap = kbd.doubleTapToShowEnabled && doubleTapDetector.recordMouseDown(
            timestamp: timestamp,
            location: loc,
            clickCount: clickCount,
            maxInterval: maxInterval,
            maxDistance: 52.0
        )
        if isDoubleTap && !kbd.isVisible {
            hideWork?.cancel()
            hideWork = nil
            mouseDownCheckWork?.cancel()
            mouseDownCheckWork = nil
            tapFollowupWork?.cancel()
            tapFollowupWork = nil
            cancelDoubleTapBurst()
            pendingDoubleTapUpCheck = !isLocal
            pendingDoubleTapIsLocal = isLocal
            evaluateDoubleTapShowAsync(at: loc, allowSelfPid: isLocal, isFollowup: false, sequence: tapSequence)
            scheduleDoubleTapBurst(at: loc, allowSelfPid: isLocal, sequence: tapSequence, delays: [0.055, 0.16, 0.32, 0.52])
            return
        }

        if !isLocal && kbd.isVisible && kbd.isComposing {
            kbd.clearCompositionOnExternalTap()
        }

        guard !isLocal, kbd.autoPopupEnabled, !kbd.isVisible else { return }
        scheduleEarlyMouseDownCheck(at: loc)
    }

    private func cancelDoubleTapBurst() {
        doubleTapUpWork?.cancel()
        doubleTapUpWork = nil
        for w in doubleTapBurstWorks { w.cancel() }
        doubleTapBurstWorks.removeAll()
    }

    private func scheduleDoubleTapBurst(at loc: NSPoint, allowSelfPid: Bool, sequence: UInt64, delays: [TimeInterval]) {
        for delay in delays {
            let work = DispatchWorkItem { [weak self] in
                guard let self else { return }
                guard self.tapSequence == sequence, self.lastTapScreenLocSequence == sequence else { return }
                guard let kbd = self.keyboard, kbd.doubleTapToShowEnabled, !kbd.isVisible else { return }
                let effectiveLoc = self.lastTapScreenLoc ?? loc
                self.evaluateDoubleTapShowAsync(at: effectiveLoc, allowSelfPid: allowSelfPid, isFollowup: true, sequence: sequence)
            }
            doubleTapBurstWorks.append(work)
            DispatchQueue.main.asyncAfter(deadline: .now() + delay, execute: work)
        }
    }

    private func scheduleDoubleTapUpFollowup(at loc: NSPoint, allowSelfPid: Bool) {
        doubleTapUpWork?.cancel()
        let sequence = tapSequence
        let work = DispatchWorkItem { [weak self] in
            guard let self else { return }
            guard self.tapSequence == sequence, self.lastTapScreenLocSequence == sequence else { return }
            guard let kbd = self.keyboard, kbd.doubleTapToShowEnabled, !kbd.isVisible else { return }
            let effectiveLoc = self.lastTapScreenLoc ?? loc
            self.evaluateDoubleTapShowAsync(at: effectiveLoc, allowSelfPid: allowSelfPid, isFollowup: true, sequence: sequence)
        }
        doubleTapUpWork = work
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.035, execute: work)
    }

    private func ownWindowContaining(_ pt: NSPoint) -> NSWindow? {
        for win in NSApp.windows where win.isVisible && !win.ignoresMouseEvents {
            if win.frame.contains(pt) {
                return win
            }
        }
        return nil
    }

    private func handleLocalOwnWindowDoubleTap(at clickLoc: NSPoint, window: NSWindow, isFollowup: Bool) {
        guard let kbd = keyboard, kbd.doubleTapToShowEnabled, !kbd.isVisible else { return }
        guard let textView = window.firstResponder as? NSTextView else {
            return
        }
        let rectInWin = textView.convert(textView.bounds, to: nil)
        let rectOnScreen = window.convertToScreen(rectInWin)
        guard baldurPointMatchesFocusedInput(clickPoint: clickLoc, focusedFrame: rectOnScreen, tolerance: 48.0) else {
            return
        }
        pendingDoubleTapUpCheck = false
        cancelDoubleTapBurst()
        hideWork?.cancel()
        hideWork = nil
        suppressedElementHash = 0
        lastFocusedPID = ProcessInfo.processInfo.processIdentifier
        lastFocusedFrameInScreen = rectOnScreen
        lastInputContextKind = .normal
        let now = CACurrentMediaTime()
        let ctx = BaldurFocusPerfContext(
            trigger: isFollowup ? "doubleTap_local_up" : "doubleTap_local",
            pid: ProcessInfo.processInfo.processIdentifier,
            role: "AXTextField",
            tTapDown: lastTapDownTime,
            tEventStart: now,
            tAxFetchMs: 0.0,
            tEditableMs: 0.0,
            focusedFrameInScreen: rectOnScreen,
            inputContextKind: .normal
        )
        lastAutoShowTime = now
        kbd.show(animated: true, perfContext: ctx)
    }

    private func evaluateDoubleTapShowAsync(at clickLoc: NSPoint, allowSelfPid: Bool, isFollowup: Bool, sequence: UInt64) {
        if isSessionLockedOrOffConsole() {
            pendingDoubleTapUpCheck = false
            cancelDoubleTapBurst()
            return
        }
        guard sequence == tapSequence else { return }
        guard let kbd = keyboard, kbd.doubleTapToShowEnabled, !kbd.isVisible else {
            pendingDoubleTapUpCheck = false
            return
        }
        if kbd.isSilencedByExternalInput {
            pendingDoubleTapUpCheck = false
            baldurKbdPerfLog("[kbd-focus] dbltap skip: external input device")
            return
        }
        if IsSecureEventInputEnabled() {
            pendingDoubleTapUpCheck = false
            openedBySecureInput = false
            let now = CACurrentMediaTime()
            let ctx = BaldurFocusPerfContext(
                trigger: isFollowup ? "doubleTap_secure_up" : "doubleTap_secure",
                pid: 0,
                role: "SecureEventInput",
                tTapDown: lastTapDownTime,
                tEventStart: now,
                tAxFetchMs: 0.0,
                tEditableMs: 0.0,
                inputContextKind: .password
            )
            lastAutoShowTime = now
            kbd.show(animated: true, perfContext: ctx)
            return
        }
        let selfPid = ProcessInfo.processInfo.processIdentifier
        if let ownWin = ownWindowContaining(clickLoc) {
            handleLocalOwnWindowDoubleTap(at: clickLoc, window: ownWin, isFollowup: isFollowup)
            return
        }
        if NSWorkspace.shared.frontmostApplication?.processIdentifier == selfPid {
            if let keyWin = NSApp.keyWindow {
                handleLocalOwnWindowDoubleTap(at: clickLoc, window: keyWin, isFollowup: isFollowup)
            }
            return
        }
        guard AXIsProcessTrusted() else {
            pendingDoubleTapUpCheck = false
            baldurKbdPerfLog("[kbd-focus] dbltap skip: not trusted")
            return
        }

        doubleTapGeneration &+= 1
        let gen = doubleTapGeneration
        let t0 = CACurrentMediaTime()
        let sysElem = systemWideElement
        let fallbackPid = NSWorkspace.shared.frontmostApplication?.processIdentifier ?? activePID
        let primaryMaxY = (NSScreen.screens.first ?? NSScreen.main)?.frame.maxY ?? 0
        let shouldTryManualAx = !isFollowup && fallbackPid != 0 && fallbackPid != selfPid && !manualAxEnabledPIDs.contains(fallbackPid)

        axQueue.async { [weak self] in
            let tAx0 = CACurrentMediaTime()
            let axTimeout: Float = 0.12
            var focusedRef: CFTypeRef?
            let rc = AXUIElementCopyAttributeValue(sysElem, kAXFocusedUIElementAttribute as CFString, &focusedRef)
            let tAxMs = (CACurrentMediaTime() - tAx0) * 1000.0
            var targetElem: AXUIElement?
            var elemPid: pid_t = fallbackPid
            if rc == .success, let focusedRef, CFGetTypeID(focusedRef) == AXUIElementGetTypeID() {
                let el = focusedRef as! AXUIElement
                AXUIElementGetPid(el, &elemPid)
                if allowSelfPid || elemPid != selfPid {
                    targetElem = el
                }
            } else if fallbackPid != 0 && (allowSelfPid || fallbackPid != selfPid) {
                let appElem = AXUIElementCreateApplication(fallbackPid)
                AXUIElementSetMessagingTimeout(appElem, axTimeout)
                var f2: CFTypeRef?
                if AXUIElementCopyAttributeValue(appElem, kAXFocusedUIElementAttribute as CFString, &f2) == .success,
                   let f2, CFGetTypeID(f2) == AXUIElementGetTypeID() {
                    targetElem = (f2 as! AXUIElement)
                    elemPid = fallbackPid
                }
            }

            var res = Self.inspectElementWithAncestorsOffMain(targetElem, pid: elemPid, tAxMs: tAxMs, timeout: axTimeout, maxDepth: 8)
            var matchedByHitTest = false
            var hitRoleForLog = ""
            let focusedMatchesPoint: Bool = {
                guard res.editable else { return false }
                let focusedAppKit: NSRect = (!res.focusedFrameTopLeft.isEmpty && primaryMaxY > 0)
                    ? baldurQuartzToAppKitRect(res.focusedFrameTopLeft, primaryScreenMaxY: primaryMaxY)
                    : .zero
                return baldurPointMatchesFocusedInput(clickPoint: clickLoc, focusedFrame: focusedAppKit, tolerance: 40.0)
            }()

            if (!res.editable || !focusedMatchesPoint) && primaryMaxY > 0 {
                let qx = Float(clickLoc.x)
                let qy = Float(primaryMaxY - clickLoc.y)
                var hitRef: AXUIElement?
                if AXUIElementCopyElementAtPosition(sysElem, qx, qy, &hitRef) == .success, let hitEl = hitRef {
                    var cur: AXUIElement? = hitEl
                    for depth in 0..<10 {
                        guard let el = cur else { break }
                        var hPid: pid_t = 0
                        AXUIElementGetPid(el, &hPid)
                        if allowSelfPid || hPid != selfPid {
                            let hRes = Self.inspectElementOffMain(el, pid: hPid, tAxMs: tAxMs, timeout: axTimeout)
                            if depth == 0 { hitRoleForLog = hRes.role }
                            if hRes.editable {
                                res = hRes
                                matchedByHitTest = true
                                break
                            }
                            if hRes.role == "AXWindow" || hRes.role == "AXApplication" {
                                break
                            }
                        }
                        var pRef: CFTypeRef?
                        if AXUIElementCopyAttributeValue(el, kAXParentAttribute as CFString, &pRef) == .success,
                           let pRef, CFGetTypeID(pRef) == AXUIElementGetTypeID() {
                            cur = (pRef as! AXUIElement)
                        } else {
                            break
                        }
                    }
                }
            }

            var didEnableManualAx = false
            if !res.editable && shouldTryManualAx {
                let appElem = AXUIElementCreateApplication(fallbackPid)
                AXUIElementSetMessagingTimeout(appElem, 0.05)
                let setRC = AXUIElementSetAttributeValue(appElem, "AXManualAccessibility" as CFString, kCFBooleanTrue)
                if setRC == .success || setRC == .attributeUnsupported || setRC == .cannotComplete {
                    didEnableManualAx = true
                }
            }

            Task { @MainActor [weak self] in
                guard let self else { return }
                if didEnableManualAx {
                    self.manualAxEnabledPIDs.insert(fallbackPid)
                }
                guard self.tapSequence == sequence,
                      self.doubleTapGeneration == gen,
                      !isSessionLockedOrOffConsole() else { return }
                guard let kbd = self.keyboard, kbd.doubleTapToShowEnabled, !kbd.isVisible else {
                    self.pendingDoubleTapUpCheck = false
                    self.cancelDoubleTapBurst()
                    return
                }
                guard res.editable else {
                    #if DEBUG
                    if isFollowup || self.debugLogging {
                        baldurKbdPerfLog(String(
                            format: "[kbd-focus] dbltap miss editable=0 pid=%d role=%@ hit=%@ pt=(%.0f,%.0f)",
                            res.pid, res.role.isEmpty ? "none" : res.role,
                            hitRoleForLog.isEmpty ? "none" : hitRoleForLog,
                            clickLoc.x, clickLoc.y
                        ))
                    }
                    #endif
                    return
                }
                let focusedAppKit: NSRect = (!res.focusedFrameTopLeft.isEmpty && primaryMaxY > 0)
                    ? baldurQuartzToAppKitRect(res.focusedFrameTopLeft, primaryScreenMaxY: primaryMaxY)
                    : .zero
                let inRect = matchedByHitTest || baldurPointMatchesFocusedInput(clickPoint: clickLoc, focusedFrame: focusedAppKit, tolerance: 40.0)
                guard inRect else {
                    if isFollowup {
                        baldurKbdPerfLog(String(
                            format: "[kbd-focus] dbltap miss outside role=%@ pt=(%.0f,%.0f) rect=(%.0f,%.0f,%.0f,%.0f)",
                            res.role, clickLoc.x, clickLoc.y,
                            focusedAppKit.minX, focusedAppKit.minY, focusedAppKit.width, focusedAppKit.height
                        ))
                    }
                    return
                }

                self.pendingDoubleTapUpCheck = false
                self.cancelDoubleTapBurst()
                self.hideWork?.cancel()
                self.hideWork = nil
                self.suppressedElementHash = 0
                self.currentFocusedHash = res.elemHash
                self.lastFocusedElement = res.element
                self.lastFocusedPID = res.pid
                self.lastFocusedFrameInScreen = focusedAppKit
                self.lastInputContextKind = res.inputContextKind

                let ctx = BaldurFocusPerfContext(
                    trigger: isFollowup ? "doubleTap_up" : "doubleTap",
                    pid: res.pid,
                    role: res.role,
                    tTapDown: self.lastTapDownTime,
                    tEventStart: t0,
                    tAxFetchMs: res.tAxMs,
                    tEditableMs: res.tEditMs,
                    focusedFrameInScreen: focusedAppKit,
                    inputContextKind: res.inputContextKind
                )
                self.lastAutoShowTime = CACurrentMediaTime()
                kbd.show(animated: true, perfContext: ctx)
            }
        }
    }

    private func scheduleEarlyMouseDownCheck(at loc: NSPoint? = nil) {
        mouseDownCheckWork?.cancel()
        let work = DispatchWorkItem { [weak self] in
            guard let self, let kbd = self.keyboard, kbd.autoPopupEnabled, !kbd.isVisible else { return }
            guard AXIsProcessTrusted() else { return }
            self.evaluateSystemFocusedElementAsync(trigger: "mouseDown", allowHide: false, clickLoc: loc)
        }
        mouseDownCheckWork = work
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.006, execute: work)
    }

    private func reevaluateAfterExternalTap(at loc: NSPoint? = nil) {
        guard let kbd = keyboard, kbd.autoPopupEnabled, AXIsProcessTrusted() else { return }
        evaluateSystemFocusedElementAsync(trigger: "mouseUp", allowHide: true, scheduleFollowupIfMiss: true, clickLoc: loc)
        if let front = NSWorkspace.shared.frontmostApplication {
            let pid = front.processIdentifier
            if pid != 0 && pid != ProcessInfo.processInfo.processIdentifier && pid != activePID {
                attachObserver(to: pid)
            }
        }
    }

    private func scheduleShortFollowupCheck() {
        tapFollowupWork?.cancel()
        let work = DispatchWorkItem { [weak self] in
            guard let self, let kbd = self.keyboard, kbd.autoPopupEnabled, !kbd.isVisible else { return }
            guard AXIsProcessTrusted() else { return }
            self.evaluateSystemFocusedElementAsync(trigger: "followup", allowHide: false)
        }
        tapFollowupWork = work
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.022, execute: work)
    }

    private func evaluateSystemFocusedElementAsync(trigger: String, allowHide: Bool, scheduleFollowupIfMiss: Bool = false, clickLoc: NSPoint? = nil) {
        let selfPid = ProcessInfo.processInfo.processIdentifier
        if NSWorkspace.shared.frontmostApplication?.processIdentifier == selfPid {
            return
        }
        if let pt = clickLoc, ownWindowContaining(pt) != nil {
            return
        }
        evalGeneration &+= 1
        let gen = evalGeneration
        let t0 = CACurrentMediaTime()
        let sysElem = systemWideElement
        let fallbackPid = activePID
        let primaryMaxY = (NSScreen.screens.first ?? NSScreen.main)?.frame.maxY ?? 0
        axQueue.async { [weak self] in
            let tAx0 = CACurrentMediaTime()
            let axTimeout: Float = 0.08
            var focusedRef: CFTypeRef?
            let rc = AXUIElementCopyAttributeValue(sysElem, kAXFocusedUIElementAttribute as CFString, &focusedRef)
            let tAxMs = (CACurrentMediaTime() - tAx0) * 1000.0
            var targetElem: AXUIElement?
            var elemPid: pid_t = fallbackPid
            if rc == .success, let focusedRef, CFGetTypeID(focusedRef) == AXUIElementGetTypeID() {
                let el = focusedRef as! AXUIElement
                AXUIElementGetPid(el, &elemPid)
                if elemPid != selfPid {
                    targetElem = el
                }
            } else if fallbackPid != 0 && fallbackPid != selfPid {
                let appElem = AXUIElementCreateApplication(fallbackPid)
                AXUIElementSetMessagingTimeout(appElem, 0.04)
                var f2: CFTypeRef?
                if AXUIElementCopyAttributeValue(appElem, kAXFocusedUIElementAttribute as CFString, &f2) == .success,
                   let f2, CFGetTypeID(f2) == AXUIElementGetTypeID() {
                    targetElem = (f2 as! AXUIElement)
                    elemPid = fallbackPid
                }
            }
            var res = Self.inspectElementOffMain(targetElem, pid: elemPid, tAxMs: tAxMs, timeout: axTimeout)
            if !res.editable, let pt = clickLoc, primaryMaxY > 0 {
                let qx = Float(pt.x)
                let qy = Float(primaryMaxY - pt.y)
                var hitRef: AXUIElement?
                if AXUIElementCopyElementAtPosition(sysElem, qx, qy, &hitRef) == .success, let hitEl = hitRef {
                    var cur: AXUIElement? = hitEl
                    for _ in 0..<5 {
                        guard let el = cur else { break }
                        var hPid: pid_t = 0
                        AXUIElementGetPid(el, &hPid)
                        if hPid != selfPid {
                            let hRes = Self.inspectElementOffMain(el, pid: hPid, tAxMs: tAxMs, timeout: axTimeout)
                            if hRes.editable {
                                res = hRes
                                break
                            }
                        }
                        var pRef: CFTypeRef?
                        if AXUIElementCopyAttributeValue(el, kAXParentAttribute as CFString, &pRef) == .success,
                           let pRef, CFGetTypeID(pRef) == AXUIElementGetTypeID() {
                            cur = (pRef as! AXUIElement)
                        } else {
                            break
                        }
                    }
                }
            }
            Task { @MainActor [weak self] in
                guard let self, self.evalGeneration == gen else { return }
                let found = self.applyInspectionResult(res, trigger: trigger, tStart: t0, allowHide: allowHide)
                if scheduleFollowupIfMiss && !found && self.keyboard?.isVisible == false {
                    self.scheduleShortFollowupCheck()
                }
            }
        }
    }

    private func evaluateFocusedElement(for pid: pid_t, trigger: String, allowHide: Bool) -> Bool {
        evaluateFocusedElementAsync(for: pid, trigger: trigger, allowHide: allowHide)
        return false
    }

    private func evaluateFocusedElementAsync(for pid: pid_t, trigger: String, allowHide: Bool) {
        evalGeneration &+= 1
        let gen = evalGeneration
        let t0 = CACurrentMediaTime()
        let selfPid = ProcessInfo.processInfo.processIdentifier
        guard pid != 0 && pid != selfPid else { return }
        axQueue.async { [weak self] in
            let tAx0 = CACurrentMediaTime()
            let appElem = AXUIElementCreateApplication(pid)
            AXUIElementSetMessagingTimeout(appElem, 0.025)
            var focusedRef: CFTypeRef?
            let rc = AXUIElementCopyAttributeValue(appElem, kAXFocusedUIElementAttribute as CFString, &focusedRef)
            let tAxMs = (CACurrentMediaTime() - tAx0) * 1000.0
            var targetElem: AXUIElement?
            if rc == .success, let focusedRef, CFGetTypeID(focusedRef) == AXUIElementGetTypeID() {
                targetElem = (focusedRef as! AXUIElement)
            }
            let res = Self.inspectElementOffMain(targetElem, pid: pid, tAxMs: tAxMs)
            Task { @MainActor [weak self] in
                guard let self, self.evalGeneration == gen else { return }
                _ = self.applyInspectionResult(res, trigger: trigger, tStart: t0, allowHide: allowHide)
            }
        }
    }

    private func evaluateElementAsync(_ element: AXUIElement, pid: pid_t, trigger: String, tStart: CFTimeInterval, allowHide: Bool) {
        evalGeneration &+= 1
        let gen = evalGeneration
        axQueue.async { [weak self] in
            let res = Self.inspectElementOffMain(element, pid: pid, tAxMs: 0.0)
            Task { @MainActor [weak self] in
                guard let self, self.evalGeneration == gen else { return }
                _ = self.applyInspectionResult(res, trigger: trigger, tStart: tStart, allowHide: allowHide)
            }
        }
    }

    @discardableResult
    private func applyInspectionResult(
        _ res: BaldurAXInspectionResult,
        trigger: String,
        tStart: CFTimeInterval,
        allowHide: Bool
    ) -> Bool {
        guard let kbd = keyboard, kbd.autoPopupEnabled else { return false }
        if kbd.isSilencedByExternalInput {
            cancelPendingDebounces()
            return false
        }

        if res.editable {
            if isSessionLockedOrOffConsole() {
                cancelPendingDebounces()
                return false
            }
            lastFocusedElement = res.element
            lastFocusedPID = res.pid
            lastInputContextKind = res.inputContextKind
            if !res.focusedFrameTopLeft.isEmpty, let scr = NSScreen.screens.first ?? NSScreen.main {
                lastFocusedFrameInScreen = baldurQuartzToAppKitRect(res.focusedFrameTopLeft, primaryScreenMaxY: scr.frame.maxY)
            } else {
                lastFocusedFrameInScreen = .zero
            }

            if res.elemHash != currentFocusedHash {
                if res.elemHash != suppressedElementHash {
                    suppressedElementHash = 0
                }
                currentFocusedHash = res.elemHash
                onFocusedElementChanged?(res.inputContextKind)
            }
            if suppressedElementHash == res.elemHash {
                return true
            }
            let ctx = BaldurFocusPerfContext(
                trigger: trigger,
                pid: res.pid,
                role: res.role,
                tTapDown: lastTapDownTime,
                tEventStart: tStart,
                tAxFetchMs: res.tAxMs,
                tEditableMs: res.tEditMs,
                focusedFrameInScreen: lastFocusedFrameInScreen,
                inputContextKind: res.inputContextKind
            )
            triggerImmediateAutoShow(perfContext: ctx)
            return true
        } else {
            lastFocusedElement = nil
            lastFocusedPID = 0
            lastFocusedFrameInScreen = .zero
            lastInputContextKind = .normal
            if allowHide {
                if IsSecureEventInputEnabled() || kbd.isTypingRecently {
                    return false
                }
                currentFocusedHash = 0
                suppressedElementHash = 0
                onFocusedElementChanged?(.normal)
                scheduleAutoHide()
            }
            return false
        }
    }

    private nonisolated static func inspectElementWithAncestorsOffMain(
        _ element: AXUIElement?,
        pid: pid_t,
        tAxMs: Double,
        timeout: Float,
        maxDepth: Int
    ) -> BaldurAXInspectionResult {
        let first = inspectElementOffMain(element, pid: pid, tAxMs: tAxMs, timeout: timeout)
        if first.editable || element == nil || first.role == "AXWindow" || first.role == "AXApplication" {
            return first
        }
        var cur = element
        for _ in 1..<maxDepth {
            guard let el = cur else { break }
            var pRef: CFTypeRef?
            guard AXUIElementCopyAttributeValue(el, kAXParentAttribute as CFString, &pRef) == .success,
                  let pRef, CFGetTypeID(pRef) == AXUIElementGetTypeID() else {
                break
            }
            let parent = pRef as! AXUIElement
            var pPid: pid_t = pid
            AXUIElementGetPid(parent, &pPid)
            let pRes = inspectElementOffMain(parent, pid: pPid, tAxMs: tAxMs, timeout: timeout)
            if pRes.editable {
                return pRes
            }
            if pRes.role == "AXWindow" || pRes.role == "AXApplication" {
                break
            }
            cur = parent
        }
        return first
    }

    private nonisolated static func inspectElementOffMain(_ element: AXUIElement?, pid: pid_t, tAxMs: Double, timeout: Float = 0.025) -> BaldurAXInspectionResult {
        guard let element else {
            return BaldurAXInspectionResult(editable: false, role: "", pid: pid, elemHash: 0, tAxMs: tAxMs, tEditMs: 0, focusedFrameTopLeft: .zero, inputContextKind: .normal, element: nil)
        }
        let tEditStart = CACurrentMediaTime()
        AXUIElementSetMessagingTimeout(element, timeout)
        let elemHash = (CFHash(element) &* 31) ^ UInt(bitPattern: Int(pid))

        let role = copyStringAttrStatic(element, attr: kAXRoleAttribute) ?? ""
        let subrole = copyStringAttrStatic(element, attr: kAXSubroleAttribute) ?? ""
        var isEditable = false

        if editableRoles.contains(role) || subrole == "AXSearchField" || subrole == "AXSecureTextField" {
            if let en = copyBoolAttrStatic(element, attr: kAXEnabledAttribute), !en {
                isEditable = false
            } else {
                isEditable = true
            }
        } else if !nonEditableControlRoles.contains(role) {
            if let en = copyBoolAttrStatic(element, attr: kAXEnabledAttribute), !en {
                isEditable = false
            } else if copyBoolAttrStatic(element, attr: "AXEditable") == true {
                isEditable = true
            } else if textContainerRoles.contains(role) {
                var settable = DarwinBoolean(false)
                if AXUIElementIsAttributeSettable(element, kAXSelectedTextRangeAttribute as CFString, &settable) == .success,
                   settable.boolValue {
                    var valSettable = DarwinBoolean(false)
                    if AXUIElementIsAttributeSettable(element, kAXValueAttribute as CFString, &valSettable) == .success,
                       valSettable.boolValue {
                        isEditable = true
                    }
                }
            }
        }

        var frameTopLeft = CGRect.zero
        var kind: BaldurInputContextKind = .normal
        if isEditable {
            let bundleID = NSRunningApplication(processIdentifier: pid)?.bundleIdentifier?.lowercased() ?? ""
            let terminalBundles: Set<String> = [
                "com.apple.terminal", "com.googlecode.iterm2", "com.mitchellh.ghostty",
                "org.alacritty", "net.kovidgoyal.kitty", "com.github.wez.wezterm",
                "dev.warp.warp-stable", "com.microsoft.vscode", "com.todesktop.230313mzl4w4u92",
                "com.apple.dt.xcode", "dev.zed.zed", "com.sublimetext.4",
            ]
            let messagingBundles: Set<String> = [
                "com.apple.mobilesms", "com.tencent.xinwechat", "com.tinyspeck.slackmacgap",
                "com.hnc.discord", "ru.keepcoder.telegram", "com.apple.mail",
            ]
            if role == "AXSecureTextField" || subrole == "AXSecureTextField" {
                kind = .password
            } else if role == "AXSearchField" || subrole == "AXSearchField" {
                kind = .search
            } else {
                let desc = ((copyStringAttrStatic(element, attr: kAXDescriptionAttribute) ?? "") + " " +
                            (copyStringAttrStatic(element, attr: kAXPlaceholderValueAttribute) ?? "") + " " +
                            (copyStringAttrStatic(element, attr: kAXTitleAttribute) ?? "")).lowercased()
                if desc.contains("url") || desc.contains("address") || desc.contains("地址") || desc.contains("网址") || desc.contains("http") || desc.contains("website") {
                    kind = .url
                } else if desc.contains("email") || desc.contains("e-mail") || desc.contains("邮箱") {
                    kind = .email
                } else if desc.contains("search") || desc.contains("搜索") || desc.contains("查找") {
                    kind = .search
                } else if terminalBundles.contains(bundleID) || role == "AXTextArea" && (desc.contains("terminal") || desc.contains("shell") || desc.contains("editor")) {
                    kind = .terminal
                } else if messagingBundles.contains(bundleID) || desc.contains("message") || desc.contains("发送") || desc.contains("回复") {
                    kind = .messaging
                }
            }
            var posRef: CFTypeRef?
            var sizeRef: CFTypeRef?
            if AXUIElementCopyAttributeValue(element, kAXPositionAttribute as CFString, &posRef) == .success,
               AXUIElementCopyAttributeValue(element, kAXSizeAttribute as CFString, &sizeRef) == .success,
               let pr = posRef, let sr = sizeRef,
               CFGetTypeID(pr) == AXValueGetTypeID(), CFGetTypeID(sr) == AXValueGetTypeID() {
                var pt = CGPoint.zero
                var sz = CGSize.zero
                if AXValueGetValue(pr as! AXValue, .cgPoint, &pt),
                   AXValueGetValue(sr as! AXValue, .cgSize, &sz) {
                    frameTopLeft = CGRect(origin: pt, size: sz)
                }
            }
        }

        let tEditMs = (CACurrentMediaTime() - tEditStart) * 1000.0
        return BaldurAXInspectionResult(
            editable: isEditable,
            role: role.isEmpty ? subrole : role,
            pid: pid,
            elemHash: elemHash,
            tAxMs: tAxMs,
            tEditMs: tEditMs,
            focusedFrameTopLeft: frameTopLeft,
            inputContextKind: kind,
            element: isEditable ? element : nil
        )
    }

    private nonisolated static func copyStringAttrStatic(_ el: AXUIElement, attr: String) -> String? {
        var ref: CFTypeRef?
        guard AXUIElementCopyAttributeValue(el, attr as CFString, &ref) == .success else { return nil }
        return ref as? String
    }

    private nonisolated static func copyBoolAttrStatic(_ el: AXUIElement, attr: String) -> Bool? {
        var ref: CFTypeRef?
        guard AXUIElementCopyAttributeValue(el, attr as CFString, &ref) == .success else { return nil }
        if let n = ref as? NSNumber { return n.boolValue }
        return nil
    }

    private func triggerImmediateAutoShow(perfContext: BaldurFocusPerfContext) {
        if isSessionLockedOrOffConsole() {
            cancelPendingDebounces()
            return
        }
        hideWork?.cancel()
        hideWork = nil
        mouseDownCheckWork?.cancel()
        mouseDownCheckWork = nil
        tapFollowupWork?.cancel()
        tapFollowupWork = nil
        guard let kbd = keyboard, kbd.autoPopupEnabled else { return }
        if kbd.isSilencedByExternalInput { return }
        if kbd.isVisible { return }
        lastAutoShowTime = CACurrentMediaTime()
        kbd.show(animated: true, perfContext: perfContext)
    }

    private func scheduleAutoHide() {
        mouseDownCheckWork?.cancel()
        mouseDownCheckWork = nil
        tapFollowupWork?.cancel()
        tapFollowupWork = nil
        if keyboard?.isVisible == false { return }
        if IsSecureEventInputEnabled() { return }
        hideWork?.cancel()
        let work = DispatchWorkItem { [weak self] in
            guard let self, let kbd = self.keyboard, kbd.autoPopupEnabled else { return }
            if IsSecureEventInputEnabled() || kbd.isTypingRecently { return }
            baldurKbdPerfLog("[kbd-focus] autoHide firing activePID=\(self.activePID) lastFocusedPID=\(self.lastFocusedPID)")
            kbd.hide(animated: true, manual: false)
        }
        hideWork = work
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.16, execute: work)
    }

    private func cancelPendingDebounces() {
        hideWork?.cancel()
        hideWork = nil
        mouseDownCheckWork?.cancel()
        mouseDownCheckWork = nil
        tapFollowupWork?.cancel()
        tapFollowupWork = nil
        cancelDoubleTapBurst()
        pendingDoubleTapUpCheck = false
        cancelSecureChecks()
    }
}
