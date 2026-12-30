// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native macOS Carbon Text Input Source (TIS) manager for BALDUR Virtual Keyboard.
// Zero polling: strictly driven by kTISNotifySelectedKeyboardInputSourceChanged,
// kTISNotifyEnabledKeyboardInputSourcesChanged, and global flagsChanged events.
// Supports all native & third-party macOS IMEs (Apple Pinyin, WeChat, Sogou, Rime/Squirrel, etc.).

import AppKit
import Carbon
import Combine
import Foundation

struct BaldurInputSourceItem: Identifiable, Equatable {
    let id: String
    let localizedName: String
    let shortName: String
    let isChinese: Bool
    let isSelected: Bool
}

@MainActor
final class BaldurInputSourceManager: ObservableObject {
    @Published private(set) var sources: [BaldurInputSourceItem] = []
    @Published private(set) var currentSourceID: String = ""
    @Published private(set) var currentSourceName: String = "ABC"
    @Published private(set) var isChineseActive: Bool = false
    @Published private(set) var isCapsLockOn: Bool = false

    var onChange: (() -> Void)?

    private var flagsMonitor: Any?
    private var dncObservers: [NSObjectProtocol] = []
    private var switchGeneration: UInt64 = 0
    private var pendingSwitchWorkItem: DispatchWorkItem?
    private(set) var isSwitchingViaGlobe: Bool = false

    init() {
        refresh()
    }

    func start() {
        refresh()
        let dnc = DistributedNotificationCenter.default()
        let names = [
            Notification.Name(kTISNotifySelectedKeyboardInputSourceChanged as String),
            Notification.Name(kTISNotifyEnabledKeyboardInputSourcesChanged as String),
        ]
        for name in names {
            let obs = dnc.addObserver(forName: name, object: nil, queue: .main) { [weak self] _ in
                Task { @MainActor [weak self] in
                    self?.refresh()
                }
            }
            dncObservers.append(obs)
        }
        flagsMonitor = NSEvent.addGlobalMonitorForEvents(matching: .flagsChanged) { [weak self] ev in
            let caps = ev.modifierFlags.contains(.capsLock)
            Task { @MainActor [weak self] in
                guard let self, self.isCapsLockOn != caps else { return }
                self.isCapsLockOn = caps
                self.onChange?()
            }
        }
    }

    func stop() {
        cancelPendingSwitch()
        let dnc = DistributedNotificationCenter.default()
        for obs in dncObservers { dnc.removeObserver(obs) }
        dncObservers.removeAll()
        if let m = flagsMonitor {
            NSEvent.removeMonitor(m)
            flagsMonitor = nil
        }
    }

    func cancelPendingSwitch() {
        switchGeneration &+= 1
        pendingSwitchWorkItem?.cancel()
        pendingSwitchWorkItem = nil
        isSwitchingViaGlobe = false
    }

    var isSecureEventInputEnabled: Bool {
        IsSecureEventInputEnabled()
    }

    private func queryCurrentInputSourceID() -> String {
        let curRef = TISCopyCurrentKeyboardInputSource()?.takeRetainedValue()
        return curRef.flatMap { stringProperty($0, key: kTISPropertyInputSourceID) } ?? ""
    }

    func refresh() {
        let curRef = TISCopyCurrentKeyboardInputSource()?.takeRetainedValue()
        let curID = curRef.flatMap { stringProperty($0, key: kTISPropertyInputSourceID) } ?? ""

        let filter: [CFString: Any] = [
            kTISPropertyInputSourceCategory: kTISCategoryKeyboardInputSource as Any,
            kTISPropertyInputSourceIsEnabled: kCFBooleanTrue as Any,
            kTISPropertyInputSourceIsSelectCapable: kCFBooleanTrue as Any,
        ]
        var list: [BaldurInputSourceItem] = []
        if let rawList = TISCreateInputSourceList(filter as CFDictionary, false)?.takeRetainedValue() as? [TISInputSource] {
            for src in rawList {
                guard let sid = stringProperty(src, key: kTISPropertyInputSourceID) else { continue }
                if sid.contains("PressAndHold") || sid.contains("CharacterPalette") { continue }
                let fullName = stringProperty(src, key: kTISPropertyLocalizedName) ?? sid
                let isZh = isChineseSource(id: sid, src: src)
                let item = BaldurInputSourceItem(
                    id: sid,
                    localizedName: fullName,
                    shortName: makeShortName(id: sid, localized: fullName, isChinese: isZh),
                    isChinese: isZh,
                    isSelected: sid == curID
                )
                list.append(item)
            }
        }

        sources = list
        currentSourceID = curID
        if let active = list.first(where: { $0.isSelected }) {
            currentSourceName = active.shortName
            isChineseActive = active.isChinese
        } else if let curRef {
            let fullName = stringProperty(curRef, key: kTISPropertyLocalizedName) ?? "ABC"
            let isZh = isChineseSource(id: curID, src: curRef)
            currentSourceName = makeShortName(id: curID, localized: fullName, isChinese: isZh)
            isChineseActive = isZh
        }

        let hidFlags = CGEventSource.flagsState(.hidSystemState)
        isCapsLockOn = hidFlags.contains(.maskAlphaShift)
        onChange?()
    }

    /// Short press on Globe key: cycles native macOS input sources.
    func cycleNextInputSource(hidFallback: @escaping () -> Void) {
        cancelPendingSwitch()
        refresh()
        if isSecureEventInputEnabled || sources.count < 2 {
            hidFallback()
            return
        }
        let targetID: String
        if let idx = sources.firstIndex(where: { $0.id == currentSourceID }) {
            let nextIdx = (idx + 1) % sources.count
            targetID = sources[nextIdx].id
        } else {
            targetID = sources[0].id
        }
        guard targetID != currentSourceID else { return }
        switchToInputSource(id: targetID, hidGlobe: hidFallback)
    }

    /// Switch to `targetID`: returns immediately if already active, tries direct TISSelectInputSource
    /// and verifies immediately, and ONLY falls back to bounded generation-checked Globe 0x029D
    /// cycling if direct TIS selection did not take effect.
    func switchToInputSource(id targetID: String, hidGlobe: @escaping () -> Void) {
        cancelPendingSwitch()
        if queryCurrentInputSourceID() == targetID {
            refresh()
            return
        }

        let gen = switchGeneration
        if tryDirectTISSelect(id: targetID) {
            if queryCurrentInputSourceID() == targetID {
                refresh()
                return
            }
            let verifyWork = DispatchWorkItem { [weak self] in
                guard let self, self.switchGeneration == gen else { return }
                self.pendingSwitchWorkItem = nil
                if self.queryCurrentInputSourceID() == targetID {
                    self.refresh()
                    return
                }
                let maxHops = max(1, min(self.sources.count, 6))
                self.stepBoundedGlobeFallback(targetID: targetID, remainingHops: maxHops, gen: gen, hidGlobe: hidGlobe)
            }
            pendingSwitchWorkItem = verifyWork
            DispatchQueue.main.asyncAfter(deadline: .now() + 0.06, execute: verifyWork)
            return
        }

        let maxHops = max(1, min(sources.count, 6))
        stepBoundedGlobeFallback(targetID: targetID, remainingHops: maxHops, gen: gen, hidGlobe: hidGlobe)
    }

    private func stepBoundedGlobeFallback(targetID: String, remainingHops: Int, gen: UInt64, hidGlobe: @escaping () -> Void) {
        guard switchGeneration == gen else { return }
        if queryCurrentInputSourceID() == targetID {
            isSwitchingViaGlobe = false
            pendingSwitchWorkItem = nil
            refresh()
            return
        }
        if remainingHops <= 0 {
            isSwitchingViaGlobe = false
            pendingSwitchWorkItem = nil
            _ = tryDirectTISSelect(id: targetID)
            refresh()
            return
        }
        isSwitchingViaGlobe = true
        hidGlobe()
        let work = DispatchWorkItem { [weak self] in
            guard let self, self.switchGeneration == gen else { return }
            self.pendingSwitchWorkItem = nil
            if self.queryCurrentInputSourceID() == targetID {
                self.isSwitchingViaGlobe = false
                self.refresh()
                return
            }
            self.stepBoundedGlobeFallback(targetID: targetID, remainingHops: remainingHops - 1, gen: gen, hidGlobe: hidGlobe)
        }
        pendingSwitchWorkItem = work
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.25, execute: work)
    }

    @discardableResult
    func selectInputSource(id targetID: String) -> Bool {
        cancelPendingSwitch()
        if queryCurrentInputSourceID() == targetID {
            refresh()
            return true
        }
        guard tryDirectTISSelect(id: targetID) else {
            return false
        }
        if queryCurrentInputSourceID() == targetID {
            refresh()
            return true
        }
        let gen = switchGeneration
        let work = DispatchWorkItem { [weak self] in
            guard let self, self.switchGeneration == gen else { return }
            self.pendingSwitchWorkItem = nil
            self.refresh()
        }
        pendingSwitchWorkItem = work
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.04, execute: work)
        return true
    }

    private func tryDirectTISSelect(id targetID: String) -> Bool {
        let filter: [CFString: Any] = [
            kTISPropertyInputSourceID: targetID,
        ]
        guard let rawList = TISCreateInputSourceList(filter as CFDictionary, false)?.takeRetainedValue() as? [TISInputSource],
              let target = rawList.first else {
            return false
        }
        return TISSelectInputSource(target) == noErr
    }

    private func stringProperty(_ src: TISInputSource, key: CFString) -> String? {
        guard let ptr = TISGetInputSourceProperty(src, key) else { return nil }
        return Unmanaged<CFString>.fromOpaque(ptr).takeUnretainedValue() as String
    }

    private func isChineseSource(id: String, src: TISInputSource) -> Bool {
        let low = id.lowercased()
        if low.contains("scim") || low.contains("tcim") || low.contains("pinyin") ||
           low.contains("wubi") || low.contains("shuangpin") || low.contains("chinese") ||
           low.contains("rime") || low.contains("squirrel") || low.contains("sogou") ||
           low.contains("wetype") || low.contains("wechat") {
            return true
        }
        if let ptr = TISGetInputSourceProperty(src, kTISPropertyInputSourceLanguages) {
            let langs = Unmanaged<CFArray>.fromOpaque(ptr).takeUnretainedValue() as? [String] ?? []
            if langs.contains(where: { $0.hasPrefix("zh") }) { return true }
        }
        return false
    }

    private func makeShortName(id: String, localized: String, isChinese: Bool) -> String {
        let low = id.lowercased()
        if low.contains("squirrel") || low.contains("rime") { return "Rime" }
        if low.contains("wetype") || low.contains("wechat") { return "微信输入法" }
        if low.contains("sogou") { return "搜狗拼音" }
        if low.contains("itabc") || low.contains("pinyin") { return "简体拼音" }
        if low.contains("wubi") { return "五笔" }
        if low.hasSuffix(".abc") || localized == "ABC" { return "ABC" }
        if low.hasSuffix(".us") || localized == "U.S." { return "English" }
        if isChinese && localized.count > 8 { return "中文" }
        return localized
    }
}
