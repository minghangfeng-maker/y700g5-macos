// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native macOS QuickType Prediction Engine (backed by NSSpellChecker + inline predictions)
// & Zero-Latency Synthesized iPadOS Key-Click Audio Feedback (AVAudioEngine).

import AppKit
import AVFoundation
import Carbon
import Foundation

// -----------------------------------------------------------------------------
// 1. Native macOS QuickType Prediction & Autocorrect Engine
// -----------------------------------------------------------------------------
@MainActor
final class BaldurQuickTypeEngine {
    private(set) var candidates: [String] = []
    private(set) var currentPartialWord: String = ""
    var onCandidatesUpdated: (([String]) -> Void)?

    private var spellDocTag: Int = 0
    private var generation: UInt64 = 0
    private var debounceWork: DispatchWorkItem?

    init() {
        spellDocTag = NSSpellChecker.uniqueSpellDocumentTag()
    }

    deinit {
        let tag = spellDocTag
        DispatchQueue.main.async {
            NSSpellChecker.shared.closeSpellDocument(withTag: tag)
        }
    }

    func clear() {
        generation &+= 1
        debounceWork?.cancel()
        debounceWork = nil
        currentPartialWord = ""
        if !candidates.isEmpty {
            candidates = []
            onCandidatesUpdated?([])
        }
    }

    /// Update QuickType suggestions asynchronously from the text preceding the caret.
    /// Strictly disabled for passwords, Secure Event Input, Chinese IME, terminal/code, and URL bars.
    func updateContext(
        _ textBeforeCursor: String,
        isPassword: Bool = false,
        isChinese: Bool = false,
        isTerminal: Bool = false,
        isURL: Bool = false
    ) {
        debounceWork?.cancel()
        debounceWork = nil
        guard !isPassword, !IsSecureEventInputEnabled(), !isChinese, !isTerminal, !isURL else {
            clear()
            return
        }
        let trimmed = textBeforeCursor
        guard !trimmed.isEmpty else {
            clear()
            return
        }

        generation &+= 1
        let gen = generation

        var wordStart = trimmed.endIndex
        while wordStart > trimmed.startIndex {
            let prev = trimmed.index(before: wordStart)
            let ch = trimmed[prev]
            if ch.isLetter || ch == "'" {
                wordStart = prev
            } else {
                break
            }
        }
        let partial = String(trimmed[wordStart..<trimmed.endIndex])
        currentPartialWord = partial

        let work = DispatchWorkItem { [weak self] in
            guard let self, self.generation == gen else { return }
            self.queryNativeSpellChecker(fullText: trimmed, partial: partial, gen: gen)
        }
        debounceWork = work
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.075, execute: work)
    }

    private func queryNativeSpellChecker(fullText: String, partial: String, gen: UInt64) {
        guard gen == generation, !IsSecureEventInputEnabled() else { return }
        let nsStr = fullText as NSString
        let totalLen = nsStr.length
        guard totalLen > 0 else {
            applyCandidates([], gen: gen)
            return
        }

        let partialLen = (partial as NSString).length
        let wordRange = NSRange(location: max(0, totalLen - partialLen), length: partialLen)
        let tag = spellDocTag

        var opts: [NSSpellChecker.OptionKey: Any] = [:]
        if #available(macOS 14.0, *) {
            opts[NSSpellChecker.OptionKey.generateInlinePredictionsKey] = true
        }
        let types: NSTextCheckingResult.CheckingType = [.spelling, .correction]
        let selectedRange = NSRange(location: totalLen, length: 0)

        _ = NSSpellChecker.shared.requestCandidates(
            forSelectedRange: selectedRange,
            in: fullText,
            types: types.rawValue,
            options: opts,
            inSpellDocumentWithTag: tag
        ) { [weak self] _, results in
            let replacements = results.compactMap { $0.replacementString }
            Task { @MainActor [weak self] in
                guard let self, self.generation == gen, !IsSecureEventInputEnabled() else { return }
                var out: [String] = []
                var seen = Set<String>()

                func push(_ s: String) {
                    let t = s.trimmingCharacters(in: .whitespacesAndNewlines)
                    guard !t.isEmpty, t.count <= 24, seen.insert(t.lowercased()).inserted else { return }
                    out.append(t)
                }

                if !partial.isEmpty {
                    push(partial)
                }
                for rep in replacements {
                    push(rep)
                    if out.count >= 4 { break }
                }

                if !partial.isEmpty && out.count < 3 && wordRange.location + wordRange.length <= totalLen {
                    if let corr = NSSpellChecker.shared.correction(forWordRange: wordRange, in: fullText, language: "en", inSpellDocumentWithTag: tag) {
                        push(corr)
                    }
                    if let comps = NSSpellChecker.shared.completions(forPartialWordRange: wordRange, in: fullText, language: "en", inSpellDocumentWithTag: tag) {
                        for c in comps.prefix(4) {
                            push(c)
                            if out.count >= 3 { break }
                        }
                    }
                    if out.count < 3, let guesses = NSSpellChecker.shared.guesses(forWordRange: wordRange, in: fullText, language: "en", inSpellDocumentWithTag: tag) {
                        for g in guesses.prefix(3) {
                            push(g)
                            if out.count >= 3 { break }
                        }
                    }
                }

                self.applyCandidates(Array(out.prefix(3)), gen: gen)
            }
        }
    }

    private func applyCandidates(_ list: [String], gen: UInt64) {
        guard gen == generation, !IsSecureEventInputEnabled() else { return }
        if candidates != list {
            candidates = list
            onCandidatesUpdated?(list)
        }
    }
}

// -----------------------------------------------------------------------------
// 2. Zero-Latency Pre-Synthesized iPadOS Key-Click Sound Engine
//    All AVAudioEngine creation, start(), buffer scheduling, and teardown run
//    strictly off @MainActor on a dedicated serial queue so show()/play() NEVER
//    block UI frames, while hide()/disable cleanly tears down the AudioUnit.
// -----------------------------------------------------------------------------
final class BaldurKeySoundAudioCore: @unchecked Sendable {
    private let queue = DispatchQueue(label: "org.baldur.keyboard.audio", qos: .userInitiated)
    private let stateLock = NSLock()
    private var desiredActive: Bool = false

    private var engine: AVAudioEngine?
    private var player: AVAudioPlayerNode?
    private var bufLetter: AVAudioPCMBuffer?
    private var bufMod: AVAudioPCMBuffer?
    private var bufDelete: AVAudioPCMBuffer?
    private var bufSpace: AVAudioPCMBuffer?
    private var isStarted: Bool = false
    private var consecutiveFailures: Int = 0
    private var nextRetryMonotonic: CFAbsoluteTime = 0

    func warmUpAsync() {
        queue.async { [self] in
            ensureBuffersPreparedOnQueue()
        }
    }

    func resumeAsync() {
        stateLock.lock()
        desiredActive = true
        stateLock.unlock()
        queue.async { [self] in
            consecutiveFailures = 0
            nextRetryMonotonic = 0
            guard isDesiredActive() else { return }
            ensureStartedOnQueue()
        }
    }

    func suspendAsync() {
        stateLock.lock()
        desiredActive = false
        stateLock.unlock()
        queue.async { [self] in
            teardownOnQueue()
        }
    }

    func playAsync(_ style: BaldurKeySoundEngine.ClickStyle) {
        stateLock.lock()
        let active = desiredActive
        stateLock.unlock()
        guard active else { return }
        queue.async { [self] in
            guard isDesiredActive() else { return }
            if !isStarted {
                let now = CFAbsoluteTimeGetCurrent()
                if now < nextRetryMonotonic { return }
                ensureStartedOnQueue()
            }
            guard isStarted, isDesiredActive(), let player else { return }
            let buf: AVAudioPCMBuffer?
            switch style {
            case .letter:   buf = bufLetter
            case .modifier: buf = bufMod
            case .delete:   buf = bufDelete
            case .space:    buf = bufSpace
            }
            guard let buf else { return }
            do {
                try BaldurHidBridge.catchObjCException {
                    player.scheduleBuffer(buf, at: nil, options: .interrupts, completionHandler: nil)
                    if !player.isPlaying {
                        player.play()
                    }
                }
            } catch {
                teardownOnQueue()
                consecutiveFailures = min(consecutiveFailures + 1, 5)
                let delay = min(16.0, pow(2.0, Double(consecutiveFailures - 1)))
                nextRetryMonotonic = CFAbsoluteTimeGetCurrent() + delay
            }
        }
    }

    private func isDesiredActive() -> Bool {
        stateLock.lock()
        let v = desiredActive
        stateLock.unlock()
        return v
    }

    private func ensureBuffersPreparedOnQueue() {
        guard bufLetter == nil else { return }
        let fmt = AVAudioFormat(standardFormatWithSampleRate: 48000, channels: 1)!
        bufLetter = synthClick(format: fmt, freqHz: 1520.0, durMs: 7.0, gain: 0.42)
        bufMod    = synthClick(format: fmt, freqHz: 1080.0, durMs: 8.5, gain: 0.48)
        bufDelete = synthClick(format: fmt, freqHz: 860.0,  durMs: 9.0, gain: 0.50)
        bufSpace  = synthClick(format: fmt, freqHz: 1240.0, durMs: 8.0, gain: 0.45)
    }

    private func ensureStartedOnQueue() {
        guard !isStarted, isDesiredActive() else { return }
        let now = CFAbsoluteTimeGetCurrent()
        if now < nextRetryMonotonic { return }
        ensureBuffersPreparedOnQueue()
        let eng = AVAudioEngine()
        let node = AVAudioPlayerNode()
        var startError: Error?
        var cancelledAfterStart = false

        do {
            try BaldurHidBridge.catchObjCException {
                eng.attach(node)
                let fmt = AVAudioFormat(standardFormatWithSampleRate: 48000, channels: 1)!
                eng.connect(node, to: eng.mainMixerNode, format: fmt)
                eng.mainMixerNode.outputVolume = 0.28
                do {
                    try eng.start()
                } catch {
                    startError = error
                    return
                }
                guard isDesiredActive() else {
                    cancelledAfterStart = true
                    node.stop()
                    eng.stop()
                    eng.reset()
                    return
                }
                node.play()
            }
            if cancelledAfterStart {
                return
            }
            if let err = startError {
                throw err
            }
            engine = eng
            player = node
            isStarted = true
            consecutiveFailures = 0
            nextRetryMonotonic = 0
        } catch {
            try? BaldurHidBridge.catchObjCException {
                node.stop()
                eng.stop()
                eng.reset()
            }
            engine = nil
            player = nil
            isStarted = false
            consecutiveFailures = min(consecutiveFailures + 1, 5)
            let delay = min(16.0, pow(2.0, Double(consecutiveFailures - 1)))
            nextRetryMonotonic = CFAbsoluteTimeGetCurrent() + delay
        }
    }

    private func teardownOnQueue() {
        guard isStarted || engine != nil else { return }
        let p = player
        let e = engine
        player = nil
        engine = nil
        isStarted = false
        try? BaldurHidBridge.catchObjCException {
            p?.stop()
            e?.stop()
            e?.reset()
        }
    }

    private func synthClick(format: AVAudioFormat, freqHz: Double, durMs: Double, gain: Float) -> AVAudioPCMBuffer? {
        let frames = AVAudioFrameCount(format.sampleRate * durMs / 1000.0)
        guard let buf = AVAudioPCMBuffer(pcmFormat: format, frameCapacity: frames) else { return nil }
        buf.frameLength = frames
        guard let ch = buf.floatChannelData?[0] else { return nil }
        let sr = format.sampleRate
        for i in 0..<Int(frames) {
            let t = Double(i) / sr
            let env = Float(exp(-t * 620.0))
            let attack = min(1.0, Float(i) / 14.0)
            let tone = sin(2.0 * Double.pi * freqHz * t) * 0.65 + sin(2.0 * Double.pi * freqHz * 2.18 * t) * 0.35
            ch[i] = Float(tone) * env * attack * gain
        }
        return buf
    }
}

@MainActor
final class BaldurKeySoundEngine {
    enum ClickStyle: Sendable {
        case letter
        case modifier
        case delete
        case space
    }

    var enabled: Bool = true {
        didSet {
            if !enabled {
                core.suspendAsync()
            } else if isVisibleRequested {
                core.resumeAsync()
            }
        }
    }

    private let core = BaldurKeySoundAudioCore()
    private var isVisibleRequested: Bool = false

    func warmUp() {
        core.warmUpAsync()
    }

    func resume() {
        isVisibleRequested = true
        guard enabled else { return }
        core.resumeAsync()
    }

    func suspend() {
        isVisibleRequested = false
        core.suspendAsync()
    }

    func play(_ style: ClickStyle) {
        guard enabled else { return }
        core.playAsync(style)
    }
}
