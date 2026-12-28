// SPDX-License-Identifier: BSD-2-Clause-Patent
// Dynamic bridge to Apple's native /usr/lib/libmecabra.dylib Simplified Chinese Pinyin engine.
// Provides macOS/iOS native sentence-level Pinyin conversion, frequency ranking, and emoji predictions
// with zero bundled dictionary files.
import Foundation
import Darwin

struct MecabraCandidateItem {
    let surface: String
    let analysis: String
    let pinyinQuery: String
}

final class MecabraBridge {
    private typealias CreateFn = @convention(c) (Int32, UnsafeRawPointer?, Int32) -> UnsafeMutableRawPointer?
    private typealias AnalyzeFn = @convention(c) (UnsafeMutableRawPointer?, CFString, UInt64, UnsafeRawPointer?) -> Void
    private typealias NextFn = @convention(c) (UnsafeMutableRawPointer?) -> UnsafeRawPointer?
    private typealias StrFn = @convention(c) (UnsafeRawPointer?) -> Unmanaged<CFString>?
    private typealias ReleaseFn = @convention(c) (UnsafeMutableRawPointer?) -> Void

    private var handle: UnsafeMutableRawPointer?
    private var mecabra: UnsafeMutableRawPointer?
    private var fnAnalyze: AnalyzeFn?
    private var fnNext: NextFn?
    private var fnSurface: StrFn?
    private var fnAnalysis: StrFn?
    private var fnRelease: ReleaseFn?

    var isReady: Bool { mecabra != nil }

    init() {
        guard let h = dlopen("/usr/lib/libmecabra.dylib", RTLD_NOW | RTLD_GLOBAL) else {
            return
        }
        handle = h
        guard let sCreate = dlsym(h, "MecabraCreateWithOptions"),
              let sAnalyze = dlsym(h, "MecabraAnalyzeString"),
              let sNext = dlsym(h, "MecabraGetNextCandidate"),
              let sSurface = dlsym(h, "MecabraCandidateGetSurface"),
              let sAnalysis = dlsym(h, "MecabraCandidateGetAnalysisString"),
              let sRelease = dlsym(h, "MecabraRelease") else {
            return
        }
        let create = unsafeBitCast(sCreate, to: CreateFn.self)
        fnAnalyze = unsafeBitCast(sAnalyze, to: AnalyzeFn.self)
        fnNext = unsafeBitCast(sNext, to: NextFn.self)
        fnSurface = unsafeBitCast(sSurface, to: StrFn.self)
        fnAnalysis = unsafeBitCast(sAnalysis, to: StrFn.self)
        fnRelease = unsafeBitCast(sRelease, to: ReleaseFn.self)
        // Type 2 = Simplified Chinese Pinyin (verified on macOS 27.3 26C5035r).
        mecabra = create(2, nil, 0)
    }

    deinit {
        if let m = mecabra, let rel = fnRelease {
            rel(m)
        }
    }

    func query(pinyin: String, limit: Int = 24) -> [MecabraCandidateItem] {
        guard let m = mecabra, let analyze = fnAnalyze, let next = fnNext, let getSurface = fnSurface else {
            return []
        }
        let cleaned = pinyin.lowercased().filter { $0 >= "a" && $0 <= "z" }
        guard !cleaned.isEmpty else { return [] }

        analyze(m, cleaned as CFString, 0, nil)
        var items: [MecabraCandidateItem] = []
        var seen = Set<String>()
        for _ in 0..<(limit * 2) {
            guard let cand = next(m) else { break }
            guard let surf = getSurface(cand)?.takeUnretainedValue() as String?, !surf.isEmpty else {
                continue
            }
            if seen.contains(surf) { continue }
            seen.insert(surf)
            let anal = (fnAnalysis?(cand)?.takeUnretainedValue() as String?) ?? cleaned
            items.append(MecabraCandidateItem(surface: surf, analysis: anal, pinyinQuery: cleaned))
            if items.count >= limit { break }
        }
        return items
    }

    /// Merge candidates across multiple T9 Pinyin segmentations, prioritizing full-word matches.
    func queryT9(segmentations: [T9Engine.Segmentation], limit: Int = 36) -> [MecabraCandidateItem] {
        var fullMatches: [MecabraCandidateItem] = []
        var partialMatches: [MecabraCandidateItem] = []
        var seen = Set<String>()

        for (idx, seg) in segmentations.prefix(8).enumerated() {
            let q = seg.joined
            let perLimit = idx < 2 ? 14 : (idx < 4 ? 8 : 5)
            let cands = query(pinyin: q, limit: perLimit)
            for item in cands {
                if seen.contains(item.surface) { continue }
                seen.insert(item.surface)
                // Full coverage heuristic: analysis covers full query or multi-char phrase.
                let analClean = item.analysis.lowercased().filter { $0 >= "a" && $0 <= "z" }
                if analClean.count >= q.count || item.surface.count >= seg.syllables.count {
                    fullMatches.append(item)
                } else {
                    partialMatches.append(item)
                }
            }
        }
        let combined = fullMatches + partialMatches
        return Array(combined.prefix(limit))
    }
}
