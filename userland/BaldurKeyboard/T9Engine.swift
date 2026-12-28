// SPDX-License-Identifier: BSD-2-Clause-Patent
// Standard Mandarin Pinyin T9 (9-key) lattice segmenter for BaldurKeyboard.
// Maps 9-key digits (2..9) to valid Mandarin Pinyin syllable sequences for Apple's libmecabra.
import Foundation

final class T9Engine {
    static let digitMap: [Character: Character] = [
        "a": "2", "b": "2", "c": "2",
        "d": "3", "e": "3", "f": "3",
        "g": "4", "h": "4", "i": "4",
        "j": "5", "k": "5", "l": "5",
        "m": "6", "n": "6", "o": "6",
        "p": "7", "q": "7", "r": "7", "s": "7",
        "t": "8", "u": "8", "v": "8",
        "w": "9", "x": "9", "y": "9", "z": "9"
    ]

    // Complete standard Mandarin Pinyin syllable inventory (ordered with common forms first).
    static let allSyllables: [String] = [
        "a", "ai", "an", "ang", "ao",
        "ba", "bai", "ban", "bang", "bao", "bei", "ben", "beng", "bi", "bian", "biao", "bie", "bin", "bing", "bo", "bu",
        "ca", "cai", "can", "cang", "cao", "ce", "cen", "ceng", "cha", "chai", "chan", "chang", "chao", "che", "chen", "cheng", "chi", "chong", "chou", "chu", "chua", "chuai", "chuan", "chuang", "chui", "chun", "chuo", "ci", "cong", "cou", "cu", "cuan", "cui", "cun", "cuo",
        "da", "dai", "dan", "dang", "dao", "de", "dei", "den", "deng", "di", "dia", "dian", "diao", "die", "ding", "diu", "dong", "dou", "du", "duan", "dui", "dun", "duo",
        "e", "ei", "en", "eng", "er",
        "fa", "fan", "fang", "fei", "fen", "feng", "fo", "fou", "fu",
        "ga", "gai", "gan", "gang", "gao", "ge", "gei", "gen", "geng", "gong", "gou", "gu", "gua", "guai", "guan", "guang", "gui", "gun", "guo",
        "ha", "hai", "han", "hang", "hao", "he", "hei", "hen", "heng", "hong", "hou", "hu", "hua", "huai", "huan", "huang", "hui", "hun", "huo",
        "ji", "jia", "jian", "jiang", "jiao", "jie", "jin", "jing", "jiong", "jiu", "ju", "juan", "jue", "jun",
        "ka", "kai", "kan", "kang", "kao", "ke", "kei", "ken", "keng", "kong", "kou", "ku", "kua", "kuai", "kuan", "kuang", "kui", "kun", "kuo",
        "la", "lai", "lan", "lang", "lao", "le", "lei", "leng", "li", "lia", "lian", "liang", "liao", "lie", "lin", "ling", "liu", "lo", "long", "lou", "lu", "luan", "lue", "lun", "luo", "lv", "lve",
        "ma", "mai", "man", "mang", "mao", "me", "mei", "men", "meng", "mi", "mian", "miao", "mie", "min", "ming", "miu", "mo", "mou", "mu",
        "na", "nai", "nan", "nang", "nao", "ne", "nei", "nen", "neng", "ni", "nian", "niang", "niao", "nie", "nin", "ning", "niu", "nong", "nou", "nu", "nuan", "nue", "nun", "nuo", "nv", "nve",
        "o", "ou",
        "pa", "pai", "pan", "pang", "pao", "pei", "pen", "peng", "pi", "pian", "piao", "pie", "pin", "ping", "po", "pou", "pu",
        "qi", "qia", "qian", "qiang", "qiao", "qie", "qin", "qing", "qiong", "qiu", "qu", "quan", "que", "qun",
        "ran", "rang", "rao", "re", "ren", "reng", "ri", "rong", "rou", "ru", "rua", "ruan", "rui", "run", "ruo",
        "sa", "sai", "san", "sang", "sao", "se", "sen", "seng", "sha", "shai", "shan", "shang", "shao", "she", "shei", "shen", "sheng", "shi", "shou", "shu", "shua", "shuai", "shuan", "shuang", "shui", "shun", "shuo", "si", "song", "sou", "su", "suan", "sui", "sun", "suo",
        "ta", "tai", "tan", "tang", "tao", "te", "teng", "ti", "tian", "tiao", "tie", "ting", "tong", "tou", "tu", "tuan", "tui", "tun", "tuo",
        "wa", "wai", "wan", "wang", "wei", "wen", "weng", "wo", "wu",
        "xi", "xia", "xian", "xiang", "xiao", "xie", "xin", "xing", "xiong", "xiu", "xu", "xuan", "xue", "xun",
        "ya", "yan", "yang", "yao", "ye", "yi", "yin", "ying", "yo", "yong", "you", "yu", "yuan", "yue", "yun",
        "za", "zai", "zan", "zang", "zao", "ze", "zei", "zen", "zeng", "zha", "zhai", "zhan", "zhang", "zhao", "zhe", "zhei", "zhen", "zheng", "zhi", "zhong", "zhou", "zhu", "zhua", "zhuai", "zhuan", "zhuang", "zhui", "zhun", "zhuo", "zi", "zong", "zou", "zu", "zuan", "zui", "zun", "zuo"
    ]

    // High-frequency syllables boosted to the top of sidebar & beam search.
    static let commonBoost: Set<String> = [
        "wo", "ni", "ta", "de", "le", "shi", "bu", "zai", "you", "he", "ren", "zhe", "zhong", "da", "wei",
        "shang", "ge", "guo", "yi", "dao", "shuo", "men", "hui", "ke", "yao", "jiu", "chu", "ye", "hao",
        "kan", "lai", "qu", "duo", "xiao", "tian", "jin", "ming", "nian", "yue", "ri", "shi", "jian", "di",
        "fang", "xin", "xiang", "zhi", "dao", "neng", "hen", "hai", "dou", "mei", "shen", "me", "zen",
        "ma", "ba", "ne", "a", "ya", "ba", "gei", "dui", "cong", "ba", "rang", "bei", "xiang", "yong",
        "zuo", "kai", "guan", "dian", "hua", "wang", "luo", "ping", "ban", "shu", "ru", "fa", "jian", "pan"
    ]

    private var exactByDigits: [String: [String]] = [:]
    private var prefixByDigits: [String: [String]] = [:]

    init() {
        for syl in Self.allSyllables {
            let sig = Self.toDigits(syl)
            exactByDigits[sig, default: []].append(syl)
            var pref = ""
            for ch in sig {
                pref.append(ch)
                if prefixByDigits[pref] == nil {
                    prefixByDigits[pref] = []
                }
                if !(prefixByDigits[pref]!.contains(syl)) {
                    prefixByDigits[pref]!.append(syl)
                }
            }
        }
        let rank: (String, String) -> Bool = { a, b in
            let ba = Self.commonBoost.contains(a)
            let bb = Self.commonBoost.contains(b)
            if ba != bb { return ba }
            if a.count != b.count { return a.count < b.count }
            return a < b
        }
        for k in exactByDigits.keys {
            exactByDigits[k]?.sort(by: rank)
        }
        for k in prefixByDigits.keys {
            prefixByDigits[k]?.sort(by: rank)
        }
    }

    static func toDigits(_ pinyin: String) -> String {
        var out = ""
        out.reserveCapacity(pinyin.count)
        for ch in pinyin.lowercased() {
            if let d = digitMap[ch] {
                out.append(d)
            }
        }
        return out
    }

    /// Valid Pinyin syllables matching the start of `remainingDigits` (for iOS-style left sidebar).
    func sidebarSyllables(for remainingDigits: String) -> [String] {
        guard !remainingDigits.isEmpty else { return [] }
        var result: [String] = []
        var seen = Set<String>()
        let maxLen = min(6, remainingDigits.count)
        // Prefer longer exact matches first (e.g. "64426" -> "ni", "mi", then "n", "m", "o").
        for len in stride(from: maxLen, through: 1, by: -1) {
            let sub = String(remainingDigits.prefix(len))
            if let list = exactByDigits[sub] {
                for s in list where !seen.contains(s) {
                    seen.insert(s)
                    result.append(s)
                }
            }
        }
        // Also allow single-letter initials for abbreviation typing (e.g. "64" -> "n", "m").
        if let first = remainingDigits.first {
            let letters = Self.lettersForDigit(first)
            for l in letters where !seen.contains(l) {
                seen.insert(l)
                result.append(l)
            }
        }
        // If no exact match yet (e.g. partial syllable "946"), show prefix completions.
        if result.count < 4, let prefs = prefixByDigits[String(remainingDigits.prefix(min(4, remainingDigits.count)))] {
            for s in prefs.prefix(6) where !seen.contains(s) {
                seen.insert(s)
                result.append(s)
            }
        }
        return Array(result.prefix(12))
    }

    static func lettersForDigit(_ d: Character) -> [String] {
        switch d {
        case "2": return ["a", "b", "c"]
        case "3": return ["d", "e", "f"]
        case "4": return ["g", "h", "i"]
        case "5": return ["j", "k", "l"]
        case "6": return ["m", "n", "o"]
        case "7": return ["p", "q", "r", "s"]
        case "8": return ["t", "u", "v"]
        case "9": return ["w", "x", "y", "z"]
        default: return []
        }
    }

    struct Segmentation {
        let syllables: [String]
        let score: Int
        var joined: String { syllables.joined() }
        var spaced: String { syllables.joined(separator: "'") }
    }

    /// Beam-search top Pinyin segmentations for `remainingDigits`, prefixed with `pinned`.
    func segment(digits: String, pinned: [String], maxResults: Int = 10) -> [Segmentation] {
        if digits.isEmpty {
            if pinned.isEmpty { return [] }
            return [Segmentation(syllables: pinned, score: 100)]
        }
        let chars = Array(digits)
        let n = chars.count
        // DP beam table: states at index i -> top partial segmentations.
        var beam: [[Segmentation]] = Array(repeating: [], count: n + 1)
        beam[0] = [Segmentation(syllables: pinned, score: 0)]
        let beamWidth = 14

        for i in 0..<n {
            guard !beam[i].isEmpty else { continue }
            let rem = n - i
            let maxStep = min(6, rem)

            // 1. Exact full syllables of length 1..maxStep
            for len in stride(from: maxStep, through: 1, by: -1) {
                let sub = String(chars[i..<(i + len)])
                guard let matches = exactByDigits[sub] else { continue }
                for syl in matches.prefix(4) {
                    // Reward longer full syllables (reduces fragmentation) & common syllables.
                    let stepScore = len * 12 + (Self.commonBoost.contains(syl) ? 6 : 0) - 3
                    for prev in beam[i] {
                        beam[i + len].append(Segmentation(
                            syllables: prev.syllables + [syl],
                            score: prev.score + stepScore
                        ))
                    }
                }
            }

            // 2. If at the tail (or short input <= 4 digits for initials like "nh" -> 你好), allow single initial consonant.
            if rem == 1 || n <= 4 {
                let d = chars[i]
                for letter in Self.lettersForDigit(d) {
                    // Don't duplicate vowels already emitted as exact length-1 syllables.
                    if letter == "a" || letter == "e" || letter == "o" { continue }
                    for prev in beam[i] {
                        beam[i + 1].append(Segmentation(
                            syllables: prev.syllables + [letter],
                            score: prev.score + 2
                        ))
                    }
                }
            }

            // 3. Partial syllable completion ONLY at the very end (user mid-typing a syllable like "946" for "zho").
            if rem <= 5 && beam[n].isEmpty {
                let tail = String(chars[i..<n])
                if exactByDigits[tail] == nil, let prefs = prefixByDigits[tail] {
                    for syl in prefs.prefix(2) {
                        let trunc = String(syl.prefix(rem))
                        for prev in beam[i] {
                            beam[n].append(Segmentation(
                                syllables: prev.syllables + [trunc],
                                score: prev.score + rem * 4
                            ))
                        }
                    }
                }
            }

            // Prune next slots incrementally
            for nextIdx in (i + 1)...min(n, i + maxStep) {
                if beam[nextIdx].count > beamWidth * 2 {
                    beam[nextIdx].sort { $0.score > $1.score }
                    beam[nextIdx] = Array(beam[nextIdx].prefix(beamWidth))
                }
            }
        }

        var out = beam[n]
        out.sort { $0.score > $1.score }
        var seen = Set<String>()
        var unique: [Segmentation] = []
        for s in out {
            let key = s.joined
            if !seen.contains(key) {
                seen.insert(key)
                unique.append(s)
                if unique.count >= maxResults { break }
            }
        }
        return unique
    }
}
