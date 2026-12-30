// SPDX-License-Identifier: BSD-2-Clause-Patent
// Ultra-low-latency (< 0.05 ms) local UNIX-domain datagram IPC for BALDUR Virtual Keyboard
// docked candidate bar integration (e.g. companion Rime/IMK host).
//
// Zero launchd Mach bootstrap dependencies, auto-recovers across restarts,
// strictly user-private (0600 permissions inside per-UID NSTemporaryDirectory()).

import Darwin
import Foundation

public struct BaldurCandidateSnapshot: Codable, Equatable, Sendable {
    public let isComposing: Bool
    public let isAsciiMode: Bool
    public let preedit: String
    public let caretIndex: Int
    public let candidates: [String]
    public let highlightedIndex: Int
    public let page: Int
    public let isLastPage: Bool
    public let generation: UInt64

    public init(
        isComposing: Bool = false,
        isAsciiMode: Bool = false,
        preedit: String = "",
        caretIndex: Int = 0,
        candidates: [String] = [],
        highlightedIndex: Int = 0,
        page: Int = 0,
        isLastPage: Bool = true,
        generation: UInt64 = 0
    ) {
        self.isComposing = isComposing
        self.isAsciiMode = isAsciiMode
        self.preedit = preedit
        self.caretIndex = caretIndex
        self.candidates = candidates
        self.highlightedIndex = highlightedIndex
        self.page = page
        self.isLastPage = isLastPage
        self.generation = generation
    }

    public static let empty = BaldurCandidateSnapshot()
}

public enum BaldurIMEMessage: Codable, Equatable, Sendable {
    // Companion IME -> BaldurKeyboard
    case candidateUpdate(BaldurCandidateSnapshot)
    case imePong
    case toggleVirtualKeyboard

    // BaldurKeyboard -> Companion IME
    case keyboardState(visible: Bool, isDocked: Bool)
    case externalKeyboardState(connected: Bool)
    case selectCandidate(index: Int, generation: UInt64)
    case pageChange(delta: Int)
    case commitRaw
    case clearComposition
    case toggleAsciiMode
    case imePing
}

public enum BaldurKeyboardIPCPaths {
    private static var privateTempDir: String {
        let dir = NSTemporaryDirectory()
        if dir.hasSuffix("/") {
            return String(dir.dropLast())
        }
        return dir
    }

    public static func keyboardSocketPath(uid: uid_t = getuid()) -> String {
        "\(privateTempDir)/baldur-kbd-\(uid)-kbd.sock"
    }
    public static func inputMethodSocketPath(uid: uid_t = getuid()) -> String {
        "\(privateTempDir)/baldur-kbd-\(uid)-im.sock"
    }
}

/// Non-blocking UNIX-domain SOCK_DGRAM endpoint with all socket lifecycle and I/O
/// strictly serialized on `ioQueue` (sole fd ownership via DispatchSource cancelHandler).
public final class BaldurDatagramEndpoint: @unchecked Sendable {
    private let localPath: String
    private let peerPath: String
    private var fd: Int32 = -1
    private var boundInode: ino_t = 0
    private var readSource: DispatchSourceRead?
    private let ioQueue: DispatchQueue
    private let queueKey = DispatchSpecificKey<UInt8>()
    private let encoder = JSONEncoder()
    private let decoder = JSONDecoder()
    private let callbackLock = NSLock()
    private var _onMessage: ((BaldurIMEMessage) -> Void)?

    public var onMessage: ((BaldurIMEMessage) -> Void)? {
        get {
            callbackLock.lock()
            defer { callbackLock.unlock() }
            return _onMessage
        }
        set {
            callbackLock.lock()
            _onMessage = newValue
            callbackLock.unlock()
        }
    }

    public init(localPath: String, peerPath: String, queueLabel: String) {
        self.localPath = localPath
        self.peerPath = peerPath
        self.ioQueue = DispatchQueue(label: queueLabel, qos: .userInteractive)
        self.ioQueue.setSpecific(key: queueKey, value: 1)
    }

    deinit {
        stop()
    }

    private func runSyncOnQueue<T>(_ body: () -> T) -> T {
        if DispatchQueue.getSpecific(key: queueKey) != nil {
            return body()
        }
        return ioQueue.sync(execute: body)
    }

    @discardableResult
    public func start() -> Bool {
        runSyncOnQueue {
            startOnQueue()
        }
    }

    public func stop() {
        runSyncOnQueue {
            stopOnQueue()
        }
    }

    private func startOnQueue() -> Bool {
        stopOnQueue()
        let s = socket(AF_UNIX, SOCK_DGRAM, 0)
        guard s >= 0 else { return false }

        var bufSize: Int32 = 65536
        _ = setsockopt(s, SOL_SOCKET, SO_RCVBUF, &bufSize, socklen_t(MemoryLayout<Int32>.size))
        _ = setsockopt(s, SOL_SOCKET, SO_SNDBUF, &bufSize, socklen_t(MemoryLayout<Int32>.size))
        var noSigPipe: Int32 = 1
        _ = setsockopt(s, SOL_SOCKET, SO_NOSIGPIPE, &noSigPipe, socklen_t(MemoryLayout<Int32>.size))
        _ = fcntl(s, F_SETFL, O_NONBLOCK)

        unlink(localPath)
        guard var addr = makeSockAddr(path: localPath) else {
            close(s)
            return false
        }
        let bindRC = withUnsafePointer(to: &addr) { ptr in
            ptr.withMemoryRebound(to: sockaddr.self, capacity: 1) { sa in
                bind(s, sa, socklen_t(MemoryLayout<sockaddr_un>.size))
            }
        }
        guard bindRC == 0 else {
            close(s)
            return false
        }
        guard chmod(localPath, 0o600) == 0 else {
            unlink(localPath)
            close(s)
            return false
        }
        var st = stat()
        if stat(localPath, &st) == 0 {
            boundInode = st.st_ino
        } else {
            boundInode = 0
        }
        fd = s

        let capturedFD = s
        let src = DispatchSource.makeReadSource(fileDescriptor: capturedFD, queue: ioQueue)
        src.setEventHandler { [weak self] in
            self?.drainIncomingOnQueue(fd: capturedFD)
        }
        src.setCancelHandler {
            close(capturedFD)
        }
        readSource = src
        src.resume()
        return true
    }

    private func stopOnQueue() {
        let hadSocket = (readSource != nil || fd >= 0)
        let inodeToMatch = boundInode
        boundInode = 0
        fd = -1
        if let src = readSource {
            readSource = nil
            // setCancelHandler is the sole owner responsible for closing the descriptor.
            src.cancel()
        }
        if hadSocket && inodeToMatch != 0 {
            var st = stat()
            if stat(localPath, &st) == 0 && st.st_ino == inodeToMatch {
                unlink(localPath)
            }
        }
    }

    public func send(_ message: BaldurIMEMessage) {
        guard let data = try? encoder.encode(message) else { return }
        ioQueue.async { [weak self] in
            guard let self else { return }
            let currentFD = self.fd
            guard currentFD >= 0 else { return }
            guard var dst = self.makeSockAddr(path: self.peerPath) else { return }
            data.withUnsafeBytes { raw in
                guard let base = raw.baseAddress else { return }
                _ = withUnsafePointer(to: &dst) { ptr in
                    ptr.withMemoryRebound(to: sockaddr.self, capacity: 1) { sa in
                        sendto(currentFD, base, raw.count, 0, sa, socklen_t(MemoryLayout<sockaddr_un>.size))
                    }
                }
            }
        }
    }

    private func drainIncomingOnQueue(fd localFD: Int32) {
        var buf = [UInt8](repeating: 0, count: 65536)
        while localFD >= 0 && self.fd == localFD {
            let n = recv(localFD, &buf, buf.count, 0)
            if n <= 0 { break }
            let data = Data(bytes: buf, count: n)
            if let msg = try? decoder.decode(BaldurIMEMessage.self, from: data) {
                onMessage?(msg)
            }
        }
    }

    private func makeSockAddr(path: String) -> sockaddr_un? {
        var addr = sockaddr_un()
        addr.sun_family = sa_family_t(AF_UNIX)
        let bytes = Array(path.utf8)
        let maxLen = MemoryLayout.size(ofValue: addr.sun_path)
        guard bytes.count < maxLen else { return nil }
        withUnsafeMutableBytes(of: &addr.sun_path) { raw in
            raw.initializeMemory(as: UInt8.self, repeating: 0)
            for i in 0..<bytes.count {
                raw[i] = bytes[i]
            }
        }
        return addr
    }
}
