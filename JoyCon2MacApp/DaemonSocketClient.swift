import Foundation
import Darwin

// The helper daemon listens on a Unix-domain stream socket; the app connects.
// Both directions carry newline-delimited UTF-8 JSON, one object per line.
// Daemon → app lines are the event stream parseDaemonLineOnIngestQueue has
// always read; app → daemon lines are the control commands that used to be
// appended to a polled control.jsonl.
//
// The pure parts (when to retry, what to keep while disconnected, how much to
// queue on a slow socket, how a command is framed) are separate value types
// so tests can drive them without a socket.

// MARK: - Pure pieces

/// Connect attempts at t = 0, interval, 2·interval, … for as long as
/// t ≤ budget. Integer milliseconds so the count is exact.
struct ConnectRetrySchedule: Equatable {
    var intervalMilliseconds: Int = 100
    var budgetMilliseconds: Int = 5000

    /// How long to wait before attempt `index` (0-based), or nil once the
    /// budget is spent. Attempt 0 is immediate.
    func delay(beforeAttempt index: Int) -> DispatchTimeInterval? {
        guard index >= 0, intervalMilliseconds > 0,
              index * intervalMilliseconds <= budgetMilliseconds else { return nil }
        return .milliseconds(index == 0 ? 0 : intervalMilliseconds)
    }

    /// Number of attempts the schedule allows in total.
    var attemptCount: Int {
        guard intervalMilliseconds > 0 else { return 1 }
        return budgetMilliseconds / intervalMilliseconds + 1
    }
}

/// Commands issued while there is no connection. Keeps the newest `capacity`
/// lines in order; an older one is dropped (and counted) to make room.
struct PendingCommandBuffer {
    let capacity: Int
    private(set) var lines: [Data] = []
    private(set) var droppedCount = 0

    init(capacity: Int = 64) {
        self.capacity = max(1, capacity)
    }

    mutating func append(_ line: Data) {
        if lines.count >= capacity {
            lines.removeFirst()
            droppedCount += 1
        }
        lines.append(line)
    }

    /// Hands back every kept line, oldest first, and empties the buffer.
    mutating func drain() -> [Data] {
        defer { lines.removeAll(keepingCapacity: false) }
        return lines
    }
}

/// Bytes accepted for a connected socket that the kernel has not taken yet.
/// Bounded in bytes: a line that would push the queue past `byteLimit` is
/// refused whole, because a control command is not something to truncate or
/// to drop an earlier command for.
struct OutgoingByteQueue {
    let byteLimit: Int
    private(set) var bytes = Data()

    init(byteLimit: Int = 64 * 1024) {
        self.byteLimit = max(1, byteLimit)
    }

    var isEmpty: Bool { bytes.isEmpty }
    var count: Int { bytes.count }

    /// False, with nothing queued, when `line` does not fit.
    mutating func enqueue(_ line: Data) -> Bool {
        guard bytes.count + line.count <= byteLimit else { return false }
        bytes.append(line)
        return true
    }

    /// Removes the first `count` bytes after a (possibly partial) write.
    mutating func consume(_ count: Int) {
        let n = min(max(0, count), bytes.count)
        if n == bytes.count {
            bytes.removeAll(keepingCapacity: true)
        } else if n > 0 {
            bytes.removeSubrange(0..<n)
        }
    }
}

enum DaemonSocketFraming {
    /// One JSON object as a single newline-terminated UTF-8 line, or nil when
    /// `payload` cannot be serialized. JSON escapes newlines inside strings,
    /// so the only newline in the result is the terminator.
    static func encodeLine(_ payload: [String: Any]) -> Data? {
        guard JSONSerialization.isValidJSONObject(payload),
              var data = try? JSONSerialization.data(withJSONObject: payload, options: []) else {
            return nil
        }
        data.append(UInt8(ascii: "\n"))
        return data
    }
}

// MARK: - Client

/// One connection to the daemon's socket. Single use: after `close()` or a
/// disconnect it stays closed; the owner makes a new client to reconnect.
///
/// Threading: every mutable field is touched only on `queue`. Incoming bytes
/// are delivered on `ingestQueue` by a `DescriptorReader`, exactly as the FIFO
/// was. `onConnected`, `onDisconnected` and `onCommandDropped` run on
/// `callbackQueue` (main by default). Set the callbacks before `connect()`.
final class DaemonSocketClient {
    enum DisconnectReason: CustomStringConvertible, Equatable {
        /// Every attempt in the schedule failed; `errno` is from the last one.
        case connectFailed(errno: Int32, attempts: Int)
        /// The daemon closed its end.
        case endOfFile
        case readError(errno: Int32)
        case writeError(errno: Int32)

        var description: String {
            switch self {
            case let .connectFailed(errno, attempts):
                return "connect failed after \(attempts) attempts (\(String(cString: strerror(errno))))"
            case .endOfFile:
                return "closed by the daemon"
            case let .readError(errno):
                return "read error (\(String(cString: strerror(errno))))"
            case let .writeError(errno):
                return "write error (\(String(cString: strerror(errno))))"
            }
        }
    }

    let path: String
    var onConnected: (() -> Void)?
    var onDisconnected: ((DisconnectReason) -> Void)?
    /// A command was not delivered, with a short human-readable reason.
    var onCommandDropped: ((String) -> Void)?

    private enum State {
        case idle
        case connecting
        case connected
        case closed
    }

    private let queue = DispatchQueue(label: "local.joycon2mac.daemon-socket")
    private let ingestQueue: DispatchQueue
    private let callbackQueue: DispatchQueue
    private let onData: (Data) -> Void
    private let schedule: ConnectRetrySchedule

    private var state: State = .idle
    private var writeDescriptor: Int32 = -1
    private var reader: DescriptorReader?
    private var writeSource: DispatchSourceWrite?
    /// Whether `writeSource` is resumed. Dispatch aborts on an unbalanced
    /// suspend/resume and on releasing a suspended source, so this is tracked
    /// rather than inferred.
    private var writeSourceArmed = false
    private var pending: PendingCommandBuffer
    private var outgoing: OutgoingByteQueue
    private var retryWork: DispatchWorkItem?
    private var lastConnectErrno: Int32 = 0

    /// `onData` runs on `ingestQueue` (serial) with each chunk read from the
    /// socket; line splitting is the receiver's job, as with the FIFO.
    init(path: String,
         ingestQueue: DispatchQueue,
         callbackQueue: DispatchQueue = .main,
         schedule: ConnectRetrySchedule = ConnectRetrySchedule(),
         pendingCapacity: Int = 64,
         outgoingByteLimit: Int = 64 * 1024,
         onData: @escaping (Data) -> Void) {
        self.path = path
        self.ingestQueue = ingestQueue
        self.callbackQueue = callbackQueue
        self.schedule = schedule
        self.onData = onData
        self.pending = PendingCommandBuffer(capacity: pendingCapacity)
        self.outgoing = OutgoingByteQueue(byteLimit: outgoingByteLimit)
    }

    deinit {
        // Only [weak self] work can still be queued once the last strong
        // reference is gone, so nothing races this teardown.
        tearDownDescriptors()
    }

    // MARK: Public surface

    /// Starts connecting on the schedule. Calling it twice is harmless.
    func connect() {
        queue.async {
            guard case .idle = self.state else { return }
            self.state = .connecting
            self.attemptConnect(index: 0)
        }
    }

    /// Encodes `payload` as one line and sends it. See `send(line:)`.
    func send(command payload: [String: Any]) {
        guard let line = DaemonSocketFraming.encodeLine(payload) else {
            report("command is not JSON-encodable; dropped")
            return
        }
        send(line: line)
    }

    /// Queues one newline-terminated line. Before the connection is up it
    /// waits in the pending buffer (newest 64 kept) and goes out in order on
    /// connect; once connected it goes to the socket, or is dropped and
    /// reported when the 64 KB outgoing queue is full.
    func send(line: Data) {
        queue.async {
            switch self.state {
            case .idle, .connecting:
                let before = self.pending.droppedCount
                self.pending.append(line)
                if self.pending.droppedCount > before {
                    self.report("not connected yet; pending buffer full, dropped the oldest command")
                }
            case .connected:
                if self.outgoing.enqueue(line) {
                    self.flushOutgoing()
                } else {
                    self.report("outgoing queue full (\(self.outgoing.count) bytes unsent); dropped \(Self.summary(of: line))")
                }
            case .closed:
                self.report("socket closed; dropped \(Self.summary(of: line))")
            }
        }
    }

    /// Stops everything. Silent: `onDisconnected` is not called for a close
    /// the owner asked for. Safe to call repeatedly and from any thread.
    func close() {
        queue.sync {
            guard state != .closed else { return }
            state = .closed
            tearDownDescriptors()
        }
    }

    var isConnected: Bool {
        queue.sync { state == .connected }
    }

    /// Bytes waiting in the socket that the ingest queue has not read yet.
    /// A daemon that is talking while this app lags shows up here.
    var hasUnreadData: Bool {
        queue.sync { reader?.hasUnreadData ?? false }
    }

    // MARK: Connecting (on queue)

    private func attemptConnect(index: Int) {
        guard case .connecting = state else { return }
        switch openAndConnect() {
        case .connected(let descriptor):
            becomeConnected(descriptor)
        case .failed(let error):
            lastConnectErrno = error
            if error == ENAMETOOLONG {
                // No later attempt can succeed with this path.
                finishConnecting(failedAfter: index + 1)
                return
            }
            scheduleAttempt(index + 1)
        }
    }

    private func scheduleAttempt(_ index: Int) {
        guard let delay = schedule.delay(beforeAttempt: index) else {
            finishConnecting(failedAfter: index)
            return
        }
        let work = DispatchWorkItem { [weak self] in self?.attemptConnect(index: index) }
        retryWork = work
        queue.asyncAfter(deadline: .now() + delay, execute: work)
    }

    private func finishConnecting(failedAfter attempts: Int) {
        state = .closed
        tearDownDescriptors()
        deliverDisconnected(.connectFailed(errno: lastConnectErrno, attempts: attempts))
    }

    private enum ConnectOutcome {
        case connected(Int32)
        case failed(errno: Int32)
    }

    /// One non-blocking connect. Returns the connected descriptor or errno.
    private func openAndConnect() -> ConnectOutcome {
        var address = sockaddr_un()
        let capacity = MemoryLayout.size(ofValue: address.sun_path)
        let pathBytes = Array(path.utf8)
        guard pathBytes.count < capacity else { return .failed(errno: ENAMETOOLONG) }
        address.sun_family = sa_family_t(AF_UNIX)
        address.sun_len = UInt8(MemoryLayout<sockaddr_un>.size)
        withUnsafeMutableBytes(of: &address.sun_path) { raw in
            raw.copyBytes(from: pathBytes)
            raw[pathBytes.count] = 0
        }

        let descriptor = Darwin.socket(AF_UNIX, SOCK_STREAM, 0)
        guard descriptor >= 0 else { return .failed(errno: errno) }
        // The daemon can close at any moment; a write then must return EPIPE,
        // not kill the app.
        var one: Int32 = 1
        _ = setsockopt(descriptor, SOL_SOCKET, SO_NOSIGPIPE, &one, socklen_t(MemoryLayout<Int32>.size))
        _ = fcntl(descriptor, F_SETFL, fcntl(descriptor, F_GETFL) | O_NONBLOCK)

        let result = withUnsafePointer(to: &address) { pointer in
            pointer.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                Darwin.connect(descriptor, $0, socklen_t(MemoryLayout<sockaddr_un>.size))
            }
        }
        guard result == 0 else {
            // A Unix socket connects synchronously or fails: ENOENT before
            // the daemon binds, ECONNREFUSED before it listens. Anything
            // else (EINPROGRESS on a full backlog included) is retried too.
            let error = errno
            Darwin.close(descriptor)
            return .failed(errno: error)
        }
        return .connected(descriptor)
    }

    private func becomeConnected(_ descriptor: Int32) {
        // The reader owns and closes its own descriptor, so it gets a dup
        // and this side keeps `descriptor` for writing. Closing one dup
        // leaves the socket open for the other.
        let readDescriptor = Darwin.dup(descriptor)
        guard readDescriptor >= 0 else {
            lastConnectErrno = errno
            Darwin.close(descriptor)
            finishConnecting(failedAfter: 1)
            return
        }
        state = .connected
        writeDescriptor = descriptor
        reader = DescriptorReader(descriptor: readDescriptor, queue: ingestQueue, onData: onData,
                                  onEnd: { [weak self] readError in
            self?.queue.async { self?.handleReadEnd(readError) }
        })
        let source = DispatchSource.makeWriteSource(fileDescriptor: descriptor, queue: queue)
        source.setEventHandler { [weak self] in self?.flushOutgoing() }
        source.setCancelHandler { Darwin.close(descriptor) }
        writeSource = source
        writeSourceArmed = false

        for line in pending.drain() {
            if !outgoing.enqueue(line) {
                report("outgoing queue full while flushing pending commands; dropped \(Self.summary(of: line))")
            }
        }
        flushOutgoing()
        if let onConnected {
            callbackQueue.async { onConnected() }
        }
    }

    // MARK: Writing (on queue)

    private func flushOutgoing() {
        guard state == .connected, writeDescriptor >= 0 else { return }
        while !outgoing.isEmpty {
            let written = outgoing.bytes.withUnsafeBytes { raw -> Int in
                guard let base = raw.baseAddress else { return 0 }
                return Darwin.write(writeDescriptor, base, raw.count)
            }
            if written > 0 {
                outgoing.consume(written)
                continue
            }
            if written < 0 {
                if errno == EINTR { continue }
                if errno == EAGAIN { break }
                disconnect(.writeError(errno: errno))
                return
            }
            // write() returned 0 for a non-empty buffer: nothing moved and
            // nothing says it will. Treat it as the connection being gone.
            disconnect(.writeError(errno: EIO))
            return
        }
        setWriteSourceArmed(!outgoing.isEmpty)
    }

    private func setWriteSourceArmed(_ armed: Bool) {
        guard let writeSource, armed != writeSourceArmed else { return }
        writeSourceArmed = armed
        if armed { writeSource.resume() } else { writeSource.suspend() }
    }

    // MARK: Disconnecting (on queue)

    private func handleReadEnd(_ readError: Int32?) {
        guard state == .connected else { return }
        disconnect(readError.map { .readError(errno: $0) } ?? .endOfFile)
    }

    private func disconnect(_ reason: DisconnectReason) {
        guard state != .closed else { return }
        state = .closed
        tearDownDescriptors()
        deliverDisconnected(reason)
    }

    private func tearDownDescriptors() {
        retryWork?.cancel()
        retryWork = nil
        reader?.cancel()
        reader = nil
        if let writeSource {
            // Cancelling runs the close handler, but only on a resumed source.
            if !writeSourceArmed { writeSource.resume() }
            writeSourceArmed = false
            writeSource.cancel()
            self.writeSource = nil
        } else if writeDescriptor >= 0 {
            Darwin.close(writeDescriptor)
        }
        writeDescriptor = -1
    }

    private func deliverDisconnected(_ reason: DisconnectReason) {
        guard let onDisconnected else { return }
        callbackQueue.async { onDisconnected(reason) }
    }

    private func report(_ detail: String) {
        guard let onCommandDropped else { return }
        callbackQueue.async { onCommandDropped(detail) }
    }

    private static func summary(of line: Data) -> String {
        let text = String(decoding: line.prefix(80), as: UTF8.self)
        return text.trimmingCharacters(in: .whitespacesAndNewlines)
    }
}
