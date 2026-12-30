// Tests for the app's side of the daemon socket. Build and run (a few seconds):
//
//   swiftc -parse-as-library JoyCon2MacApp/DescriptorReader.swift \
//       JoyCon2MacApp/DaemonSocketClient.swift \
//       tests/DaemonSocketClientTests.swift -o /tmp/daemon_socket_client_tests
//   /tmp/daemon_socket_client_tests
//
// The pure parts (retry schedule, pending buffer, outgoing byte queue, line
// framing) are driven directly. The client is exercised against a real
// listening AF_UNIX socket in the temp directory. Semaphore waits are hang
// guards with generous budgets; nothing asserts how long anything took.
import Foundation

private var failures = 0
private func check(_ ok: Bool, _ message: String) {
    print("\(ok ? "ok  " : "FAIL") \(message)")
    if !ok { failures += 1 }
}

/// Hang guard, not a timing assertion.
private func wait(_ semaphore: DispatchSemaphore, for what: String, seconds: Double = 10) -> Bool {
    let ok = semaphore.wait(timeout: .now() + seconds) == .success
    if !ok { check(false, "timed out waiting for \(what)") }
    return ok
}

/// A daemon stand-in: a listening Unix socket with blocking server-side I/O,
/// driven from a background thread while the test thread waits.
private final class TestServer {
    let path: String
    private(set) var listenDescriptor: Int32 = -1

    init(name: String) {
        path = NSTemporaryDirectory() + "daemon-socket-client-\(getpid())-\(name).sock"
        unlink(path)
    }

    deinit {
        if listenDescriptor >= 0 { close(listenDescriptor) }
        unlink(path)
    }

    /// Binds and listens; returns false (test failure) if it cannot.
    func listen(backlog: Int32 = 4) -> Bool {
        var address = sockaddr_un()
        address.sun_family = sa_family_t(AF_UNIX)
        address.sun_len = UInt8(MemoryLayout<sockaddr_un>.size)
        let bytes = Array(path.utf8)
        precondition(bytes.count < MemoryLayout.size(ofValue: address.sun_path))
        withUnsafeMutableBytes(of: &address.sun_path) { raw in
            raw.copyBytes(from: bytes)
            raw[bytes.count] = 0
        }
        let descriptor = socket(AF_UNIX, SOCK_STREAM, 0)
        guard descriptor >= 0 else { return false }
        let bound = withUnsafePointer(to: &address) {
            $0.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                bind(descriptor, $0, socklen_t(MemoryLayout<sockaddr_un>.size))
            }
        }
        guard bound == 0, Darwin.listen(descriptor, backlog) == 0 else {
            close(descriptor)
            return false
        }
        listenDescriptor = descriptor
        return true
    }

    /// Blocking accept.
    func accept() -> Int32 {
        Darwin.accept(listenDescriptor, nil, nil)
    }

    /// Blocking read of one newline-terminated line (without the newline).
    /// Nil on end of file or error before a newline.
    static func readLine(from descriptor: Int32) -> String? {
        var line = [UInt8]()
        var byte: UInt8 = 0
        while true {
            let count = read(descriptor, &byte, 1)
            if count <= 0 { return nil }
            if byte == UInt8(ascii: "\n") { return String(decoding: line, as: UTF8.self) }
            line.append(byte)
        }
    }

    static func write(_ text: String, to descriptor: Int32) {
        let bytes = Array(text.utf8)
        var offset = 0
        while offset < bytes.count {
            let written = bytes[offset...].withUnsafeBufferPointer { Darwin.write(descriptor, $0.baseAddress, $0.count) }
            precondition(written > 0, "server write failed: \(errno)")
            offset += written
        }
    }
}

/// Collects what one client reports, in callback order.
private final class ClientObserver {
    let callbackQueue = DispatchQueue(label: "test.callbacks")
    let ingestQueue = DispatchQueue(label: "test.ingest")
    let connected = DispatchSemaphore(value: 0)
    let disconnected = DispatchSemaphore(value: 0)
    let dropped = DispatchSemaphore(value: 0)
    // Mutated on callbackQueue / ingestQueue; read via sync.
    var disconnectReasons: [DaemonSocketClient.DisconnectReason] = []
    var dropReports: [String] = []
    var received = Data()
    var onReceive: ((Data) -> Void)?

    func makeClient(path: String,
                    schedule: ConnectRetrySchedule = ConnectRetrySchedule(),
                    pendingCapacity: Int = 64,
                    outgoingByteLimit: Int = 64 * 1024) -> DaemonSocketClient {
        let client = DaemonSocketClient(path: path, ingestQueue: ingestQueue, callbackQueue: callbackQueue,
                                        schedule: schedule, pendingCapacity: pendingCapacity,
                                        outgoingByteLimit: outgoingByteLimit) { [unowned self] data in
            received.append(data)
            onReceive?(received)
        }
        client.onConnected = { [unowned self] in connected.signal() }
        client.onDisconnected = { [unowned self] reason in
            disconnectReasons.append(reason)
            disconnected.signal()
        }
        client.onCommandDropped = { [unowned self] detail in
            dropReports.append(detail)
            dropped.signal()
        }
        return client
    }

    var reasons: [DaemonSocketClient.DisconnectReason] { callbackQueue.sync { disconnectReasons } }
    var drops: [String] { callbackQueue.sync { dropReports } }
    var receivedText: String { ingestQueue.sync { String(decoding: received, as: UTF8.self) } }
}

@main
struct DaemonSocketClientTests {
    static func main() {
        setvbuf(stdout, nil, _IOLBF, 0)
        signal(SIGPIPE, SIG_IGN)

        testRetrySchedule()
        testPendingBuffer()
        testOutgoingQueue()
        testFraming()
        testRoundTrip()
        testConnectFailure()
        testLateBindAndPendingFlush()
        testOutgoingQueueFull()

        print(failures == 0 ? "PASS" : "\(failures) FAILED")
        exit(failures == 0 ? 0 : 1)
    }

    // MARK: Pure parts

    static func testRetrySchedule() {
        let schedule = ConnectRetrySchedule()
        check(schedule.delay(beforeAttempt: 0) == .milliseconds(0), "schedule: first attempt is immediate")
        check((1...50).allSatisfy { schedule.delay(beforeAttempt: $0) == .milliseconds(100) },
              "schedule: attempts 1...50 wait 100 ms each")
        check(schedule.delay(beforeAttempt: 51) == nil, "schedule: no attempt past 5 s")
        check(schedule.attemptCount == 51, "schedule: 51 attempts cover 0...5 s (\(schedule.attemptCount))")
        check(schedule.delay(beforeAttempt: -1) == nil, "schedule: negative index is refused")
        let short = ConnectRetrySchedule(intervalMilliseconds: 10, budgetMilliseconds: 55)
        check(short.attemptCount == 6 && short.delay(beforeAttempt: 5) != nil && short.delay(beforeAttempt: 6) == nil,
              "schedule: a budget that is not a multiple of the interval rounds down")
    }

    static func testPendingBuffer() {
        var buffer = PendingCommandBuffer(capacity: 64)
        for index in 0..<70 { buffer.append(Data("\(index)\n".utf8)) }
        check(buffer.lines.count == 64, "pending: keeps 64 of 70 (\(buffer.lines.count))")
        check(buffer.droppedCount == 6, "pending: counts 6 dropped (\(buffer.droppedCount))")
        let drained = buffer.drain().map { String(decoding: $0, as: UTF8.self) }
        check(drained == (6..<70).map { "\($0)\n" }, "pending: drains the newest 64 in order")
        check(buffer.lines.isEmpty && buffer.drain().isEmpty, "pending: empty after drain")
        var tiny = PendingCommandBuffer(capacity: 0)
        tiny.append(Data("a".utf8))
        tiny.append(Data("b".utf8))
        check(tiny.lines.count == 1 && tiny.droppedCount == 1, "pending: capacity floors at 1")
    }

    static func testOutgoingQueue() {
        var queue = OutgoingByteQueue(byteLimit: 10)
        check(queue.enqueue(Data("12345\n".utf8)), "outgoing: a 6-byte line fits in 10")
        check(!queue.enqueue(Data("67890\n".utf8)) && queue.count == 6,
              "outgoing: the next 6 bytes do not fit, nothing queued (\(queue.count))")
        check(queue.enqueue(Data("abc\n".utf8)) && queue.count == 10, "outgoing: a 4-byte line fills it exactly")
        queue.consume(4)
        check(queue.count == 6 && String(decoding: queue.bytes, as: UTF8.self) == "5\nabc\n",
              "outgoing: a partial write consumes from the front")
        queue.consume(100)
        check(queue.isEmpty, "outgoing: over-consume empties without trapping")
    }

    static func testFraming() {
        let line = DaemonSocketFraming.encodeLine(["cmd": "setMouseMode", "value": 2])
        let text = line.map { String(decoding: $0, as: UTF8.self) } ?? ""
        check(text.hasSuffix("\n") && text.filter { $0 == "\n" }.count == 1, "framing: one trailing newline")
        check(text.hasPrefix("{") && text.contains("\"cmd\":\"setMouseMode\"") && text.contains("\"value\":2"),
              "framing: compact JSON object")
        let multiline = DaemonSocketFraming.encodeLine(["name": "a\nb"])
        let multilineText = multiline.map { String(decoding: $0, as: UTF8.self) } ?? ""
        check(multilineText.filter { $0 == "\n" }.count == 1 && multilineText.contains("a\\nb"),
              "framing: a newline inside a string is escaped, not emitted")
        check(DaemonSocketFraming.encodeLine(["when": Date()]) == nil, "framing: an unencodable payload yields nil")
    }

    // MARK: Against a real socket

    static func testRoundTrip() {
        let server = TestServer(name: "roundtrip")
        guard server.listen() else { check(false, "roundtrip: server listens"); return }
        let observer = ClientObserver()
        let client = observer.makeClient(path: server.path)

        let accepted = DispatchSemaphore(value: 0)
        var connection: Int32 = -1
        DispatchQueue.global().async {
            connection = server.accept()
            accepted.signal()
        }

        // Sent before connect: must arrive first, after the connection is up.
        client.send(command: ["cmd": "before"])
        client.connect()
        guard wait(accepted, for: "accept"), connection >= 0 else { return }
        guard wait(observer.connected, for: "onConnected") else { return }
        check(client.isConnected, "roundtrip: isConnected after onConnected")
        client.send(command: ["cmd": "after"])

        let serverRead = DispatchSemaphore(value: 0)
        var lines: [String] = []
        DispatchQueue.global().async {
            for _ in 0..<2 {
                guard let line = TestServer.readLine(from: connection) else { break }
                lines.append(line)
            }
            serverRead.signal()
        }
        guard wait(serverRead, for: "server to read two lines") else { return }
        check(lines == ["{\"cmd\":\"before\"}", "{\"cmd\":\"after\"}"],
              "roundtrip: server reads the pending command then the live one, in order (\(lines))")

        // Daemon → app: two lines, delivered through the ingest queue.
        let twoLines = DispatchSemaphore(value: 0)
        observer.ingestQueue.sync {
            observer.onReceive = { data in
                if data.filter({ $0 == UInt8(ascii: "\n") }).count >= 2 { twoLines.signal() }
            }
        }
        TestServer.write("{\"event\":\"daemon\",\"status\":\"hello\",\"detail\":\"protocol=1 pid=1\"}\n", to: connection)
        TestServer.write("{\"event\":\"daemon\",\"status\":\"started\",\"detail\":\"socket\"}\n", to: connection)
        guard wait(twoLines, for: "two incoming lines") else { return }
        check(observer.receivedText
              == "{\"event\":\"daemon\",\"status\":\"hello\",\"detail\":\"protocol=1 pid=1\"}\n{\"event\":\"daemon\",\"status\":\"started\",\"detail\":\"socket\"}\n",
              "roundtrip: both incoming lines delivered intact")

        // hasUnreadData sees bytes the ingest queue has not consumed. A local
        // socket write lands in the peer's receive buffer before it returns,
        // so with the ingest queue suspended the bytes must be visible.
        observer.ingestQueue.suspend()
        check(!client.hasUnreadData, "roundtrip: nothing unread while the daemon is quiet")
        let threeLines = DispatchSemaphore(value: 0)
        observer.onReceive = { data in
            if data.filter({ $0 == UInt8(ascii: "\n") }).count >= 3 { threeLines.signal() }
        }
        TestServer.write("{\"event\":\"daemon\",\"status\":\"heartbeat\"}\n", to: connection)
        check(client.hasUnreadData, "roundtrip: hasUnreadData while the ingest queue is suspended")
        observer.ingestQueue.resume()
        guard wait(threeLines, for: "third incoming line") else { return }
        check(!client.hasUnreadData, "roundtrip: nothing unread once delivered")

        // Daemon closes: the client reports end of file, once.
        close(connection)
        guard wait(observer.disconnected, for: "onDisconnected") else { return }
        check(observer.reasons == [.endOfFile], "roundtrip: disconnect reason is endOfFile (\(observer.reasons))")
        check(!client.isConnected, "roundtrip: not connected after end of file")

        // A command after the disconnect is dropped and reported, not lost silently.
        client.send(command: ["cmd": "late"])
        guard wait(observer.dropped, for: "drop report after close") else { return }
        check(observer.drops.last?.contains("socket closed") == true, "roundtrip: a late command is reported dropped")
        check(observer.reasons.count == 1, "roundtrip: still exactly one disconnect report")

        // close() on an already-closed client is a no-op.
        client.close()
    }

    static func testConnectFailure() {
        let observer = ClientObserver()
        let schedule = ConnectRetrySchedule(intervalMilliseconds: 10, budgetMilliseconds: 50)
        let path = NSTemporaryDirectory() + "daemon-socket-client-\(getpid())-missing.sock"
        unlink(path)
        let client = observer.makeClient(path: path, schedule: schedule)
        client.send(command: ["cmd": "lost"])
        client.connect()
        guard wait(observer.disconnected, for: "connect failure report") else { return }
        if case let .connectFailed(errno, attempts)? = observer.reasons.first {
            check(errno == ENOENT, "connect failure: errno is ENOENT (\(errno))")
            check(attempts == schedule.attemptCount, "connect failure: every scheduled attempt was made (\(attempts))")
        } else {
            check(false, "connect failure: reason is connectFailed (\(observer.reasons))")
        }
        check(!client.isConnected, "connect failure: not connected")

        // close() is silent: no disconnect report is queued ahead of this
        // drop report, which runs on the same serial callback queue.
        let server = TestServer(name: "silentclose")
        guard server.listen() else { check(false, "silent close: server listens"); return }
        let quiet = ClientObserver()
        let second = quiet.makeClient(path: server.path)
        let accepted = DispatchSemaphore(value: 0)
        DispatchQueue.global().async { _ = server.accept(); accepted.signal() }
        second.connect()
        guard wait(accepted, for: "accept (silent close)"), wait(quiet.connected, for: "onConnected (silent close)") else { return }
        second.close()
        second.send(command: ["cmd": "afterClose"])
        guard wait(quiet.dropped, for: "drop report after close()") else { return }
        check(quiet.reasons.isEmpty, "silent close: close() does not report a disconnect")
    }

    static func testLateBindAndPendingFlush() {
        let server = TestServer(name: "latebind")
        let observer = ClientObserver()
        let schedule = ConnectRetrySchedule(intervalMilliseconds: 20, budgetMilliseconds: 5000)
        let client = observer.makeClient(path: server.path, schedule: schedule, pendingCapacity: 64)

        // 70 commands before anything listens: 6 oldest are dropped and reported.
        for index in 0..<70 { client.send(command: ["n": index]) }
        client.connect()
        for _ in 0..<6 {
            guard wait(observer.dropped, for: "pending overflow report") else { return }
        }
        check(observer.drops.count == 6 && observer.drops.allSatisfy { $0.contains("pending buffer full") },
              "late bind: 6 pending overflows reported")

        // Now the daemon binds; the client's retries find it.
        let accepted = DispatchSemaphore(value: 0)
        var connection: Int32 = -1
        DispatchQueue.global().async {
            guard server.listen() else { accepted.signal(); return }
            connection = server.accept()
            accepted.signal()
        }
        guard wait(accepted, for: "late accept"), connection >= 0 else { check(false, "late bind: accept"); return }
        guard wait(observer.connected, for: "onConnected after late bind") else { return }

        let serverRead = DispatchSemaphore(value: 0)
        var lines: [String] = []
        DispatchQueue.global().async {
            for _ in 0..<64 {
                guard let line = TestServer.readLine(from: connection) else { break }
                lines.append(line)
            }
            serverRead.signal()
        }
        guard wait(serverRead, for: "server to read 64 pending commands") else { return }
        check(lines == (6..<70).map { "{\"n\":\($0)}" }, "late bind: the newest 64 commands arrive in order")

        client.close()
        close(connection)
    }

    static func testOutgoingQueueFull() {
        let server = TestServer(name: "backpressure")
        guard server.listen() else { check(false, "backpressure: server listens"); return }
        let observer = ClientObserver()
        // A tiny queue: once the kernel's socket buffer is full, at most one
        // more 60-byte line fits; the rest must be dropped and reported.
        let client = observer.makeClient(path: server.path, outgoingByteLimit: 100)
        let accepted = DispatchSemaphore(value: 0)
        var connection: Int32 = -1
        DispatchQueue.global().async {
            connection = server.accept()
            accepted.signal()
        }
        client.connect()
        guard wait(accepted, for: "accept (backpressure)"), connection >= 0,
              wait(observer.connected, for: "onConnected (backpressure)") else { return }

        // The server does not read. 2000 x ~60 bytes far exceeds any socket buffer.
        let total = 2000
        let padding = String(repeating: "x", count: 40)
        for index in 0..<total { client.send(command: ["i": index, "pad": padding]) }
        // isConnected is a sync hop through the client's serial queue, so on
        // return every send above has been processed and every drop report
        // is already queued on the callback queue: the count is final.
        _ = client.isConnected
        let reported = observer.drops.count
        check(reported > 0 && observer.drops.allSatisfy { $0.contains("outgoing queue full") },
              "backpressure: commands that did not fit were reported dropped (\(reported))")

        // Everything not reported is in the kernel buffer or the client's
        // queue. As the server drains, writability wakes the client and the
        // rest follows, in order, until exactly sent - dropped lines arrived.
        let drained = DispatchSemaphore(value: 0)
        var indices: [Int] = []
        DispatchQueue.global().async {
            while indices.count < total - reported, let line = TestServer.readLine(from: connection) {
                if let open = line.range(of: "\"i\":"),
                   let end = line[open.upperBound...].firstIndex(where: { !$0.isNumber }),
                   let index = Int(line[open.upperBound..<end]) {
                    indices.append(index)
                }
            }
            drained.signal()
        }
        guard wait(drained, for: "server to drain \(total - reported) lines") else { return }
        check(indices == indices.sorted() && Set(indices).count == indices.count,
              "backpressure: delivered commands keep their order (\(indices.count) delivered)")
        check(indices.count + reported == total,
              "backpressure: delivered + dropped = sent (\(indices.count) + \(reported) = \(total))")
        client.close()
        close(connection)
    }
}
