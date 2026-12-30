// Exercises the pure pieces of the socket IPC without a daemon: the line
// assembler (framing, remainder, cap) and TelemetryStream driving an accepted
// descriptor, against a real socketpair whose peer stalls.

#include "DaemonSocket.h"
#include "TelemetryStream.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <signal.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

namespace {

int failures = 0;

void Expect(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        ++failures;
    }
}

std::vector<std::string> Feed(LineAssembler& assembler, const std::string& bytes, bool* ok = nullptr) {
    std::vector<std::string> lines;
    const bool result = assembler.feed(bytes.data(), bytes.size(), lines);
    if (ok) *ok = result;
    return lines;
}

void TestAssemblerSplitsCompleteLines() {
    LineAssembler assembler;
    bool ok = false;
    const std::vector<std::string> lines = Feed(assembler, "{\"a\":1}\n{\"b\":2}\n", &ok);
    Expect(ok, "two whole lines feed cleanly");
    Expect(lines.size() == 2, "two lines are produced");
    Expect(lines.size() == 2 && lines[0] == "{\"a\":1}" && lines[1] == "{\"b\":2}", "lines carry no newline");
    Expect(assembler.pendingBytes() == 0, "nothing pending after terminated input");
    Expect(assembler.lines() == 2, "line counter matches");
}

void TestAssemblerCarriesRemainderAcrossFeeds() {
    LineAssembler assembler;
    std::vector<std::string> lines = Feed(assembler, "{\"cmd\":\"set");
    Expect(lines.empty(), "a partial line produces nothing");
    Expect(assembler.pendingBytes() == 11, "the partial is retained");
    lines = Feed(assembler, "MouseMode\",\"value\":2}\r\n{\"x\"");
    Expect(lines.size() == 1, "the completed line is produced once its newline arrives");
    Expect(lines.size() == 1 && lines[0] == "{\"cmd\":\"setMouseMode\",\"value\":2}", "halves are joined and CR stripped");
    Expect(assembler.pendingBytes() == 4, "the next partial is retained");
    lines = Feed(assembler, ":1}\n");
    Expect(lines.size() == 1 && lines[0] == "{\"x\":1}", "the second line completes");
}

void TestAssemblerSkipsBlankLines() {
    LineAssembler assembler;
    const std::vector<std::string> lines = Feed(assembler, "\n  \n\t\r\n{\"ok\":true}\n\n");
    Expect(lines.size() == 1, "blank and whitespace-only lines are skipped");
    Expect(lines.size() == 1 && lines[0] == "{\"ok\":true}", "the real line survives");
}

void TestAssemblerEnforcesCap() {
    LineAssembler assembler(16);
    bool ok = true;
    // Byte by byte: the partial must never grow past the cap.
    const std::string longLine(40, 'x');
    size_t maxPending = 0;
    for (char c : longLine) {
        std::vector<std::string> lines;
        const bool fed = assembler.feed(&c, 1, lines);
        ok = fed && ok;
        if (assembler.pendingBytes() > maxPending) maxPending = assembler.pendingBytes();
    }
    Expect(!ok, "an overlong line is reported");
    Expect(maxPending <= 16, "the partial never exceeds the cap");
    Expect(assembler.overflows() == 1, "one overflow is counted for one overlong line");

    // The tail of the overlong line up to its newline is dropped, and the
    // assembler is usable again for the line after it.
    std::vector<std::string> lines;
    const bool fed = assembler.feed("yyy\n{\"ok\":1}\n", 13, lines);
    Expect(fed, "input after the overflow feeds cleanly");
    Expect(lines.size() == 1 && lines[0] == "{\"ok\":1}", "only the line after the overlong one is produced");
    Expect(assembler.overflows() == 1, "no further overflow is counted");

    // One chunk holding a good line, an overlong line and another good line:
    // both good lines arrive, the call reports the overflow.
    LineAssembler mixed(16);
    bool mixedOk = true;
    const std::vector<std::string> mixedLines =
        Feed(mixed, "{\"a\":1}\n" + std::string(30, 'z') + "\n{\"b\":2}\n", &mixedOk);
    Expect(!mixedOk, "the overflow in the middle is reported");
    Expect(mixedLines.size() == 2 && mixedLines[0] == "{\"a\":1}" && mixedLines[1] == "{\"b\":2}",
           "good lines around an overlong one are still delivered");
    Expect(mixed.overflows() == 1, "the middle line counts once");
}

std::string ReadExactly(int fd, size_t count) {
    std::string out;
    char buffer[4096];
    while (out.size() < count) {
        const size_t want = std::min(sizeof(buffer), count - out.size());
        const ssize_t n = read(fd, buffer, want);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) break;
        out.append(buffer, static_cast<size_t>(n));
    }
    return out;
}

std::string ReadAvailable(int fd) {
    std::string out;
    char buffer[65536];
    for (;;) {
        const ssize_t n = read(fd, buffer, sizeof(buffer));
        if (n <= 0) break;
        out.append(buffer, static_cast<size_t>(n));
    }
    return out;
}

bool MakeSocketPair(int fds[2]) {
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, fds) != 0) {
        std::perror("socketpair");
        return false;
    }
    // Small buffers so the stall is reached in a few KB rather than a few MB.
    const int bufferBytes = 8 * 1024;
    setsockopt(fds[0], SOL_SOCKET, SO_SNDBUF, &bufferBytes, sizeof(bufferBytes));
    setsockopt(fds[1], SOL_SOCKET, SO_RCVBUF, &bufferBytes, sizeof(bufferBytes));
    return true;
}

std::string Line(const char* kind, int index, size_t pad) {
    return std::string("{\"event\":\"") + kind + "\",\"n\":" + std::to_string(index) + ",\"pad\":\"" +
           std::string(pad, kind[0]) + "\"}";
}

void TestDescriptorRoundTrip() {
    int fds[2];
    if (!MakeSocketPair(fds)) {
        ++failures;
        return;
    }
    const int peer = fds[1];
    TelemetryStream stream(64 * 1024);
    stream.attachDescriptor(fds[0]);
    Expect(stream.isOpen(), "an attached descriptor is open");
    Expect(!stream.hasPath(), "descriptor mode has no path");

    std::string expected;
    for (int i = 0; i < 5; ++i) {
        const std::string line = Line("daemon", i, 32);
        stream.emit(line, /*droppable=*/false);
        expected += line + "\n";
    }
    // Blocking reads on the peer: the bytes are already in the socket.
    const std::string received = ReadExactly(peer, expected.size());
    Expect(received == expected, "lines arrive whole, in order, newline-terminated");
    Expect(stream.queuedBytes() == 0, "nothing is left queued once the peer has read");

    close(peer);
}

void TestDescriptorStallDropsSnapshotsAndQueuesEvents() {
    int fds[2];
    if (!MakeSocketPair(fds)) {
        ++failures;
        return;
    }
    const int peer = fds[1];
    TelemetryStream stream(64 * 1024);
    stream.attachDescriptor(fds[0]);

    // Fill the socket with the peer not reading until the stream has to
    // queue. Bounded: the socket buffer is a few KB.
    int filled = 0;
    while (stream.queuedBytes() == 0 && filled < 100000) {
        stream.emit(Line("daemon", filled, 900), /*droppable=*/false);
        ++filled;
    }
    Expect(stream.queuedBytes() > 0, "a stalled peer makes the stream queue");
    Expect(stream.isOpen(), "a stalled peer does not close the stream");

    const uint64_t droppedBefore = stream.droppedLines();
    const size_t queuedBefore = stream.queuedBytes();
    stream.emit(Line("state", 1, 600), /*droppable=*/true);
    Expect(stream.droppedLines() == droppedBefore + 1, "a droppable line is counted as dropped while behind");
    Expect(stream.queuedBytes() == queuedBefore, "a droppable line is not queued while behind");

    const std::string event = Line("daemon", 424242, 100);
    stream.emit(event, /*droppable=*/false);
    Expect(stream.droppedLines() == droppedBefore + 1, "a non-droppable line is not dropped");
    Expect(stream.queuedBytes() == queuedBefore + event.size() + 1, "a non-droppable line is queued");

    // Peer wakes up: drain with non-blocking reads interleaved with flushes
    // (as the daemon's write source does) until the queue is empty.
    const int flags = fcntl(peer, F_GETFL, 0);
    fcntl(peer, F_SETFL, flags | O_NONBLOCK);
    std::string received;
    for (int round = 0; round < 1000 && stream.queuedBytes() > 0; ++round) {
        received += ReadAvailable(peer);
        stream.flush();
    }
    received += ReadAvailable(peer);
    Expect(stream.queuedBytes() == 0, "the queue drains once the peer reads");
    Expect(received.find("\"n\":424242,") != std::string::npos, "the queued event reaches the peer");
    Expect(received.find("\"event\":\"state\"") == std::string::npos, "the dropped snapshot never reaches the peer");
    Expect(!received.empty() && received.back() == '\n', "output ends on a line boundary");
    // Every line is whole: each starts with '{' and ends with '}'.
    size_t start = 0;
    bool allWhole = true;
    for (;;) {
        const size_t end = received.find('\n', start);
        if (end == std::string::npos) break;
        if (end == start || received[start] != '{' || received[end - 1] != '}') allWhole = false;
        start = end + 1;
    }
    Expect(allWhole, "no line is truncated or spliced");

    // Peer gone: descriptor mode never reopens, the stream reports closed
    // and later lines are counted as dropped.
    close(peer);
    const uint64_t droppedBeforeClose = stream.droppedLines();
    for (int i = 0; i < 50 && stream.isOpen(); ++i) {
        stream.emit(Line("daemon", i, 900), /*droppable=*/false);
    }
    Expect(!stream.isOpen(), "the stream closes when the peer is gone");
    stream.emit(Line("daemon", 7, 10), /*droppable=*/false);
    Expect(stream.droppedLines() > droppedBeforeClose, "lines after the peer left are counted as dropped");
    Expect(stream.queuedBytes() == 0, "nothing is retained for a dead peer");
}

void TestAttachNegativeClosesAndReplacesDestination() {
    int fds[2];
    if (!MakeSocketPair(fds)) {
        ++failures;
        return;
    }
    TelemetryStream stream;
    stream.attachDescriptor(fds[0]);
    stream.attachDescriptor(-1);
    Expect(!stream.isOpen(), "attaching a negative descriptor closes the destination");
    // The peer sees EOF: the stream really closed its end.
    char byte;
    Expect(read(fds[1], &byte, 1) == 0, "the peer reads EOF after the stream closed its descriptor");
    close(fds[1]);
}

} // namespace

int main() {
    signal(SIGPIPE, SIG_IGN);   // the daemon does the same
    TestAssemblerSplitsCompleteLines();
    TestAssemblerCarriesRemainderAcrossFeeds();
    TestAssemblerSkipsBlankLines();
    TestAssemblerEnforcesCap();
    TestDescriptorRoundTrip();
    TestDescriptorStallDropsSnapshotsAndQueuesEvents();
    TestAttachNegativeClosesAndReplacesDestination();

    if (failures != 0) {
        std::cerr << failures << " daemon socket test(s) failed\n";
        return 1;
    }
    std::cout << "All daemon socket tests passed\n";
    return 0;
}
