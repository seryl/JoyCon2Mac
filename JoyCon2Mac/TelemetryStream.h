#ifndef TELEMETRY_STREAM_H
#define TELEMETRY_STREAM_H

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>

// Line-oriented output to the GUI that never blocks the caller.
//
// The destination is a FIFO (or a connected socket) whose reader (the GUI) is
// free to fall behind: App Nap, a busy main thread, a debugger. The daemon's
// input path writes to it on every packet, so a blocking write there froze
// controller input for as long as the reader was stalled. This class opens
// the destination non-blocking and keeps a small bounded queue instead.
//
//  - `droppable` lines are high-rate snapshots (controller state). If the
//    reader is behind they are discarded rather than queued: a stale snapshot
//    is worthless and the next one is 33 ms away.
//  - Other lines (status, NFC, errors) are queued up to the byte limit; past
//    that the oldest are shed.
//  - A line is never split or interleaved: once part of a line is in the pipe
//    the rest of it goes next, whatever else is queued or dropped.
//
// Two ways to reach a destination:
//
//  - `setPath`: the stream opens the path itself (lazily, retrying once a
//    second while nobody is reading) and reopens it after the reader goes
//    away. Only a FIFO is accepted unless `allowRegularFile` is set: on a
//    regular file write() never returns EAGAIN, so the shedding above is
//    inert and the file grows without bound (review L3). A refused path is
//    counted in `refusedOpens()` so the caller can report it once.
//  - `attachDescriptor`: the caller hands over an already-connected
//    descriptor (an accepted socket). The stream owns it, makes it
//    non-blocking, and never reopens: once the peer is gone `isOpen()` turns
//    false and every later line is counted as dropped.
//
// Thread-safe.
class TelemetryStream {
public:
    explicit TelemetryStream(size_t queueLimitBytes = 512 * 1024);
    ~TelemetryStream();

    TelemetryStream(const TelemetryStream&) = delete;
    TelemetryStream& operator=(const TelemetryStream&) = delete;

    // Destination by path. Replaces any descriptor attached before.
    void setPath(const std::string& path, bool allowRegularFile = false);
    bool hasPath();

    // Destination by descriptor; takes ownership of `fd` (closed by `close()`
    // and the destructor). Replaces any path set before. A negative `fd` just
    // closes the current destination.
    void attachDescriptor(int fd);
    // True while a destination descriptor is open.
    bool isOpen();

    // Queues `line` (a newline is appended) and writes whatever the
    // destination will take right now.
    void emit(const std::string& line, bool droppable);
    // Writes whatever the destination will take right now.
    void flush();
    void close();

    uint64_t droppedLines();
    size_t queuedBytes();
    // Opens of a path refused because it was not a FIFO (and regular files
    // were not allowed). Each refusal also closes the descriptor; the lines
    // offered meanwhile are shed by the queue bound like any other stall.
    uint64_t refusedOpens();

private:
    bool openLocked();
    void drainLocked();
    void resetQueueLocked();
    void closeDescriptorLocked();

    std::mutex mutex_;
    std::string path_;
    bool allowRegularFile_ = false;
    bool ownsReopen_ = true;          // false once a descriptor was attached
    int fd_ = -1;
    std::deque<std::string> queue_;   // complete lines, '\n' included
    size_t queueBytes_ = 0;
    size_t headOffset_ = 0;           // bytes of queue_.front() already written
    size_t queueLimitBytes_;
    uint64_t droppedLines_ = 0;
    uint64_t refusedOpens_ = 0;
    uint64_t lastOpenAttemptNs_ = 0;
};

#endif // TELEMETRY_STREAM_H
