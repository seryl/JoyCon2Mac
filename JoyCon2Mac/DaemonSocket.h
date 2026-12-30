// Unix-domain-socket IPC for the daemon. The daemon listens; clients (the
// app, a dev tool) connect and exchange newline-delimited UTF-8 JSON in both
// directions, one object per line, '\n' terminated, no other framing.
//
// Protocol 1:
//  - daemon -> client: every line the daemon emits (state, telemetry,
//    controller, daemon, nfc, ...) goes to every connected client with the
//    TelemetryStream disposition: droppable snapshots are skipped while the
//    client is behind, everything else queues up to a byte bound with
//    oldest-shed, a line is never spliced.
//  - on accept the daemon sends the greeting lines the owner configured
//    (hello, controlFile, started), in order, before anything else.
//  - client -> daemon: one JSON object per line, handed to the line handler.
//    A line over kMaxLineBytes, or kMaxBadLines consecutive lines the handler
//    rejects, disconnects the client.
//  - liveness is EOF: a closed socket is how either side learns the other is
//    gone.
//
// Everything but `broadcast` runs on the main queue; `broadcast` may be
// called from any thread.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

// Splits a byte stream into '\n'-terminated lines, carrying the unterminated
// remainder between calls. The remainder is bounded by `maxLineBytes`: a
// longer line is discarded, counted in `overflows()`, and reported by `feed`
// returning false so the owner can disconnect the peer. Pure; no I/O.
class LineAssembler {
public:
    explicit LineAssembler(size_t maxLineBytes = 64 * 1024) : maxLineBytes_(maxLineBytes) {}

    // Appends `size` bytes and pushes each completed line (without its '\n',
    // a trailing '\r' stripped, blank lines skipped) onto `lines`. Returns
    // false when a line exceeded the cap in this call; lines completed before
    // the overflow are still delivered, the overlong line is discarded up to
    // and including its newline, and the assembler is usable again after it.
    bool feed(const char* data, size_t size, std::vector<std::string>& lines) {
        bool ok = true;
        size_t start = 0;
        while (start < size) {
            const char* newline = static_cast<const char*>(memchr(data + start, '\n', size - start));
            const size_t count = newline ? static_cast<size_t>(newline - (data + start)) : size - start;
            if (discarding_) {
                // Skipping the tail of an overlong line.
            } else if (partial_.size() + count > maxLineBytes_) {
                partial_.clear();
                discarding_ = true;
                overflows_++;
                ok = false;
            } else {
                partial_.append(data + start, count);
            }
            if (newline == nullptr) break;
            if (discarding_) {
                discarding_ = false;
            } else {
                finishLine(lines);
            }
            partial_.clear();
            start += count + 1;
        }
        return ok;
    }

    size_t pendingBytes() const { return partial_.size(); }
    size_t maxLineBytes() const { return maxLineBytes_; }
    uint64_t overflows() const { return overflows_; }
    uint64_t lines() const { return lines_; }

    void reset() {
        partial_.clear();
        discarding_ = false;
    }

private:
    void finishLine(std::vector<std::string>& lines) {
        if (!partial_.empty() && partial_.back() == '\r') partial_.pop_back();
        bool blank = true;
        for (char c : partial_) {
            if (c != ' ' && c != '\t' && c != '\r') {
                blank = false;
                break;
            }
        }
        if (blank) return;
        lines_++;
        lines.push_back(partial_);
    }

    size_t maxLineBytes_;
    std::string partial_;
    bool discarding_ = false;   // inside an overlong line, up to its newline
    uint64_t overflows_ = 0;
    uint64_t lines_ = 0;
};

class DaemonSocket {
public:
    static constexpr size_t kMaxClients = 4;
    static constexpr size_t kMaxLineBytes = 64 * 1024;
    static constexpr unsigned kMaxBadLines = 16;
    static constexpr size_t kClientQueueLimitBytes = 512 * 1024;
    static constexpr uint64_t kStallTimeoutNs = 10ULL * 1000000000ULL;
    static constexpr int kListenBacklog = 4;

    // Returns true when the line was accepted (parsed and applied). A false
    // return counts toward the client's consecutive bad-line limit.
    using LineHandler = std::function<bool(const std::string& line)>;
    // Human-readable socket lifecycle detail ("listening path=...",
    // "client connected n=1", "client closed reason=eof n=0"); the owner
    // turns it into a daemon event. Never invoked with internal locks held,
    // so the handler may call back into `broadcast`.
    using EventHandler = std::function<void(const std::string& detail)>;

    DaemonSocket();
    ~DaemonSocket();

    DaemonSocket(const DaemonSocket&) = delete;
    DaemonSocket& operator=(const DaemonSocket&) = delete;

    void setLineHandler(LineHandler handler);
    void setEventHandler(EventHandler handler);
    // Lines sent to every new client, in order, right after accept.
    void setGreetingLines(std::vector<std::string> lines);

    // Unlinks a stale node at `path`, binds, listens (mode 0600) and starts
    // accepting on the main queue. False (with an event) when any step fails.
    bool start(const std::string& path);
    // Closes every client (peers see EOF at once), stops listening and
    // unlinks the path. Idempotent.
    void stop();
    bool isListening() const;
    const std::string& path() const;

    // Offers one line (no trailing newline) to every connected client. Any
    // thread.
    void broadcast(const std::string& line, bool droppable);

    size_t clientCount() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
