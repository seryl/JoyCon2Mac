#include "DaemonSocket.h"

#include "TelemetryStream.h"

#include <dispatch/dispatch.h>

#include <array>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

namespace {

// Closes a socket descriptor once the last reference goes: the client table
// holds one, and so does each dispatch source's cancellation handler, since a
// READ/WRITE source's descriptor must stay open until the source has been
// cancelled (the kernel registration refers to the number).
struct DescriptorHolder {
    explicit DescriptorHolder(int descriptor) : fd(descriptor) {}
    ~DescriptorHolder() {
        if (fd >= 0) ::close(fd);
    }
    DescriptorHolder(const DescriptorHolder&) = delete;
    DescriptorHolder& operator=(const DescriptorHolder&) = delete;
    int fd;
};

uint64_t nowNanos() {
    return clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
}

void makeNonBlockingCloexec(int fd) {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags >= 0) (void)::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    (void)::fcntl(fd, F_SETFD, FD_CLOEXEC);
}

const char kRefusedLine[] = "{\"event\":\"daemon\",\"status\":\"socket\",\"detail\":\"refused reason=full\"}\n";
const size_t kReadChunkBytes = 16 * 1024;

} // namespace

struct DaemonSocket::Impl {
    struct Client {
        uint64_t id = 0;                      // 0: slot is empty
        int fd = -1;
        std::shared_ptr<DescriptorHolder> holder;
        std::unique_ptr<TelemetryStream> out; // owns a dup of fd
        LineAssembler in{kMaxLineBytes};      // main queue only
        dispatch_source_t readSource = nullptr;
        dispatch_source_t writeSource = nullptr;
        bool writeArmed = false;              // writeSource resumed
        unsigned badLines = 0;                // main queue only
        uint64_t behindSinceNs = 0;           // first broadcast that left bytes queued
        bool closing = false;                 // a close is dispatched for this id
    };

    std::string path;
    int listenFd = -1;
    bool ownsNode = false;          // identity of the node bind() created
    dev_t nodeDevice = 0;
    ino_t nodeInode = 0;
    dispatch_source_t acceptSource = nullptr;
    LineHandler lineHandler;
    EventHandler eventHandler;
    std::vector<std::string> greeting;

    // Guards the client table against `broadcast` from other threads. Never
    // held while calling a handler or closing a client.
    mutable std::mutex mutex;
    std::array<Client, kMaxClients> clients;
    uint64_t nextClientId = 1;
    size_t connected = 0;

    void emitEvent(const std::string& detail) {
        if (eventHandler) eventHandler(detail);
    }

    void acceptPending();
    void addClient(int fd);
    void refuseClient(int fd);
    void onReadable(size_t slot, uint64_t id);
    void onWritable(size_t slot, uint64_t id);
    void closeClient(size_t slot, uint64_t id, const char* reason);
    void broadcast(const std::string& line, bool droppable);
    void stop();
};

void DaemonSocket::Impl::acceptPending() {
    for (;;) {
        const int fd = ::accept(listenFd, nullptr, nullptr);
        if (fd < 0) {
            if (errno == EINTR) continue;
            if (errno != EAGAIN && errno != EWOULDBLOCK && errno != ECONNABORTED) {
                emitEvent("accept failed errno=" + std::to_string(errno));
            }
            return;
        }
        makeNonBlockingCloexec(fd);
        const int one = 1;
        (void)::setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
        addClient(fd);
    }
}

void DaemonSocket::Impl::refuseClient(int fd) {
    (void)::write(fd, kRefusedLine, sizeof(kRefusedLine) - 1);   // best effort, non-blocking
    ::close(fd);
    emitEvent("client refused reason=full n=" + std::to_string(kMaxClients));
}

void DaemonSocket::Impl::addClient(int fd) {
    size_t count = 0;
    bool refused = false;
    {
        std::lock_guard<std::mutex> lock(mutex);
        size_t slot = kMaxClients;
        for (size_t i = 0; i < clients.size(); ++i) {
            if (clients[i].id == 0) {
                slot = i;
                break;
            }
        }
        const int outFd = slot == kMaxClients ? -1 : ::dup(fd);
        if (outFd < 0) {
            refused = true;   // the table is full (or dup failed): told below, outside the lock
        } else {
            Client& client = clients[slot];
            const uint64_t id = nextClientId++;
            client.id = id;
            client.fd = fd;
            client.holder = std::make_shared<DescriptorHolder>(fd);
            client.out = std::make_unique<TelemetryStream>(kClientQueueLimitBytes);
            client.out->attachDescriptor(outFd);
            client.in = LineAssembler(kMaxLineBytes);
            client.badLines = 0;
            client.behindSinceNs = 0;
            client.closing = false;

            std::shared_ptr<DescriptorHolder> holder = client.holder;
            dispatch_queue_t main = dispatch_get_main_queue();
            client.readSource = dispatch_source_create(DISPATCH_SOURCE_TYPE_READ, (uintptr_t)fd, 0, main);
            dispatch_source_set_event_handler(client.readSource, ^{ onReadable(slot, id); });
            dispatch_source_set_cancel_handler(client.readSource, ^{ (void)holder; });
            client.writeSource = dispatch_source_create(DISPATCH_SOURCE_TYPE_WRITE, (uintptr_t)fd, 0, main);
            dispatch_source_set_event_handler(client.writeSource, ^{ onWritable(slot, id); });
            dispatch_source_set_cancel_handler(client.writeSource, ^{ (void)holder; });
            client.writeArmed = false;
            dispatch_resume(client.readSource);

            for (const std::string& line : greeting) {
                client.out->emit(line, /*droppable=*/false);
            }
            if (client.out->queuedBytes() > 0) {
                dispatch_resume(client.writeSource);
                client.writeArmed = true;
            }
            connected++;
            count = connected;
        }
    }
    if (refused) {
        refuseClient(fd);
        return;
    }
    emitEvent("client connected n=" + std::to_string(count));
}

void DaemonSocket::Impl::onReadable(size_t slot, uint64_t id) {
    int fd = -1;
    {
        std::lock_guard<std::mutex> lock(mutex);
        const Client& client = clients[slot];
        if (client.id != id || client.closing) return;
        fd = client.fd;
    }

    // One read per event: the source is level-triggered and fires again
    // while bytes remain, so a chatty client cannot monopolise the queue.
    char buffer[kReadChunkBytes];
    std::vector<std::string> lines;
    const char* closeReason = nullptr;
    for (;;) {
        const ssize_t n = ::read(fd, buffer, sizeof(buffer));
        if (n < 0) {
            if (errno == EINTR) continue;
            if (errno != EAGAIN && errno != EWOULDBLOCK) closeReason = "readError";
            break;
        }
        if (n == 0) {
            closeReason = "eof";
            break;
        }
        if (!clients[slot].in.feed(buffer, static_cast<size_t>(n), lines)) {
            closeReason = "lineTooLong";
        }
        break;
    }

    for (const std::string& line : lines) {
        const bool accepted = lineHandler ? lineHandler(line) : false;
        bool tooManyBadLines = false;
        {
            std::lock_guard<std::mutex> lock(mutex);
            Client& client = clients[slot];
            if (client.id != id) return;   // the handler closed us (shutdown)
            if (accepted) {
                client.badLines = 0;
            } else if (++client.badLines >= kMaxBadLines) {
                tooManyBadLines = true;
            }
        }
        if (tooManyBadLines) {
            closeReason = "badLines";
            break;
        }
    }

    if (closeReason != nullptr) {
        closeClient(slot, id, closeReason);
    }
}

void DaemonSocket::Impl::onWritable(size_t slot, uint64_t id) {
    bool unwritable = false;
    {
        std::lock_guard<std::mutex> lock(mutex);
        Client& client = clients[slot];
        if (client.id != id || client.closing) return;
        client.out->flush();
        if (!client.out->isOpen()) {
            client.closing = true;
            unwritable = true;
        } else if (client.out->queuedBytes() == 0) {
            client.behindSinceNs = 0;
            if (client.writeArmed) {
                dispatch_suspend(client.writeSource);
                client.writeArmed = false;
            }
        }
    }
    if (unwritable) closeClient(slot, id, "unwritable");
}

void DaemonSocket::Impl::closeClient(size_t slot, uint64_t id, const char* reason) {
    int fd = -1;
    std::unique_ptr<TelemetryStream> out;
    dispatch_source_t readSource = nullptr;
    dispatch_source_t writeSource = nullptr;
    bool writeArmed = false;
    size_t count = 0;
    {
        std::lock_guard<std::mutex> lock(mutex);
        Client& client = clients[slot];
        if (client.id != id) return;
        fd = client.fd;
        out = std::move(client.out);
        readSource = client.readSource;
        writeSource = client.writeSource;
        writeArmed = client.writeArmed;
        client.id = 0;
        client.fd = -1;
        client.holder.reset();
        client.readSource = nullptr;
        client.writeSource = nullptr;
        client.writeArmed = false;
        client.badLines = 0;
        client.behindSinceNs = 0;
        client.closing = false;
        client.in.reset();
        if (connected > 0) connected--;
        count = connected;
    }
    // The peer sees EOF now, whatever is still queued on either side and
    // whether or not the cancellation handlers get to run before exit.
    if (fd >= 0) (void)::shutdown(fd, SHUT_RDWR);
    if (out) out->close();
    if (readSource) dispatch_source_cancel(readSource);
    if (writeSource) {
        if (!writeArmed) dispatch_resume(writeSource);   // a suspended source cannot be released
        dispatch_source_cancel(writeSource);
    }
    emitEvent(std::string("client closed reason=") + reason + " n=" + std::to_string(count));
}

void DaemonSocket::Impl::broadcast(const std::string& line, bool droppable) {
    struct Pending {
        size_t slot;
        uint64_t id;
        const char* reason;
    };
    std::array<Pending, kMaxClients> pending;
    size_t pendingCount = 0;
    {
        std::lock_guard<std::mutex> lock(mutex);
        const uint64_t now = nowNanos();
        for (size_t slot = 0; slot < clients.size(); ++slot) {
            Client& client = clients[slot];
            if (client.id == 0 || client.closing) continue;
            client.out->emit(line, droppable);
            if (!client.out->isOpen()) {
                client.closing = true;
                pending[pendingCount++] = {slot, client.id, "unwritable"};
                continue;
            }
            if (client.out->queuedBytes() == 0) {
                client.behindSinceNs = 0;
                continue;
            }
            if (client.behindSinceNs == 0) {
                client.behindSinceNs = now;
            } else if (now - client.behindSinceNs > kStallTimeoutNs) {
                client.closing = true;
                pending[pendingCount++] = {slot, client.id, "stalled"};
                continue;
            }
            if (!client.writeArmed) {
                dispatch_resume(client.writeSource);
                client.writeArmed = true;
            }
        }
    }
    for (size_t i = 0; i < pendingCount; ++i) {
        const Pending p = pending[i];
        dispatch_async(dispatch_get_main_queue(), ^{ closeClient(p.slot, p.id, p.reason); });
    }
}

void DaemonSocket::Impl::stop() {
    for (size_t slot = 0; slot < clients.size(); ++slot) {
        uint64_t id = 0;
        {
            std::lock_guard<std::mutex> lock(mutex);
            id = clients[slot].id;
        }
        if (id != 0) closeClient(slot, id, "shutdown");
    }
    if (acceptSource) {
        dispatch_source_cancel(acceptSource);   // its cancel handler closes listenFd
        acceptSource = nullptr;
        listenFd = -1;
    }
    if (!path.empty()) {
        // Unlink only our own node. If a newer daemon already bound here,
        // the path now names its socket and must stay.
        struct stat current = {};
        const bool stillOurs = ownsNode && ::stat(path.c_str(), &current) == 0
            && current.st_dev == nodeDevice && current.st_ino == nodeInode;
        if (stillOurs) {
            (void)::unlink(path.c_str());
            emitEvent("stopped path=" + path);
        } else {
            emitEvent("stopped path=" + path + " node left in place (not ours any more)");
        }
        path.clear();
    }
}

DaemonSocket::DaemonSocket() : impl_(new Impl) {}

DaemonSocket::~DaemonSocket() {
    stop();
}

void DaemonSocket::setLineHandler(LineHandler handler) {
    impl_->lineHandler = std::move(handler);
}

void DaemonSocket::setEventHandler(EventHandler handler) {
    impl_->eventHandler = std::move(handler);
}

void DaemonSocket::setGreetingLines(std::vector<std::string> lines) {
    impl_->greeting = std::move(lines);
}

bool DaemonSocket::start(const std::string& path) {
    if (impl_->acceptSource) stop();

    sockaddr_un address;
    memset(&address, 0, sizeof(address));
    address.sun_family = AF_UNIX;
    if (path.empty() || path.size() >= sizeof(address.sun_path)) {
        impl_->emitEvent("start failed reason=pathLength path=" + path);
        return false;
    }
    memcpy(address.sun_path, path.c_str(), path.size() + 1);

    // A node left by a previous daemon instance would make bind() fail; a
    // live daemon never shares a path, so a stale one is removed.
    if (::unlink(path.c_str()) != 0 && errno != ENOENT) {
        impl_->emitEvent("start failed reason=unlink errno=" + std::to_string(errno));
        return false;
    }

    const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
        impl_->emitEvent("start failed reason=socket errno=" + std::to_string(errno));
        return false;
    }
    makeNonBlockingCloexec(fd);

    // Only this user may connect: the node is created under a restrictive
    // umask and then chmod'ed too, since fchmod on the socket does not
    // touch the filesystem node.
    const mode_t previousMask = ::umask(0077);
    const int bound = ::bind(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address));
    const int bindErrno = errno;
    ::umask(previousMask);
    if (bound != 0) {
        ::close(fd);
        impl_->emitEvent("start failed reason=bind errno=" + std::to_string(bindErrno));
        return false;
    }
    (void)::chmod(path.c_str(), 0600);
    // Remember which node we created, so stop() never removes a listener a
    // newer daemon has since bound at the same path (the app unlinks the
    // node and relaunches the helper within a second of asking us to quit).
    struct stat created = {};
    const bool haveNode = ::stat(path.c_str(), &created) == 0;

    if (::listen(fd, kListenBacklog) != 0) {
        const int listenErrno = errno;
        ::close(fd);
        (void)::unlink(path.c_str());
        impl_->emitEvent("start failed reason=listen errno=" + std::to_string(listenErrno));
        return false;
    }

    Impl* impl = impl_.get();
    impl->path = path;
    impl->listenFd = fd;
    impl->ownsNode = haveNode;
    impl->nodeDevice = created.st_dev;
    impl->nodeInode = created.st_ino;
    impl->acceptSource = dispatch_source_create(DISPATCH_SOURCE_TYPE_READ, (uintptr_t)fd, 0,
                                                dispatch_get_main_queue());
    dispatch_source_set_event_handler(impl->acceptSource, ^{ impl->acceptPending(); });
    dispatch_source_set_cancel_handler(impl->acceptSource, ^{ ::close(fd); });
    dispatch_resume(impl->acceptSource);
    impl->emitEvent("listening path=" + path);
    return true;
}

void DaemonSocket::stop() {
    impl_->stop();
}

bool DaemonSocket::isListening() const {
    return impl_->acceptSource != nullptr;
}

const std::string& DaemonSocket::path() const {
    return impl_->path;
}

void DaemonSocket::broadcast(const std::string& line, bool droppable) {
    impl_->broadcast(line, droppable);
}

size_t DaemonSocket::clientCount() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->connected;
}
