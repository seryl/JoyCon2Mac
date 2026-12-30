import Foundation

/// Delivers bytes from a non-blocking file descriptor on a dispatch queue.
///
/// This replaces `FileHandle.readabilityHandler` + `availableData` for the
/// daemon's FIFO. `availableData` raises an Objective-C exception for *any*
/// failed read, and Swift cannot catch it, so the app aborts. On a
/// non-blocking FIFO a failed read is routine: "readable" is only a hint, and
/// if anything else (a stray `cat` of the pipe, say) takes the bytes first,
/// read() returns EAGAIN.
///
/// The reader owns the descriptor. Only the cancel handler closes it, which
/// dispatch runs after the last read has returned, so a read can never hit a
/// closed or reused descriptor number.
final class DescriptorReader {
    private let descriptor: Int32
    private let source: DispatchSourceRead

    /// Takes ownership of `descriptor`, which must be open with O_NONBLOCK.
    /// `onData` runs on `queue`, which must be serial. `onEnd` runs once on
    /// `queue` when the reader stops on its own: end of file, or a read error
    /// other than EAGAIN/EINTR (`nil` errno for end of file). It is not called
    /// for `cancel()`, so a caller that tears the reader down hears nothing.
    init(descriptor: Int32, queue: DispatchQueue,
         onData: @escaping (Data) -> Void,
         onEnd: ((_ readError: Int32?) -> Void)? = nil) {
        self.descriptor = descriptor
        let source = DispatchSource.makeReadSource(fileDescriptor: descriptor, queue: queue)
        self.source = source

        var buffer = [UInt8](repeating: 0, count: 64 * 1024)
        // The handler retains the source; cancelling releases the handler, and
        // every path here ends in a cancel, so the cycle cannot outlive it.
        source.setEventHandler {
            // One read per wake-up: the source fires again while bytes remain,
            // and cancel() takes effect between reads.
            let count = Darwin.read(descriptor, &buffer, buffer.count)
            if count > 0 {
                onData(Data(buffer[0..<count]))
            } else if count == 0 || (errno != EAGAIN && errno != EINTR) {
                // End of file or a real error. Either would keep the source
                // firing forever, so stop. A cancel() that raced us wins:
                // the source is already cancelled and the end is not ours.
                let readError: Int32? = count == 0 ? nil : errno
                guard !source.isCancelled else { return }
                source.cancel()
                onEnd?(readError)
            }
        }
        source.setCancelHandler {
            Darwin.close(descriptor)
        }
        source.resume()
    }

    deinit {
        source.cancel()
    }

    /// Stops delivery. Safe from any thread and safe to call repeatedly. A
    /// callback already running on the queue finishes; no new one starts.
    func cancel() {
        source.cancel()
    }

    /// Whether bytes are waiting to be read. Must not race with cancel().
    var hasUnreadData: Bool {
        guard !source.isCancelled else { return false }
        var pollDescriptor = pollfd(fd: descriptor, events: Int16(POLLIN), revents: 0)
        return poll(&pollDescriptor, 1, 0) > 0 && pollDescriptor.revents & Int16(POLLIN) != 0
    }
}
