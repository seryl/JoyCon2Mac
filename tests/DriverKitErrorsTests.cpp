#include "DriverKitErrors.h"

#include <iostream>

namespace {
int failures = 0;
void Expect(bool ok, const char *what) {
    if (ok) return;
    std::cerr << "FAIL: " << what << '\n';
    ++failures;
}
}  // namespace

int main() {
    Expect(!DriverKitErrorMeansDeadConnection(KERN_SUCCESS), "success is not a failure");

    // The driver declining a request over a live connection.
    Expect(!DriverKitErrorMeansDeadConnection(kIOReturnUnsupported), "unsupported request keeps the connection");
    Expect(!DriverKitErrorMeansDeadConnection(kIOReturnBadArgument), "a struct size mismatch keeps the connection");
    Expect(!DriverKitErrorMeansDeadConnection(kIOReturnNotAttached), "a missing child device keeps the connection");
    Expect(!DriverKitErrorMeansDeadConnection(kIOReturnNoMemory), "a transient allocation failure keeps the connection");

    // The endpoint is gone.
    Expect(DriverKitErrorMeansDeadConnection(MACH_SEND_INVALID_DEST), "dead Mach port reopens");
    Expect(DriverKitErrorMeansDeadConnection(MIG_SERVER_DIED), "server died reopens");
    Expect(DriverKitErrorMeansDeadConnection(kIOReturnNotOpen), "closed user client reopens");
    Expect(DriverKitErrorMeansDeadConnection(kIOReturnNoDevice), "vanished service reopens");
    Expect(DriverKitErrorMeansDeadConnection(kIOReturnExclusiveAccess), "exclusive access reopens");
    Expect(DriverKitErrorMeansDeadConnection(err_mach_ipc | 0x123), "any other Mach IPC error reopens");

    if (failures != 0) {
        std::cerr << failures << " driver error classification test(s) failed\n";
        return 1;
    }
    std::cout << "All driver error classification tests passed\n";
    return 0;
}
