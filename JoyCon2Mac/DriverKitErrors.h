#ifndef DRIVER_KIT_ERRORS_H
#define DRIVER_KIT_ERRORS_H

#include <IOKit/IOReturn.h>
#include <mach/kern_return.h>
#include <mach/message.h>
#include <mach/mig_errors.h>

// Whether a failed call into the driver means the connection itself is gone,
// as opposed to the driver declining this one request.
//
// Every non-success return used to count towards reopening the user client,
// which tears down and re-creates every HID device. A driver that rejects a
// report it does not support (an older build, a struct that drifted) then
// caused a connect/disconnect storm at the packet rate. Only the errors the
// Mach and IOKit layers return for a dead or missing endpoint count now.
static inline bool DriverKitErrorMeansDeadConnection(kern_return_t ret) {
    if (ret == KERN_SUCCESS) return false;
    switch (ret) {
        case MACH_SEND_INVALID_DEST:
        case MACH_SEND_INVALID_RIGHT:
        case MACH_SEND_INVALID_MEMORY:
        case MIG_SERVER_DIED:
        case MIG_REPLY_MISMATCH:
        case kIOReturnNotOpen:
        case kIOReturnNoDevice:
        case kIOReturnNotReady:
        case kIOReturnNotPermitted:
        case kIOReturnExclusiveAccess:
        case kIOReturnOffline:
        case kIOReturnNotResponding:
            return true;
        default:
            break;
    }
    // Any other Mach IPC error. err_mach_ipc is the system field already
    // shifted into place; compare field to field.
    return err_get_system(ret) == err_get_system(err_mach_ipc);
}

#endif // DRIVER_KIT_ERRORS_H
