#ifndef DRIVER_KIT_CLIENT_H
#define DRIVER_KIT_CLIENT_H

#import <Foundation/Foundation.h>

// The wire structs and selector numbers are shared with the dext; one header,
// no hand-kept copy on either side.
#include "JoyConIPC.h"

@interface DriverKitClient : NSObject

// Rumble pushed by the driver the moment a game changes it. The block runs
// on the main queue. The 60 Hz poll becomes a once-a-second backstop once a
// callback is set.
//
// Semantics:
//   * The push is registered on the live connection when the callback is set
//     and again after every reopen; nothing else is needed on a reconnect.
//   * The driver delivers the current value once right after registration,
//     so the block fires at connect time with whatever the driver last
//     published (dedupe on `sequence`, as the poll path already does).
//   * A driver without the push (IPC version 1) never calls the block;
//     check `rumblePushActive` to decide the poll cadence.
//   * Passing nil stops delivery to the block. The driver keeps pushing to
//     the connection, which is cheap, until the connection closes.
//   * copyLatestRumbleReport: keeps working and remains the lossless
//     backstop: the push is a wake, the copy is the authority.
- (void)setRumbleCallback:(void (^)(struct JoyConRumbleReportData report))callback;

// YES while the live connection delivers rumble pushes to the callback.
// Drops to NO when the connection closes and comes back after a reopen that
// registered successfully. Read it after a connectionGeneration change.
@property (nonatomic, assign, readonly) BOOL rumblePushActive;

// The IPC version the connected driver speaks (kJoyConIPCVersion is ours).
// 0 while disconnected; 1 for a driver older than the version query. A
// mismatch is logged once per connection and never reopens the connection.
@property (nonatomic, assign, readonly) uint32_t driverIPCVersion;

@property (nonatomic, assign, readonly) BOOL isRunning;

- (BOOL)start;
- (BOOL)startWithSDLOnlyMode:(BOOL)enabled;
- (void)stop;

// Bumped each time the user client is (re)opened. A change means the driver
// has lost whatever state it was last sent.
@property (nonatomic, assign, readonly) NSUInteger connectionGeneration;

// The post methods return NO when the report did not reach the driver, so the
// caller can keep it as "not sent". A dead connection is reopened
// automatically; nothing here blocks beyond the IOKit call itself.
- (BOOL)postGamepadReport:(struct JoyConReportData)report;
// NO also when the installed driver is older than this and has no motion.
- (BOOL)postMotionReport:(struct JoyConMotionReportData)report;
- (BOOL)postMouseReport:(struct JoyConMouseReportData)report;
- (BOOL)postKeyboardReport:(struct JoyConKeyboardReportData)report;
- (BOOL)postNFCReport:(struct JoyConNFCReportData)report;

// Tells macOS a person is using the Mac (wakes the display, resets the idle
// timer). Rate-limited internally; safe to call per input event.
- (void)declareUserActivity;
- (BOOL)copyLatestRumbleReport:(struct JoyConRumbleReportData *)report;
- (BOOL)setSDLOnlyMode:(BOOL)enabled;

// Helper: Convert button state to HID format
+ (uint32_t)convertButtonsToHID:(uint32_t)leftButtons rightButtons:(uint32_t)rightButtons dpadUp:(BOOL)up dpadDown:(BOOL)down dpadLeft:(BOOL)left dpadRight:(BOOL)right;

@end

#endif // DRIVER_KIT_CLIENT_H
