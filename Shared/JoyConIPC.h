// The wire contract between the joycon2mac daemon and the VirtualJoyConDriver
// dext: the structs that cross IOConnectCallStructMethod and the selector
// numbers that name them. Both sides include this one header, so a struct
// can no longer drift between the two hand-written copies (review finding
// U4). It is plain C so the DriverKit SDK (C++17, no libc++ containers) and
// the ObjC++ daemon both accept it.
//
// Compatibility rules:
//   * Existing selector numbers and struct layouts are frozen. A daemon or a
//     driver of the previous build must keep interoperating with this one.
//   * New capabilities get a new selector. An older driver answers an unknown
//     selector with kIOReturnUnsupported over a live connection; the daemon
//     treats that as a downgrade, never as a dead connection.
//   * kJoyConIPCVersion is bumped whenever a selector or struct is added, so
//     the daemon can log the skew once per connection.
#ifndef JOYCON_IPC_H
#define JOYCON_IPC_H

#include <stdint.h>

// Protocol version the including build speaks. Version 1 is every build that
// predates this header (selectors 0..6, no version query, polled rumble).
enum { kJoyConIPCVersion = 2 };

// IOServiceOpen "type" argument.
enum JoyConIPCClientType {
    kJoyConIPCClientTypeStandard = 0,   // generic gamepad + DualSense + mouse + keyboard
    kJoyConIPCClientTypeSDLOnly  = 1    // DualSense + mouse + keyboard
};

// IOConnectCallStructMethod selectors. Every entry below names the struct it
// carries; the dext's dispatch table checks the size exactly.
enum JoyConIPCSelector {
    kJoyConIPCSelectorPostGamepad    = 0,   // in:  JoyConReportData
    kJoyConIPCSelectorPostMouse      = 1,   // in:  JoyConMouseReportData
    kJoyConIPCSelectorPostNFC        = 2,   // in:  JoyConNFCReportData
    kJoyConIPCSelectorCopyRumble     = 3,   // out: JoyConRumbleReportData (lossless backstop for the push)
    kJoyConIPCSelectorSetHIDMode     = 4,   // in:  JoyConHIDModeData
    kJoyConIPCSelectorPostKeyboard   = 5,   // in:  JoyConKeyboardReportData
    kJoyConIPCSelectorPostMotion     = 6,   // in:  JoyConMotionReportData
    // Version 2 additions.
    kJoyConIPCSelectorGetVersion     = 7,   // out: JoyConIPCVersionData
    // Async (IOConnectCallAsyncStructMethod, no struct in or out). The driver
    // keeps the completion and fires it with one scalar argument holding the
    // packed JoyConRumbleReportData each time the published rumble changes,
    // and once immediately on registration with the current value. A second
    // registration on the same connection replaces the first.
    kJoyConIPCSelectorRegisterRumbleAsync = 8,
    kJoyConIPCSelectorCount          = 9
};

// Buttons of JoyConReportData, bit per W3C Standard Gamepad index; 18..21
// are the Joy-Con rail buttons, which the standard layout has no slot for.
enum JoyConIPCButton {
    kJoyConIPCButtonSouth     = 0x000001,
    kJoyConIPCButtonEast      = 0x000002,
    kJoyConIPCButtonWest      = 0x000004,
    kJoyConIPCButtonNorth     = 0x000008,
    kJoyConIPCButtonL1        = 0x000010,
    kJoyConIPCButtonR1        = 0x000020,
    kJoyConIPCButtonL2Digital = 0x000040,
    kJoyConIPCButtonR2Digital = 0x000080,
    kJoyConIPCButtonBack      = 0x000100,
    kJoyConIPCButtonStart     = 0x000200,
    kJoyConIPCButtonL3        = 0x000400,
    kJoyConIPCButtonR3        = 0x000800,
    kJoyConIPCButtonDpadUp    = 0x001000,
    kJoyConIPCButtonDpadDown  = 0x002000,
    kJoyConIPCButtonDpadLeft  = 0x004000,
    kJoyConIPCButtonDpadRight = 0x008000,
    kJoyConIPCButtonGuide     = 0x010000,
    kJoyConIPCButtonCapture   = 0x020000,
    kJoyConIPCButtonLeftSL    = 0x040000,
    kJoyConIPCButtonLeftSR    = 0x080000,
    kJoyConIPCButtonRightSL   = 0x100000,
    kJoyConIPCButtonRightSR   = 0x200000,
    // Everything the generic gamepad descriptor publishes (22 buttons).
    kJoyConIPCButtonMask      = 0x3FFFFF
};

// Selector 0. Natural alignment: 4 + 1 + pad 1 + 4 * 2 + 2 = 16 bytes.
struct JoyConReportData {
    uint32_t buttons;
    uint8_t dpad;
    int16_t stickLX;
    int16_t stickLY;
    int16_t stickRX;
    int16_t stickRY;
    uint8_t triggerL;
    uint8_t triggerR;
};

// Selector 6. Motion for the DualSense device only, already in its axes and
// units: gyro in 1/16 deg/s, accelerometer in 1/8192 G, time in microseconds.
struct JoyConMotionReportData {
    int16_t gyro[3];
    int16_t accel[3];
    uint32_t timestamp;
};

// Selector 1.
struct JoyConMouseReportData {
    uint8_t buttons; // Left=1, Right=2, Middle=4, Back=8, Forward=16
    int16_t deltaX;
    int16_t deltaY;
    int8_t scroll;
};

// Selector 5.
struct JoyConKeyboardReportData {
    uint8_t modifiers;
    uint8_t reserved;
    uint8_t keys[6];
};

// Selector 2.
struct JoyConNFCReportData {
    uint8_t status;
    uint8_t tagId[7];
    uint8_t payload[32]; // Max read size per chunk
};

// Selector 3 output and the payload of the selector 8 push. `sequence` grows
// by one per published change; `active` is set while either motor is on.
struct JoyConRumbleReportData {
    uint8_t lowFrequency;
    uint8_t highFrequency;
    uint8_t active;
    uint8_t reserved;
    uint32_t sequence;
};

// Selector 4.
struct JoyConHIDModeData {
    uint8_t sdlOnly;
    uint8_t reserved[3];
};

// Selector 7 output.
struct JoyConIPCVersionData {
    uint32_t version;   // kJoyConIPCVersion of the driver build
};

#ifdef __cplusplus
// The dispatch table in the dext checks these sizes exactly, so a layout
// change on either side must be a deliberate one, made here.
static_assert(sizeof(struct JoyConReportData) == 16,         "JoyConReportData wire size");
static_assert(sizeof(struct JoyConMotionReportData) == 16,   "JoyConMotionReportData wire size");
static_assert(sizeof(struct JoyConMouseReportData) == 8,     "JoyConMouseReportData wire size");
static_assert(sizeof(struct JoyConKeyboardReportData) == 8,  "JoyConKeyboardReportData wire size");
static_assert(sizeof(struct JoyConNFCReportData) == 40,      "JoyConNFCReportData wire size");
static_assert(sizeof(struct JoyConRumbleReportData) == 8,    "JoyConRumbleReportData wire size");
static_assert(sizeof(struct JoyConHIDModeData) == 4,         "JoyConHIDModeData wire size");
static_assert(sizeof(struct JoyConIPCVersionData) == 4,      "JoyConIPCVersionData wire size");
static_assert(sizeof(struct JoyConRumbleReportData) == sizeof(uint64_t),
              "the rumble report rides in one async scalar argument");
#endif

#endif // JOYCON_IPC_H
