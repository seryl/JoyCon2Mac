#include "VirtualJoyConDriver.h"
#include <os/log.h>
#include <string.h>
#include <DriverKit/IOBufferMemoryDescriptor.h>
// IOLib.h also provides mach_absolute_time(), which every input report is
// stamped with. A zero timestamp makes the HID stack treat each event as older
// than the last idle deadline, so the controller never counts as user activity
// and cannot wake a sleeping display.
#include <DriverKit/IOLib.h>
#include <DriverKit/IOMemoryDescriptor.h>
#include <DriverKit/IOMemoryMap.h>
#include <DriverKit/OSData.h>
#include <DriverKit/OSDictionary.h>
#include <DriverKit/OSNumber.h>
#include <DriverKit/OSString.h>
#include <DriverKit/OSAction.h>
#include <DriverKit/IOUserClient.h>
#include <HIDDriverKit/IOHIDDeviceKeys.h>
#include <HIDDriverKit/IOHIDDeviceTypes.h>
#include <HIDDriverKit/IOHIDUsageTables.h>

// ---------------------------------------------------------------------------
// Packed wire formats for the HID report types.
//
// reportId = 1 : generic gamepad (buttons + padding + sticks + triggers)
// reportId = 1 : DualSense-compatible input packet on the Sony-shaped device
// reportId = 2 : mouse (buttons, dx, dy, wheel)
// reportId = 3 : vendor-defined NFC blob
// Byte layouts MUST match the descriptor byte-for-byte or macOS rejects the
// reports silently. The report IDs remain stable even though gamepad and mouse
// are now published as separate HID devices.
// ---------------------------------------------------------------------------
struct JoyConHIDGamepadReport {
    uint8_t  reportId;
    uint32_t buttons;   // 22 button bits + 10 bits of constant padding
    uint8_t  padding;   // reserved; D-pad is exposed as buttons only
    int16_t  x;         // left stick X
    int16_t  y;         // left stick Y
    int16_t  z;         // right stick X (HID Z, Chrome axis 2)
    int16_t  rx;        // right stick Y (HID Rx, Chrome axis 3)
    uint8_t  ry;        // left analog trigger
    uint8_t  rz;        // right analog trigger
} __attribute__((packed));

static_assert(sizeof(JoyConHIDGamepadReport) == 16,
              "Gamepad input report must match descriptor (1 + 4 + 1 + 8 + 2)");

struct JoyConHIDMouseReport {
    uint8_t reportId;   // 2
    uint8_t buttons;    // bits 0..4 = left/right/middle/back/forward
    int16_t x;
    int16_t y;
    int8_t  wheel;
} __attribute__((packed));

struct JoyConHIDKeyboardReport {
    uint8_t reportId;   // 4
    uint8_t modifiers;
    uint8_t reserved;
    uint8_t keys[6];
} __attribute__((packed));

static_assert(sizeof(JoyConHIDKeyboardReport) == 9,
              "Keyboard input report must match descriptor");

struct JoyConHIDNFCReport {
    uint8_t reportId;   // 3
    uint8_t status;
    uint8_t tagId[7];
    uint8_t payload[32];
} __attribute__((packed));

struct DualSenseUSBInputReport {
    uint8_t  reportId;          // 1
    uint8_t  leftX;
    uint8_t  leftY;
    uint8_t  rightX;
    uint8_t  rightY;
    uint8_t  leftTrigger;
    uint8_t  rightTrigger;
    uint8_t  counter;
    uint8_t  buttonsHat0;       // low nibble = hat, high nibble = face buttons
    uint8_t  buttons1;
    uint8_t  buttons2;
    uint8_t  buttons3;
    uint8_t  packetSequence[4];
    int16_t  gyroX;
    int16_t  gyroY;
    int16_t  gyroZ;
    int16_t  accelX;
    int16_t  accelY;
    int16_t  accelZ;
    uint32_t sensorTimestamp;
    // The tail is not padding. SDL and hid-playstation read the touchpad
    // contacts and the battery out of it, and a zero means two fingers down
    // at (0, 0) and an empty battery.
    uint8_t  sensorTemperature;
    uint8_t  touch1Contact;      // bit 7 set = no finger; low bits = contact id
    uint8_t  touch1Data[3];
    uint8_t  touch2Contact;
    uint8_t  touch2Data[3];
    uint8_t  reserved3[12];
    uint8_t  status;             // low nibble battery 0..10, 0x10 = on USB power
    uint8_t  reserved4[10];
} __attribute__((packed));

static_assert(sizeof(DualSenseUSBInputReport) == 64,
              "DualSense USB input report must remain 64 bytes");
static_assert(__builtin_offsetof(DualSenseUSBInputReport, touch1Contact) == 33,
              "first touch contact byte of the DualSense report");
static_assert(__builtin_offsetof(DualSenseUSBInputReport, touch2Contact) == 37,
              "second touch contact byte of the DualSense report");
static_assert(__builtin_offsetof(DualSenseUSBInputReport, status) == 53,
              "battery status byte of the DualSense report");

enum : uint8_t {
    kDualSenseTouchInactive   = 0x80,
    // A virtual controller has no battery of its own: report full, not
    // charging, rather than the empty one a zero means.
    kDualSenseBatteryFull     = 0x0A
};

// Client types, selectors, wire structs and button bits: Shared/JoyConIPC.h
// (included through the generated VirtualJoyConDriver.h).

enum : uint8_t {
    kDualSenseInputReportId           = 0x01,
    kDualSenseOutputReportId          = 0x02,
    kDualSenseCalibrationFeatureReportId = 0x05,
    kDualSenseSerialFeatureReportId   = 0x09,
    kDualSenseFirmwareFeatureReportId = 0x20,
    kDualSenseNeutralHat              = 0x08,
    // Output report 2 is 47 payload bytes; with its ID byte in front, 48.
    kDualSenseOutputReportPayloadSize = 47
};

enum : uint32_t {
    kVirtualLocationGamepad   = 0x4A433201,
    kVirtualLocationDualSense = 0x4A433202,
    kVirtualLocationMouse     = 0x4A433203,
    kVirtualLocationKeyboard  = 0x4A433204
};

// The latest rumble request, written on the DualSense device's queue
// (setReport) and on the user client's queue (Start/Stop), read on the user
// client's queue (CopyRumbleReport). The 8-byte struct is kept packed in one
// word and every access is atomic, so a reader never sees a new sequence
// number with old amplitudes.
static_assert(sizeof(JoyConRumbleReportData) == sizeof(uint64_t),
              "the rumble report must fit one atomic word");
static uint64_t g_latestRumbleWord = 0;

// Where a published rumble change is pushed (selector 8). The daemon's
// OSAction lives in the user client's ivars; the sink only names the client
// that currently holds one. The lock covers the pointer AND the
// AsyncCompletion call, so the user client's Stop_Impl (user-client queue)
// cannot release the action while setReport (DualSense device queue) is
// delivering through it. AsyncCompletion itself is a kernel RPC with no
// dext-side queue affinity, so delivering from either queue is safe once the
// action is known to be alive. The lock is allocated once by the root
// service's init(), before any user client can exist, and lives for the
// process. Without it (allocation failed) the push is skipped and the
// daemon's selector 3 backstop still works: fail closed, never crash.
class VirtualJoyConUserClient;
static IOLock * g_rumbleSinkLock = nullptr;
static VirtualJoyConUserClient * g_rumbleSinkClient = nullptr;   // guarded by g_rumbleSinkLock

static void PushRumbleReportLocked(const JoyConRumbleReportData & report);

// A user client slot: only one daemon may hold the driver at a time (review
// L2). Claimed with a CAS in the user client's Start_Impl, released when it
// stops; a plain flag would let two clients both see "free".
static uint32_t g_clientSlotHeld = 0;

static bool ClaimClientSlot() {
    uint32_t expected = 0;
    // SYNC POINT: pairs with the release store in ReleaseClientSlot.
    return __atomic_compare_exchange_n(&g_clientSlotHeld, &expected, 1u,
                                       false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

static void ReleaseClientSlot() {
    // SYNC POINT: pairs with the CAS in ClaimClientSlot.
    __atomic_store_n(&g_clientSlotHeld, 0u, __ATOMIC_RELEASE);
}

static uint64_t PackRumble(const JoyConRumbleReportData & report) {
    uint64_t word = 0;
    memcpy(&word, &report, sizeof(word));
    return word;
}

static JoyConRumbleReportData UnpackRumble(uint64_t word) {
    JoyConRumbleReportData report = {};
    memcpy(&report, &word, sizeof(report));
    return report;
}

static JoyConRumbleReportData LoadRumbleReport() {
    // SYNC POINT: pairs with the release in PublishRumbleReport.
    return UnpackRumble(__atomic_load_n(&g_latestRumbleWord, __ATOMIC_ACQUIRE));
}

static void PublishRumbleReport(uint8_t lowFrequency, uint8_t highFrequency, bool force) {
    uint64_t current = __atomic_load_n(&g_latestRumbleWord, __ATOMIC_ACQUIRE);
    for (;;) {
        const JoyConRumbleReportData seen = UnpackRumble(current);
        if (!force &&
            seen.lowFrequency == lowFrequency &&
            seen.highFrequency == highFrequency) {
            return;
        }
        JoyConRumbleReportData next = seen;
        next.lowFrequency = lowFrequency;
        next.highFrequency = highFrequency;
        next.active = (lowFrequency || highFrequency) ? 1 : 0;
        next.reserved = 0;
        next.sequence = seen.sequence + 1;
        // SYNC POINT: pairs with the acquire in LoadRumbleReport. On failure
        // `current` holds the word another queue just published; retry on it.
        if (__atomic_compare_exchange_n(&g_latestRumbleWord, &current, PackRumble(next),
                                        false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            break;
        }
    }

    // Push what was just published. The word is the authority; the push is
    // the wake, and selector 3 is the lossless backstop for a missed one.
    if (g_rumbleSinkLock) {
        IOLockLock(g_rumbleSinkLock);
        PushRumbleReportLocked(LoadRumbleReport());
        IOLockUnlock(g_rumbleSinkLock);
    }
}

// ---------------------------------------------------------------------------
// Gamepad HID descriptor: gamepad (ID 1) + NFC vendor (ID 3)
// ---------------------------------------------------------------------------
const uint8_t VirtualGamepadDescriptor[] = {
    0x05, 0x01,        // Usage Page (Generic Desktop Ctrls)
    0x09, 0x05,        // Usage (Game Pad)
    0xA1, 0x01,        // Collection (Application)
    0x85, 0x01,        //   Report ID (1)

    // Buttons (22 bits): the 18 W3C Standard Gamepad slots followed by the
    // four Joy-Con rail buttons (left SL, left SR, right SL, right SR) as
    // buttons 19..22, so games can bind the rails. See JoyConIPCButton.
    0x05, 0x09,        //   Usage Page (Button)
    0x19, 0x01,        //   Usage Minimum (0x01)
    0x29, 0x16,        //   Usage Maximum (0x16)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x95, 0x16,        //   Report Count (22)
    0x75, 0x01,        //   Report Size (1)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    // Padding (10 bits) -> Aligns to uint32_t buttons
    0x95, 0x01,        //   Report Count (1)
    0x75, 0x0A,        //   Report Size (10)
    0x81, 0x03,        //   Input (Const,Var,Abs)

    // Padding (1 byte). D-pad is already exposed as buttons 12..15, so do
    // not also publish a Hat Switch axis. Chrome normalized our neutral hat
    // value (8) against logical max 7 as axis9 = 1.28571.
    0x95, 0x01,        //   Report Count (1)
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x03,        //   Input (Const,Var,Abs)

    // Left & Right Sticks (4 axes: X, Y, Z, Rx) - 16 bit, signed.
    //
    // Chrome's generic macOS HID path indexes Generic Desktop usages directly:
    // X/Y -> axes 0/1 and Z/Rx -> axes 2/3. That is the shape shown by the
    // current working Gamepad Tester captures for the physical right stick.
    0x05, 0x01,        //   Usage Page (Generic Desktop Ctrls)
    0x09, 0x30,        //   Usage (X)
    0x09, 0x31,        //   Usage (Y)
    0x09, 0x32,        //   Usage (Z)
    0x09, 0x33,        //   Usage (Rx)
    0x16, 0x00, 0x80,  //   Logical Minimum (-32768)
    0x26, 0xFF, 0x7F,  //   Logical Maximum (32767)
    0x36, 0x00, 0x80,  //   Physical Minimum (-32768)
    0x46, 0xFF, 0x7F,  //   Physical Maximum (32767)
    0x95, 0x04,        //   Report Count (4)
    0x75, 0x10,        //   Report Size (16)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    // Analog Triggers (Ry, Rz -> L2/R2) - 8 bit.
    0x09, 0x34,        //   Usage (Ry)
    0x09, 0x35,        //   Usage (Rz)
    0x15, 0x00,        //   Logical Minimum (0)
    0x26, 0xFF, 0x00,  //   Logical Maximum (255)
    0x35, 0x00,        //   Physical Minimum (0)
    0x46, 0xFF, 0x00,  //   Physical Maximum (255)
    0x95, 0x02,        //   Report Count (2)
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    0xC0,              // End Collection

    // --- NFC (Vendor Defined - Report ID 3) ---
    0x06, 0x00, 0xFF,  // Usage Page (Vendor Defined 0xFF00)
    0x09, 0x01,        // Usage (0x01)
    0xA1, 0x01,        // Collection (Application)
    0x85, 0x03,        //   Report ID (3)

    // Status (1 byte)
    0x09, 0x02,        //   Usage (0x02)
    0x15, 0x00,        //   Logical Minimum (0)
    0x26, 0xFF, 0x00,  //   Logical Maximum (255)
    0x95, 0x01,        //   Report Count (1)
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    // Tag ID (7 bytes)
    0x09, 0x03,        //   Usage (0x03)
    0x95, 0x07,        //   Report Count (7)
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    // Payload (32 bytes)
    0x09, 0x04,        //   Usage (0x04)
    0x95, 0x20,        //   Report Count (32)
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    0xC0               // End Collection
};

// ---------------------------------------------------------------------------
// DualSense-compatible HID descriptor: Sony-shaped gamepad (ID 1)
// ---------------------------------------------------------------------------
const uint8_t VirtualDualSenseDescriptor[] = {
    0x05, 0x01,        // Usage Page (Generic Desktop Ctrls)
    0x09, 0x05,        // Usage (Game Pad)
    0xA1, 0x01,        // Collection (Application)

    // Input report 1: 64-byte USB-style DualSense state packet.
    0x85, 0x01,        //   Report ID (1)

    // SDL's PS5 HIDAPI parser consumes these bytes as LX, LY, RX, RY, L2,
    // R2. Chrome's macOS DualSense mapper, however, keys off HID usages and
    // expects raw axes[2]=RX, axes[3]=L2, axes[4]=R2, axes[5]=RY. The usage
    // order below satisfies Chrome without changing the SDL-compatible byte
    // order.
    0x09, 0x30,        //   Usage (X)
    0x09, 0x31,        //   Usage (Y)
    0x09, 0x32,        //   Usage (Z)
    0x09, 0x35,        //   Usage (Rz)
    0x09, 0x33,        //   Usage (Rx)
    0x09, 0x34,        //   Usage (Ry)
    0x15, 0x00,        //   Logical Minimum (0)
    0x26, 0xFF, 0x00,  //   Logical Maximum (255)
    0x75, 0x08,        //   Report Size (8)
    0x95, 0x06,        //   Report Count (6)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    // Packet counter (1 byte)
    0x06, 0x00, 0xFF,  //   Usage Page (Vendor Defined 0xFF00)
    0x09, 0x20,        //   Usage (0x20)
    0x95, 0x01,        //   Report Count (1)
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    // D-pad hat in the low nibble of byte 8. Null state allows centered=8.
    0x05, 0x01,        //   Usage Page (Generic Desktop Ctrls)
    0x09, 0x39,        //   Usage (Hat switch)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x07,        //   Logical Maximum (7)
    0x35, 0x00,        //   Physical Minimum (0)
    0x46, 0x3B, 0x01,  //   Physical Maximum (315)
    0x65, 0x14,        //   Unit (English Rotation, Degrees)
    0x75, 0x04,        //   Report Size (4)
    0x95, 0x01,        //   Report Count (1)
    0x81, 0x42,        //   Input (Data,Var,Abs,Null)
    0x65, 0x00,        //   Unit (None)

    // Face buttons in the high nibble of byte 8.
    0x05, 0x09,        //   Usage Page (Button)
    0x19, 0x01,        //   Usage Minimum (1)
    0x29, 0x04,        //   Usage Maximum (4)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x75, 0x01,        //   Report Size (1)
    0x95, 0x04,        //   Report Count (4)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    // Shoulder/menu/stick/PS/touchpad bits in bytes 9 and 10.
    0x19, 0x05,        //   Usage Minimum (5)
    0x29, 0x14,        //   Usage Maximum (20)
    0x95, 0x10,        //   Report Count (16)
    0x75, 0x01,        //   Report Size (1)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    // Remaining bytes: buttons3, packet sequence, sensors, timestamp.
    0x06, 0x00, 0xFF,  //   Usage Page (Vendor Defined 0xFF00)
    0x09, 0x21,        //   Usage (0x21)
    0x15, 0x00,        //   Logical Minimum (0)
    0x26, 0xFF, 0x00,  //   Logical Maximum (255)
    0x95, 0x35,        //   Report Count (53)
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    // Output report 2: SDL/Apple effects. We parse rumble bytes and ignore LED.
    0x85, 0x02,        //   Report ID (2)
    0x09, 0x22,        //   Usage (0x22)
    0x95, 0x2F,        //   Report Count (47)
    0x75, 0x08,        //   Report Size (8)
    0x91, 0x02,        //   Output (Data,Var,Abs)

    // Feature reports used by common DualSense probing paths.
    0x85, 0x05,        //   Report ID (5)
    0x09, 0x25,        //   Usage (0x25)
    0x95, 0x28,        //   Report Count (40)
    0x75, 0x08,        //   Report Size (8)
    0xB1, 0x02,        //   Feature (Data,Var,Abs)

    0x85, 0x09,        //   Report ID (9)
    0x09, 0x23,        //   Usage (0x23)
    0x95, 0x3F,        //   Report Count (63)
    0x75, 0x08,        //   Report Size (8)
    0xB1, 0x02,        //   Feature (Data,Var,Abs)

    0x85, 0x20,        //   Report ID (32)
    0x09, 0x24,        //   Usage (0x24)
    0x95, 0x3F,        //   Report Count (63)
    0x75, 0x08,        //   Report Size (8)
    0xB1, 0x02,        //   Feature (Data,Var,Abs)

    0xC0               // End Collection
};

// ---------------------------------------------------------------------------
// Mouse HID descriptor: mouse (ID 2)
// ---------------------------------------------------------------------------
const uint8_t VirtualMouseDescriptor[] = {
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x02,        // Usage (Mouse)
    0xA1, 0x01,        // Collection (Application)
    0x85, 0x02,        //   Report ID (2)
    0x09, 0x01,        //   Usage (Pointer)
    0xA1, 0x00,        //   Collection (Physical)

    // Mouse Buttons (5)
    0x05, 0x09,        //     Usage Page (Button)
    0x19, 0x01,        //     Usage Minimum (1)
    0x29, 0x05,        //     Usage Maximum (5)
    0x15, 0x00,        //     Logical Minimum (0)
    0x25, 0x01,        //     Logical Maximum (1)
    0x95, 0x05,        //     Report Count (5)
    0x75, 0x01,        //     Report Size (1)
    0x81, 0x02,        //     Input (Data,Var,Abs)

    // Padding (3 bits)
    0x95, 0x01,        //     Report Count (1)
    0x75, 0x03,        //     Report Size (3)
    0x81, 0x03,        //     Input (Const,Var,Abs)

    // Mouse X/Y (16-bit relative)
    0x05, 0x01,        //     Usage Page (Generic Desktop)
    0x09, 0x30,        //     Usage (X)
    0x09, 0x31,        //     Usage (Y)
    0x16, 0x00, 0x80,  //     Logical Minimum (-32768)
    0x26, 0xFF, 0x7F,  //     Logical Maximum (32767)
    0x95, 0x02,        //     Report Count (2)
    0x75, 0x10,        //     Report Size (16)
    0x81, 0x06,        //     Input (Data,Var,Rel)

    // Mouse Wheel
    0x09, 0x38,        //     Usage (Wheel)
    0x15, 0x81,        //     Logical Minimum (-127)
    0x25, 0x7F,        //     Logical Maximum (127)
    0x95, 0x01,        //     Report Count (1)
    0x75, 0x08,        //     Report Size (8)
    0x81, 0x06,        //     Input (Data,Var,Rel)

    0xC0,              //   End Collection
    0xC0               // End Collection
};

// Standard boot-keyboard shape used only for macOS system-navigation
// shortcuts. Keeping it separate from the mouse avoids changing pointer
// classification and lets the daemon emit shortcuts without Accessibility.
const uint8_t VirtualKeyboardDescriptor[] = {
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x06,        // Usage (Keyboard)
    0xA1, 0x01,        // Collection (Application)
    0x85, 0x04,        //   Report ID (4)
    0x05, 0x07,        //   Usage Page (Keyboard)
    0x19, 0xE0,        //   Usage Minimum (Left Control)
    0x29, 0xE7,        //   Usage Maximum (Right GUI)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x75, 0x01,        //   Report Size (1)
    0x95, 0x08,        //   Report Count (8)
    0x81, 0x02,        //   Input (Data,Var,Abs)
    0x75, 0x08,        //   Report Size (8)
    0x95, 0x01,        //   Report Count (1)
    0x81, 0x03,        //   Input (Const,Var,Abs)
    0x05, 0x07,        //   Usage Page (Keyboard)
    0x19, 0x00,        //   Usage Minimum (0)
    0x29, 0xFF,        //   Usage Maximum (255)
    0x15, 0x00,        //   Logical Minimum (0)
    0x26, 0xFF, 0x00,  //   Logical Maximum (255)
    0x75, 0x08,        //   Report Size (8)
    0x95, 0x06,        //   Report Count (6)
    0x81, 0x00,        //   Input (Data,Array,Abs)
    0xC0               // End Collection
};

static bool HasButton(uint32_t buttons, uint32_t mask) {
    return (buttons & mask) != 0;
}

static uint8_t DualSenseAxisByte(int16_t value) {
    int32_t scaled = static_cast<int32_t>(value) + 32768;
    if (scaled < 0) {
        scaled = 0;
    } else if (scaled > 65535) {
        scaled = 65535;
    }
    return static_cast<uint8_t>(scaled >> 8);
}

static uint8_t DualSenseHat(uint32_t buttons) {
    const bool up    = HasButton(buttons, kJoyConIPCButtonDpadUp);
    const bool down  = HasButton(buttons, kJoyConIPCButtonDpadDown);
    const bool left  = HasButton(buttons, kJoyConIPCButtonDpadLeft);
    const bool right = HasButton(buttons, kJoyConIPCButtonDpadRight);

    if ((up && down) || (left && right)) {
        return kDualSenseNeutralHat;
    }
    if (up && right) {
        return 1;
    }
    if (right && down) {
        return 3;
    }
    if (down && left) {
        return 5;
    }
    if (left && up) {
        return 7;
    }
    if (up) {
        return 0;
    }
    if (right) {
        return 2;
    }
    if (down) {
        return 4;
    }
    if (left) {
        return 6;
    }
    return kDualSenseNeutralHat;
}

// Copies min(byteCount, descriptor length) bytes; `copiedCount`, when given,
// receives how many actually landed so a completion can report the truth.
static kern_return_t CopyBytesToDescriptor(IOMemoryDescriptor * report,
                                           const void * bytes,
                                           size_t byteCount,
                                           size_t * copiedCount = nullptr) {
    if (copiedCount) {
        *copiedCount = 0;
    }
    if (!report || !bytes) {
        return kIOReturnBadArgument;
    }

    uint64_t descriptorLength = 0;
    kern_return_t ret = report->GetLength(&descriptorLength);
    if (ret != kIOReturnSuccess) {
        return ret;
    }
    if (descriptorLength == 0) {
        return kIOReturnNoMemory;
    }

    uint64_t copyLength = byteCount;
    if (copyLength > descriptorLength) {
        copyLength = descriptorLength;
    }

    IOMemoryMap * map = nullptr;
    ret = report->CreateMapping(kIOMemoryMapCacheModeDefault, 0, 0, copyLength, 0, &map);
    if (ret != kIOReturnSuccess) {
        return ret;
    }
    if (!map || map->GetAddress() == 0 || map->GetLength() < copyLength) {
        if (map) {
            map->release();
        }
        return kIOReturnNoMemory;
    }

    memcpy((void *)map->GetAddress(), bytes, copyLength);
    map->release();
    if (copiedCount) {
        *copiedCount = static_cast<size_t>(copyLength);
    }
    return kIOReturnSuccess;
}

// ---------------------------------------------------------------------------
// One kernel-backed buffer per fixed-size input report, allocated when the
// device starts and reused for every report (review L1). Each dispatch is then
// one memcpy and one handleReport RPC instead of Create + SetLength +
// handleReport + free.
//
// Safe without a lock because every dispatch* runs on the single user-client
// queue: the Post* handlers are the only callers, they run inside the user
// client's ExternalMethod, and no device calls SetDispatchQueue, so a device's
// own queue only ever sees kernel-initiated setReport/getReport, which never
// touch these buffers. handleReport copies out of the descriptor before it
// returns, so the next report may overwrite the buffer immediately.
// ---------------------------------------------------------------------------
struct ReportBuffer {
    IOBufferMemoryDescriptor * descriptor;
    IOAddressSegment range;
};

static kern_return_t AllocateReportBuffer(ReportBuffer & buffer, size_t length) {
    if (buffer.descriptor) {
        return kIOReturnSuccess;
    }
    IOBufferMemoryDescriptor * md = nullptr;
    kern_return_t ret = IOBufferMemoryDescriptor::Create(kIOMemoryDirectionInOut, length, 0, &md);
    if (ret != kIOReturnSuccess) {
        return ret;
    }
    if (!md) {
        return kIOReturnNoMemory;
    }
    IOAddressSegment range = {};
    ret = md->GetAddressRange(&range);
    if (ret != kIOReturnSuccess || range.address == 0 || range.length < length) {
        md->release();
        return ret == kIOReturnSuccess ? kIOReturnNoMemory : ret;
    }
    ret = md->SetLength(length);
    if (ret != kIOReturnSuccess) {
        md->release();
        return ret;
    }
    range.length = length;
    buffer.descriptor = md;
    buffer.range = range;
    return kIOReturnSuccess;
}

static void ReleaseReportBuffer(ReportBuffer & buffer) {
    if (buffer.descriptor) {
        buffer.descriptor->release();
        buffer.descriptor = nullptr;
    }
    buffer.range = {};
}

static kern_return_t SendInputReport(IOHIDDevice * device,
                                     ReportBuffer & buffer,
                                     const void * bytes,
                                     size_t length) {
    if (!device || !bytes) {
        return kIOReturnBadArgument;
    }
    if (!buffer.descriptor || buffer.range.address == 0 || buffer.range.length < length) {
        // Start_Impl did not run or its allocation failed: this device is not
        // ready to publish, which is the same as having no device.
        return kIOReturnNotReady;
    }
    memcpy((void *)buffer.range.address, bytes, length);
    return device->handleReport(mach_absolute_time(), buffer.descriptor,
                                static_cast<uint32_t>(length), kIOHIDReportTypeInput, 0);
}

static kern_return_t CopyBytesFromDescriptor(IOMemoryDescriptor * report,
                                             void * bytes,
                                             size_t byteCapacity,
                                             size_t * copiedCount) {
    if (!report || !bytes || !copiedCount) {
        return kIOReturnBadArgument;
    }

    *copiedCount = 0;

    uint64_t descriptorLength = 0;
    kern_return_t ret = report->GetLength(&descriptorLength);
    if (ret != kIOReturnSuccess) {
        return ret;
    }
    if (descriptorLength == 0) {
        return kIOReturnBadArgument;
    }

    uint64_t copyLength = byteCapacity;
    if (copyLength > descriptorLength) {
        copyLength = descriptorLength;
    }

    IOMemoryMap * map = nullptr;
    ret = report->CreateMapping(kIOMemoryMapCacheModeDefault, 0, 0, copyLength, 0, &map);
    if (ret != kIOReturnSuccess) {
        return ret;
    }
    if (!map || map->GetAddress() == 0 || map->GetLength() < copyLength) {
        if (map) {
            map->release();
        }
        return kIOReturnNoMemory;
    }

    memcpy(bytes, (const void *)map->GetAddress(), copyLength);
    *copiedCount = static_cast<size_t>(copyLength);
    map->release();
    return kIOReturnSuccess;
}

// ===========================================================================
// VirtualJoyConDriver — root service matching on IOUserResources
// ===========================================================================

bool VirtualJoyConDriver::init() {
    if (!super::init()) {
        return false;
    }
    // One lock for the process. A second root instance (never expected) keeps
    // the first lock and frees its own.
    IOLock * lock = IOLockAlloc();
    if (lock) {
        IOLock * expected = nullptr;
        if (!__atomic_compare_exchange_n(&g_rumbleSinkLock, &expected, lock,
                                         false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            IOLockFree(lock);
        }
    } else {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConDriver: no rumble sink lock; rumble push disabled");
    }
    return true;
}

void VirtualJoyConDriver::free() {
    super::free();
}

kern_return_t VirtualJoyConDriver::Start_Impl(IOService * provider) {
    os_log(OS_LOG_DEFAULT, "VirtualJoyConDriver::Start enter");

    // SUPERDISPATCH bypasses the IIG RPC table so the call resolves to the
    // actual base-class Start instead of looping back through our own
    // override. Without it we got EXC_BAD_ACCESS / SIGBUS from stack
    // overflow — the dext crashed before RegisterService ran. Karabiner's
    // IMPL(...) macro expands to the same SUPERDISPATCH pattern.
    kern_return_t ret = Start(provider, SUPERDISPATCH);
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConDriver::super::Start failed 0x%x", ret);
        return ret;
    }

    ret = RegisterService();
    os_log(OS_LOG_DEFAULT, "VirtualJoyConDriver::RegisterService returned 0x%x", ret);
    if (ret != kIOReturnSuccess) {
        return ret;
    }
    os_log(OS_LOG_DEFAULT, "VirtualJoyConDriver::Start success, waiting for UserClient");
    return kIOReturnSuccess;
}

kern_return_t VirtualJoyConDriver::Stop_Impl(IOService * provider) {
    os_log(OS_LOG_DEFAULT, "VirtualJoyConDriver::Stop");
    return Stop(provider, SUPERDISPATCH);
}

kern_return_t VirtualJoyConDriver::NewUserClient_Impl(uint32_t type, IOUserClient ** userClient) {
    if (!userClient) {
        return kIOReturnBadArgument;
    }

    // The Info.plist defines a UserClientProperties child personality with
    // IOUserClass=VirtualJoyConUserClient; Create() looks that up and
    // instantiates the right class on our behalf.
    IOService * service = nullptr;
    kern_return_t ret = Create(this, "UserClientProperties", &service);
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConDriver::Create UserClient failed 0x%x", ret);
        return ret;
    }

    VirtualJoyConUserClient * client = OSDynamicCast(VirtualJoyConUserClient, service);
    if (!client) {
        if (service) {
            service->release();
        }
        return kIOReturnUnsupported;
    }

    client->setInitialSDLOnlyMode(type == kJoyConIPCClientTypeSDLOnly);
    *userClient = client;
    return kIOReturnSuccess;
}

// ===========================================================================
// VirtualJoyConGamepadDevice — the gamepad HID device published to the system
// ===========================================================================

struct VirtualJoyConGamepadDevice_IVars {
    ReportBuffer gamepadBuffer;   // sizeof(JoyConHIDGamepadReport)
    ReportBuffer nfcBuffer;       // sizeof(JoyConHIDNFCReport)
};

bool VirtualJoyConGamepadDevice::init() {
    if (!super::init()) {
        return false;
    }
    ivars = IONewZero(VirtualJoyConGamepadDevice_IVars, 1);
    return ivars != nullptr;
}

static void releaseGamepadBuffers(VirtualJoyConGamepadDevice_IVars * ivars) {
    if (!ivars) {
        return;
    }
    ReleaseReportBuffer(ivars->gamepadBuffer);
    ReleaseReportBuffer(ivars->nfcBuffer);
}

void VirtualJoyConGamepadDevice::free() {
    releaseGamepadBuffers(ivars);
    IOSafeDeleteNULL(ivars, VirtualJoyConGamepadDevice_IVars, 1);
    super::free();
}

kern_return_t VirtualJoyConGamepadDevice::Start_Impl(IOService * provider) {
    os_log(OS_LOG_DEFAULT, "VirtualJoyConGamepadDevice::Start");
    if (!ivars) {
        return kIOReturnNoMemory;
    }

    kern_return_t ret = AllocateReportBuffer(ivars->gamepadBuffer, sizeof(JoyConHIDGamepadReport));
    if (ret == kIOReturnSuccess) {
        ret = AllocateReportBuffer(ivars->nfcBuffer, sizeof(JoyConHIDNFCReport));
    }
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConGamepadDevice: report buffer allocation failed 0x%x", ret);
        releaseGamepadBuffers(ivars);
        return ret;
    }

    ret = Start(provider, SUPERDISPATCH);
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConGamepadDevice::super::Start failed 0x%x", ret);
        releaseGamepadBuffers(ivars);
        return ret;
    }

    // Publish as an HID device. AppleUserHIDDevice (the kernel half) calls
    // into our newDeviceDescription() / newReportDescriptor() from here, so
    // by the time RegisterService returns we have a live /dev/input entry.
    ret = RegisterService();
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConGamepadDevice::RegisterService failed 0x%x", ret);
        return ret;
    }

    os_log(OS_LOG_DEFAULT, "VirtualJoyConGamepadDevice ready");
    return kIOReturnSuccess;
}

kern_return_t VirtualJoyConGamepadDevice::Stop_Impl(IOService * provider) {
    os_log(OS_LOG_DEFAULT, "VirtualJoyConGamepadDevice::Stop");
    releaseGamepadBuffers(ivars);
    return Stop(provider, SUPERDISPATCH);
}

OSData * VirtualJoyConGamepadDevice::newReportDescriptor() {
    return OSData::withBytes(VirtualGamepadDescriptor, sizeof(VirtualGamepadDescriptor));
}

OSDictionary * VirtualJoyConGamepadDevice::newDeviceDescription() {
    OSDictionary * description = OSDictionary::withCapacity(10);
    if (!description) {
        return nullptr;
    }

    OSNumber * vendor       = OSNumber::withNumber(static_cast<uint32_t>(0x057E), 32); // Nintendo
    OSNumber * product      = OSNumber::withNumber(static_cast<uint32_t>(0x2066), 32); // Joy-Con 2 pair (custom)
    OSNumber * version      = OSNumber::withNumber(static_cast<uint32_t>(1), 32);
    OSNumber * location     = OSNumber::withNumber(kVirtualLocationGamepad, 32);
    OSString * transport    = OSString::withCString("Virtual");
    OSString * manufacturer = OSString::withCString("JoyCon2Mac");
    OSString * productName  = OSString::withCString("Joy-Con 2 Gamepad (Virtual)");
    OSString * serial       = OSString::withCString("JoyCon2Mac-Gamepad-01");

    if (vendor)       { description->setObject(kIOHIDVendorIDKey,       vendor);       vendor->release(); }
    if (product)      { description->setObject(kIOHIDProductIDKey,      product);      product->release(); }
    if (version)      { description->setObject(kIOHIDVersionNumberKey,  version);      version->release(); }
    if (location)     { description->setObject(kIOHIDLocationIDKey,     location);     location->release(); }
    if (transport)    { description->setObject(kIOHIDTransportKey,      transport);    transport->release(); }
    if (manufacturer) { description->setObject(kIOHIDManufacturerKey,   manufacturer); manufacturer->release(); }
    if (productName)  { description->setObject(kIOHIDProductKey,        productName);  productName->release(); }
    if (serial)       { description->setObject(kIOHIDSerialNumberKey,   serial);       serial->release(); }

    return description;
}

kern_return_t VirtualJoyConGamepadDevice::setReport(IOMemoryDescriptor * report, IOHIDReportType reportType, IOOptionBits options, uint32_t completionTimeout, OSAction * action) {
    return kIOReturnUnsupported;
}

kern_return_t VirtualJoyConGamepadDevice::getReport(IOMemoryDescriptor * report, IOHIDReportType reportType, IOOptionBits options, uint32_t completionTimeout, OSAction * action) {
    return kIOReturnUnsupported;
}

kern_return_t VirtualJoyConGamepadDevice::dispatchGamepadReport(JoyConReportData reportData) {
    JoyConHIDGamepadReport report = {};
    report.reportId = 1;
    report.buttons  = reportData.buttons & kJoyConIPCButtonMask; // 22 bits
    report.padding  = 0;
    report.x        = reportData.stickLX;
    report.y        = reportData.stickLY;
    report.z        = reportData.stickRX;
    report.rx       = reportData.stickRY;
    report.ry       = reportData.triggerL;
    report.rz       = reportData.triggerR;

    if (!ivars) {
        return kIOReturnNotReady;
    }
    return SendInputReport(this, ivars->gamepadBuffer, &report, sizeof(report));
}

kern_return_t VirtualJoyConGamepadDevice::dispatchNFCReport(JoyConNFCReportData reportData) {
    JoyConHIDNFCReport report = {};
    report.reportId = 3;
    report.status   = reportData.status;
    memcpy(report.tagId,   reportData.tagId,   7);
    memcpy(report.payload, reportData.payload, 32);

    if (!ivars) {
        return kIOReturnNotReady;
    }
    return SendInputReport(this, ivars->nfcBuffer, &report, sizeof(report));
}

// ===========================================================================
// VirtualJoyConDualSenseDevice — Sony-shaped gamepad for SDL/GameController
// ===========================================================================

struct VirtualJoyConDualSenseDevice_IVars {
    ReportBuffer inputBuffer;     // sizeof(DualSenseUSBInputReport)
    // Per device, not per process: two devices must not share a counter
    // (review L2). Only touched on the user-client queue, like the buffer.
    uint8_t  reportCounter;
    uint32_t packetSequence;
};

bool VirtualJoyConDualSenseDevice::init() {
    if (!super::init()) {
        return false;
    }
    ivars = IONewZero(VirtualJoyConDualSenseDevice_IVars, 1);
    return ivars != nullptr;
}

void VirtualJoyConDualSenseDevice::free() {
    if (ivars) {
        ReleaseReportBuffer(ivars->inputBuffer);
    }
    IOSafeDeleteNULL(ivars, VirtualJoyConDualSenseDevice_IVars, 1);
    super::free();
}

kern_return_t VirtualJoyConDualSenseDevice::Start_Impl(IOService * provider) {
    os_log(OS_LOG_DEFAULT, "VirtualJoyConDualSenseDevice::Start");
    if (!ivars) {
        return kIOReturnNoMemory;
    }

    kern_return_t ret = AllocateReportBuffer(ivars->inputBuffer, sizeof(DualSenseUSBInputReport));
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConDualSenseDevice: report buffer allocation failed 0x%x", ret);
        return ret;
    }

    ret = Start(provider, SUPERDISPATCH);
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConDualSenseDevice::super::Start failed 0x%x", ret);
        ReleaseReportBuffer(ivars->inputBuffer);
        return ret;
    }

    ret = RegisterService();
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConDualSenseDevice::RegisterService failed 0x%x", ret);
        return ret;
    }

    os_log(OS_LOG_DEFAULT, "VirtualJoyConDualSenseDevice ready");
    return kIOReturnSuccess;
}

kern_return_t VirtualJoyConDualSenseDevice::Stop_Impl(IOService * provider) {
    os_log(OS_LOG_DEFAULT, "VirtualJoyConDualSenseDevice::Stop");
    if (ivars) {
        ReleaseReportBuffer(ivars->inputBuffer);
    }
    return Stop(provider, SUPERDISPATCH);
}

OSData * VirtualJoyConDualSenseDevice::newReportDescriptor() {
    return OSData::withBytes(VirtualDualSenseDescriptor, sizeof(VirtualDualSenseDescriptor));
}

OSDictionary * VirtualJoyConDualSenseDevice::newDeviceDescription() {
    OSDictionary * description = OSDictionary::withCapacity(10);
    if (!description) {
        return nullptr;
    }

    OSNumber * vendor       = OSNumber::withNumber(static_cast<uint32_t>(0x054C), 32); // Sony
    OSNumber * product      = OSNumber::withNumber(static_cast<uint32_t>(0x0CE6), 32); // DualSense
    OSNumber * version      = OSNumber::withNumber(static_cast<uint32_t>(0x0100), 32);
    OSNumber * location     = OSNumber::withNumber(kVirtualLocationDualSense, 32);
    OSString * transport    = OSString::withCString("USB");
    OSString * manufacturer = OSString::withCString("Sony Interactive Entertainment");
    OSString * productName  = OSString::withCString("DualSense Wireless Controller");
    OSString * serial       = OSString::withCString("66:55:44:33:22:11");

    if (vendor)       { description->setObject(kIOHIDVendorIDKey,       vendor);       vendor->release(); }
    if (product)      { description->setObject(kIOHIDProductIDKey,      product);      product->release(); }
    if (version)      { description->setObject(kIOHIDVersionNumberKey,  version);      version->release(); }
    if (location)     { description->setObject(kIOHIDLocationIDKey,     location);     location->release(); }
    if (transport)    { description->setObject(kIOHIDTransportKey,      transport);    transport->release(); }
    if (manufacturer) { description->setObject(kIOHIDManufacturerKey,   manufacturer); manufacturer->release(); }
    if (productName)  { description->setObject(kIOHIDProductKey,        productName);  productName->release(); }
    if (serial)       { description->setObject(kIOHIDSerialNumberKey,   serial);       serial->release(); }

    return description;
}

kern_return_t VirtualJoyConDualSenseDevice::setReport(IOMemoryDescriptor * report, IOHIDReportType reportType, IOOptionBits options, uint32_t completionTimeout, OSAction * action) {
    (void)completionTimeout;

    // A request that is accepted (kIOReturnSuccess) must be finished with
    // CompleteReport(). Returning success without it leaves the caller
    // waiting until the kernel's completion timeout expires, on every
    // rumble or LED update a game sends.
    if (reportType != kIOHIDReportTypeOutput) {
        return kIOReturnUnsupported;
    }

    uint8_t data[64] = {};
    size_t dataLength = 0;
    kern_return_t ret = CopyBytesFromDescriptor(report, data, sizeof(data), &dataLength);
    if (ret != kIOReturnSuccess) {
        return ret;
    }

    // The HID stack names the report in the low byte of `options`; that is
    // the primary signal (review U1). Whether the buffer also carries the ID
    // byte in front is decided by its length: 48 is ID + the 47-byte payload,
    // 47 is the bare payload. Only an odd length falls back to looking at
    // data[0], which is ambiguous because the first payload byte, flags0, is
    // 0x02 for exactly the haptics-only request SDL sends.
    size_t effectsOffset = 0;
    uint8_t reportId = static_cast<uint8_t>(options & 0xFF);
    if (reportId != 0) {
        if (dataLength == kDualSenseOutputReportPayloadSize + 1) {
            effectsOffset = 1;
        } else if (dataLength != kDualSenseOutputReportPayloadSize &&
                   dataLength > 0 && data[0] == reportId) {
            effectsOffset = 1;
        }
    } else if (dataLength > 0 && data[0] == kDualSenseOutputReportId) {
        reportId = data[0];
        effectsOffset = 1;
    } else {
        reportId = kDualSenseOutputReportId;
    }

    if (reportId != kDualSenseOutputReportId) {
        CompleteReport(action, kIOReturnSuccess, static_cast<uint32_t>(dataLength));
        return kIOReturnSuccess;
    }

    if (dataLength < effectsOffset + 4) {
        return kIOReturnBadArgument;
    }

    const uint8_t highFrequency = data[effectsOffset + 2];
    const uint8_t lowFrequency  = data[effectsOffset + 3];
    PublishRumbleReport(lowFrequency, highFrequency, false);
    CompleteReport(action, kIOReturnSuccess, static_cast<uint32_t>(dataLength));
    return kIOReturnSuccess;
}

kern_return_t VirtualJoyConDualSenseDevice::getReport(IOMemoryDescriptor * report, IOHIDReportType reportType, IOOptionBits options, uint32_t completionTimeout, OSAction * action) {
    (void)completionTimeout;

    if (reportType != kIOHIDReportTypeFeature) {
        return kIOReturnUnsupported;
    }

    uint8_t feature[64] = {};
    uint8_t reportId = static_cast<uint8_t>(options & 0xFF);
    if (reportId == 0) {
        reportId = kDualSenseSerialFeatureReportId;
    }

    size_t featureLength = sizeof(feature);
    feature[0] = reportId;
    if (reportId == kDualSenseCalibrationFeatureReportId) {
        // What the sensors read at a known speed and at 1 G. The daemon sends
        // values without an offset, so this only states the units: 16 counts
        // per deg/s and 8192 per G.
        static const int16_t kCalibration[] = {
            0, 0, 0,                                    // gyro offsets
            8640, -8640, 8640, -8640, 8640, -8640,      // pitch, yaw, roll at +/- the speed
            540, 540,                                   // the speed in deg/s
            8192, -8192, 8192, -8192, 8192, -8192       // X, Y, Z at +/-1 G
        };
        static_assert(sizeof(kCalibration) == 34, "Calibration layout of the DualSense");
        memcpy(&feature[1], kCalibration, sizeof(kCalibration));
        featureLength = 41;
    } else if (reportId == kDualSenseSerialFeatureReportId) {
        feature[1] = 0x11;
        feature[2] = 0x22;
        feature[3] = 0x33;
        feature[4] = 0x44;
        feature[5] = 0x55;
        feature[6] = 0x66;
    } else if (reportId == kDualSenseFirmwareFeatureReportId) {
        feature[44] = 0x24;
        feature[45] = 0x02;
    }

    // Report what landed, not what was offered: a caller with a short
    // descriptor gets a truncated feature and must be told so (review U2).
    size_t copied = 0;
    kern_return_t ret = CopyBytesToDescriptor(report, feature, featureLength, &copied);
    if (ret == kIOReturnSuccess) {
        CompleteReport(action, kIOReturnSuccess, static_cast<uint32_t>(copied));
    }
    return ret;
}

kern_return_t VirtualJoyConDualSenseDevice::dispatchDualSenseReport(JoyConReportData reportData, JoyConMotionReportData motion) {
    if (!ivars) {
        return kIOReturnNotReady;
    }

    const uint32_t buttons = reportData.buttons;

    DualSenseUSBInputReport report = {};
    report.reportId      = kDualSenseInputReportId;
    report.leftX         = DualSenseAxisByte(reportData.stickLX);
    report.leftY         = DualSenseAxisByte(reportData.stickLY);
    report.rightX        = DualSenseAxisByte(reportData.stickRX);
    report.rightY        = DualSenseAxisByte(reportData.stickRY);
    report.leftTrigger   = HasButton(buttons, kJoyConIPCButtonL2Digital) ? 0xFF : 0x00;
    report.rightTrigger  = HasButton(buttons, kJoyConIPCButtonR2Digital) ? 0xFF : 0x00;
    report.counter       = ivars->reportCounter++;
    report.buttonsHat0   = DualSenseHat(buttons);

    if (HasButton(buttons, kJoyConIPCButtonWest)) {
        report.buttonsHat0 |= 0x10; // Square
    }
    if (HasButton(buttons, kJoyConIPCButtonSouth)) {
        report.buttonsHat0 |= 0x20; // Cross
    }
    if (HasButton(buttons, kJoyConIPCButtonEast)) {
        report.buttonsHat0 |= 0x40; // Circle
    }
    if (HasButton(buttons, kJoyConIPCButtonNorth)) {
        report.buttonsHat0 |= 0x80; // Triangle
    }

    if (HasButton(buttons, kJoyConIPCButtonL1)) {
        report.buttons1 |= 0x01;
    }
    if (HasButton(buttons, kJoyConIPCButtonR1)) {
        report.buttons1 |= 0x02;
    }
    if (HasButton(buttons, kJoyConIPCButtonL2Digital)) {
        report.buttons1 |= 0x04;
    }
    if (HasButton(buttons, kJoyConIPCButtonR2Digital)) {
        report.buttons1 |= 0x08;
    }
    if (HasButton(buttons, kJoyConIPCButtonBack)) {
        report.buttons1 |= 0x10;
    }
    if (HasButton(buttons, kJoyConIPCButtonStart)) {
        report.buttons1 |= 0x20;
    }
    if (HasButton(buttons, kJoyConIPCButtonL3)) {
        report.buttons1 |= 0x40;
    }
    if (HasButton(buttons, kJoyConIPCButtonR3)) {
        report.buttons1 |= 0x80;
    }

    if (HasButton(buttons, kJoyConIPCButtonGuide)) {
        report.buttons2 |= 0x01;
    }
    if (HasButton(buttons, kJoyConIPCButtonCapture)) {
        report.buttons2 |= 0x02;
    }

    report.gyroX  = motion.gyro[0];
    report.gyroY  = motion.gyro[1];
    report.gyroZ  = motion.gyro[2];
    report.accelX = motion.accel[0];
    report.accelY = motion.accel[1];
    report.accelZ = motion.accel[2];
    report.sensorTimestamp = motion.timestamp * 3;   // counts thirds of a microsecond
    report.touch1Contact = kDualSenseTouchInactive;
    report.touch2Contact = kDualSenseTouchInactive;
    report.status        = kDualSenseBatteryFull;

    memcpy(report.packetSequence, &ivars->packetSequence, sizeof(report.packetSequence));
    ivars->packetSequence++;

    return SendInputReport(this, ivars->inputBuffer, &report, sizeof(report));
}

// ===========================================================================
// VirtualJoyConMouseDevice — the mouse HID device published to the system
// ===========================================================================

struct VirtualJoyConMouseDevice_IVars {
    ReportBuffer inputBuffer;     // sizeof(JoyConHIDMouseReport)
};

bool VirtualJoyConMouseDevice::init() {
    if (!super::init()) {
        return false;
    }
    ivars = IONewZero(VirtualJoyConMouseDevice_IVars, 1);
    return ivars != nullptr;
}

void VirtualJoyConMouseDevice::free() {
    if (ivars) {
        ReleaseReportBuffer(ivars->inputBuffer);
    }
    IOSafeDeleteNULL(ivars, VirtualJoyConMouseDevice_IVars, 1);
    super::free();
}

kern_return_t VirtualJoyConMouseDevice::Start_Impl(IOService * provider) {
    os_log(OS_LOG_DEFAULT, "VirtualJoyConMouseDevice::Start");
    if (!ivars) {
        return kIOReturnNoMemory;
    }

    kern_return_t ret = AllocateReportBuffer(ivars->inputBuffer, sizeof(JoyConHIDMouseReport));
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConMouseDevice: report buffer allocation failed 0x%x", ret);
        return ret;
    }

    ret = Start(provider, SUPERDISPATCH);
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConMouseDevice::super::Start failed 0x%x", ret);
        ReleaseReportBuffer(ivars->inputBuffer);
        return ret;
    }

    ret = RegisterService();
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConMouseDevice::RegisterService failed 0x%x", ret);
        return ret;
    }

    os_log(OS_LOG_DEFAULT, "VirtualJoyConMouseDevice ready");
    return kIOReturnSuccess;
}

kern_return_t VirtualJoyConMouseDevice::Stop_Impl(IOService * provider) {
    os_log(OS_LOG_DEFAULT, "VirtualJoyConMouseDevice::Stop");
    if (ivars) {
        ReleaseReportBuffer(ivars->inputBuffer);
    }
    return Stop(provider, SUPERDISPATCH);
}

OSData * VirtualJoyConMouseDevice::newReportDescriptor() {
    return OSData::withBytes(VirtualMouseDescriptor, sizeof(VirtualMouseDescriptor));
}

OSDictionary * VirtualJoyConMouseDevice::newDeviceDescription() {
    OSDictionary * description = OSDictionary::withCapacity(10);
    if (!description) {
        return nullptr;
    }

    OSNumber * vendor       = OSNumber::withNumber(static_cast<uint32_t>(0x057E), 32);
    OSNumber * product      = OSNumber::withNumber(static_cast<uint32_t>(0x2067), 32);
    OSNumber * version      = OSNumber::withNumber(static_cast<uint32_t>(1), 32);
    OSNumber * location     = OSNumber::withNumber(kVirtualLocationMouse, 32);
    OSString * transport    = OSString::withCString("Bluetooth");
    OSString * manufacturer = OSString::withCString("JoyCon2Mac");
    OSString * productName  = OSString::withCString("JoyCon2Mac Bluetooth Mouse");
    OSString * serial       = OSString::withCString("JoyCon2Mac-Mouse-01");

    if (vendor)       { description->setObject(kIOHIDVendorIDKey,       vendor);       vendor->release(); }
    if (product)      { description->setObject(kIOHIDProductIDKey,      product);      product->release(); }
    if (version)      { description->setObject(kIOHIDVersionNumberKey,  version);      version->release(); }
    if (location)     { description->setObject(kIOHIDLocationIDKey,     location);     location->release(); }
    if (transport)    { description->setObject(kIOHIDTransportKey,      transport);    transport->release(); }
    if (manufacturer) { description->setObject(kIOHIDManufacturerKey,   manufacturer); manufacturer->release(); }
    if (productName)  { description->setObject(kIOHIDProductKey,        productName);  productName->release(); }
    if (serial)       { description->setObject(kIOHIDSerialNumberKey,   serial);       serial->release(); }

    return description;
}

kern_return_t VirtualJoyConMouseDevice::setReport(IOMemoryDescriptor * report, IOHIDReportType reportType, IOOptionBits options, uint32_t completionTimeout, OSAction * action) {
    return kIOReturnUnsupported;
}

kern_return_t VirtualJoyConMouseDevice::getReport(IOMemoryDescriptor * report, IOHIDReportType reportType, IOOptionBits options, uint32_t completionTimeout, OSAction * action) {
    return kIOReturnUnsupported;
}

kern_return_t VirtualJoyConMouseDevice::dispatchMouseReport(JoyConMouseReportData reportData) {
    JoyConHIDMouseReport report = {};
    report.reportId = 2;
    report.buttons  = reportData.buttons;
    report.x        = reportData.deltaX;
    report.y        = reportData.deltaY;
    report.wheel    = reportData.scroll;

    if (!ivars) {
        return kIOReturnNotReady;
    }
    return SendInputReport(this, ivars->inputBuffer, &report, sizeof(report));
}

// ===========================================================================
// VirtualJoyConKeyboardDevice - system-navigation shortcut HID
// ===========================================================================

struct VirtualJoyConKeyboardDevice_IVars {
    ReportBuffer inputBuffer;     // sizeof(JoyConHIDKeyboardReport)
};

bool VirtualJoyConKeyboardDevice::init() {
    if (!super::init()) {
        return false;
    }
    ivars = IONewZero(VirtualJoyConKeyboardDevice_IVars, 1);
    return ivars != nullptr;
}

void VirtualJoyConKeyboardDevice::free() {
    if (ivars) {
        ReleaseReportBuffer(ivars->inputBuffer);
    }
    IOSafeDeleteNULL(ivars, VirtualJoyConKeyboardDevice_IVars, 1);
    super::free();
}

kern_return_t VirtualJoyConKeyboardDevice::Start_Impl(IOService * provider) {
    if (!ivars) {
        return kIOReturnNoMemory;
    }
    kern_return_t ret = AllocateReportBuffer(ivars->inputBuffer, sizeof(JoyConHIDKeyboardReport));
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConKeyboardDevice: report buffer allocation failed 0x%x", ret);
        return ret;
    }
    ret = Start(provider, SUPERDISPATCH);
    if (ret != kIOReturnSuccess) {
        ReleaseReportBuffer(ivars->inputBuffer);
        return ret;
    }
    return RegisterService();
}

kern_return_t VirtualJoyConKeyboardDevice::Stop_Impl(IOService * provider) {
    if (ivars) {
        ReleaseReportBuffer(ivars->inputBuffer);
    }
    return Stop(provider, SUPERDISPATCH);
}

OSData * VirtualJoyConKeyboardDevice::newReportDescriptor() {
    return OSData::withBytes(VirtualKeyboardDescriptor, sizeof(VirtualKeyboardDescriptor));
}

OSDictionary * VirtualJoyConKeyboardDevice::newDeviceDescription() {
    OSDictionary * description = OSDictionary::withCapacity(10);
    if (!description) return nullptr;

    OSNumber * vendor       = OSNumber::withNumber(static_cast<uint32_t>(0x057E), 32);
    OSNumber * product      = OSNumber::withNumber(static_cast<uint32_t>(0x2068), 32);
    OSNumber * version      = OSNumber::withNumber(static_cast<uint32_t>(1), 32);
    OSNumber * location     = OSNumber::withNumber(kVirtualLocationKeyboard, 32);
    OSString * transport    = OSString::withCString("Virtual");
    OSString * manufacturer = OSString::withCString("JoyCon2Mac");
    OSString * productName  = OSString::withCString("JoyCon2Mac Gesture Keyboard");
    OSString * serial       = OSString::withCString("JoyCon2Mac-Keyboard-01");

    if (vendor)       { description->setObject(kIOHIDVendorIDKey,       vendor);       vendor->release(); }
    if (product)      { description->setObject(kIOHIDProductIDKey,      product);      product->release(); }
    if (version)      { description->setObject(kIOHIDVersionNumberKey,  version);      version->release(); }
    if (location)     { description->setObject(kIOHIDLocationIDKey,     location);     location->release(); }
    if (transport)    { description->setObject(kIOHIDTransportKey,      transport);    transport->release(); }
    if (manufacturer) { description->setObject(kIOHIDManufacturerKey,   manufacturer); manufacturer->release(); }
    if (productName)  { description->setObject(kIOHIDProductKey,        productName);  productName->release(); }
    if (serial)       { description->setObject(kIOHIDSerialNumberKey,   serial);       serial->release(); }
    return description;
}

kern_return_t VirtualJoyConKeyboardDevice::setReport(IOMemoryDescriptor *, IOHIDReportType, IOOptionBits, uint32_t, OSAction *) {
    return kIOReturnUnsupported;
}

kern_return_t VirtualJoyConKeyboardDevice::getReport(IOMemoryDescriptor *, IOHIDReportType, IOOptionBits, uint32_t, OSAction *) {
    return kIOReturnUnsupported;
}

kern_return_t VirtualJoyConKeyboardDevice::dispatchKeyboardReport(JoyConKeyboardReportData reportData) {
    JoyConHIDKeyboardReport report = {};
    report.reportId = 4;
    report.modifiers = reportData.modifiers;
    report.reserved = reportData.reserved;
    memcpy(report.keys, reportData.keys, sizeof(report.keys));

    if (!ivars) {
        return kIOReturnNotReady;
    }
    return SendInputReport(this, ivars->inputBuffer, &report, sizeof(report));
}

// ===========================================================================
// VirtualJoyConUserClient — bridges the daemon to the HID device
// ===========================================================================
//
// Owns the generic gamepad, DualSense, and mouse HID children while the daemon
// is connected. Keep this close to Karabiner's lifecycle: Create(), retain via
// ivars, release on user-client teardown. The split devices are important
// because Apple's GameController stack classified the old composite device as
// GCMouse only.

struct VirtualJoyConUserClient_IVars {
    VirtualJoyConGamepadDevice * gamepadDevice;
    VirtualJoyConDualSenseDevice * dualSenseDevice;
    VirtualJoyConMouseDevice * mouseDevice;
    VirtualJoyConKeyboardDevice * keyboardDevice;
    bool sdlOnlyMode;
    // Set while this client holds the single client slot (review L2).
    bool holdsClientSlot;
    // The daemon's selector 8 completion, +1 retained. Written on the user
    // client queue, read under g_rumbleSinkLock from PushRumbleReportLocked.
    OSAction * rumbleAction;
    // The DualSense report holds both, but they arrive separately: buttons
    // only when they change, motion all the time.
    JoyConReportData gamepadReport;
    JoyConMotionReportData motionReport;
};

// Caller holds g_rumbleSinkLock. Delivers one scalar: the packed 8-byte
// JoyConRumbleReportData, which the daemon unpacks on its side.
static void PushRumbleReportLocked(const JoyConRumbleReportData & report) {
    VirtualJoyConUserClient * client = g_rumbleSinkClient;
    if (!client || !client->ivars || !client->ivars->rumbleAction) {
        return;
    }
    IOUserClientAsyncArgumentsArray asyncData = {};
    asyncData[0] = PackRumble(report);
    client->AsyncCompletion(client->ivars->rumbleAction, kIOReturnSuccess, asyncData, 1);
}

// Installs `action` as this client's rumble sink (+1 retain taken here) and
// makes the client the process-wide push target. Replaces a previous action.
// Runs on the user-client queue, inside ExternalMethod.
static kern_return_t attachRumbleAction(VirtualJoyConUserClient * self, OSAction * action) {
    if (!self || !self->ivars || !action) {
        return kIOReturnBadArgument;
    }
    if (!g_rumbleSinkLock) {
        return kIOReturnNotReady;   // no lock: push disabled, backstop poll remains
    }
    action->retain();
    IOLockLock(g_rumbleSinkLock);
    OSAction * previous = self->ivars->rumbleAction;
    self->ivars->rumbleAction = action;
    g_rumbleSinkClient = self;
    // Hand the subscriber the current value at once, so a daemon that
    // reconnects after a missed change does not wait for the next one.
    PushRumbleReportLocked(LoadRumbleReport());
    IOLockUnlock(g_rumbleSinkLock);
    if (previous) {
        previous->release();
    }
    return kIOReturnSuccess;
}

// Removes this client as the push target and drops its action. Safe to call
// more than once and without an action. Must run before the client is freed.
static void detachRumbleAction(VirtualJoyConUserClient * self) {
    if (!self || !self->ivars) {
        return;
    }
    OSAction * previous = nullptr;
    if (g_rumbleSinkLock) {
        IOLockLock(g_rumbleSinkLock);
        if (g_rumbleSinkClient == self) {
            g_rumbleSinkClient = nullptr;
        }
        previous = self->ivars->rumbleAction;
        self->ivars->rumbleAction = nullptr;
        IOLockUnlock(g_rumbleSinkLock);
    } else {
        previous = self->ivars->rumbleAction;
        self->ivars->rumbleAction = nullptr;
    }
    if (previous) {
        previous->release();
    }
}

static void releaseClientSlotIfHeld(VirtualJoyConUserClient * self) {
    if (self && self->ivars && self->ivars->holdsClientSlot) {
        self->ivars->holdsClientSlot = false;
        ReleaseClientSlot();
    }
}

static kern_return_t ensureGamepadDevice(VirtualJoyConUserClient * self);
static kern_return_t ensureDualSenseDevice(VirtualJoyConUserClient * self);
static kern_return_t ensureMouseDevice(VirtualJoyConUserClient * self);
static kern_return_t ensureKeyboardDevice(VirtualJoyConUserClient * self);
static kern_return_t ensureAllHIDDevices(VirtualJoyConUserClient * self);

template <typename Device>
static void terminateAndReleaseDevice(Device *& device) {
    if (!device) {
        return;
    }

    device->Terminate(0);
    device->release();
    device = nullptr;
}

static void releaseGamepadDevice(VirtualJoyConUserClient * self) {
    if (self && self->ivars && self->ivars->gamepadDevice) {
        terminateAndReleaseDevice(self->ivars->gamepadDevice);
    }
}

static void releaseDualSenseDevice(VirtualJoyConUserClient * self) {
    if (self && self->ivars && self->ivars->dualSenseDevice) {
        terminateAndReleaseDevice(self->ivars->dualSenseDevice);
    }
}

static void releaseMouseDevice(VirtualJoyConUserClient * self) {
    if (self && self->ivars && self->ivars->mouseDevice) {
        terminateAndReleaseDevice(self->ivars->mouseDevice);
    }
}

static void releaseKeyboardDevice(VirtualJoyConUserClient * self) {
    if (self && self->ivars && self->ivars->keyboardDevice) {
        terminateAndReleaseDevice(self->ivars->keyboardDevice);
    }
}

static void releaseHIDDevices(VirtualJoyConUserClient * self) {
    if (!self || !self->ivars) {
        return;
    }
    releaseGamepadDevice(self);
    releaseDualSenseDevice(self);
    releaseMouseDevice(self);
    releaseKeyboardDevice(self);
}

bool VirtualJoyConUserClient::init() {
    if (!super::init()) {
        return false;
    }
    ivars = IONewZero(VirtualJoyConUserClient_IVars, 1);
    return ivars != nullptr;
}

void VirtualJoyConUserClient::setInitialSDLOnlyMode(bool enabled) {
    if (ivars) {
        ivars->sdlOnlyMode = enabled;
    }
}

void VirtualJoyConUserClient::free() {
    detachRumbleAction(this);
    releaseClientSlotIfHeld(this);
    releaseHIDDevices(this);
    IOSafeDeleteNULL(ivars, VirtualJoyConUserClient_IVars, 1);
    super::free();
}

kern_return_t VirtualJoyConUserClient::Start_Impl(IOService * provider) {
    os_log(OS_LOG_DEFAULT, "VirtualJoyConUserClient::Start");
    if (!ivars) {
        return kIOReturnNoMemory;
    }

    // One daemon at a time. A second IOServiceOpen while a client is live
    // fails with kIOReturnExclusiveAccess instead of publishing a second set
    // of HID devices with the same identity (review L2). The slot is freed
    // in Stop_Impl, which runs when the first connection closes; a daemon
    // that reopens within that window retries a second later.
    if (!ClaimClientSlot()) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConUserClient::Start refused: a client is already connected");
        return kIOReturnExclusiveAccess;
    }
    ivars->holdsClientSlot = true;

    kern_return_t ret = Start(provider, SUPERDISPATCH);
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConUserClient::super::Start failed 0x%x", ret);
        releaseClientSlotIfHeld(this);
        return ret;
    }

    ret = ensureAllHIDDevices(this);
    if (ret != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT, "VirtualJoyConUserClient::ensureAllHIDDevices failed 0x%x", ret);
        releaseHIDDevices(this);
        releaseClientSlotIfHeld(this);
        Stop(provider, SUPERDISPATCH);
        return ret;
    }
    PublishRumbleReport(0, 0, true);
    os_log(OS_LOG_DEFAULT, "VirtualJoyConUserClient::Start ready");
    return kIOReturnSuccess;
}

kern_return_t VirtualJoyConUserClient::Stop_Impl(IOService * provider) {
    // Order matters: drop the push target before the rumble-off publish so
    // the closing daemon is not woken for its own teardown, then free the
    // devices, then the slot, so a successor's Start never sees two device
    // sets alive at once.
    detachRumbleAction(this);
    PublishRumbleReport(0, 0, true);
    releaseHIDDevices(this);
    releaseClientSlotIfHeld(this);
    return Stop(provider, SUPERDISPATCH);
}

static kern_return_t ensureGamepadDevice(VirtualJoyConUserClient * self) {
    if (!self || !self->ivars) {
        return kIOReturnBadArgument;
    }
    if (self->ivars->gamepadDevice != nullptr) {
        return kIOReturnSuccess;
    }

    IOService * created = nullptr;
    kern_return_t kr = self->Create(self, "GamepadDeviceProperties", &created);
    if (kr != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT,
               "VirtualJoyConUserClient: Create(GamepadDeviceProperties) failed 0x%x", kr);
        return kr;
    }
    VirtualJoyConGamepadDevice * dev = OSDynamicCast(VirtualJoyConGamepadDevice, created);
    if (!dev) {
        os_log(OS_LOG_DEFAULT,
               "VirtualJoyConUserClient: gamepad device class mismatch after Create");
        if (created) created->release();
        return kIOReturnUnsupported;
    }

    self->ivars->gamepadDevice = dev;
    return kIOReturnSuccess;
}

static kern_return_t ensureDualSenseDevice(VirtualJoyConUserClient * self) {
    if (!self || !self->ivars) {
        return kIOReturnBadArgument;
    }
    if (self->ivars->dualSenseDevice != nullptr) {
        return kIOReturnSuccess;
    }

    IOService * created = nullptr;
    kern_return_t kr = self->Create(self, "DualSenseDeviceProperties", &created);
    if (kr != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT,
               "VirtualJoyConUserClient: Create(DualSenseDeviceProperties) failed 0x%x", kr);
        return kr;
    }
    VirtualJoyConDualSenseDevice * dev = OSDynamicCast(VirtualJoyConDualSenseDevice, created);
    if (!dev) {
        os_log(OS_LOG_DEFAULT,
               "VirtualJoyConUserClient: DualSense device class mismatch after Create");
        if (created) created->release();
        return kIOReturnUnsupported;
    }

    self->ivars->dualSenseDevice = dev;
    return kIOReturnSuccess;
}

static kern_return_t ensureMouseDevice(VirtualJoyConUserClient * self) {
    if (!self || !self->ivars) {
        return kIOReturnBadArgument;
    }
    if (self->ivars->mouseDevice != nullptr) {
        return kIOReturnSuccess;
    }

    IOService * created = nullptr;
    kern_return_t kr = self->Create(self, "MouseDeviceProperties", &created);
    if (kr != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT,
               "VirtualJoyConUserClient: Create(MouseDeviceProperties) failed 0x%x", kr);
        return kr;
    }
    VirtualJoyConMouseDevice * dev = OSDynamicCast(VirtualJoyConMouseDevice, created);
    if (!dev) {
        os_log(OS_LOG_DEFAULT,
               "VirtualJoyConUserClient: mouse device class mismatch after Create");
        if (created) created->release();
        return kIOReturnUnsupported;
    }

    self->ivars->mouseDevice = dev;
    return kIOReturnSuccess;
}

static kern_return_t ensureKeyboardDevice(VirtualJoyConUserClient * self) {
    if (!self || !self->ivars) return kIOReturnBadArgument;
    if (self->ivars->keyboardDevice != nullptr) return kIOReturnSuccess;

    IOService * created = nullptr;
    kern_return_t kr = self->Create(self, "KeyboardDeviceProperties", &created);
    if (kr != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT,
               "VirtualJoyConUserClient: Create(KeyboardDeviceProperties) failed 0x%x", kr);
        return kr;
    }
    VirtualJoyConKeyboardDevice * dev = OSDynamicCast(VirtualJoyConKeyboardDevice, created);
    if (!dev) {
        if (created) created->release();
        return kIOReturnUnsupported;
    }
    self->ivars->keyboardDevice = dev;
    return kIOReturnSuccess;
}

static kern_return_t ensureAllHIDDevices(VirtualJoyConUserClient * self) {
    if (!self || !self->ivars) {
        return kIOReturnBadArgument;
    }
    if (self->ivars->sdlOnlyMode) {
        kern_return_t kr = ensureDualSenseDevice(self);
        if (kr != kIOReturnSuccess) {
            return kr;
        }
        kr = ensureMouseDevice(self);
        if (kr != kIOReturnSuccess) return kr;
        return ensureKeyboardDevice(self);
    }

    kern_return_t kr = ensureGamepadDevice(self);
    if (kr != kIOReturnSuccess) {
        return kr;
    }
    kr = ensureDualSenseDevice(self);
    if (kr != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT,
               "VirtualJoyConUserClient: DualSense device unavailable 0x%x", kr);
    }
    kr = ensureMouseDevice(self);
    if (kr != kIOReturnSuccess) return kr;
    return ensureKeyboardDevice(self);
}

static kern_return_t PostGamepadReport(OSObject * target, void * reference, IOUserClientMethodArguments * arguments) {
    VirtualJoyConUserClient * client = OSDynamicCast(VirtualJoyConUserClient, target);
    if (!client || !arguments || !arguments->structureInput) {
        return kIOReturnBadArgument;
    }
    const void * bytes = arguments->structureInput->getBytesNoCopy(0, sizeof(JoyConReportData));
    if (!bytes) {
        return kIOReturnBadArgument;
    }
    JoyConReportData report = {};
    memcpy(&report, bytes, sizeof(report));
    JoyConMotionReportData motion = {};
    if (client->ivars) {
        client->ivars->gamepadReport = report;
        motion = client->ivars->motionReport;
    }

    if (client->ivars && client->ivars->sdlOnlyMode) {
        kern_return_t dsCreate = ensureDualSenseDevice(client);
        if (dsCreate != kIOReturnSuccess || !client->ivars->dualSenseDevice) {
            return dsCreate == kIOReturnSuccess ? kIOReturnNotAttached : dsCreate;
        }
        return client->ivars->dualSenseDevice->dispatchDualSenseReport(report, motion);
    }

    kern_return_t kr = ensureGamepadDevice(client);
    if (kr != kIOReturnSuccess) {
        return kr;
    }
    VirtualJoyConGamepadDevice * device = client->ivars ? client->ivars->gamepadDevice : nullptr;
    if (!device) {
        return kIOReturnNotAttached;
    }

    kern_return_t primary = device->dispatchGamepadReport(report);

    kern_return_t dsCreate = ensureDualSenseDevice(client);
    if (dsCreate == kIOReturnSuccess && client->ivars && client->ivars->dualSenseDevice) {
        kern_return_t dsReport = client->ivars->dualSenseDevice->dispatchDualSenseReport(report, motion);
        if (dsReport != kIOReturnSuccess) {
            os_log(OS_LOG_DEFAULT,
                   "VirtualJoyConUserClient: DualSense report failed 0x%x", dsReport);
        }
    } else if (dsCreate != kIOReturnSuccess) {
        os_log(OS_LOG_DEFAULT,
               "VirtualJoyConUserClient: DualSense device missing during report 0x%x", dsCreate);
    }

    return primary;
}

// Goes to the DualSense device alone. The generic gamepad has no sensors, and
// some games take each of its reports for a new press.
static kern_return_t PostMotionReport(OSObject * target, void * reference, IOUserClientMethodArguments * arguments) {
    (void)reference;

    VirtualJoyConUserClient * client = OSDynamicCast(VirtualJoyConUserClient, target);
    if (!client || !client->ivars || !arguments || !arguments->structureInput) {
        return kIOReturnBadArgument;
    }
    const void * bytes = arguments->structureInput->getBytesNoCopy(0, sizeof(JoyConMotionReportData));
    if (!bytes) {
        return kIOReturnBadArgument;
    }
    memcpy(&client->ivars->motionReport, bytes, sizeof(JoyConMotionReportData));

    kern_return_t ret = ensureDualSenseDevice(client);
    if (ret != kIOReturnSuccess || !client->ivars->dualSenseDevice) {
        return ret == kIOReturnSuccess ? kIOReturnNotAttached : ret;
    }
    return client->ivars->dualSenseDevice->dispatchDualSenseReport(client->ivars->gamepadReport,
                                                                   client->ivars->motionReport);
}

static kern_return_t PostMouseReport(OSObject * target, void * reference, IOUserClientMethodArguments * arguments) {
    VirtualJoyConUserClient * client = OSDynamicCast(VirtualJoyConUserClient, target);
    if (!client || !arguments || !arguments->structureInput) {
        return kIOReturnBadArgument;
    }
    kern_return_t kr = ensureMouseDevice(client);
    if (kr != kIOReturnSuccess) {
        return kr;
    }
    VirtualJoyConMouseDevice * device = client->ivars ? client->ivars->mouseDevice : nullptr;
    if (!device) {
        return kIOReturnNotAttached;
    }
    const void * bytes = arguments->structureInput->getBytesNoCopy(0, sizeof(JoyConMouseReportData));
    if (!bytes) {
        return kIOReturnBadArgument;
    }
    JoyConMouseReportData report = {};
    memcpy(&report, bytes, sizeof(report));
    return device->dispatchMouseReport(report);
}

static kern_return_t PostKeyboardReport(OSObject * target, void * reference, IOUserClientMethodArguments * arguments) {
    VirtualJoyConUserClient * client = OSDynamicCast(VirtualJoyConUserClient, target);
    if (!client || !arguments || !arguments->structureInput) return kIOReturnBadArgument;
    kern_return_t kr = ensureKeyboardDevice(client);
    if (kr != kIOReturnSuccess) return kr;
    VirtualJoyConKeyboardDevice * device = client->ivars ? client->ivars->keyboardDevice : nullptr;
    if (!device) return kIOReturnNotAttached;
    const void * bytes = arguments->structureInput->getBytesNoCopy(0, sizeof(JoyConKeyboardReportData));
    if (!bytes) return kIOReturnBadArgument;
    JoyConKeyboardReportData report = {};
    memcpy(&report, bytes, sizeof(report));
    return device->dispatchKeyboardReport(report);
}

static kern_return_t PostNFCReport(OSObject * target, void * reference, IOUserClientMethodArguments * arguments) {
    VirtualJoyConUserClient * client = OSDynamicCast(VirtualJoyConUserClient, target);
    if (!client || !arguments || !arguments->structureInput) {
        return kIOReturnBadArgument;
    }
    if (client->ivars && client->ivars->sdlOnlyMode) {
        return kIOReturnSuccess;
    }
    kern_return_t kr = ensureGamepadDevice(client);
    if (kr != kIOReturnSuccess) {
        return kr;
    }
    VirtualJoyConGamepadDevice * device = client->ivars ? client->ivars->gamepadDevice : nullptr;
    if (!device) {
        return kIOReturnNotAttached;
    }
    const void * bytes = arguments->structureInput->getBytesNoCopy(0, sizeof(JoyConNFCReportData));
    if (!bytes) {
        return kIOReturnBadArgument;
    }
    JoyConNFCReportData report = {};
    memcpy(&report, bytes, sizeof(report));
    return device->dispatchNFCReport(report);
}

static kern_return_t CopyRumbleReport(OSObject * target, void * reference, IOUserClientMethodArguments * arguments) {
    (void)target;
    (void)reference;

    if (!arguments) {
        return kIOReturnBadArgument;
    }

    const JoyConRumbleReportData latest = LoadRumbleReport();
    if (arguments->structureOutputDescriptor) {
        return CopyBytesToDescriptor(arguments->structureOutputDescriptor,
                                     &latest,
                                     sizeof(latest));
    }

    arguments->structureOutput = OSData::withBytes(&latest, sizeof(latest));
    if (!arguments->structureOutput) {
        return kIOReturnNoMemory;
    }
    return kIOReturnSuccess;
}

// Selector 7: which protocol this driver build speaks. A build older than
// this returns kIOReturnUnsupported here, which the daemon reads as version 1.
static kern_return_t GetIPCVersion(OSObject * target, void * reference, IOUserClientMethodArguments * arguments) {
    (void)target;
    (void)reference;

    if (!arguments) {
        return kIOReturnBadArgument;
    }

    JoyConIPCVersionData version = {};
    version.version = kJoyConIPCVersion;
    if (arguments->structureOutputDescriptor) {
        return CopyBytesToDescriptor(arguments->structureOutputDescriptor, &version, sizeof(version));
    }
    arguments->structureOutput = OSData::withBytes(&version, sizeof(version));
    if (!arguments->structureOutput) {
        return kIOReturnNoMemory;
    }
    return kIOReturnSuccess;
}

// Selector 8: the daemon's IOConnectCallAsyncStructMethod completion. The
// dispatch table requires `completion`; super::ExternalMethod enforces it.
static kern_return_t RegisterRumbleAsync(OSObject * target, void * reference, IOUserClientMethodArguments * arguments) {
    (void)reference;

    VirtualJoyConUserClient * client = OSDynamicCast(VirtualJoyConUserClient, target);
    if (!client || !client->ivars || !arguments || !arguments->completion) {
        return kIOReturnBadArgument;
    }
    return attachRumbleAction(client, arguments->completion);
}

static kern_return_t SetHIDMode(OSObject * target, void * reference, IOUserClientMethodArguments * arguments) {
    (void)reference;

    VirtualJoyConUserClient * client = OSDynamicCast(VirtualJoyConUserClient, target);
    if (!client || !client->ivars || !arguments || !arguments->structureInput) {
        return kIOReturnBadArgument;
    }

    const void * bytes = arguments->structureInput->getBytesNoCopy(0, sizeof(JoyConHIDModeData));
    if (!bytes) {
        return kIOReturnBadArgument;
    }

    JoyConHIDModeData mode = {};
    memcpy(&mode, bytes, sizeof(mode));
    const bool sdlOnly = mode.sdlOnly != 0;
    client->ivars->sdlOnlyMode = sdlOnly;

    kern_return_t kr = ensureDualSenseDevice(client);
    if (kr != kIOReturnSuccess) {
        return kr;
    }

    if (sdlOnly) {
        releaseGamepadDevice(client);
        kr = ensureMouseDevice(client);
        if (kr != kIOReturnSuccess) {
            return kr;
        }
        kr = ensureKeyboardDevice(client);
        if (kr != kIOReturnSuccess) return kr;
        os_log(OS_LOG_DEFAULT, "VirtualJoyConUserClient: HID mode set to SDL-only");
        return kIOReturnSuccess;
    }

    kr = ensureGamepadDevice(client);
    if (kr != kIOReturnSuccess) {
        return kr;
    }
    kr = ensureMouseDevice(client);
    if (kr != kIOReturnSuccess) {
        return kr;
    }
    kr = ensureKeyboardDevice(client);
    if (kr != kIOReturnSuccess) return kr;
    os_log(OS_LOG_DEFAULT, "VirtualJoyConUserClient: HID mode set to standard");
    return kIOReturnSuccess;
}

kern_return_t VirtualJoyConUserClient::ExternalMethod(
    uint64_t selector,
    IOUserClientMethodArguments * arguments,
    const IOUserClientMethodDispatch * dispatch,
    OSObject * target,
    void * reference) {
    // Indexed by JoyConIPCSelector (Shared/JoyConIPC.h); the order here IS
    // the wire contract. Fields: function, completion required, scalar in,
    // struct in size, scalar out, struct out size.
    static const IOUserClientMethodDispatch dispatchTable[kJoyConIPCSelectorCount] = {
        /* 0 PostGamepad    */ { PostGamepadReport,   0, 0, sizeof(JoyConReportData),         0, 0 },
        /* 1 PostMouse      */ { PostMouseReport,     0, 0, sizeof(JoyConMouseReportData),    0, 0 },
        /* 2 PostNFC        */ { PostNFCReport,       0, 0, sizeof(JoyConNFCReportData),      0, 0 },
        /* 3 CopyRumble     */ { CopyRumbleReport,    0, 0, 0,                                0, sizeof(JoyConRumbleReportData) },
        /* 4 SetHIDMode     */ { SetHIDMode,          0, 0, sizeof(JoyConHIDModeData),        0, 0 },
        /* 5 PostKeyboard   */ { PostKeyboardReport,  0, 0, sizeof(JoyConKeyboardReportData), 0, 0 },
        /* 6 PostMotion     */ { PostMotionReport,    0, 0, sizeof(JoyConMotionReportData),   0, 0 },
        /* 7 GetVersion     */ { GetIPCVersion,       0, 0, 0,                                0, sizeof(JoyConIPCVersionData) },
        /* 8 RegisterRumble */ { RegisterRumbleAsync, 1, 0, 0,                                0, 0 },
    };
    static_assert(kJoyConIPCSelectorCount == 9,
                  "a selector was added: extend dispatchTable and bump kJoyConIPCVersion");

    if (selector >= kJoyConIPCSelectorCount) {
        return kIOReturnUnsupported;
    }
    return super::ExternalMethod(selector, arguments, &dispatchTable[selector], this, nullptr);
}
