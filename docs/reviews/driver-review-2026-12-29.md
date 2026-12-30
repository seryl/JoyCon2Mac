<!-- Produced 2026-12-29 by a multi-agent code review (5 lenses, 2 adversarial verifiers per finding, 38 agents). Read-only; nothing in this document was applied. Line numbers refer to commit f58879b. -->

# JoyCon2Mac driver review

## Status (2026-12-30, updated after the second pass)

| Finding | Status |
|---|---|
| C1 any local process can open the user client | Opt-in fix: `DEXT_RESTRICT_CLIENTS=1 ./build_all.sh` (see README, Driver Access). Default unchanged. |
| H1 DualSense tail zero (touchpad fingers down, empty battery) | Fixed in `VirtualJoyConDriver.cpp`: tail named, offsets asserted, contacts inactive, battery full. Type-checked, not yet run. |
| M1 unsynchronized rumble global | Fixed: one atomic word with acquire/release and a CAS loop. |
| M2 every dext error reopens the connection | Fixed: `DriverKitErrors.h` classifies; only dead-endpoint errors count. Test binary `driverkit_errors_tests`. |
| M3 rumble polled at 60 Hz | Fixed: the dext pushes rumble through an async selector (8) the moment it changes; the poll is a 1 Hz backstop (60 Hz only behind a driver without push, and only while a Joy-Con is connected). |
| M4 fused-mode back-interpolation lag | Open; see the test pin noted in the finding. |
| M5 SDL-only keepalive every 16.7 ms | Fixed: only after 50 ms without an accepted report. |
| L1 descriptor per report | Fixed: one IOBufferMemoryDescriptor per device, allocated in Start_Impl, reused by every dispatch. |
| L2 second user client shares state | Fixed: NewUserClient returns kIOReturnExclusiveAccess while a client is live; DualSense counters moved into ivars. |
| L3 TelemetryStream O_CREAT | Fixed: a path is accepted only if it is a FIFO or socket unless the caller allows a regular file (`--json-file` does); nothing is created otherwise. |
| U3 no resend when SDL-only turns off | Fixed. |
| U10 short packet posts a centred-stick report | Fixed: packets under 0x3E bytes are counted and ignored. |
| U11 shutdown does not flush the disconnect | Fixed: shutdown waits (bounded, 0.5 s) for every link to report disconnected. |
| U1 report-ID prefix guessed from data[0] | Fixed: `options & 0xFF` first, length decides ID-byte presence. |
| U2 getReport completes with featureLength | Fixed: completes with the copied count. |
| U4 wire structs duplicated by hand | Fixed: `Shared/JoyConIPC.h` is included by both sides; version selector (7) logs skew once. |
| U6 shaper window in samples | Fixed: sized in seconds from the device clock. |
| U8 control channel polled | Fixed: the app and daemon speak over a Unix socket (`--socket`); the control file remains only as a dev option. |
| Latency instrumentation (section 2, item 1) | Done: per-side p50/p99/max of processing time and delivery age in the heartbeat and state JSON. |

Scope: read-only review of the Joy-Con 2 input path from CoreBluetooth notification to virtual HID report, covering `VirtualJoyConDriver/` (dext, 1660 lines read in full), `JoyCon2Mac/DriverKitClient.*`, `JoyCon2Mac/main.mm`, `JoyCon2Mac/TelemetryStream.*`, `JoyCon2Mac/DualSenseMotion.h`, `build_driver.sh`, the entitlements and plists, and the GUI launch path in `JoyCon2MacApp/DaemonBridge.swift`. Files under concurrent edit (`OrientationTracker.h`, `JoyConDecoder.*`, `BLEManager.*`, `MouseEmitter.mm`) were read for call sites only and their in-progress state is not assessed here. No files were modified. Line numbers were re-checked against the tree on 2026-12-29; where a lens note cited a drifted line, the corrected line is used below.

No dext crash, memory-safety or data-corruption defect was found. One security exposure is filed at the top of the list.

## 1. Architecture of the driver path

- CoreBluetooth delivers input on the main queue: `BLEManager.mm:168` creates the central with `queue:nil`, and `main()` pumps `NSDefaultRunLoopMode` (`main.mm:1665-1672`). Every other daemon source (60 Hz rumble/keepalive/heartbeat timer `main.mm:958-975`, 10 Hz control-file poll `main.mm:857-866`, signal and parent-pid sources `main.mm:1526/1539`, MouseEmitter's key-release `dispatch_after` `MouseEmitter.mm:1719`) also targets the main queue, so `g_state` and all `main.mm` globals have a single reader/writer thread. Anything that blocks the main thread blocks the packet path.
- `onJoyConData` (`main.mm:1180-1481`) decodes buttons, sticks, motion, mouse, battery and triggers, runs the gyro pointer/stick emitter, applies the change gate (`main.mm:1388-1398`), then posts to the dext via `DriverKitClient`: gamepad on change (`main.mm:1404`), motion through `MotionGate` (`main.mm:1419`, `DualSenseMotion.h:53-77`), mouse/keyboard when consumed. Telemetry JSON is emitted after the HID post (`main.mm:1474`) at 30 Hz per side through a non-blocking FIFO writer (`TelemetryStream.cpp:30-95`).
- `DriverKitClient.mm:221-230` wraps each post in a synchronous `IOConnectCallStructMethod` (selectors 0-6, struct-only arguments; sizes match the dext dispatch table at `VirtualJoyConDriver.cpp:1640-1659` exactly).
- In the dext, `VirtualJoyConUserClient::Start_Impl` (`VirtualJoyConDriver.cpp:1283-1297`) creates the gamepad, DualSense, mouse and keyboard `IOUserHIDDevice` children per client; `Stop_Impl` (`1299-1303`) terminates them. `PostGamepadReport` (`1434-1483`) dispatches to the generic gamepad and to the DualSense device in standard mode, DualSense only in SDL-only mode; `PostMotionReport` (`1487-1506`) dispatches a DualSense report with cached buttons. Each dispatch does `IOBufferMemoryDescriptor::Create` + `memcpy` + `SetLength` + `handleReport` + `release` (`726-737`, `748-760`, `993-1004`, `1091-1102`, `1171-1182`).
- Rumble flows backwards: the game's output report 0x02 lands in `VirtualJoyConDualSenseDevice::setReport` (`850-870`), which writes a process-global `g_latestRumbleReport` (`129-143`); the daemon polls it at 60 Hz via selector 3 (`main.mm:872-888`, `DriverKitClient.mm:300`) and forwards changes to BLE.

## 2. Latency critical path and ranked changes

Ordered list, dominant term first (one BLE input notification to HID report; estimates reasoned from the code's own measurements and typical macOS IPC costs, not profiled in this session):

1. Controller sampling and BLE transport: ~15 ms average (half of the measured 30 ms per-controller period, `MouseEmitter.mm:104-108`) plus connection-interval jitter; the project's own 1,942-packet capture reports ~3% radio drops, host delivery p99 60 ms late, worst 290 ms. Over 90% of the budget and outside the daemon's control. Several comments and gates still assume 66 Hz per side (`main.mm:1384`, `MouseEmitter.mm:1373`, `GyroStickShaper.h:411`) while the measurement in the same tree is 33 Hz.
2. Algorithmic lag in Fused gyro mode: 0-30 ms, ~15 ms average, from back-interpolating to the older controller's timestamp (`MouseEmitter.mm:1069-1075`, finding M5). Only when Gyro Source = Fused.
3. Rumble (reverse direction): 0-20.7 ms from the 16.7 ms poll plus 4 ms leeway (`main.mm:965-968`, finding M4).
4. Synchronous IOKit posts on the main thread: gamepad ~150-300 us in standard mode (two dext dispatches), motion ~80-150 us, mouse ~80-150 us, each including an avoidable kernel descriptor allocate/free pair (finding L1). Typical 0.2-0.5 ms per packet.
5. Main-queue head-of-line blocking: ~20-50 us idle; worst case waits behind one in-flight packet or one timer handler (rumble poll ~30-80 us; SDL-only keepalive adds ~150-300 us, finding M6). Typical 0.05-0.3 ms.
6. Decode, fusion, allocation: ~10-30 us (two `std::vector` copies at `BLEManager.mm:1835` and `main.mm:1294`, `UUIDString` lookup, up to 3x23 string compares for binding resolution, trig in gravity/orientation updates).
7. Telemetry: ~40-60 us per 30 Hz state line, correctly placed after the HID post (`main.mm:1474`), non-blocking and bounded.

Proposed changes ranked by latency return per unit of work:

1. Instrument first (near-zero work, required before claiming any of the numbers below): stamp `CLOCK_UPTIME_RAW` at `didUpdateValueForCharacteristic` entry and after the post returns; export per-packet (hostArrival - predictedDeviceTime) and (postReturn - hostArrival) p50/p99 through the existing telemetry. In the dext, wrap `Create` and `handleReport` with `mach_absolute_time` deltas and `os_log` every 256th report. The 290 ms worst case cannot be attributed today because the capture timestamps were taken inside `onJoyConData`.
2. Fused-mode alignment (M5): ~15 ms average in Fused mode; pure logic change, but see the test pin noted in the finding.
3. Rumble push instead of poll (M4): ~8 ms average on every rumble change, removes 60 IPC/s from the input thread, eliminates dropped sub-17 ms pulses.
4. SDL-only keepalive gating (M6): removes ~60 IPC + descriptor allocations per second and duplicate sensor samples.
5. Per-device reusable `IOBufferMemoryDescriptor` plus a combined gamepad+motion selector (L1): ~0.05-0.3 ms per packet; small but on every report.
6. Time-based smoothing window in `GyroStickShaper` (U6): ~50 ms less slow-aim lag in turn-speed stick mode.
7. Hygiene (U7, U8): cache resolved bindings, avoid `UUIDString` and the second buffer copy, make the control channel event-driven.
8. Considered and not recommended for latency alone: moving CoreBluetooth to a dedicated high-QoS queue. BLEManager is main-thread confined throughout (NSTimers, `dispatch_after` to main), so this is a large refactor for at most ~1 ms of head-of-line gain. Do it only if step 1 shows main-queue queueing in the tail.

## 3. Confirmed findings

### Critical

**C1. Any local process can open the user client and inject keyboard, mouse and gamepad HID input**
`VirtualJoyConDriver/VirtualJoyConDriver.entitlements:11-12`, `build_driver.sh:186-191`, `VirtualJoyConDriver/VirtualJoyConDriver.cpp:608-634`, `1530-1542`, `1164-1184`

What is wrong: the dext is signed with
```xml
<key>com.apple.developer.driverkit.allow-any-userclient-access</key>
<true/>
```
and the personality that actually ships (the heredoc in `build_driver.sh:112-239`; the checked-in `Info.plist` is not used) declares `UserClientProperties` with only `IOClass IOUserUserClient` / `IOUserClass VirtualJoyConUserClient` and no `IOServiceDEXTEntitlements` (repo-wide grep returns nothing). `NewUserClient_Impl` (`cpp:608-634`) accepts every caller for both type 0 and 1 and only uses `type` for `setInitialSDLOnlyMode`. Selector 5 `PostKeyboardReport` (`1530-1542`) turns an 8-byte struct from any caller into a boot-keyboard report via `dispatchKeyboardReport` (`1164-1184`) and `handleReport(..., kIOHIDReportTypeInput, 0)` on an `AppleUserHIDDevice` nub.

Failure scenario: a non-sandboxed, unprivileged local process does `IOServiceOpen(service, mach_task_self(), 0, &conn)` + `IOConnectCallStructMethod(conn, 5, ...)` with `modifiers=GUI, keys[0]=Space`, types into Spotlight, or presses Return on a security dialog. Because the events originate from an IOHIDDevice nub, Input Monitoring and Accessibility TCC gates never fire (README.md:76 and :257 advertise exactly this property for the mouse path).

Severity note: filed as critical because the rubric classes security here; practical exposure is nearer high: it requires attacker code already running as the user, the current release requires SIP and AMFI disabled (README.md:19-27), in which state `IOServiceDEXTEntitlements` cannot be enforced either, and Karabiner-DriverKit-VirtualHIDDevice ships the same posture and documents it.

Fix: add an `IOServiceDEXTEntitlements` array to the `UserClientProperties` dict in `build_driver.sh` naming a project entitlement (e.g. `local.joycon2mac.driver.client`), sign the `joycon2mac` daemon with it, and drop `allow-any-userclient-access` from the dext entitlements for the production signing path. Until then, document the exposure in README as Karabiner does, and consider publishing the keyboard device only behind a separate user-client type.

### High

**H1. The DualSense input report leaves the touchpad and battery tail zero, which means two fingers down at (0,0) and an empty battery**
`VirtualJoyConDriver/VirtualJoyConDriver.cpp:70-94`, `926`

What is wrong: the packed struct ends in
```cpp
    uint32_t sensorTimestamp;
    uint8_t  reserved[32];
} __attribute__((packed));
```
and `dispatchDualSenseReport` does `DualSenseUSBInputReport report = {};` (`:926`) and never writes bytes 32-63. In the real USB report 0x01 those bytes are not reserved: full-report byte 33 (`reserved[1]`) and byte 37 (`reserved[5]`) are the touch contact bytes where bit 7 SET means no finger (Linux hid-playstation `DS_TOUCH_POINT_INACTIVE 0x80`, SDL `(ucTouchpadCounter1 & 0x80) == 0` means down), and the battery/connection status bytes also live in this tail (Linux `dualsense_input_report.status` at offset 52 after the ID, i.e. full-report byte 53; the two verifiers disagreed on 49/50 vs 53/54, which does not matter since the entire 32-byte tail is zero). The device is published as VID 0x054C / PID 0x0CE6 / Transport "USB" (`:809-816`), so SDL's hidapi PS5 driver takes the full `HandleStatePacket` path with touchpad and battery reporting enabled.

Failure scenario: open Steam or any SDL game with the virtual DualSense: `SDL_EVENT_JOYSTICK_TOUCHPAD_DOWN` fires for fingers 0 and 1 at (0,0) on the first report and they never lift, so touchpad bindings are held; SDL2 reports `SDL_JOYSTICK_POWER_EMPTY` (SDL3: 5%, on battery) and Steam shows a low-battery warning for a controller with no battery. Apple's GameController DualSense profile reads the same bytes.

Fix: name the tail fields (`sensorTemp; touch1Contact; touch1Data[3]; touch2Contact; touch2Data[3]; ...; battery; connectState; ...`) keeping `static_assert(sizeof == 64)`, set `touch1Contact = touch2Contact = 0x80`, `connectState = 0x08` (USB), and either a constant full battery or the Joy-Con percentage the daemon already decodes (`JoyConDecoder.h:73`, `main.mm:1163`). Add `offsetof` static_asserts for the named fields; the gamepad struct at `cpp:40-60` also lacks the static_assert the keyboard and DualSense structs have.

### Medium

**M1. Unsynchronized global rumble state is written on the DualSense device queue and read on the user-client queue**
`VirtualJoyConDriver/VirtualJoyConDriver.cpp:129-143`, `868`, `1294`, `1300`, `1569-1588`

What is wrong: `static JoyConRumbleReportData g_latestRumbleReport = {};` is mutated by five plain stores in `PublishRumbleReport`, called from `VirtualJoyConDualSenseDevice::setReport` (`:868`, runs on that device's own default `IODispatchQueue`, kernel-initiated) and from the user client's `Start_Impl`/`Stop_Impl` (`:1294`, `:1300`), and copied by `CopyRumbleReport` (`:1569-1588`) on the user client's queue. No `IOLock` or atomic exists anywhere in the dext. Two serial queues run concurrently: a C++ data race.

Failure scenario: a game changes rumble while the 60 Hz poll copies the struct; the reader observes the incremented `sequence` with the previous frequency bytes. The daemon latches `g_lastRumbleSequence = report.sequence` (`main.mm:885`) and forwards stale amplitudes; the dedupe at `cpp:132-136` never bumps `sequence` again for the same intensity, so a missed ramp-to-zero leaves the Joy-Con buzzing until the next change. No pointers in the struct, so no crash; window is a few ns per distinct change.

Fix: pack the 8-byte struct into a single `std::atomic<uint64_t>` (`static_assert(sizeof == 8)`) stored with release in `PublishRumbleReport` and loaded with acquire in `CopyRumbleReport`, or guard both with one `IOLock`. Longer term, move the state into the DualSense device ivars (also resolves L2).

**M2. Every dext-side error is treated as a dead connection, so a per-report rejection tears down and recreates all HID devices**
`JoyCon2Mac/DriverKitClient.mm:198-219`, `259-267`; `VirtualJoyConDriver/VirtualJoyConDriver.cpp:1424-1428`, `1500-1502`, `1299-1303`

What is wrong: `noteResult:` counts every non-`KERN_SUCCESS` toward `kFailuresBeforeReconnect` and then `[self closeConnectionLocked]; _lastConnectAttempt = 0;`. The only semantic error exempted is `kIOReturnUnsupported` for motion (`:259-267`), which shows the class of problem was already hit once and hand-patched. The dext deliberately tolerates a missing DualSense device in standard mode (`cpp:1424-1428` logs and continues) yet `PostMotionReport` fails every call in that state: `return ret == kIOReturnSuccess ? kIOReturnNotAttached : ret;` (`cpp:1500-1502`). Reopen cost is a full `Stop_Impl` -> `releaseHIDDevices` -> `Terminate(0)` of every device and `Start_Impl` re-`Create`.

Failure scenario: any persistent semantic error over a healthy connection (DualSense `Create` failing on a machine, or daemon/dext struct-size drift making the dispatch table return `kIOReturnBadArgument`; version skew is an explicitly supported state per `DriverExtensionInstaller.swift:45-46`) produces a HID connect/disconnect storm at ~20 Hz while the Joy-Con moves, with `superviseDriverAndHeartbeat` emitting "Reconnected" to the GUI each time. Not reachable on a correct version-matched install today; directly in the path of the planned motion-struct changes.

Fix: classify before counting: only transport-level failures (`err_get_system(ret) == err_mach_ipc`, `MACH_SEND_INVALID_DEST`, `MIG_SERVER_DIED`, `kIOReturnNotOpen`, `kIOReturnNoDevice`, `kIOReturnExclusiveAccess`) feed `_consecutiveFailures`; log-and-return `NO` for `kIOReturnNotAttached`/`BadArgument`/`Unsupported`. Better, register `IOServiceAddInterestNotification(kIOGeneralInterest)` on `_service` and close on `kIOMessageServiceIsTerminated`, which is the authority's own signal. Add a version field to the IPC structs (`DriverKitClient.h:7-30`) so drift is a logged downgrade, not a storm.

**M3. Rumble is read by polling the dext at 60 Hz instead of being pushed**
`JoyCon2Mac/main.mm:958-975`, `872-888`, `1671`; `JoyCon2Mac/DriverKitClient.mm:300`; `VirtualJoyConDriver/VirtualJoyConDriver.cpp:866-868`

What is wrong:
```objc
    dispatch_source_set_timer(g_rumblePollTimer,
                              dispatch_time(DISPATCH_TIME_NOW, 16666667ULL),
                              16666667ULL,
                              4000000ULL);
```
started unconditionally at `main.mm:1671` and never stopped before shutdown; `pollRumbleReport` gates only on `g_driverClient && g_bleManager` and performs a synchronous `IOConnectCallStructMethod(connection, 3, ...)` whenever the connection is live, with or without a Joy-Con. The value is produced synchronously in `setReport` (`cpp:866-868`), so it is available the instant it could be pushed; the user client (`VirtualJoyConDriver.iig:178-196`) declares no async completion.

Failure scenario: every rumble change waits 0-20.7 ms (average ~8 ms) before the BLE write starts. A pulse shorter than one poll period (FF then 00 within ~17 ms) is dropped outright: the global reads 0 with sequence+2, the poll sees 0, and BLEManager's amplitude dedupe emits nothing. With the dext attached and no Joy-Con, daemon and dext still wake for 60 Mach round trips per second.

Fix: add an async selector (`IOConnectCallAsyncStructMethod` with an `IONotificationPortCreate` port on the main run loop); the dext stores the `OSAction` in user-client ivars and calls `AsyncCompletion` from `PublishRumbleReport`. Keep a 1-2 s `copyLatestRumbleReport` as the lossless backstop. Note the same tick drives `sendSDLOnlyKeepalive`, `superviseDriverAndHeartbeat` (300 ticks = 5 s) and `flushJSONQueue`; those must move to their own timer.

**M4. Fused gyro pointer/stick back-interpolates the newest sample to the older controller's timestamp, adding ~15 ms average lag**
`JoyCon2Mac/MouseEmitter.mm:1069-1075`, `1049-1051`, `399-417`, `104-108`

What is wrong:
```objc
    double alignedTimestamp = first->timestamp;
    if (second) alignedTimestamp = std::min(first->timestamp, second->timestamp);
    PointerRates selectedRates = PointerRatesAt(*first, alignedTimestamp);
```
`PointerRatesAt` interpolates inside the 4-entry rate history, so on a clock-side packet the just-arrived rate is discarded until the next clock packet; the other side resolves to its newest entry. Two independent 33 Hz streams have a phase offset uniform in [0, 30) ms, mean 15 ms, which is the age of the fused rate. Non-clock packets return `NotClockPacket` (`:1049-1051`), so fused output updates at ~33 Hz. Displacement is conserved, so this is onset delay, not lost motion.

Failure scenario: Gyro Source = Fused, right Joy-Con is clock side, a flick starts; the right packet with the new rate arrives but is evaluated at the left sample's 15 ms older timestamp. Fused feels mushier than Left or Right alone.

Fix: the alignment is intentional and pinned by `tests/test_gyro_pointer_math.py:562-580`, which shows that averaging each side's latest rate turns a +120/-120 reversal into 0 for one packet, so the naive fix regresses that test. Prefer extrapolating the older side forward over its last two history entries (bounded, to avoid amplifying 33 Hz gyro noise), or emit on every packet with that packet's own device-clock dt and drop the single-clock-side gate so fused output runs at the aggregate 66 Hz. Instrument (change 1 in section 2) before and after.

**M5. SDL-only keepalive re-posts a full DualSense report every 16.7 ms regardless of recent activity, duplicating the stale motion sample and timestamp**
`JoyCon2Mac/main.mm:951-956`, `969`, `1398-1430`; `VirtualJoyConDriver/VirtualJoyConDriver.cpp:1447-1456`, `988`

What is wrong:
```objc
static void sendSDLOnlyKeepalive() {
    if (!g_sdlOnlyMode || !g_enableGamepad || !g_driverClient || !g_haveLastGamepadReport) {
        return;
    }
    [g_driverClient postGamepadReport:g_lastGamepadReport];
}
```
runs on every 60 Hz tick with no age or change check, bypassing the daemon's own on-change gate at `main.mm:1401-1430` (whose comment warns that some games take each report-with-button-set as a new press). The dext composes it with `client->ivars->motionReport` and stamps `report.sensorTimestamp = motion.timestamp * 3;` (`cpp:988`), so each keepalive is a 64-byte DualSense state packet repeating the previous sensor sample and its exact timestamp; only `counter`/`packetSequence` advance. No rationale exists in code, README or history (introduced verbatim in commit 28971ab, no body); driver reconnect is already covered by `g_gamepadResendNeeded` (`main.mm:1416-1427`) and `applySDLOnlyMode` (`main.mm:419-421`).

Failure scenario: SDL-only mode, Joy-Con moving: the DualSense device receives ~66 motion posts plus 60 duplicates per second, each a Mach round trip plus descriptor allocation on the input thread, and SDL emits a sensor event per report, so clients that integrate per event double-count while moving. At rest the duplicates carry zeroed gyro (`main.mm:939-941`), so the at-rest case is benign. One verifier argued SDL's 32-bit timestamp wrap logic turns an equal tick into a huge delta; that was not verified here and is not relied on.

Fix: track the host time of the last successful gamepad or motion post and skip the keepalive if one happened within ~20 ms; or move the keepalive into the dext as an idle timer on the DualSense device. If a gamepad-only post must re-dispatch cached motion, advance the sensor timestamp rather than repeating it.

### Low

**L1. Every HID report allocates and frees a kernel-backed `IOBufferMemoryDescriptor`**
`VirtualJoyConDriver/VirtualJoyConDriver.cpp:726-737`, `748-760`, `993-1004`, `1091-1102`, `1171-1182`, `1468`, `1472`

What is wrong: identical blocks `IOBufferMemoryDescriptor::Create(...)` / `GetAddressRange` / `memcpy` / `SetLength` / `handleReport` / `md->release()` per report. `IOBufferMemoryDescriptor` is `class KERNEL` (SDK `IOBufferMemoryDescriptor.iig:49`); `Create` and `SetLength` carry no `LOCALONLY`, so per report the dext performs Create + SetLength + `_HandleReport` + release-free: three avoidable kernel round trips around the one that is needed. `PostGamepadReport` pays it twice in standard mode.

Failure scenario: ~30-60 us of dext-side latency per report (estimate, not measured), ~0.1 ms per gamepad change in standard mode; under 1% of end-to-end latency, no functional effect.

Fix: allocate one descriptor per device in `Start_Impl` sized to that device's fixed report, keep the `IOAddressSegment` in ivars, and have `dispatch*` do memcpy + `handleReport` only. Safe because all `Post*` run on the single user-client queue (no `SetDispatchQueue` anywhere) and `handleReport` copies synchronously. Record before/after p50/p99 of the instrumented span.

**L2. Multiple concurrent user clients each get a full device set with identical identity and share process-global rumble state and counters**
`VirtualJoyConDriver/VirtualJoyConDriver.cpp:608-634`, `688/692`, `812/816`, `1057/1061`, `1139/1143`, `921-922`, `1300`

What is wrong: `NewUserClient_Impl` has no exclusivity check; every client's devices hard-code the same `LocationID` and serials (`"JoyCon2Mac-Gamepad-01"`, `"66:55:44:33:22:11"`); `static uint8_t reportCounter = 0; static uint32_t packetSequence = 0;` in `dispatchDualSenseReport` are shared by all DualSense instances across queues; `Stop_Impl` publishes rumble 0/0 with a forced sequence bump on the shared global.

Failure scenario: running `build/bin/joycon2mac` from a terminal alongside the GUI's bundled helper (the GUI's straggler sweep at `DaemonBridge.swift:404-409` only matches the helper bundle id) gives GameController/SDL two DualSense controllers with the same serial that fight over rumble. The GUI restart path is already guarded (`DaemonBridge.swift:518-530`, `689-698`), leaving only a few-ms overlap where the stale `Stop_Impl` rumble-off is indistinguishable from the new client's own `Start_Impl` reset.

Fix: return `kIOReturnExclusiveAccess` from `NewUserClient_Impl` while a client is live (atomic flag or `IOLock`-guarded pointer, cleared in `Stop_Impl`); move rumble state and the DualSense counters into device ivars.

**L3. TelemetryStream opens with `O_CREAT`, so a missing FIFO becomes an unbounded regular file**
`JoyCon2Mac/TelemetryStream.cpp:38`, `76`; `JoyCon2Mac/TelemetryStream.h:11-16`; `main.mm:1581-1586`

What is wrong: `fd_ = ::open(path_.c_str(), O_WRONLY | O_APPEND | O_CREAT | O_NONBLOCK | O_CLOEXEC, 0600);` with no `fstat`/`S_ISFIFO` check, while the header documents a FIFO destination. On a regular file `write()` never returns `EAGAIN`, so the droppable shedding at `:76` is inert.

Failure scenario: `--json-file` is undocumented (not in `printUsage`, README or docs) and `main.mm:1589-1591` says the path must come from the GUI; a developer passing it by hand with no FIFO gets ~78 KB/s (~280 MB/h) of state lines on disk, uncapped. In the GUI flow the only residue is a few-KB stray file created between `stopDaemonStream()` unlinking the pipe and the daemon's `exiting` event (`main.mm:1699`), which `prepareDaemonStream()` (`DaemonBridge.swift:712-715`) deletes on the next start.

Fix: drop `O_CREAT`; after open, `fstat` and refuse (close, count as a drop, log once) unless `S_ISFIFO`. If plain-file logging is wanted for CLI work, make it an explicit flag with a size cap.

### Low, carried from the lens passes and not independently verified in this review

- **U1** `VirtualJoyConDriver.cpp:850`: `if (dataLength > 0 && data[0] == kDualSenseOutputReportId)` decides whether the buffer carries the report ID by value. In report 0x02 the first payload byte is `valid_flag0`, and 0x02 alone is what SDL sets for haptics when it believes firmware >= 0x0224, which feature report 0x20 (`:909-910`) advertises. A client that omits the ID byte with flags0 == 0x02 is misparsed by one byte. Use `options & 0xFF` (the HID stack passes the report ID) as the primary signal.
- **U2** `VirtualJoyConDriver.cpp:913-915`: `getReport` completes with `featureLength` even when `CopyBytesToDescriptor` truncated to the descriptor length; report the copied count.
- **U3** `main.mm:417-421`: `applySDLOnlyMode` only re-posts the last gamepad report when enabling SDL-only mode; disabling it creates a fresh zeroed gamepad device and the change gate suppresses the resend until input changes. Set `g_gamepadResendNeeded = true` on both transitions.
- **U4** `DriverKitClient.h:7-30`: seven IPC structs and selectors 0-6 are duplicated by hand against `VirtualJoyConDriver.iig`; drift fails at runtime as `kIOReturnBadArgument`, which M2 turns into a reconnect storm. Share one header and add a version field.
- **U5** `JoyCon2MacApp/DriverExtensionInstaller.swift:22-50`: once a request reaches `requestNeedsUserApproval`, `currentRequest` stays non-nil, so later `activate()` calls report "already in progress" with no retry path; a canceled identical install with the dext not live reports "request canceled" after the 1.5 s window.
- **U6** `GyroStickShaper.h:411`: the 8-sample moving average was tuned for ~62 Hz but advances at the 33 Hz clock-side rate, so its window is ~240 ms and group delay ~105 ms instead of ~56 ms in the slow-aim regime. Size the window in seconds from the device-clock dt.
- **U7** `MouseEmitter.mm:711` region, `BLEManager.mm:1787-1835`, `main.mm:1294`: per-packet binding resolution by string compare, `NSUUID` to `UUIDString` dictionary keying, and two `std::vector` copies; ~5-10 us total, all ahead of the HID post.
- **U8** `main.mm:857-866`: GUI control commands are picked up by a 100 ms `stat()` poll; use a `DISPATCH_SOURCE_TYPE_VNODE` source or the FIFO.
- **U9** `main.mm:826` region: `pollControlFile` feeds an unterminated trailing fragment to the JSON parser and advances the offset past it, contradicting the GUI-side contract that partial writes wait for the newline.
- **U10** `main.mm:1189` region: a packet shorter than 0x3E bytes decodes to zero-valued structs that are stored as live state and posted as a centred-stick, released-trigger report for one frame instead of being ignored.
- **U11** `main.mm:1512-1531`: `requestShutdown` queues the rumble-off write and `cancelPeripheralConnection`, then stops the run loop in the same call; CoreBluetooth delivers both asynchronously over XPC, so the process can exit before they are sent and the Joy-Con may keep vibrating until supervision timeout. Relevant to the reconnect question in section 6.

## 4. Refuted findings

| Finding | Refutation |
|---|---|
| No readiness gate between `Create()` of a HID child and the first `handleReport`; daemon's 3-failure reconnect can loop on it (`cpp:1459`) | `IOService::Create_Impl` in the DriverKit runtime calls the child's `Start` synchronously before returning (disassembly of libDriverKit `Create_Impl`, `_NewUserClient_Impl`), and `IOUserHIDDevice::Start_Impl` performs the kernel `_Start` RPC that sets `_readyForInputReports` before returning. So `Create()` returns only after the child is ready. Independently, kernel `IOHIDDevice::_HandleReport_Impl` discards the `handleReportWithTime` status and returns success, so even an early report could never feed `noteResult`'s failure counter. No entry point for the loop. |
| Every input report allocates a fresh `IOBufferMemoryDescriptor` (`cpp:993`) | Duplicate of L1; the mechanism is confirmed there. Refuted only as a separate finding and as a user-perceptible latency defect: ~30-60 us per report against a 30 ms packet period and 60 ms p99 delivery jitter. |
| Reconnection is timer-polled with no `IOServiceAddMatchingNotification`/interest notification (`DriverKitClient.mm:187`) | Accurate as a design observation, but the 60 Hz rumble poll (`main.mm:958-975`, started at `:1671`) always calls `liveConnection`, so a missing dext is re-probed every 1.0 s + 16.7 ms and a dead one is detected in ~3 ticks (~50 ms) with an immediate reopen (`DriverKitClient.mm:215 _lastConnectAttempt = 0`). The only cost is a one-time <=1 s window after a dext (re)publish; no steady-state latency, CPU (measured p50 287 us per lookup) or lost input. Folded into M2's recommendation to use interest notifications. |
| Dev-fallback launch writes telemetry with blocking `std::cout` to a pipe on the input thread (`main.mm:237-245`) | Reachable only when `Resources/JoyCon2MacDaemon.app` is absent or FIFO preparation throws (`DaemonBridge.swift:427-452`, `511-514`, `614-618`); `build_gui.sh` always creates the helper bundle and README's documented path is `./build_all.sh && open build/JoyCon2Mac.app`. In that fallback the GUI drains the pipe on a background `readabilityHandler` (`DaemonBridge.swift:453-465`), `SIGPIPE` is ignored (`main.mm:1604`) and `--parent-pid` supervision ends the daemon on GUI exit. Input freezes only if the GUI process is stopped in a debugger. Cleanup: route the stdout fallback through `TelemetryStream` or drop it. |
| Checked-in `Info.plist` and CMake personality lack the `UserClientProperties`/`*DeviceProperties` dicts that `Create()` requires (`Info.plist:27`) | Neither is ever packaged: `CMakeLists.txt:33` builds a bare `MODULE` (`.so`), `build_driver.sh:56-82` wraps that binary and writes its own plist (`cat > "$DEXT_CONTENTS/Info.plist"`, `:112`) containing all five personality dicts (`:184-235`). No build path produces a dext from the stale plist. Residual: delete or generate the stale `Info.plist` and CMake personality from one template so they stop misleading readers. |
| `Create()`d services are released without `Terminate()` on class-mismatch paths (`cpp:625`, `1321-1325`, `1348-1352`, `1375-1379`, `1398-1400`) | Those branches run only if a personality's `IOUserClass` names a different class than the cast target; `build_driver.sh:186-235` hard-codes matching classes into the signed plist, and a post-build edit breaks the signature so sysextd refuses to load. The four device paths are children of the user client and die with it anyway. Dead code in every shipped build; a `createChild<T>` helper would remove five copies as hygiene. |

## 5. Checked and found fine

- Dext dispatch table: `IOUserClientMethodDispatch` field order matches the SDK; every selector enforces exact structure input size (or exact 8-byte output for rumble), zero scalars, no completion; selector bounds check at `cpp:1656`; `getBytesNoCopy(0, sizeof)` bounded and null-checked; `structureInput` null-checked (`cpp:1640-1659`).
- Report layouts match descriptors byte for byte: gamepad 16, NFC 41, mouse 7, keyboard 9, DualSense 64 (static_assert); feature reports 0x05 = 41, 0x09/0x20 = 64. DualSense usage order (LX, LY, RX, RY, L2, R2, hat, face nibble, buttons1/2) matches SDL and Linux hid-playstation; calibration report yields gyro scale 64 and accel scale 1.0 inside SDL's sanity window; firmware 0x0224 selects SDL's un-halved rumble path; serial `66-55-44-33-22-11` consistent with `kIOHIDSerialNumberKey`.
- Motion units and frame: gyro x16 counts/deg/s, accel x8192 counts/G (`DualSenseMotion.h`), rotation (x, z, -y) is proper (det +1); daemon sends whole microseconds (`main.mm:945`), dext multiplies by 3 (`cpp:988`) to the 1/3 us ticks SDL expects; sample spacing from the controller's 1 ms clock, epoch from host `CLOCK_MONOTONIC` via a min-filter offset (`MouseEmitter.mm:139-154`).
- Output report 0x02 parsing: payload[2] right/high, payload[3] left/low matches SDL's `DS5EffectsState_t`; `setReport`/`getReport` call `CompleteReport` only on success paths, so no leaked completions.
- Lifecycle: `Start` failure calls `Stop(provider, SUPERDISPATCH)`; Terminate-then-release ordering follows `IOService.iig` and the Karabiner reference; `init`/`free` tolerate half-initialized ivars; all user-client ivars touched only on the user-client queue.
- Integer narrowing: buttons masked to 18 bits, `DualSenseAxisByte` clamps, timestamp x3 wraps consistently mod 2^32.
- Daemon threading: single main-queue writer/reader for all globals; `DriverKitClient` `@synchronized` throughout (defensive); no `usleep`/`sleep`/`dispatch_semaphore`/`dispatch_sync`/`NSCondition` in daemon sources. `_userActivityAssertion` written outside the lock (`DriverKitClient.mm:243-245`) but only from main; move inside the lock if a second queue ever appears.
- `IOPMAssertionDeclareUserActivity` cadence: 2 s minimum, only on non-zero mouse/keyboard and changed gamepad reports (`main.mm:1410-1412`), passes the previous assertion ID as the header requires.
- Bounds: all six decoders bounds-check before indexing; `main.mm` direct indexing guarded at 137, 229, 1247; MouseEmitter buffer mutations guarded at 1567/1572/1581/1586; capture line buffer 240 bytes for a 216-byte max line.
- TelemetryStream: `O_NONBLOCK`, `SIGPIPE` ignored (`main.mm:1586`), `EAGAIN` returns without blocking, `EPIPE` closes with 1/s reopen throttle, queue bounded at 512 KB with oldest-shed, a partially written line is never spliced. GUI holds the FIFO `O_RDWR|O_NONBLOCK` before launching the daemon (`DaemonBridge.swift:721`).
- Control-file startup ordering: GUI resends settings only on the daemon's `controlFile` event (`DaemonBridge.swift:833-838`), emitted after `g_controlFileOffset` is initialised (`main.mm:855, 867`). Parent watch covers the create/resume race with `kill(pid, 0)` (`main.mm:1552`).
- Rumble writes bypass the serialized BLE command queue (`BLEManager.mm:1135-1173`) and are de-duplicated by amplitude, so the 60 Hz poll cannot flood `commandQueue` (cap 64, `BLEManager.mm:112`).
- Existing latency work verified: `NSActivityLatencyCritical` for the process lifetime (`main.mm:1593-1596`); telemetry after the HID post; state JSON throttled to 30 Hz per side; change-gated gamepad posts with failed-post retry; HID mouse/keyboard via the dext rather than `CGEvent`; `WriteWithoutResponse` where the characteristic allows (`BLEManager.mm:913-918`); motion gated to moving periods; gyro freshness caps re-tuned to the measured 30 ms cadence.
- Tests: `tests/` covers decoder, tracker, NFC and telemetry but not `DriverKitClient` or the IPC structs. A size/selector static_assert pair plus a unit test over `noteResult`'s error classification (M2) would cover the two most likely regressions.

## 6. The two README items

Both are being addressed in files under concurrent edit, so this review does not assess that code; the lens notes' statements that "nothing reads offset 0x19" and that BLEManager "cancels connection attempts after 12 s rather than leaving a pending connect" describe the tree before those edits.

- Magnetometer: the tree now contains `DecodeMagnetometer` reading 0x19/0x1B/0x1D (`JoyConDecoder.cpp:209-221`), `OrientationTracker::updateMagnetometer` with a calibration fit (`OrientationTracker.h:129`, `308`, `375`) and magnetometer fields in `g_state` and the state JSON (`main.mm:34-35`, `1148-1154`). Two points that stand regardless of that work: (a) the DualSense input report carries no magnetometer field, so heading correction can only benefit the gyro mouse/stick path and anything SDL clients derive from gyro remains gyro-only; (b) the zero-means-off heuristic at `JoyConDecoder.cpp:219` (`mag.valid = (mag.x | mag.y | mag.z) != 0`) should be confirmed against a capture, since a live sensor can legitimately read exactly zero on one axis but not all three.
- Wake/reconnect: the tree now contains a "standby reconnection" design (`BLEManager.mm:115-127`, `293-345`) that keeps a pending `connectPeripheral:` open for known Joy-Cons via `retrievePeripheralsWithIdentifiers:`, which is CoreBluetooth's native mechanism for directed advertising from a sleeping peripheral and is the right approach for the "stops reconnecting from button presses" symptom. From the files in this review's scope, the daemon-side contributor is U11: shutdown does not flush the orderly disconnect and rumble-off before exit, so a Joy-Con can be left in a state that depends on supervision timeout rather than a clean disconnect; wait for `didDisconnectPeripheral` (bounded, ~500 ms) before stopping the run loop. The daemon-to-dext reconnect behaviour (M2, refuted table row 3) is independent of Joy-Con BLE reconnect.