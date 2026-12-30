#pragma once

#import <Foundation/Foundation.h>
#import <CoreBluetooth/CoreBluetooth.h>
#include <functional>
#include <vector>
#include "JoyConDecoder.h"
#include "NFCReader.h"

// Forward declare the C++ callback type
using JoyConDataCallback = std::function<void(const std::vector<uint8_t>&, JoyConSide)>;
using JoyConStatusCallback = std::function<void(JoyConSide, const char *, const char *, const char *)>;
using JoyConTelemetryCallback = std::function<void(JoyConSide, const char *, const char *, const char *)>;
using JoyConNFCCallback = std::function<void(const NFCReader::Event &)>;
// Factory stick calibration decoded from the controller; `valid` false when
// the read failed, so the learned centre stays in use.
using JoyConStickCalibrationCallback = std::function<void(JoyConSide, const StickFactoryCalibration &)>;

@interface BLEManager : NSObject <CBCentralManagerDelegate, CBPeripheralDelegate>

@property (nonatomic, strong) CBCentralManager *centralManager;
@property (nonatomic, strong) NSMutableArray<CBPeripheral *> *discoveredPeripherals;

// C++ callback for data
- (void)setDataCallback:(JoyConDataCallback)callback;
- (void)setStatusCallback:(JoyConStatusCallback)callback;
- (void)setTelemetryCallback:(JoyConTelemetryCallback)callback;
- (void)setNFCCallback:(JoyConNFCCallback)callback;

// Control methods
- (void)startScanning;
- (void)stopScanning;
- (void)disconnect;
// When off, a controller that disconnects is not reconnected until the next
// explicit scan. Recoveries started by the internal watchdog always reconnect.
- (void)setAutoReconnectEnabled:(BOOL)enabled;
// Whether any Joy-Con is connected right now.
- (BOOL)hasConnectedJoyCon;
// Like disconnect, then calls `completion` once every Joy-Con has reported
// disconnected or `timeout` has passed, whichever is first. Shutdown waits on
// this so the rumble-off and the orderly disconnect actually reach the air.
- (void)disconnectThenCall:(void (^)(void))completion timeout:(NSTimeInterval)timeout;
// Reads each connected Joy-Con's factory stick calibration from its SPI flash
// and reports it through the stick calibration callback. Also done on its own
// once a Joy-Con finishes its startup commands.
- (void)requestFactoryStickCalibration;
- (void)setStickCalibrationCallback:(JoyConStickCalibrationCallback)callback;

// Command sending
- (void)sendCommand:(NSData *)commandData;
- (void)initializeIMU;
- (void)setPlayerLED:(uint8_t)ledMask;
- (void)sendPairingVibration;
- (void)setRumbleLowFrequency:(uint8_t)lowFrequency highFrequency:(uint8_t)highFrequency;
- (void)setFindModeLeft:(BOOL)leftActive right:(BOOL)rightActive;
- (void)sendPairingPersistenceCommands;

// NFC, on the right Joy-Con. NO when it is not connected.
- (BOOL)startNFCScanning;
- (void)stopNFCScanning;
// Writes userData from page 4 of the tag with this UID, then reads it back.
- (BOOL)writeNFCTag:(const std::vector<uint8_t> &)uid userData:(const std::vector<uint8_t> &)userData;
- (void)cancelNFCWrite;
// Sends one read-only NFC command as given. Only while no scan is running;
// replies show up as "nfc.response" telemetry.
- (BOOL)sendNFCDiagnostic:(uint8_t)subcommand marker:(uint8_t)marker payload:(const std::vector<uint8_t> &)payload;

@end
