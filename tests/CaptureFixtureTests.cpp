// Regression tests over real Joy-Con 2 captures in tests/fixtures/.
//
// Each fixture is one BLE input report per line, `<uptime ns> <L|R> <hex>`,
// recorded with the daemon's captureIMU command (see tests/fixtures/README.md).
// The decoder and the orientation tracker are run over the packets exactly as
// the daemon would run them, and the facts the fixtures establish (layout,
// timing, button bits, sensor sanity, tracker convergence) are asserted.
// Everything here is replayed from the controller's own clock; nothing reads
// the wall clock.

#include "JoyConDecoder.h"
#include "OrientationTracker.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#ifndef JOYCON_FIXTURES_DIR
#error "JOYCON_FIXTURES_DIR must point at tests/fixtures"
#endif

namespace {

int failures = 0;

void Expect(bool condition, const std::string &message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        ++failures;
    }
}

std::string Str(double v) {
    std::ostringstream out;
    out << v;
    return out.str();
}

struct Packet {
    uint64_t ns = 0;
    std::vector<uint8_t> bytes;
};

struct Capture {
    std::string name;
    std::vector<Packet> left;
    std::vector<Packet> right;

    const std::vector<Packet> &side(JoyConSide s) const {
        return s == JoyConSide::Left ? left : right;
    }
};

const char *SideName(JoyConSide s) { return s == JoyConSide::Left ? "left" : "right"; }

// A fixture is a few thousand lines; refuse anything that is clearly not one
// rather than reading an arbitrary file into memory.
constexpr size_t kMaxLines = 200000;
constexpr size_t kMaxLineLength = 4096;

int HexNibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// Loads a fixture or exits: a missing or malformed fixture is a broken test
// setup, not a failing assertion, and nothing below is meaningful without it.
Capture LoadCapture(const std::string &fileName) {
    const std::string path = std::string(JOYCON_FIXTURES_DIR) + "/" + fileName;
    std::ifstream in(path);
    if (!in) {
        std::cerr << "FAIL: cannot open fixture " << path << '\n';
        std::exit(1);
    }
    Capture capture;
    capture.name = fileName;
    std::string line;
    size_t lineNumber = 0;
    while (std::getline(in, line)) {
        ++lineNumber;
        if (lineNumber > kMaxLines || line.size() > kMaxLineLength) {
            std::cerr << "FAIL: " << path << ":" << lineNumber << " is not a capture fixture\n";
            std::exit(1);
        }
        if (line.empty()) continue;
        std::istringstream fields(line);
        uint64_t ns = 0;
        std::string side, hex;
        if (!(fields >> ns >> side >> hex) || (side != "L" && side != "R") || hex.size() % 2 != 0) {
            std::cerr << "FAIL: " << path << ":" << lineNumber << " malformed: " << line << '\n';
            std::exit(1);
        }
        Packet packet;
        packet.ns = ns;
        packet.bytes.reserve(hex.size() / 2);
        for (size_t i = 0; i < hex.size(); i += 2) {
            const int hi = HexNibble(hex[i]), lo = HexNibble(hex[i + 1]);
            if (hi < 0 || lo < 0) {
                std::cerr << "FAIL: " << path << ":" << lineNumber << " bad hex: " << line << '\n';
                std::exit(1);
            }
            packet.bytes.push_back(static_cast<uint8_t>((hi << 4) | lo));
        }
        (side == "L" ? capture.left : capture.right).push_back(std::move(packet));
    }
    if (capture.left.empty() || capture.right.empty()) {
        std::cerr << "FAIL: " << path << " has no packets for one side (left " << capture.left.size()
                  << ", right " << capture.right.size() << ")\n";
        std::exit(1);
    }
    return capture;
}

uint32_t ReadLE32(const std::vector<uint8_t> &b, size_t offset) {
    return uint32_t(b[offset]) | (uint32_t(b[offset + 1]) << 8) | (uint32_t(b[offset + 2]) << 16)
         | (uint32_t(b[offset + 3]) << 24);
}

// Controller header clock, ms, bytes 0..3.
uint32_t HeaderMs(const Packet &p) { return ReadLE32(p.bytes, 0x00); }
// Controller sensor clock, us, bytes 0x2A..0x2D.
uint32_t SensorUs(const Packet &p) { return ReadLE32(p.bytes, 0x2A); }

// Seconds since the first packet of the same side, from the host ns column.
double SecondsSinceStart(const std::vector<Packet> &packets, size_t i) {
    return (double(packets[i].ns) - double(packets[0].ns)) / 1e9;
}

template <typename T>
T Median(std::vector<T> values) {
    if (values.empty()) return T();
    std::sort(values.begin(), values.end());
    return values[values.size() / 2];
}

// Differences of a 32-bit clock, wrap-safe, as signed values.
std::vector<long long> ClockDeltas(const std::vector<Packet> &packets, uint32_t (*clock)(const Packet &)) {
    std::vector<long long> deltas;
    deltas.reserve(packets.size());
    for (size_t i = 1; i < packets.size(); ++i) {
        deltas.push_back(static_cast<int32_t>(clock(packets[i]) - clock(packets[i - 1])));
    }
    return deltas;
}

// Every packet is a 63-byte report and both controller clocks advance at the
// 30 ms report period.
void CheckLayoutAndTiming(const Capture &c, JoyConSide side) {
    const auto &packets = c.side(side);
    const std::string where = c.name + " " + SideName(side);

    size_t wrongSize = 0;
    for (const auto &p : packets) wrongSize += p.bytes.size() != 63;
    Expect(wrongSize == 0, where + ": " + Str(double(wrongSize)) + " packets are not 63 bytes");

    const auto ms = ClockDeltas(packets, HeaderMs);
    const auto us = ClockDeltas(packets, SensorUs);
    Expect(std::all_of(ms.begin(), ms.end(), [](long long d) { return d > 0; }),
           where + ": header ms clock does not advance on every packet");
    Expect(std::all_of(us.begin(), us.end(), [](long long d) { return d > 0; }),
           where + ": sensor us clock does not advance on every packet");
    const long long medianMs = Median(ms);
    const long long medianUs = Median(us);
    Expect(medianMs == 30, where + ": median header ms delta is " + Str(double(medianMs)) + ", expected 30");
    Expect(medianUs >= 29000 && medianUs <= 31000,
           where + ": median sensor us delta is " + Str(double(medianUs)) + ", expected 29000..31000");
}

void CheckNoButtons(const Capture &c, JoyConSide side) {
    const auto &packets = c.side(side);
    for (size_t i = 0; i < packets.size(); ++i) {
        const uint32_t word = ExtractButtonState(packets[i].bytes, side);
        if (word != 0) {
            std::ostringstream msg;
            msg << c.name << " " << SideName(side) << ": button word 0x" << std::hex << word
                << " set at packet " << std::dec << i << " (" << SecondsSinceStart(packets, i) << " s) at rest";
            Expect(false, msg.str());
            return;
        }
    }
}

// The same report with the stick bytes replaced, used to tell "calibrated but
// inside the deadzone" from "not calibrated yet": both decode to zero output.
std::vector<uint8_t> WithStickRaw(std::vector<uint8_t> report, JoyConSide side, int rawX, int rawY) {
    const size_t o = side == JoyConSide::Left ? 10 : 13;
    report[o] = static_cast<uint8_t>(rawX & 0xFF);
    report[o + 1] = static_cast<uint8_t>(((rawX >> 8) & 0x0F) | ((rawY & 0x0F) << 4));
    report[o + 2] = static_cast<uint8_t>((rawY >> 4) & 0xFF);
    return report;
}

// The learned centre is in place within 40 packets and the stick at rest then
// stays inside a small deadzone for the whole capture.
void CheckStickAtRest(const Capture &c, JoyConSide side) {
    const auto &packets = c.side(side);
    const std::string where = c.name + " " + SideName(side);
    constexpr size_t kCalibrationDeadline = 40;
    constexpr int kRestLimit = 2000;

    ResetStickCalibration();
    int worstX = 0, worstY = 0;
    size_t firstOutside = packets.size();
    for (size_t i = 0; i < packets.size(); ++i) {
        const StickData stick = DecodeJoystick(packets[i].bytes, side, JoyConOrientation::Upright);
        if (i == kCalibrationDeadline - 1) {
            // A full deflection decodes to non-zero only once the centre is learned.
            const StickData probe = DecodeJoystick(WithStickRaw(packets[i].bytes, side, 2048 + 1000, 2048),
                                                   side, JoyConOrientation::Upright);
            Expect(probe.x != 0, where + ": stick centre not calibrated by packet " + Str(double(kCalibrationDeadline)));
        }
        if (i >= kCalibrationDeadline) {
            worstX = std::max(worstX, std::abs(int(stick.x)));
            worstY = std::max(worstY, std::abs(int(stick.y)));
            if (firstOutside == packets.size() && (std::abs(int(stick.x)) >= kRestLimit || std::abs(int(stick.y)) >= kRestLimit)) {
                firstOutside = i;
            }
        }
    }
    Expect(firstOutside == packets.size(),
           where + ": stick at rest left the deadzone at packet " + Str(double(firstOutside))
               + " (worst |x| " + Str(worstX) + ", |y| " + Str(worstY) + ")");
}

void CheckMagnetometerValid(const Capture &c, JoyConSide side) {
    const auto &packets = c.side(side);
    size_t invalid = 0;
    for (const auto &p : packets) invalid += !DecodeMagnetometer(p.bytes).valid;
    Expect(invalid == 0, c.name + " " + SideName(side) + ": magnetometer invalid on " + Str(double(invalid)) + " packets");
}

// With the controller at rest, every magnetometer axis stays within a few
// counts of its median once the capture has settled.
void CheckMagnetometerSteady(const Capture &c, JoyConSide side, double fromSeconds, int tolerance) {
    const auto &packets = c.side(side);
    std::vector<int> axis[3];
    for (size_t i = 0; i < packets.size(); ++i) {
        if (SecondsSinceStart(packets, i) < fromSeconds) continue;
        const MagnetometerData mag = DecodeMagnetometer(packets[i].bytes);
        axis[0].push_back(mag.x);
        axis[1].push_back(mag.y);
        axis[2].push_back(mag.z);
    }
    Expect(axis[0].size() > 100, c.name + ": too few magnetometer samples after " + Str(fromSeconds) + " s");
    const char names[] = {'x', 'y', 'z'};
    for (int a = 0; a < 3; ++a) {
        const int median = Median(axis[a]);
        int worst = 0;
        for (int v : axis[a]) worst = std::max(worst, std::abs(v - median));
        Expect(worst <= tolerance,
               c.name + " " + SideName(side) + ": magnetometer " + names[a] + " strays " + Str(worst)
                   + " counts from its median " + Str(median) + " (limit " + Str(tolerance) + ")");
    }
}

void CheckBatteryAndGravity(const Capture &c, JoyConSide side) {
    const auto &packets = c.side(side);
    const std::string where = c.name + " " + SideName(side);
    size_t badVoltage = 0, nearOneG = 0;
    float minVoltage = 1e9f, maxVoltage = -1e9f;
    for (const auto &p : packets) {
        const BatteryData battery = DecodeBattery(p.bytes);
        minVoltage = std::min(minVoltage, battery.voltage);
        maxVoltage = std::max(maxVoltage, battery.voltage);
        badVoltage += !(battery.voltageValid && battery.voltage >= 3.0f && battery.voltage <= 4.5f);
        const MotionData motion = DecodeMotion(p.bytes, side);
        const float g = std::sqrt(motion.accelX * motion.accelX + motion.accelY * motion.accelY
                                  + motion.accelZ * motion.accelZ);
        nearOneG += g >= 0.9f && g <= 1.1f;
    }
    Expect(badVoltage == 0, where + ": battery voltage outside 3.0..4.5 V on " + Str(double(badVoltage))
                                + " packets (saw " + Str(minVoltage) + ".." + Str(maxVoltage) + ")");
    const double fraction = double(nearOneG) / double(packets.size());
    Expect(fraction >= 0.95, where + ": accel magnitude within 0.9..1.1 G on only " + Str(fraction * 100) + "% of packets");
}

// One button held down over [start, end) seconds after the side's first
// packet, measured from the capture: the first packet with the bit set, and
// the first packet with it clear again.
struct PressWindow {
    uint32_t mask;
    const char *name;
    double start;
    double end;
};

// Every packet's button word must be exactly the union of the presses active
// at its time; a bit may be either way only within `margin` of a press edge.
void CheckButtonWindows(const Capture &c, JoyConSide side, const std::vector<PressWindow> &presses, double margin) {
    const auto &packets = c.side(side);
    const std::string where = c.name + " " + SideName(side);
    std::vector<bool> seen(presses.size(), false);
    for (size_t i = 0; i < packets.size(); ++i) {
        const double t = SecondsSinceStart(packets, i);
        const uint32_t word = ExtractButtonState(packets[i].bytes, side);
        uint32_t required = 0, allowed = 0;
        for (size_t p = 0; p < presses.size(); ++p) {
            const PressWindow &w = presses[p];
            if (t >= w.start + margin && t < w.end - margin) required |= w.mask;
            if (t >= w.start - margin && t < w.end + margin) allowed |= w.mask;
            if ((word & w.mask) == w.mask) seen[p] = true;
        }
        if ((word & required) != required || (word & ~allowed) != 0) {
            std::ostringstream msg;
            msg << where << ": button word 0x" << std::hex << word << " at " << std::dec << t
                << " s (packet " << i << "); required 0x" << std::hex << required << ", allowed 0x" << allowed;
            Expect(false, msg.str());
            return;
        }
    }
    for (size_t p = 0; p < presses.size(); ++p) {
        Expect(seen[p], where + ": " + presses[p].name + " never pressed");
    }
}

struct ReplayResult {
    bool validAfterFirst = false;
    bool allFinite = true;
    double worstNormError = 0;
    bool magnetometerCalibratedOnce = false;
    double finalTiltErrorDegrees = 0;
    double biasX = 0, biasY = 0, biasZ = 0;
    double gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
};

// Mean gyro over the 66 packets (about 2 s) whose rates vary least: the rest
// calibration the daemon would have taken.
void EstimateGyroBias(const std::vector<Packet> &packets, JoyConSide side, double &bx, double &by, double &bz) {
    constexpr size_t kWindow = 66;
    std::vector<MotionData> motion;
    motion.reserve(packets.size());
    for (const auto &p : packets) motion.push_back(DecodeMotion(p.bytes, side));
    if (motion.size() < kWindow) {
        std::cerr << "FAIL: fewer than " << kWindow << " packets for a gyro bias estimate\n";
        std::exit(1);
    }
    double bestVariance = 1e300;
    for (size_t start = 0; start + kWindow <= motion.size(); ++start) {
        double sum[3] = {0, 0, 0}, sumSq[3] = {0, 0, 0};
        for (size_t i = start; i < start + kWindow; ++i) {
            const double g[3] = {motion[i].gyroX, motion[i].gyroY, motion[i].gyroZ};
            for (int a = 0; a < 3; ++a) {
                sum[a] += g[a];
                sumSq[a] += g[a] * g[a];
            }
        }
        double variance = 0;
        for (int a = 0; a < 3; ++a) {
            const double mean = sum[a] / kWindow;
            variance += sumSq[a] / kWindow - mean * mean;
        }
        if (variance < bestVariance) {
            bestVariance = variance;
            bx = sum[0] / kWindow;
            by = sum[1] / kWindow;
            bz = sum[2] / kWindow;
        }
    }
}

ReplayResult ReplayTracker(const std::vector<Packet> &packets, JoyConSide side) {
    ReplayResult r;
    EstimateGyroBias(packets, side, r.gyroBiasX, r.gyroBiasY, r.gyroBiasZ);

    OrientationTracker tracker;
    MotionData last{};
    for (size_t i = 0; i < packets.size(); ++i) {
        double dt = 0;
        if (i > 0) {
            dt = static_cast<int32_t>(HeaderMs(packets[i]) - HeaderMs(packets[i - 1])) / 1000.0;
            if (dt < 0 || dt > 5.0) dt = 0.03;
        }
        last = DecodeMotion(packets[i].bytes, side);
        tracker.update(last.gyroX - r.gyroBiasX, last.gyroY - r.gyroBiasY, last.gyroZ - r.gyroBiasZ,
                       last.accelX, last.accelY, last.accelZ, dt);
        const MagnetometerData mag = DecodeMagnetometer(packets[i].bytes);
        if (mag.valid) tracker.updateMagnetometer(mag.x, mag.y, mag.z, dt);

        if (i == 0) r.validAfterFirst = tracker.valid();
        const double w = tracker.w(), x = tracker.x(), y = tracker.y(), z = tracker.z();
        if (!std::isfinite(w) || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
            r.allFinite = false;
            break;
        }
        r.worstNormError = std::max(r.worstNormError, std::fabs(std::sqrt(w * w + x * x + y * y + z * z) - 1.0));
        r.magnetometerCalibratedOnce = r.magnetometerCalibratedOnce || tracker.magnetometerCalibrated();
    }

    // World up in the body frame is the last row of the body-to-world
    // rotation; at rest the accelerometer measures the same direction.
    const double w = tracker.w(), x = tracker.x(), y = tracker.y(), z = tracker.z();
    const double ux = 2 * (x * z - w * y), uy = 2 * (y * z + w * x), uz = 1 - 2 * (x * x + y * y);
    const double a = std::sqrt(double(last.accelX) * last.accelX + double(last.accelY) * last.accelY
                               + double(last.accelZ) * last.accelZ);
    const double dot = (ux * last.accelX + uy * last.accelY + uz * last.accelZ) / a;
    r.finalTiltErrorDegrees = std::acos(std::clamp(dot, -1.0, 1.0)) * 180.0 / M_PI;
    r.biasX = tracker.biasX();
    r.biasY = tracker.biasY();
    r.biasZ = tracker.biasZ();
    return r;
}

void CheckTracker(const Capture &c, JoyConSide side, bool expectMagnetometerCalibrated) {
    const std::string where = c.name + " " + SideName(side);
    const ReplayResult r = ReplayTracker(c.side(side), side);
    Expect(r.validAfterFirst, where + ": tracker not valid after the first packet");
    Expect(r.allFinite, where + ": quaternion became non-finite");
    Expect(r.worstNormError <= 1e-6, where + ": quaternion norm strayed by " + Str(r.worstNormError));
    Expect(r.finalTiltErrorDegrees < 5.0,
           where + ": final tilt is " + Str(r.finalTiltErrorDegrees) + " degrees from the accelerometer");
    Expect(std::fabs(r.biasX) < 0.5 && std::fabs(r.biasY) < 0.5 && std::fabs(r.biasZ) < 0.5,
           where + ": learned gyro bias (" + Str(r.biasX) + ", " + Str(r.biasY) + ", " + Str(r.biasZ)
               + ") deg/s exceeds 0.5");
    if (expectMagnetometerCalibrated) {
        Expect(r.magnetometerCalibratedOnce, where + ": magnetometer never calibrated");
    }
}

void TestRestCapture() {
    const Capture rest = LoadCapture("capture-2026-12-29-rest.txt");
    SetStickTuning(0.08f, 1.0f);
    for (JoyConSide side : {JoyConSide::Left, JoyConSide::Right}) {
        CheckLayoutAndTiming(rest, side);
        CheckNoButtons(rest, side);
        CheckStickAtRest(rest, side);
        CheckMagnetometerValid(rest, side);
        CheckBatteryAndGravity(rest, side);
    }
    // Only the left Joy-Con lies perfectly still (the right one reads up to
    // 30 counts of spread on X across the same span).
    CheckMagnetometerSteady(rest, JoyConSide::Left, 3.0, 10);
}

void TestButtonsAndRotationCapture() {
    const Capture capture = LoadCapture("capture-2026-12-29-buttons-rotation.txt");
    constexpr double kEdgeMargin = 0.1;   // seconds; the edges are known to one 30 ms report
    const double rightEnd = SecondsSinceStart(capture.right, capture.right.size() - 1) + 1.0;

    // Seconds after the side's first packet, read from the capture itself.
    const std::vector<PressWindow> leftPresses = {
        {BTN_LEFT_MINUS, "Minus", 2.79, 4.80},
        {BTN_LEFT_CAPTURE, "Capture", 10.20, 12.24},
        {BTN_LEFT_L3, "L3", 17.73, 19.47},
        {BTN_LEFT_SLL, "SL", 24.81, 26.19},
        {BTN_LEFT_SRL, "SR", 27.72, 29.70},
    };
    const std::vector<PressWindow> rightPresses = {
        {BTN_RIGHT_PLUS, "Plus", 6.36, 8.52},
        {BTN_RIGHT_HOME, "Home", 13.62, 15.84},
        {BTN_RIGHT_R3, "R3", 21.09, 23.01},
        {BTN_RIGHT_SLR, "SL", 31.47, 33.21},
        {BTN_RIGHT_SRR, "SR", 34.47, 36.33},
        {BTN_RIGHT_R, "R (brushed while pressing SR)", 34.53, 35.07},
        {BTN_RIGHT_A, "A", 37.29, 38.85},
        {BTN_RIGHT_X, "X (held to the end)", 39.75, rightEnd},
    };

    for (JoyConSide side : {JoyConSide::Left, JoyConSide::Right}) {
        CheckLayoutAndTiming(capture, side);
    }
    CheckButtonWindows(capture, JoyConSide::Left, leftPresses, kEdgeMargin);
    CheckButtonWindows(capture, JoyConSide::Right, rightPresses, kEdgeMargin);
    CheckTracker(capture, JoyConSide::Left, false);
    CheckTracker(capture, JoyConSide::Right, true);
}

} // namespace

int main() {
    TestRestCapture();
    TestButtonsAndRotationCapture();

    if (failures != 0) {
        std::cerr << failures << " capture fixture test(s) failed\n";
        return 1;
    }

    std::cout << "All capture fixture tests passed\n";
    return 0;
}
