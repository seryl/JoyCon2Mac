// Checks the gyro-to-right-stick shaping: no output from noise, no jump at the
// activation threshold, jitter damped at slow rates, no lag at fast rates, and
// a smoothing window sized in time so the report rate does not change it.

#include "GyroStickShaper.h"

#include <cmath>
#include <iostream>
#include <string>

namespace {

int failures = 0;

void Expect(bool condition, const std::string &message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        ++failures;
    }
}

// Report steps on the controller's clock. The Joy-Con 2 reports at ~33 Hz;
// 62 Hz is the rate the smoothing was first tuned at.
constexpr double kStep62Hz = 1.0 / 62.0;
constexpr double kStep33Hz = 1.0 / 33.0;
// Samples the ~130 ms window holds at each rate: floor(0.13 * rate).
constexpr int kWindowAt62Hz = 8;
constexpr int kWindowAt33Hz = 4;

double Magnitude(GyroStickShaper &shaper, double x, double y, int repeats = 1,
                 double dt = kStep62Hz) {
    GyroStickSettings settings;
    double outX = 0, outY = 0;
    for (int i = 0; i < repeats; ++i) shaper.process(x, y, dt, settings, outX, outY);
    return std::hypot(outX, outY);
}

void TestNoiseGivesNoOutput() {
    GyroStickShaper shaper;
    Expect(Magnitude(shaper, 0.5, 0.3, 20) == 0.0, "rates under the activation rate stay at zero");
}

void TestNoJumpAtActivation() {
    // Just past the activation rate the output must be tiny, not the 12% floor.
    GyroStickShaper shaper;
    const double justPast = GyroStickShaper::kActivationRate + 0.05;
    const double out = Magnitude(shaper, justPast, 0, kWindowAt62Hz);
    Expect(out > 0.0 && out < 0.02, "output fades in just past activation (got " + std::to_string(out) + ")");

    GyroStickShaper ramped;
    const double pastRamp = GyroStickShaper::kActivationRate + GyroStickShaper::kRampWidth + 0.1;
    const double full = Magnitude(ramped, pastRamp, 0, kWindowAt62Hz);
    Expect(full >= 0.12, "full minimum output once past the ramp (got " + std::to_string(full) + ")");
}

void TestSlowJitterIsDamped() {
    // Alternating +/- 3 deg/s noise (below the smoothing tier) averages away,
    // at either report rate.
    for (double dt : {kStep62Hz, kStep33Hz}) {
        GyroStickShaper shaper;
        GyroStickSettings settings;
        double outX = 0, outY = 0, worst = 0;
        for (int i = 0; i < 40; ++i) {
            shaper.process(i % 2 ? 3.0 : -3.0, 0, dt, settings, outX, outY);
            if (i >= kWindowAt62Hz) worst = std::max(worst, std::abs(outX));
        }
        Expect(worst == 0.0, "slow alternating jitter is averaged out at dt " + std::to_string(dt)
                             + " (worst " + std::to_string(worst) + ")");
    }
}

void TestFastTurnHasNoLag() {
    // A sudden fast turn after rest reaches its full value on the first packet.
    GyroStickShaper shaper;
    Magnitude(shaper, 0, 0, kWindowAt62Hz);
    const double out = Magnitude(shaper, 180.0, 0);
    Expect(std::abs(out - 1.0) < 1e-9, "fast turn maps straight to full deflection (got " + std::to_string(out) + ")");
}

void TestDirectionPreserved() {
    GyroStickShaper shaper;
    GyroStickSettings settings;
    double outX = 0, outY = 0;
    shaper.process(-60.0, 30.0, kStep62Hz, settings, outX, outY);
    Expect(outX < 0 && outY > 0 && std::abs(outX / outY + 2.0) < 1e-6, "direction follows the rate vector");
}

void TestResetClearsHistory() {
    GyroStickShaper shaper;
    Magnitude(shaper, 3.0, 0, kWindowAt62Hz);
    shaper.reset();
    Expect(Magnitude(shaper, 0, 0) == 0.0, "reset forgets earlier motion");
}

void TestWindowIsSizedInTimeNotPackets() {
    // The same ~130 ms of history at both rates: 8 packets at 62 Hz, 4 at
    // 33 Hz. A packet-count window tuned at 62 Hz would have been ~240 ms at
    // the clock's real 33 Hz, with twice the lag.
    GyroStickShaper at62, at33;
    Magnitude(at62, 3.0, 0, 20, kStep62Hz);
    Magnitude(at33, 3.0, 0, 20, kStep33Hz);
    Expect(at62.windowSamples() == kWindowAt62Hz,
           "62 Hz window holds 8 samples (got " + std::to_string(at62.windowSamples()) + ")");
    Expect(at33.windowSamples() == kWindowAt33Hz,
           "33 Hz window holds 4 samples (got " + std::to_string(at33.windowSamples()) + ")");

    // So a slow rate (fully averaged) settles to its final output in the same
    // TIME at both rates: within one window after the step.
    const double slow = 3.0;   // below the smoothing tier: 100% averaged
    GyroStickShaper settled;
    const double target = Magnitude(settled, slow, 0, 20, kStep62Hz);
    Expect(target > 0.12, "a steady slow rate is output once settled (got " + std::to_string(target) + ")");

    GyroStickShaper step62, step33;
    Magnitude(step62, 0, 0, 20, kStep62Hz);
    Magnitude(step33, 0, 0, 20, kStep33Hz);
    const double after62 = Magnitude(step62, slow, 0, kWindowAt62Hz, kStep62Hz);
    const double after33 = Magnitude(step33, slow, 0, kWindowAt33Hz, kStep33Hz);
    Expect(std::abs(after62 - target) < 1e-9,
           "62 Hz: settled one window after the step (got " + std::to_string(after62) + ")");
    Expect(std::abs(after33 - target) < 1e-9,
           "33 Hz: settled one window after the step (got " + std::to_string(after33) + ")");
    // Half a window in, both are still blending the zeros in: the same
    // fraction of the way at both rates.
    GyroStickShaper half62, half33;
    Magnitude(half62, 0, 0, 20, kStep62Hz);
    Magnitude(half33, 0, 0, 20, kStep33Hz);
    GyroStickSettings settings;
    double x62 = 0, x33 = 0, y = 0;
    for (int i = 0; i < kWindowAt62Hz / 2; ++i) half62.process(slow, 0, kStep62Hz, settings, x62, y);
    for (int i = 0; i < kWindowAt33Hz / 2; ++i) half33.process(slow, 0, kStep33Hz, settings, x33, y);
    Expect(std::abs(x62 - x33) < 1e-9 && x62 < target,
           "half a window in, both rates are equally far along (62 Hz " + std::to_string(x62)
           + ", 33 Hz " + std::to_string(x33) + ")");
}

void TestUnknownStepForgetsHistory() {
    // dt <= 0 means the gap to the previous sample is unknown (first packet
    // after a stall, or the clock controller changed): the old samples are
    // not averaged across the hole.
    GyroStickShaper shaper;
    Magnitude(shaper, 3.0, 0, 20, kStep62Hz);
    GyroStickSettings settings;
    double x = 0, y = 0;
    shaper.process(0, 0, 0.0, settings, x, y);
    Expect(shaper.windowSamples() == 1, "an unknown step starts the window over (got "
                                        + std::to_string(shaper.windowSamples()) + ")");
    Expect(x == 0.0 && y == 0.0, "nothing of the earlier motion is averaged in");
}

void TestCapacityBoundsTheWindow() {
    // At an implausibly fast report rate the window is capped by the ring
    // buffer, never by growing it.
    GyroStickShaper shaper;
    Magnitude(shaper, 3.0, 0, 100, 0.001);
    Expect(shaper.windowSamples() == GyroStickShaper::kCapacity,
           "window never exceeds the buffer capacity (got " + std::to_string(shaper.windowSamples()) + ")");
    Expect(GyroStickShaper::kWindowSeconds / GyroStickShaper::kCapacity < kStep33Hz / 2,
           "capacity leaves headroom well past the Joy-Con report rate");
}

// --- Tilt mode ---------------------------------------------------------------

double TiltStep(GyroTiltStick &stick, double x, double y, double seconds, double &outX, double &outY) {
    GyroTiltSettings settings;   // 20 deg full tilt
    const double dt = 1.0 / 62.0;
    for (double t = 0; t < seconds - 1e-9; t += dt) stick.process(x, y, dt, settings, outX, outY);
    return std::hypot(outX, outY);
}

void TestTiltHoldsAfterTurningStops() {
    GyroTiltStick stick;
    double x = 0, y = 0;
    TiltStep(stick, 20.0, 0, 0.5, x, y);                // turn right 10 deg
    const double moving = x;
    const double held = TiltStep(stick, 0, 0, 2.0, x, y);  // then hold still for 2 s
    Expect(moving > 0.4 && std::abs(held - moving) < 1e-9,
           "stick stays deflected while the tilt is held (moving " + std::to_string(moving)
           + ", held " + std::to_string(held) + ")");
}

void TestTiltBackCenters() {
    GyroTiltStick stick;
    double x = 0, y = 0;
    TiltStep(stick, 20.0, 10.0, 0.5, x, y);
    const double back = TiltStep(stick, -20.0, -10.0, 0.5, x, y);
    Expect(back == 0.0, "tilting back to the start centres the stick");
}

void TestTiltClampsSoReturnIsImmediate() {
    GyroTiltStick stick;
    double x = 0, y = 0;
    TiltStep(stick, 100.0, 0, 1.0, x, y);               // 100 deg: far past full tilt
    Expect(std::abs(x - 1.0) < 1e-9, "past full tilt gives a full stick");
    TiltStep(stick, -100.0, 0, 0.1, x, y);              // back 10 deg
    Expect(x < 0.6, "coming back from over-tilt responds at once (got " + std::to_string(x) + ")");
}

void TestTiltDeadzoneAbsorbsTremor() {
    GyroTiltStick stick;
    GyroTiltSettings settings;
    double x = 0, y = 0, worst = 0;
    for (int i = 0; i < 120; ++i) {                     // +/-15 deg/s tremor at 8 Hz
        stick.process(std::sin(i * 0.8) * 15.0, 0, 1.0 / 62.0, settings, x, y);
        worst = std::max(worst, std::hypot(x, y));
    }
    Expect(worst == 0.0, "hand tremor at centre gives no output (worst " + std::to_string(worst) + ")");
}

void TestTiltResetRecenters() {
    GyroTiltStick stick;
    double x = 0, y = 0;
    TiltStep(stick, 20.0, 0, 0.5, x, y);
    stick.reset();
    Expect(TiltStep(stick, 0, 0, 0.1, x, y) == 0.0, "reset makes the current orientation centre");
}

}  // namespace

int main() {
    TestNoiseGivesNoOutput();
    TestNoJumpAtActivation();
    TestSlowJitterIsDamped();
    TestFastTurnHasNoLag();
    TestDirectionPreserved();
    TestResetClearsHistory();
    TestWindowIsSizedInTimeNotPackets();
    TestUnknownStepForgetsHistory();
    TestCapacityBoundsTheWindow();
    TestTiltHoldsAfterTurningStops();
    TestTiltBackCenters();
    TestTiltClampsSoReturnIsImmediate();
    TestTiltDeadzoneAbsorbsTremor();
    TestTiltResetRecenters();
    if (failures == 0) std::cout << "GyroStickShaper tests passed\n";
    return failures == 0 ? 0 : 1;
}
