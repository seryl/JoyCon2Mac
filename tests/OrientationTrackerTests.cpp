#include "OrientationTracker.h"

#include <cstdlib>
#include <functional>
#include <iostream>

namespace {
struct Quat { double w, x, y, z; };
struct Vec { double x, y, z; };

Quat Mul(Quat a, Quat b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
Quat Conj(Quat q) { return {q.w, -q.x, -q.y, -q.z}; }
Quat Axis(double x, double y, double z, double degrees) {
    const double h = degrees * M_PI / 360.0;
    return {std::cos(h), x * std::sin(h), y * std::sin(h), z * std::sin(h)};
}
Vec Rotate(Quat q, Vec v) {
    const Quat r = Mul(Mul(q, {0, v.x, v.y, v.z}), Conj(q));
    return {r.x, r.y, r.z};
}
// Heading (left positive), then roll (right edge down), then pitch (top up).
Quat Pose(double pitch, double roll, double yaw) {
    return Mul(Axis(0, 0, 1, yaw), Mul(Axis(0, 1, 0, roll), Axis(1, 0, 0, pitch)));
}
double AngleBetween(Quat a, Quat b) {
    const double w = std::fabs(Mul(Conj(a), b).w);
    return 2 * std::acos(std::min(1.0, w)) * 180.0 / M_PI;
}
Quat Of(const OrientationTracker &t) { return {t.w(), t.x(), t.y(), t.z()}; }

// Plays a motion to the tracker as an ideal IMU would report it, one report
// every 30 ms like a Joy-Con 2, and returns the final error in degrees.
double Play(OrientationTracker &tracker, const std::function<Quat(double)> &path, double seconds) {
    const double dt = 0.03, h = 1e-4;
    const int steps = static_cast<int>(std::lround(seconds / dt));
    for (int i = 0; i <= steps; ++i) {
        const double t = i * dt;
        Quat d = Mul(Conj(path(t - h)), path(t + h));
        if (d.w < 0) d = {-d.w, -d.x, -d.y, -d.z};
        const double k = 2.0 / (2 * h) * 180.0 / M_PI;
        const Vec up = Rotate(Conj(path(t)), {0, 0, 1});
        tracker.update(d.x * k, d.y * k, d.z * k, up.x, up.y, up.z, i ? dt : 0);
    }
    return AngleBetween(Of(tracker), path(steps * dt));
}

void Check(bool ok, const char *what, double value) {
    if (ok) return;
    std::cerr << "FAIL: " << what << " (" << value << ")\n";
    std::exit(1);
}

void TestFirstReportTakesTiltFromGravity() {
    const double poses[][2] = {{0, 0}, {80, 0}, {-40, 0}, {100, 0}, {0, 50}, {0, -50}};
    for (const auto &p : poses) {
        OrientationTracker t;
        const double error = Play(t, [&](double) { return Pose(p[0], p[1], 0); }, 0);
        Check(error < 0.01, "initial tilt", error);
    }
}

void TestTurnLeftFlatAndUpright() {
    // The upright case is the one the old per-axis sum got wrong: a 40 degree
    // turn read as 7.
    for (double pitch : {0.0, 80.0}) {
        OrientationTracker t;
        const double error = Play(t, [&](double s) {
            return Pose(pitch, 0, 40 * std::min(1.0, s / 3));
        }, 6);
        Check(error < 1, "turn left", error);
    }
}

void TestTiltingInCirclesDoesNotTurnTheHeading() {
    // The old sum gained 270 degrees of false yaw here.
    OrientationTracker t;
    const double error = Play(t, [](double s) {
        return Pose(45 + 35 * std::cos(2 * M_PI * s), 35 * std::sin(2 * M_PI * s), 0);
    }, 6);
    Check(error < 3, "closed tilt loop", error);
}

void TestWrongTiltRecoversWithoutTurningHeading() {
    OrientationTracker t;
    Play(t, [](double s) { return Pose(0, 0, 30 * std::min(1.0, s)); }, 2);
    // Tilt changed with no gyro (reports lost): gravity must bring it back.
    const double error = Play(t, [](double) { return Pose(60, 0, 30); }, 6);
    Check(error < 1, "tilt recovery", error);
}

void TestLongGapLevelsInsteadOfSpinning() {
    OrientationTracker t;
    t.update(0, 0, 0, 0, 0, 1, 0);
    t.update(0, 0, 500, 0, 0, 1, 5.0);
    const double error = AngleBetween(Of(t), {1, 0, 0, 0});
    Check(error < 0.01, "gap must not integrate", error);
}

// The heading in degrees, left positive.
double Heading(const OrientationTracker &t) {
    const Vec right = Rotate(Of(t), {1, 0, 0});
    return std::atan2(right.y, right.x) * 180.0 / M_PI;
}

void TestHeadingHoldsAtRest() {
    // A minute on the desk with 0.5 deg/s of offset left, 30 degrees without
    // the hold, and the vibration a real desk shows.
    OrientationTracker t;
    for (int i = 0; i < 2000; ++i) t.update(0, i % 2 ? 2 : -2, 0.5, 0, 0, i % 3 ? 1 : 1.005, 0.03);
    Check(std::fabs(Heading(t)) < 0.5, "heading at rest", Heading(t));
}

void TestTurnRightAfterRestCounts() {
    OrientationTracker t;
    const double error = Play(t, [](double s) {
        return Pose(0, 0, 30 * (1 - std::cos(M_PI * std::clamp((s - 5) / 0.5, 0.0, 1.0))));
    }, 6);
    Check(error < 1, "turn after rest", error);
}

void TestSlowTurnIsNotRest() {
    OrientationTracker t;
    const double error = Play(t, [](double s) { return Pose(0, 0, 2 * s); }, 30);
    Check(error < 1, "slow turn", error);
}

void TestTiltFollowsGravityAtRest() {
    OrientationTracker t;
    const double error = Play(t, [](double s) { return Pose(0.8 * s, 0, 0); }, 30);
    Check(error < 1, "slow tilt", error);
}

// Plays a motion with a magnetometer. The Earth's field is 500 counts at a
// 50 degree dip, pointing +Y (away from the user); the controller's own
// offset is larger than the field, as the rumble magnets make it. `gyroBias`
// is a zero-rate error left after calibration, deg/s per axis, and
// `fieldScale(t)` scales the Earth's field (a nearby magnet or steel desk).
// Returns the final pose error in degrees.
struct MagOptions {
    bool magnetometer = true;
    double gyroBias[3] = {0, 0, 0};
    std::function<double(double)> fieldScale = [](double) { return 1.0; };
};
double PlayMag(OrientationTracker &tracker, const std::function<Quat(double)> &path, double seconds,
               const MagOptions &options) {
    const double dt = 0.03, h = 1e-4;
    const Vec field = {0, 500 * std::cos(50 * M_PI / 180), -500 * std::sin(50 * M_PI / 180)};
    const Vec offset = {900, -400, 250};
    const int steps = static_cast<int>(std::lround(seconds / dt));
    for (int i = 0; i <= steps; ++i) {
        const double t = i * dt;
        Quat d = Mul(Conj(path(t - h)), path(t + h));
        if (d.w < 0) d = {-d.w, -d.x, -d.y, -d.z};
        const double k = 2.0 / (2 * h) * 180.0 / M_PI;
        const Vec up = Rotate(Conj(path(t)), {0, 0, 1});
        const double step = i ? dt : 0;
        tracker.update(d.x * k + options.gyroBias[0], d.y * k + options.gyroBias[1],
                       d.z * k + options.gyroBias[2], up.x, up.y, up.z, step);
        if (options.magnetometer) {
            const double scale = options.fieldScale(t);
            const Vec body = Rotate(Conj(path(t)), {field.x * scale, field.y * scale, field.z * scale});
            // Two counts of noise, alternating so it averages out like a sensor's.
            const double noise = (i % 2 ? 2 : -2);
            tracker.updateMagnetometer(body.x + offset.x + noise, body.y + offset.y - noise,
                                       body.z + offset.z + noise, step);
        }
    }
    return AngleBetween(Of(tracker), path(steps * dt));
}

// A player aiming: tilting and turning a little all the time, never at rest.
Quat Aiming(double s) {
    return Pose(20 + 25 * std::sin(2 * M_PI * s / 4), 10 * std::sin(2 * M_PI * s / 3),
                30 * std::sin(2 * M_PI * s / 7));
}

void TestMagnetometerRemovesGyroDrift() {
    // Half a degree per second left on the yaw axis: a minute of aiming is
    // thirty degrees off without the magnetometer, and under two with it.
    MagOptions drift;
    drift.gyroBias[2] = 0.5;
    drift.gyroBias[0] = 0.3;
    OrientationTracker without;
    MagOptions gyroOnly = drift;
    gyroOnly.magnetometer = false;
    const double errorWithout = PlayMag(without, Aiming, 60, gyroOnly);
    Check(errorWithout > 10, "gyro alone must drift in this test", errorWithout);
    OrientationTracker with;
    const double errorWith = PlayMag(with, Aiming, 60, drift);
    Check(with.magnetometerCalibrated(), "aiming calibrates the magnetometer", 0);
    Check(with.headingStabilized(), "heading is steered by the magnetometer", 0);
    Check(errorWith < 2, "magnetometer holds the heading", errorWith);
}

void TestMagnetometerIgnoresDisturbance() {
    // A magnet doubles the field for five seconds in the middle. The heading
    // must not follow it, and must still be right at the end.
    OrientationTracker t;
    MagOptions options;
    options.fieldScale = [](double s) { return s > 20 && s < 25 ? 2.0 : 1.0; };
    PlayMag(t, Aiming, 20, options);
    Check(t.magnetometerCalibrated(), "calibrated before the disturbance", 0);
    OrientationTracker control = t;
    MagOptions clean;
    const double during = PlayMag(t, [](double s) { return Aiming(20 + s); }, 5, [&] {
        MagOptions o;
        o.fieldScale = [](double) { return 2.0; };
        return o;
    }());
    Check(during < 1.5, "a disturbed field is left out", during);
    Check(!t.headingStabilized(), "a disturbed sample does not count as stabilised", 0);
    const double after = PlayMag(t, [](double s) { return Aiming(25 + s); }, 10, clean);
    Check(after < 1.5, "steady again once the magnet is gone", after);
    (void)control;
}

void TestMagnetometerRefitsAfterTheFieldChanges() {
    // Moving to a desk where the field is weaker for good: after ten seconds
    // of refusing samples the fit starts over, and the heading is held again
    // from the new field.
    OrientationTracker t;
    MagOptions options;
    PlayMag(t, Aiming, 20, options);
    MagOptions weaker;
    weaker.fieldScale = [](double) { return 0.6; };
    PlayMag(t, [](double s) { return Aiming(20 + s); }, 8, weaker);
    Check(!t.headingStabilized(), "still refusing the new field after eight seconds", 0);
    weaker.gyroBias[2] = 0.5;
    const double error = PlayMag(t, [](double s) { return Aiming(28 + s); }, 40, weaker);
    Check(t.magnetometerCalibrated(), "calibrated again on the new field", 0);
    Check(t.headingStabilized(), "holding the heading again", 0);
    Check(error < 6, "drift is bounded again after the refit", error);
}

void TestBytesThatAreNotAMagnetometerNeverCalibrate() {
    // The wrong report offset: values that wander on their own, unrelated to
    // how the controller is turned. Nothing may be steered by them.
    OrientationTracker t;
    const double dt = 0.03, h = 1e-4;
    uint32_t seed = 12345;
    auto noise = [&] { seed = seed * 1664525u + 1013904223u; return double(seed >> 16) / 65536.0 - 0.5; };
    const int steps = static_cast<int>(60 / dt);
    for (int i = 0; i <= steps; ++i) {
        const double s = i * dt;
        Quat d = Mul(Conj(Aiming(s - h)), Aiming(s + h));
        if (d.w < 0) d = {-d.w, -d.x, -d.y, -d.z};
        const double k = 2.0 / (2 * h) * 180.0 / M_PI;
        const Vec up = Rotate(Conj(Aiming(s)), {0, 0, 1});
        t.update(d.x * k, d.y * k, d.z * k, up.x, up.y, up.z, i ? dt : 0);
        // A battery voltage, a counter and a status byte, say.
        t.updateMagnetometer(3900 + 40 * std::sin(s / 7) + 30 * noise(), (i * 37) % 2000 - 1000,
                             7 + 200 * noise(), i ? dt : 0);
    }
    Check(!t.magnetometerCalibrated(), "unrelated bytes do not calibrate", 0);
    Check(!t.headingStabilized(), "unrelated bytes do not steer the heading", 0);
    const double error = AngleBetween(Of(t), Aiming(steps * dt));
    Check(error < 1, "gyro tracking is untouched by them", error);
}

void TestBiasOnTiltAxisIsLearnedFromGravity() {
    // No magnetometer. A rate error about the body X axis (a tilt axis for
    // this motion) leans the estimate steadily against gravity; the
    // integral term learns it, and the pose error that was there with the
    // proportional term alone goes away.
    OrientationTracker t;
    MagOptions options;
    options.magnetometer = false;
    options.gyroBias[0] = 0.5;
    const double error = PlayMag(t, Aiming, 90, options);
    Check(std::fabs(t.biasX() - 0.5) < 0.1, "x bias learned from gravity", t.biasX());
    Check(std::fabs(t.biasY()) < 0.1 && std::fabs(t.biasZ()) < 0.2, "no bias invented on the other axes", t.biasZ());
    Check(error < 1.5, "pose settles once the bias is learned", error);
}

void TestBiasOnYawAxisIsLearnedFromMagnetometer() {
    // A rate error about world up is invisible to gravity. With the
    // magnetometer it is learned, and once learned the heading holds even
    // when the magnetometer is taken away again.
    OrientationTracker t;
    MagOptions options;
    options.gyroBias[2] = 0.5;
    PlayMag(t, Aiming, 90, options);
    Check(std::fabs(t.biasZ() - 0.5) < 0.15, "z bias learned from the magnetometer", t.biasZ());
    MagOptions gyroOnly = options;
    gyroOnly.magnetometer = false;
    const double error = PlayMag(t, [](double s) { return Aiming(90 + s); }, 30, gyroOnly);
    Check(error < 3, "heading holds for half a minute without the magnetometer", error);
    OrientationTracker control;
    const double uncorrected = PlayMag(control, Aiming, 30, gyroOnly);
    Check(uncorrected > 10, "the control without learning drifts", uncorrected);
}

void TestBigErrorsAreNotLearnedAsBias() {
    // Lost reports: the tilt jumps 60 degrees with no gyro. Gravity levels
    // it back, and the jump must not be learned as a rate.
    OrientationTracker t;
    Play(t, [](double s) { return Pose(0, 0, 30 * std::min(1.0, s)); }, 2);
    Play(t, [](double) { return Pose(60, 0, 30); }, 6);
    Check(std::fabs(t.biasX()) < 0.05 && std::fabs(t.biasY()) < 0.05, "a jump is not bias", t.biasX());
}

void TestSlowTurnUnderRestThresholdIsNotLearnedAsBias() {
    // Turning at 0.8 deg/s reads as rest. The old behaviour (hold, follow
    // gravity) stays, and the bias must stay at zero.
    OrientationTracker t;
    Play(t, [](double s) { return Pose(0.8 * s, 0, 0); }, 30);
    Check(std::fabs(t.biasX()) < 0.05, "slow tilt is not learned as bias", t.biasX());
    OrientationTracker y;
    Play(y, [](double s) { return Pose(0, 0, 0.8 * s); }, 30);
    Check(std::fabs(y.biasZ()) < 0.05, "slow yaw turn is not learned as bias", y.biasZ());
}

void TestMagnetometerNeedsTurningToCalibrate() {
    // Flat on the table, turning about Z only, the field's vertical part and
    // the offset's cannot be told apart: no calibration, and the gyro-only
    // behaviour is unchanged (the turn is still tracked).
    OrientationTracker t;
    MagOptions options;
    const double error = PlayMag(t, [](double s) { return Pose(0, 0, 40 * std::sin(2 * M_PI * s / 5)); }, 30, options);
    Check(!t.magnetometerCalibrated(), "turning about one axis does not calibrate", 0);
    Check(!t.headingStabilized(), "not stabilised without calibration", 0);
    Check(error < 1, "gyro tracking unchanged without calibration", error);
}

void TestMagnetometerAtRestIsHarmless() {
    OrientationTracker t;
    MagOptions options;
    options.gyroBias[2] = 0.5;
    const double error = PlayMag(t, [](double) { return Pose(30, 0, 0); }, 20, options);
    Check(error < 0.5, "no motion, no change", error);
    Check(std::isfinite(t.w()) && std::isfinite(t.z()), "finite at rest", t.w());
}

void TestMagnetometerBeforeTrackingIsIgnored() {
    OrientationTracker t;
    t.updateMagnetometer(100, 200, 300, 0.03);
    Check(!t.valid() && !t.magnetometerCalibrated(), "magnetometer alone does not start tracking", 0);
}

void TestNoDataStaysInvalid() {
    OrientationTracker t;
    t.update(0, 0, 0, 0, 0, 0, 0.03);
    Check(!t.valid(), "all-zero report must not start tracking", 0);
}
}  // namespace

int main() {
    TestFirstReportTakesTiltFromGravity();
    TestTurnLeftFlatAndUpright();
    TestTiltingInCirclesDoesNotTurnTheHeading();
    TestWrongTiltRecoversWithoutTurningHeading();
    TestLongGapLevelsInsteadOfSpinning();
    TestHeadingHoldsAtRest();
    TestTurnRightAfterRestCounts();
    TestSlowTurnIsNotRest();
    TestTiltFollowsGravityAtRest();
    TestNoDataStaysInvalid();
    TestMagnetometerRemovesGyroDrift();
    TestMagnetometerIgnoresDisturbance();
    TestMagnetometerRefitsAfterTheFieldChanges();
    TestBytesThatAreNotAMagnetometerNeverCalibrate();
    TestBiasOnTiltAxisIsLearnedFromGravity();
    TestBiasOnYawAxisIsLearnedFromMagnetometer();
    TestBigErrorsAreNotLearnedAsBias();
    TestSlowTurnUnderRestThresholdIsNotLearnedAsBias();
    TestMagnetometerNeedsTurningToCalibrate();
    TestMagnetometerAtRestIsHarmless();
    TestMagnetometerBeforeTrackingIsIgnored();
    std::cout << "OrientationTracker tests passed\n";
    return 0;
}
