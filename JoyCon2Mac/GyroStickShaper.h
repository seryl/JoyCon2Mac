#ifndef GYRO_STICK_SHAPER_H
#define GYRO_STICK_SHAPER_H

#include <algorithm>
#include <cmath>

// Turns gyro angular rates (deg/s) into a right-stick deflection (-1...1).
//
// Two things made the raw mapping look janky:
//  - Hand tremor sits right at the activation threshold, and crossing it used
//    to jump the stick from 0 straight to the minimum output (12%), so the
//    stick flickered between the two on almost every packet.
//  - Each packet's rate went straight to the stick, so sensor noise showed up
//    as a jittery dot at the report rate.
//
// Fix, in the style of "soft tiered smoothing": small rates are averaged over
// the last ~130 ms (slow aiming is where jitter is visible), large rates
// pass through untouched (fast turns get no added lag), and between the two
// the result blends. The minimum output then fades in over a short ramp above
// the activation rate instead of switching on at once.
struct GyroStickSettings {
    double fullDeflectionRate = 180.0;  // deg/s that maps to a full stick
    double minimumOutput = 0.12;        // stick output just past activation
    double responseCurve = 1.0;         // exponent applied past activation
};

class GyroStickShaper {
public:
    // The moving average covers this much of the controller's own time. It
    // is sized in seconds, not packets: a Joy-Con 2 reports at ~33 Hz, and a
    // window of a fixed packet count tuned at one rate would be a different
    // length (and lag) at another. 8 packets at 62 Hz was the original
    // tuning; this keeps that length at every rate.
    static constexpr double kWindowSeconds = 0.13;
    // Samples the ring buffer can hold. The window is bounded by this as well
    // as by time, so at steps shorter than kWindowSeconds / kCapacity
    // (~8 ms, well above any Joy-Con report rate) the window shortens rather
    // than growing. No allocation; the buffer is part of the object.
    static constexpr int kCapacity = 16;
    // Real deg/s. Resting noise is ~0.1 deg/s and offsets after calibration
    // well under that; hand tremor while aiming is ~1-2 deg/s.
    static constexpr double kActivationRate = 1.5;     // deg/s; below this is noise/tremor
    static constexpr double kRampWidth = 1.5;          // deg/s over which minimumOutput fades in
    // Smoothing tiers as fractions of the full-deflection rate, so they follow
    // the user's sensitivity setting.
    static constexpr double kSmoothBelowFraction = 0.02;
    static constexpr double kDirectAboveFraction = 0.06;

    void reset() {
        count_ = 0;
        next_ = 0;
    }

    // Samples currently inside the window, newest included. For tests and
    // telemetry; the average is over exactly these.
    int windowSamples() const {
        int samples = 0;
        double covered = 0;
        for (int back = 0; back < count_; ++back) {
            const int index = (next_ - 1 - back + kCapacity) % kCapacity;
            covered += dt_[index];
            if (samples > 0 && covered > kWindowSeconds) break;
            ++samples;
        }
        return samples;
    }

    // `x` is yaw rate (right positive), `y` is pitch rate (up positive).
    // `dt` is the controller-clock time this sample covers (seconds since the
    // previous one). A non-positive dt means the gap is unknown (first packet
    // after a reset, a dropped stretch, a change of clock controller), so the
    // history before it is forgotten rather than averaged across the hole.
    void process(double x, double y, double dt, const GyroStickSettings &settings,
                 double &outX, double &outY) {
        if (!(dt > 0)) reset();
        historyX_[next_] = x;
        historyY_[next_] = y;
        dt_[next_] = dt > 0 ? dt : kWindowSeconds;
        next_ = (next_ + 1) % kCapacity;
        count_ = std::min(count_ + 1, kCapacity);

        // Average the newest samples whose combined span fits the window.
        // The newest always counts, so the average is defined.
        double avgX = 0, avgY = 0;
        const int samples = windowSamples();
        for (int back = 0; back < samples; ++back) {
            const int index = (next_ - 1 - back + kCapacity) % kCapacity;
            avgX += historyX_[index];
            avgY += historyY_[index];
        }
        avgX /= samples;
        avgY /= samples;

        const double fullRate = std::max(settings.fullDeflectionRate, kActivationRate + 1.0);
        const double smoothBelow = fullRate * kSmoothBelowFraction;
        const double directAbove = std::max(fullRate * kDirectAboveFraction, smoothBelow + 0.001);
        const double rawMagnitude = std::hypot(x, y);
        const double directWeight =
            std::clamp((rawMagnitude - smoothBelow) / (directAbove - smoothBelow), 0.0, 1.0);
        const double rateX = x * directWeight + avgX * (1.0 - directWeight);
        const double rateY = y * directWeight + avgY * (1.0 - directWeight);

        const double magnitude = std::hypot(rateX, rateY);
        if (magnitude <= kActivationRate) {
            outX = outY = 0;
            return;
        }

        const double normalized = std::clamp(
            (magnitude - kActivationRate) / (fullRate - kActivationRate), 0.0, 1.0);
        const double curved = std::pow(normalized, std::max(settings.responseCurve, 0.01));
        const double ramp = std::clamp((magnitude - kActivationRate) / kRampWidth, 0.0, 1.0);
        const double minimumOutput = std::clamp(settings.minimumOutput, 0.0, 1.0);
        const double outputMagnitude =
            std::min(1.0, minimumOutput * ramp + (1.0 - minimumOutput) * curved);
        outX = rateX / magnitude * outputMagnitude;
        outY = rateY / magnitude * outputMagnitude;
    }

private:
    // Ring buffer of the most recent samples; next_ is the slot the next
    // sample goes into, so next_ - 1 is the newest.
    double historyX_[kCapacity] = {};
    double historyY_[kCapacity] = {};
    double dt_[kCapacity] = {};
    int count_ = 0;
    int next_ = 0;
};

// Tilt-to-stick: the stick follows how far the Joy-Con has turned since
// aiming started (ZL pressed), not how fast it is turning. Holding a tilt
// holds the deflection, so the game camera keeps turning; tilting back to
// where you started centres it.
//
// The angle is the integral of the same bias-corrected, player-space rates
// the turn-speed mode uses, so directions match. Integration itself smooths
// sensor noise. The angle is clamped to the full-tilt angle, so tilting past
// it and coming back responds at once instead of having to unwind the excess.
// reset() (aiming released) makes the current orientation the new centre.
struct GyroTiltSettings {
    double fullTiltAngle = 20.0;   // degrees of tilt that give a full stick
    double minimumOutput = 0.12;   // stick output just past the dead zone
    double responseCurve = 1.0;    // exponent applied past the dead zone
};

class GyroTiltStick {
public:
    static constexpr double kDeadzoneAngle = 1.0;   // degrees; absorbs tremor at centre
    static constexpr double kRampAngle = 1.0;       // degrees over which minimumOutput fades in

    void reset() {
        angleX_ = angleY_ = 0;
    }

    double angleX() const { return angleX_; }
    double angleY() const { return angleY_; }

    // `x` is yaw rate (right positive), `y` is pitch rate (up positive), deg/s.
    void process(double x, double y, double dt, const GyroTiltSettings &settings,
                 double &outX, double &outY) {
        const double fullTilt = std::max(settings.fullTiltAngle, kDeadzoneAngle + kRampAngle + 0.5);
        if (dt > 0) {
            angleX_ += x * dt;
            angleY_ += y * dt;
            const double length = std::hypot(angleX_, angleY_);
            if (length > fullTilt) {
                angleX_ *= fullTilt / length;
                angleY_ *= fullTilt / length;
            }
        }

        const double magnitude = std::hypot(angleX_, angleY_);
        if (magnitude <= kDeadzoneAngle) {
            outX = outY = 0;
            return;
        }
        const double normalized = std::clamp(
            (magnitude - kDeadzoneAngle) / (fullTilt - kDeadzoneAngle), 0.0, 1.0);
        const double curved = std::pow(normalized, std::max(settings.responseCurve, 0.01));
        const double ramp = std::clamp((magnitude - kDeadzoneAngle) / kRampAngle, 0.0, 1.0);
        const double minimumOutput = std::clamp(settings.minimumOutput, 0.0, 1.0);
        const double outputMagnitude =
            std::min(1.0, minimumOutput * ramp + (1.0 - minimumOutput) * curved);
        outX = angleX_ / magnitude * outputMagnitude;
        outY = angleY_ / magnitude * outputMagnitude;
    }

private:
    double angleX_ = 0;
    double angleY_ = 0;
};

#endif // GYRO_STICK_SHAPER_H
