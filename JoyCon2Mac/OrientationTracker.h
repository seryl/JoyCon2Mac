#ifndef ORIENTATION_TRACKER_H
#define ORIENTATION_TRACKER_H

#include <algorithm>
#include <cmath>

// Tracks one Joy-Con's orientation as a quaternion (body -> world).
//
// Body frame, as the IMU reports it: +X out of the right edge, +Y out of the
// top (shoulder button end), +Z out of the face. World frame: +Z up, heading
// zero wherever the Joy-Con pointed on the first report. Both right-handed, so
// a positive turn about +Z is to the LEFT. At rest the accelerometer reads +1 G
// along whichever body axis points UP.
//
// This lives in the daemon because it needs every report, the controller's own
// clock and the calibrated gyro offset. The GUI only receives a throttled
// subset of reports, and integrating those lost roughly half of the motion.
//
// It must be a quaternion, not three accumulated angles: gyro axes turn with
// the controller, so summing them as pitch/roll/yaw is only right while it
// lies flat. Held upright, a turn went into roll and yaw barely moved.
class OrientationTracker {
public:
    // How quickly gravity pulls the tilt back in line with the accelerometer.
    static constexpr double kGravityTimeConstant = 0.7;   // seconds
    // Trust in the accelerometer fades to nothing this far from 1 G.
    static constexpr double kGravityTolerance = 0.3;      // G
    // Past this gap the rotation in between is unknown: keep the heading and
    // take the tilt from gravity.
    static constexpr double kMaxStepSeconds = 0.25;
    // A Joy-Con is at rest once the accelerometer has been steady and the
    // average turn rate below kRestRate for kRestSeconds. What the gyro still
    // reports then is offset error and noise. The average, because on a desk
    // single reports reach several deg/s; one above kRestPeak ends the rest at
    // once, so the start of a real turn is not lost.
    static constexpr double kRestRate = 1.0;       // deg/s
    static constexpr double kRestPeak = 6.0;       // deg/s
    static constexpr double kRestAccel = 0.02;     // G; a hand wobbles more
    static constexpr double kRestSeconds = 0.5;
    static constexpr double kRestAverageTime = 0.3;   // seconds

    // Magnetometer. The raw field is the Earth's field turned into the body
    // frame plus a constant offset from the controller's own magnets (the
    // rumble motors are stronger than the Earth). Both are solved for from
    // the gyro: for a sample m with body-to-world rotation R,
    //   m = R^T B + b
    // with B the field in the world frame and b the offset, both constant.
    // That is linear in (B, b), so a running least-squares fit over the
    // recent samples gives both once the controller has turned enough for
    // them to be told apart. From then on the horizontal direction of R(m-b)
    // is compared with B's and the heading steered towards it, so the drift
    // that the gyro collects while moving is taken out again.
    //
    // How long the fit remembers. Shorter follows an offset that changes
    // (temperature, a magnet put down nearby); longer averages more noise.
    static constexpr double kMagFitSeconds = 30.0;
    // Samples (after forgetting) before the fit is used at all.
    static constexpr double kMagMinSamples = 60.0;
    // The fit can only separate B from b along axes the controller has turned
    // about: the smallest eigenvalue of I - mean(R) mean(R)^T must exceed this.
    // Flat on a table turning only about Z never reaches it along Z, and then
    // the magnetometer is left out; the heading keeps its gyro behaviour.
    static constexpr double kMagObservability = 0.05;
    // A sample whose strength is this far from the fitted field is a magnet or
    // a steel desk, not the Earth, and is not used for the heading.
    static constexpr double kMagStrengthTolerance = 0.25;
    // Below this fraction of the field strength the horizontal part has no
    // usable direction (the field points nearly straight up or down).
    static constexpr double kMagMinHorizontal = 0.2;
    // Once calibrated, samples outside the strength tolerance are kept out of
    // the fit as well, or a magnet held nearby for a few seconds would teach
    // it a wrong offset. If nothing has passed for this long the field really
    // has changed (another desk, another room): the fit starts over.
    static constexpr double kMagRefitSeconds = 10.0;
    // The fit is only trusted while the samples actually follow the model:
    // the running RMS of m - (R^T B + b) must stay below this fraction of the
    // field strength. Bytes that are not a magnetometer at all (a wrong
    // report offset, a sensor that is off) never pass, and the heading then
    // stays gyro-only instead of being steered by noise.
    static constexpr double kMagMaxResidual = 0.15;
    static constexpr double kMagResidualSeconds = 5.0;
    // ...and must have stayed there this long before the heading is touched,
    // so a fit that looks right for an instant cannot turn it.
    static constexpr double kMagSettleSeconds = 2.0;
    // How quickly the heading is pulled onto the magnetometer's. A zero-rate
    // error of e deg/s on the gyro leaves e times this much heading error.
    static constexpr double kMagHeadingTimeConstant = 1.0;   // seconds

    // Gyro zero-rate error learned while tracking (Mahony's integral term).
    // The rates handed to update() already have the daemon's rest
    // calibration removed; what is left changes with temperature and is
    // learned here from the steady error against gravity (tilt axes) and the
    // magnetometer (the yaw axis, which gravity cannot see). Each channel's
    // integral gain is its proportional gain over this time, so a step in
    // bias is learned in about this long. Nothing is learned at rest: there
    // the rates are not integrated, so there is no error to learn from, and
    // a slow deliberate turn under the rest threshold would otherwise be
    // mistaken for bias.
    static constexpr double kBiasLearnSeconds = 20.0;
    // Only small steady errors are bias. A big one is lost reports, a knock,
    // or a magnet, and would be learned as a rate that is not there.
    static constexpr double kBiasMaxError = 0.1;     // radians
    // Right after a rest hold the estimate lags whatever moved during the
    // hold (a tilt under the rest threshold, say); that error is the hold's,
    // not the gyro's, so learning waits this long after motion resumes.
    static constexpr double kBiasSettleSeconds = 1.0;
    // A learned bias beyond this is a fault, not drift.
    static constexpr double kMaxLearnedBias = 3.0;   // deg/s

    bool valid() const { return valid_; }
    // The learned zero-rate error, deg/s, body frame.
    double biasX() const { return biasX_; }
    double biasY() const { return biasY_; }
    double biasZ() const { return biasZ_; }
    // True while the magnetometer is calibrated and the latest sample was
    // used to steer the heading. False means gyro only, as without a sensor.
    bool headingStabilized() const { return magLocked_; }
    bool magnetometerCalibrated() const { return magCalibrated_; }
    double w() const { return w_; }
    double x() const { return x_; }
    double y() const { return y_; }
    double z() const { return z_; }

    // Gyro in deg/s with the zero-rate offset already removed, accel in G,
    // dt in seconds since the previous report on the controller's clock.
    void update(double gx, double gy, double gz,
                double ax, double ay, double az, double dt) {
        const double accel = std::sqrt(ax * ax + ay * ay + az * az);
        // What is left of the zero-rate error after the daemon's calibration.
        gx -= biasX_;
        gy -= biasY_;
        gz -= biasZ_;
        if (!valid_) {
            if (accel < 0.5) return;   // no IMU data yet
            w_ = 1;
            x_ = y_ = z_ = 0;
            valid_ = true;
            levelTowards(ax / accel, ay / accel, az / accel, 1.0);
        } else if (dt > 0) {
            // At rest the rates are left out, so the heading cannot drift. The
            // tilt still follows gravity below, which never turns the heading.
            const bool resting = updateRest(gx, gy, gz, ax, ay, az, dt);
            resting_ = resting;
            movingSeconds_ = resting ? 0.0 : movingSeconds_ + dt;
            if (dt <= kMaxStepSeconds && !resting) {
                // Average of the rates at both ends of the step; at 30 ms per
                // report a single end is noticeably off during fast turns.
                // The cross product accounts for the rotation axis itself
                // turning during the step (coning), which otherwise adds up to
                // heading error when the Joy-Con is waved in circles.
                const double c = dt * M_PI / 180.0 / 12.0;
                integrate((gx + lastX_) * 0.5 + (lastY_ * gz - lastZ_ * gy) * c,
                          (gy + lastY_) * 0.5 + (lastZ_ * gx - lastX_ * gz) * c,
                          (gz + lastZ_) * 0.5 + (lastX_ * gy - lastY_ * gx) * c, dt);
            }
            const double trust = 1.0 - std::fabs(accel - 1.0) / kGravityTolerance;
            if (trust > 0) {
                if (canLearnBias(dt)) {
                    // Mahony's integral term for the tilt axes: the angle (body
                    // frame, radians) from the up direction this orientation
                    // predicts to the one the accelerometer measures. A rate
                    // error that keeps leaning the estimate one way shows up as
                    // a steady error, and is learned as bias at Kp / T.
                    double ex, ey, ez;
                    errorToward(ax / accel, ay / accel, az / accel, ex, ey, ez);
                    if (length(ex, ey, ez) < kBiasMaxError) {
                        const double gain = trust * dt / (kGravityTimeConstant * kBiasLearnSeconds) * 180.0 / M_PI;
                        learnBias(ex * gain, ey * gain, ez * gain);
                    }
                }
                levelTowards(ax / accel, ay / accel, az / accel,
                             trust * (1.0 - std::exp(-dt / kGravityTimeConstant)));
            }
        }
        lastX_ = gx;
        lastY_ = gy;
        lastZ_ = gz;
    }

    // Magnetometer in raw counts, body frame, from the same report as the
    // update() just before it; dt as for update(). Does nothing until
    // tracking is valid, and nothing until enough turning has calibrated it.
    void updateMagnetometer(double mx, double my, double mz, double dt) {
        magLocked_ = false;
        if (!valid_ || !std::isfinite(mx) || !std::isfinite(my) || !std::isfinite(mz)) return;

        // Body-to-world rotation of the current orientation.
        double R[3][3];
        rotation(R);

        // With a calibration in hand, a sample of the wrong strength is a
        // disturbance: it is neither fitted nor steered by.
        if (magCalibrated_) {
            const double strength = length(magField_[0], magField_[1], magField_[2]);
            const double measured = length(mx - magOffset_[0], my - magOffset_[1], mz - magOffset_[2]);
            if (std::fabs(measured - strength) > kMagStrengthTolerance * strength) {
                magRejectedSeconds_ += dt > 0 ? dt : 0;
                if (magRejectedSeconds_ >= kMagRefitSeconds) resetMagnetometerFit();
                return;
            }
            magRejectedSeconds_ = 0;
        }

        // Forget, then add this sample to the normal equations. Only their
        // sums are kept: with A = [R^T I], A^T A = [[I R],[R^T I]].
        if (dt > 0) {
            const double keep = std::exp(-dt / kMagFitSeconds);
            magWeight_ *= keep;
            for (int i = 0; i < 3; ++i) {
                magSumM_[i] *= keep;
                magSumRM_[i] *= keep;
                for (int j = 0; j < 3; ++j) magSumR_[i][j] *= keep;
            }
        }
        magWeight_ += 1;
        const double m[3] = {mx, my, mz};
        for (int i = 0; i < 3; ++i) {
            magSumM_[i] += m[i];
            double rm = 0;
            for (int j = 0; j < 3; ++j) {
                magSumR_[i][j] += R[i][j];
                rm += R[i][j] * m[j];
            }
            magSumRM_[i] += rm;
        }
        if (magWeight_ < kMagMinSamples) return;

        // Eliminate b: with W the weight, S = sum R, s = sum m, t = sum R m,
        //   (W I - S S^T / W) B = t - S s / W,   b = (s - S^T B) / W.
        const double W = magWeight_;
        double M[3][3], r[3];
        for (int i = 0; i < 3; ++i) {
            double Ss = 0;
            for (int j = 0; j < 3; ++j) {
                double SSt = 0;
                for (int k = 0; k < 3; ++k) SSt += magSumR_[i][k] * magSumR_[j][k];
                M[i][j] = (i == j ? W : 0) - SSt / W;
                Ss += magSumR_[i][j] * magSumM_[j];
            }
            r[i] = magSumRM_[i] - Ss / W;
        }
        // Observable only if M/W - delta I is still positive definite.
        double test[3][3], L[3][3];
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) test[i][j] = M[i][j] / W - (i == j ? kMagObservability : 0);
        if (!cholesky(test, L) || !cholesky(M, L)) {
            magCalibrated_ = false;
            return;
        }
        double B[3];
        solveCholesky(L, r, B);
        double b[3];
        for (int i = 0; i < 3; ++i) {
            double StB = 0;
            for (int k = 0; k < 3; ++k) StB += magSumR_[k][i] * B[k];
            b[i] = (magSumM_[i] - StB) / W;
        }
        const double strength = length(B[0], B[1], B[2]);
        if (!(strength > 0) || !std::isfinite(strength)) {
            magCalibrated_ = false;
            return;
        }
        // Goodness of fit on this sample, averaged over the last few seconds.
        {
            double residual2 = 0;
            for (int i = 0; i < 3; ++i) {
                double predicted = b[i];
                for (int k = 0; k < 3; ++k) predicted += R[k][i] * B[k];
                residual2 += (m[i] - predicted) * (m[i] - predicted);
            }
            const double k = magResidualValid_ && dt > 0 ? 1.0 - std::exp(-dt / kMagResidualSeconds) : 1.0;
            magResidual2_ += (residual2 - magResidual2_) * k;
            magResidualValid_ = true;
        }
        if (std::sqrt(magResidual2_) > kMagMaxResidual * strength) {
            magCalibrated_ = false;
            magGoodSeconds_ = 0;
            return;
        }
        magGoodSeconds_ += dt > 0 ? dt : 0;
        if (magGoodSeconds_ < kMagSettleSeconds) {
            magCalibrated_ = false;
            return;
        }
        magCalibrated_ = true;
        // The world frame's heading zero is wherever the Joy-Con pointed
        // first, so the field's horizontal direction is fixed the first time
        // it is solved. Later fits only update the offset, the strength and
        // the dip. Letting the direction follow the fit would let it follow
        // the gyro's drift too, since every later fit is taken in the frame
        // the drift has already turned: the heading would creep away at the
        // speed the fit forgets.
        const double horizontal = std::hypot(B[0], B[1]);
        if (!magReferenceSet_) {
            if (horizontal < kMagMinHorizontal * strength) {
                magCalibrated_ = false;
                return;
            }
            magReferenceHeading_ = std::atan2(B[1], B[0]);
            magReferenceSet_ = true;
        }
        B[0] = horizontal * std::cos(magReferenceHeading_);
        B[1] = horizontal * std::sin(magReferenceHeading_);
        for (int i = 0; i < 3; ++i) { magField_[i] = B[i]; magOffset_[i] = b[i]; }

        // Steer the heading: compare the horizontal direction of this sample
        // in the world frame with the field's.
        const double d[3] = {mx - b[0], my - b[1], mz - b[2]};
        const double measured = length(d[0], d[1], d[2]);
        if (std::fabs(measured - strength) > kMagStrengthTolerance * strength) return;
        const double wx = R[0][0] * d[0] + R[0][1] * d[1] + R[0][2] * d[2];
        const double wy = R[1][0] * d[0] + R[1][1] * d[1] + R[1][2] * d[2];
        if (std::hypot(wx, wy) < kMagMinHorizontal * strength
            || std::hypot(B[0], B[1]) < kMagMinHorizontal * strength) return;
        // Angle that turns the sample onto the field, about world up.
        const double error = std::atan2(wx * B[1] - wy * B[0], wx * B[0] + wy * B[1]);
        const double amount = dt > 0 ? 1.0 - std::exp(-dt / kMagHeadingTimeConstant) : 0.0;
        turnHeading(error * amount);
        if (canLearnBias(dt) && std::fabs(error) < kBiasMaxError) {
            // The yaw-axis integral: a heading error that keeps coming back
            // is a rate error about world up. World up in the body frame is
            // the last row of R, so that is the axis the bias is learned on.
            const double gain = dt / (kMagHeadingTimeConstant * kBiasLearnSeconds) * 180.0 / M_PI;
            learnBias(-error * R[2][0] * gain, -error * R[2][1] * gain, -error * R[2][2] * gain);
        }
        magLocked_ = true;
    }

private:
    static double length(double x, double y, double z) { return std::sqrt(x * x + y * y + z * z); }

    bool updateRest(double gx, double gy, double gz, double ax, double ay, double az, double dt) {
        if (dt > kMaxStepSeconds || length(gx, gy, gz) > kRestPeak
            || length(ax - restAccelX_, ay - restAccelY_, az - restAccelZ_) > kRestAccel) {
            restSeconds_ = 0;
            restAccelX_ = ax;
            restAccelY_ = ay;
            restAccelZ_ = az;
            averageX_ = gx;
            averageY_ = gy;
            averageZ_ = gz;
            return false;
        }
        const double k = 1.0 - std::exp(-dt / kRestAverageTime);
        averageX_ += (gx - averageX_) * k;
        averageY_ += (gy - averageY_) * k;
        averageZ_ += (gz - averageZ_) * k;
        restSeconds_ = length(averageX_, averageY_, averageZ_) < kRestRate ? restSeconds_ + dt : 0;
        return restSeconds_ >= kRestSeconds;
    }

    void integrate(double gx, double gy, double gz, double dt) {
        const double rate = std::sqrt(gx * gx + gy * gy + gz * gz);
        if (rate < 1e-9) return;
        const double half = rate * dt * M_PI / 360.0;
        const double s = std::sin(half) / rate;
        const double bw = std::cos(half), bx = gx * s, by = gy * s, bz = gz * s;
        // Body rates, so the step multiplies on the right.
        set(w_ * bw - x_ * bx - y_ * by - z_ * bz,
            w_ * bx + x_ * bw + y_ * bz - z_ * by,
            w_ * by - x_ * bz + y_ * bw + z_ * bx,
            w_ * bz + x_ * by - y_ * bx + z_ * bw);
    }

    // Rotates by `amount` (0...1) of the way that brings the measured up
    // direction onto world up. The axis is horizontal, so this never turns the
    // heading.
    void levelTowards(double ax, double ay, double az, double amount) {
        // The measured up direction in the world frame.
        const double ux = (1 - 2 * (y_ * y_ + z_ * z_)) * ax + 2 * (x_ * y_ - w_ * z_) * ay
                        + 2 * (x_ * z_ + w_ * y_) * az;
        const double uy = 2 * (x_ * y_ + w_ * z_) * ax + (1 - 2 * (x_ * x_ + z_ * z_)) * ay
                        + 2 * (y_ * z_ - w_ * x_) * az;
        const double uz = 2 * (x_ * z_ - w_ * y_) * ax + 2 * (y_ * z_ + w_ * x_) * ay
                        + (1 - 2 * (x_ * x_ + y_ * y_)) * az;
        const double horizontal = std::hypot(ux, uy);
        const double half = std::atan2(horizontal, uz) * amount * 0.5;
        // u x worldUp = (uy, -ux, 0). Exactly upside down has no unique axis.
        const double axisX = horizontal > 1e-9 ? uy / horizontal : 1.0;
        const double axisY = horizontal > 1e-9 ? -ux / horizontal : 0.0;
        const double cw = std::cos(half), cx = axisX * std::sin(half), cy = axisY * std::sin(half);
        // World-frame correction, so it multiplies on the left.
        set(cw * w_ - cx * x_ - cy * y_,
            cw * x_ + cx * w_ + cy * z_,
            cw * y_ - cx * z_ + cy * w_,
            cw * z_ + cx * y_ - cy * x_);
    }

    // Forgets the fit but not the heading reference: the frame is still the
    // one the reference was taken in, give or take the drift since.
    void resetMagnetometerFit() {
        magWeight_ = 0;
        for (int i = 0; i < 3; ++i) {
            magSumM_[i] = magSumRM_[i] = 0;
            for (int j = 0; j < 3; ++j) magSumR_[i][j] = 0;
        }
        magCalibrated_ = false;
        magRejectedSeconds_ = 0;
        magResidual2_ = 0;
        magResidualValid_ = false;
        magGoodSeconds_ = 0;
    }

    bool canLearnBias(double dt) const {
        return !resting_ && dt > 0 && dt <= kMaxStepSeconds && movingSeconds_ >= kBiasSettleSeconds;
    }

    // Adds to the learned bias, deg/s, keeping it inside kMaxLearnedBias.
    void learnBias(double dx, double dy, double dz) {
        biasX_ = std::clamp(biasX_ + dx, -kMaxLearnedBias, kMaxLearnedBias);
        biasY_ = std::clamp(biasY_ + dy, -kMaxLearnedBias, kMaxLearnedBias);
        biasZ_ = std::clamp(biasZ_ + dz, -kMaxLearnedBias, kMaxLearnedBias);
    }

    // The small rotation (body frame, radians) that would turn the up
    // direction this orientation predicts onto the measured one `a` (a unit
    // vector): predicted x measured.
    void errorToward(double ax, double ay, double az, double &ex, double &ey, double &ez) const {
        // World up in the body frame is the last row of R.
        const double ux = 2 * (x_ * z_ - w_ * y_);
        const double uy = 2 * (y_ * z_ + w_ * x_);
        const double uz = 1 - 2 * (x_ * x_ + y_ * y_);
        ex = uy * az - uz * ay;
        ey = uz * ax - ux * az;
        ez = ux * ay - uy * ax;
    }

    // Body-to-world rotation matrix of the current quaternion.
    void rotation(double R[3][3]) const {
        R[0][0] = 1 - 2 * (y_ * y_ + z_ * z_); R[0][1] = 2 * (x_ * y_ - w_ * z_); R[0][2] = 2 * (x_ * z_ + w_ * y_);
        R[1][0] = 2 * (x_ * y_ + w_ * z_); R[1][1] = 1 - 2 * (x_ * x_ + z_ * z_); R[1][2] = 2 * (y_ * z_ - w_ * x_);
        R[2][0] = 2 * (x_ * z_ - w_ * y_); R[2][1] = 2 * (y_ * z_ + w_ * x_); R[2][2] = 1 - 2 * (x_ * x_ + y_ * y_);
    }

    // Turns the orientation by `angle` radians about world up, left positive.
    void turnHeading(double angle) {
        const double cw = std::cos(angle * 0.5), cz = std::sin(angle * 0.5);
        set(cw * w_ - cz * z_, cw * x_ - cz * y_, cw * y_ + cz * x_, cw * z_ + cz * w_);
    }

    // L L^T = M for a symmetric M; false unless M is positive definite.
    static bool cholesky(const double M[3][3], double L[3][3]) {
        const double a = M[0][0];
        if (!(a > 0)) return false;
        L[0][0] = std::sqrt(a);
        L[1][0] = M[1][0] / L[0][0];
        L[2][0] = M[2][0] / L[0][0];
        const double b = M[1][1] - L[1][0] * L[1][0];
        if (!(b > 0)) return false;
        L[1][1] = std::sqrt(b);
        L[2][1] = (M[2][1] - L[2][0] * L[1][0]) / L[1][1];
        const double c = M[2][2] - L[2][0] * L[2][0] - L[2][1] * L[2][1];
        if (!(c > 0)) return false;
        L[2][2] = std::sqrt(c);
        L[0][1] = L[0][2] = L[1][2] = 0;
        return true;
    }

    // Solves L L^T x = r.
    static void solveCholesky(const double L[3][3], const double r[3], double x[3]) {
        double y[3];
        y[0] = r[0] / L[0][0];
        y[1] = (r[1] - L[1][0] * y[0]) / L[1][1];
        y[2] = (r[2] - L[2][0] * y[0] - L[2][1] * y[1]) / L[2][2];
        x[2] = y[2] / L[2][2];
        x[1] = (y[1] - L[2][1] * x[2]) / L[1][1];
        x[0] = (y[0] - L[1][0] * x[1] - L[2][0] * x[2]) / L[0][0];
    }

    void set(double w, double x, double y, double z) {
        const double length = std::sqrt(w * w + x * x + y * y + z * z);
        w_ = w / length;
        x_ = x / length;
        y_ = y / length;
        z_ = z / length;
    }

    bool valid_ = false;
    double w_ = 1, x_ = 0, y_ = 0, z_ = 0;
    double lastX_ = 0, lastY_ = 0, lastZ_ = 0;
    double restSeconds_ = 0;
    double restAccelX_ = 0, restAccelY_ = 0, restAccelZ_ = 0;
    double averageX_ = 0, averageY_ = 0, averageZ_ = 0;
    bool resting_ = false;
    double movingSeconds_ = 0;                  // since the last rest hold ended
    double biasX_ = 0, biasY_ = 0, biasZ_ = 0;   // learned, deg/s

    // Magnetometer fit: sums of the normal equations, and the latest solution.
    double magWeight_ = 0;
    double magSumR_[3][3] = {};
    double magSumM_[3] = {};
    double magSumRM_[3] = {};
    double magField_[3] = {};    // B, world frame, raw counts
    double magOffset_[3] = {};   // b, body frame, raw counts
    double magResidual2_ = 0;          // running mean squared fit residual
    bool magResidualValid_ = false;
    double magGoodSeconds_ = 0;        // consecutive time the fit has been good
    double magRejectedSeconds_ = 0;    // consecutive time with every sample refused
    double magReferenceHeading_ = 0;   // of B, radians, fixed at first calibration
    bool magReferenceSet_ = false;
    bool magCalibrated_ = false;
    bool magLocked_ = false;
};

#endif // ORIENTATION_TRACKER_H
