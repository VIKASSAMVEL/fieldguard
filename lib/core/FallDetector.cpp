#include "FallDetector.h"
#include <cmath>

namespace fieldguard {

namespace {

float accelMagnitude(const ImuSample& s) {
    return std::sqrt(s.accel_x_g * s.accel_x_g + s.accel_y_g * s.accel_y_g +
                     s.accel_z_g * s.accel_z_g);
}

float verticalTiltDeg(const ImuSample& s) {
    float mag = accelMagnitude(s);
    if (mag < 1e-3f) return 0.0f;
    float cos_angle = s.accel_z_g / mag;
    if (cos_angle > 1.0f) cos_angle = 1.0f;
    if (cos_angle < -1.0f) cos_angle = -1.0f;
    return std::acos(cos_angle) * (180.0f / 3.14159265f);
}

}  // namespace

FallDetector::FallDetector(const Config& config) : config_(config) {}

bool FallDetector::update(const ImuSample& sample) {
    float mag = accelMagnitude(sample);
    float tilt = verticalTiltDeg(sample);
    last_mag_g_ = mag;
    last_tilt_deg_ = tilt;

    if (state_ == State::kNormal) {
        if (mag >= config_.fall_accel_threshold_g) {
            // Keep the last pre-impact baseline tilt; this sample's tilt is
            // already the impact orientation, not a resting one.
            state_ = State::kImpactDetected;
            impact_time_ms_ = sample.timestamp_ms;
            stillness_started_ = false;
            return false;
        }
        baseline_tilt_deg_ = tilt;
        return false;
    }

    // state_ == kImpactDetected
    bool still = std::fabs(mag - 1.0f) <= config_.fall_stillness_accel_g;
    if (!still) {
        stillness_started_ = false;
        if (sample.timestamp_ms - impact_time_ms_ > 2 * config_.fall_stillness_window_ms) {
            state_ = State::kNormal;
        }
        return false;
    }

    if (!stillness_started_) {
        stillness_started_ = true;
        stillness_start_ms_ = sample.timestamp_ms;
    }

    uint32_t still_elapsed = sample.timestamp_ms - stillness_start_ms_;
    if (still_elapsed >= config_.fall_stillness_window_ms) {
        float tilt_change = std::fabs(tilt - baseline_tilt_deg_);
        state_ = State::kNormal;
        stillness_started_ = false;
        return tilt_change >= config_.fall_tilt_change_deg;
    }
    return false;
}

void FallDetector::resetHeelTapDetector() {
    first_tap_seen_ = false;
    in_tap_peak_ = false;
    last_tap_ms_ = 0;
}

bool FallDetector::detectHeelDoubleTap(const ImuSample& sample) {
    float mag = accelMagnitude(sample);
    uint32_t now_ms = sample.timestamp_ms;

    if (first_tap_seen_ && (now_ms - last_tap_ms_ > config_.heel_tap_max_gap_ms)) {
        first_tap_seen_ = false;
    }

    if (mag >= config_.heel_tap_g_threshold) {
        if (!in_tap_peak_) {
            in_tap_peak_ = true;
            if (!first_tap_seen_) {
                first_tap_seen_ = true;
                last_tap_ms_ = now_ms;
            } else {
                uint32_t dt = now_ms - last_tap_ms_;
                if (dt >= config_.heel_tap_min_gap_ms && dt <= config_.heel_tap_max_gap_ms) {
                    resetHeelTapDetector();
                    return true;
                }
                last_tap_ms_ = now_ms;
            }
        }
    } else if (mag <= config_.heel_tap_release_g) {
        in_tap_peak_ = false;
    }
    return false;
}

}  // namespace fieldguard
