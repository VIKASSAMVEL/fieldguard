#pragma once
#include "IImu.h"
#include "config.h"

namespace fieldguard {

class FallDetector {
public:
    explicit FallDetector(const Config& config);
    bool update(const ImuSample& sample);

    // Hands-free heel double-tap gesture detector during 15s Pre-Alert window.
    bool detectHeelDoubleTap(const ImuSample& sample);
    void resetHeelTapDetector();

    // True while an impact spike is being confirmed against the stillness
    // window. Callers can use this to keep polling the IMU frequently
    // (e.g. via light sleep) instead of returning to a long idle sleep.
    bool isTrackingImpact() const { return state_ == State::kImpactDetected; }
    float lastMagnitudeG() const { return last_mag_g_; }
    float lastTiltDeg() const { return last_tilt_deg_; }

    enum class State { kNormal, kImpactDetected };

    // Plain-data snapshot of everything update() needs to resume correctly.
    // ESP32 deep sleep does not retain ordinary RAM, so the app layer copies
    // this into RTC memory before sleeping and restores it on wake --
    // otherwise a freshly-constructed FallDetector would silently drop
    // in-progress impact/stillness tracking on every deep-sleep cycle.
    struct PersistedState {
        State state = State::kNormal;
        float baseline_tilt_deg = 0.0f;
        uint32_t impact_time_ms = 0;
        bool stillness_started = false;
        uint32_t stillness_start_ms = 0;
        bool first_tap_seen = false;
        bool in_tap_peak = false;
        uint32_t last_tap_ms = 0;
    };

    PersistedState getState() const {
        PersistedState s;
        s.state = state_;
        s.baseline_tilt_deg = baseline_tilt_deg_;
        s.impact_time_ms = impact_time_ms_;
        s.stillness_started = stillness_started_;
        s.stillness_start_ms = stillness_start_ms_;
        s.first_tap_seen = first_tap_seen_;
        s.in_tap_peak = in_tap_peak_;
        s.last_tap_ms = last_tap_ms_;
        return s;
    }
    void setState(const PersistedState& s) {
        state_ = s.state;
        baseline_tilt_deg_ = s.baseline_tilt_deg;
        impact_time_ms_ = s.impact_time_ms;
        stillness_started_ = s.stillness_started;
        stillness_start_ms_ = s.stillness_start_ms;
        first_tap_seen_ = s.first_tap_seen;
        in_tap_peak_ = s.in_tap_peak;
        last_tap_ms_ = s.last_tap_ms;
    }

private:
    const Config& config_;
    State state_ = State::kNormal;
    float baseline_tilt_deg_ = 0.0f;
    float last_mag_g_ = 1.0f;
    float last_tilt_deg_ = 0.0f;
    uint32_t impact_time_ms_ = 0;
    bool stillness_started_ = false;
    uint32_t stillness_start_ms_ = 0;
    bool first_tap_seen_ = false;
    bool in_tap_peak_ = false;
    uint32_t last_tap_ms_ = 0;
};

}  // namespace fieldguard
