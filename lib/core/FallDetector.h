#pragma once
#include "IImu.h"
#include "config.h"

namespace fieldguard {

class FallDetector {
public:
    explicit FallDetector(const Config& config);
    bool update(const ImuSample& sample);

    // True while an impact spike is being confirmed against the stillness
    // window. Callers can use this to keep polling the IMU frequently
    // (e.g. via light sleep) instead of returning to a long idle sleep.
    bool isTrackingImpact() const { return state_ == State::kImpactDetected; }

private:
    enum class State { kNormal, kImpactDetected };

    const Config& config_;
    State state_ = State::kNormal;
    float baseline_tilt_deg_ = 0.0f;
    uint32_t impact_time_ms_ = 0;
    bool stillness_started_ = false;
    uint32_t stillness_start_ms_ = 0;
};

}  // namespace fieldguard
