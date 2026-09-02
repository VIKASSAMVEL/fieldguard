#include "HeatStressEstimator.h"
#include <cmath>
#include <cstring>

namespace fieldguard {

// cppcheck-suppress uninitMemberVar -- buffer_ entries past count_ are
// never read before being written; zero-filling them here would be pure
// overhead for no correctness benefit.
HeatStressEstimator::HeatStressEstimator(const Config& config) : config_(config) {}

void HeatStressEstimator::reset() {
    count_ = 0;
}

float HeatStressEstimator::computeWbgt(float ambient_temp_c, float humidity_pct,
                                       float skin_temp_c) {
    // Stull (2011) wet-bulb temperature approximation from dry-bulb temp + RH.
    float t = ambient_temp_c;
    float rh = humidity_pct;
    float wet_bulb = t * std::atan(0.151977f * std::sqrt(rh + 8.313659f)) + std::atan(t + rh) -
                     std::atan(rh - 1.676331f) +
                     0.00391838f * std::pow(rh, 1.5f) * std::atan(0.023101f * rh) - 4.686035f;

    // Per design doc: skin temp stands in for the globe-temperature term.
    return 0.7f * wet_bulb + 0.2f * skin_temp_c + 0.1f * t;
}

bool HeatStressEstimator::update(float ambient_temp_c, float humidity_pct, float skin_temp_c,
                                 float heart_rate_bpm, uint32_t timestamp_ms, bool hr_valid) {
    Sample s{computeWbgt(ambient_temp_c, humidity_pct, skin_temp_c), skin_temp_c, heart_rate_bpm,
             hr_valid, timestamp_ms};

    if (count_ == kMaxSamples) {
        std::memmove(&buffer_[0], &buffer_[1], sizeof(Sample) * (kMaxSamples - 1));
        buffer_[kMaxSamples - 1] = s;
    } else {
        buffer_[count_++] = s;
    }

    // Evict samples older than the averaging window.
    while (count_ > 1 &&
           buffer_[0].timestamp_ms + config_.heat_averaging_window_ms < timestamp_ms) {
        std::memmove(&buffer_[0], &buffer_[1], sizeof(Sample) * (count_ - 1));
        count_--;
    }

    if (count_ < 2) return false;
    uint32_t span = buffer_[count_ - 1].timestamp_ms - buffer_[0].timestamp_ms;
    if (span < config_.heat_averaging_window_ms) return false;

    float sum_wbgt = 0.0f, sum_skin = 0.0f, sum_hr = 0.0f;
    size_t hr_count = 0;
    for (size_t i = 0; i < count_; i++) {
        sum_wbgt += buffer_[i].wbgt_c;
        sum_skin += buffer_[i].skin_temp_c;
        if (buffer_[i].hr_valid) {
            sum_hr += buffer_[i].hr_bpm;
            hr_count++;
        }
    }
    float avg_wbgt = sum_wbgt / count_;
    float avg_skin = sum_skin / count_;

    return avg_wbgt >= config_.heat_wbgt_threshold_c ||
           avg_skin >= config_.heat_skin_temp_threshold_c ||
           (hr_count > 0 && (sum_hr / hr_count) >= config_.heat_hr_threshold_bpm);
}

}  // namespace fieldguard
