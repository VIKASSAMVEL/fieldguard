#pragma once
#include <cstddef>
#include <cstdint>
#include "config.h"

namespace fieldguard {

class HeatStressEstimator {
public:
    explicit HeatStressEstimator(const Config& config);
    // hr_valid should be false when there was no usable PPG reading (e.g.
    // no wrist contact) for this sample; such samples contribute to the
    // WBGT/skin-temp average as usual but are excluded from the HR average.
    bool update(float ambient_temp_c, float humidity_pct, float skin_temp_c,
                float heart_rate_bpm, uint32_t timestamp_ms, bool hr_valid = true);
    void reset();

private:
    struct Sample {
        float wbgt_c;
        float skin_temp_c;
        float hr_bpm;
        bool hr_valid;
        uint32_t timestamp_ms;
    };

    static constexpr size_t kMaxSamples = 32;

    const Config& config_;
    Sample buffer_[kMaxSamples];
    size_t count_ = 0;

    float computeWbgt(float ambient_temp_c, float humidity_pct, float skin_temp_c) const;
};

}  // namespace fieldguard
