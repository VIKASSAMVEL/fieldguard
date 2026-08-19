#pragma once
#include <cstddef>
#include <cstdint>
#include "config.h"

namespace fieldguard {

class HeatStressEstimator {
public:
    explicit HeatStressEstimator(const Config& config);
    bool update(float ambient_temp_c, float humidity_pct, float skin_temp_c,
                float heart_rate_bpm, uint32_t timestamp_ms);
    void reset();

private:
    struct Sample {
        float wbgt_c;
        float skin_temp_c;
        float hr_bpm;
        uint32_t timestamp_ms;
    };

    static constexpr size_t kMaxSamples = 32;

    const Config& config_;
    Sample buffer_[kMaxSamples];
    size_t count_ = 0;

    float computeWbgt(float ambient_temp_c, float humidity_pct, float skin_temp_c) const;
};

}  // namespace fieldguard
