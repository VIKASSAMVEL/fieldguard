#pragma once
#include <cstddef>
#include <cstdint>
#include "config.h"

namespace fieldguard {

enum class HeatRiskTier { kNormal = 0, kElevatedStrain = 1, kHighWarning = 2, kCriticalAlarm = 3 };

struct HeatEvalResult {
    bool alert = false;
    HeatRiskTier tier = HeatRiskTier::kNormal;
    float psi = 0.0f;
    float heat_index_c = 0.0f;
    float wbgt_c = 0.0f;
    float avg_skin_c = 0.0f;
    float avg_hr_bpm = 0.0f;
};

class HeatStressEstimator {
public:
    explicit HeatStressEstimator(const Config& config);
    // hr_valid should be false when there was no usable PPG reading (e.g.
    // no wrist contact) for this sample; such samples contribute to the
    // WBGT/skin-temp average as usual but are excluded from the HR average.
    bool update(float ambient_temp_c, float humidity_pct, float skin_temp_c, float heart_rate_bpm,
                uint32_t timestamp_ms, bool hr_valid = true);

    // Rich evaluation supporting partial-sensor degradation (e.g., SHT31 offline)
    // and returning Moran PSI + NOAA Rothfusz Heat Index + multi-tier status.
    HeatEvalResult updateWithMetrics(float ambient_temp_c, float humidity_pct, float skin_temp_c,
                                     float heart_rate_bpm, uint32_t timestamp_ms,
                                     bool hr_valid = true, bool ambient_valid = true,
                                     bool skin_valid = true);
    void reset();

    static float computeRothfuszHeatIndex(float temp_c, float rh_pct);
    static float computeMoranPsi(float skin_temp_c, float hr_bpm, bool hr_valid);

    static constexpr size_t kMaxSamples = 32;

    struct Sample {
        float wbgt_c;
        float skin_temp_c;
        float hr_bpm;
        bool hr_valid;
        uint32_t timestamp_ms;
    };

    // Plain-data snapshot of the averaging-window buffer. ESP32 deep sleep
    // does not retain ordinary RAM, so the app layer copies this into RTC
    // memory before sleeping and restores it on wake -- otherwise the
    // averaging window (tens of seconds) could never accumulate more than
    // one sample per deep-sleep duty cycle (~5s), and heat-stress detection
    // would never fire on real hardware.
    struct PersistedState {
        Sample buffer[kMaxSamples] = {};
        size_t count = 0;
    };

    PersistedState getState() const {
        PersistedState s;
        for (size_t i = 0; i < count_; i++) s.buffer[i] = buffer_[i];
        s.count = count_;
        return s;
    }
    void setState(const PersistedState& s) {
        count_ = s.count;
        for (size_t i = 0; i < count_; i++) buffer_[i] = s.buffer[i];
    }

private:
    const Config& config_;
    Sample buffer_[kMaxSamples];
    size_t count_ = 0;

    static float computeWbgt(float ambient_temp_c, float humidity_pct, float skin_temp_c);
};

}  // namespace fieldguard
