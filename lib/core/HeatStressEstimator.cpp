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

float HeatStressEstimator::computeRothfuszHeatIndex(float temp_c, float rh_pct) {
    if (temp_c < 26.7f || rh_pct < 40.0f) return temp_c;
    float tf = (temp_c * 9.0f / 5.0f) + 32.0f;
    float hi_f = -42.379f + 2.04901523f * tf + 10.14333127f * rh_pct -
                 0.22475541f * tf * rh_pct - 0.00683783f * tf * tf -
                 0.05481717f * rh_pct * rh_pct + 0.00122874f * tf * tf * rh_pct +
                 0.00085282f * tf * rh_pct * rh_pct - 0.00000199f * tf * tf * rh_pct * rh_pct;
    return (hi_f - 32.0f) * 5.0f / 9.0f;
}

float HeatStressEstimator::computeMoranPsi(float skin_temp_c, float hr_bpm, bool hr_valid) {
    constexpr float kT0 = 34.0f;
    constexpr float kTmax = 39.5f;
    constexpr float kHr0 = 60.0f;
    constexpr float kHrmax = 180.0f;

    float t_term = (skin_temp_c - kT0) / (kTmax - kT0);
    if (t_term < 0.0f) t_term = 0.0f;
    if (t_term > 1.0f) t_term = 1.0f;

    float effective_hr = hr_valid ? hr_bpm : 75.0f;
    float hr_term = (effective_hr - kHr0) / (kHrmax - kHr0);
    if (hr_term < 0.0f) hr_term = 0.0f;
    if (hr_term > 1.0f) hr_term = 1.0f;

    return 5.0f * t_term + 5.0f * hr_term;
}

HeatEvalResult HeatStressEstimator::updateWithMetrics(float ambient_temp_c, float humidity_pct,
                                                      float skin_temp_c, float heart_rate_bpm,
                                                      uint32_t timestamp_ms, bool hr_valid,
                                                      bool ambient_valid, bool skin_valid) {
    HeatEvalResult out;
    float eff_amb = ambient_valid ? ambient_temp_c : (skin_valid ? skin_temp_c : 28.0f);
    float eff_rh = ambient_valid ? humidity_pct : 50.0f;
    float eff_skin = skin_valid ? skin_temp_c : (ambient_valid ? ambient_temp_c : 34.0f);

    out.heat_index_c = ambient_valid ? computeRothfuszHeatIndex(eff_amb, eff_rh) : eff_amb;
    out.wbgt_c = computeWbgt(eff_amb, eff_rh, eff_skin);

    Sample s{out.wbgt_c, eff_skin, heart_rate_bpm, hr_valid, timestamp_ms};
    if (count_ == kMaxSamples) {
        std::memmove(&buffer_[0], &buffer_[1], sizeof(Sample) * (kMaxSamples - 1));
        buffer_[kMaxSamples - 1] = s;
    } else {
        buffer_[count_++] = s;
    }

    while (count_ > 1 &&
           buffer_[0].timestamp_ms + config_.heat_averaging_window_ms < timestamp_ms) {
        std::memmove(&buffer_[0], &buffer_[1], sizeof(Sample) * (count_ - 1));
        count_--;
    }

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
    out.wbgt_c = sum_wbgt / count_;
    out.avg_skin_c = sum_skin / count_;
    out.avg_hr_bpm = (hr_count > 0) ? (sum_hr / hr_count) : 0.0f;
    out.psi = computeMoranPsi(out.avg_skin_c, out.avg_hr_bpm, hr_count > 0);

    bool window_full =
        (count_ >= 2) &&
        ((buffer_[count_ - 1].timestamp_ms - buffer_[0].timestamp_ms) >=
         config_.heat_averaging_window_ms);

    bool crit_cond = (skin_valid && out.avg_skin_c >= config_.heat_skin_temp_threshold_c) ||
                     (hr_count > 0 && out.avg_hr_bpm >= config_.heat_hr_critical_bpm) ||
                     (out.psi >= config_.heat_psi_critical) ||
                     (ambient_valid && out.wbgt_c >= config_.heat_wbgt_threshold_c);
    bool warn_cond = (skin_valid && out.avg_skin_c >= config_.heat_skin_temp_warning_c) ||
                     (hr_count > 0 && out.avg_hr_bpm >= config_.heat_hr_threshold_bpm) ||
                     (out.psi >= config_.heat_psi_warning) ||
                     (ambient_valid && out.heat_index_c >= 41.0f);
    bool elev_cond =
        (out.psi >= config_.heat_psi_elevated) || (ambient_valid && out.heat_index_c >= 32.0f);

    if (crit_cond) {
        out.tier = HeatRiskTier::kCriticalAlarm;
    } else if (warn_cond) {
        out.tier = HeatRiskTier::kHighWarning;
    } else if (elev_cond) {
        out.tier = HeatRiskTier::kElevatedStrain;
    } else {
        out.tier = HeatRiskTier::kNormal;
    }

    out.alert = window_full && (out.wbgt_c >= config_.heat_wbgt_threshold_c ||
                                (skin_valid && out.avg_skin_c >= config_.heat_skin_temp_threshold_c) ||
                                (hr_count > 0 && out.avg_hr_bpm >= config_.heat_hr_threshold_bpm));
    return out;
}

bool HeatStressEstimator::update(float ambient_temp_c, float humidity_pct, float skin_temp_c,
                                 float heart_rate_bpm, uint32_t timestamp_ms, bool hr_valid) {
    return updateWithMetrics(ambient_temp_c, humidity_pct, skin_temp_c, heart_rate_bpm,
                             timestamp_ms, hr_valid, true, true)
        .alert;
}

}  // namespace fieldguard
