#pragma once
#include <cstdint>

namespace fieldguard {

struct Config {
    // Fall detection
    float fall_accel_threshold_g = 2.5f;
    float fall_stillness_accel_g = 0.3f;
    uint32_t fall_stillness_window_ms = 2000;
    float fall_tilt_change_deg = 45.0f;

    // Heat stress
    float heat_skin_temp_threshold_c = 38.5f;
    float heat_hr_threshold_bpm = 120.0f;
    float heat_wbgt_threshold_c = 31.0f;
    uint32_t heat_averaging_window_ms = 45000;

    // Sampling
    uint32_t ambient_sample_interval_ms = 5000;
    uint32_t imu_poll_interval_ms = 200;

    // SOS
    uint32_t sos_suspect_debounce_ms = 3000;
    uint32_t sos_cooldown_ms = 300000;
    uint8_t sos_sms_retry_limit = 3;
    uint32_t sos_gnss_fix_timeout_ms = 30000;
    const char* sos_primary_contact = "+910000000000";

    // Battery
    float low_battery_threshold_pct = 15.0f;
};

}  // namespace fieldguard
