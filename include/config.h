#pragma once
#include <cstdint>

namespace fieldguard {

struct Config {
    // Fall detection & hands-free heel double-tap cancel
    float fall_accel_threshold_g = 2.5f;
    float fall_stillness_accel_g = 0.3f;
    uint32_t fall_stillness_window_ms = 2000;
    float fall_tilt_change_deg = 45.0f;
    float heel_tap_g_threshold = 1.8f;
    float heel_tap_release_g = 1.35f;
    uint32_t heel_tap_min_gap_ms = 180;
    uint32_t heel_tap_max_gap_ms = 650;

    // Heat stress & Moran Physiological Strain Index (PSI)
    float heat_skin_temp_threshold_c = 38.5f;
    float heat_skin_temp_warning_c = 37.8f;
    float heat_hr_threshold_bpm = 120.0f;
    float heat_hr_critical_bpm = 135.0f;
    float heat_wbgt_threshold_c = 31.0f;
    float heat_psi_elevated = 3.5f;
    float heat_psi_warning = 6.0f;
    float heat_psi_critical = 8.0f;
    uint32_t heat_averaging_window_ms = 45000;

    // Sampling
    uint32_t ambient_sample_interval_ms = 5000;
    uint32_t imu_poll_interval_ms = 200;

    // SOS & 15s Pre-Alert grace window
    uint32_t sos_suspect_debounce_ms = 3000;
    bool sos_enable_pre_alert = false;  // Opt-in for interactive wearable/sim pods
    uint32_t sos_pre_alert_window_ms = 15000;
    uint32_t sos_cooldown_ms = 300000;
    uint8_t sos_sms_retry_limit = 3;
    // Network registration and GNSS fix have independent budgets so a slow
    // fix can't silently double the time spent waiting on the network too.
    uint32_t sos_network_wait_timeout_ms = 15000;
    uint32_t sos_gnss_fix_timeout_ms = 30000;
    const char* sos_primary_contact = "+919840123456";

    // BLE Nordic UART identifiers
    const char* ble_device_name = "FieldGuard-Pod1";

    // Battery
    float low_battery_threshold_pct = 15.0f;
    // Battery must recover above this (with margin over the threshold above)
    // before another low-battery alert can be sent, so the one-shot alert
    // doesn't re-arm on every reading while hovering near the threshold.
    float low_battery_recovery_pct = 25.0f;
    // Ambient/IMU sample intervals are multiplied by this while the battery
    // is low, trading sensing cadence for runtime; SOS behavior is unaffected.
    float low_battery_sample_interval_multiplier = 3.0f;

    // App-layer hang safety net (ESP32 task watchdog). Must comfortably
    // exceed the longest single blocking call setup() can make -- the
    // worst case is one SOS send attempt's network-wait + GNSS-fix budget
    // (sos_network_wait_timeout_ms + sos_gnss_fix_timeout_ms) -- so it only
    // fires on a genuine hang (e.g. a stuck I2C bus), not legitimate work.
    uint32_t watchdog_timeout_s = 60;
};

}  // namespace fieldguard
