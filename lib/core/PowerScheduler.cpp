#include "PowerScheduler.h"

namespace fieldguard {

PowerScheduler::PowerScheduler(const Config& config) : config_(config) {}

uint32_t PowerScheduler::nextSleepDurationMs(WakeReason reason, bool low_battery) const {
    uint32_t base_ms;
    switch (reason) {
        case WakeReason::kTimer: base_ms = config_.ambient_sample_interval_ms; break;
        case WakeReason::kImuInterrupt: base_ms = config_.imu_poll_interval_ms; break;
        case WakeReason::kSosButton: return 0;
        default: base_ms = config_.ambient_sample_interval_ms; break;
    }
    if (!low_battery) return base_ms;
    return static_cast<uint32_t>(base_ms * config_.low_battery_sample_interval_multiplier);
}

bool PowerScheduler::needsFullSensorRead(WakeReason reason) const {
    return reason == WakeReason::kTimer || reason == WakeReason::kSosButton;
}

}  // namespace fieldguard
