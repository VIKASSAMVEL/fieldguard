#include "PowerScheduler.h"

namespace fieldguard {

PowerScheduler::PowerScheduler(const Config& config) : config_(config) {}

uint32_t PowerScheduler::nextSleepDurationMs(WakeReason reason) const {
    switch (reason) {
        case WakeReason::kTimer: return config_.ambient_sample_interval_ms;
        case WakeReason::kImuInterrupt: return config_.imu_poll_interval_ms;
        case WakeReason::kSosButton: return 0;
    }
    return config_.ambient_sample_interval_ms;
}

bool PowerScheduler::needsFullSensorRead(WakeReason reason) const {
    return reason == WakeReason::kTimer || reason == WakeReason::kSosButton;
}

}  // namespace fieldguard
