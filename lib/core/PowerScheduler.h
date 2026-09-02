#pragma once
#include <cstdint>
#include "config.h"

namespace fieldguard {

enum class WakeReason { kTimer, kImuInterrupt, kSosButton };

class PowerScheduler {
public:
    explicit PowerScheduler(const Config& config);
    // When low_battery is true, the timer/IMU intervals are stretched by
    // Config::low_battery_sample_interval_multiplier to extend runtime; SOS
    // button wake stays immediate regardless.
    uint32_t nextSleepDurationMs(WakeReason reason, bool low_battery = false) const;
    static bool needsFullSensorRead(WakeReason reason);

private:
    const Config& config_;
};

}  // namespace fieldguard
