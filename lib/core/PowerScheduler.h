#pragma once
#include <cstdint>
#include "config.h"

namespace fieldguard {

enum class WakeReason { kTimer, kImuInterrupt, kSosButton };

class PowerScheduler {
public:
    explicit PowerScheduler(const Config& config);
    uint32_t nextSleepDurationMs(WakeReason reason) const;
    bool needsFullSensorRead(WakeReason reason) const;

private:
    const Config& config_;
};

}  // namespace fieldguard
