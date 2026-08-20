#pragma once
#include "IPowerSource.h"

namespace fieldguard {

class FakePowerSource : public IPowerSource {
public:
    BatteryStatus read() override { return status; }
    BatteryStatus status{100.0f, false};
};

}  // namespace fieldguard
