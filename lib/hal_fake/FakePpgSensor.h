#pragma once
#include "IPpgSensor.h"

namespace fieldguard {

class FakePpgSensor : public IPpgSensor {
public:
    bool begin() override { return true; }
    PpgSample read() override { return next_sample; }

    PpgSample next_sample{70.0f, true};
};

}  // namespace fieldguard
