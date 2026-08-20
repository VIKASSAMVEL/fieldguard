#pragma once
#include "ISkinTempSensor.h"

namespace fieldguard {

class FakeSkinTempSensor : public ISkinTempSensor {
public:
    bool begin() override { return true; }
    SkinTempSample read() override { return next_sample; }

    SkinTempSample next_sample{33.0f, true};
};

}  // namespace fieldguard
