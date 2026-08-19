#pragma once
#include "ITempHumiditySensor.h"

namespace fieldguard {

class FakeTempHumiditySensor : public ITempHumiditySensor {
public:
    bool begin() override { return true; }
    AmbientSample read() override { return next_sample; }

    AmbientSample next_sample{25.0f, 50.0f, true};
};

}  // namespace fieldguard
