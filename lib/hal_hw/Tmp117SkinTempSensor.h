#pragma once
#include <Adafruit_TMP117.h>
#include "ISkinTempSensor.h"

namespace fieldguard {

class Tmp117SkinTempSensor : public ISkinTempSensor {
public:
    bool begin() override;
    SkinTempSample read() override;

private:
    Adafruit_TMP117 tmp_;
};

}  // namespace fieldguard
