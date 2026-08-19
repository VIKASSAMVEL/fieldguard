#pragma once
#include <Adafruit_SHT31.h>
#include "ITempHumiditySensor.h"

namespace fieldguard {

class Sht30TempHumiditySensor : public ITempHumiditySensor {
public:
    bool begin() override;
    AmbientSample read() override;

private:
    Adafruit_SHT31 sht_;
};

}  // namespace fieldguard
