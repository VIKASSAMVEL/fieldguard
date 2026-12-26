#pragma once
#include <Adafruit_TMP117.h>
#include <Wire.h>
#include "ISkinTempSensor.h"

namespace fieldguard {

class Tmp117SkinTempSensor : public ISkinTempSensor {
public:
    explicit Tmp117SkinTempSensor(uint8_t i2c_addr = 0x48, TwoWire* wire = &Wire);
    bool begin() override;
    SkinTempSample read() override;

private:
    uint8_t i2c_addr_;
    TwoWire* wire_;
    Adafruit_TMP117 tmp_;
};

}  // namespace fieldguard
