#include "Tmp117SkinTempSensor.h"

namespace fieldguard {

Tmp117SkinTempSensor::Tmp117SkinTempSensor(uint8_t i2c_addr, TwoWire* wire)
    : i2c_addr_(i2c_addr), wire_(wire) {}

bool Tmp117SkinTempSensor::begin() {
    return tmp_.begin(i2c_addr_, wire_);
}

SkinTempSample Tmp117SkinTempSensor::read() {
    sensors_event_t temp;
    SkinTempSample s;
    s.valid = tmp_.getEvent(&temp);
    s.temperature_c = temp.temperature;
    return s;
}

}  // namespace fieldguard
