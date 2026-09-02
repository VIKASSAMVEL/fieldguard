#include "Tmp117SkinTempSensor.h"

namespace fieldguard {

bool Tmp117SkinTempSensor::begin() {
    return tmp_.begin();
}

SkinTempSample Tmp117SkinTempSensor::read() {
    sensors_event_t temp;
    SkinTempSample s;
    s.valid = tmp_.getEvent(&temp);
    s.temperature_c = temp.temperature;
    return s;
}

}  // namespace fieldguard
