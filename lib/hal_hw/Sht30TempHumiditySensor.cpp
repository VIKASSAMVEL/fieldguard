#include "Sht30TempHumiditySensor.h"
#include <cmath>

namespace fieldguard {

bool Sht30TempHumiditySensor::begin() {
    return sht_.begin(0x44);
}

AmbientSample Sht30TempHumiditySensor::read() {
    AmbientSample s;
    s.temperature_c = sht_.readTemperature();
    s.humidity_pct = sht_.readHumidity();
    s.valid = !std::isnan(s.temperature_c) && !std::isnan(s.humidity_pct);
    return s;
}

}  // namespace fieldguard
