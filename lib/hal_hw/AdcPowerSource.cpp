#include "AdcPowerSource.h"
#include <Arduino.h>

namespace fieldguard {

namespace {
constexpr float kAdcMaxCounts = 4095.0f;   // ESP32 12-bit ADC
constexpr float kAdcRefVoltage = 3.3f;
constexpr float kBatteryFullVoltage = 4.2f;   // typical single-cell Li-ion
constexpr float kBatteryEmptyVoltage = 3.3f;
}  // namespace

AdcPowerSource::AdcPowerSource(int adc_pin, float divider_ratio, float low_threshold_pct)
    : adc_pin_(adc_pin), divider_ratio_(divider_ratio), low_threshold_pct_(low_threshold_pct) {}

BatteryStatus AdcPowerSource::read() {
    int raw = analogRead(adc_pin_);
    float pin_voltage = (raw / kAdcMaxCounts) * kAdcRefVoltage;
    float battery_voltage = pin_voltage * divider_ratio_;

    float pct = (battery_voltage - kBatteryEmptyVoltage) /
                (kBatteryFullVoltage - kBatteryEmptyVoltage) * 100.0f;
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;

    BatteryStatus status;
    status.percentage = pct;
    status.low = pct <= low_threshold_pct_;
    return status;
}

}  // namespace fieldguard
