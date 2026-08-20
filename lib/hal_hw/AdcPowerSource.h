#pragma once
#include "IPowerSource.h"

namespace fieldguard {

class AdcPowerSource : public IPowerSource {
public:
    // divider_ratio converts the ADC pin voltage back to true battery
    // voltage (e.g. 2.0 for an equal-value resistor divider).
    AdcPowerSource(int adc_pin, float divider_ratio, float low_threshold_pct);
    BatteryStatus read() override;

private:
    int adc_pin_;
    float divider_ratio_;
    float low_threshold_pct_;
};

}  // namespace fieldguard
