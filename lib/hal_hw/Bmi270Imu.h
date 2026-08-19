#pragma once
#include <Adafruit_BMI270.h>
#include "IImu.h"

namespace fieldguard {

class Bmi270Imu : public IImu {
public:
    bool begin() override;
    bool readSample(ImuSample& out) override;

private:
    Adafruit_BMI270 bmi_;
};

}  // namespace fieldguard
