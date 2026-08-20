#pragma once
#include <SparkFun_BMI270_Arduino_Library.h>
#include "IImu.h"

namespace fieldguard {

class Bmi270Imu : public IImu {
public:
    bool begin() override;
    bool readSample(ImuSample& out) override;

private:
    BMI270 bmi_;
};

}  // namespace fieldguard
