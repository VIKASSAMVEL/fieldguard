#include "Bmi270Imu.h"
#include <Arduino.h>

namespace fieldguard {

bool Bmi270Imu::begin() {
    return bmi_.beginI2C() == BMI2_OK;
}

bool Bmi270Imu::readSample(ImuSample& out) {
    if (bmi_.getSensorData() != BMI2_OK) return false;

    out.accel_x_g = bmi_.data.accelX;
    out.accel_y_g = bmi_.data.accelY;
    out.accel_z_g = bmi_.data.accelZ;
    out.gyro_x_dps = bmi_.data.gyroX;
    out.gyro_y_dps = bmi_.data.gyroY;
    out.gyro_z_dps = bmi_.data.gyroZ;
    out.timestamp_ms = millis();
    return true;
}

}  // namespace fieldguard
