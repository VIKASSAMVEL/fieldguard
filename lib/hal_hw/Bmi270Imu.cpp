#include "Bmi270Imu.h"
#include <Arduino.h>

namespace fieldguard {

namespace {
constexpr float kGravityMs2 = 9.80665f;
constexpr float kRadToDeg = 180.0f / 3.14159265f;
}  // namespace

bool Bmi270Imu::begin() { return bmi_.begin_I2C(); }

bool Bmi270Imu::readSample(ImuSample& out) {
    sensors_event_t accel, gyro, temp;
    if (!bmi_.getEvent(&accel, &gyro, &temp)) return false;

    out.accel_x_g = accel.acceleration.x / kGravityMs2;
    out.accel_y_g = accel.acceleration.y / kGravityMs2;
    out.accel_z_g = accel.acceleration.z / kGravityMs2;
    out.gyro_x_dps = gyro.gyro.x * kRadToDeg;
    out.gyro_y_dps = gyro.gyro.y * kRadToDeg;
    out.gyro_z_dps = gyro.gyro.z * kRadToDeg;
    out.timestamp_ms = millis();
    return true;
}

}  // namespace fieldguard
