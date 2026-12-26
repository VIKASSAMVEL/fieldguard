#include "Mpu6050Imu.h"
#include <Arduino.h>

namespace fieldguard {

Mpu6050Imu::Mpu6050Imu(uint8_t i2c_addr, TwoWire* wire)
    : i2c_addr_(i2c_addr), wire_(wire) {}

bool Mpu6050Imu::begin() {
    if (!mpu_.begin(i2c_addr_, wire_)) {
        return false;
    }
    // ±8G range for capturing high-energy fall impact spikes
    mpu_.setAccelerometerRange(MPU6050_RANGE_8_G);
    // ±500 deg/s range for human rotational dynamics
    mpu_.setGyroRange(MPU6050_RANGE_500_DEG);
    // 21 Hz low-pass filter to attenuate mechanical noise/jitter
    mpu_.setFilterBandwidth(MPU6050_BAND_21_HZ);
    return true;
}

void Mpu6050Imu::setAccelRange(mpu6050_accel_range_t range) {
    mpu_.setAccelerometerRange(range);
}

void Mpu6050Imu::setGyroRange(mpu6050_gyro_range_t range) {
    mpu_.setGyroRange(range);
}

void Mpu6050Imu::setFilterBandwidth(mpu6050_bandwidth_t bandwidth) {
    mpu_.setFilterBandwidth(bandwidth);
}

bool Mpu6050Imu::readSample(ImuSample& out) {
    sensors_event_t a, g, temp;
    if (!mpu_.getEvent(&a, &g, &temp)) {
        return false;
    }

    constexpr float kStandardGravity = 9.80665f;
    constexpr float kRadToDeg = 57.295779513f;

    // Convert m/s^2 to G
    out.accel_x_g = a.acceleration.x / kStandardGravity;
    out.accel_y_g = a.acceleration.y / kStandardGravity;
    out.accel_z_g = a.acceleration.z / kStandardGravity;

    // Convert rad/s to dps
    out.gyro_x_dps = g.gyro.x * kRadToDeg;
    out.gyro_y_dps = g.gyro.y * kRadToDeg;
    out.gyro_z_dps = g.gyro.z * kRadToDeg;

    out.timestamp_ms = millis();
    return true;
}

}  // namespace fieldguard
