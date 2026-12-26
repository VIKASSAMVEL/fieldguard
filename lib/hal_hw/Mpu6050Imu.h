#pragma once
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include "IImu.h"

namespace fieldguard {

class Mpu6050Imu : public IImu {
public:
    explicit Mpu6050Imu(uint8_t i2c_addr = 0x68, TwoWire* wire = &Wire);
    bool begin() override;
    bool readSample(ImuSample& out) override;

    void setAccelRange(mpu6050_accel_range_t range);
    void setGyroRange(mpu6050_gyro_range_t range);
    void setFilterBandwidth(mpu6050_bandwidth_t bandwidth);

private:
    uint8_t i2c_addr_;
    TwoWire* wire_;
    Adafruit_MPU6050 mpu_;
};

}  // namespace fieldguard
