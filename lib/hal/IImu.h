#pragma once
#include <cstdint>

namespace fieldguard {

struct ImuSample {
    float accel_x_g = 0.0f, accel_y_g = 0.0f, accel_z_g = 1.0f;
    float gyro_x_dps = 0.0f, gyro_y_dps = 0.0f, gyro_z_dps = 0.0f;
    uint32_t timestamp_ms = 0;
};

class IImu {
public:
    virtual ~IImu() = default;
    virtual bool begin() = 0;
    virtual bool readSample(ImuSample& out) = 0;
};

}  // namespace fieldguard
