#pragma once

namespace fieldguard {

struct SkinTempSample {
    float temperature_c = 0.0f;
    bool valid = false;
};

class ISkinTempSensor {
public:
    virtual ~ISkinTempSensor() = default;
    virtual bool begin() = 0;
    virtual SkinTempSample read() = 0;
};

}  // namespace fieldguard
