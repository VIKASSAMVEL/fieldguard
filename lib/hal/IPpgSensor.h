#pragma once

namespace fieldguard {

struct PpgSample {
    float heart_rate_bpm = 0.0f;
    bool valid = false;
};

class IPpgSensor {
public:
    virtual ~IPpgSensor() = default;
    virtual bool begin() = 0;
    virtual PpgSample read() = 0;
};

}  // namespace fieldguard
