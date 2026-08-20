#pragma once

namespace fieldguard {

struct AmbientSample {
    float temperature_c = 0.0f;
    float humidity_pct = 0.0f;
    bool valid = false;
};

class ITempHumiditySensor {
public:
    virtual ~ITempHumiditySensor() = default;
    virtual bool begin() = 0;
    virtual AmbientSample read() = 0;
};

}  // namespace fieldguard
