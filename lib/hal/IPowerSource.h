#pragma once

namespace fieldguard {

struct BatteryStatus {
    float percentage = 100.0f;
    bool low = false;
};

class IPowerSource {
public:
    virtual ~IPowerSource() = default;
    virtual BatteryStatus read() = 0;
};

}  // namespace fieldguard
