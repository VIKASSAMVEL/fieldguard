#pragma once

namespace fieldguard {

enum class LedPattern { kOff, kIdleBlink, kAlert, kSending };

class ILed {
public:
    virtual ~ILed() = default;
    virtual void setPattern(LedPattern pattern) = 0;
};

}  // namespace fieldguard
