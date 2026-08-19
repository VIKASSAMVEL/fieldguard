#pragma once
#include "ILed.h"

namespace fieldguard {

class FakeLed : public ILed {
public:
    void setPattern(LedPattern pattern) override { last_pattern = pattern; }
    LedPattern last_pattern = LedPattern::kOff;
};

}  // namespace fieldguard
