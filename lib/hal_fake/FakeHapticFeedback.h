#pragma once
#include "IHapticFeedback.h"

namespace fieldguard {

class FakeHapticFeedback : public IHapticFeedback {
public:
    void buzz(uint32_t) override { buzz_count++; }
    void vibrate(uint32_t) override { vibrate_count++; }
    int buzz_count = 0;
    int vibrate_count = 0;
};

}  // namespace fieldguard
