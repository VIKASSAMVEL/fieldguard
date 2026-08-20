#pragma once
#include <cstdint>
#include "IHapticFeedback.h"

namespace fieldguard {

class GpioHaptic : public IHapticFeedback {
public:
    GpioHaptic(int buzzer_pin, int vibrator_pin);
    void buzz(uint32_t duration_ms) override;
    void vibrate(uint32_t duration_ms) override;

private:
    int buzzer_pin_;
    int vibrator_pin_;
};

}  // namespace fieldguard
