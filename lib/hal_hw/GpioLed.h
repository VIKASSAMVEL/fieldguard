#pragma once
#include <cstdint>
#include "ILed.h"

namespace fieldguard {

class GpioLed : public ILed {
public:
    explicit GpioLed(int pin);
    void setPattern(LedPattern pattern) override;
    // Called every loop iteration to drive blink timing for non-solid patterns.
    void tick(uint32_t now_ms);

private:
    int pin_;
    LedPattern pattern_ = LedPattern::kOff;
    uint32_t last_toggle_ms_ = 0;
    bool led_on_ = false;

    uint32_t blinkIntervalMs() const;
};

}  // namespace fieldguard
