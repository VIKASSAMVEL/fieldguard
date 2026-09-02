#include "GpioLed.h"
#include <Arduino.h>

namespace fieldguard {

GpioLed::GpioLed(int pin) : pin_(pin) {
    pinMode(pin_, OUTPUT);
}

void GpioLed::setPattern(LedPattern pattern) {
    pattern_ = pattern;
}

uint32_t GpioLed::blinkIntervalMs() const {
    switch (pattern_) {
        case LedPattern::kIdleBlink: return 2000;
        case LedPattern::kAlert: return 200;
        case LedPattern::kSending: return 100;
        case LedPattern::kOff: return 0;
    }
    return 0;
}

void GpioLed::tick(uint32_t now_ms) {
    if (pattern_ == LedPattern::kOff) {
        digitalWrite(pin_, LOW);
        return;
    }
    uint32_t interval = blinkIntervalMs();
    if (now_ms - last_toggle_ms_ >= interval) {
        led_on_ = !led_on_;
        digitalWrite(pin_, led_on_ ? HIGH : LOW);
        last_toggle_ms_ = now_ms;
    }
}

}  // namespace fieldguard
