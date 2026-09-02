#include "GpioButton.h"
#include <Arduino.h>

namespace fieldguard {

GpioButton::GpioButton(int pin) : pin_(pin) {
    pinMode(pin_, INPUT_PULLUP);
}

bool GpioButton::pressed() {
    return digitalRead(pin_) == LOW;
}

}  // namespace fieldguard
