#include "GpioHaptic.h"
#include <Arduino.h>

namespace fieldguard {

GpioHaptic::GpioHaptic(int buzzer_pin, int vibrator_pin)
    : buzzer_pin_(buzzer_pin), vibrator_pin_(vibrator_pin) {
    pinMode(buzzer_pin_, OUTPUT);
    pinMode(vibrator_pin_, OUTPUT);
}

// Blocking pulses: total SOS alert duration is short and infrequent,
// so this trades a brief loop stall for simplicity over a timer/ISR.
void GpioHaptic::buzz(uint32_t duration_ms) {
    digitalWrite(buzzer_pin_, HIGH);
    delay(duration_ms);
    digitalWrite(buzzer_pin_, LOW);
}

void GpioHaptic::vibrate(uint32_t duration_ms) {
    digitalWrite(vibrator_pin_, HIGH);
    delay(duration_ms);
    digitalWrite(vibrator_pin_, LOW);
}

}  // namespace fieldguard
