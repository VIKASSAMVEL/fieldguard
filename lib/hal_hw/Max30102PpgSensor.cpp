#include "Max30102PpgSensor.h"
#include <Arduino.h>

namespace fieldguard {

namespace {
constexpr uint32_t kIrFingerThreshold = 50000;
constexpr uint32_t kMinBeatIntervalMs = 300;  // caps at 200 bpm
}  // namespace

bool Max30102PpgSensor::begin() {
    if (!sensor_.begin(Wire, I2C_SPEED_FAST)) return false;
    sensor_.setup();
    sensor_.setPulseAmplitudeRed(0x0A);
    sensor_.setPulseAmplitudeGreen(0);
    return true;
}

PpgSample Max30102PpgSensor::read() {
    PpgSample out;
    uint32_t ir = sensor_.getIR();
    if (ir < kIrFingerThreshold) {
        out.valid = false;
        return out;
    }

    static uint32_t last_ir = 0;
    static bool rising = false;
    uint32_t now = millis();

    // Simple rising-edge peak detector on the IR waveform.
    if (ir > last_ir) {
        rising = true;
    } else if (rising && ir < last_ir) {
        rising = false;
        if (now - last_beat_ms_ >= kMinBeatIntervalMs) {
            uint32_t interval = now - last_beat_ms_;
            if (last_beat_ms_ != 0 && interval > 0) {
                current_bpm_ = 60000.0f / static_cast<float>(interval);
            }
            last_beat_ms_ = now;
        }
    }
    last_ir = ir;

    out.heart_rate_bpm = current_bpm_;
    out.valid = current_bpm_ > 0.0f;
    return out;
}

}  // namespace fieldguard
