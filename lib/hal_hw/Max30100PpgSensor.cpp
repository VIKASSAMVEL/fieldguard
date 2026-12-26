#include "Max30100PpgSensor.h"
#include <Arduino.h>

namespace fieldguard {

Max30100PpgSensor::Max30100PpgSensor() : initialized_(false) {}

bool Max30100PpgSensor::begin() {
    initialized_ = pox_.begin();
    return initialized_;
}

void Max30100PpgSensor::update() {
    if (initialized_) {
        pox_.update();
    }
}

void Max30100PpgSensor::setOnBeatDetectedCallback(void (*cb)()) {
    pox_.setOnBeatDetectedCallback(cb);
}

uint8_t Max30100PpgSensor::getSpO2() const {
    if (!initialized_) return 0;
    return const_cast<PulseOximeter&>(pox_).getSpO2();
}

PpgSample Max30100PpgSensor::read() {
    PpgSample s;
    if (!initialized_) {
        s.heart_rate_bpm = 0.0f;
        s.valid = false;
        return s;
    }

    pox_.update();
    float hr = pox_.getHeartRate();
    uint8_t spo2 = pox_.getSpO2();

    // Physiological validity filtering:
    // HR between 35 and 220 bpm and SpO2 >= 70% indicates stable optical contact.
    // Unattached sensors or motion artifacts reporting 0 or out-of-range values
    // are flagged invalid to prevent false positives in HeatStressEstimator.
    s.heart_rate_bpm = hr;
    s.valid = (hr >= 35.0f && hr <= 220.0f && spo2 >= 70);

    return s;
}

}  // namespace fieldguard
