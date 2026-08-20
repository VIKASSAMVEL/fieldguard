#pragma once
#include <MAX30105.h>
#include "IPpgSensor.h"

namespace fieldguard {

// Lightweight IR-peak-based BPM estimator. Maxim's proprietary SpO2
// algorithm is not used; this driver reports heart rate only.
class Max30102PpgSensor : public IPpgSensor {
public:
    bool begin() override;
    PpgSample read() override;

private:
    static constexpr int kBufferSize = 100;
    MAX30105 sensor_;
    uint32_t ir_buffer_[kBufferSize];
    int buffer_index_ = 0;
    uint32_t last_beat_ms_ = 0;
    float current_bpm_ = 0.0f;
};

}  // namespace fieldguard
