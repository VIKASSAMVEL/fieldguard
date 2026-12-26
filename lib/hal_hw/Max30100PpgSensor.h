#pragma once
#include <MAX30100_PulseOximeter.h>
#include "IPpgSensor.h"

namespace fieldguard {

class Max30100PpgSensor : public IPpgSensor {
public:
    Max30100PpgSensor();
    bool begin() override;
    PpgSample read() override;

    // Must be serviced frequently in loop for FIFO drain & peak detection
    void update();

    // SpO2 reading in percentage (0-100)
    uint8_t getSpO2() const;

    // Optional beat callback
    void setOnBeatDetectedCallback(void (*cb)());

    bool isInitialized() const { return initialized_; }

private:
    PulseOximeter pox_;
    bool initialized_ = false;
};

}  // namespace fieldguard
