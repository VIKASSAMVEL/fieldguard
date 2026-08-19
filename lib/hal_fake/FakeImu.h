#pragma once
#include "IImu.h"

namespace fieldguard {

class FakeImu : public IImu {
public:
    bool begin() override { return true; }
    bool readSample(ImuSample& out) override {
        out = next_sample;
        return read_succeeds;
    }

    ImuSample next_sample;
    bool read_succeeds = true;
};

}  // namespace fieldguard
