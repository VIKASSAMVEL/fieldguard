#pragma once
#include <cstdint>

namespace fieldguard {

class IHapticFeedback {
public:
    virtual ~IHapticFeedback() = default;
    virtual void buzz(uint32_t duration_ms) = 0;
    virtual void vibrate(uint32_t duration_ms) = 0;
};

}  // namespace fieldguard
