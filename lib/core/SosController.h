#pragma once
#include <cstdint>
#include "ICellularModem.h"
#include "ILed.h"
#include "IHapticFeedback.h"
#include "IPowerSource.h"
#include "config.h"

namespace fieldguard {

enum class SosState { kNormal, kSuspect, kAlert, kSending, kCooldown };
enum class SosEvent { kFall, kHeat, kManual };

class SosController {
public:
    SosController(const Config& config, ICellularModem& modem, ILed& led,
                  IHapticFeedback& haptic, IPowerSource& power);

    void update(bool fall_detected, bool heat_detected, bool button_pressed,
                uint32_t now_ms);
    SosState state() const { return state_; }

private:
    const Config& config_;
    ICellularModem& modem_;
    ILed& led_;
    IHapticFeedback& haptic_;
    IPowerSource& power_;

    SosState state_ = SosState::kNormal;
    SosEvent pending_event_ = SosEvent::kManual;
    uint32_t suspect_since_ms_ = 0;
    uint32_t cooldown_until_ms_ = 0;
    uint8_t sms_attempts_ = 0;

    void enterSending();
    void driveSending(uint32_t now_ms);
    void retryOrFallback(uint32_t now_ms);
    const char* eventLabel() const;
};

}  // namespace fieldguard
