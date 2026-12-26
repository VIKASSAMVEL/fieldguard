#pragma once
#include <cstdint>
#include "IBleService.h"
#include "ICellularModem.h"
#include "ILed.h"
#include "IHapticFeedback.h"
#include "IPowerSource.h"
#include "config.h"

namespace fieldguard {

enum class SosState { kNormal, kSuspect, kPreAlert, kAlert, kSending, kCooldown };
enum class SosEvent { kFall, kHeat, kManual };

class SosController {
public:
    SosController(const Config& config, ICellularModem& modem, ILed& led, IHapticFeedback& haptic,
                  IPowerSource& power);

    void attachBle(IBleService* ble) { ble_ = ble; }
    void update(bool fall_detected, bool heat_detected, bool button_pressed, uint32_t now_ms);
    bool cancel(const char* source, uint32_t now_ms);
    uint32_t preAlertRemainingMs(uint32_t now_ms) const;
    SosState state() const { return state_; }
    SosEvent pendingEvent() const { return pending_event_; }

    // Sends a one-shot "battery low" SMS the first time the battery reads
    // low while idle (never interrupts an in-progress SOS), then suppresses
    // further alerts until the battery recovers past the config hysteresis
    // margin. Returns the current reading so callers (e.g. PowerScheduler)
    // can also react to it without a second ADC read. Call once per duty
    // cycle from the app layer.
    BatteryStatus checkLowBattery();

    // Plain-data snapshot of the state machine. ESP32 deep sleep does not
    // retain ordinary RAM, so the app layer copies this into RTC memory
    // before sleeping and restores it on wake -- otherwise cooldown/debounce
    // timers and the low-battery one-shot latch would silently reset on
    // every deep-sleep cycle.
    struct PersistedState {
        SosState state = SosState::kNormal;
        SosEvent pending_event = SosEvent::kManual;
        uint32_t suspect_since_ms = 0;
        uint32_t pre_alert_since_ms = 0;
        uint32_t cooldown_until_ms = 0;
        uint8_t sms_attempts = 0;
        bool low_battery_alert_sent = false;
    };

    PersistedState getState() const {
        PersistedState s;
        s.state = state_;
        s.pending_event = pending_event_;
        s.suspect_since_ms = suspect_since_ms_;
        s.pre_alert_since_ms = pre_alert_since_ms_;
        s.cooldown_until_ms = cooldown_until_ms_;
        s.sms_attempts = sms_attempts_;
        s.low_battery_alert_sent = low_battery_alert_sent_;
        return s;
    }
    void setState(const PersistedState& s) {
        state_ = s.state;
        pending_event_ = s.pending_event;
        suspect_since_ms_ = s.suspect_since_ms;
        pre_alert_since_ms_ = s.pre_alert_since_ms;
        cooldown_until_ms_ = s.cooldown_until_ms;
        sms_attempts_ = s.sms_attempts;
        low_battery_alert_sent_ = s.low_battery_alert_sent;
    }

private:
    const Config& config_;
    ICellularModem& modem_;
    ILed& led_;
    IHapticFeedback& haptic_;
    IPowerSource& power_;
    IBleService* ble_ = nullptr;

    SosState state_ = SosState::kNormal;
    SosEvent pending_event_ = SosEvent::kManual;
    uint32_t suspect_since_ms_ = 0;
    uint32_t pre_alert_since_ms_ = 0;
    uint32_t cooldown_until_ms_ = 0;
    uint8_t sms_attempts_ = 0;
    bool low_battery_alert_sent_ = false;

    void enterSending();
    void driveSending(uint32_t now_ms);
    void retryOrFallback(uint32_t now_ms);
    const char* eventLabel() const;
};

}  // namespace fieldguard
