#include "SosController.h"
#include <cstdio>

namespace fieldguard {

SosController::SosController(const Config& config, ICellularModem& modem, ILed& led,
                             IHapticFeedback& haptic, IPowerSource& power)
    : config_(config), modem_(modem), led_(led), haptic_(haptic), power_(power) {}

const char* SosController::eventLabel() const {
    switch (pending_event_) {
        case SosEvent::kFall: return "FALL";
        case SosEvent::kHeat: return "HEAT STRESS";
        case SosEvent::kManual: return "MANUAL SOS";
    }
    return "SOS";
}

void SosController::update(bool fall_detected, bool heat_detected, bool button_pressed,
                           uint32_t now_ms) {
    switch (state_) {
        case SosState::kNormal: {
            led_.setPattern(LedPattern::kIdleBlink);
            if (button_pressed) {
                pending_event_ = SosEvent::kManual;
                state_ = SosState::kAlert;
            } else if (fall_detected || heat_detected) {
                pending_event_ = fall_detected ? SosEvent::kFall : SosEvent::kHeat;
                state_ = SosState::kSuspect;
                suspect_since_ms_ = now_ms;
            }
            break;
        }
        case SosState::kSuspect: {
            if (button_pressed) {
                pending_event_ = SosEvent::kManual;
                state_ = SosState::kAlert;
                break;
            }
            if (!fall_detected && !heat_detected) {
                state_ = SosState::kNormal;
                break;
            }
            if (now_ms - suspect_since_ms_ >= config_.sos_suspect_debounce_ms) {
                if (config_.sos_enable_pre_alert) {
                    state_ = SosState::kPreAlert;
                    pre_alert_since_ms_ = now_ms;
                    led_.setPattern(LedPattern::kAlert);
                    haptic_.buzz(250);
                    haptic_.vibrate(250);
                    if (ble_ != nullptr) {
                        char note[128];
                        std::snprintf(note, sizeof(note),
                                      "[ALERT:PRE_ALERT] %s | %us Cancel Window Active\n",
                                      eventLabel(), config_.sos_pre_alert_window_ms / 1000U);
                        ble_->notify(note);
                    }
                } else {
                    state_ = SosState::kAlert;
                }
            }
            break;
        }
        case SosState::kPreAlert: {
            if (button_pressed) {
                pending_event_ = SosEvent::kManual;
                enterSending();
                driveSending(now_ms);
                break;
            }
            led_.setPattern(LedPattern::kAlert);
            if (now_ms - pre_alert_since_ms_ >= config_.sos_pre_alert_window_ms) {
                enterSending();
                driveSending(now_ms);
            }
            break;
        }
        case SosState::kAlert:
            enterSending();
            driveSending(now_ms);
            break;
        case SosState::kSending: driveSending(now_ms); break;
        case SosState::kCooldown:
            led_.setPattern(LedPattern::kIdleBlink);
            if (now_ms >= cooldown_until_ms_) {
                state_ = SosState::kNormal;
            }
            break;
    }
}

bool SosController::cancel(const char* source, uint32_t now_ms) {
    (void)now_ms;
    if (state_ == SosState::kSuspect || state_ == SosState::kPreAlert ||
        state_ == SosState::kAlert || state_ == SosState::kSending ||
        state_ == SosState::kCooldown) {
        state_ = SosState::kNormal;
        led_.setPattern(LedPattern::kIdleBlink);
        if (ble_ != nullptr) {
            char msg[128];
            std::snprintf(msg, sizeof(msg),
                          "[INFO:CANCELLED] Alert aborted via %s. Status NORMAL.\n",
                          source ? source : "Cancel");
            ble_->notify(msg);
        }
        return true;
    }
    return false;
}

uint32_t SosController::preAlertRemainingMs(uint32_t now_ms) const {
    if (state_ != SosState::kPreAlert) return 0;
    uint32_t elapsed = now_ms - pre_alert_since_ms_;
    if (elapsed >= config_.sos_pre_alert_window_ms) return 0;
    return config_.sos_pre_alert_window_ms - elapsed;
}

void SosController::enterSending() {
    led_.setPattern(LedPattern::kAlert);
    haptic_.buzz(500);
    haptic_.vibrate(500);
    modem_.powerOn();
    sms_attempts_ = 0;
    state_ = SosState::kSending;
}

void SosController::driveSending(uint32_t now_ms) {
    led_.setPattern(LedPattern::kSending);

    bool has_network = modem_.waitForNetwork(config_.sos_network_wait_timeout_ms);
    GnssFix fix = has_network ? modem_.getGnssFix(config_.sos_gnss_fix_timeout_ms) : GnssFix();

    BatteryStatus battery = power_.read();
    char message[128];
    if (fix.valid) {
        std::snprintf(message, sizeof(message), "FieldGuard SOS: %s at %.6f,%.6f battery %.0f%%",
                      eventLabel(), fix.latitude, fix.longitude, battery.percentage);
    } else {
        std::snprintf(message, sizeof(message),
                      "FieldGuard SOS: %s location unavailable battery %.0f%%", eventLabel(),
                      battery.percentage);
    }

    SmsResult result = modem_.sendSms(config_.sos_primary_contact, message);
    if (result == SmsResult::kSent) {
        if (ble_ != nullptr) {
            char ble_msg[160];
            std::snprintf(ble_msg, sizeof(ble_msg), "[ALERT:DISPATCHED] %s\n", message);
            ble_->notify(ble_msg);
        }
        modem_.powerOff();
        cooldown_until_ms_ = now_ms + config_.sos_cooldown_ms;
        state_ = SosState::kCooldown;
        led_.setPattern(LedPattern::kIdleBlink);
        return;
    }
    retryOrFallback(now_ms);
}

BatteryStatus SosController::checkLowBattery() {
    BatteryStatus battery = power_.read();

    if (battery.low && !low_battery_alert_sent_ && state_ == SosState::kNormal) {
        char message[64];
        std::snprintf(message, sizeof(message), "FieldGuard: battery low (%.0f%%)",
                      battery.percentage);
        modem_.powerOn();
        modem_.sendSms(config_.sos_primary_contact, message);
        modem_.powerOff();
        low_battery_alert_sent_ = true;
    } else if (!battery.low && low_battery_alert_sent_ &&
               battery.percentage >= config_.low_battery_recovery_pct) {
        low_battery_alert_sent_ = false;
    }
    return battery;
}

void SosController::retryOrFallback(uint32_t now_ms) {
    sms_attempts_++;
    if (sms_attempts_ >= config_.sos_sms_retry_limit) {
        modem_.makeVoiceCall(config_.sos_primary_contact);
        modem_.powerOff();
        cooldown_until_ms_ = now_ms + config_.sos_cooldown_ms;
        state_ = SosState::kCooldown;
        led_.setPattern(LedPattern::kIdleBlink);
    }
    // Otherwise stay in kSending; the next update() call (spaced by the
    // app layer's duty cycle) retries the send.
}

}  // namespace fieldguard
