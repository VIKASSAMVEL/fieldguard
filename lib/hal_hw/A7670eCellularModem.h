#pragma once
#include <Arduino.h>
#include <cstddef>
#include "ICellularModem.h"

namespace fieldguard {

// AT-command driver for the SimCom A7670E LTE Cat-1 + GNSS module.
// AT command set matches SimCom's A76XX series documentation; exact
// timing/response parsing should be re-validated once hardware is in hand.
class A7670eCellularModem : public ICellularModem {
public:
    A7670eCellularModem(HardwareSerial& serial, int power_enable_pin);

    bool powerOn() override;
    void powerOff() override;
    bool waitForNetwork(uint32_t timeout_ms) override;
    GnssFix getGnssFix(uint32_t timeout_ms) override;
    SmsResult sendSms(const char* number, const char* message) override;
    bool makeVoiceCall(const char* number) override;

private:
    // Fixed-size scratch buffer for AT responses, avoiding Arduino String's
    // heap churn on a long-running embedded device. AT response lines from
    // the A76XX series are short; this comfortably covers them.
    static constexpr size_t kResponseBufSize = 160;

    HardwareSerial& serial_;
    int power_enable_pin_;
    char response_[kResponseBufSize];

    // Sends an AT command and reads into response_ until it contains
    // `expect` (e.g. "OK") or timeout_ms elapses. Returns whether `expect`
    // was found. response_ holds whatever was read either way.
    bool sendCommand(const char* command, const char* expect, uint32_t timeout_ms);
};

}  // namespace fieldguard
