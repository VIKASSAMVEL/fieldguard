#pragma once
#include <Arduino.h>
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
    HardwareSerial& serial_;
    int power_enable_pin_;

    // Sends an AT command and waits up to timeout_ms for a line containing
    // `expect` (e.g. "OK"). Returns the last response line read.
    String sendCommand(const String& command, const char* expect, uint32_t timeout_ms);
};

}  // namespace fieldguard
