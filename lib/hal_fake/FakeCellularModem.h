#pragma once
#include <string>
#include <vector>
#include "ICellularModem.h"

namespace fieldguard {

class FakeCellularModem : public ICellularModem {
public:
    bool powerOn() override {
        power_on_count++;
        return true;
    }
    void powerOff() override { power_off_count++; }
    bool waitForNetwork(uint32_t timeout_ms) override {
        last_network_wait_timeout_ms = timeout_ms;
        return network_available;
    }
    GnssFix getGnssFix(uint32_t timeout_ms) override {
        last_gnss_fix_timeout_ms = timeout_ms;
        return gnss_fix;
    }

    SmsResult sendSms(const char* number, const char* message) override {
        sms_recipients.push_back(std::string(number));
        sms_messages.push_back(std::string(message));
        if (sms_results.empty()) return SmsResult::kFailed;
        SmsResult r = sms_results.front();
        sms_results.erase(sms_results.begin());
        return r;
    }

    bool makeVoiceCall(const char* number) override {
        voice_call_made = true;
        voice_call_number = number;
        return true;
    }

    bool network_available = true;
    GnssFix gnss_fix{12.9716, 77.5946, true};
    std::vector<SmsResult> sms_results;
    std::vector<std::string> sms_recipients;
    std::vector<std::string> sms_messages;
    bool voice_call_made = false;
    std::string voice_call_number;
    int power_on_count = 0;
    int power_off_count = 0;
    uint32_t last_network_wait_timeout_ms = 0;
    uint32_t last_gnss_fix_timeout_ms = 0;
};

}  // namespace fieldguard
