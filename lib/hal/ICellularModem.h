#pragma once
#include <cstdint>

namespace fieldguard {

struct GnssFix {
    double latitude = 0.0;
    double longitude = 0.0;
    bool valid = false;
};

enum class SmsResult { kSent, kFailed };

class ICellularModem {
public:
    virtual ~ICellularModem() = default;
    virtual bool powerOn() = 0;
    virtual void powerOff() = 0;
    virtual bool waitForNetwork(uint32_t timeout_ms) = 0;
    virtual GnssFix getGnssFix(uint32_t timeout_ms) = 0;
    virtual SmsResult sendSms(const char* number, const char* message) = 0;
    virtual bool makeVoiceCall(const char* number) = 0;
};

}  // namespace fieldguard
