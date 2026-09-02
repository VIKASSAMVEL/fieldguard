#include "A7670eCellularModem.h"
#include <cstdio>
#include <cstring>

namespace fieldguard {

A7670eCellularModem::A7670eCellularModem(HardwareSerial& serial, int power_enable_pin)
    : serial_(serial), power_enable_pin_(power_enable_pin) {
    response_[0] = '\0';
}

bool A7670eCellularModem::sendCommand(const char* command, const char* expect,
                                       uint32_t timeout_ms) {
    while (serial_.available()) serial_.read();  // flush stale bytes
    serial_.print(command);
    serial_.print("\r\n");

    size_t len = 0;
    response_[0] = '\0';
    uint32_t start = millis();
    while (millis() - start < timeout_ms) {
        if (!serial_.available()) {
            // Yield instead of busy-spinning: on ESP32 a tight loop here
            // starves the idle task long enough to trip its own watchdog,
            // which would reset the chip mid-SOS-send -- the one path that
            // must never self-interrupt.
            delay(1);
            continue;
        }
        while (serial_.available()) {
            if (len + 1 < kResponseBufSize) {
                response_[len++] = static_cast<char>(serial_.read());
                response_[len] = '\0';
            } else {
                serial_.read();  // discard once the scratch buffer is full
            }
            if (strstr(response_, expect) != nullptr) return true;
        }
    }
    return false;
}

bool A7670eCellularModem::powerOn() {
    pinMode(power_enable_pin_, OUTPUT);
    digitalWrite(power_enable_pin_, HIGH);
    delay(2000);  // module boot time per A76XX hardware design guide
    return sendCommand("AT", "OK", 3000);
}

void A7670eCellularModem::powerOff() {
    digitalWrite(power_enable_pin_, LOW);
}

bool A7670eCellularModem::waitForNetwork(uint32_t timeout_ms) {
    uint32_t start = millis();
    while (millis() - start < timeout_ms) {
        sendCommand("AT+CREG?", "+CREG:", 2000);
        // "+CREG: 0,1" (home) or "+CREG: 0,5" (roaming) both mean registered.
        if (strstr(response_, ",1") != nullptr || strstr(response_, ",5") != nullptr) return true;
        delay(1000);
    }
    return false;
}

GnssFix A7670eCellularModem::getGnssFix(uint32_t timeout_ms) {
    GnssFix fix;
    sendCommand("AT+CGNSSPWR=1", "OK", 2000);

    uint32_t start = millis();
    while (millis() - start < timeout_ms) {
        sendCommand("AT+CGNSSINFO", "+CGNSSINFO:", 2000);
        char* found = strstr(response_, "+CGNSSINFO:");
        if (found != nullptr) {
            // Format: +CGNSSINFO: [fix],...,lat,N/S,lon,E/W,... — a full
            // parser needs the real module's exact field order to finalize.
            char* comma1 = strchr(found, ',');
            if (comma1 != nullptr && comma1[1] != ',' && comma1[1] != '\0') {
                // Fix present; leave precise lat/long parsing for
                // hardware bring-up once field order is confirmed live.
                fix.valid = false;
            }
        }
        delay(2000);
    }
    return fix;
}

SmsResult A7670eCellularModem::sendSms(const char* number, const char* message) {
    sendCommand("AT+CMGF=1", "OK", 2000);

    char cmd[48];
    snprintf(cmd, sizeof(cmd), "AT+CMGS=\"%s\"", number);
    if (!sendCommand(cmd, ">", 3000)) return SmsResult::kFailed;

    serial_.print(message);
    serial_.write(0x1A);  // Ctrl+Z submits the SMS body
    return sendCommand("", "+CMGS:", 10000) ? SmsResult::kSent : SmsResult::kFailed;
}

bool A7670eCellularModem::makeVoiceCall(const char* number) {
    char cmd[48];
    snprintf(cmd, sizeof(cmd), "ATD%s;", number);
    return sendCommand(cmd, "OK", 5000);
}

}  // namespace fieldguard
