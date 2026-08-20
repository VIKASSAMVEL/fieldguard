#include "A7670eCellularModem.h"

namespace fieldguard {

A7670eCellularModem::A7670eCellularModem(HardwareSerial& serial, int power_enable_pin)
    : serial_(serial), power_enable_pin_(power_enable_pin) {}

String A7670eCellularModem::sendCommand(const String& command, const char* expect,
                                         uint32_t timeout_ms) {
    while (serial_.available()) serial_.read();  // flush stale bytes
    serial_.print(command);
    serial_.print("\r\n");

    String response;
    uint32_t start = millis();
    while (millis() - start < timeout_ms) {
        while (serial_.available()) {
            char c = static_cast<char>(serial_.read());
            response += c;
            if (response.indexOf(expect) != -1) return response;
        }
    }
    return response;
}

bool A7670eCellularModem::powerOn() {
    pinMode(power_enable_pin_, OUTPUT);
    digitalWrite(power_enable_pin_, HIGH);
    delay(2000);  // module boot time per A76XX hardware design guide
    String resp = sendCommand("AT", "OK", 3000);
    return resp.indexOf("OK") != -1;
}

void A7670eCellularModem::powerOff() {
    digitalWrite(power_enable_pin_, LOW);
}

bool A7670eCellularModem::waitForNetwork(uint32_t timeout_ms) {
    uint32_t start = millis();
    while (millis() - start < timeout_ms) {
        String resp = sendCommand("AT+CREG?", "+CREG:", 2000);
        // "+CREG: 0,1" (home) or "+CREG: 0,5" (roaming) both mean registered.
        if (resp.indexOf(",1") != -1 || resp.indexOf(",5") != -1) return true;
        delay(1000);
    }
    return false;
}

GnssFix A7670eCellularModem::getGnssFix(uint32_t timeout_ms) {
    GnssFix fix;
    sendCommand("AT+CGNSSPWR=1", "OK", 2000);

    uint32_t start = millis();
    while (millis() - start < timeout_ms) {
        String resp = sendCommand("AT+CGNSSINFO", "+CGNSSINFO:", 2000);
        int idx = resp.indexOf("+CGNSSINFO:");
        if (idx != -1) {
            // Format: +CGNSSINFO: [fix],...,lat,N/S,lon,E/W,... — a full
            // parser needs the real module's exact field order to finalize.
            int comma1 = resp.indexOf(',', idx);
            if (comma1 != -1 && resp.charAt(comma1 + 1) != ',') {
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
    String cmd = String("AT+CMGS=\"") + number + "\"";
    String resp = sendCommand(cmd, ">", 3000);
    if (resp.indexOf(">") == -1) return SmsResult::kFailed;

    serial_.print(message);
    serial_.write(0x1A);  // Ctrl+Z submits the SMS body
    String final_resp = sendCommand("", "+CMGS:", 10000);
    return final_resp.indexOf("+CMGS:") != -1 ? SmsResult::kSent : SmsResult::kFailed;
}

bool A7670eCellularModem::makeVoiceCall(const char* number) {
    String cmd = String("ATD") + number + ";";
    String resp = sendCommand(cmd, "OK", 5000);
    return resp.indexOf("OK") != -1;
}

}  // namespace fieldguard
