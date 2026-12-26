#pragma once
#include <string>

namespace fieldguard {

/**
 * Hardware abstraction interface for Bluetooth Low Energy Nordic UART Service (NUS).
 * Allows core safety logic and virtual host pods to share identical notification/command
 * semantics without coupling to ESP32 Arduino BLE headers.
 */
class IBleService {
public:
    virtual ~IBleService() = default;
    virtual bool begin(const char* device_name) = 0;
    virtual bool isConnected() const = 0;
    virtual bool notify(const std::string& message) = 0;
    virtual bool pollCommand(std::string& out_command) = 0;
};

}  // namespace fieldguard
