#pragma once
#include <deque>
#include <string>
#include "IBleService.h"

namespace fieldguard {

/**
 * ESP32-S3 BLE 5.0 Nordic UART Service (NUS) implementation.
 * Advertises with Service UUID 6E400001-B5A3-F393-E0A9-E50E24DCCA9E.
 */
class Esp32BleUartService : public IBleService {
public:
    bool begin(const char* device_name) override;
    bool isConnected() const override;
    bool notify(const std::string& message) override;
    bool pollCommand(std::string& out_command) override;
    void handleDisconnectRecovery();

private:
    bool connected_ = false;
    bool old_connected_ = false;
    std::deque<std::string> rx_queue_;

    friend class BleServerCb;
    friend class BleRxCb;
};

}  // namespace fieldguard
