#pragma once
#include <deque>
#include <string>
#include <vector>
#include "IBleService.h"

namespace fieldguard {

/**
 * Deterministic in-memory BLE NUS fake for Unity unit tests and the host Virtual Pod.
 */
class FakeBleService : public IBleService {
public:
    bool started = false;
    bool connected = true;
    std::string device_name;
    std::vector<std::string> tx_messages;
    std::deque<std::string> rx_queue;

    bool begin(const char* name) override {
        device_name = name ? name : "";
        started = true;
        return true;
    }

    bool isConnected() const override { return started && connected; }

    bool notify(const std::string& message) override {
        if (!isConnected()) return false;
        tx_messages.push_back(message);
        return true;
    }

    bool pollCommand(std::string& out_command) override {
        if (rx_queue.empty()) return false;
        out_command = rx_queue.front();
        rx_queue.pop_front();
        return true;
    }

    void injectCommand(const std::string& cmd) { rx_queue.push_back(cmd); }
};

}  // namespace fieldguard
