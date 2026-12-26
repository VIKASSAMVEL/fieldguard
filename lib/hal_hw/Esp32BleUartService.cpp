#include "Esp32BleUartService.h"

#ifdef ARDUINO
#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

namespace fieldguard {

namespace {
constexpr const char* kNusServiceUuid = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
constexpr const char* kNusRxUuid = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
constexpr const char* kNusTxUuid = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";

BLEServer* g_server = nullptr;
BLECharacteristic* g_tx_char = nullptr;
}  // namespace

class BleServerCb : public BLEServerCallbacks {
public:
    explicit BleServerCb(Esp32BleUartService* svc) : svc_(svc) {}
    void onConnect(BLEServer*) override { svc_->connected_ = true; }
    void onDisconnect(BLEServer*) override { svc_->connected_ = false; }

private:
    Esp32BleUartService* svc_;
};

class BleRxCb : public BLECharacteristicCallbacks {
public:
    explicit BleRxCb(Esp32BleUartService* svc) : svc_(svc) {}
    void onWrite(BLECharacteristic* ch) override {
        std::string raw = ch->getValue();
        while (!raw.empty() &&
               (raw.back() == '\r' || raw.back() == '\n' || raw.back() == ' ' ||
                raw.back() == '\t')) {
            raw.pop_back();
        }
        size_t start = 0;
        while (start < raw.size() && (raw[start] == ' ' || raw[start] == '\t')) {
            ++start;
        }
        if (start < raw.size()) {
            svc_->rx_queue_.push_back(raw.substr(start));
        }
    }

private:
    Esp32BleUartService* svc_;
};

bool Esp32BleUartService::begin(const char* device_name) {
    BLEDevice::init(device_name ? device_name : "FieldGuard-Pod1");
    BLEDevice::setMTU(247);
    g_server = BLEDevice::createServer();
    g_server->setCallbacks(new BleServerCb(this));

    BLEService* service = g_server->createService(kNusServiceUuid);
    g_tx_char = service->createCharacteristic(
        kNusTxUuid, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
    g_tx_char->addDescriptor(new BLE2902());

    BLECharacteristic* rx_char = service->createCharacteristic(
        kNusRxUuid, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
    rx_char->setCallbacks(new BleRxCb(this));

    service->start();
    BLEAdvertising* adv = BLEDevice::getAdvertising();
    adv->addServiceUUID(kNusServiceUuid);
    adv->setScanResponse(true);
    BLEDevice::startAdvertising();
    return true;
}

bool Esp32BleUartService::isConnected() const {
    return connected_;
}

bool Esp32BleUartService::notify(const std::string& message) {
    if (!connected_ || g_tx_char == nullptr) return false;
    size_t len = message.size();
    size_t offset = 0;
    while (offset < len) {
        size_t chunk = (len - offset > 180) ? 180 : (len - offset);
        g_tx_char->setValue(
            const_cast<uint8_t*>(reinterpret_cast<const uint8_t*>(message.data() + offset)),
            chunk);
        g_tx_char->notify();
        offset += chunk;
        if (offset < len) delay(8);
    }
    return true;
}

bool Esp32BleUartService::pollCommand(std::string& out_command) {
    if (rx_queue_.empty()) return false;
    out_command = rx_queue_.front();
    rx_queue_.pop_front();
    return true;
}

void Esp32BleUartService::handleDisconnectRecovery() {
    if (!connected_ && old_connected_) {
        if (g_server != nullptr) g_server->startAdvertising();
        old_connected_ = false;
    } else if (connected_ && !old_connected_) {
        old_connected_ = true;
    }
}

}  // namespace fieldguard
#endif
