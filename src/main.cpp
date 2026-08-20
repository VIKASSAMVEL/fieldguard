#include <Arduino.h>
#include <Wire.h>
#include <esp_sleep.h>

#include "config.h"
#include "FallDetector.h"
#include "HeatStressEstimator.h"
#include "PowerScheduler.h"
#include "SosController.h"

#include "Bmi270Imu.h"
#include "Sht30TempHumiditySensor.h"
#include "Tmp117SkinTempSensor.h"
#include "Max30102PpgSensor.h"
#include "A7670eCellularModem.h"
#include "GpioLed.h"
#include "GpioButton.h"
#include "GpioHaptic.h"
#include "AdcPowerSource.h"

using namespace fieldguard;

// Pin numbers are placeholders for the ESP32-S3-DevKitC-1 dev board and
// must be confirmed against the actual wiring once hardware arrives.
namespace pins {
constexpr int kImuInterrupt = 4;   // RTC-capable GPIO, BMI270 INT1
constexpr int kSosButton = 5;      // RTC-capable GPIO, active-low
constexpr int kLed = 6;
constexpr int kBuzzer = 7;
constexpr int kVibrator = 8;
constexpr int kModemPowerEnable = 9;
constexpr int kBatteryAdc = 10;
}  // namespace pins

Config config;
FallDetector fall_detector(config);
HeatStressEstimator heat_estimator(config);
PowerScheduler power_scheduler(config);

Bmi270Imu imu;
Sht30TempHumiditySensor ambient_sensor;
Tmp117SkinTempSensor skin_sensor;
Max30102PpgSensor ppg_sensor;
A7670eCellularModem modem(Serial1, pins::kModemPowerEnable);
GpioLed led(pins::kLed);
GpioButton button(pins::kSosButton);
GpioHaptic haptic(pins::kBuzzer, pins::kVibrator);
AdcPowerSource battery(pins::kBatteryAdc, /*divider_ratio=*/2.0f,
                        config.low_battery_threshold_pct);

SosController sos_controller(config, modem, led, haptic, battery);

WakeReason currentWakeReason() {
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    switch (cause) {
        case ESP_SLEEP_WAKEUP_EXT0: return WakeReason::kImuInterrupt;
        case ESP_SLEEP_WAKEUP_EXT1: return WakeReason::kSosButton;
        default: return WakeReason::kTimer;
    }
}

void enterDeepSleep(uint32_t duration_ms) {
    if (duration_ms > 0) {
        esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(duration_ms) * 1000ULL);
    }
    esp_sleep_enable_ext0_wakeup(static_cast<gpio_num_t>(pins::kImuInterrupt), 1);
    esp_sleep_enable_ext1_wakeup(1ULL << pins::kSosButton, ESP_EXT1_WAKEUP_ANY_HIGH);
    esp_deep_sleep_start();
}

void setup() {
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, /*rx=*/16, /*tx=*/17);
    Wire.begin();

    imu.begin();
    ambient_sensor.begin();
    skin_sensor.begin();
    ppg_sensor.begin();

    WakeReason reason = currentWakeReason();
    bool full_read = power_scheduler.needsFullSensorRead(reason);

    ImuSample imu_sample;
    bool fall_detected = false;
    if (imu.readSample(imu_sample)) {
        fall_detected = fall_detector.update(imu_sample);
    }

    bool heat_detected = false;
    if (full_read) {
        AmbientSample ambient = ambient_sensor.read();
        SkinTempSample skin = skin_sensor.read();
        PpgSample ppg = ppg_sensor.read();
        if (ambient.valid && skin.valid) {
            heat_detected = heat_estimator.update(ambient.temperature_c, ambient.humidity_pct,
                                                    skin.temperature_c, ppg.heart_rate_bpm,
                                                    millis());
        }
    }

    bool button_pressed = button.pressed();
    sos_controller.update(fall_detected, heat_detected, button_pressed, millis());

    // Drain any in-progress SOS send before sleeping again.
    while (sos_controller.state() == SosState::kSending) {
        sos_controller.update(false, false, button.pressed(), millis());
    }

    uint32_t sleep_ms = power_scheduler.nextSleepDurationMs(reason);
    enterDeepSleep(sleep_ms);
}

void loop() {
    // Unreachable: setup() always ends in deep sleep, and waking re-runs setup().
}
