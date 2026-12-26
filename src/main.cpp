#include <Arduino.h>
#include <Wire.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

#include "config.h"
#include "FallDetector.h"
#include "HeatStressEstimator.h"
#include "PowerScheduler.h"
#include "SosController.h"

#include "Bmi270Imu.h"
#include "Mpu6050Imu.h"
#include "Sht30TempHumiditySensor.h"
#include "Tmp117SkinTempSensor.h"
#include "Max30102PpgSensor.h"
#include "Max30100PpgSensor.h"
#include "A7670eCellularModem.h"
#include "GpioLed.h"
#include "GpioButton.h"
#include "GpioHaptic.h"
#include "AdcPowerSource.h"
#include "Esp32BleUartService.h"

using namespace fieldguard;

// Pin numbers configured for Seeed Studio XIAO ESP32-S3 and DevKit
namespace pins {
#if defined(XIAO_ESP32S3) || defined(ARDUINO_XIAO_ESP32S3)
constexpr int kSda = 5;
constexpr int kScl = 6;
constexpr int kImuInterrupt = 4;  // RTC-capable GPIO
constexpr int kSosButton = 3;     // Active-low
constexpr int kLed = 21;          // Built-in yellow user LED (active-low)
constexpr int kBuzzer = 7;
constexpr int kVibrator = 8;
constexpr int kModemPowerEnable = 9;
constexpr int kBatteryAdc = 1;
#else
constexpr int kSda = 5;
constexpr int kScl = 6;
constexpr int kImuInterrupt = 4;  // RTC-capable GPIO, BMI270 INT1
constexpr int kSosButton = 5;     // RTC-capable GPIO, active-low
constexpr int kLed = 6;
constexpr int kBuzzer = 7;
constexpr int kVibrator = 8;
constexpr int kModemPowerEnable = 9;
constexpr int kBatteryAdc = 10;
#endif
}  // namespace pins

Config config;
FallDetector fall_detector(config);
HeatStressEstimator heat_estimator(config);
PowerScheduler power_scheduler(config);

#if defined(XIAO_ESP32S3) || defined(ARDUINO_XIAO_ESP32S3) || defined(USE_MPU6050)
Mpu6050Imu imu;
Max30100PpgSensor ppg_sensor;
#else
Bmi270Imu imu;
Max30102PpgSensor ppg_sensor;
#endif

Sht30TempHumiditySensor ambient_sensor;
Tmp117SkinTempSensor skin_sensor;
A7670eCellularModem modem(Serial1, pins::kModemPowerEnable);
GpioLed led(pins::kLed);
GpioButton button(pins::kSosButton);
GpioHaptic haptic(pins::kBuzzer, pins::kVibrator);
AdcPowerSource battery(pins::kBatteryAdc, /*divider_ratio=*/2.0f, config.low_battery_threshold_pct);
Esp32BleUartService ble_service;

SosController sos_controller(config, modem, led, haptic, battery);

// Deep sleep powers off ordinary RAM, so every global above is reconstructed
// from scratch on each deep-sleep wake. RTC memory is the only region that
// survives deep sleep (it's only reset on power-on), so the state each core
// module actually needs to resume correctly -- fall/impact tracking, the
// heat-stress averaging window, and the SOS cooldown/debounce timers -- is
// snapshotted here right before sleeping and restored right after waking.
// Declaring these with an initializer applies it exactly once, at first
// power-on; deep-sleep wakes leave the prior contents untouched.
RTC_DATA_ATTR FallDetector::PersistedState rtc_fall_state;
RTC_DATA_ATTR HeatStressEstimator::PersistedState rtc_heat_state;
RTC_DATA_ATTR SosController::PersistedState rtc_sos_state;

void restorePersistedState() {
    fall_detector.setState(rtc_fall_state);
    heat_estimator.setState(rtc_heat_state);
    sos_controller.setState(rtc_sos_state);
}

void savePersistedState() {
    rtc_fall_state = fall_detector.getState();
    rtc_heat_state = heat_estimator.getState();
    rtc_sos_state = sos_controller.getState();
}

// Prints the reset cause on every boot, deep-sleep wakes included -- with no
// display and no persistent log storage, this line over USB serial is the
// only field-debugging signal available for diagnosing an unexpected
// brownout, panic, or watchdog reset after the fact on a bench.
void logResetReason() {
    const char* label = "UNKNOWN";
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON: label = "POWERON"; break;
        case ESP_RST_EXT: label = "EXTERNAL"; break;
        case ESP_RST_SW: label = "SOFTWARE"; break;
        case ESP_RST_PANIC: label = "PANIC"; break;
        case ESP_RST_INT_WDT: label = "INTERRUPT_WATCHDOG"; break;
        case ESP_RST_TASK_WDT: label = "TASK_WATCHDOG"; break;
        case ESP_RST_WDT: label = "OTHER_WATCHDOG"; break;
        case ESP_RST_DEEPSLEEP: label = "DEEP_SLEEP_WAKE"; break;
        case ESP_RST_BROWNOUT: label = "BROWNOUT"; break;
        case ESP_RST_SDIO: label = "SDIO"; break;
        default: break;
    }
    Serial.printf("[FieldGuard] boot reason: %s\n", label);
}

WakeReason currentWakeReason() {
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    switch (cause) {
        case ESP_SLEEP_WAKEUP_EXT0: return WakeReason::kImuInterrupt;
        case ESP_SLEEP_WAKEUP_EXT1: return WakeReason::kSosButton;
        default: return WakeReason::kTimer;
    }
}

void enterDeepSleep(uint32_t duration_ms) {
    savePersistedState();
    if (duration_ms > 0) {
        esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(duration_ms) * 1000ULL);
    }
    esp_sleep_enable_ext0_wakeup(static_cast<gpio_num_t>(pins::kImuInterrupt), 1);
    esp_sleep_enable_ext1_wakeup(1ULL << pins::kSosButton, ESP_EXT1_WAKEUP_ANY_HIGH);
    esp_deep_sleep_start();
}

// Unlike deep sleep, light sleep keeps RAM and peripheral state intact, so
// polling the IMU across a light-sleep tick costs nothing beyond the tick
// itself -- no BMI270 re-init, no ESP32-S3 reboot. Used only while actively
// confirming a suspected fall, where deep-sleep's per-tick reboot cost would
// otherwise dominate the whole stillness window. No RTC save/restore needed
// here: light sleep never leaves this invocation of setup().
void lightSleepTick(uint32_t duration_ms) {
    esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(duration_ms) * 1000ULL);
    esp_light_sleep_start();
}

// Drains an in-progress SOS send before the caller sleeps again.
void drainSending() {
    while (sos_controller.state() == SosState::kSending) {
        sos_controller.update(false, false, button.pressed(), millis());
    }
}

// A single degraded/noisy I2C read must not blacklist a sensor for the
// whole cycle: retry once before falling back to "unavailable" for this
// cycle's fall/heat evaluation, per the design's sensor-failure policy.
bool readImuWithRetry(ImuSample& out) {
    return imu.readSample(out) || imu.readSample(out);
}

AmbientSample readAmbientWithRetry() {
    AmbientSample s = ambient_sensor.read();
    return s.valid ? s : ambient_sensor.read();
}

SkinTempSample readSkinWithRetry() {
    SkinTempSample s = skin_sensor.read();
    return s.valid ? s : skin_sensor.read();
}

PpgSample readPpgWithRetry() {
    PpgSample s = ppg_sensor.read();
    return s.valid ? s : ppg_sensor.read();
}

void setup() {
    Serial.begin(115200);
    logResetReason();

    // Hang safety net: if anything in this setup() run (a wedged I2C bus, a
    // modem stuck mid-exchange) fails to return within watchdog_timeout_s,
    // panic and reboot rather than skipping deep sleep and draining the
    // battery silently until the device is unresponsive in the field.
    esp_task_wdt_init(config.watchdog_timeout_s, /*panic=*/true);
    esp_task_wdt_add(nullptr);

    Serial1.begin(115200, SERIAL_8N1, /*rx=*/16, /*tx=*/17);
    Wire.begin(pins::kSda, pins::kScl);

    imu.begin();
    ambient_sensor.begin();
    skin_sensor.begin();
    ppg_sensor.begin();
    ble_service.begin(config.ble_device_name);
    sos_controller.attachBle(&ble_service);
    esp_task_wdt_reset();

    restorePersistedState();

    WakeReason reason = currentWakeReason();
    bool full_read = power_scheduler.needsFullSensorRead(reason);

    ImuSample imu_sample;
    bool fall_detected = false;
    bool imu_ok = readImuWithRetry(imu_sample);
    if (imu_ok) {
        fall_detected = fall_detector.update(imu_sample);
    } else {
        Serial.println("[FieldGuard] IMU read degraded this cycle");
    }

    bool heat_detected = false;
    if (full_read) {
        AmbientSample ambient = readAmbientWithRetry();
        SkinTempSample skin = readSkinWithRetry();
        PpgSample ppg = readPpgWithRetry();
        if (!ambient.valid || !skin.valid) {
            Serial.println("[FieldGuard] ambient/skin sensor degraded this cycle");
        }
        if (ambient.valid || skin.valid) {
            HeatEvalResult hr = heat_estimator.updateWithMetrics(
                ambient.temperature_c, ambient.humidity_pct, skin.temperature_c,
                ppg.heart_rate_bpm, millis(), ppg.valid, ambient.valid, skin.valid);
            heat_detected = hr.alert || hr.tier == HeatRiskTier::kCriticalAlarm;
        }
    }
    esp_task_wdt_reset();

    if (fall_detected || heat_detected) {
        Serial.printf("[FieldGuard] event: fall=%d heat=%d\n", fall_detected, heat_detected);
    }
    sos_controller.update(fall_detected, heat_detected, button.pressed(), millis());
    drainSending();
    esp_task_wdt_reset();

    // Keep confirming a suspected fall with cheap, instant-wake light-sleep
    // ticks instead of returning to deep sleep, which would pay a full
    // BMI270 re-init on every poll during the stillness window.
    uint32_t poll_ms = power_scheduler.nextSleepDurationMs(WakeReason::kImuInterrupt);
    while (fall_detector.isTrackingImpact()) {
        lightSleepTick(poll_ms);
        bool tracking_fall_detected = false;
        if (readImuWithRetry(imu_sample)) {
            tracking_fall_detected = fall_detector.update(imu_sample);
        }
        sos_controller.update(tracking_fall_detected, false, button.pressed(), millis());
        drainSending();
        esp_task_wdt_reset();
    }

    // One-shot low-battery notice and reduced sampling cadence; never
    // suppresses fall/heat/manual SOS behavior above.
    BatteryStatus battery_status = sos_controller.checkLowBattery();
    if (battery_status.low) {
        Serial.printf("[FieldGuard] battery low: %.0f%%\n", battery_status.percentage);
    }
    esp_task_wdt_reset();

    uint32_t sleep_ms = power_scheduler.nextSleepDurationMs(reason, battery_status.low);
    Serial.printf("[FieldGuard] sleeping %u ms (sos_state=%d)\n", sleep_ms,
                  static_cast<int>(sos_controller.state()));
    enterDeepSleep(sleep_ms);
}

void loop() {
    // Unreachable: setup() always ends in deep sleep, and waking re-runs setup().
}
