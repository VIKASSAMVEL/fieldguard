# FieldGuard Firmware Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the FieldGuard Phase-1 firmware: hardware-abstracted fall detection, heat-stress estimation, and an SOS (SMS+GNSS) state machine, fully unit-testable on a PC with zero hardware, plus real ESP32-S3 sensor/modem drivers ready to wire in once parts arrive.

**Architecture:** Three layers — HAL interfaces (`lib/hal`), pure-logic core (`lib/core`) that depends only on those interfaces, and two bindings: fakes for host testing (`lib/hal_fake`) and real drivers for the board (`lib/hal_hw`). PlatformIO `native` env runs Unity tests against fakes; `esp32-s3` env builds the real app.

**Tech Stack:** PlatformIO, Arduino-ESP32 core, C++14, Unity test framework, Adafruit sensor libraries (BMI270/SHT31/TMP117), SparkFun MAX3010x library, custom AT-command driver for the A7670E modem.

**Spec:** `docs/superpowers/specs/2026-08-19-fieldguard-firmware-design.md`

## Global Constraints

- C++14, no dynamic heap allocation in `lib/core` hot paths (embedded target).
- All tunables live in `Config` (`include/config.h`) — no magic numbers in `lib/core` logic.
- `lib/core` must never include `<Arduino.h>` or any hardware header — it only sees `lib/hal` interfaces.
- Every `lib/core` component ships with Unity tests runnable on the `native` PlatformIO env (no hardware).
- `lib/hal_hw` drivers only need to compile under `esp32-s3` env — functional verification happens once hardware arrives (out of scope for this plan).

---

## Task 1: Project scaffold

**Files:**
- Create: `fieldguard-firmware/platformio.ini`
- Create: `fieldguard-firmware/include/config.h`
- Create: `fieldguard-firmware/src/main.cpp`
- Create: `fieldguard-firmware/.gitignore`

**Interfaces:**
- Produces: `fieldguard::Config` struct (all tunables later tasks read from).

- [ ] **Step 1: Write `platformio.ini`**

```ini
[env:native]
platform = native
test_framework = unity
build_flags = -std=gnu++14

[env:esp32-s3]
platform = espressif32
board = esp32-s3-devkitc-1
framework = arduino
monitor_speed = 115200
build_flags = -std=gnu++14
```

- [ ] **Step 2: Write `include/config.h`**

```cpp
#pragma once
#include <cstdint>

namespace fieldguard {

struct Config {
    // Fall detection
    float fall_accel_threshold_g = 2.5f;
    float fall_stillness_accel_g = 0.3f;
    uint32_t fall_stillness_window_ms = 2000;
    float fall_tilt_change_deg = 45.0f;

    // Heat stress
    float heat_skin_temp_threshold_c = 38.5f;
    float heat_hr_threshold_bpm = 120.0f;
    float heat_wbgt_threshold_c = 31.0f;
    uint32_t heat_averaging_window_ms = 45000;

    // Sampling
    uint32_t ambient_sample_interval_ms = 5000;
    uint32_t imu_poll_interval_ms = 200;

    // SOS
    uint32_t sos_suspect_debounce_ms = 3000;
    uint32_t sos_cooldown_ms = 300000;
    uint8_t sos_sms_retry_limit = 3;
    uint32_t sos_gnss_fix_timeout_ms = 30000;
    const char* sos_primary_contact = "+910000000000";

    // Battery
    float low_battery_threshold_pct = 15.0f;
};

}  // namespace fieldguard
```

- [ ] **Step 3: Write placeholder `src/main.cpp`**

```cpp
#include <Arduino.h>

void setup() {
    Serial.begin(115200);
}

void loop() {
    delay(1000);
}
```

- [ ] **Step 4: Write `.gitignore`**

```
.pio/
.vscode/
```

- [ ] **Step 5: Verify both environments build**

Run: `pio run -e esp32-s3` (from `fieldguard-firmware/`)
Expected: `SUCCESS` — confirms toolchain + board config are valid.

Run: `pio test -e native`
Expected: `No test files found` or similar (no tests yet) — confirms native platform builds.

- [ ] **Step 6: Commit**

```bash
git add platformio.ini include/config.h src/main.cpp .gitignore
git commit -m "Scaffold PlatformIO project with native+esp32-s3 envs and Config"
```

---

## Task 2: HAL interfaces + fake implementations

**Files:**
- Create: `fieldguard-firmware/lib/hal/IImu.h`
- Create: `fieldguard-firmware/lib/hal/ITempHumiditySensor.h`
- Create: `fieldguard-firmware/lib/hal/ISkinTempSensor.h`
- Create: `fieldguard-firmware/lib/hal/IPpgSensor.h`
- Create: `fieldguard-firmware/lib/hal/ICellularModem.h`
- Create: `fieldguard-firmware/lib/hal/IPowerSource.h`
- Create: `fieldguard-firmware/lib/hal/ILed.h`
- Create: `fieldguard-firmware/lib/hal/IButton.h`
- Create: `fieldguard-firmware/lib/hal/IHapticFeedback.h`
- Create: `fieldguard-firmware/lib/hal_fake/FakeImu.h`
- Create: `fieldguard-firmware/lib/hal_fake/FakeTempHumiditySensor.h`
- Create: `fieldguard-firmware/lib/hal_fake/FakeSkinTempSensor.h`
- Create: `fieldguard-firmware/lib/hal_fake/FakePpgSensor.h`
- Create: `fieldguard-firmware/lib/hal_fake/FakeCellularModem.h`
- Create: `fieldguard-firmware/lib/hal_fake/FakePowerSource.h`
- Create: `fieldguard-firmware/lib/hal_fake/FakeLed.h`
- Create: `fieldguard-firmware/lib/hal_fake/FakeButton.h`
- Create: `fieldguard-firmware/lib/hal_fake/FakeHapticFeedback.h`
- Test: `fieldguard-firmware/test/test_hal_fakes/test_main.cpp`

**Interfaces:**
- Consumes: `fieldguard::Config` (Task 1).
- Produces: `ImuSample`, `AmbientSample`, `SkinTempSample`, `PpgSample`, `GnssFix`, `SmsResult`, `LedPattern`, `BatteryStatus` structs/enums, `IImu`/`ITempHumiditySensor`/`ISkinTempSensor`/`IPpgSensor`/`ICellularModem`/`IPowerSource`/`ILed`/`IButton`/`IHapticFeedback` interfaces, and matching `Fake*` classes — all consumed by Tasks 3–6.

- [ ] **Step 1: Write the interface headers**

`lib/hal/IImu.h`:
```cpp
#pragma once
#include <cstdint>

namespace fieldguard {

struct ImuSample {
    float accel_x_g = 0.0f, accel_y_g = 0.0f, accel_z_g = 1.0f;
    float gyro_x_dps = 0.0f, gyro_y_dps = 0.0f, gyro_z_dps = 0.0f;
    uint32_t timestamp_ms = 0;
};

class IImu {
public:
    virtual ~IImu() = default;
    virtual bool begin() = 0;
    virtual bool readSample(ImuSample& out) = 0;
};

}  // namespace fieldguard
```

`lib/hal/ITempHumiditySensor.h`:
```cpp
#pragma once

namespace fieldguard {

struct AmbientSample {
    float temperature_c = 0.0f;
    float humidity_pct = 0.0f;
    bool valid = false;
};

class ITempHumiditySensor {
public:
    virtual ~ITempHumiditySensor() = default;
    virtual bool begin() = 0;
    virtual AmbientSample read() = 0;
};

}  // namespace fieldguard
```

`lib/hal/ISkinTempSensor.h`:
```cpp
#pragma once

namespace fieldguard {

struct SkinTempSample {
    float temperature_c = 0.0f;
    bool valid = false;
};

class ISkinTempSensor {
public:
    virtual ~ISkinTempSensor() = default;
    virtual bool begin() = 0;
    virtual SkinTempSample read() = 0;
};

}  // namespace fieldguard
```

`lib/hal/IPpgSensor.h`:
```cpp
#pragma once

namespace fieldguard {

struct PpgSample {
    float heart_rate_bpm = 0.0f;
    bool valid = false;
};

class IPpgSensor {
public:
    virtual ~IPpgSensor() = default;
    virtual bool begin() = 0;
    virtual PpgSample read() = 0;
};

}  // namespace fieldguard
```

`lib/hal/ICellularModem.h`:
```cpp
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
```

`lib/hal/IPowerSource.h`:
```cpp
#pragma once

namespace fieldguard {

struct BatteryStatus {
    float percentage = 100.0f;
    bool low = false;
};

class IPowerSource {
public:
    virtual ~IPowerSource() = default;
    virtual BatteryStatus read() = 0;
};

}  // namespace fieldguard
```

`lib/hal/ILed.h`:
```cpp
#pragma once

namespace fieldguard {

enum class LedPattern { kOff, kIdleBlink, kAlert, kSending };

class ILed {
public:
    virtual ~ILed() = default;
    virtual void setPattern(LedPattern pattern) = 0;
};

}  // namespace fieldguard
```

`lib/hal/IButton.h`:
```cpp
#pragma once

namespace fieldguard {

class IButton {
public:
    virtual ~IButton() = default;
    virtual bool pressed() = 0;
};

}  // namespace fieldguard
```

`lib/hal/IHapticFeedback.h`:
```cpp
#pragma once
#include <cstdint>

namespace fieldguard {

class IHapticFeedback {
public:
    virtual ~IHapticFeedback() = default;
    virtual void buzz(uint32_t duration_ms) = 0;
    virtual void vibrate(uint32_t duration_ms) = 0;
};

}  // namespace fieldguard
```

- [ ] **Step 2: Write the fake implementations**

`lib/hal_fake/FakeImu.h`:
```cpp
#pragma once
#include "IImu.h"

namespace fieldguard {

class FakeImu : public IImu {
public:
    bool begin() override { return true; }
    bool readSample(ImuSample& out) override {
        out = next_sample;
        return read_succeeds;
    }

    ImuSample next_sample;
    bool read_succeeds = true;
};

}  // namespace fieldguard
```

`lib/hal_fake/FakeTempHumiditySensor.h`:
```cpp
#pragma once
#include "ITempHumiditySensor.h"

namespace fieldguard {

class FakeTempHumiditySensor : public ITempHumiditySensor {
public:
    bool begin() override { return true; }
    AmbientSample read() override { return next_sample; }

    AmbientSample next_sample{25.0f, 50.0f, true};
};

}  // namespace fieldguard
```

`lib/hal_fake/FakeSkinTempSensor.h`:
```cpp
#pragma once
#include "ISkinTempSensor.h"

namespace fieldguard {

class FakeSkinTempSensor : public ISkinTempSensor {
public:
    bool begin() override { return true; }
    SkinTempSample read() override { return next_sample; }

    SkinTempSample next_sample{33.0f, true};
};

}  // namespace fieldguard
```

`lib/hal_fake/FakePpgSensor.h`:
```cpp
#pragma once
#include "IPpgSensor.h"

namespace fieldguard {

class FakePpgSensor : public IPpgSensor {
public:
    bool begin() override { return true; }
    PpgSample read() override { return next_sample; }

    PpgSample next_sample{70.0f, true};
};

}  // namespace fieldguard
```

`lib/hal_fake/FakeCellularModem.h`:
```cpp
#pragma once
#include <string>
#include <vector>
#include "ICellularModem.h"

namespace fieldguard {

class FakeCellularModem : public ICellularModem {
public:
    bool powerOn() override { power_on_count++; return true; }
    void powerOff() override { power_off_count++; }
    bool waitForNetwork(uint32_t) override { return network_available; }
    GnssFix getGnssFix(uint32_t) override { return gnss_fix; }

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
};

}  // namespace fieldguard
```

`lib/hal_fake/FakePowerSource.h`:
```cpp
#pragma once
#include "IPowerSource.h"

namespace fieldguard {

class FakePowerSource : public IPowerSource {
public:
    BatteryStatus read() override { return status; }
    BatteryStatus status{100.0f, false};
};

}  // namespace fieldguard
```

`lib/hal_fake/FakeLed.h`:
```cpp
#pragma once
#include "ILed.h"

namespace fieldguard {

class FakeLed : public ILed {
public:
    void setPattern(LedPattern pattern) override { last_pattern = pattern; }
    LedPattern last_pattern = LedPattern::kOff;
};

}  // namespace fieldguard
```

`lib/hal_fake/FakeButton.h`:
```cpp
#pragma once
#include "IButton.h"

namespace fieldguard {

class FakeButton : public IButton {
public:
    bool pressed() override { return is_pressed; }
    bool is_pressed = false;
};

}  // namespace fieldguard
```

`lib/hal_fake/FakeHapticFeedback.h`:
```cpp
#pragma once
#include "IHapticFeedback.h"

namespace fieldguard {

class FakeHapticFeedback : public IHapticFeedback {
public:
    void buzz(uint32_t) override { buzz_count++; }
    void vibrate(uint32_t) override { vibrate_count++; }
    int buzz_count = 0;
    int vibrate_count = 0;
};

}  // namespace fieldguard
```

- [ ] **Step 3: Write the smoke test**

`test/test_hal_fakes/test_main.cpp`:
```cpp
#include <unity.h>
#include "FakeImu.h"
#include "FakeTempHumiditySensor.h"
#include "FakeSkinTempSensor.h"
#include "FakePpgSensor.h"
#include "FakeCellularModem.h"
#include "FakePowerSource.h"
#include "FakeLed.h"
#include "FakeButton.h"
#include "FakeHapticFeedback.h"

using namespace fieldguard;

void test_fake_imu_returns_programmed_sample() {
    FakeImu imu;
    imu.next_sample.accel_x_g = 1.5f;
    ImuSample out;
    TEST_ASSERT_TRUE(imu.readSample(out));
    TEST_ASSERT_EQUAL_FLOAT(1.5f, out.accel_x_g);
}

void test_fake_cellular_modem_records_sms_and_replays_results() {
    FakeCellularModem modem;
    modem.sms_results.push_back(SmsResult::kFailed);
    modem.sms_results.push_back(SmsResult::kSent);

    TEST_ASSERT_TRUE(modem.sendSms("+1", "first") == SmsResult::kFailed);
    TEST_ASSERT_TRUE(modem.sendSms("+1", "second") == SmsResult::kSent);
    TEST_ASSERT_EQUAL(2, modem.sms_messages.size());
    TEST_ASSERT_EQUAL_STRING("second", modem.sms_messages[1].c_str());
}

void test_fake_led_tracks_last_pattern() {
    FakeLed led;
    led.setPattern(LedPattern::kAlert);
    TEST_ASSERT_TRUE(led.last_pattern == LedPattern::kAlert);
}

void setup() { UNITY_BEGIN(); }

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_fake_imu_returns_programmed_sample);
    RUN_TEST(test_fake_cellular_modem_records_sms_and_replays_results);
    RUN_TEST(test_fake_led_tracks_last_pattern);
    return UNITY_END();
}
```

- [ ] **Step 4: Run and verify pass**

Run: `pio test -e native -f test_hal_fakes`
Expected: `3 Tests 0 Failures 0 Ignored` and `PASSED`.

- [ ] **Step 5: Commit**

```bash
git add lib/hal lib/hal_fake test/test_hal_fakes
git commit -m "Add HAL interfaces and fake implementations for host testing"
```

---

## Task 3: FallDetector

**Files:**
- Create: `fieldguard-firmware/lib/core/FallDetector.h`
- Create: `fieldguard-firmware/lib/core/FallDetector.cpp`
- Test: `fieldguard-firmware/test/test_fall_detector/test_main.cpp`

**Interfaces:**
- Consumes: `fieldguard::Config` (Task 1), `fieldguard::ImuSample` (Task 2).
- Produces: `fieldguard::FallDetector` with `explicit FallDetector(const Config&)` and `bool update(const ImuSample&)`, consumed by Task 10 (app layer).

- [ ] **Step 1: Write the failing test**

`test/test_fall_detector/test_main.cpp`:
```cpp
#include <unity.h>
#include "FallDetector.h"

using namespace fieldguard;

Config make_config() { return Config{}; }

ImuSample sample(float ax, float ay, float az, uint32_t t) {
    ImuSample s;
    s.accel_x_g = ax; s.accel_y_g = ay; s.accel_z_g = az;
    s.timestamp_ms = t;
    return s;
}

void test_steady_rest_never_triggers_fall() {
    Config cfg = make_config();
    FallDetector detector(cfg);
    for (uint32_t t = 0; t < 5000; t += 200) {
        TEST_ASSERT_FALSE(detector.update(sample(0.0f, 0.0f, 1.0f, t)));
    }
}

void test_impact_then_stillness_with_large_tilt_change_triggers_fall() {
    Config cfg = make_config();
    FallDetector detector(cfg);

    // Baseline: lying flat, az = 1g.
    TEST_ASSERT_FALSE(detector.update(sample(0.0f, 0.0f, 1.0f, 0)));
    // Impact spike.
    TEST_ASSERT_FALSE(detector.update(sample(3.0f, 0.0f, 0.5f, 1000)));
    // Stillness afterward, now on its side (ax = 1, az ~ 0) -> big tilt change.
    TEST_ASSERT_FALSE(detector.update(sample(1.0f, 0.0f, 0.0f, 1200)));
    TEST_ASSERT_FALSE(detector.update(sample(1.0f, 0.0f, 0.0f, 2500)));
    bool triggered = detector.update(sample(1.0f, 0.0f, 0.0f, 3300));
    TEST_ASSERT_TRUE(triggered);
}

void test_impact_followed_by_continued_movement_does_not_trigger() {
    Config cfg = make_config();
    FallDetector detector(cfg);

    TEST_ASSERT_FALSE(detector.update(sample(0.0f, 0.0f, 1.0f, 0)));
    TEST_ASSERT_FALSE(detector.update(sample(3.0f, 0.0f, 0.5f, 1000)));
    // Keeps moving (jogging) instead of settling -> never near 1g magnitude.
    for (uint32_t t = 1200; t < 6000; t += 200) {
        TEST_ASSERT_FALSE(detector.update(sample(1.8f, 1.5f, 1.2f, t)));
    }
}

void test_impact_then_stillness_same_orientation_does_not_trigger() {
    Config cfg = make_config();
    FallDetector detector(cfg);

    // Baseline already on its side.
    TEST_ASSERT_FALSE(detector.update(sample(1.0f, 0.0f, 0.0f, 0)));
    TEST_ASSERT_FALSE(detector.update(sample(3.0f, 0.0f, 0.5f, 1000)));
    // Settles back to the *same* orientation -> tilt change ~0.
    TEST_ASSERT_FALSE(detector.update(sample(1.0f, 0.0f, 0.0f, 1200)));
    TEST_ASSERT_FALSE(detector.update(sample(1.0f, 0.0f, 0.0f, 2500)));
    bool triggered = detector.update(sample(1.0f, 0.0f, 0.0f, 3300));
    TEST_ASSERT_FALSE(triggered);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_steady_rest_never_triggers_fall);
    RUN_TEST(test_impact_then_stillness_with_large_tilt_change_triggers_fall);
    RUN_TEST(test_impact_followed_by_continued_movement_does_not_trigger);
    RUN_TEST(test_impact_then_stillness_same_orientation_does_not_trigger);
    return UNITY_END();
}
```

- [ ] **Step 2: Run to verify it fails (compile error — no implementation yet)**

Run: `pio test -e native -f test_fall_detector`
Expected: build failure — `FallDetector.h` not found.

- [ ] **Step 3: Write `lib/core/FallDetector.h`**

```cpp
#pragma once
#include "IImu.h"
#include "config.h"

namespace fieldguard {

class FallDetector {
public:
    explicit FallDetector(const Config& config);
    bool update(const ImuSample& sample);

private:
    enum class State { kNormal, kImpactDetected };

    const Config& config_;
    State state_ = State::kNormal;
    float baseline_tilt_deg_ = 0.0f;
    uint32_t impact_time_ms_ = 0;
    bool stillness_started_ = false;
    uint32_t stillness_start_ms_ = 0;
};

}  // namespace fieldguard
```

- [ ] **Step 4: Write `lib/core/FallDetector.cpp`**

```cpp
#include "FallDetector.h"
#include <cmath>

namespace fieldguard {

namespace {

float accelMagnitude(const ImuSample& s) {
    return std::sqrt(s.accel_x_g * s.accel_x_g +
                      s.accel_y_g * s.accel_y_g +
                      s.accel_z_g * s.accel_z_g);
}

float verticalTiltDeg(const ImuSample& s) {
    float mag = accelMagnitude(s);
    if (mag < 1e-3f) return 0.0f;
    float cos_angle = s.accel_z_g / mag;
    if (cos_angle > 1.0f) cos_angle = 1.0f;
    if (cos_angle < -1.0f) cos_angle = -1.0f;
    return std::acos(cos_angle) * (180.0f / 3.14159265f);
}

}  // namespace

FallDetector::FallDetector(const Config& config) : config_(config) {}

bool FallDetector::update(const ImuSample& sample) {
    float mag = accelMagnitude(sample);
    float tilt = verticalTiltDeg(sample);

    if (state_ == State::kNormal) {
        baseline_tilt_deg_ = tilt;
        if (mag >= config_.fall_accel_threshold_g) {
            state_ = State::kImpactDetected;
            impact_time_ms_ = sample.timestamp_ms;
            stillness_started_ = false;
        }
        return false;
    }

    // state_ == kImpactDetected
    bool still = std::fabs(mag - 1.0f) <= config_.fall_stillness_accel_g;
    if (!still) {
        stillness_started_ = false;
        if (sample.timestamp_ms - impact_time_ms_ > 2 * config_.fall_stillness_window_ms) {
            state_ = State::kNormal;
        }
        return false;
    }

    if (!stillness_started_) {
        stillness_started_ = true;
        stillness_start_ms_ = sample.timestamp_ms;
    }

    uint32_t still_elapsed = sample.timestamp_ms - stillness_start_ms_;
    if (still_elapsed >= config_.fall_stillness_window_ms) {
        float tilt_change = std::fabs(tilt - baseline_tilt_deg_);
        state_ = State::kNormal;
        stillness_started_ = false;
        return tilt_change >= config_.fall_tilt_change_deg;
    }
    return false;
}

}  // namespace fieldguard
```

- [ ] **Step 5: Run to verify it passes**

Run: `pio test -e native -f test_fall_detector`
Expected: `4 Tests 0 Failures 0 Ignored` and `PASSED`.

- [ ] **Step 6: Commit**

```bash
git add lib/core/FallDetector.h lib/core/FallDetector.cpp test/test_fall_detector
git commit -m "Add FallDetector with impact+stillness+tilt heuristic"
```

---

## Task 4: HeatStressEstimator

**Files:**
- Create: `fieldguard-firmware/lib/core/HeatStressEstimator.h`
- Create: `fieldguard-firmware/lib/core/HeatStressEstimator.cpp`
- Test: `fieldguard-firmware/test/test_heat_stress_estimator/test_main.cpp`

**Interfaces:**
- Consumes: `fieldguard::Config` (Task 1).
- Produces: `fieldguard::HeatStressEstimator` with `explicit HeatStressEstimator(const Config&)` and `bool update(float ambient_temp_c, float humidity_pct, float skin_temp_c, float heart_rate_bpm, uint32_t timestamp_ms)`, consumed by Task 10.

- [ ] **Step 1: Write the failing test**

`test/test_heat_stress_estimator/test_main.cpp`:
```cpp
#include <unity.h>
#include "HeatStressEstimator.h"

using namespace fieldguard;

void test_no_alert_before_window_fills() {
    Config cfg;
    HeatStressEstimator est(cfg);
    // First sample alone can never satisfy the averaging window.
    TEST_ASSERT_FALSE(est.update(40.0f, 90.0f, 40.0f, 150.0f, 0));
}

void test_no_alert_when_conditions_stay_mild() {
    Config cfg;
    HeatStressEstimator est(cfg);
    uint32_t t = 0;
    for (int i = 0; i < 10; i++) {
        bool alert = est.update(25.0f, 40.0f, 33.0f, 70.0f, t);
        TEST_ASSERT_FALSE(alert);
        t += 5000;
    }
}

void test_alert_once_averaged_skin_temp_and_window_cross_threshold() {
    Config cfg;
    HeatStressEstimator est(cfg);
    uint32_t t = 0;
    bool alerted = false;
    // Sustained high skin temp for longer than the averaging window (45s default).
    for (int i = 0; i < 12; i++) {
        alerted = est.update(38.0f, 85.0f, 39.5f, 130.0f, t);
        t += 5000;
    }
    TEST_ASSERT_TRUE(alerted);
}

void test_alert_resets_after_reset_call() {
    Config cfg;
    HeatStressEstimator est(cfg);
    uint32_t t = 0;
    for (int i = 0; i < 12; i++) {
        est.update(38.0f, 85.0f, 39.5f, 130.0f, t);
        t += 5000;
    }
    est.reset();
    // Immediately after reset, the window is empty again.
    TEST_ASSERT_FALSE(est.update(38.0f, 85.0f, 39.5f, 130.0f, t));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_no_alert_before_window_fills);
    RUN_TEST(test_no_alert_when_conditions_stay_mild);
    RUN_TEST(test_alert_once_averaged_skin_temp_and_window_cross_threshold);
    RUN_TEST(test_alert_resets_after_reset_call);
    return UNITY_END();
}
```

- [ ] **Step 2: Run to verify it fails**

Run: `pio test -e native -f test_heat_stress_estimator`
Expected: build failure — `HeatStressEstimator.h` not found.

- [ ] **Step 3: Write `lib/core/HeatStressEstimator.h`**

```cpp
#pragma once
#include <cstddef>
#include <cstdint>
#include "config.h"

namespace fieldguard {

class HeatStressEstimator {
public:
    explicit HeatStressEstimator(const Config& config);
    bool update(float ambient_temp_c, float humidity_pct, float skin_temp_c,
                float heart_rate_bpm, uint32_t timestamp_ms);
    void reset();

private:
    struct Sample {
        float wbgt_c;
        float skin_temp_c;
        float hr_bpm;
        uint32_t timestamp_ms;
    };

    static constexpr size_t kMaxSamples = 32;

    const Config& config_;
    Sample buffer_[kMaxSamples];
    size_t count_ = 0;

    float computeWbgt(float ambient_temp_c, float humidity_pct, float skin_temp_c) const;
};

}  // namespace fieldguard
```

- [ ] **Step 4: Write `lib/core/HeatStressEstimator.cpp`**

```cpp
#include "HeatStressEstimator.h"
#include <cmath>
#include <cstring>

namespace fieldguard {

HeatStressEstimator::HeatStressEstimator(const Config& config) : config_(config) {}

void HeatStressEstimator::reset() { count_ = 0; }

float HeatStressEstimator::computeWbgt(float ambient_temp_c, float humidity_pct,
                                        float skin_temp_c) const {
    // Stull (2011) wet-bulb temperature approximation from dry-bulb temp + RH.
    float t = ambient_temp_c;
    float rh = humidity_pct;
    float wet_bulb =
        t * std::atan(0.151977f * std::sqrt(rh + 8.313659f)) +
        std::atan(t + rh) - std::atan(rh - 1.676331f) +
        0.00391838f * std::pow(rh, 1.5f) * std::atan(0.023101f * rh) -
        4.686035f;

    // Per design doc: skin temp stands in for the globe-temperature term.
    return 0.7f * wet_bulb + 0.2f * skin_temp_c + 0.1f * t;
}

bool HeatStressEstimator::update(float ambient_temp_c, float humidity_pct,
                                  float skin_temp_c, float heart_rate_bpm,
                                  uint32_t timestamp_ms) {
    Sample s{computeWbgt(ambient_temp_c, humidity_pct, skin_temp_c), skin_temp_c,
             heart_rate_bpm, timestamp_ms};

    if (count_ == kMaxSamples) {
        std::memmove(&buffer_[0], &buffer_[1], sizeof(Sample) * (kMaxSamples - 1));
        buffer_[kMaxSamples - 1] = s;
    } else {
        buffer_[count_++] = s;
    }

    // Evict samples older than the averaging window.
    while (count_ > 1 &&
           buffer_[0].timestamp_ms + config_.heat_averaging_window_ms < timestamp_ms) {
        std::memmove(&buffer_[0], &buffer_[1], sizeof(Sample) * (count_ - 1));
        count_--;
    }

    if (count_ < 2) return false;
    uint32_t span = buffer_[count_ - 1].timestamp_ms - buffer_[0].timestamp_ms;
    if (span < config_.heat_averaging_window_ms) return false;

    float sum_wbgt = 0.0f, sum_skin = 0.0f, sum_hr = 0.0f;
    for (size_t i = 0; i < count_; i++) {
        sum_wbgt += buffer_[i].wbgt_c;
        sum_skin += buffer_[i].skin_temp_c;
        sum_hr += buffer_[i].hr_bpm;
    }
    float avg_wbgt = sum_wbgt / count_;
    float avg_skin = sum_skin / count_;
    float avg_hr = sum_hr / count_;

    return avg_wbgt >= config_.heat_wbgt_threshold_c ||
           avg_skin >= config_.heat_skin_temp_threshold_c ||
           avg_hr >= config_.heat_hr_threshold_bpm;
}

}  // namespace fieldguard
```

- [ ] **Step 5: Run to verify it passes**

Run: `pio test -e native -f test_heat_stress_estimator`
Expected: `4 Tests 0 Failures 0 Ignored` and `PASSED`.

- [ ] **Step 6: Commit**

```bash
git add lib/core/HeatStressEstimator.h lib/core/HeatStressEstimator.cpp test/test_heat_stress_estimator
git commit -m "Add HeatStressEstimator with WBGT-style averaging window"
```

---

## Task 5: PowerScheduler

**Files:**
- Create: `fieldguard-firmware/lib/core/PowerScheduler.h`
- Create: `fieldguard-firmware/lib/core/PowerScheduler.cpp`
- Test: `fieldguard-firmware/test/test_power_scheduler/test_main.cpp`

**Interfaces:**
- Consumes: `fieldguard::Config` (Task 1).
- Produces: `fieldguard::WakeReason` enum, `fieldguard::PowerScheduler` with `explicit PowerScheduler(const Config&)`, `uint32_t nextSleepDurationMs(WakeReason) const`, `bool needsFullSensorRead(WakeReason) const` — consumed by Task 10.

- [ ] **Step 1: Write the failing test**

`test/test_power_scheduler/test_main.cpp`:
```cpp
#include <unity.h>
#include "PowerScheduler.h"

using namespace fieldguard;

void test_timer_wake_uses_ambient_interval_and_full_read() {
    Config cfg;
    PowerScheduler sched(cfg);
    TEST_ASSERT_EQUAL_UINT32(cfg.ambient_sample_interval_ms,
                              sched.nextSleepDurationMs(WakeReason::kTimer));
    TEST_ASSERT_TRUE(sched.needsFullSensorRead(WakeReason::kTimer));
}

void test_imu_interrupt_wake_uses_short_poll_and_no_full_read() {
    Config cfg;
    PowerScheduler sched(cfg);
    TEST_ASSERT_EQUAL_UINT32(cfg.imu_poll_interval_ms,
                              sched.nextSleepDurationMs(WakeReason::kImuInterrupt));
    TEST_ASSERT_FALSE(sched.needsFullSensorRead(WakeReason::kImuInterrupt));
}

void test_sos_button_wake_requests_immediate_handling() {
    Config cfg;
    PowerScheduler sched(cfg);
    TEST_ASSERT_EQUAL_UINT32(0, sched.nextSleepDurationMs(WakeReason::kSosButton));
    TEST_ASSERT_TRUE(sched.needsFullSensorRead(WakeReason::kSosButton));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_timer_wake_uses_ambient_interval_and_full_read);
    RUN_TEST(test_imu_interrupt_wake_uses_short_poll_and_no_full_read);
    RUN_TEST(test_sos_button_wake_requests_immediate_handling);
    return UNITY_END();
}
```

- [ ] **Step 2: Run to verify it fails**

Run: `pio test -e native -f test_power_scheduler`
Expected: build failure — `PowerScheduler.h` not found.

- [ ] **Step 3: Write `lib/core/PowerScheduler.h`**

```cpp
#pragma once
#include <cstdint>
#include "config.h"

namespace fieldguard {

enum class WakeReason { kTimer, kImuInterrupt, kSosButton };

class PowerScheduler {
public:
    explicit PowerScheduler(const Config& config);
    uint32_t nextSleepDurationMs(WakeReason reason) const;
    bool needsFullSensorRead(WakeReason reason) const;

private:
    const Config& config_;
};

}  // namespace fieldguard
```

- [ ] **Step 4: Write `lib/core/PowerScheduler.cpp`**

```cpp
#include "PowerScheduler.h"

namespace fieldguard {

PowerScheduler::PowerScheduler(const Config& config) : config_(config) {}

uint32_t PowerScheduler::nextSleepDurationMs(WakeReason reason) const {
    switch (reason) {
        case WakeReason::kTimer: return config_.ambient_sample_interval_ms;
        case WakeReason::kImuInterrupt: return config_.imu_poll_interval_ms;
        case WakeReason::kSosButton: return 0;
    }
    return config_.ambient_sample_interval_ms;
}

bool PowerScheduler::needsFullSensorRead(WakeReason reason) const {
    return reason == WakeReason::kTimer || reason == WakeReason::kSosButton;
}

}  // namespace fieldguard
```

- [ ] **Step 5: Run to verify it passes**

Run: `pio test -e native -f test_power_scheduler`
Expected: `3 Tests 0 Failures 0 Ignored` and `PASSED`.

- [ ] **Step 6: Commit**

```bash
git add lib/core/PowerScheduler.h lib/core/PowerScheduler.cpp test/test_power_scheduler
git commit -m "Add PowerScheduler wake-reason to sleep-duration policy"
```

---

## Task 6: SosController

**Files:**
- Create: `fieldguard-firmware/lib/core/SosController.h`
- Create: `fieldguard-firmware/lib/core/SosController.cpp`
- Test: `fieldguard-firmware/test/test_sos_controller/test_main.cpp`

**Interfaces:**
- Consumes: `fieldguard::Config` (Task 1); `ICellularModem`, `ILed`, `IHapticFeedback`, `IPowerSource` (Task 2); `FakeCellularModem`, `FakeLed`, `FakeHapticFeedback`, `FakePowerSource` (Task 2, for tests).
- Produces: `fieldguard::SosState` enum, `fieldguard::SosController` with constructor `SosController(const Config&, ICellularModem&, ILed&, IHapticFeedback&, IPowerSource&)`, `void update(bool fall_detected, bool heat_detected, bool button_pressed, uint32_t now_ms)`, `SosState state() const` — consumed by Task 10.

- [ ] **Step 1: Write the failing test**

`test/test_sos_controller/test_main.cpp`:
```cpp
#include <unity.h>
#include "SosController.h"
#include "FakeCellularModem.h"
#include "FakeLed.h"
#include "FakeHapticFeedback.h"
#include "FakePowerSource.h"

using namespace fieldguard;

void test_no_event_stays_normal() {
    Config cfg;
    FakeCellularModem modem; FakeLed led; FakeHapticFeedback haptic; FakePowerSource power;
    SosController sos(cfg, modem, led, haptic, power);

    sos.update(false, false, false, 0);
    TEST_ASSERT_TRUE(sos.state() == SosState::kNormal);
    TEST_ASSERT_EQUAL(0, modem.power_on_count);
}

void test_fall_event_debounces_before_alerting() {
    Config cfg;
    FakeCellularModem modem; FakeLed led; FakeHapticFeedback haptic; FakePowerSource power;
    SosController sos(cfg, modem, led, haptic, power);

    sos.update(true, false, false, 0);
    TEST_ASSERT_TRUE(sos.state() == SosState::kSuspect);
    // Still within debounce window.
    sos.update(true, false, false, 1000);
    TEST_ASSERT_TRUE(sos.state() == SosState::kSuspect);
    // Past debounce window -> escalates.
    sos.update(true, false, false, cfg.sos_suspect_debounce_ms + 100);
    TEST_ASSERT_TRUE(sos.state() == SosState::kAlert);
}

void test_transient_spike_returns_to_normal_without_alerting() {
    Config cfg;
    FakeCellularModem modem; FakeLed led; FakeHapticFeedback haptic; FakePowerSource power;
    SosController sos(cfg, modem, led, haptic, power);

    sos.update(true, false, false, 0);
    TEST_ASSERT_TRUE(sos.state() == SosState::kSuspect);
    sos.update(false, false, false, 500);
    TEST_ASSERT_TRUE(sos.state() == SosState::kNormal);
    TEST_ASSERT_EQUAL(0, modem.power_on_count);
}

void test_button_press_bypasses_debounce_and_sends_sms_with_location() {
    Config cfg;
    FakeCellularModem modem; FakeLed led; FakeHapticFeedback haptic; FakePowerSource power;
    modem.sms_results.push_back(SmsResult::kSent);
    SosController sos(cfg, modem, led, haptic, power);

    sos.update(false, false, true, 0);   // -> kAlert
    sos.update(false, false, true, 10);  // -> kSending, sends SMS immediately
    TEST_ASSERT_TRUE(sos.state() == SosState::kCooldown);
    TEST_ASSERT_EQUAL(1, modem.sms_messages.size());
    TEST_ASSERT_EQUAL(1, modem.power_on_count);
    TEST_ASSERT_EQUAL(1, modem.power_off_count);
    TEST_ASSERT_TRUE(led.last_pattern == LedPattern::kIdleBlink);
}

void test_sms_failure_retries_then_falls_back_to_voice_call() {
    Config cfg;
    cfg.sos_sms_retry_limit = 2;
    FakeCellularModem modem; FakeLed led; FakeHapticFeedback haptic; FakePowerSource power;
    modem.sms_results.push_back(SmsResult::kFailed);
    modem.sms_results.push_back(SmsResult::kFailed);
    SosController sos(cfg, modem, led, haptic, power);

    sos.update(false, false, true, 0);   // -> kAlert
    sos.update(false, false, true, 10);  // -> kSending, attempt 1 fails
    TEST_ASSERT_TRUE(sos.state() == SosState::kSending);
    sos.update(false, false, true, 20);  // attempt 2 fails -> retry limit hit -> voice fallback
    TEST_ASSERT_TRUE(sos.state() == SosState::kCooldown);
    TEST_ASSERT_TRUE(modem.voice_call_made);
}

void test_no_network_sends_sms_without_location() {
    Config cfg;
    FakeCellularModem modem; FakeLed led; FakeHapticFeedback haptic; FakePowerSource power;
    modem.network_available = false;
    modem.gnss_fix.valid = false;
    modem.sms_results.push_back(SmsResult::kSent);
    SosController sos(cfg, modem, led, haptic, power);

    sos.update(false, false, true, 0);
    sos.update(false, false, true, 10);
    TEST_ASSERT_EQUAL(1, modem.sms_messages.size());
    TEST_ASSERT_TRUE(modem.sms_messages[0].find("location unavailable") != std::string::npos);
}

void test_cooldown_blocks_new_alerts_until_expired() {
    Config cfg;
    cfg.sos_cooldown_ms = 1000;
    FakeCellularModem modem; FakeLed led; FakeHapticFeedback haptic; FakePowerSource power;
    modem.sms_results.push_back(SmsResult::kSent);
    SosController sos(cfg, modem, led, haptic, power);

    sos.update(false, false, true, 0);
    sos.update(false, false, true, 10);
    TEST_ASSERT_TRUE(sos.state() == SosState::kCooldown);

    sos.update(false, false, false, 500);  // still cooling down
    TEST_ASSERT_TRUE(sos.state() == SosState::kCooldown);

    sos.update(false, false, false, 1100);  // cooldown expired
    TEST_ASSERT_TRUE(sos.state() == SosState::kNormal);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_no_event_stays_normal);
    RUN_TEST(test_fall_event_debounces_before_alerting);
    RUN_TEST(test_transient_spike_returns_to_normal_without_alerting);
    RUN_TEST(test_button_press_bypasses_debounce_and_sends_sms_with_location);
    RUN_TEST(test_sms_failure_retries_then_falls_back_to_voice_call);
    RUN_TEST(test_no_network_sends_sms_without_location);
    RUN_TEST(test_cooldown_blocks_new_alerts_until_expired);
    return UNITY_END();
}
```

- [ ] **Step 2: Run to verify it fails**

Run: `pio test -e native -f test_sos_controller`
Expected: build failure — `SosController.h` not found.

- [ ] **Step 3: Write `lib/core/SosController.h`**

```cpp
#pragma once
#include <cstdint>
#include "ICellularModem.h"
#include "ILed.h"
#include "IHapticFeedback.h"
#include "IPowerSource.h"
#include "config.h"

namespace fieldguard {

enum class SosState { kNormal, kSuspect, kAlert, kSending, kCooldown };
enum class SosEvent { kFall, kHeat, kManual };

class SosController {
public:
    SosController(const Config& config, ICellularModem& modem, ILed& led,
                  IHapticFeedback& haptic, IPowerSource& power);

    void update(bool fall_detected, bool heat_detected, bool button_pressed,
                uint32_t now_ms);
    SosState state() const { return state_; }

private:
    const Config& config_;
    ICellularModem& modem_;
    ILed& led_;
    IHapticFeedback& haptic_;
    IPowerSource& power_;

    SosState state_ = SosState::kNormal;
    SosEvent pending_event_ = SosEvent::kManual;
    uint32_t suspect_since_ms_ = 0;
    uint32_t cooldown_until_ms_ = 0;
    uint8_t sms_attempts_ = 0;

    void enterSending();
    void driveSending(uint32_t now_ms);
    void retryOrFallback(uint32_t now_ms);
    const char* eventLabel() const;
};

}  // namespace fieldguard
```

- [ ] **Step 4: Write `lib/core/SosController.cpp`**

```cpp
#include "SosController.h"
#include <cstdio>

namespace fieldguard {

SosController::SosController(const Config& config, ICellularModem& modem, ILed& led,
                              IHapticFeedback& haptic, IPowerSource& power)
    : config_(config), modem_(modem), led_(led), haptic_(haptic), power_(power) {}

const char* SosController::eventLabel() const {
    switch (pending_event_) {
        case SosEvent::kFall: return "FALL";
        case SosEvent::kHeat: return "HEAT STRESS";
        case SosEvent::kManual: return "MANUAL SOS";
    }
    return "SOS";
}

void SosController::update(bool fall_detected, bool heat_detected, bool button_pressed,
                            uint32_t now_ms) {
    switch (state_) {
        case SosState::kNormal: {
            led_.setPattern(LedPattern::kIdleBlink);
            if (button_pressed) {
                pending_event_ = SosEvent::kManual;
                state_ = SosState::kAlert;
            } else if (fall_detected || heat_detected) {
                pending_event_ = fall_detected ? SosEvent::kFall : SosEvent::kHeat;
                state_ = SosState::kSuspect;
                suspect_since_ms_ = now_ms;
            }
            break;
        }
        case SosState::kSuspect: {
            if (button_pressed) {
                pending_event_ = SosEvent::kManual;
                state_ = SosState::kAlert;
                break;
            }
            if (!fall_detected && !heat_detected) {
                state_ = SosState::kNormal;
                break;
            }
            if (now_ms - suspect_since_ms_ >= config_.sos_suspect_debounce_ms) {
                state_ = SosState::kAlert;
            }
            break;
        }
        case SosState::kAlert:
            enterSending();
            driveSending(now_ms);
            break;
        case SosState::kSending:
            driveSending(now_ms);
            break;
        case SosState::kCooldown:
            led_.setPattern(LedPattern::kIdleBlink);
            if (now_ms >= cooldown_until_ms_) {
                state_ = SosState::kNormal;
            }
            break;
    }
}

void SosController::enterSending() {
    led_.setPattern(LedPattern::kAlert);
    haptic_.buzz(500);
    haptic_.vibrate(500);
    modem_.powerOn();
    sms_attempts_ = 0;
    state_ = SosState::kSending;
}

void SosController::driveSending(uint32_t now_ms) {
    led_.setPattern(LedPattern::kSending);

    bool has_network = modem_.waitForNetwork(config_.sos_gnss_fix_timeout_ms);
    GnssFix fix = has_network ? modem_.getGnssFix(config_.sos_gnss_fix_timeout_ms)
                               : GnssFix{0.0, 0.0, false};

    BatteryStatus battery = power_.read();
    char message[128];
    if (fix.valid) {
        std::snprintf(message, sizeof(message),
                       "FieldGuard SOS: %s at %.6f,%.6f battery %.0f%%",
                       eventLabel(), fix.latitude, fix.longitude, battery.percentage);
    } else {
        std::snprintf(message, sizeof(message),
                       "FieldGuard SOS: %s location unavailable battery %.0f%%",
                       eventLabel(), battery.percentage);
    }

    SmsResult result = modem_.sendSms(config_.sos_primary_contact, message);
    if (result == SmsResult::kSent) {
        modem_.powerOff();
        cooldown_until_ms_ = now_ms + config_.sos_cooldown_ms;
        state_ = SosState::kCooldown;
        return;
    }
    retryOrFallback(now_ms);
}

void SosController::retryOrFallback(uint32_t now_ms) {
    sms_attempts_++;
    if (sms_attempts_ >= config_.sos_sms_retry_limit) {
        modem_.makeVoiceCall(config_.sos_primary_contact);
        modem_.powerOff();
        cooldown_until_ms_ = now_ms + config_.sos_cooldown_ms;
        state_ = SosState::kCooldown;
    }
    // Otherwise stay in kSending; the next update() call (spaced by the
    // app layer's duty cycle) retries the send.
}

}  // namespace fieldguard
```

- [ ] **Step 5: Run to verify it passes**

Run: `pio test -e native -f test_sos_controller`
Expected: `7 Tests 0 Failures 0 Ignored` and `PASSED`.

- [ ] **Step 6: Commit**

```bash
git add lib/core/SosController.h lib/core/SosController.cpp test/test_sos_controller
git commit -m "Add SosController state machine with debounce, retry, and voice fallback"
```

---

## Task 7: Real sensor drivers (BMI270, SHT30, TMP117, MAX30102)

**Files:**
- Modify: `fieldguard-firmware/platformio.ini` (add `lib_deps` to `[env:esp32-s3]`)
- Create: `fieldguard-firmware/lib/hal_hw/Bmi270Imu.h`
- Create: `fieldguard-firmware/lib/hal_hw/Bmi270Imu.cpp`
- Create: `fieldguard-firmware/lib/hal_hw/Sht30TempHumiditySensor.h`
- Create: `fieldguard-firmware/lib/hal_hw/Sht30TempHumiditySensor.cpp`
- Create: `fieldguard-firmware/lib/hal_hw/Tmp117SkinTempSensor.h`
- Create: `fieldguard-firmware/lib/hal_hw/Tmp117SkinTempSensor.cpp`
- Create: `fieldguard-firmware/lib/hal_hw/Max30102PpgSensor.h`
- Create: `fieldguard-firmware/lib/hal_hw/Max30102PpgSensor.cpp`

**Interfaces:**
- Consumes: `IImu`, `ITempHumiditySensor`, `ISkinTempSensor`, `IPpgSensor` (Task 2).
- Produces: `Bmi270Imu`, `Sht30TempHumiditySensor`, `Tmp117SkinTempSensor`, `Max30102PpgSensor` classes implementing those interfaces, consumed by Task 10. Compile-only verified — functional correctness needs real hardware.

- [ ] **Step 1: Add sensor library dependencies**

Edit `platformio.ini`, add to `[env:esp32-s3]`:

```ini
lib_deps =
    adafruit/Adafruit BMI270 Library
    adafruit/Adafruit SHT31 Library
    adafruit/Adafruit TMP117
    adafruit/Adafruit Unified Sensor
    sparkfun/SparkFun MAX3010x Pulse and Proximity Sensor Library
```

- [ ] **Step 2: Write `lib/hal_hw/Bmi270Imu.h`**

```cpp
#pragma once
#include <Adafruit_BMI270.h>
#include "IImu.h"

namespace fieldguard {

class Bmi270Imu : public IImu {
public:
    bool begin() override;
    bool readSample(ImuSample& out) override;

private:
    Adafruit_BMI270 bmi_;
};

}  // namespace fieldguard
```

- [ ] **Step 3: Write `lib/hal_hw/Bmi270Imu.cpp`**

```cpp
#include "Bmi270Imu.h"
#include <Arduino.h>

namespace fieldguard {

namespace {
constexpr float kGravityMs2 = 9.80665f;
constexpr float kRadToDeg = 180.0f / 3.14159265f;
}  // namespace

bool Bmi270Imu::begin() { return bmi_.begin_I2C(); }

bool Bmi270Imu::readSample(ImuSample& out) {
    sensors_event_t accel, gyro, temp;
    if (!bmi_.getEvent(&accel, &gyro, &temp)) return false;

    out.accel_x_g = accel.acceleration.x / kGravityMs2;
    out.accel_y_g = accel.acceleration.y / kGravityMs2;
    out.accel_z_g = accel.acceleration.z / kGravityMs2;
    out.gyro_x_dps = gyro.gyro.x * kRadToDeg;
    out.gyro_y_dps = gyro.gyro.y * kRadToDeg;
    out.gyro_z_dps = gyro.gyro.z * kRadToDeg;
    out.timestamp_ms = millis();
    return true;
}

}  // namespace fieldguard
```

- [ ] **Step 4: Write `lib/hal_hw/Sht30TempHumiditySensor.h`**

```cpp
#pragma once
#include <Adafruit_SHT31.h>
#include "ITempHumiditySensor.h"

namespace fieldguard {

class Sht30TempHumiditySensor : public ITempHumiditySensor {
public:
    bool begin() override;
    AmbientSample read() override;

private:
    Adafruit_SHT31 sht_;
};

}  // namespace fieldguard
```

- [ ] **Step 5: Write `lib/hal_hw/Sht30TempHumiditySensor.cpp`**

```cpp
#include "Sht30TempHumiditySensor.h"

namespace fieldguard {

bool Sht30TempHumiditySensor::begin() { return sht_.begin(0x44); }

AmbientSample Sht30TempHumiditySensor::read() {
    AmbientSample s;
    s.temperature_c = sht_.readTemperature();
    s.humidity_pct = sht_.readHumidity();
    s.valid = !std::isnan(s.temperature_c) && !std::isnan(s.humidity_pct);
    return s;
}

}  // namespace fieldguard
```

- [ ] **Step 6: Write `lib/hal_hw/Tmp117SkinTempSensor.h`**

```cpp
#pragma once
#include <Adafruit_TMP117.h>
#include "ISkinTempSensor.h"

namespace fieldguard {

class Tmp117SkinTempSensor : public ISkinTempSensor {
public:
    bool begin() override;
    SkinTempSample read() override;

private:
    Adafruit_TMP117 tmp_;
};

}  // namespace fieldguard
```

- [ ] **Step 7: Write `lib/hal_hw/Tmp117SkinTempSensor.cpp`**

```cpp
#include "Tmp117SkinTempSensor.h"

namespace fieldguard {

bool Tmp117SkinTempSensor::begin() { return tmp_.begin(); }

SkinTempSample Tmp117SkinTempSensor::read() {
    sensors_event_t temp;
    SkinTempSample s;
    s.valid = tmp_.getEvent(&temp);
    s.temperature_c = temp.temperature;
    return s;
}

}  // namespace fieldguard
```

- [ ] **Step 8: Write `lib/hal_hw/Max30102PpgSensor.h`**

```cpp
#pragma once
#include <MAX30105.h>
#include "IPpgSensor.h"

namespace fieldguard {

// Lightweight IR-peak-based BPM estimator. Maxim's proprietary SpO2
// algorithm is not used; this driver reports heart rate only.
class Max30102PpgSensor : public IPpgSensor {
public:
    bool begin() override;
    PpgSample read() override;

private:
    static constexpr int kBufferSize = 100;
    MAX30105 sensor_;
    uint32_t ir_buffer_[kBufferSize];
    int buffer_index_ = 0;
    uint32_t last_beat_ms_ = 0;
    float current_bpm_ = 0.0f;
};

}  // namespace fieldguard
```

- [ ] **Step 9: Write `lib/hal_hw/Max30102PpgSensor.cpp`**

```cpp
#include "Max30102PpgSensor.h"
#include <Arduino.h>

namespace fieldguard {

namespace {
constexpr uint32_t kIrFingerThreshold = 50000;
constexpr uint32_t kMinBeatIntervalMs = 300;  // caps at 200 bpm
}  // namespace

bool Max30102PpgSensor::begin() {
    if (!sensor_.begin(Wire, I2C_SPEED_FAST)) return false;
    sensor_.setup();
    sensor_.setPulseAmplitudeRed(0x0A);
    sensor_.setPulseAmplitudeGreen(0);
    return true;
}

PpgSample Max30102PpgSensor::read() {
    PpgSample out;
    uint32_t ir = sensor_.getIR();
    if (ir < kIrFingerThreshold) {
        out.valid = false;
        return out;
    }

    static uint32_t last_ir = 0;
    static bool rising = false;
    uint32_t now = millis();

    // Simple rising-edge peak detector on the IR waveform.
    if (ir > last_ir) {
        rising = true;
    } else if (rising && ir < last_ir) {
        rising = false;
        if (now - last_beat_ms_ >= kMinBeatIntervalMs) {
            uint32_t interval = now - last_beat_ms_;
            if (last_beat_ms_ != 0 && interval > 0) {
                current_bpm_ = 60000.0f / static_cast<float>(interval);
            }
            last_beat_ms_ = now;
        }
    }
    last_ir = ir;

    out.heart_rate_bpm = current_bpm_;
    out.valid = current_bpm_ > 0.0f;
    return out;
}

}  // namespace fieldguard
```

- [ ] **Step 10: Verify compilation**

Run: `pio run -e esp32-s3`
Expected: `SUCCESS` (compile-only — functional behavior needs real hardware).

- [ ] **Step 11: Commit**

```bash
git add platformio.ini lib/hal_hw/Bmi270Imu.* lib/hal_hw/Sht30TempHumiditySensor.* lib/hal_hw/Tmp117SkinTempSensor.* lib/hal_hw/Max30102PpgSensor.*
git commit -m "Add real BMI270/SHT30/TMP117/MAX30102 drivers for esp32-s3 env"
```

---

## Task 8: Real cellular modem driver (A7670E)

**Files:**
- Create: `fieldguard-firmware/lib/hal_hw/A7670eCellularModem.h`
- Create: `fieldguard-firmware/lib/hal_hw/A7670eCellularModem.cpp`

**Interfaces:**
- Consumes: `ICellularModem` (Task 2).
- Produces: `A7670eCellularModem` class, constructed with a `HardwareSerial&` and power-enable GPIO pin, consumed by Task 10. Compile-only verified — AT command timing/parsing needs validation against the real module.

- [ ] **Step 1: Write `lib/hal_hw/A7670eCellularModem.h`**

```cpp
#pragma once
#include <Arduino.h>
#include "ICellularModem.h"

namespace fieldguard {

// AT-command driver for the SimCom A7670E LTE Cat-1 + GNSS module.
// AT command set matches SimCom's A76XX series documentation; exact
// timing/response parsing should be re-validated once hardware is in hand.
class A7670eCellularModem : public ICellularModem {
public:
    A7670eCellularModem(HardwareSerial& serial, int power_enable_pin);

    bool powerOn() override;
    void powerOff() override;
    bool waitForNetwork(uint32_t timeout_ms) override;
    GnssFix getGnssFix(uint32_t timeout_ms) override;
    SmsResult sendSms(const char* number, const char* message) override;
    bool makeVoiceCall(const char* number) override;

private:
    HardwareSerial& serial_;
    int power_enable_pin_;

    // Sends an AT command and waits up to timeout_ms for a line containing
    // `expect` (e.g. "OK"). Returns the last response line read.
    String sendCommand(const String& command, const char* expect, uint32_t timeout_ms);
};

}  // namespace fieldguard
```

- [ ] **Step 2: Write `lib/hal_hw/A7670eCellularModem.cpp`**

```cpp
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
```

- [ ] **Step 3: Verify compilation**

Run: `pio run -e esp32-s3`
Expected: `SUCCESS`.

- [ ] **Step 4: Commit**

```bash
git add lib/hal_hw/A7670eCellularModem.h lib/hal_hw/A7670eCellularModem.cpp
git commit -m "Add A7670E AT-command modem driver for SMS/GNSS/voice fallback"
```

---

## Task 9: Real LED, button, haptic, and battery drivers

**Files:**
- Create: `fieldguard-firmware/lib/hal_hw/GpioLed.h`
- Create: `fieldguard-firmware/lib/hal_hw/GpioLed.cpp`
- Create: `fieldguard-firmware/lib/hal_hw/GpioButton.h`
- Create: `fieldguard-firmware/lib/hal_hw/GpioButton.cpp`
- Create: `fieldguard-firmware/lib/hal_hw/GpioHaptic.h`
- Create: `fieldguard-firmware/lib/hal_hw/GpioHaptic.cpp`
- Create: `fieldguard-firmware/lib/hal_hw/AdcPowerSource.h`
- Create: `fieldguard-firmware/lib/hal_hw/AdcPowerSource.cpp`

**Interfaces:**
- Consumes: `ILed`, `IButton`, `IHapticFeedback`, `IPowerSource` (Task 2).
- Produces: `GpioLed`, `GpioButton`, `GpioHaptic`, `AdcPowerSource` classes, consumed by Task 10.

- [ ] **Step 1: Write `lib/hal_hw/GpioLed.h` and `.cpp`**

`GpioLed.h`:
```cpp
#pragma once
#include <cstdint>
#include "ILed.h"

namespace fieldguard {

class GpioLed : public ILed {
public:
    explicit GpioLed(int pin);
    void setPattern(LedPattern pattern) override;
    // Called every loop iteration to drive blink timing for non-solid patterns.
    void tick(uint32_t now_ms);

private:
    int pin_;
    LedPattern pattern_ = LedPattern::kOff;
    uint32_t last_toggle_ms_ = 0;
    bool led_on_ = false;

    uint32_t blinkIntervalMs() const;
};

}  // namespace fieldguard
```

`GpioLed.cpp`:
```cpp
#include "GpioLed.h"
#include <Arduino.h>

namespace fieldguard {

GpioLed::GpioLed(int pin) : pin_(pin) { pinMode(pin_, OUTPUT); }

void GpioLed::setPattern(LedPattern pattern) { pattern_ = pattern; }

uint32_t GpioLed::blinkIntervalMs() const {
    switch (pattern_) {
        case LedPattern::kIdleBlink: return 2000;
        case LedPattern::kAlert: return 200;
        case LedPattern::kSending: return 100;
        case LedPattern::kOff: return 0;
    }
    return 0;
}

void GpioLed::tick(uint32_t now_ms) {
    if (pattern_ == LedPattern::kOff) {
        digitalWrite(pin_, LOW);
        return;
    }
    uint32_t interval = blinkIntervalMs();
    if (now_ms - last_toggle_ms_ >= interval) {
        led_on_ = !led_on_;
        digitalWrite(pin_, led_on_ ? HIGH : LOW);
        last_toggle_ms_ = now_ms;
    }
}

}  // namespace fieldguard
```

- [ ] **Step 2: Write `lib/hal_hw/GpioButton.h` and `.cpp`**

`GpioButton.h`:
```cpp
#pragma once
#include "IButton.h"

namespace fieldguard {

class GpioButton : public IButton {
public:
    explicit GpioButton(int pin);
    bool pressed() override;

private:
    int pin_;
};

}  // namespace fieldguard
```

`GpioButton.cpp`:
```cpp
#include "GpioButton.h"
#include <Arduino.h>

namespace fieldguard {

GpioButton::GpioButton(int pin) : pin_(pin) { pinMode(pin_, INPUT_PULLUP); }

bool GpioButton::pressed() { return digitalRead(pin_) == LOW; }

}  // namespace fieldguard
```

- [ ] **Step 3: Write `lib/hal_hw/GpioHaptic.h` and `.cpp`**

`GpioHaptic.h`:
```cpp
#pragma once
#include <cstdint>
#include "IHapticFeedback.h"

namespace fieldguard {

class GpioHaptic : public IHapticFeedback {
public:
    GpioHaptic(int buzzer_pin, int vibrator_pin);
    void buzz(uint32_t duration_ms) override;
    void vibrate(uint32_t duration_ms) override;

private:
    int buzzer_pin_;
    int vibrator_pin_;
};

}  // namespace fieldguard
```

`GpioHaptic.cpp`:
```cpp
#include "GpioHaptic.h"
#include <Arduino.h>

namespace fieldguard {

GpioHaptic::GpioHaptic(int buzzer_pin, int vibrator_pin)
    : buzzer_pin_(buzzer_pin), vibrator_pin_(vibrator_pin) {
    pinMode(buzzer_pin_, OUTPUT);
    pinMode(vibrator_pin_, OUTPUT);
}

// Blocking pulses: total SOS alert duration is short and infrequent,
// so this trades a brief loop stall for simplicity over a timer/ISR.
void GpioHaptic::buzz(uint32_t duration_ms) {
    digitalWrite(buzzer_pin_, HIGH);
    delay(duration_ms);
    digitalWrite(buzzer_pin_, LOW);
}

void GpioHaptic::vibrate(uint32_t duration_ms) {
    digitalWrite(vibrator_pin_, HIGH);
    delay(duration_ms);
    digitalWrite(vibrator_pin_, LOW);
}

}  // namespace fieldguard
```

- [ ] **Step 4: Write `lib/hal_hw/AdcPowerSource.h` and `.cpp`**

`AdcPowerSource.h`:
```cpp
#pragma once
#include "IPowerSource.h"

namespace fieldguard {

class AdcPowerSource : public IPowerSource {
public:
    // divider_ratio converts the ADC pin voltage back to true battery
    // voltage (e.g. 2.0 for an equal-value resistor divider).
    AdcPowerSource(int adc_pin, float divider_ratio, float low_threshold_pct);
    BatteryStatus read() override;

private:
    int adc_pin_;
    float divider_ratio_;
    float low_threshold_pct_;
};

}  // namespace fieldguard
```

`AdcPowerSource.cpp`:
```cpp
#include "AdcPowerSource.h"
#include <Arduino.h>

namespace fieldguard {

namespace {
constexpr float kAdcMaxCounts = 4095.0f;   // ESP32 12-bit ADC
constexpr float kAdcRefVoltage = 3.3f;
constexpr float kBatteryFullVoltage = 4.2f;   // typical single-cell Li-ion
constexpr float kBatteryEmptyVoltage = 3.3f;
}  // namespace

AdcPowerSource::AdcPowerSource(int adc_pin, float divider_ratio, float low_threshold_pct)
    : adc_pin_(adc_pin), divider_ratio_(divider_ratio), low_threshold_pct_(low_threshold_pct) {}

BatteryStatus AdcPowerSource::read() {
    int raw = analogRead(adc_pin_);
    float pin_voltage = (raw / kAdcMaxCounts) * kAdcRefVoltage;
    float battery_voltage = pin_voltage * divider_ratio_;

    float pct = (battery_voltage - kBatteryEmptyVoltage) /
                (kBatteryFullVoltage - kBatteryEmptyVoltage) * 100.0f;
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;

    BatteryStatus status;
    status.percentage = pct;
    status.low = pct <= low_threshold_pct_;
    return status;
}

}  // namespace fieldguard
```

- [ ] **Step 5: Verify compilation**

Run: `pio run -e esp32-s3`
Expected: `SUCCESS`.

- [ ] **Step 6: Commit**

```bash
git add lib/hal_hw/GpioLed.* lib/hal_hw/GpioButton.* lib/hal_hw/GpioHaptic.* lib/hal_hw/AdcPowerSource.*
git commit -m "Add real LED, button, haptic, and battery ADC drivers"
```

---

## Task 10: App layer — wire real drivers into the main loop with deep sleep

**Files:**
- Modify: `fieldguard-firmware/src/main.cpp`

**Interfaces:**
- Consumes: every class produced by Tasks 1–9 (`Config`, `FallDetector`, `HeatStressEstimator`, `SosController`, `PowerScheduler`/`WakeReason`, all `lib/hal_hw` drivers).

- [ ] **Step 1: Define pin assignments and replace `src/main.cpp`**

```cpp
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
```

- [ ] **Step 2: Verify compilation**

Run: `pio run -e esp32-s3`
Expected: `SUCCESS`.

- [ ] **Step 3: Verify native tests still pass (app layer must not break `lib/core`)**

Run: `pio test -e native`
Expected: all prior test suites (`test_hal_fakes`, `test_fall_detector`, `test_heat_stress_estimator`, `test_power_scheduler`, `test_sos_controller`) still `PASSED`.

- [ ] **Step 4: Commit**

```bash
git add src/main.cpp
git commit -m "Wire real drivers into app layer with deep-sleep duty cycling"
```

---

## Post-plan notes (not tasks — deferred by design)

- NVS-backed runtime overrides for `Config` thresholds: the spec allows this but real-world tuning data doesn't exist yet: add it once Phase 1 hardware testing produces threshold data worth persisting.
- GNSS fix parsing in `A7670eCellularModem::getGnssFix` is intentionally conservative (reports `valid=false` pending confirmed `+CGNSSINFO` field order) — finalize against the real module during hardware bring-up.
- Pin assignments in `src/main.cpp` are placeholders for the ESP32-S3-DevKitC-1 — confirm against the purchased board's actual pinout before flashing.
