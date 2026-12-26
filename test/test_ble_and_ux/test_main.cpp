#include <unity.h>
#include "FallDetector.h"
#include "FakeBleService.h"
#include "FakeCellularModem.h"
#include "FakeHapticFeedback.h"
#include "FakeLed.h"
#include "FakePowerSource.h"
#include "HeatStressEstimator.h"
#include "SosController.h"

using namespace fieldguard;

ImuSample make_imu(float ax, float ay, float az, uint32_t ts) {
    ImuSample s;
    s.accel_x_g = ax;
    s.accel_y_g = ay;
    s.accel_z_g = az;
    s.timestamp_ms = ts;
    return s;
}

void test_heel_double_tap_triggers_on_twin_strikes_within_window() {
    Config cfg;
    FallDetector fd(cfg);

    TEST_ASSERT_FALSE(fd.detectHeelDoubleTap(make_imu(0.0f, 0.0f, 1.0f, 0)));
    TEST_ASSERT_FALSE(fd.detectHeelDoubleTap(make_imu(0.0f, 0.0f, 2.1f, 100)));
    TEST_ASSERT_FALSE(fd.detectHeelDoubleTap(make_imu(0.0f, 0.0f, 1.0f, 220)));
    TEST_ASSERT_TRUE(fd.detectHeelDoubleTap(make_imu(0.0f, 0.0f, 2.2f, 420)));  // dt = 320ms
}

void test_heel_double_tap_rejects_single_or_too_slow_strike() {
    Config cfg;
    FallDetector fd(cfg);

    TEST_ASSERT_FALSE(fd.detectHeelDoubleTap(make_imu(0.0f, 0.0f, 2.1f, 100)));
    TEST_ASSERT_FALSE(fd.detectHeelDoubleTap(make_imu(0.0f, 0.0f, 1.0f, 250)));
    // Second tap arrives after 900ms (> 650ms max gap) -> treated as fresh first tap.
    TEST_ASSERT_FALSE(fd.detectHeelDoubleTap(make_imu(0.0f, 0.0f, 2.1f, 1000)));
}

void test_sos_pre_alert_window_can_be_cancelled_over_ble_before_dispatch() {
    Config cfg;
    cfg.sos_enable_pre_alert = true;
    cfg.sos_suspect_debounce_ms = 500;
    cfg.sos_pre_alert_window_ms = 15000;

    FakeCellularModem modem;
    modem.sms_results.push_back(SmsResult::kSent);
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
    FakeBleService ble;
    ble.begin("FieldGuard-Pod1");

    SosController sos(cfg, modem, led, haptic, power);
    sos.attachBle(&ble);

    sos.update(true, false, false, 0);    // kSuspect
    sos.update(true, false, false, 600);  // -> kPreAlert
    TEST_ASSERT_TRUE(sos.state() == SosState::kPreAlert);
    TEST_ASSERT_EQUAL_UINT32(15000, sos.preAlertRemainingMs(600));
    TEST_ASSERT_EQUAL(1, ble.tx_messages.size());
    TEST_ASSERT_TRUE(ble.tx_messages[0].find("[ALERT:PRE_ALERT]") != std::string::npos);

    // Abort at 5s remaining -> zero SMS sent.
    TEST_ASSERT_TRUE(sos.cancel("Heel Double-Tap Gesture", 10600));
    TEST_ASSERT_TRUE(sos.state() == SosState::kNormal);
    TEST_ASSERT_EQUAL(0, modem.sms_messages.size());
    TEST_ASSERT_TRUE(ble.tx_messages.back().find("[INFO:CANCELLED]") != std::string::npos);
}

void test_sos_pre_alert_dispatches_after_15s_if_not_cancelled() {
    Config cfg;
    cfg.sos_enable_pre_alert = true;
    cfg.sos_suspect_debounce_ms = 500;
    cfg.sos_pre_alert_window_ms = 15000;

    FakeCellularModem modem;
    modem.sms_results.push_back(SmsResult::kSent);
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
    FakeBleService ble;
    ble.begin("FieldGuard-Pod1");

    SosController sos(cfg, modem, led, haptic, power);
    sos.attachBle(&ble);

    sos.update(true, false, false, 0);
    sos.update(true, false, false, 600);
    TEST_ASSERT_TRUE(sos.state() == SosState::kPreAlert);

    sos.update(true, false, false, 15600);  // -> kAlert -> kSending -> kCooldown
    TEST_ASSERT_TRUE(sos.state() == SosState::kCooldown);
    TEST_ASSERT_EQUAL(1, modem.sms_messages.size());
    TEST_ASSERT_TRUE(ble.tx_messages.back().find("[ALERT:DISPATCHED]") != std::string::npos);
}

void test_heat_metrics_handle_missing_ambient_sensor_gracefully() {
    Config cfg;
    HeatStressEstimator heat(cfg);

    // Simulate 2-sensor college configuration: SHT31 offline, TMP117 + HR working.
    HeatEvalResult res;
    for (uint32_t t = 0; t <= 50000; t += 5000) {
        res = heat.updateWithMetrics(0.0f, 0.0f, 38.7f, 142.0f, t, /*hr_valid=*/true,
                                     /*ambient_valid=*/false, /*skin_valid=*/true);
    }
    TEST_ASSERT_TRUE(res.alert);
    TEST_ASSERT_TRUE(res.tier == HeatRiskTier::kCriticalAlarm);
    TEST_ASSERT_TRUE(res.psi >= 7.5f);
}

void test_fake_ble_service_command_queue_roundtrip() {
    FakeBleService ble;
    TEST_ASSERT_TRUE(ble.begin("FieldGuard-Pod1"));
    TEST_ASSERT_TRUE(ble.isConnected());

    ble.injectCommand("CANCEL");
    std::string cmd;
    TEST_ASSERT_TRUE(ble.pollCommand(cmd));
    TEST_ASSERT_EQUAL_STRING("CANCEL", cmd.c_str());
    TEST_ASSERT_FALSE(ble.pollCommand(cmd));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_heel_double_tap_triggers_on_twin_strikes_within_window);
    RUN_TEST(test_heel_double_tap_rejects_single_or_too_slow_strike);
    RUN_TEST(test_sos_pre_alert_window_can_be_cancelled_over_ble_before_dispatch);
    RUN_TEST(test_sos_pre_alert_dispatches_after_15s_if_not_cancelled);
    RUN_TEST(test_heat_metrics_handle_missing_ambient_sensor_gracefully);
    RUN_TEST(test_fake_ble_service_command_queue_roundtrip);
    return UNITY_END();
}
