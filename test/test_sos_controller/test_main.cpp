#include <unity.h>
#include "SosController.h"
#include "FakeCellularModem.h"
#include "FakeLed.h"
#include "FakeHapticFeedback.h"
#include "FakePowerSource.h"

using namespace fieldguard;

void test_no_event_stays_normal() {
    Config cfg;
    FakeCellularModem modem;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
    SosController sos(cfg, modem, led, haptic, power);

    sos.update(false, false, false, 0);
    TEST_ASSERT_TRUE(sos.state() == SosState::kNormal);
    TEST_ASSERT_EQUAL(0, modem.power_on_count);
}

void test_fall_event_debounces_before_alerting() {
    Config cfg;
    FakeCellularModem modem;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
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
    FakeCellularModem modem;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
    SosController sos(cfg, modem, led, haptic, power);

    sos.update(true, false, false, 0);
    TEST_ASSERT_TRUE(sos.state() == SosState::kSuspect);
    sos.update(false, false, false, 500);
    TEST_ASSERT_TRUE(sos.state() == SosState::kNormal);
    TEST_ASSERT_EQUAL(0, modem.power_on_count);
}

void test_button_press_bypasses_debounce_and_sends_sms_with_location() {
    Config cfg;
    FakeCellularModem modem;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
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
    FakeCellularModem modem;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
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
    FakeCellularModem modem;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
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
    FakeCellularModem modem;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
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

void test_network_wait_and_gnss_fix_use_independent_timeouts() {
    Config cfg;
    cfg.sos_network_wait_timeout_ms = 15000;
    cfg.sos_gnss_fix_timeout_ms = 30000;
    FakeCellularModem modem;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
    modem.sms_results.push_back(SmsResult::kSent);
    SosController sos(cfg, modem, led, haptic, power);

    sos.update(false, false, true, 0);
    sos.update(false, false, true, 10);

    TEST_ASSERT_EQUAL_UINT32(15000, modem.last_network_wait_timeout_ms);
    TEST_ASSERT_EQUAL_UINT32(30000, modem.last_gnss_fix_timeout_ms);
}

void test_low_battery_sends_one_shot_alert_and_does_not_resend_while_still_low() {
    Config cfg;
    FakeCellularModem modem;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
    power.status = {10.0f, true};
    SosController sos(cfg, modem, led, haptic, power);

    BatteryStatus s1 = sos.checkLowBattery();
    TEST_ASSERT_TRUE(s1.low);
    TEST_ASSERT_EQUAL(1, modem.sms_messages.size());
    TEST_ASSERT_TRUE(modem.sms_messages[0].find("battery low") != std::string::npos);
    TEST_ASSERT_EQUAL(1, modem.power_on_count);
    TEST_ASSERT_EQUAL(1, modem.power_off_count);

    sos.checkLowBattery();
    sos.checkLowBattery();
    TEST_ASSERT_EQUAL(1, modem.sms_messages.size());  // still just the one alert
}

void test_low_battery_alert_rearms_after_recovery() {
    Config cfg;
    cfg.low_battery_recovery_pct = 25.0f;
    FakeCellularModem modem;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
    power.status = {10.0f, true};
    SosController sos(cfg, modem, led, haptic, power);

    sos.checkLowBattery();
    TEST_ASSERT_EQUAL(1, modem.sms_messages.size());

    // Recovers above the hysteresis margin -> alert re-arms.
    power.status = {30.0f, false};
    sos.checkLowBattery();

    // Drops low again -> a second alert is sent.
    power.status = {10.0f, true};
    sos.checkLowBattery();
    TEST_ASSERT_EQUAL(2, modem.sms_messages.size());
}

void test_low_battery_check_does_not_interrupt_an_in_progress_sos() {
    Config cfg;
    FakeCellularModem modem;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
    power.status = {10.0f, true};
    modem.sms_results.push_back(SmsResult::kFailed);  // stalls in kSending
    SosController sos(cfg, modem, led, haptic, power);

    sos.update(true, false, false, 0);
    sos.update(true, false, false, cfg.sos_suspect_debounce_ms + 100);  // -> kAlert
    sos.update(true, false, false,
               cfg.sos_suspect_debounce_ms + 110);  // -> kSending, attempt fails
    TEST_ASSERT_TRUE(sos.state() == SosState::kSending);

    sos.checkLowBattery();
    // No low-battery SMS while an SOS send is in flight.
    TEST_ASSERT_EQUAL(1, modem.sms_messages.size());
    TEST_ASSERT_TRUE(modem.sms_messages[0].find("battery low") == std::string::npos);
}

// Simulates a deep-sleep reboot mid-cooldown: without persisting
// getState()/setState() across it, a fresh controller would forget the
// cooldown and could re-alert immediately after every duty cycle.
void test_get_set_state_resumes_cooldown_across_a_fresh_instance() {
    Config cfg;
    cfg.sos_cooldown_ms = 1000;
    FakeCellularModem modem;
    FakeLed led;
    FakeHapticFeedback haptic;
    FakePowerSource power;
    modem.sms_results.push_back(SmsResult::kSent);
    SosController before(cfg, modem, led, haptic, power);

    before.update(false, false, true, 0);
    before.update(false, false, true, 10);
    TEST_ASSERT_TRUE(before.state() == SosState::kCooldown);

    SosController::PersistedState saved = before.getState();

    SosController after(cfg, modem, led, haptic, power);
    TEST_ASSERT_TRUE(after.state() == SosState::kNormal);
    after.setState(saved);
    TEST_ASSERT_TRUE(after.state() == SosState::kCooldown);

    after.update(false, false, false, 500);  // still cooling down
    TEST_ASSERT_TRUE(after.state() == SosState::kCooldown);
    after.update(false, false, false, 1100);  // cooldown expired
    TEST_ASSERT_TRUE(after.state() == SosState::kNormal);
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
    RUN_TEST(test_network_wait_and_gnss_fix_use_independent_timeouts);
    RUN_TEST(test_low_battery_sends_one_shot_alert_and_does_not_resend_while_still_low);
    RUN_TEST(test_low_battery_alert_rearms_after_recovery);
    RUN_TEST(test_low_battery_check_does_not_interrupt_an_in_progress_sos);
    RUN_TEST(test_get_set_state_resumes_cooldown_across_a_fresh_instance);
    return UNITY_END();
}
