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
