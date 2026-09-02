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

void setup() {
    UNITY_BEGIN();
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_fake_imu_returns_programmed_sample);
    RUN_TEST(test_fake_cellular_modem_records_sms_and_replays_results);
    RUN_TEST(test_fake_led_tracks_last_pattern);
    return UNITY_END();
}
