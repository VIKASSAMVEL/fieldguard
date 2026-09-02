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

void test_low_battery_stretches_timer_and_imu_intervals() {
    Config cfg;
    cfg.low_battery_sample_interval_multiplier = 3.0f;
    PowerScheduler sched(cfg);

    TEST_ASSERT_EQUAL_UINT32(cfg.ambient_sample_interval_ms * 3,
                              sched.nextSleepDurationMs(WakeReason::kTimer, /*low_battery=*/true));
    TEST_ASSERT_EQUAL_UINT32(cfg.imu_poll_interval_ms * 3,
                              sched.nextSleepDurationMs(WakeReason::kImuInterrupt, true));
}

void test_low_battery_does_not_delay_sos_button_wake() {
    Config cfg;
    PowerScheduler sched(cfg);
    TEST_ASSERT_EQUAL_UINT32(0, sched.nextSleepDurationMs(WakeReason::kSosButton, true));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_timer_wake_uses_ambient_interval_and_full_read);
    RUN_TEST(test_imu_interrupt_wake_uses_short_poll_and_no_full_read);
    RUN_TEST(test_sos_button_wake_requests_immediate_handling);
    RUN_TEST(test_low_battery_stretches_timer_and_imu_intervals);
    RUN_TEST(test_low_battery_does_not_delay_sos_button_wake);
    return UNITY_END();
}
