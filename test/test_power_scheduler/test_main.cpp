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
