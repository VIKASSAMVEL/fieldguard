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

void test_invalid_hr_samples_excluded_from_average_and_dont_falsely_trigger() {
    Config cfg;
    HeatStressEstimator est(cfg);
    uint32_t t = 0;
    bool alerted = false;
    // Mild WBGT/skin temp, and a wildly high HR that would trip the HR
    // threshold on its own -- but every sample marks HR as invalid (no
    // wrist contact), so it must never factor into the alert decision.
    for (int i = 0; i < 12; i++) {
        alerted = est.update(25.0f, 40.0f, 33.0f, 999.0f, t, /*hr_valid=*/false);
        t += 5000;
    }
    TEST_ASSERT_FALSE(alerted);
}

void test_valid_hr_samples_still_trigger_alert() {
    Config cfg;
    HeatStressEstimator est(cfg);
    uint32_t t = 0;
    bool alerted = false;
    for (int i = 0; i < 12; i++) {
        alerted = est.update(25.0f, 40.0f, 33.0f, 150.0f, t, /*hr_valid=*/true);
        t += 5000;
    }
    TEST_ASSERT_TRUE(alerted);
}

// Simulates a deep-sleep reboot mid-averaging-window: without persisting
// getState()/setState() across it, a fresh estimator would never see enough
// samples to span the averaging window, since each ~5s duty cycle would
// start the buffer over from empty.
void test_get_set_state_resumes_averaging_window_across_a_fresh_instance() {
    Config cfg;
    HeatStressEstimator before(cfg);
    uint32_t t = 0;
    for (int i = 0; i < 6; i++) {
        TEST_ASSERT_FALSE(before.update(38.0f, 85.0f, 39.5f, 130.0f, t));
        t += 5000;
    }

    HeatStressEstimator::PersistedState saved = before.getState();

    HeatStressEstimator after(cfg);
    after.setState(saved);

    bool alerted = false;
    for (int i = 0; i < 6; i++) {
        alerted = after.update(38.0f, 85.0f, 39.5f, 130.0f, t);
        t += 5000;
    }
    TEST_ASSERT_TRUE(alerted);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_no_alert_before_window_fills);
    RUN_TEST(test_no_alert_when_conditions_stay_mild);
    RUN_TEST(test_alert_once_averaged_skin_temp_and_window_cross_threshold);
    RUN_TEST(test_alert_resets_after_reset_call);
    RUN_TEST(test_invalid_hr_samples_excluded_from_average_and_dont_falsely_trigger);
    RUN_TEST(test_valid_hr_samples_still_trigger_alert);
    RUN_TEST(test_get_set_state_resumes_averaging_window_across_a_fresh_instance);
    return UNITY_END();
}
