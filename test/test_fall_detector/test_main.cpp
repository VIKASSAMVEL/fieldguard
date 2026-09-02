#include <unity.h>
#include "FallDetector.h"

using namespace fieldguard;

Config make_config() {
    return Config{};
}

ImuSample sample(float ax, float ay, float az, uint32_t t) {
    ImuSample s;
    s.accel_x_g = ax;
    s.accel_y_g = ay;
    s.accel_z_g = az;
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

void test_is_tracking_impact_reflects_state_lifecycle() {
    Config cfg = make_config();
    FallDetector detector(cfg);

    TEST_ASSERT_FALSE(detector.isTrackingImpact());
    detector.update(sample(0.0f, 0.0f, 1.0f, 0));
    TEST_ASSERT_FALSE(detector.isTrackingImpact());

    detector.update(sample(3.0f, 0.0f, 0.5f, 1000));
    TEST_ASSERT_TRUE(detector.isTrackingImpact());

    detector.update(sample(1.0f, 0.0f, 0.0f, 1200));
    TEST_ASSERT_TRUE(detector.isTrackingImpact());
    detector.update(sample(1.0f, 0.0f, 0.0f, 2500));
    TEST_ASSERT_TRUE(detector.isTrackingImpact());
    detector.update(sample(1.0f, 0.0f, 0.0f, 3300));
    TEST_ASSERT_FALSE(detector.isTrackingImpact());
}

// Simulates a deep-sleep reboot: capture state, throw the object away, and
// resume tracking on a brand new instance built from the saved snapshot.
void test_get_set_state_resumes_impact_tracking_across_a_fresh_instance() {
    Config cfg = make_config();
    FallDetector before(cfg);

    TEST_ASSERT_FALSE(before.update(sample(0.0f, 0.0f, 1.0f, 0)));
    TEST_ASSERT_FALSE(before.update(sample(3.0f, 0.0f, 0.5f, 1000)));
    TEST_ASSERT_TRUE(before.isTrackingImpact());

    FallDetector::PersistedState saved = before.getState();

    FallDetector after(cfg);
    TEST_ASSERT_FALSE(after.isTrackingImpact());
    after.setState(saved);
    TEST_ASSERT_TRUE(after.isTrackingImpact());

    // Continue the same fall sequence on the restored instance.
    TEST_ASSERT_FALSE(after.update(sample(1.0f, 0.0f, 0.0f, 1200)));
    TEST_ASSERT_FALSE(after.update(sample(1.0f, 0.0f, 0.0f, 2500)));
    TEST_ASSERT_TRUE(after.update(sample(1.0f, 0.0f, 0.0f, 3300)));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_steady_rest_never_triggers_fall);
    RUN_TEST(test_impact_then_stillness_with_large_tilt_change_triggers_fall);
    RUN_TEST(test_impact_followed_by_continued_movement_does_not_trigger);
    RUN_TEST(test_impact_then_stillness_same_orientation_does_not_trigger);
    RUN_TEST(test_is_tracking_impact_reflects_state_lifecycle);
    RUN_TEST(test_get_set_state_resumes_impact_tracking_across_a_fresh_instance);
    return UNITY_END();
}
