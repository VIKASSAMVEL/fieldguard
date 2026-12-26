#include <unity.h>
#include <cmath>
#include <cstdint>
#include "SignalFilters.h"

using namespace fieldguard;

// Vector math and signal qualification tests for FieldGuard sensor suite

struct Vector3D {
    float x, y, z;
};

float calculateMagnitude(const Vector3D& v) {
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

float calculateVerticalTiltDeg(const Vector3D& v) {
    float mag = calculateMagnitude(v);
    if (mag < 1e-4f) return 0.0f;
    float cos_theta = v.z / mag;
    if (cos_theta > 1.0f) cos_theta = 1.0f;
    if (cos_theta < -1.0f) cos_theta = -1.0f;
    return std::acos(cos_theta) * (180.0f / 3.1415926535f);
}

bool validatePpgSample(float heart_rate_bpm, uint8_t spo2) {
    return (heart_rate_bpm >= 35.0f && heart_rate_bpm <= 220.0f && spo2 >= 70 && spo2 <= 100);
}

// Physiological Strain Index (PSI) based on Moran et al. (1998)
// Adapted for skin temperature and heart rate wearable telemetry:
// PSI = 5 * (T_skin - T_0) / (39.5 - T_0) + 5 * (HR - HR_0) / (180 - HR_0)
// where baseline T_0 = 34.0C, HR_0 = 60 bpm
float calculatePsi(float skin_temp_c, float heart_rate_bpm) {
    constexpr float kBaselineTemp = 34.0f;
    constexpr float kMaxTemp = 39.5f;
    constexpr float kBaselineHr = 60.0f;
    constexpr float kMaxHr = 180.0f;

    float t_term = (skin_temp_c - kBaselineTemp) / (kMaxTemp - kBaselineTemp);
    if (t_term < 0.0f) t_term = 0.0f;
    if (t_term > 1.0f) t_term = 1.0f;

    float hr_term = (heart_rate_bpm - kBaselineHr) / (kMaxHr - kBaselineHr);
    if (hr_term < 0.0f) hr_term = 0.0f;
    if (hr_term > 1.0f) hr_term = 1.0f;

    return 5.0f * t_term + 5.0f * hr_term;
}

void test_vector_magnitude_calculation() {
    Vector3D rest{0.0f, 0.0f, 1.0f};
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, calculateMagnitude(rest));

    Vector3D impact{2.0f, 2.0f, 1.0f};  // sqrt(4 + 4 + 1) = 3.0g
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.0f, calculateMagnitude(impact));

    Vector3D zero{0.0f, 0.0f, 0.0f};
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, calculateMagnitude(zero));
}

void test_vertical_tilt_angles() {
    // Upright: z = 1.0g -> tilt = 0 deg
    Vector3D upright{0.0f, 0.0f, 1.0f};
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, calculateVerticalTiltDeg(upright));

    // Lying flat / Horizontal: x = 1.0g, z = 0.0g -> tilt = 90 deg
    Vector3D horizontal{1.0f, 0.0f, 0.0f};
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 90.0f, calculateVerticalTiltDeg(horizontal));

    // Inverted: z = -1.0g -> tilt = 180 deg
    Vector3D inverted{0.0f, 0.0f, -1.0f};
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 180.0f, calculateVerticalTiltDeg(inverted));

    // 45 degree angle: x = 0.7071g, z = 0.7071g
    Vector3D inclined{0.7071f, 0.0f, 0.7071f};
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 45.0f, calculateVerticalTiltDeg(inclined));

    // Degenerate zero magnitude vector returns 0 without NaN or crash
    Vector3D zero{0.0f, 0.0f, 0.0f};
    TEST_ASSERT_EQUAL_FLOAT(0.0f, calculateVerticalTiltDeg(zero));
}

void test_ppg_validity_filter() {
    // Normal resting reading
    TEST_ASSERT_TRUE(validatePpgSample(75.0f, 98));

    // Elevated but valid work HR
    TEST_ASSERT_TRUE(validatePpgSample(140.0f, 95));

    // Disconnected sensor / unattached finger
    TEST_ASSERT_FALSE(validatePpgSample(0.0f, 0));

    // Optical artifact with impossible HR
    TEST_ASSERT_FALSE(validatePpgSample(250.0f, 96));
    TEST_ASSERT_FALSE(validatePpgSample(20.0f, 96));

    // Poor perfusion / severe artifact (SpO2 < 70)
    TEST_ASSERT_FALSE(validatePpgSample(85.0f, 55));

    // Out of range SpO2 (> 100)
    TEST_ASSERT_FALSE(validatePpgSample(85.0f, 105));
}

void test_physiological_strain_index() {
    // Baseline conditions: 34.0C skin, 60 bpm HR -> PSI = 0.0
    float psi_baseline = calculatePsi(34.0f, 60.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, psi_baseline);

    // Mild occupational load: 35.5C skin, 90 bpm HR
    // t_term = (35.5 - 34)/5.5 = 1.5/5.5 = 0.2727 (x 5 = 1.36)
    // hr_term = (90 - 60)/120 = 30/120 = 0.25 (x 5 = 1.25)
    // PSI ~ 2.61 (Low Strain)
    float psi_mild = calculatePsi(35.5f, 90.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 2.61f, psi_mild);
    TEST_ASSERT_TRUE(psi_mild < 3.0f);

    // Severe heat stress: 38.5C skin, 145 bpm HR
    // t_term = (38.5 - 34)/5.5 = 4.5/5.5 = 0.818 (x 5 = 4.09)
    // hr_term = (145 - 60)/120 = 85/120 = 0.708 (x 5 = 3.54)
    // PSI ~ 7.63 (High Strain / Warning)
    float psi_severe = calculatePsi(38.5f, 145.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 7.63f, psi_severe);
    TEST_ASSERT_TRUE(psi_severe >= 6.0f);

    // Extreme heat stroke conditions: 39.5C skin, 180 bpm HR -> PSI = 10.0
    float psi_extreme = calculatePsi(39.5f, 180.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 10.0f, psi_extreme);
}

void test_median_filter_rejects_spike_outliers() {
    RunningMedianFilter<float, 5> filter;
    // Sequential heart rate samples with an optical artifact motion spike of 210 bpm
    float inputs[] = {75.0f, 76.0f, 210.0f, 77.0f, 75.0f};
    float result = 0.0f;
    for (float sample : inputs) {
        result = filter.update(sample);
    }
    // Sorted: 75, 75, 76, 77, 210 -> Median is 76! Outlier completely eliminated.
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 76.0f, result);
}

void test_ewma_filter_smooths_thermal_trajectory() {
    EwmaFilter filter(0.2f);
    TEST_ASSERT_FALSE(filter.isInitialized());

    // First sample initializes without lag
    float out1 = filter.update(34.0f);
    TEST_ASSERT_TRUE(filter.isInitialized());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 34.0f, out1);

    // Step to 35.0C: 0.2 * 35.0 + 0.8 * 34.0 = 7.0 + 27.2 = 34.2C
    float out2 = filter.update(35.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 34.2f, out2);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_vector_magnitude_calculation);
    RUN_TEST(test_vertical_tilt_angles);
    RUN_TEST(test_ppg_validity_filter);
    RUN_TEST(test_physiological_strain_index);
    RUN_TEST(test_median_filter_rejects_spike_outliers);
    RUN_TEST(test_ewma_filter_smooths_thermal_trajectory);
    return UNITY_END();
}
