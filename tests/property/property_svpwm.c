/**
 * @file property_svpwm.c
 * @brief Property-based tests for SVPWM algorithm
 * @author Control Algorithms Library
 * @date 2024
 * 
 * **Validates: Requirements 3.2, 3.4**
 */

#include "unity.h"
#include "test_utils.h"
#include "cal_svpwm.h"
#include <math.h>

#define PROPERTY_ITERATIONS 100
#define EPSILON 1e-5f

void setUp(void) {
    test_random_init(23456);
}

void tearDown(void) {
}

/**
 * Property 3: SVPWM Duty Cycle Range Constraints
 * 
 * For any valid voltage vector (Vα, Vβ) and DC bus voltage Vdc,
 * the generated three-phase duty cycles (Ta, Tb, Tc) should all be in [0, 1] range.
 * 
 * **Validates: Requirements 3.4**
 */
void test_property_svpwm_duty_cycle_range(void) {
    for (int i = 0; i < PROPERTY_ITERATIONS; i++) {
        cal_svpwm_config_t config;
        config.vdc = test_random_float(100.0f, 400.0f);
        config.ts = 0.0001f;  // 100us PWM period (10kHz)
        config.overmodulation = 1.0f;  // Saturate on overmodulation
        
        float max_voltage = config.vdc / sqrtf(3.0f);
        cal_alphabeta_t voltage;
        voltage.alpha = test_random_float(-max_voltage, max_voltage);
        voltage.beta = test_random_float(-max_voltage, max_voltage);
        
        cal_svpwm_output_t output;
        cal_error_t err = cal_svpwm_modulate(&voltage, &config, &output);
        TEST_ASSERT_EQUAL(CAL_OK, err);
        
        // Check duty cycles are in [0, 1] range
        TEST_ASSERT_TRUE(output.duty.a >= 0.0f && output.duty.a <= 1.0f);
        TEST_ASSERT_TRUE(output.duty.b >= 0.0f && output.duty.b <= 1.0f);
        TEST_ASSERT_TRUE(output.duty.c >= 0.0f && output.duty.c <= 1.0f);
    }
}

/**
 * Property 4: SVPWM Sector Determination Correctness
 * 
 * For any voltage vector (Vα, Vβ), the calculated sector number should match
 * the voltage vector angle: sector 1 [0°, 60°), sector 2 [60°, 120°), etc.
 * 
 * **Validates: Requirements 3.2**
 */
void test_property_svpwm_sector_correctness(void) {
    for (int i = 0; i < PROPERTY_ITERATIONS; i++) {
        float angle = test_random_float(0.0f, 2.0f * CAL_PI);
        float magnitude = test_random_float(10.0f, 100.0f);
        
        cal_alphabeta_t voltage;
        voltage.alpha = magnitude * cosf(angle);
        voltage.beta = magnitude * sinf(angle);
        
        uint8_t sector;
        cal_error_t err = cal_svpwm_get_sector(&voltage, &sector);
        TEST_ASSERT_EQUAL(CAL_OK, err);
        
        float angle_deg = angle * 180.0f / CAL_PI;
        if (angle_deg < 0.0f) angle_deg += 360.0f;
        if (angle_deg >= 360.0f) angle_deg -= 360.0f;
        
        int expected_sector;
        if (angle_deg >= 0.0f && angle_deg < 60.0f) expected_sector = 1;
        else if (angle_deg >= 60.0f && angle_deg < 120.0f) expected_sector = 2;
        else if (angle_deg >= 120.0f && angle_deg < 180.0f) expected_sector = 3;
        else if (angle_deg >= 180.0f && angle_deg < 240.0f) expected_sector = 4;
        else if (angle_deg >= 240.0f && angle_deg < 300.0f) expected_sector = 5;
        else expected_sector = 6;
        
        TEST_ASSERT_EQUAL_INT(expected_sector, sector);
    }
}

int main(void) {
    UnityBegin(__FILE__);
    RUN_TEST(test_property_svpwm_duty_cycle_range);
    RUN_TEST(test_property_svpwm_sector_correctness);
    return UnityEnd();
}
