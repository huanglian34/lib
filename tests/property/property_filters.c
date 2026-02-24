/**
 * @file property_filters.c
 * @brief Property-based tests for digital filters
 * @author Control Algorithms Library
 * @date 2024
 * 
 * **Validates: Requirements 4.16**
 */

#include "unity.h"
#include "test_utils.h"
#include "cal_first_order_lpf.h"
#include <math.h>

#define PROPERTY_ITERATIONS 100
#define CONVERGENCE_ITERATIONS 100
#define CONVERGENCE_EPSILON 0.05f  // 5% relative error

void setUp(void) {
    test_random_init(45678);
}

void tearDown(void) {
}

/**
 * Property 6: Low-Pass Filter Constant Input Convergence
 * 
 * For any low-pass filter configuration and constant input value C,
 * after continuously inputting that constant for sufficient iterations (e.g., 100),
 * the filter output should converge to that constant value (error < threshold ε).
 * 
 * **Validates: Requirements 4.16**
 */
void test_property_lpf_constant_input_convergence(void) {
    for (int i = 0; i < PROPERTY_ITERATIONS; i++) {
        cal_first_order_lpf_t lpf;
        cal_first_order_lpf_config_t config;
        
        config.cutoff_freq = test_random_float(1.0f, 100.0f);
        config.sample_freq = 1000.0f;
        
        cal_error_t err = cal_first_order_lpf_init(&lpf, &config);
        TEST_ASSERT_EQUAL(CAL_OK, err);
        
        float constant_input = test_random_float(-100.0f, 100.0f);
        float output = 0.0f;
        
        for (int j = 0; j < CONVERGENCE_ITERATIONS; j++) {
            err = cal_first_order_lpf_execute(&lpf, constant_input, &output);
            TEST_ASSERT_EQUAL(CAL_OK, err);
        }
        
        float error = fabsf(output - constant_input);
        float relative_error = error / (fabsf(constant_input) + 1e-10f);
        
        TEST_ASSERT_TRUE(relative_error < CONVERGENCE_EPSILON);
    }
}

int main(void) {
    UnityBegin(__FILE__);
    RUN_TEST(test_property_lpf_constant_input_convergence);
    return UnityEnd();
}
