/**
 * @file property_pid.c
 * @brief Property-based tests for PID controllers
 * @author Control Algorithms Library
 * @date 2024
 * 
 * **Validates: Requirements 1.9**
 */

#include "unity.h"
#include "test_utils.h"
#include "cal_pid.h"
#include <math.h>

#define PROPERTY_ITERATIONS 100
#define ZERO_ERROR_ITERATIONS 50
#define STABILITY_THRESHOLD 1e-6f

void setUp(void) {
    test_random_init(34567);
}

void tearDown(void) {
}

/**
 * Property 5: PID Controller Zero Error Stability
 * 
 * For any PID controller configuration and initial state, when continuously
 * inputting zero error, after sufficient iterations, the controller output
 * should remain stable (consecutive output changes less than threshold ε).
 * 
 * **Validates: Requirements 1.9**
 */
void test_property_pid_zero_error_stability(void) {
    for (int i = 0; i < PROPERTY_ITERATIONS; i++) {
        cal_pid_t pid;
        cal_pid_config_t config;
        
        config.kp = test_random_float(0.1f, 10.0f);
        config.ki = test_random_float(0.01f, 1.0f);
        config.kd = test_random_float(0.0f, 1.0f);
        config.integral_max = 100.0f;
        config.integral_min = -100.0f;
        config.output_max = 100.0f;
        config.output_min = -100.0f;
        
        cal_error_t err = cal_pid_init(&pid, &config);
        TEST_ASSERT_EQUAL(CAL_OK, err);
        
        float prev_output = 0.0f;
        float output = 0.0f;
        
        for (int j = 0; j < ZERO_ERROR_ITERATIONS; j++) {
            err = cal_pid_execute(&pid, 0.0f, 0.0f, &output);
            TEST_ASSERT_EQUAL(CAL_OK, err);
            
            if (j > ZERO_ERROR_ITERATIONS - 10) {
                float change = fabsf(output - prev_output);
                TEST_ASSERT_TRUE(change < STABILITY_THRESHOLD);
            }
            
            prev_output = output;
        }
    }
}

int main(void) {
    UnityBegin(__FILE__);
    RUN_TEST(test_property_pid_zero_error_stability);
    return UnityEnd();
}
