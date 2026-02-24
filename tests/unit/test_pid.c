/**
 * @file test_pid.c
 * @brief Unit tests for position-based PID controller
 */

#include "unity.h"
#include "cal_pid.h"
#include "cal_error.h"
#include <math.h>

/* Test fixture */
static cal_pid_t pid;
static cal_pid_config_t config;

void setUp(void) {
    /* Initialize default configuration */
    config.kp = 1.0f;
    config.ki = 0.1f;
    config.kd = 0.01f;
    config.integral_max = 100.0f;
    config.integral_min = -100.0f;
    config.output_max = 100.0f;
    config.output_min = -100.0f;
}

void tearDown(void) {
    /* Clean up after each test */
}

/* Test: Initialize PID controller with valid parameters */
void test_pid_init_valid_params(void) {
    cal_pid_t test_pid;
    cal_pid_config_t test_config;
    
    test_config.kp = 1.0f;
    test_config.ki = 0.1f;
    test_config.kd = 0.01f;
    test_config.integral_max = 100.0f;
    test_config.integral_min = -100.0f;
    test_config.output_max = 100.0f;
    test_config.output_min = -100.0f;
    
    cal_error_t result = cal_pid_init(&test_pid, &test_config);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0f, test_pid.kp);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.1f, test_pid.ki);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.01f, test_pid.kd);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0f, test_pid.integral);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0f, test_pid.prev_error);
}

/* Test: Initialize with NULL pointer should return error */
void test_pid_init_null_pointer(void) {
    cal_error_t result;
    
    result = cal_pid_init(NULL, &config);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    result = cal_pid_init(&pid, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/* Test: Initialize with invalid limit ranges should return error */
void test_pid_init_invalid_limits(void) {
    cal_error_t result;
    
    /* Invalid integral limits */
    config.integral_min = 100.0f;
    config.integral_max = -100.0f;
    result = cal_pid_init(&pid, &config);
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
    
    /* Reset to valid integral limits */
    config.integral_min = -100.0f;
    config.integral_max = 100.0f;
    
    /* Invalid output limits */
    config.output_min = 100.0f;
    config.output_max = -100.0f;
    result = cal_pid_init(&pid, &config);
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
}

/* Test: Execute PID with zero error should produce zero output (P-only) */
void test_pid_execute_zero_error(void) {
    cal_real_t output;
    
    /* Initialize with P-only controller */
    config.ki = 0.0f;
    config.kd = 0.0f;
    cal_pid_init(&pid, &config);
    
    /* Execute with zero error */
    cal_error_t result = cal_pid_execute(&pid, 10.0f, 10.0f, &output);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0f, output);
}

/* Test: Execute PID with constant error (P-only) */
void test_pid_execute_proportional_only(void) {
    cal_pid_t test_pid;
    cal_pid_config_t test_config;
    cal_real_t output;
    
    /* Initialize with P-only controller */
    test_config.kp = 2.0f;
    test_config.ki = 0.0f;
    test_config.kd = 0.0f;
    test_config.integral_max = 100.0f;
    test_config.integral_min = -100.0f;
    test_config.output_max = 100.0f;
    test_config.output_min = -100.0f;
    cal_pid_init(&test_pid, &test_config);
    
    /* Execute with error = 5.0 */
    cal_error_t result = cal_pid_execute(&test_pid, 15.0f, 10.0f, &output);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 10.0f, output);  /* 2.0 * 5.0 = 10.0 */
}

/* Test: Execute PID with integral accumulation */
void test_pid_execute_with_integral(void) {
    cal_pid_t test_pid;
    cal_pid_config_t test_config;
    cal_real_t output;
    
    /* Initialize with PI controller */
    test_config.kp = 1.0f;
    test_config.ki = 0.5f;
    test_config.kd = 0.0f;
    test_config.integral_max = 100.0f;
    test_config.integral_min = -100.0f;
    test_config.output_max = 100.0f;
    test_config.output_min = -100.0f;
    cal_pid_init(&test_pid, &test_config);
    
    /* First iteration: error = 2.0 */
    cal_pid_execute(&test_pid, 12.0f, 10.0f, &output);
    /* P = 1.0 * 2.0 = 2.0, I = 0.5 * 2.0 = 1.0, output = 3.0 */
    TEST_ASSERT_FLOAT_WITHIN(0.001, 3.0f, output);
    
    /* Second iteration: error = 2.0 again */
    cal_pid_execute(&test_pid, 12.0f, 10.0f, &output);
    /* P = 1.0 * 2.0 = 2.0, I = 0.5 * 4.0 = 2.0, output = 4.0 */
    TEST_ASSERT_FLOAT_WITHIN(0.001, 4.0f, output);
}

/* Test: Integral clamping */
void test_pid_integral_clamping(void) {
    cal_real_t output;
    
    /* Initialize with small integral limits */
    config.kp = 0.0f;
    config.ki = 1.0f;
    config.kd = 0.0f;
    config.integral_max = 5.0f;
    config.integral_min = -5.0f;
    config.output_max = 100.0f;
    config.output_min = -100.0f;
    cal_pid_init(&pid, &config);
    
    /* Execute with large error multiple times */
    for (int i = 0; i < 10; i++) {
        cal_pid_execute(&pid, 20.0f, 10.0f, &output);
    }
    
    /* Integral should be clamped to 5.0 */
    TEST_ASSERT_FLOAT_WITHIN(0.001, 5.0f, pid.integral);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 5.0f, output);
}

/* Test: Output clamping */
void test_pid_output_clamping(void) {
    cal_real_t output;
    
    /* Initialize with small output limits */
    config.kp = 10.0f;
    config.ki = 0.0f;
    config.kd = 0.0f;
    config.output_max = 20.0f;
    config.output_min = -20.0f;
    cal_pid_init(&pid, &config);
    
    /* Execute with large error */
    cal_error_t result = cal_pid_execute(&pid, 100.0f, 0.0f, &output);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    /* P = 10.0 * 100.0 = 1000.0, but clamped to 20.0 */
    TEST_ASSERT_FLOAT_WITHIN(0.001, 20.0f, output);
}

/* Test: Derivative term calculation */
void test_pid_derivative_term(void) {
    cal_real_t output;
    
    /* Initialize with PD controller */
    config.kp = 1.0f;
    config.ki = 0.0f;
    config.kd = 0.5f;
    cal_pid_init(&pid, &config);
    
    /* First iteration: error = 10.0 */
    cal_pid_execute(&pid, 10.0f, 0.0f, &output);
    /* P = 1.0 * 10.0 = 10.0, D = 0.5 * (10.0 - 0.0) = 5.0, output = 15.0 */
    TEST_ASSERT_FLOAT_WITHIN(0.001, 15.0f, output);
    
    /* Second iteration: error = 8.0 */
    cal_pid_execute(&pid, 8.0f, 0.0f, &output);
    /* P = 1.0 * 8.0 = 8.0, D = 0.5 * (8.0 - 10.0) = -1.0, output = 7.0 */
    TEST_ASSERT_FLOAT_WITHIN(0.001, 7.0f, output);
}

/* Test: Reset PID controller */
void test_pid_reset(void) {
    cal_real_t output;
    
    /* Initialize and execute to accumulate state */
    cal_pid_init(&pid, &config);
    cal_pid_execute(&pid, 20.0f, 10.0f, &output);
    
    /* Verify state is non-zero */
    TEST_ASSERT_TRUE(pid.integral != 0.0f);
    TEST_ASSERT_TRUE(pid.prev_error != 0.0f);
    
    /* Reset */
    cal_error_t result = cal_pid_reset(&pid);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0f, pid.integral);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0f, pid.prev_error);
}

/* Test: Set individual parameters */
void test_pid_set_parameters(void) {
    cal_pid_init(&pid, &config);
    
    /* Set Kp */
    cal_error_t result = cal_pid_set_kp(&pid, 5.0f);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 5.0f, pid.kp);
    
    /* Set Ki */
    result = cal_pid_set_ki(&pid, 0.5f);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.5f, pid.ki);
    
    /* Set Kd */
    result = cal_pid_set_kd(&pid, 0.05f);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.05f, pid.kd);
}

/* Test: Set limits */
void test_pid_set_limits(void) {
    cal_pid_init(&pid, &config);
    
    /* Set integral limits */
    cal_error_t result = cal_pid_set_integral_limits(&pid, -50.0f, 50.0f);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, -50.0f, pid.integral_min);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 50.0f, pid.integral_max);
    
    /* Set output limits */
    result = cal_pid_set_output_limits(&pid, -80.0f, 80.0f);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, -80.0f, pid.output_min);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 80.0f, pid.output_max);
}

/* Test: Set invalid limits should return error */
void test_pid_set_invalid_limits(void) {
    cal_pid_init(&pid, &config);
    
    /* Invalid integral limits */
    cal_error_t result = cal_pid_set_integral_limits(&pid, 50.0f, -50.0f);
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
    
    /* Invalid output limits */
    result = cal_pid_set_output_limits(&pid, 80.0f, -80.0f);
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
}

/* Main test runner */
int main(void) {
    UnityBegin("test_pid.c");
    
    RUN_TEST(test_pid_init_valid_params);
    RUN_TEST(test_pid_init_null_pointer);
    RUN_TEST(test_pid_init_invalid_limits);
    RUN_TEST(test_pid_execute_zero_error);
    RUN_TEST(test_pid_execute_proportional_only);
    RUN_TEST(test_pid_execute_with_integral);
    RUN_TEST(test_pid_integral_clamping);
    RUN_TEST(test_pid_output_clamping);
    RUN_TEST(test_pid_derivative_term);
    RUN_TEST(test_pid_reset);
    RUN_TEST(test_pid_set_parameters);
    RUN_TEST(test_pid_set_limits);
    RUN_TEST(test_pid_set_invalid_limits);
    
    return UnityEnd();
}
