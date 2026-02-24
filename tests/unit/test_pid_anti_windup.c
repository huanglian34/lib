/**
 * @file test_pid_anti_windup.c
 * @brief Unit tests for anti-windup PID controller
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
    config.ki = 0.5f;
    config.kd = 0.1f;
    config.integral_max = 10.0f;
    config.integral_min = -10.0f;
    config.output_max = 100.0f;
    config.output_min = -100.0f;
}

void tearDown(void) {
    /* Clean up after each test */
}

/**
 * @brief Test anti-windup PID initialization with valid parameters
 */
void test_anti_windup_init_valid_params(void) {
    cal_real_t kb = 2.0f;
    cal_error_t result = cal_pid_anti_windup_init(&pid, &config, kb);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.kp, pid.kp);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.ki, pid.ki);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.kd, pid.kd);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, kb, pid.back_calculation_gain);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, pid.integral);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, pid.prev_error);
}

/**
 * @brief Test anti-windup PID initialization with default back-calculation gain
 */
void test_anti_windup_init_default_kb(void) {
    /* When Ki is 0, default Kb should be 1.0 */
    config.ki = 0.0f;
    cal_error_t result = cal_pid_anti_windup_init(&pid, &config, -1.0f);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, pid.back_calculation_gain);
    
    /* When Ki is non-zero, default Kb should be 1/Ki */
    config.ki = 0.5f;
    result = cal_pid_anti_windup_init(&pid, &config, -1.0f);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, pid.back_calculation_gain);
}

/**
 * @brief Test anti-windup PID initialization with null pointer
 */
void test_anti_windup_init_null_pointer(void) {
    cal_error_t result;
    
    result = cal_pid_anti_windup_init(NULL, &config, 1.0f);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    result = cal_pid_anti_windup_init(&pid, NULL, 1.0f);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief Test anti-windup PID initialization with invalid limits
 */
void test_anti_windup_init_invalid_limits(void) {
    cal_error_t result;
    
    /* Invalid integral limits */
    config.integral_min = 10.0f;
    config.integral_max = -10.0f;
    result = cal_pid_anti_windup_init(&pid, &config, 1.0f);
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
    
    /* Reset and test invalid output limits */
    config.integral_min = -10.0f;
    config.integral_max = 10.0f;
    config.output_min = 100.0f;
    config.output_max = -100.0f;
    result = cal_pid_anti_windup_init(&pid, &config, 1.0f);
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
}

/**
 * @brief Test anti-windup PID execute with no saturation
 */
void test_anti_windup_execute_no_saturation(void) {
    cal_real_t output = 0.0f;
    
    /* Reset config to default values */
    config.kp = 1.0f;
    config.ki = 0.5f;
    config.kd = 0.1f;
    config.integral_max = 10.0f;
    config.integral_min = -10.0f;
    config.output_max = 100.0f;
    config.output_min = -100.0f;
    
    /* Initialize controller with explicit Kb */
    cal_pid_anti_windup_init(&pid, &config, 2.0f);
    
    /* Execute with small error (no saturation) */
    cal_real_t setpoint = 10.0f;
    cal_real_t feedback = 8.0f;
    cal_error_t result = cal_pid_anti_windup_execute(&pid, setpoint, feedback, &output);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    /* Expected: P = 1.0 * 2.0 = 2.0, I = 0.5 * 2.0 = 1.0, D = 0.1 * 2.0 = 0.2 */
    /* Total = 2.0 + 1.0 + 0.2 = 3.2 */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.2f, output);
}

/**
 * @brief Test anti-windup PID execute with output saturation
 */
void test_anti_windup_execute_with_saturation(void) {
    cal_real_t output = 0.0f;
    
    /* Initialize controller with small output limits */
    config.output_max = 5.0f;
    config.output_min = -5.0f;
    cal_pid_anti_windup_init(&pid, &config, 2.0f);
    
    /* Execute with large error (will saturate) */
    cal_real_t setpoint = 100.0f;
    cal_real_t feedback = 0.0f;
    cal_error_t result = cal_pid_anti_windup_execute(&pid, setpoint, feedback, &output);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    /* Output should be saturated at max */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, output);
    
    /* Integral should be adjusted by anti-windup mechanism */
    /* Without anti-windup, integral would be 100.0 */
    /* With anti-windup, it should be reduced */
    TEST_ASSERT_TRUE(pid.integral < 100.0f);
}

/**
 * @brief Test anti-windup prevents integral windup during sustained saturation
 */
void test_anti_windup_prevents_windup(void) {
    cal_real_t output;
    
    /* Initialize controller with small output limits */
    config.output_max = 10.0f;
    config.output_min = -10.0f;
    config.ki = 1.0f;  /* Increase Ki for faster integral accumulation */
    cal_pid_anti_windup_init(&pid, &config, 2.0f);
    
    /* Apply large error for multiple iterations */
    cal_real_t setpoint = 100.0f;
    cal_real_t feedback = 0.0f;
    
    for (int i = 0; i < 10; i++) {
        cal_pid_anti_windup_execute(&pid, setpoint, feedback, &output);
    }
    
    /* Output should remain saturated */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.0f, output);
    
    /* Integral should not grow unbounded due to anti-windup */
    /* Without anti-windup, integral would be 100*10 = 1000 */
    /* With anti-windup, it should be much smaller */
    TEST_ASSERT_TRUE(pid.integral < 200.0f);
}

/**
 * @brief Test anti-windup PID execute with null pointer
 */
void test_anti_windup_execute_null_pointer(void) {
    cal_real_t output;
    cal_error_t result;
    
    cal_pid_anti_windup_init(&pid, &config, 1.0f);
    
    result = cal_pid_anti_windup_execute(NULL, 10.0f, 5.0f, &output);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    result = cal_pid_anti_windup_execute(&pid, 10.0f, 5.0f, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief Test anti-windup with negative saturation
 */
void test_anti_windup_negative_saturation(void) {
    cal_real_t output;
    
    /* Initialize controller */
    config.output_max = 5.0f;
    config.output_min = -5.0f;
    cal_pid_anti_windup_init(&pid, &config, 1.0f);
    
    /* Execute with large negative error */
    cal_real_t setpoint = 0.0f;
    cal_real_t feedback = 100.0f;
    cal_error_t result = cal_pid_anti_windup_execute(&pid, setpoint, feedback, &output);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    /* Output should be saturated at min */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -5.0f, output);
    
    /* Integral should be adjusted by anti-windup mechanism */
    TEST_ASSERT_TRUE(pid.integral > -100.0f);
}

/**
 * @brief Test anti-windup recovery after saturation
 */
void test_anti_windup_recovery(void) {
    cal_real_t output = 0.0f;
    
    /* Reset config */
    config.kp = 1.0f;
    config.ki = 0.5f;
    config.kd = 0.1f;
    config.integral_max = 10.0f;
    config.integral_min = -10.0f;
    config.output_max = 10.0f;
    config.output_min = -10.0f;
    
    /* Initialize controller */
    cal_pid_anti_windup_init(&pid, &config, 2.0f);
    
    /* First, saturate the controller */
    for (int i = 0; i < 5; i++) {
        cal_pid_anti_windup_execute(&pid, 100.0f, 0.0f, &output);
    }
    
    /* Output should be saturated */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.0f, output);
    
    /* Now reduce error significantly to allow recovery */
    for (int i = 0; i < 10; i++) {
        cal_pid_anti_windup_execute(&pid, 1.0f, 0.0f, &output);
    }
    
    /* Output should no longer be saturated at the maximum */
    /* With small error, output should be much less than 10.0 */
    TEST_ASSERT_TRUE(output < 9.0f);
}

/* Main test runner */
int main(void) {
    UnityBegin("test_pid_anti_windup.c");
    
    RUN_TEST(test_anti_windup_init_valid_params);
    RUN_TEST(test_anti_windup_init_default_kb);
    RUN_TEST(test_anti_windup_init_null_pointer);
    RUN_TEST(test_anti_windup_init_invalid_limits);
    RUN_TEST(test_anti_windup_execute_no_saturation);
    RUN_TEST(test_anti_windup_execute_with_saturation);
    RUN_TEST(test_anti_windup_prevents_windup);
    RUN_TEST(test_anti_windup_execute_null_pointer);
    RUN_TEST(test_anti_windup_negative_saturation);
    RUN_TEST(test_anti_windup_recovery);
    
    return UnityEnd();
}
