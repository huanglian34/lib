/**
 * @file test_pid_integral_separation.c
 * @brief Unit tests for integral separation PID controller
 */

#include "unity.h"
#include "cal_pid.h"
#include "cal_error.h"
#include <math.h>
#include <stdio.h>

/* Test fixture */
static cal_pid_t pid;
static cal_pid_config_t config;
static int setUp_call_count = 0;

/* Helper function to initialize config (since setUp is not being called by Unity) */
static void init_config(void) {
    config.kp = 1.0f;
    config.ki = 0.5f;
    config.kd = 0.1f;
    config.integral_max = 100.0f;
    config.integral_min = -100.0f;
    config.output_max = 50.0f;
    config.output_min = -50.0f;
}

void setUp(void) {
    setUp_call_count++;
    init_config();
    printf("DEBUG setUp called: count=%d, config.kp=%f\n", setUp_call_count, config.kp);
}

void tearDown(void) {
    /* Clean up after each test */
}

/**
 * @brief Test initialization with valid parameters
 */
void test_integral_separation_init_valid(void) {
    cal_real_t separation_threshold = 10.0f;
    cal_error_t result = cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.kp, pid.kp);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.ki, pid.ki);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.kd, pid.kd);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, pid.integral);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, pid.prev_error);
}

/**
 * @brief Test initialization with null pointer
 */
void test_integral_separation_init_null_pointer(void) {
    cal_real_t separation_threshold = 10.0f;
    
    cal_error_t result1 = cal_pid_integral_separation_init(NULL, &config, separation_threshold);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result1);
    
    cal_error_t result2 = cal_pid_integral_separation_init(&pid, NULL, separation_threshold);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result2);
}

/**
 * @brief Test initialization with negative threshold
 */
void test_integral_separation_init_negative_threshold(void) {
    cal_real_t separation_threshold = -5.0f;
    cal_error_t result = cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
}

/**
 * @brief Test initialization with invalid limit ranges
 */
void test_integral_separation_init_invalid_limits(void) {
    cal_real_t separation_threshold = 10.0f;
    
    /* Test invalid integral limits */
    config.integral_min = 100.0f;
    config.integral_max = -100.0f;
    cal_error_t result1 = cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result1);
    
    /* Reset integral limits */
    config.integral_min = -100.0f;
    config.integral_max = 100.0f;
    
    /* Test invalid output limits */
    config.output_min = 50.0f;
    config.output_max = -50.0f;
    cal_error_t result2 = cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result2);
}

/**
 * @brief Test execution with large error (integral disabled)
 */
void test_integral_separation_execute_large_error(void) {
    init_config();  /* Workaround: manually call config initialization */
    
    cal_real_t separation_threshold = 10.0f;
    cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    
    /* Large error: 20.0 > threshold (10.0) */
    cal_real_t setpoint = 20.0f;
    cal_real_t feedback = 0.0f;
    cal_real_t output;
    
    cal_error_t result = cal_pid_integral_separation_execute(&pid, setpoint, feedback, &output);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    /* With large error, integral should not accumulate */
    /* Output should be: Kp * error + Kd * (error - prev_error) */
    /* = 1.0 * 20.0 + 0.1 * (20.0 - 0.0) = 20.0 + 2.0 = 22.0 */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 22.0f, output);
    
    /* Integral should remain zero */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, pid.integral);
}

/**
 * @brief Test execution with small error (integral enabled)
 */
void test_integral_separation_execute_small_error(void) {
    init_config();  /* Workaround: manually call config initialization */
    
    cal_real_t separation_threshold = 10.0f;
    cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    
    /* Small error: 5.0 < threshold (10.0) */
    cal_real_t setpoint = 5.0f;
    cal_real_t feedback = 0.0f;
    cal_real_t output;
    
    cal_error_t result = cal_pid_integral_separation_execute(&pid, setpoint, feedback, &output);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    /* With small error, integral should accumulate */
    /* Output should be: Kp * error + Ki * integral + Kd * (error - prev_error) */
    /* = 1.0 * 5.0 + 0.5 * 5.0 + 0.1 * (5.0 - 0.0) = 5.0 + 2.5 + 0.5 = 8.0 */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.0f, output);
    
    /* Integral should have accumulated the error */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, pid.integral);
}

/**
 * @brief Test execution with error at threshold boundary
 */
void test_integral_separation_execute_at_threshold(void) {
    init_config();  /* Workaround: manually call config initialization */
    
    cal_real_t separation_threshold = 10.0f;
    cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    
    /* Error exactly at threshold: 10.0 == threshold (10.0) */
    cal_real_t setpoint = 10.0f;
    cal_real_t feedback = 0.0f;
    cal_real_t output;
    
    cal_error_t result = cal_pid_integral_separation_execute(&pid, setpoint, feedback, &output);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    /* At threshold, integral should be enabled */
    /* Output should be: Kp * error + Ki * integral + Kd * (error - prev_error) */
    /* = 1.0 * 10.0 + 0.5 * 10.0 + 0.1 * (10.0 - 0.0) = 10.0 + 5.0 + 1.0 = 16.0 */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 16.0f, output);
    
    /* Integral should have accumulated */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.0f, pid.integral);
}

/**
 * @brief Test transition from large to small error
 */
void test_integral_separation_transition_large_to_small(void) {
    init_config();  /* Workaround: manually call config initialization */
    
    cal_real_t separation_threshold = 10.0f;
    cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    
    cal_real_t output;
    
    /* First iteration: large error (20.0) */
    cal_pid_integral_separation_execute(&pid, 20.0f, 0.0f, &output);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, pid.integral);  /* Integral should not accumulate */
    
    /* Second iteration: small error (5.0) */
    cal_pid_integral_separation_execute(&pid, 5.0f, 0.0f, &output);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, pid.integral);  /* Integral should now accumulate */
    
    /* Third iteration: small error (5.0) again */
    cal_pid_integral_separation_execute(&pid, 5.0f, 0.0f, &output);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.0f, pid.integral);  /* Integral continues to accumulate */
}

/**
 * @brief Test integral clamping with small errors
 */
void test_integral_separation_integral_clamping(void) {
    init_config();  /* Workaround: manually call config initialization */
    
    cal_real_t separation_threshold = 10.0f;
    cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    
    cal_real_t output;
    
    /* Accumulate integral beyond max limit */
    for (int i = 0; i < 25; i++) {
        cal_pid_integral_separation_execute(&pid, 5.0f, 0.0f, &output);
    }
    
    /* Integral should be clamped to max */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.integral_max, pid.integral);
}

/**
 * @brief Test output clamping
 */
void test_integral_separation_output_clamping(void) {
    init_config();  /* Workaround: manually call config initialization */
    
    cal_real_t separation_threshold = 100.0f;  /* High threshold to enable integral */
    cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    
    cal_real_t output;
    
    /* Large setpoint to exceed output limits */
    cal_error_t result = cal_pid_integral_separation_execute(&pid, 100.0f, 0.0f, &output);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.output_max, output);
}

/**
 * @brief Test execution with null pointer
 */
void test_integral_separation_execute_null_pointer(void) {
    cal_real_t separation_threshold = 10.0f;
    cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    
    cal_real_t output;
    
    cal_error_t result1 = cal_pid_integral_separation_execute(NULL, 10.0f, 0.0f, &output);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result1);
    
    cal_error_t result2 = cal_pid_integral_separation_execute(&pid, 10.0f, 0.0f, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result2);
}

/**
 * @brief Test with negative errors
 */
void test_integral_separation_negative_errors(void) {
    init_config();  /* Workaround: manually call config initialization */
    
    cal_real_t separation_threshold = 10.0f;
    cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    
    cal_real_t output;
    
    /* Small negative error: |-5.0| < threshold */
    cal_pid_integral_separation_execute(&pid, 0.0f, 5.0f, &output);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -5.0f, pid.integral);  /* Integral should accumulate */
    
    /* Large negative error: |-20.0| > threshold */
    cal_pid_integral_separation_execute(&pid, 0.0f, 20.0f, &output);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -5.0f, pid.integral);  /* Integral should not change */
}

/**
 * @brief Main test runner
 */
int main(void) {
    UnityBegin("test_pid_integral_separation.c");
    
    RUN_TEST(test_integral_separation_init_valid);
    RUN_TEST(test_integral_separation_init_null_pointer);
    RUN_TEST(test_integral_separation_init_negative_threshold);
    RUN_TEST(test_integral_separation_init_invalid_limits);
    RUN_TEST(test_integral_separation_execute_large_error);
    RUN_TEST(test_integral_separation_execute_small_error);
    RUN_TEST(test_integral_separation_execute_at_threshold);
    RUN_TEST(test_integral_separation_transition_large_to_small);
    RUN_TEST(test_integral_separation_integral_clamping);
    RUN_TEST(test_integral_separation_output_clamping);
    RUN_TEST(test_integral_separation_execute_null_pointer);
    RUN_TEST(test_integral_separation_negative_errors);
    
    return UnityEnd();
}
