/**
 * @file test_pid_incremental.c
 * @brief Unit tests for incremental PID controller
 */

#include "unity.h"
#include "cal_pid.h"
#include "cal_error.h"
#include <math.h>

void setUp(void) {
    /* This is run before each test */
}

void tearDown(void) {
    /* This is run after each test */
}

/**
 * @brief Test incremental PID initialization
 */
void test_pid_incremental_init_success(void) {
    cal_pid_t pid;
    cal_pid_config_t config = {
        .kp = 1.0f,
        .ki = 0.1f,
        .kd = 0.01f,
        .integral_max = 100.0f,
        .integral_min = -100.0f,
        .output_max = 50.0f,
        .output_min = -50.0f
    };
    
    cal_error_t result = cal_pid_incremental_init(&pid, &config);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, pid.kp);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.1f, pid.ki);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.01f, pid.kd);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, pid.prev_error);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, pid.prev_prev_error);
}

/**
 * @brief Test incremental PID with null pointer
 */
void test_pid_incremental_init_null_pointer(void) {
    cal_pid_config_t config = {
        .kp = 1.0f,
        .ki = 0.1f,
        .kd = 0.01f,
        .integral_max = 100.0f,
        .integral_min = -100.0f,
        .output_max = 50.0f,
        .output_min = -50.0f
    };
    
    cal_error_t result = cal_pid_incremental_init(NULL, &config);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief Test incremental PID execution with zero error
 */
void test_pid_incremental_execute_zero_error(void) {
    cal_pid_t pid;
    cal_pid_config_t config = {
        .kp = 1.0f,
        .ki = 0.1f,
        .kd = 0.01f,
        .integral_max = 100.0f,
        .integral_min = -100.0f,
        .output_max = 50.0f,
        .output_min = -50.0f
    };
    
    cal_pid_incremental_init(&pid, &config);
    
    cal_real_t output_increment;
    cal_error_t result = cal_pid_incremental_execute(&pid, 10.0f, 10.0f, &output_increment);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    /* With zero error, output increment should be zero */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, output_increment);
}

/**
 * @brief Test incremental PID execution with constant error
 */
void test_pid_incremental_execute_constant_error(void) {
    cal_pid_t pid;
    cal_pid_config_t config = {
        .kp = 1.0f,
        .ki = 0.1f,
        .kd = 0.01f,
        .integral_max = 100.0f,
        .integral_min = -100.0f,
        .output_max = 50.0f,
        .output_min = -50.0f
    };
    
    cal_pid_incremental_init(&pid, &config);
    
    cal_real_t output_increment;
    
    /* First call with error = 5.0 */
    cal_pid_incremental_execute(&pid, 15.0f, 10.0f, &output_increment);
    /* First increment: Kp*(5-0) + Ki*5 + Kd*(5-0+0) = 1*5 + 0.1*5 + 0.01*5 = 5.55 */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.55f, output_increment);
    
    /* Second call with same error = 5.0 */
    cal_pid_incremental_execute(&pid, 15.0f, 10.0f, &output_increment);
    /* Second increment: Kp*(5-5) + Ki*5 + Kd*(5-10+0) = 0 + 0.5 + 0.01*(-5) = 0.45 */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.45f, output_increment);
}

/**
 * @brief Test incremental PID execution with changing error
 */
void test_pid_incremental_execute_changing_error(void) {
    cal_pid_t pid;
    cal_pid_config_t config = {
        .kp = 1.0f,
        .ki = 0.1f,
        .kd = 0.01f,
        .integral_max = 100.0f,
        .integral_min = -100.0f,
        .output_max = 50.0f,
        .output_min = -50.0f
    };
    
    cal_pid_incremental_init(&pid, &config);
    
    cal_real_t output_increment;
    
    /* First call: error = 10.0 */
    cal_pid_incremental_execute(&pid, 20.0f, 10.0f, &output_increment);
    
    /* Second call: error = 5.0 */
    cal_pid_incremental_execute(&pid, 15.0f, 10.0f, &output_increment);
    /* Increment: Kp*(5-10) + Ki*5 + Kd*(5-20+0) = -5 + 0.5 + 0.01*(-15) = -4.65 */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -4.65f, output_increment);
    
    /* Third call: error = 2.0 */
    cal_pid_incremental_execute(&pid, 12.0f, 10.0f, &output_increment);
    /* Increment: Kp*(2-5) + Ki*2 + Kd*(2-10+10) = -3 + 0.2 + 0.01*2 = -2.78 */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -2.78f, output_increment);
}

/**
 * @brief Test incremental PID output limiting
 */
void test_pid_incremental_execute_output_limiting(void) {
    cal_pid_t pid;
    cal_pid_config_t config = {
        .kp = 10.0f,
        .ki = 1.0f,
        .kd = 0.1f,
        .integral_max = 100.0f,
        .integral_min = -100.0f,
        .output_max = 5.0f,
        .output_min = -5.0f
    };
    
    cal_pid_incremental_init(&pid, &config);
    
    cal_real_t output_increment;
    
    /* Large error should be limited */
    cal_error_t result = cal_pid_incremental_execute(&pid, 100.0f, 0.0f, &output_increment);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_TRUE(output_increment <= 5.0f);
    TEST_ASSERT_TRUE(output_increment >= -5.0f);
}

/**
 * @brief Test incremental PID with null output pointer
 */
void test_pid_incremental_execute_null_output(void) {
    cal_pid_t pid;
    cal_pid_config_t config = {
        .kp = 1.0f,
        .ki = 0.1f,
        .kd = 0.01f,
        .integral_max = 100.0f,
        .integral_min = -100.0f,
        .output_max = 50.0f,
        .output_min = -50.0f
    };
    
    cal_pid_incremental_init(&pid, &config);
    
    cal_error_t result = cal_pid_incremental_execute(&pid, 10.0f, 5.0f, NULL);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

int main(void) {
    UnityBegin("test_pid_incremental.c");
    
    RUN_TEST(test_pid_incremental_init_success);
    RUN_TEST(test_pid_incremental_init_null_pointer);
    RUN_TEST(test_pid_incremental_execute_zero_error);
    RUN_TEST(test_pid_incremental_execute_constant_error);
    RUN_TEST(test_pid_incremental_execute_changing_error);
    RUN_TEST(test_pid_incremental_execute_output_limiting);
    RUN_TEST(test_pid_incremental_execute_null_output);
    
    return UnityEnd();
}
