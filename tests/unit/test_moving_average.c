/**
 * @file test_moving_average.c
 * @brief Unit tests for moving average filter
 * @author Control Algorithms Library
 * @date 2024
 */

#include "unity.h"
#include "cal_moving_average.h"
#include "test_utils.h"
#include <math.h>

static cal_moving_average_t ma_filter;

void setUp(void) {
    // This function is called before each test
}

void tearDown(void) {
    // Clean up after each test
    cal_moving_average_destroy(&ma_filter);
}

/**
 * @brief Test moving average filter initialization
 */
void test_moving_average_init_valid(void) {
    cal_moving_average_config_t config = {
        .window_size = 5
    };
    
    cal_error_t result = cal_moving_average_init(&ma_filter, &config);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_TRUE(ma_filter.initialized);
    TEST_ASSERT_EQUAL(5, ma_filter.window_size);
    TEST_ASSERT_EQUAL(0, ma_filter.count);
    TEST_ASSERT_EQUAL(0, ma_filter.index);
    TEST_ASSERT_NOT_NULL(ma_filter.buffer);
}

/**
 * @brief Test moving average filter with null pointer
 */
void test_moving_average_init_null_pointer(void) {
    cal_moving_average_config_t config = {
        .window_size = 5
    };
    
    cal_error_t result = cal_moving_average_init(NULL, &config);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    result = cal_moving_average_init(&ma_filter, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief Test moving average filter with invalid window size
 */
void test_moving_average_init_invalid_window_size(void) {
    cal_moving_average_config_t config = {
        .window_size = 0
    };
    
    cal_error_t result = cal_moving_average_init(&ma_filter, &config);
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
}

/**
 * @brief Test moving average filter with constant input
 */
void test_moving_average_constant_input(void) {
    cal_moving_average_config_t config = {
        .window_size = 5
    };
    
    cal_error_t result = cal_moving_average_init(&ma_filter, &config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    cal_real_t output;
    const cal_real_t constant_value = 10.0;
    
    // Feed constant values
    for (int i = 0; i < 10; i++) {
        result = cal_moving_average_execute(&ma_filter, constant_value, &output);
        TEST_ASSERT_EQUAL(CAL_OK, result);
    }
    
    // After enough samples, output should equal the constant input
    TEST_ASSERT_FLOAT_WITHIN(0.001, constant_value, output);
}

/**
 * @brief Test moving average filter with known sequence
 */
void test_moving_average_known_sequence(void) {
    cal_moving_average_config_t config = {
        .window_size = 3
    };
    
    cal_error_t result = cal_moving_average_init(&ma_filter, &config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    cal_real_t output;
    
    // Input: 1, 2, 3, 4, 5
    // Expected outputs:
    // After 1: (1)/1 = 1.0
    // After 2: (1+2)/2 = 1.5
    // After 3: (1+2+3)/3 = 2.0
    // After 4: (2+3+4)/3 = 3.0
    // After 5: (3+4+5)/3 = 4.0
    
    result = cal_moving_average_execute(&ma_filter, 1.0, &output);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, output);
    
    result = cal_moving_average_execute(&ma_filter, 2.0, &output);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.5, output);
    
    result = cal_moving_average_execute(&ma_filter, 3.0, &output);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 2.0, output);
    
    result = cal_moving_average_execute(&ma_filter, 4.0, &output);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 3.0, output);
    
    result = cal_moving_average_execute(&ma_filter, 5.0, &output);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 4.0, output);
}

/**
 * @brief Test moving average filter reset
 */
void test_moving_average_reset(void) {
    cal_moving_average_config_t config = {
        .window_size = 5
    };
    
    cal_error_t result = cal_moving_average_init(&ma_filter, &config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    cal_real_t output;
    
    // Feed some values
    for (int i = 0; i < 5; i++) {
        cal_moving_average_execute(&ma_filter, 10.0, &output);
    }
    
    // Reset the filter
    result = cal_moving_average_reset(&ma_filter);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_EQUAL(0, ma_filter.count);
    TEST_ASSERT_EQUAL(0, ma_filter.index);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, ma_filter.sum);
    
    // After reset, first output should be the first input
    result = cal_moving_average_execute(&ma_filter, 5.0, &output);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 5.0, output);
}

/**
 * @brief Test moving average filter with window size 1
 */
void test_moving_average_window_size_one(void) {
    cal_moving_average_config_t config = {
        .window_size = 1
    };
    
    cal_error_t result = cal_moving_average_init(&ma_filter, &config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    cal_real_t output;
    
    // With window size 1, output should equal input
    result = cal_moving_average_execute(&ma_filter, (cal_real_t)3.5, &output);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 3.5, output);
    
    result = cal_moving_average_execute(&ma_filter, (cal_real_t)7.2, &output);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 7.2, output);
}

/**
 * @brief Test moving average execute with null pointer
 */
void test_moving_average_execute_null_pointer(void) {
    cal_moving_average_config_t config = {
        .window_size = 5
    };
    
    cal_moving_average_init(&ma_filter, &config);
    
    cal_real_t output;
    cal_error_t result = cal_moving_average_execute(NULL, 1.0, &output);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    result = cal_moving_average_execute(&ma_filter, 1.0, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief Test circular buffer wrapping
 */
void test_moving_average_circular_buffer_wrap(void) {
    cal_moving_average_config_t config = {
        .window_size = 3
    };
    
    cal_error_t result = cal_moving_average_init(&ma_filter, &config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    cal_real_t output;
    
    // Fill buffer: 1, 2, 3
    cal_moving_average_execute(&ma_filter, 1.0, &output);
    cal_moving_average_execute(&ma_filter, 2.0, &output);
    cal_moving_average_execute(&ma_filter, 3.0, &output);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 2.0, output);  // (1+2+3)/3 = 2.0
    
    // Add 4, buffer becomes: 4, 2, 3 (wraps to index 0)
    cal_moving_average_execute(&ma_filter, 4.0, &output);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 3.0, output);  // (2+3+4)/3 = 3.0
    
    // Add 5, buffer becomes: 4, 5, 3
    cal_moving_average_execute(&ma_filter, 5.0, &output);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 4.0, output);  // (3+4+5)/3 = 4.0
    
    // Add 6, buffer becomes: 4, 5, 6
    cal_moving_average_execute(&ma_filter, 6.0, &output);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 5.0, output);  // (4+5+6)/3 = 5.0
}

int main(void) {
    UnityBegin("test_moving_average.c");
    
    RUN_TEST(test_moving_average_init_valid);
    RUN_TEST(test_moving_average_init_null_pointer);
    RUN_TEST(test_moving_average_init_invalid_window_size);
    RUN_TEST(test_moving_average_constant_input);
    RUN_TEST(test_moving_average_known_sequence);
    RUN_TEST(test_moving_average_reset);
    RUN_TEST(test_moving_average_window_size_one);
    RUN_TEST(test_moving_average_execute_null_pointer);
    RUN_TEST(test_moving_average_circular_buffer_wrap);
    
    return UnityEnd();
}
