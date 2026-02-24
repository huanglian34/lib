/**
 * @file test_first_order_lpf.c
 * @brief Unit tests for first-order low-pass filter
 */

#include "unity.h"
#include "cal_first_order_lpf.h"
#include "cal_config.h"
#include <math.h>

void setUp(void) {
    // Set up test fixtures
}

void tearDown(void) {
    // Clean up after tests
}

/**
 * @brief Test filter initialization with valid parameters
 */
void test_first_order_lpf_init_valid(void) {
    cal_first_order_lpf_t lpf;
    cal_first_order_lpf_config_t config = {
        .cutoff_freq = (cal_real_t)10.0,   // 10 Hz cutoff
        .sample_freq = (cal_real_t)1000.0  // 1 kHz sampling
    };
    
    cal_error_t result = cal_first_order_lpf_init(&lpf, &config);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_TRUE(lpf.initialized);
    TEST_ASSERT_TRUE(lpf.alpha > 0.0f);
    TEST_ASSERT_TRUE(lpf.alpha < 1.0f);
}

/**
 * @brief Test filter initialization with null pointer
 */
void test_first_order_lpf_init_null_pointer(void) {
    cal_first_order_lpf_t lpf;
    cal_first_order_lpf_config_t config = {
        .cutoff_freq = (cal_real_t)10.0,
        .sample_freq = (cal_real_t)1000.0
    };
    
    // Test null filter pointer
    cal_error_t result = cal_first_order_lpf_init(NULL, &config);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    // Test null config pointer
    result = cal_first_order_lpf_init(&lpf, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief Test filter initialization with invalid cutoff frequency
 */
void test_first_order_lpf_init_invalid_cutoff(void) {
    cal_first_order_lpf_t lpf;
    cal_first_order_lpf_config_t config = {
        .cutoff_freq = (cal_real_t)0.0,    // Invalid: zero cutoff
        .sample_freq = (cal_real_t)1000.0
    };
    
    cal_error_t result = cal_first_order_lpf_init(&lpf, &config);
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
    
    // Test negative cutoff
    config.cutoff_freq = (cal_real_t)-10.0;
    result = cal_first_order_lpf_init(&lpf, &config);
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
}

/**
 * @brief Test filter initialization with Nyquist violation
 */
void test_first_order_lpf_init_nyquist_violation(void) {
    cal_first_order_lpf_t lpf;
    cal_first_order_lpf_config_t config = {
        .cutoff_freq = (cal_real_t)600.0,  // Greater than Nyquist (500 Hz)
        .sample_freq = (cal_real_t)1000.0
    };
    
    cal_error_t result = cal_first_order_lpf_init(&lpf, &config);
    TEST_ASSERT_EQUAL(CAL_ERROR_OUT_OF_RANGE, result);
}

/**
 * @brief Test filter execution with constant input
 */
void test_first_order_lpf_execute_constant_input(void) {
    cal_first_order_lpf_t lpf;
    cal_first_order_lpf_config_t config = {
        .cutoff_freq = (cal_real_t)10.0,
        .sample_freq = (cal_real_t)1000.0
    };
    
    cal_first_order_lpf_init(&lpf, &config);
    
    cal_real_t input = (cal_real_t)5.0;
    cal_real_t output;
    
    // Apply constant input multiple times
    for (int i = 0; i < 200; i++) {
        cal_error_t result = cal_first_order_lpf_execute(&lpf, input, &output);
        TEST_ASSERT_EQUAL(CAL_OK, result);
    }
    
    // After many iterations, output should converge to input
    TEST_ASSERT_FLOAT_WITHIN(0.01f, input, output);
}

/**
 * @brief Test filter execution with null pointer
 */
void test_first_order_lpf_execute_null_pointer(void) {
    cal_first_order_lpf_t lpf;
    cal_first_order_lpf_config_t config = {
        .cutoff_freq = (cal_real_t)10.0,
        .sample_freq = (cal_real_t)1000.0
    };
    
    cal_first_order_lpf_init(&lpf, &config);
    
    cal_real_t input = (cal_real_t)5.0;
    cal_real_t output;
    
    // Test null filter pointer
    cal_error_t result = cal_first_order_lpf_execute(NULL, input, &output);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    // Test null output pointer
    result = cal_first_order_lpf_execute(&lpf, input, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief Test filter reset
 */
void test_first_order_lpf_reset(void) {
    cal_first_order_lpf_t lpf;
    cal_first_order_lpf_config_t config = {
        .cutoff_freq = (cal_real_t)10.0,
        .sample_freq = (cal_real_t)1000.0
    };
    
    cal_first_order_lpf_init(&lpf, &config);
    
    // Execute filter to build up state
    cal_real_t output;
    for (int i = 0; i < 10; i++) {
        cal_first_order_lpf_execute(&lpf, (cal_real_t)10.0, &output);
    }
    
    // Reset filter
    cal_error_t result = cal_first_order_lpf_reset(&lpf);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, lpf.prev_output);
}

/**
 * @brief Test filter with step input
 */
void test_first_order_lpf_step_response(void) {
    cal_first_order_lpf_t lpf;
    cal_first_order_lpf_config_t config = {
        .cutoff_freq = (cal_real_t)10.0,
        .sample_freq = (cal_real_t)1000.0
    };
    
    cal_first_order_lpf_init(&lpf, &config);
    
    cal_real_t output;
    cal_real_t prev_output = (cal_real_t)0.0;
    
    // Apply step input
    for (int i = 0; i < 50; i++) {
        cal_first_order_lpf_execute(&lpf, (cal_real_t)1.0, &output);
        
        // Output should be monotonically increasing
        TEST_ASSERT_TRUE(output >= prev_output);
        prev_output = output;
    }
    
    // Output should approach 1.0
    TEST_ASSERT_TRUE(output > 0.5f);
}

/**
 * @brief Test setting cutoff frequency
 */
void test_first_order_lpf_set_cutoff(void) {
    cal_first_order_lpf_t lpf;
    cal_first_order_lpf_config_t config = {
        .cutoff_freq = (cal_real_t)10.0,
        .sample_freq = (cal_real_t)1000.0
    };
    
    cal_first_order_lpf_init(&lpf, &config);
    cal_real_t alpha_original = lpf.alpha;
    
    // Change cutoff frequency
    cal_error_t result = cal_first_order_lpf_set_cutoff(&lpf, (cal_real_t)20.0, (cal_real_t)1000.0);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Alpha should have changed
    TEST_ASSERT_TRUE(lpf.alpha != alpha_original);
}

int main(void) {
    UnityBegin("test_first_order_lpf.c");
    
    RUN_TEST(test_first_order_lpf_init_valid);
    RUN_TEST(test_first_order_lpf_init_null_pointer);
    RUN_TEST(test_first_order_lpf_init_invalid_cutoff);
    RUN_TEST(test_first_order_lpf_init_nyquist_violation);
    RUN_TEST(test_first_order_lpf_execute_constant_input);
    RUN_TEST(test_first_order_lpf_execute_null_pointer);
    RUN_TEST(test_first_order_lpf_reset);
    RUN_TEST(test_first_order_lpf_step_response);
    RUN_TEST(test_first_order_lpf_set_cutoff);
    
    return UnityEnd();
}
