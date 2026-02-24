/**
 * @file property_error_handling.c
 * @brief Property-based tests for error handling
 * @author Control Algorithms Library
 * @date 2024
 * 
 * **Validates: Requirements 12.1**
 */

#include "unity.h"
#include "test_utils.h"
#include "cal_clarke.h"
#include "cal_park.h"
#include "cal_pid.h"
#include "cal_matrix.h"
#include "cal_svpwm.h"
#include <math.h>
#include <stdlib.h>

#define PROPERTY_ITERATIONS 50

void setUp(void) {
    test_random_init(12340);
}

void tearDown(void) {
}

/**
 * Property 12: Error Handling Completeness
 * 
 * For any algorithm function, when inputting invalid parameters
 * (null pointers, out-of-range values, singular matrices, etc.),
 * the function should return an appropriate error code (not CAL_OK)
 * rather than crashing or producing undefined behavior.
 * 
 * **Validates: Requirements 12.1**
 */

void test_property_null_pointer_handling(void) {
    cal_abc_t abc = {1.0f, -0.5f, -0.5f};
    cal_alphabeta_t alphabeta;
    cal_dq_t dq;
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, clarke_transform(NULL, &alphabeta));
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, clarke_transform(&abc, NULL));
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, park_transform(NULL, 0.0f, &dq));
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, park_transform(&alphabeta, 0.0f, NULL));
    
    float output;
    cal_pid_t pid;
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, cal_pid_execute(NULL, 0.0f, 0.0f, &output));
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, cal_pid_execute(&pid, 0.0f, 0.0f, NULL));
}

void test_property_invalid_matrix_operations(void) {
    // Allocate matrices with mismatched dimensions
    cal_real_t* A_data = (cal_real_t*)malloc(3 * 3 * sizeof(cal_real_t));
    cal_real_t* B_data = (cal_real_t*)malloc(2 * 2 * sizeof(cal_real_t));
    cal_real_t* result_data = (cal_real_t*)malloc(3 * 2 * sizeof(cal_real_t));
    
    cal_matrix_t A = {A_data, 3, 3};
    cal_matrix_t B = {B_data, 2, 2};
    cal_matrix_t result = {result_data, 3, 2};
    
    // Try to multiply matrices with incompatible dimensions
    cal_error_t err = cal_matrix_multiply(&A, &B, &result);
    TEST_ASSERT_TRUE(err != CAL_OK);
    
    // Create singular matrix (all zeros)
    for (uint32_t i = 0; i < 9; i++) {
        A.data[i] = 0.0f;
    }
    
    cal_real_t* A_inv_data = (cal_real_t*)malloc(3 * 3 * sizeof(cal_real_t));
    cal_matrix_t A_inv = {A_inv_data, 3, 3};
    
    // Try to invert singular matrix
    err = cal_matrix_inverse_gauss(&A, &A_inv);
    TEST_ASSERT_TRUE(err != CAL_OK);
    
    free(A_data);
    free(B_data);
    free(result_data);
    free(A_inv_data);
}

void test_property_invalid_pid_config(void) {
    cal_pid_t pid;
    cal_pid_config_t config;
    
    // Invalid config: output_min > output_max
    config.kp = 1.0f;
    config.ki = 0.1f;
    config.kd = 0.0f;
    config.integral_max = 100.0f;
    config.integral_min = -100.0f;
    config.output_max = -100.0f;  // Invalid: max < min
    config.output_min = 100.0f;
    
    cal_error_t err = cal_pid_init(&pid, &config);
    TEST_ASSERT_TRUE(err != CAL_OK);
}

void test_property_svpwm_invalid_vdc(void) {
    cal_svpwm_config_t config;
    cal_svpwm_output_t output;
    cal_alphabeta_t voltage = {10.0f, 10.0f};
    
    // Invalid config: negative Vdc
    config.vdc = -100.0f;
    config.ts = 0.0001f;
    config.overmodulation = 1.0f;
    
    cal_error_t err = cal_svpwm_modulate(&voltage, &config, &output);
    TEST_ASSERT_TRUE(err != CAL_OK);
}

int main(void) {
    UnityBegin(__FILE__);
    RUN_TEST(test_property_null_pointer_handling);
    RUN_TEST(test_property_invalid_matrix_operations);
    RUN_TEST(test_property_invalid_pid_config);
    RUN_TEST(test_property_svpwm_invalid_vdc);
    return UnityEnd();
}
