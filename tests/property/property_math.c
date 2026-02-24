/**
 * @file property_math.c
 * @brief Property-based tests for math functions
 * @author Control Algorithms Library
 * @date 2024
 * 
 * **Validates: Requirements 10.1.11**
 */

#include "unity.h"
#include "test_utils.h"
#include "cal_math.h"
#include <math.h>

#define PROPERTY_ITERATIONS 100
#define RELATIVE_ERROR_THRESHOLD 0.001f

void setUp(void) {
    test_random_init(89012);
}

void tearDown(void) {
}

/**
 * Property 10: Math Function Computation Accuracy
 * 
 * For any valid input x and math function f (sin, cos, sqrt, etc.),
 * our implementation f_impl(x) should have relative error less than
 * acceptable threshold (e.g., 0.1%) compared to standard library f_std(x).
 * 
 * **Validates: Requirements 10.1.11**
 */
void test_property_math_sin_accuracy(void) {
    for (int i = 0; i < PROPERTY_ITERATIONS; i++) {
        float x = test_random_float(-CAL_2PI, CAL_2PI);
        
        float result_impl = cal_sin(x);
        float result_std = sinf(x);
        
        float error = fabsf(result_impl - result_std);
        float relative_error = error / (fabsf(result_std) + 1e-10f);
        
        TEST_ASSERT_TRUE(relative_error < RELATIVE_ERROR_THRESHOLD);
    }
}

void test_property_math_cos_accuracy(void) {
    for (int i = 0; i < PROPERTY_ITERATIONS; i++) {
        float x = test_random_float(-CAL_2PI, CAL_2PI);
        
        float result_impl = cal_cos(x);
        float result_std = cosf(x);
        
        float error = fabsf(result_impl - result_std);
        float relative_error = error / (fabsf(result_std) + 1e-10f);
        
        TEST_ASSERT_TRUE(relative_error < RELATIVE_ERROR_THRESHOLD);
    }
}

void test_property_math_sqrt_accuracy(void) {
    for (int i = 0; i < PROPERTY_ITERATIONS; i++) {
        float x = test_random_float(0.0f, 10000.0f);
        
        float result_impl = cal_sqrt(x);
        float result_std = sqrtf(x);
        
        float error = fabsf(result_impl - result_std);
        float relative_error = error / (result_std + 1e-10f);
        
        TEST_ASSERT_TRUE(relative_error < RELATIVE_ERROR_THRESHOLD);
    }
}

void test_property_math_atan2_accuracy(void) {
    for (int i = 0; i < PROPERTY_ITERATIONS; i++) {
        float y = test_random_float(-100.0f, 100.0f);
        float x = test_random_float(-100.0f, 100.0f);
        
        if (fabsf(x) < 1e-6f && fabsf(y) < 1e-6f) continue;
        
        float result_impl = cal_atan2(y, x);
        float result_std = atan2f(y, x);
        
        float error = fabsf(result_impl - result_std);
        
        TEST_ASSERT_TRUE(error < 0.01f);
    }
}

int main(void) {
    UnityBegin(__FILE__);
    RUN_TEST(test_property_math_sin_accuracy);
    RUN_TEST(test_property_math_cos_accuracy);
    RUN_TEST(test_property_math_sqrt_accuracy);
    RUN_TEST(test_property_math_atan2_accuracy);
    return UnityEnd();
}
