/**
 * @file property_interpolation.c
 * @brief Property-based tests for interpolation algorithms
 * @author Control Algorithms Library
 * @date 2024
 * 
 * **Validates: Requirements 10.4.8**
 */

#include "unity.h"
#include "test_utils.h"
#include "cal_linear_interp.h"
#include "cal_cubic_spline.h"
#include <math.h>
#include <stdlib.h>

#define PROPERTY_ITERATIONS 50
#define INTERP_EPSILON 1e-5f

void setUp(void) {
    test_random_init(78901);
}

void tearDown(void) {
}

/**
 * Property 9: Interpolation Algorithm Data Point Preservation
 * 
 * For any set of data points {(x₁, y₁), (x₂, y₂), ..., (xₙ, yₙ)} and
 * interpolation algorithm, interpolating at any known data point xᵢ
 * should return the corresponding yᵢ (error < threshold ε).
 * 
 * **Validates: Requirements 10.4.8**
 */
void test_property_interpolation_data_point_preservation(void) {
    for (int iter = 0; iter < PROPERTY_ITERATIONS; iter++) {
        uint32_t num_points = 5 + (rand() % 10);
        
        float* x = (float*)malloc(num_points * sizeof(float));
        float* y = (float*)malloc(num_points * sizeof(float));
        
        // Generate sorted x values
        for (uint32_t i = 0; i < num_points; i++) {
            x[i] = (float)i * 10.0f;
            y[i] = test_random_float(-100.0f, 100.0f);
        }
        
        // Test interpolation at each data point
        for (uint32_t i = 0; i < num_points - 1; i++) {
            float result;
            // Use linear interpolation between adjacent points
            cal_error_t err = cal_linear_interp_1d(x[i], y[i], x[i+1], y[i+1], x[i], &result);
            TEST_ASSERT_EQUAL(CAL_OK, err);
            TEST_ASSERT_FLOAT_WITHIN(INTERP_EPSILON, y[i], result);
            
            // Also test at the second point
            err = cal_linear_interp_1d(x[i], y[i], x[i+1], y[i+1], x[i+1], &result);
            TEST_ASSERT_EQUAL(CAL_OK, err);
            TEST_ASSERT_FLOAT_WITHIN(INTERP_EPSILON, y[i+1], result);
        }
        
        free(x);
        free(y);
    }
}

/**
 * Test cubic spline interpolation data point preservation
 */
void test_property_cubic_spline_data_point_preservation(void) {
    for (int iter = 0; iter < PROPERTY_ITERATIONS; iter++) {
        uint32_t num_points = 5 + (rand() % 10);
        
        float* x = (float*)malloc(num_points * sizeof(float));
        float* y = (float*)malloc(num_points * sizeof(float));
        
        // Generate sorted x values
        for (uint32_t i = 0; i < num_points; i++) {
            x[i] = (float)i * 10.0f;
            y[i] = test_random_float(-100.0f, 100.0f);
        }
        
        // Allocate spline structure
        cal_cubic_spline_t spline;
        spline.n = num_points;
        spline.a = (float*)malloc(num_points * sizeof(float));
        spline.b = (float*)malloc((num_points - 1) * sizeof(float));
        spline.c = (float*)malloc(num_points * sizeof(float));
        spline.d = (float*)malloc((num_points - 1) * sizeof(float));
        spline.x = (float*)malloc(num_points * sizeof(float));
        
        // Initialize spline
        cal_error_t err = cal_cubic_spline_init(&spline, x, y, num_points);
        TEST_ASSERT_EQUAL(CAL_OK, err);
        
        // Test interpolation at each data point
        for (uint32_t i = 0; i < num_points; i++) {
            float result;
            err = cal_cubic_spline_eval(&spline, x[i], &result);
            TEST_ASSERT_EQUAL(CAL_OK, err);
            TEST_ASSERT_FLOAT_WITHIN(INTERP_EPSILON, y[i], result);
        }
        
        // Free memory
        cal_cubic_spline_free(&spline);
        free(x);
        free(y);
    }
}

int main(void) {
    UnityBegin(__FILE__);
    RUN_TEST(test_property_interpolation_data_point_preservation);
    RUN_TEST(test_property_cubic_spline_data_point_preservation);
    return UnityEnd();
}
