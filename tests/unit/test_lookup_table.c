/**
 * @file test_lookup_table.c
 * @brief Unit tests for lookup table trigonometric functions
 */

#include "unity.h"
#include "cal_lookup_table.h"
#include "cal_config.h"
#include <math.h>

void setUp(void) {
    /* Initialize lookup table before each test */
    cal_lookup_table_init();
}

void tearDown(void) {
    /* Nothing to clean up */
}

/* Test initialization */
void test_lookup_table_init(void) {
    cal_error_t result = cal_lookup_table_init();
    TEST_ASSERT_EQUAL(CAL_OK, result);
}

/* Test sine lookup at known angles */
void test_sin_lut_known_angles(void) {
    const cal_real_t epsilon = 0.01;  /* 1% error tolerance for lookup table */
    
    /* Test 0 degrees */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 0.0, cal_sin_lut(0.0));
    
    /* Test 30 degrees (π/6) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 0.5, cal_sin_lut(CAL_PI / 6.0));
    
    /* Test 45 degrees (π/4) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, CAL_1_SQRT2, cal_sin_lut(CAL_PI_4));
    
    /* Test 60 degrees (π/3) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, CAL_SQRT3_2, cal_sin_lut(CAL_PI / 3.0));
    
    /* Test 90 degrees (π/2) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 1.0, cal_sin_lut(CAL_PI_2));
    
    /* Test 180 degrees (π) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 0.0, cal_sin_lut(CAL_PI));
    
    /* Test 270 degrees (3π/2) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, -1.0, cal_sin_lut(3.0 * CAL_PI_2));
    
    /* Test 360 degrees (2π) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 0.0, cal_sin_lut(CAL_2PI));
}

/* Test cosine lookup at known angles */
void test_cos_lut_known_angles(void) {
    const cal_real_t epsilon = 0.01;  /* 1% error tolerance for lookup table */
    
    /* Test 0 degrees */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 1.0, cal_cos_lut(0.0));
    
    /* Test 30 degrees (π/6) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, CAL_SQRT3_2, cal_cos_lut(CAL_PI / 6.0));
    
    /* Test 45 degrees (π/4) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, CAL_1_SQRT2, cal_cos_lut(CAL_PI_4));
    
    /* Test 60 degrees (π/3) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 0.5, cal_cos_lut(CAL_PI / 3.0));
    
    /* Test 90 degrees (π/2) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 0.0, cal_cos_lut(CAL_PI_2));
    
    /* Test 180 degrees (π) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, -1.0, cal_cos_lut(CAL_PI));
    
    /* Test 270 degrees (3π/2) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 0.0, cal_cos_lut(3.0 * CAL_PI_2));
    
    /* Test 360 degrees (2π) */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 1.0, cal_cos_lut(CAL_2PI));
}

/* Test angle normalization (negative angles) */
void test_sin_lut_negative_angles(void) {
    const cal_real_t epsilon = 0.01;
    
    /* sin(-π/6) = -0.5 */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, -0.5, cal_sin_lut(-CAL_PI / 6.0));
    
    /* sin(-π/2) = -1.0 */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, -1.0, cal_sin_lut(-CAL_PI_2));
}

/* Test angle normalization (angles > 2π) */
void test_sin_lut_large_angles(void) {
    const cal_real_t epsilon = 0.01;
    
    /* sin(2π + π/6) = sin(π/6) = 0.5 */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 0.5, cal_sin_lut(CAL_2PI + CAL_PI / 6.0));
    
    /* sin(4π + π/2) = sin(π/2) = 1.0 */
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 1.0, cal_sin_lut(4.0 * CAL_PI + CAL_PI_2));
}

/* Test sincos function */
void test_sincos_lut(void) {
    const cal_real_t epsilon = 0.01;
    cal_real_t sin_val, cos_val;
    
    /* Test at 45 degrees */
    cal_error_t result = cal_sincos_lut(CAL_PI_4, &sin_val, &cos_val);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(epsilon, CAL_1_SQRT2, sin_val);
    TEST_ASSERT_FLOAT_WITHIN(epsilon, CAL_1_SQRT2, cos_val);
    
    /* Test at 60 degrees */
    result = cal_sincos_lut(CAL_PI / 3.0, &sin_val, &cos_val);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(epsilon, CAL_SQRT3_2, sin_val);
    TEST_ASSERT_FLOAT_WITHIN(epsilon, 0.5, cos_val);
}

/* Test sincos null pointer handling */
void test_sincos_lut_null_pointers(void) {
    cal_real_t sin_val, cos_val;
    
    /* Test null sin pointer */
    cal_error_t result = cal_sincos_lut(0.0, NULL, &cos_val);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    /* Test null cos pointer */
    result = cal_sincos_lut(0.0, &sin_val, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    /* Test both null */
    result = cal_sincos_lut(0.0, NULL, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/* Test accuracy compared to standard library */
void test_sin_lut_accuracy(void) {
    const cal_real_t max_error = 0.005;  /* 0.5% maximum error */
    const int num_tests = 100;
    
    for (int i = 0; i < num_tests; i++) {
        cal_real_t angle = (cal_real_t)i * CAL_2PI / (cal_real_t)num_tests;
        cal_real_t lut_result = cal_sin_lut(angle);
        cal_real_t std_result = sin(angle);
        
        TEST_ASSERT_FLOAT_WITHIN(max_error, std_result, lut_result);
    }
}

/* Test cosine accuracy compared to standard library */
void test_cos_lut_accuracy(void) {
    const cal_real_t max_error = 0.005;  /* 0.5% maximum error */
    const int num_tests = 100;
    
    for (int i = 0; i < num_tests; i++) {
        cal_real_t angle = (cal_real_t)i * CAL_2PI / (cal_real_t)num_tests;
        cal_real_t lut_result = cal_cos_lut(angle);
        cal_real_t std_result = cos(angle);
        
        TEST_ASSERT_FLOAT_WITHIN(max_error, std_result, lut_result);
    }
}

int main(void) {
    UnityBegin("test_lookup_table.c");
    
    RUN_TEST(test_lookup_table_init);
    RUN_TEST(test_sin_lut_known_angles);
    RUN_TEST(test_cos_lut_known_angles);
    RUN_TEST(test_sin_lut_negative_angles);
    RUN_TEST(test_sin_lut_large_angles);
    RUN_TEST(test_sincos_lut);
    RUN_TEST(test_sincos_lut_null_pointers);
    RUN_TEST(test_sin_lut_accuracy);
    RUN_TEST(test_cos_lut_accuracy);
    
    return UnityEnd();
}
