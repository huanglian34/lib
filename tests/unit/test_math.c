/**
 * @file test_math.c
 * @brief Unit tests for basic math functions
 * @author Control Algorithms Library
 * @date 2024
 */

#include "unity.h"
#include "cal_math.h"
#include "test_utils.h"

void setUp(void) {
    /* Setup before each test */
}

void tearDown(void) {
    /* Cleanup after each test */
}

/* ========== Saturate Tests ========== */

void test_saturate_within_range(void) {
    cal_real_t result = cal_saturate(5.0, 0.0, 10.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 5.0, result);
}

void test_saturate_below_min(void) {
    cal_real_t result = cal_saturate(-5.0, 0.0, 10.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, result);
}

void test_saturate_above_max(void) {
    cal_real_t result = cal_saturate(15.0, 0.0, 10.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 10.0, result);
}

void test_saturate_at_min(void) {
    cal_real_t result = cal_saturate(0.0, 0.0, 10.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, result);
}

void test_saturate_at_max(void) {
    cal_real_t result = cal_saturate(10.0, 0.0, 10.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 10.0, result);
}

/* ========== Limit Tests ========== */

void test_limit_within_range(void) {
    cal_real_t result = cal_limit(5.0, 10.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 5.0, result);
}

void test_limit_positive_overflow(void) {
    cal_real_t result = cal_limit(15.0, 10.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 10.0, result);
}

void test_limit_negative_overflow(void) {
    cal_real_t result = cal_limit(-15.0, 10.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, -10.0, result);
}

/* ========== Sign Tests ========== */

void test_sign_positive(void) {
    cal_real_t result = cal_sign(5.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, result);
}

void test_sign_negative(void) {
    cal_real_t result = cal_sign(-5.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, -1.0, result);
}

void test_sign_zero(void) {
    cal_real_t result = cal_sign(0.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, result);
}

/* ========== Absolute Value Tests ========== */

void test_abs_positive(void) {
    cal_real_t result = cal_abs(5.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 5.0, result);
}

void test_abs_negative(void) {
    cal_real_t result = cal_abs(-5.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 5.0, result);
}

void test_abs_zero(void) {
    cal_real_t result = cal_abs(0.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, result);
}

/* ========== Safe Divide Tests ========== */

void test_safe_divide_normal(void) {
    cal_real_t result = cal_safe_divide(10.0, 2.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 5.0, result);
}

void test_safe_divide_by_zero(void) {
    cal_real_t result = cal_safe_divide(10.0, 0.0);
    TEST_ASSERT_TRUE(result > 0.0);  /* Should return large positive value */
}

void test_safe_divide_by_negative_zero(void) {
    cal_real_t result = cal_safe_divide(10.0, -1e-12);
    TEST_ASSERT_TRUE(result < 0.0);  /* Should return large negative value */
}

void test_safe_divide_by_small_value(void) {
    cal_real_t result = cal_safe_divide(10.0, 1e-8);
    /* Should either divide or return max value */
    TEST_ASSERT_TRUE(result > 0.0);
}

/* ========== Trigonometric Function Tests ========== */

void test_sin_zero(void) {
    cal_real_t result = cal_sin(0.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, result);
}

void test_sin_pi_2(void) {
    cal_real_t result = cal_sin(CAL_PI_2);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, result);
}

void test_sin_pi(void) {
    cal_real_t result = cal_sin(CAL_PI);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, result);
}

void test_sin_negative(void) {
    cal_real_t result = cal_sin(-CAL_PI_2);
    TEST_ASSERT_FLOAT_WITHIN(0.001, -1.0, result);
}

void test_cos_zero(void) {
    cal_real_t result = cal_cos(0.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, result);
}

void test_cos_pi_2(void) {
    cal_real_t result = cal_cos(CAL_PI_2);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, result);
}

void test_cos_pi(void) {
    cal_real_t result = cal_cos(CAL_PI);
    TEST_ASSERT_FLOAT_WITHIN(0.001, -1.0, result);
}

void test_tan_zero(void) {
    cal_real_t result = cal_tan(0.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, result);
}

void test_tan_pi_4(void) {
    cal_real_t result = cal_tan(CAL_PI_4);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, result);
}

void test_atan2_positive_x(void) {
    cal_real_t result = cal_atan2(0.0, 1.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, result);
}

void test_atan2_positive_y(void) {
    cal_real_t result = cal_atan2(1.0, 0.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, CAL_PI_2, result);
}

void test_atan2_negative_x(void) {
    cal_real_t result = cal_atan2(0.0, -1.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, CAL_PI, result);
}

void test_atan2_negative_y(void) {
    cal_real_t result = cal_atan2(-1.0, 0.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, -CAL_PI_2, result);
}

void test_atan2_quadrant_1(void) {
    cal_real_t result = cal_atan2(1.0, 1.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, CAL_PI_4, result);
}

/* ========== Square Root Function Tests ========== */

void test_sqrt_zero(void) {
    cal_real_t result = cal_sqrt(0.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, result);
}

void test_sqrt_one(void) {
    cal_real_t result = cal_sqrt(1.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, result);
}

void test_sqrt_four(void) {
    cal_real_t result = cal_sqrt(4.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 2.0, result);
}

void test_sqrt_nine(void) {
    cal_real_t result = cal_sqrt(9.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 3.0, result);
}

void test_sqrt_negative(void) {
    cal_real_t result = cal_sqrt(-1.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, result);  /* Should return 0 for negative */
}

void test_isqrt_one(void) {
    cal_real_t result = cal_isqrt(1.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, result);
}

void test_isqrt_four(void) {
    cal_real_t result = cal_isqrt(4.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.5, result);
}

void test_isqrt_nine(void) {
    cal_real_t result = cal_isqrt(9.0);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.333333, result);
}

void test_isqrt_zero(void) {
    cal_real_t result = cal_isqrt(0.0);
    TEST_ASSERT_TRUE(result > 1e30);  /* Should return large value */
}

void test_isqrt_negative(void) {
    cal_real_t result = cal_isqrt(-1.0);
    TEST_ASSERT_TRUE(result > 1e30);  /* Should return large value */
}

int main(void) {
    UnityBegin("test_math.c");
    
    /* Saturate tests */
    RUN_TEST(test_saturate_within_range);
    RUN_TEST(test_saturate_below_min);
    RUN_TEST(test_saturate_above_max);
    RUN_TEST(test_saturate_at_min);
    RUN_TEST(test_saturate_at_max);
    
    /* Limit tests */
    RUN_TEST(test_limit_within_range);
    RUN_TEST(test_limit_positive_overflow);
    RUN_TEST(test_limit_negative_overflow);
    
    /* Sign tests */
    RUN_TEST(test_sign_positive);
    RUN_TEST(test_sign_negative);
    RUN_TEST(test_sign_zero);
    
    /* Absolute value tests */
    RUN_TEST(test_abs_positive);
    RUN_TEST(test_abs_negative);
    RUN_TEST(test_abs_zero);
    
    /* Safe divide tests */
    RUN_TEST(test_safe_divide_normal);
    RUN_TEST(test_safe_divide_by_zero);
    RUN_TEST(test_safe_divide_by_negative_zero);
    RUN_TEST(test_safe_divide_by_small_value);
    
    /* Trigonometric function tests */
    RUN_TEST(test_sin_zero);
    RUN_TEST(test_sin_pi_2);
    RUN_TEST(test_sin_pi);
    RUN_TEST(test_sin_negative);
    RUN_TEST(test_cos_zero);
    RUN_TEST(test_cos_pi_2);
    RUN_TEST(test_cos_pi);
    RUN_TEST(test_tan_zero);
    RUN_TEST(test_tan_pi_4);
    RUN_TEST(test_atan2_positive_x);
    RUN_TEST(test_atan2_positive_y);
    RUN_TEST(test_atan2_negative_x);
    RUN_TEST(test_atan2_negative_y);
    RUN_TEST(test_atan2_quadrant_1);
    
    /* Square root function tests */
    RUN_TEST(test_sqrt_zero);
    RUN_TEST(test_sqrt_one);
    RUN_TEST(test_sqrt_four);
    RUN_TEST(test_sqrt_nine);
    RUN_TEST(test_sqrt_negative);
    RUN_TEST(test_isqrt_one);
    RUN_TEST(test_isqrt_four);
    RUN_TEST(test_isqrt_nine);
    RUN_TEST(test_isqrt_zero);
    RUN_TEST(test_isqrt_negative);
    
    return UnityEnd();
}
