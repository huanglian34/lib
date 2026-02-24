/**
 * @file test_park.c
 * @brief Unit tests for Park transform
 * @author Control Algorithms Library
 * @date 2024
 */

#include "unity.h"
#include "cal_park.h"
#include "cal_config.h"
#include <math.h>

void setUp(void)
{
    /* This is run before each test */
}

void tearDown(void)
{
    /* This is run after each test */
}

/**
 * @brief Test Park transform with known values at theta = 0
 */
void test_park_transform_theta_zero(void)
{
    cal_alphabeta_t alphabeta = {1.0f, 0.0f};
    cal_dq_t dq;
    
    cal_error_t result = park_transform(&alphabeta, 0.0f, &dq);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, dq.d);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, dq.q);
}

/**
 * @brief Test Park transform with known values at theta = 90 degrees
 */
void test_park_transform_theta_90(void)
{
    cal_alphabeta_t alphabeta = {1.0f, 0.0f};
    cal_dq_t dq;
    
    cal_error_t result = park_transform(&alphabeta, (cal_real_t)CAL_PI_2, &dq);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, dq.d);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, dq.q);
}

/**
 * @brief Test Park transform with known values at theta = 45 degrees
 */
void test_park_transform_theta_45(void)
{
    cal_alphabeta_t alphabeta = {1.0f, 1.0f};
    cal_dq_t dq;
    cal_real_t theta = (cal_real_t)CAL_PI_4;
    
    cal_error_t result = park_transform(&alphabeta, theta, &dq);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    // At 45 degrees: cos(45) = sin(45) = 1/sqrt(2)
    // Id = 1 * cos(45) + 1 * sin(45) = 2/sqrt(2) = sqrt(2)
    // Iq = -1 * sin(45) + 1 * cos(45) = 0
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (cal_real_t)CAL_SQRT2, dq.d);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, dq.q);
}

/**
 * @brief Test inverse Park transform with known values at theta = 0
 */
void test_inverse_park_transform_theta_zero(void)
{
    cal_dq_t dq = {1.0f, 0.0f};
    cal_alphabeta_t alphabeta;
    
    cal_error_t result = inverse_park_transform(&dq, 0.0f, &alphabeta);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, alphabeta.alpha);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, alphabeta.beta);
}

/**
 * @brief Test inverse Park transform with known values at theta = 90 degrees
 */
void test_inverse_park_transform_theta_90(void)
{
    cal_dq_t dq = {1.0f, 0.0f};
    cal_alphabeta_t alphabeta;
    
    cal_error_t result = inverse_park_transform(&dq, (cal_real_t)CAL_PI_2, &alphabeta);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, alphabeta.alpha);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, alphabeta.beta);
}

/**
 * @brief Test Park transform roundtrip consistency
 */
void test_park_roundtrip_consistency(void)
{
    cal_alphabeta_t alphabeta_original = {1.5f, -0.8f};
    cal_dq_t dq;
    cal_alphabeta_t alphabeta_result;
    cal_real_t theta = 1.2f;  // arbitrary angle
    
    // Forward transform
    cal_error_t result1 = park_transform(&alphabeta_original, theta, &dq);
    TEST_ASSERT_EQUAL(CAL_OK, result1);
    
    // Inverse transform
    cal_error_t result2 = inverse_park_transform(&dq, theta, &alphabeta_result);
    TEST_ASSERT_EQUAL(CAL_OK, result2);
    
    // Verify roundtrip consistency
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, alphabeta_original.alpha, alphabeta_result.alpha);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, alphabeta_original.beta, alphabeta_result.beta);
}

/**
 * @brief Test Park transform with null pointer for alphabeta input
 */
void test_park_transform_null_alphabeta(void)
{
    cal_dq_t dq;
    
    cal_error_t result = park_transform(NULL, 0.0f, &dq);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief Test Park transform with null pointer for dq output
 */
void test_park_transform_null_dq(void)
{
    cal_alphabeta_t alphabeta = {1.0f, 0.0f};
    
    cal_error_t result = park_transform(&alphabeta, 0.0f, NULL);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief Test inverse Park transform with null pointer for dq input
 */
void test_inverse_park_transform_null_dq(void)
{
    cal_alphabeta_t alphabeta;
    
    cal_error_t result = inverse_park_transform(NULL, 0.0f, &alphabeta);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief Test inverse Park transform with null pointer for alphabeta output
 */
void test_inverse_park_transform_null_alphabeta(void)
{
    cal_dq_t dq = {1.0f, 0.0f};
    
    cal_error_t result = inverse_park_transform(&dq, 0.0f, NULL);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief Test Park transform with NaN input
 */
void test_park_transform_nan_input(void)
{
    cal_alphabeta_t alphabeta = {NAN, 0.0f};
    cal_dq_t dq;
    
    cal_error_t result = park_transform(&alphabeta, 0.0f, &dq);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
}

/**
 * @brief Test Park transform with infinite theta
 */
void test_park_transform_infinite_theta(void)
{
    cal_alphabeta_t alphabeta = {1.0f, 0.0f};
    cal_dq_t dq;
    
    cal_error_t result = park_transform(&alphabeta, INFINITY, &dq);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
}

/**
 * @brief Test inverse Park transform with NaN input
 */
void test_inverse_park_transform_nan_input(void)
{
    cal_dq_t dq = {NAN, 0.0f};
    cal_alphabeta_t alphabeta;
    
    cal_error_t result = inverse_park_transform(&dq, 0.0f, &alphabeta);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_INVALID_PARAM, result);
}

/**
 * @brief Test Park transform with various angles (0 to 2*PI)
 */
void test_park_transform_various_angles(void)
{
    cal_alphabeta_t alphabeta = {1.0f, 0.5f};
    cal_dq_t dq;
    
    // Test at multiple angles
    for (int i = 0; i <= 8; i++) {
        cal_real_t theta = (cal_real_t)(i * CAL_PI / 4.0);
        cal_error_t result = park_transform(&alphabeta, theta, &dq);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        
        // Verify the result is finite
        TEST_ASSERT_TRUE(isfinite(dq.d));
        TEST_ASSERT_TRUE(isfinite(dq.q));
    }
}

int main(void)
{
    UnityBegin("test_park.c");
    
    RUN_TEST(test_park_transform_theta_zero);
    RUN_TEST(test_park_transform_theta_90);
    RUN_TEST(test_park_transform_theta_45);
    RUN_TEST(test_inverse_park_transform_theta_zero);
    RUN_TEST(test_inverse_park_transform_theta_90);
    RUN_TEST(test_park_roundtrip_consistency);
    RUN_TEST(test_park_transform_null_alphabeta);
    RUN_TEST(test_park_transform_null_dq);
    RUN_TEST(test_inverse_park_transform_null_dq);
    RUN_TEST(test_inverse_park_transform_null_alphabeta);
    RUN_TEST(test_park_transform_nan_input);
    RUN_TEST(test_park_transform_infinite_theta);
    RUN_TEST(test_inverse_park_transform_nan_input);
    RUN_TEST(test_park_transform_various_angles);
    
    return UnityEnd();
}
