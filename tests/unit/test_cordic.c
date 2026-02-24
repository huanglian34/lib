/**
 * @file test_cordic.c
 * @brief Unit tests for CORDIC algorithm
 * @author Control Algorithms Library
 * @date 2024
 */

#include "unity.h"
#include "cal_cordic.h"
#include "cal_config.h"
#include <math.h>

/* Test tolerance */
#define TEST_TOLERANCE 1e-4f

void setUp(void) {
    /* Setup code if needed */
}

void tearDown(void) {
    /* Cleanup code if needed */
}

/* ========== CORDIC Rotation Mode Tests ========== */

void test_cordic_rotation_zero_angle(void) {
    cal_real_t x = (cal_real_t)1.0;
    cal_real_t y = (cal_real_t)0.0;
    cal_real_t z = (cal_real_t)0.0;
    cal_real_t x_out, y_out, z_out;
    
    cal_error_t result = cal_cordic_rotation(x, y, z, &x_out, &y_out, &z_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    /* With zero rotation, output should be input scaled by K */
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, (cal_real_t)1.646760258, x_out);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, (cal_real_t)0.0, y_out);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, (cal_real_t)0.0, z_out);
}

void test_cordic_rotation_45_degrees(void) {
    cal_real_t x = (cal_real_t)1.0;
    cal_real_t y = (cal_real_t)0.0;
    cal_real_t z = (cal_real_t)CAL_PI_4;  /* 45 degrees */
    cal_real_t x_out, y_out, z_out;
    
    cal_error_t result = cal_cordic_rotation(x, y, z, &x_out, &y_out, &z_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    /* After 45 degree rotation: x ~= K*cos(45), y ~= K*sin(45) */
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, (cal_real_t)(1.646760258 * 0.707106781), x_out);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, (cal_real_t)(1.646760258 * 0.707106781), y_out);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, (cal_real_t)0.0, z_out);
}

void test_cordic_rotation_90_degrees(void) {
    cal_real_t x = (cal_real_t)1.0;
    cal_real_t y = (cal_real_t)0.0;
    cal_real_t z = (cal_real_t)CAL_PI_2;  /* 90 degrees */
    cal_real_t x_out, y_out, z_out;
    
    cal_error_t result = cal_cordic_rotation(x, y, z, &x_out, &y_out, &z_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    /* After 90 degree rotation: x ~= 0, y ~= K */
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, (cal_real_t)0.0, x_out);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, (cal_real_t)1.646760258, y_out);
}

void test_cordic_rotation_null_pointer(void) {
    cal_real_t x = 1.0;
    cal_real_t y = 0.0;
    cal_real_t z = 0.0;
    cal_real_t x_out, y_out;
    
    cal_error_t result = cal_cordic_rotation(x, y, z, &x_out, &y_out, NULL);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/* ========== CORDIC Vectoring Mode Tests ========== */

void test_cordic_vectoring_unit_vector(void) {
    cal_real_t x = 1.0;
    cal_real_t y = 0.0;
    cal_real_t z = 0.0;
    cal_real_t x_out, y_out, z_out;
    
    cal_error_t result = cal_cordic_vectoring(x, y, z, &x_out, &y_out, &z_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    /* Magnitude should be K * 1.0 */
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 1.646760258, x_out);
    /* y should be driven to zero */
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 0.0, y_out);
    /* Angle should be 0 */
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 0.0, z_out);
}

void test_cordic_vectoring_45_degrees(void) {
    cal_real_t x = (cal_real_t)1.0;
    cal_real_t y = (cal_real_t)1.0;
    cal_real_t z = (cal_real_t)0.0;
    cal_real_t x_out, y_out, z_out;
    
    cal_error_t result = cal_cordic_vectoring(x, y, z, &x_out, &y_out, &z_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    /* Magnitude should be K * sqrt(2) */
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, (cal_real_t)(1.646760258 * 1.414213562), x_out);
    /* y should be driven to zero */
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, (cal_real_t)0.0, y_out);
    /* Angle should be 45 degrees */
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, (cal_real_t)CAL_PI_4, z_out);
}

void test_cordic_vectoring_null_pointer(void) {
    cal_real_t x = 1.0;
    cal_real_t y = 0.0;
    cal_real_t z = 0.0;
    cal_real_t x_out, y_out;
    
    cal_error_t result = cal_cordic_vectoring(x, y, z, &x_out, &y_out, NULL);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/* ========== CORDIC Sin/Cos Tests ========== */

void test_cordic_sincos_zero(void) {
    cal_real_t sin_out, cos_out;
    
    cal_error_t result = cal_cordic_sincos(0.0, &sin_out, &cos_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 0.0, sin_out);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 1.0, cos_out);
}

void test_cordic_sincos_45_degrees(void) {
    cal_real_t sin_out, cos_out;
    
    cal_error_t result = cal_cordic_sincos(CAL_PI_4, &sin_out, &cos_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 0.707106781, sin_out);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 0.707106781, cos_out);
}

void test_cordic_sincos_90_degrees(void) {
    cal_real_t sin_out, cos_out;
    
    cal_error_t result = cal_cordic_sincos(CAL_PI_2, &sin_out, &cos_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 1.0, sin_out);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 0.0, cos_out);
}

void test_cordic_sincos_180_degrees(void) {
    cal_real_t sin_out, cos_out;
    
    cal_error_t result = cal_cordic_sincos(CAL_PI, &sin_out, &cos_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 0.0, sin_out);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, -1.0, cos_out);
}

void test_cordic_sincos_null_pointer(void) {
    cal_real_t sin_out;
    
    cal_error_t result = cal_cordic_sincos(0.0, &sin_out, NULL);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/* ========== CORDIC Atan2 Tests ========== */

void test_cordic_atan2_zero(void) {
    cal_real_t angle_out;
    
    cal_error_t result = cal_cordic_atan2(0.0, 1.0, &angle_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 0.0, angle_out);
}

void test_cordic_atan2_45_degrees(void) {
    cal_real_t angle_out;
    
    cal_error_t result = cal_cordic_atan2(1.0, 1.0, &angle_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, CAL_PI_4, angle_out);
}

void test_cordic_atan2_90_degrees(void) {
    cal_real_t angle_out;
    
    cal_error_t result = cal_cordic_atan2(1.0, 0.0, &angle_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, CAL_PI_2, angle_out);
}

void test_cordic_atan2_negative_x(void) {
    cal_real_t angle_out;
    
    cal_error_t result = cal_cordic_atan2((cal_real_t)1.0, (cal_real_t)-1.0, &angle_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, (cal_real_t)(3.0 * CAL_PI_4), angle_out);
}

void test_cordic_atan2_both_zero(void) {
    cal_real_t angle_out;
    
    cal_error_t result = cal_cordic_atan2(0.0, 0.0, &angle_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 0.0, angle_out);
}

void test_cordic_atan2_null_pointer(void) {
    cal_error_t result = cal_cordic_atan2(1.0, 1.0, NULL);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/* ========== CORDIC Magnitude Tests ========== */

void test_cordic_magnitude_unit_vector(void) {
    cal_real_t magnitude_out;
    
    cal_error_t result = cal_cordic_magnitude(1.0, 0.0, &magnitude_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 1.0, magnitude_out);
}

void test_cordic_magnitude_45_degrees(void) {
    cal_real_t magnitude_out;
    
    cal_error_t result = cal_cordic_magnitude(1.0, 1.0, &magnitude_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 1.414213562, magnitude_out);
}

void test_cordic_magnitude_3_4_5_triangle(void) {
    cal_real_t magnitude_out;
    
    cal_error_t result = cal_cordic_magnitude(3.0, 4.0, &magnitude_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 5.0, magnitude_out);
}

void test_cordic_magnitude_zero(void) {
    cal_real_t magnitude_out;
    
    cal_error_t result = cal_cordic_magnitude(0.0, 0.0, &magnitude_out);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOLERANCE, 0.0, magnitude_out);
}

void test_cordic_magnitude_null_pointer(void) {
    cal_error_t result = cal_cordic_magnitude(1.0, 1.0, NULL);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/* ========== Test Runner ========== */

int main(void) {
    UnityBegin("test_cordic.c");
    
    /* Rotation mode tests */
    RUN_TEST(test_cordic_rotation_zero_angle);
    RUN_TEST(test_cordic_rotation_45_degrees);
    RUN_TEST(test_cordic_rotation_90_degrees);
    RUN_TEST(test_cordic_rotation_null_pointer);
    
    /* Vectoring mode tests */
    RUN_TEST(test_cordic_vectoring_unit_vector);
    RUN_TEST(test_cordic_vectoring_45_degrees);
    RUN_TEST(test_cordic_vectoring_null_pointer);
    
    /* Sin/Cos tests */
    RUN_TEST(test_cordic_sincos_zero);
    RUN_TEST(test_cordic_sincos_45_degrees);
    RUN_TEST(test_cordic_sincos_90_degrees);
    RUN_TEST(test_cordic_sincos_180_degrees);
    RUN_TEST(test_cordic_sincos_null_pointer);
    
    /* Atan2 tests */
    RUN_TEST(test_cordic_atan2_zero);
    RUN_TEST(test_cordic_atan2_45_degrees);
    RUN_TEST(test_cordic_atan2_90_degrees);
    RUN_TEST(test_cordic_atan2_negative_x);
    RUN_TEST(test_cordic_atan2_both_zero);
    RUN_TEST(test_cordic_atan2_null_pointer);
    
    /* Magnitude tests */
    RUN_TEST(test_cordic_magnitude_unit_vector);
    RUN_TEST(test_cordic_magnitude_45_degrees);
    RUN_TEST(test_cordic_magnitude_3_4_5_triangle);
    RUN_TEST(test_cordic_magnitude_zero);
    RUN_TEST(test_cordic_magnitude_null_pointer);
    
    return UnityEnd();
}
