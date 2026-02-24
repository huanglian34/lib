/**
 * @file property_transforms.c
 * @brief Property-based tests for coordinate transforms
 * @author Control Algorithms Library
 * @date 2024
 * 
 * **Validates: Requirements 2.5, 2.6**
 */

#include "unity.h"
#include "test_utils.h"
#include "cal_clarke.h"
#include "cal_park.h"
#include <math.h>

#define PROPERTY_ITERATIONS 100
#define EPSILON 1e-4f

void setUp(void) {
    test_random_init(12345);
}

void tearDown(void) {
}

/**
 * Property 1: Clarke Transform Roundtrip Consistency
 * 
 * For any valid three-phase current (Ia, Ib, Ic), performing Clarke transform
 * to get (Iα, Iβ), then inverse Clarke transform should return equivalent
 * three-phase currents (within floating-point precision).
 * 
 * **Validates: Requirements 2.5**
 */
void test_property_clarke_roundtrip_consistency(void) {
    for (int i = 0; i < PROPERTY_ITERATIONS; i++) {
        cal_abc_t abc_original = test_generate_balanced_abc();
        cal_alphabeta_t alphabeta;
        cal_abc_t abc_result;
        
        cal_error_t err1 = clarke_transform(&abc_original, &alphabeta);
        TEST_ASSERT_EQUAL(CAL_OK, err1);
        
        cal_error_t err2 = inverse_clarke_transform(&alphabeta, &abc_result);
        TEST_ASSERT_EQUAL(CAL_OK, err2);
        
        TEST_ASSERT_FLOAT_WITHIN(EPSILON, abc_original.a, abc_result.a);
        TEST_ASSERT_FLOAT_WITHIN(EPSILON, abc_original.b, abc_result.b);
        TEST_ASSERT_FLOAT_WITHIN(EPSILON, abc_original.c, abc_result.c);
    }
}

/**
 * Property 2: Park Transform Roundtrip Consistency
 * 
 * For any valid αβ values and angle θ, performing Park transform to get (Id, Iq),
 * then inverse Park transform with the same angle should return equivalent αβ values.
 * 
 * **Validates: Requirements 2.6**
 */
void test_property_park_roundtrip_consistency(void) {
    for (int i = 0; i < PROPERTY_ITERATIONS; i++) {
        cal_alphabeta_t alphabeta_original;
        alphabeta_original.alpha = test_random_float(-100.0f, 100.0f);
        alphabeta_original.beta = test_random_float(-100.0f, 100.0f);
        
        float theta = test_random_float(0.0f, 2.0f * CAL_PI);
        
        cal_dq_t dq;
        cal_alphabeta_t alphabeta_result;
        
        cal_error_t err1 = park_transform(&alphabeta_original, theta, &dq);
        TEST_ASSERT_EQUAL(CAL_OK, err1);
        
        cal_error_t err2 = inverse_park_transform(&dq, theta, &alphabeta_result);
        TEST_ASSERT_EQUAL(CAL_OK, err2);
        
        TEST_ASSERT_FLOAT_WITHIN(EPSILON, alphabeta_original.alpha, alphabeta_result.alpha);
        TEST_ASSERT_FLOAT_WITHIN(EPSILON, alphabeta_original.beta, alphabeta_result.beta);
    }
}

int main(void) {
    UnityBegin(__FILE__);
    RUN_TEST(test_property_clarke_roundtrip_consistency);
    RUN_TEST(test_property_park_roundtrip_consistency);
    return UnityEnd();
}
