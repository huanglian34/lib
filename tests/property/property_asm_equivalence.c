/**
 * @file property_asm_equivalence.c
 * @brief Property-based tests for assembly optimization equivalence
 * @author Control Algorithms Library
 * @date 2024
 * 
 * **Validates: Requirements 15.11**
 */

#include "unity.h"
#include "test_utils.h"
#include "cal_clarke.h"
#include "cal_park.h"
#include "cal_svpwm.h"
#include "cal_math.h"
#include <math.h>
#include <stdio.h>

#define PROPERTY_ITERATIONS 100
#define ASM_EPSILON 1e-5f

void setUp(void) {
    test_random_init(90123);
}

void tearDown(void) {
}

/**
 * Property 11: Assembly Optimization Equivalence
 * 
 * For any algorithm with assembly optimization and valid input,
 * the assembly version result should be equivalent to the C version result
 * (error < floating-point precision threshold ε).
 * 
 * **Validates: Requirements 15.11**
 */

#ifdef CAL_ASM_CORTEX_M

void test_property_clarke_asm_equivalence(void) {
    for (int i = 0; i < PROPERTY_ITERATIONS; i++) {
        cal_abc_t abc = test_generate_balanced_abc();
        cal_alphabeta_t result_c, result_asm;
        
        clarke_transform_c(&abc, &result_c);
        clarke_transform_asm(&abc, &result_asm);
        
        TEST_ASSERT_FLOAT_WITHIN(ASM_EPSILON, result_c.alpha, result_asm.alpha);
        TEST_ASSERT_FLOAT_WITHIN(ASM_EPSILON, result_c.beta, result_asm.beta);
    }
}

void test_property_park_asm_equivalence(void) {
    for (int i = 0; i < PROPERTY_ITERATIONS; i++) {
        cal_alphabeta_t alphabeta;
        alphabeta.alpha = test_random_float(-100.0f, 100.0f);
        alphabeta.beta = test_random_float(-100.0f, 100.0f);
        float theta = test_random_float(0.0f, CAL_2PI);
        
        cal_dq_t result_c, result_asm;
        
        park_transform_c(&alphabeta, theta, &result_c);
        park_transform_asm(&alphabeta, theta, &result_asm);
        
        TEST_ASSERT_FLOAT_WITHIN(ASM_EPSILON, result_c.d, result_asm.d);
        TEST_ASSERT_FLOAT_WITHIN(ASM_EPSILON, result_c.q, result_asm.q);
    }
}

#endif

int main(void) {
    UnityBegin(__FILE__);
    
#ifdef CAL_ASM_CORTEX_M
    RUN_TEST(test_property_clarke_asm_equivalence);
    RUN_TEST(test_property_park_asm_equivalence);
#else
    printf("Assembly optimization tests skipped (not compiled with ASM support)\n");
#endif
    
    return UnityEnd();
}
