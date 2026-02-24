/**
 * @file property_matrix.c
 * @brief Property-based tests for matrix operations
 * @author Control Algorithms Library
 * @date 2024
 * 
 * **Validates: Requirements 10.2.10**
 */

#include "unity.h"
#include "test_utils.h"
#include "cal_matrix.h"
#include <math.h>
#include <stdlib.h>

#define PROPERTY_ITERATIONS 50
#define MATRIX_EPSILON 1e-4f
#define MAX_MATRIX_SIZE 4

void setUp(void) {
    test_random_init(56789);
}

void tearDown(void) {
}

/**
 * Generate a diagonally dominant matrix (guaranteed to be invertible)
 */
static void generate_invertible_matrix(cal_matrix_t* mat, uint32_t size) {
    for (uint32_t i = 0; i < size; i++) {
        float row_sum = 0.0f;
        for (uint32_t j = 0; j < size; j++) {
            if (i != j) {
                float val = test_random_float(-1.0f, 1.0f);
                mat->data[i * size + j] = val;
                row_sum += fabsf(val);
            }
        }
        mat->data[i * size + i] = row_sum + test_random_float(1.0f, 5.0f);
    }
}

/**
 * Property 7: Matrix Inverse Roundtrip Consistency
 * 
 * For any invertible matrix A, computing its inverse inv(A), then computing
 * A * inv(A) should result in the identity matrix (each element error < ε).
 * 
 * **Validates: Requirements 10.2.10**
 */
void test_property_matrix_inverse_roundtrip(void) {
    for (int iter = 0; iter < PROPERTY_ITERATIONS; iter++) {
        uint32_t size = 2 + (rand() % (MAX_MATRIX_SIZE - 1));
        
        // Allocate matrices
        cal_real_t* A_data = (cal_real_t*)malloc(size * size * sizeof(cal_real_t));
        cal_real_t* A_inv_data = (cal_real_t*)malloc(size * size * sizeof(cal_real_t));
        cal_real_t* result_data = (cal_real_t*)malloc(size * size * sizeof(cal_real_t));
        cal_real_t* identity_data = (cal_real_t*)malloc(size * size * sizeof(cal_real_t));
        
        cal_matrix_t A = {A_data, size, size};
        cal_matrix_t A_inv = {A_inv_data, size, size};
        cal_matrix_t result = {result_data, size, size};
        cal_matrix_t identity = {identity_data, size, size};
        
        generate_invertible_matrix(&A, size);
        
        // Create identity matrix
        for (uint32_t i = 0; i < size; i++) {
            for (uint32_t j = 0; j < size; j++) {
                identity.data[i * size + j] = (i == j) ? 1.0f : 0.0f;
            }
        }
        
        // Compute inverse using Gaussian elimination
        cal_error_t err = cal_matrix_inverse_gauss(&A, &A_inv);
        TEST_ASSERT_EQUAL(CAL_OK, err);
        
        // Multiply A * A_inv
        err = cal_matrix_multiply(&A, &A_inv, &result);
        TEST_ASSERT_EQUAL(CAL_OK, err);
        
        // Verify result is identity matrix
        for (uint32_t i = 0; i < size; i++) {
            for (uint32_t j = 0; j < size; j++) {
                float expected = identity.data[i * size + j];
                float actual = result.data[i * size + j];
                TEST_ASSERT_FLOAT_WITHIN(MATRIX_EPSILON, expected, actual);
            }
        }
        
        // Free memory
        free(A_data);
        free(A_inv_data);
        free(result_data);
        free(identity_data);
    }
}

int main(void) {
    UnityBegin(__FILE__);
    RUN_TEST(test_property_matrix_inverse_roundtrip);
    return UnityEnd();
}
