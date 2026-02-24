/**
 * @file test_matrix.c
 * @brief Unit tests for matrix operations
 */

#include "unity.h"
#include "cal_matrix.h"
#include <stdlib.h>
#include <string.h>

/* Test fixtures */
void setUp(void) {
    /* This is run before each test */
}

void tearDown(void) {
    /* This is run after each test */
}

/* Test matrix addition */
void test_matrix_add_2x2(void) {
    /* Create test matrices */
    cal_real_t data_a[] = {1.0, 2.0, 3.0, 4.0};
    cal_real_t data_b[] = {5.0, 6.0, 7.0, 8.0};
    cal_real_t data_c[4];
    
    cal_matrix_t A = {data_a, 2, 2};
    cal_matrix_t B = {data_b, 2, 2};
    cal_matrix_t C = {data_c, 2, 2};
    
    /* Perform addition */
    cal_error_t result = cal_matrix_add(&A, &B, &C);
    
    /* Verify result */
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 6.0, C.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 8.0, C.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 10.0, C.data[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 12.0, C.data[3]);
}

/* Test matrix subtraction */
void test_matrix_sub_2x2(void) {
    /* Create test matrices */
    cal_real_t data_a[] = {10.0, 8.0, 6.0, 4.0};
    cal_real_t data_b[] = {1.0, 2.0, 3.0, 4.0};
    cal_real_t data_c[4];
    
    cal_matrix_t A = {data_a, 2, 2};
    cal_matrix_t B = {data_b, 2, 2};
    cal_matrix_t C = {data_c, 2, 2};
    
    /* Perform subtraction */
    cal_error_t result = cal_matrix_sub(&A, &B, &C);
    
    /* Verify result */
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 9.0, C.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 6.0, C.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 3.0, C.data[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, C.data[3]);
}

/* Test matrix multiplication */
void test_matrix_multiply_2x2(void) {
    /* Create test matrices */
    cal_real_t data_a[] = {1.0, 2.0, 3.0, 4.0};
    cal_real_t data_b[] = {5.0, 6.0, 7.0, 8.0};
    cal_real_t data_c[4];
    
    cal_matrix_t A = {data_a, 2, 2};
    cal_matrix_t B = {data_b, 2, 2};
    cal_matrix_t C = {data_c, 2, 2};
    
    /* Perform multiplication */
    cal_error_t result = cal_matrix_multiply(&A, &B, &C);
    
    /* Verify result */
    /* C = [[1*5+2*7, 1*6+2*8], [3*5+4*7, 3*6+4*8]] */
    /* C = [[19, 22], [43, 50]] */
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 19.0, C.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 22.0, C.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 43.0, C.data[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 50.0, C.data[3]);
}

/* Test matrix multiplication with non-square matrices */
void test_matrix_multiply_2x3_3x2(void) {
    /* Create test matrices */
    cal_real_t data_a[] = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0};  /* 2x3 */
    cal_real_t data_b[] = {7.0, 8.0, 9.0, 10.0, 11.0, 12.0};  /* 3x2 */
    cal_real_t data_c[4];  /* 2x2 */
    
    cal_matrix_t A = {data_a, 2, 3};
    cal_matrix_t B = {data_b, 3, 2};
    cal_matrix_t C = {data_c, 2, 2};
    
    /* Perform multiplication */
    cal_error_t result = cal_matrix_multiply(&A, &B, &C);
    
    /* Verify result */
    /* C[0,0] = 1*7 + 2*9 + 3*11 = 7 + 18 + 33 = 58 */
    /* C[0,1] = 1*8 + 2*10 + 3*12 = 8 + 20 + 36 = 64 */
    /* C[1,0] = 4*7 + 5*9 + 6*11 = 28 + 45 + 66 = 139 */
    /* C[1,1] = 4*8 + 5*10 + 6*12 = 32 + 50 + 72 = 154 */
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 58.0, C.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 64.0, C.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 139.0, C.data[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 154.0, C.data[3]);
}

/* Test matrix transpose */
void test_matrix_transpose_2x3(void) {
    /* Create test matrix */
    cal_real_t data_a[] = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0};  /* 2x3 */
    cal_real_t data_b[6];  /* 3x2 */
    
    cal_matrix_t A = {data_a, 2, 3};
    cal_matrix_t B = {data_b, 3, 2};
    
    /* Perform transpose */
    cal_error_t result = cal_matrix_transpose(&A, &B);
    
    /* Verify result */
    /* A = [[1, 2, 3], [4, 5, 6]] */
    /* B = [[1, 4], [2, 5], [3, 6]] */
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, B.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 4.0, B.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 2.0, B.data[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 5.0, B.data[3]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 3.0, B.data[4]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 6.0, B.data[5]);
}

/* Test null pointer error handling */
void test_matrix_add_null_pointer(void) {
    cal_real_t data[4];
    cal_matrix_t A = {data, 2, 2};
    
    cal_error_t result = cal_matrix_add(&A, NULL, &A);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    result = cal_matrix_add(NULL, &A, &A);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    result = cal_matrix_add(&A, &A, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/* Test dimension mismatch error handling */
void test_matrix_add_dimension_mismatch(void) {
    cal_real_t data_a[4];
    cal_real_t data_b[6];
    cal_real_t data_c[4];
    
    cal_matrix_t A = {data_a, 2, 2};
    cal_matrix_t B = {data_b, 2, 3};
    cal_matrix_t C = {data_c, 2, 2};
    
    cal_error_t result = cal_matrix_add(&A, &B, &C);
    TEST_ASSERT_EQUAL(CAL_ERROR_MATRIX_DIMENSION, result);
}

/* Test matrix multiplication dimension mismatch */
void test_matrix_multiply_dimension_mismatch(void) {
    cal_real_t data_a[4];
    cal_real_t data_b[6];
    cal_real_t data_c[4];
    
    cal_matrix_t A = {data_a, 2, 2};
    cal_matrix_t B = {data_b, 3, 2};  /* A.cols != B.rows */
    cal_matrix_t C = {data_c, 2, 2};
    
    cal_error_t result = cal_matrix_multiply(&A, &B, &C);
    TEST_ASSERT_EQUAL(CAL_ERROR_MATRIX_DIMENSION, result);
}

/* Test matrix inverse using Gaussian elimination - 2x2 identity */
void test_matrix_inverse_gauss_2x2_identity(void) {
    /* Identity matrix should be its own inverse */
    cal_real_t data_a[] = {1.0, 0.0, 0.0, 1.0};
    cal_real_t data_b[4];
    
    cal_matrix_t A = {data_a, 2, 2};
    cal_matrix_t B = {data_b, 2, 2};
    
    cal_error_t result = cal_matrix_inverse_gauss(&A, &B);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, B.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, B.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, B.data[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, B.data[3]);
}

/* Test matrix inverse using Gaussian elimination - 2x2 simple matrix */
void test_matrix_inverse_gauss_2x2_simple(void) {
    /* A = [[2, 1], [1, 1]] */
    /* A^-1 = [[1, -1], [-1, 2]] */
    cal_real_t data_a[] = {2.0, 1.0, 1.0, 1.0};
    cal_real_t data_b[4];
    
    cal_matrix_t A = {data_a, 2, 2};
    cal_matrix_t B = {data_b, 2, 2};
    
    cal_error_t result = cal_matrix_inverse_gauss(&A, &B);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, B.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, -1.0, B.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, -1.0, B.data[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 2.0, B.data[3]);
}

/* Test matrix inverse using Gaussian elimination - 3x3 matrix */
void test_matrix_inverse_gauss_3x3(void) {
    /* A = [[1, 2, 3], [0, 1, 4], [5, 6, 0]] */
    cal_real_t data_a[] = {1.0, 2.0, 3.0, 0.0, 1.0, 4.0, 5.0, 6.0, 0.0};
    cal_real_t data_b[9];
    cal_real_t data_c[9];
    
    cal_matrix_t A = {data_a, 3, 3};
    cal_matrix_t B = {data_b, 3, 3};
    cal_matrix_t C = {data_c, 3, 3};
    
    /* Compute inverse */
    cal_error_t result = cal_matrix_inverse_gauss(&A, &B);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    /* Verify A * A^-1 = I */
    result = cal_matrix_multiply(&A, &B, &C);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    /* Check that result is identity matrix */
    TEST_ASSERT_FLOAT_WITHIN(0.01, 1.0, C.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0, C.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0, C.data[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0, C.data[3]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 1.0, C.data[4]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0, C.data[5]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0, C.data[6]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0, C.data[7]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 1.0, C.data[8]);
}

/* Test matrix inverse using LU decomposition - 2x2 identity */
void test_matrix_inverse_lu_2x2_identity(void) {
    /* Identity matrix should be its own inverse */
    cal_real_t data_a[] = {1.0, 0.0, 0.0, 1.0};
    cal_real_t data_b[4];
    
    cal_matrix_t A = {data_a, 2, 2};
    cal_matrix_t B = {data_b, 2, 2};
    
    cal_error_t result = cal_matrix_inverse_lu(&A, &B);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, B.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, B.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, B.data[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, B.data[3]);
}

/* Test matrix inverse using LU decomposition - 2x2 simple matrix */
void test_matrix_inverse_lu_2x2_simple(void) {
    /* A = [[2, 1], [1, 1]] */
    /* A^-1 = [[1, -1], [-1, 2]] */
    cal_real_t data_a[] = {2.0, 1.0, 1.0, 1.0};
    cal_real_t data_b[4];
    
    cal_matrix_t A = {data_a, 2, 2};
    cal_matrix_t B = {data_b, 2, 2};
    
    cal_error_t result = cal_matrix_inverse_lu(&A, &B);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, B.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, -1.0, B.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, -1.0, B.data[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 2.0, B.data[3]);
}

/* Test matrix inverse using LU decomposition - 3x3 matrix */
void test_matrix_inverse_lu_3x3(void) {
    /* A = [[1, 2, 3], [0, 1, 4], [5, 6, 0]] */
    cal_real_t data_a[] = {1.0, 2.0, 3.0, 0.0, 1.0, 4.0, 5.0, 6.0, 0.0};
    cal_real_t data_b[9];
    cal_real_t data_c[9];
    
    cal_matrix_t A = {data_a, 3, 3};
    cal_matrix_t B = {data_b, 3, 3};
    cal_matrix_t C = {data_c, 3, 3};
    
    /* Compute inverse */
    cal_error_t result = cal_matrix_inverse_lu(&A, &B);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    /* Verify A * A^-1 = I */
    result = cal_matrix_multiply(&A, &B, &C);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    /* Check that result is identity matrix */
    TEST_ASSERT_FLOAT_WITHIN(0.01, 1.0, C.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0, C.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0, C.data[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0, C.data[3]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 1.0, C.data[4]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0, C.data[5]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0, C.data[6]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0, C.data[7]);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 1.0, C.data[8]);
}

/* Test singular matrix detection - Gaussian elimination */
void test_matrix_inverse_gauss_singular(void) {
    /* Singular matrix: [[1, 2], [2, 4]] (second row is 2x first row) */
    cal_real_t data_a[] = {1.0, 2.0, 2.0, 4.0};
    cal_real_t data_b[4];
    
    cal_matrix_t A = {data_a, 2, 2};
    cal_matrix_t B = {data_b, 2, 2};
    
    cal_error_t result = cal_matrix_inverse_gauss(&A, &B);
    TEST_ASSERT_EQUAL(CAL_ERROR_SINGULAR_MATRIX, result);
}

/* Test singular matrix detection - LU decomposition */
void test_matrix_inverse_lu_singular(void) {
    /* Singular matrix: [[1, 2], [2, 4]] (second row is 2x first row) */
    cal_real_t data_a[] = {1.0, 2.0, 2.0, 4.0};
    cal_real_t data_b[4];
    
    cal_matrix_t A = {data_a, 2, 2};
    cal_matrix_t B = {data_b, 2, 2};
    
    cal_error_t result = cal_matrix_inverse_lu(&A, &B);
    TEST_ASSERT_EQUAL(CAL_ERROR_SINGULAR_MATRIX, result);
}

/* Test non-square matrix error */
void test_matrix_inverse_non_square(void) {
    cal_real_t data_a[6];
    cal_real_t data_b[6];
    
    cal_matrix_t A = {data_a, 2, 3};  /* Non-square */
    cal_matrix_t B = {data_b, 2, 3};
    
    cal_error_t result = cal_matrix_inverse_gauss(&A, &B);
    TEST_ASSERT_EQUAL(CAL_ERROR_MATRIX_DIMENSION, result);
    
    result = cal_matrix_inverse_lu(&A, &B);
    TEST_ASSERT_EQUAL(CAL_ERROR_MATRIX_DIMENSION, result);
}

/* Main test runner */
int main(void) {
    UnityBegin("test_matrix.c");
    
    RUN_TEST(test_matrix_add_2x2);
    RUN_TEST(test_matrix_sub_2x2);
    RUN_TEST(test_matrix_multiply_2x2);
    RUN_TEST(test_matrix_multiply_2x3_3x2);
    RUN_TEST(test_matrix_transpose_2x3);
    RUN_TEST(test_matrix_add_null_pointer);
    RUN_TEST(test_matrix_add_dimension_mismatch);
    RUN_TEST(test_matrix_multiply_dimension_mismatch);
    
    /* Matrix inversion tests */
    RUN_TEST(test_matrix_inverse_gauss_2x2_identity);
    RUN_TEST(test_matrix_inverse_gauss_2x2_simple);
    RUN_TEST(test_matrix_inverse_gauss_3x3);
    RUN_TEST(test_matrix_inverse_lu_2x2_identity);
    RUN_TEST(test_matrix_inverse_lu_2x2_simple);
    RUN_TEST(test_matrix_inverse_lu_3x3);
    RUN_TEST(test_matrix_inverse_gauss_singular);
    RUN_TEST(test_matrix_inverse_lu_singular);
    RUN_TEST(test_matrix_inverse_non_square);
    
    return UnityEnd();
}
