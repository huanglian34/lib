/**
 * @file cal_matrix.h
 * @brief Matrix operations for Control Algorithms Library
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module provides basic matrix operations including:
 * - Matrix addition and subtraction
 * - Matrix multiplication
 * - Matrix transpose
 * 
 * All matrices use row-major storage order.
 * Matrix element at row i, column j is accessed as: data[i * cols + j]
 */

#ifndef CAL_MATRIX_H
#define CAL_MATRIX_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Add two matrices: C = A + B
 * 
 * Performs element-wise addition of two matrices.
 * Matrices A and B must have the same dimensions.
 * 
 * @param[in] A First input matrix
 * @param[in] B Second input matrix
 * @param[out] C Output matrix (must be pre-allocated with same dimensions as A and B)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 10.2.1
 */
cal_error_t cal_matrix_add(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C);

/**
 * @brief Subtract two matrices: C = A - B
 * 
 * Performs element-wise subtraction of two matrices.
 * Matrices A and B must have the same dimensions.
 * 
 * @param[in] A First input matrix
 * @param[in] B Second input matrix
 * @param[out] C Output matrix (must be pre-allocated with same dimensions as A and B)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 10.2.1
 */
cal_error_t cal_matrix_sub(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C);

/**
 * @brief Multiply two matrices: C = A * B
 * 
 * Performs matrix multiplication.
 * Number of columns in A must equal number of rows in B.
 * Result matrix C will have dimensions (A.rows × B.cols).
 * 
 * @param[in] A First input matrix (m × n)
 * @param[in] B Second input matrix (n × p)
 * @param[out] C Output matrix (m × p, must be pre-allocated)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 10.2.2
 */
cal_error_t cal_matrix_multiply(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C);

/**
 * @brief Transpose a matrix: B = A^T
 * 
 * Computes the transpose of matrix A.
 * Result matrix B will have dimensions (A.cols × A.rows).
 * 
 * @param[in] A Input matrix (m × n)
 * @param[out] B Output matrix (n × m, must be pre-allocated)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 10.2.3
 */
cal_error_t cal_matrix_transpose(const cal_matrix_t* A, cal_matrix_t* B);

/**
 * @brief Compute matrix inverse using Gaussian elimination: B = A^(-1)
 * 
 * Computes the inverse of a square matrix using Gaussian elimination with partial pivoting.
 * The input matrix A must be square and non-singular (invertible).
 * 
 * Algorithm:
 * 1. Create augmented matrix [A | I]
 * 2. Apply Gaussian elimination with partial pivoting to transform A to identity
 * 3. The right side becomes A^(-1)
 * 
 * @param[in] A Input square matrix (n × n)
 * @param[out] B Output inverse matrix (n × n, must be pre-allocated)
 * @return CAL_OK on success, CAL_ERROR_SINGULAR_MATRIX if matrix is singular, error code otherwise
 * 
 * @note Requirements: 10.2.4
 * @note Time complexity: O(n^3)
 */
cal_error_t cal_matrix_inverse_gauss(const cal_matrix_t* A, cal_matrix_t* B);

/**
 * @brief Compute matrix inverse using LU decomposition: B = A^(-1)
 * 
 * Computes the inverse of a square matrix using LU decomposition.
 * The input matrix A must be square and non-singular (invertible).
 * 
 * Algorithm:
 * 1. Decompose A = L * U (lower and upper triangular matrices)
 * 2. For each column i of identity matrix:
 *    - Solve L * y = e_i (forward substitution)
 *    - Solve U * x = y (backward substitution)
 *    - Column i of A^(-1) is x
 * 
 * @param[in] A Input square matrix (n × n)
 * @param[out] B Output inverse matrix (n × n, must be pre-allocated)
 * @return CAL_OK on success, CAL_ERROR_SINGULAR_MATRIX if matrix is singular, error code otherwise
 * 
 * @note Requirements: 10.2.4
 * @note Time complexity: O(n^3)
 */
cal_error_t cal_matrix_inverse_lu(const cal_matrix_t* A, cal_matrix_t* B);

/**
 * @brief Perform LU decomposition with partial pivoting: P*A = L*U
 * 
 * Decomposes a square matrix A into lower triangular matrix L, upper triangular matrix U,
 * and permutation matrix P such that P*A = L*U.
 * 
 * The L and U matrices are stored in a single matrix:
 * - L is stored in the lower triangular part (with implicit 1's on diagonal)
 * - U is stored in the upper triangular part (including diagonal)
 * 
 * Algorithm:
 * 1. For each column k:
 *    - Find pivot (largest element in column k below diagonal)
 *    - Swap rows if needed
 *    - Compute multipliers and store in L part
 *    - Update remaining submatrix
 * 
 * @param[in] A Input square matrix (n × n)
 * @param[out] LU Combined L and U matrix (n × n, must be pre-allocated)
 *                L is below diagonal (diagonal is implicit 1's)
 *                U is on and above diagonal
 * @param[out] P Permutation vector (size n, must be pre-allocated)
 *               P[i] indicates which original row is now at row i
 * @return CAL_OK on success, CAL_ERROR_SINGULAR_MATRIX if matrix is singular, error code otherwise
 * 
 * @note Requirements: 10.2.6
 * @note Time complexity: O(n^3)
 */
cal_error_t cal_matrix_lu_decomposition(const cal_matrix_t* A, cal_matrix_t* LU, uint32_t* P);

/**
 * @brief Perform QR decomposition using Gram-Schmidt process: A = Q*R
 * 
 * Decomposes a matrix A into an orthogonal matrix Q and upper triangular matrix R
 * such that A = Q*R.
 * 
 * Uses the modified Gram-Schmidt algorithm for better numerical stability.
 * 
 * Algorithm:
 * 1. For each column of A:
 *    - Orthogonalize against all previous Q columns
 *    - Normalize to get next Q column
 *    - Store projection coefficients in R
 * 
 * @param[in] A Input matrix (m × n, m >= n)
 * @param[out] Q Orthogonal matrix (m × n, must be pre-allocated)
 *               Columns of Q are orthonormal
 * @param[out] R Upper triangular matrix (n × n, must be pre-allocated)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 10.2.7
 * @note Time complexity: O(mn^2)
 * @note For numerical stability, A should have full column rank
 */
cal_error_t cal_matrix_qr_decomposition(const cal_matrix_t* A, cal_matrix_t* Q, cal_matrix_t* R);

/**
 * @brief Perform Cholesky decomposition: A = L*L^T
 * 
 * Decomposes a symmetric positive-definite matrix A into a lower triangular matrix L
 * such that A = L*L^T.
 * 
 * The input matrix A must be:
 * - Square
 * - Symmetric (A = A^T)
 * - Positive-definite (all eigenvalues > 0)
 * 
 * Algorithm (Cholesky-Banachiewicz):
 * 1. For each row i:
 *    - Compute diagonal element L[i,i] = sqrt(A[i,i] - sum(L[i,k]^2))
 *    - For each column j > i:
 *      - Compute L[j,i] = (A[j,i] - sum(L[j,k]*L[i,k])) / L[i,i]
 * 
 * @param[in] A Input symmetric positive-definite matrix (n × n)
 * @param[out] L Lower triangular matrix (n × n, must be pre-allocated)
 *               Upper triangular part is not modified
 * @return CAL_OK on success, CAL_ERROR_INVALID_PARAM if matrix is not positive-definite, error code otherwise
 * 
 * @note Requirements: 10.2.8
 * @note Time complexity: O(n^3)
 * @note This is more efficient than LU decomposition for symmetric positive-definite matrices
 */
cal_error_t cal_matrix_cholesky_decomposition(const cal_matrix_t* A, cal_matrix_t* L);

#ifdef __cplusplus
}
#endif

#endif /* CAL_MATRIX_H */
