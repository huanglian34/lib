/**
 * @file cal_matrix.c
 * @brief Matrix operations implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_matrix.h"
#include "cal_config.h"
#include <stddef.h>
#include <math.h>

/**
 * @brief Add two matrices: C = A + B
 */
cal_error_t cal_matrix_add(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C) {
    /* Parameter validation */
    if (A == NULL || B == NULL || C == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->data == NULL || B->data == NULL || C->data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Check dimension compatibility */
    if (A->rows != B->rows || A->cols != B->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    if (C->rows != A->rows || C->cols != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    /* Perform element-wise addition */
    uint32_t total_elements = A->rows * A->cols;
    for (uint32_t i = 0; i < total_elements; i++) {
        C->data[i] = A->data[i] + B->data[i];
    }
    
    return CAL_OK;
}

/**
 * @brief Subtract two matrices: C = A - B
 */
cal_error_t cal_matrix_sub(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C) {
    /* Parameter validation */
    if (A == NULL || B == NULL || C == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->data == NULL || B->data == NULL || C->data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Check dimension compatibility */
    if (A->rows != B->rows || A->cols != B->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    if (C->rows != A->rows || C->cols != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    /* Perform element-wise subtraction */
    uint32_t total_elements = A->rows * A->cols;
    for (uint32_t i = 0; i < total_elements; i++) {
        C->data[i] = A->data[i] - B->data[i];
    }
    
    return CAL_OK;
}

/**
 * @brief Multiply two matrices: C = A * B
 */
cal_error_t cal_matrix_multiply(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C) {
    /* Parameter validation */
    if (A == NULL || B == NULL || C == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->data == NULL || B->data == NULL || C->data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Check dimension compatibility for multiplication */
    if (A->cols != B->rows) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    /* Check output matrix dimensions */
    if (C->rows != A->rows || C->cols != B->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    /* Perform matrix multiplication */
    /* C[i,j] = sum(A[i,k] * B[k,j]) for k = 0 to A->cols-1 */
    for (uint32_t i = 0; i < A->rows; i++) {
        for (uint32_t j = 0; j < B->cols; j++) {
            cal_real_t sum = 0.0;
            for (uint32_t k = 0; k < A->cols; k++) {
                sum += A->data[i * A->cols + k] * B->data[k * B->cols + j];
            }
            C->data[i * C->cols + j] = sum;
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Transpose a matrix: B = A^T
 */
cal_error_t cal_matrix_transpose(const cal_matrix_t* A, cal_matrix_t* B) {
    /* Parameter validation */
    if (A == NULL || B == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->data == NULL || B->data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Check output matrix dimensions */
    if (B->rows != A->cols || B->cols != A->rows) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    /* Perform transpose */
    /* B[j,i] = A[i,j] */
    for (uint32_t i = 0; i < A->rows; i++) {
        for (uint32_t j = 0; j < A->cols; j++) {
            B->data[j * B->cols + i] = A->data[i * A->cols + j];
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Compute matrix inverse using Gaussian elimination: B = A^(-1)
 * 
 * Uses Gaussian elimination with partial pivoting to compute the inverse.
 * Creates an augmented matrix [A | I] and transforms it to [I | A^(-1)].
 */
cal_error_t cal_matrix_inverse_gauss(const cal_matrix_t* A, cal_matrix_t* B) {
    /* Parameter validation */
    if (A == NULL || B == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->data == NULL || B->data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Check that matrix is square */
    if (A->rows != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    /* Check output matrix dimensions */
    if (B->rows != A->rows || B->cols != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    uint32_t n = A->rows;
    const cal_real_t epsilon = (cal_real_t)1e-10;
    
    /* Create augmented matrix [A | I] with size n × 2n */
    /* We'll work in-place on a temporary buffer */
    cal_real_t aug[CAL_MAX_MATRIX_SIZE * CAL_MAX_MATRIX_SIZE * 2];
    
    if (n > CAL_MAX_MATRIX_SIZE) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    /* Initialize augmented matrix: copy A to left side, identity to right side */
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j < n; j++) {
            aug[i * (2 * n) + j] = A->data[i * n + j];
            aug[i * (2 * n) + (n + j)] = (i == j) ? (cal_real_t)1.0 : (cal_real_t)0.0;
        }
    }
    
    /* Forward elimination with partial pivoting */
    for (uint32_t k = 0; k < n; k++) {
        /* Find pivot (largest element in column k, rows k to n-1) */
        uint32_t pivot_row = k;
        cal_real_t max_val = CAL_ABS(aug[k * (2 * n) + k]);
        
        for (uint32_t i = k + 1; i < n; i++) {
            cal_real_t val = CAL_ABS(aug[i * (2 * n) + k]);
            if (val > max_val) {
                max_val = val;
                pivot_row = i;
            }
        }
        
        /* Check for singular matrix */
        if (max_val < epsilon) {
            return CAL_ERROR_SINGULAR_MATRIX;
        }
        
        /* Swap rows k and pivot_row if needed */
        if (pivot_row != k) {
            for (uint32_t j = 0; j < 2 * n; j++) {
                cal_real_t temp = aug[k * (2 * n) + j];
                aug[k * (2 * n) + j] = aug[pivot_row * (2 * n) + j];
                aug[pivot_row * (2 * n) + j] = temp;
            }
        }
        
        /* Scale pivot row to make diagonal element 1 */
        cal_real_t pivot = aug[k * (2 * n) + k];
        for (uint32_t j = 0; j < 2 * n; j++) {
            aug[k * (2 * n) + j] /= pivot;
        }
        
        /* Eliminate column k in all other rows */
        for (uint32_t i = 0; i < n; i++) {
            if (i != k) {
                cal_real_t factor = aug[i * (2 * n) + k];
                for (uint32_t j = 0; j < 2 * n; j++) {
                    aug[i * (2 * n) + j] -= factor * aug[k * (2 * n) + j];
                }
            }
        }
    }
    
    /* Extract inverse matrix from right side of augmented matrix */
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j < n; j++) {
            B->data[i * n + j] = aug[i * (2 * n) + (n + j)];
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Perform LU decomposition with partial pivoting: A = P * L * U
 * 
 * Helper function for LU-based matrix inversion.
 * Decomposes matrix A into lower triangular L, upper triangular U, and permutation P.
 * 
 * @param[in] A Input matrix (n × n)
 * @param[out] LU Combined L and U matrix (n × n, L below diagonal, U on and above diagonal)
 * @param[out] P Permutation vector (size n, P[i] = original row index)
 * @param[in] n Matrix dimension
 * @return CAL_OK on success, CAL_ERROR_SINGULAR_MATRIX if matrix is singular
 */
static cal_error_t cal_matrix_lu_decompose(const cal_matrix_t* A, cal_real_t* LU, uint32_t* P, uint32_t n) {
    const cal_real_t epsilon = (cal_real_t)1e-10;
    
    /* Initialize LU with A and P with identity permutation */
    for (uint32_t i = 0; i < n; i++) {
        P[i] = i;
        for (uint32_t j = 0; j < n; j++) {
            LU[i * n + j] = A->data[i * n + j];
        }
    }
    
    /* Perform LU decomposition with partial pivoting */
    for (uint32_t k = 0; k < n; k++) {
        /* Find pivot */
        uint32_t pivot_row = k;
        cal_real_t max_val = CAL_ABS(LU[k * n + k]);
        
        for (uint32_t i = k + 1; i < n; i++) {
            cal_real_t val = CAL_ABS(LU[i * n + k]);
            if (val > max_val) {
                max_val = val;
                pivot_row = i;
            }
        }
        
        /* Check for singular matrix */
        if (max_val < epsilon) {
            return CAL_ERROR_SINGULAR_MATRIX;
        }
        
        /* Swap rows in LU and P */
        if (pivot_row != k) {
            /* Swap in LU */
            for (uint32_t j = 0; j < n; j++) {
                cal_real_t temp = LU[k * n + j];
                LU[k * n + j] = LU[pivot_row * n + j];
                LU[pivot_row * n + j] = temp;
            }
            /* Swap in P */
            uint32_t temp_p = P[k];
            P[k] = P[pivot_row];
            P[pivot_row] = temp_p;
        }
        
        /* Compute multipliers and update submatrix */
        for (uint32_t i = k + 1; i < n; i++) {
            LU[i * n + k] /= LU[k * n + k];  /* Store multiplier in L part */
            
            for (uint32_t j = k + 1; j < n; j++) {
                LU[i * n + j] -= LU[i * n + k] * LU[k * n + j];
            }
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Solve L * y = b using forward substitution
 * 
 * Helper function for LU-based matrix inversion.
 * L is lower triangular with implicit 1's on diagonal.
 * 
 * @param[in] LU Combined LU matrix
 * @param[in] b Right-hand side vector
 * @param[out] y Solution vector
 * @param[in] n Matrix dimension
 */
static void cal_matrix_forward_substitution(const cal_real_t* LU, const cal_real_t* b, cal_real_t* y, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) {
        y[i] = b[i];
        for (uint32_t j = 0; j < i; j++) {
            y[i] -= LU[i * n + j] * y[j];
        }
        /* L has implicit 1's on diagonal, so no division needed */
    }
}

/**
 * @brief Solve U * x = y using backward substitution
 * 
 * Helper function for LU-based matrix inversion.
 * U is upper triangular.
 * 
 * @param[in] LU Combined LU matrix
 * @param[in] y Right-hand side vector
 * @param[out] x Solution vector
 * @param[in] n Matrix dimension
 */
static void cal_matrix_backward_substitution(const cal_real_t* LU, const cal_real_t* y, cal_real_t* x, uint32_t n) {
    for (int32_t i = (int32_t)n - 1; i >= 0; i--) {
        x[i] = y[i];
        for (uint32_t j = i + 1; j < n; j++) {
            x[i] -= LU[i * n + j] * x[j];
        }
        x[i] /= LU[i * n + i];
    }
}

/**
 * @brief Compute matrix inverse using LU decomposition: B = A^(-1)
 * 
 * Uses LU decomposition with partial pivoting to compute the inverse.
 * For each column of the identity matrix, solves the system A * x = e_i.
 */
cal_error_t cal_matrix_inverse_lu(const cal_matrix_t* A, cal_matrix_t* B) {
    /* Parameter validation */
    if (A == NULL || B == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->data == NULL || B->data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Check that matrix is square */
    if (A->rows != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    /* Check output matrix dimensions */
    if (B->rows != A->rows || B->cols != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    uint32_t n = A->rows;
    
    if (n > CAL_MAX_MATRIX_SIZE) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    /* Allocate temporary storage */
    cal_real_t LU[CAL_MAX_MATRIX_SIZE * CAL_MAX_MATRIX_SIZE];
    uint32_t P[CAL_MAX_MATRIX_SIZE];
    cal_real_t b[CAL_MAX_MATRIX_SIZE];
    cal_real_t y[CAL_MAX_MATRIX_SIZE];
    cal_real_t x[CAL_MAX_MATRIX_SIZE];
    
    /* Perform LU decomposition */
    cal_error_t result = cal_matrix_lu_decompose(A, LU, P, n);
    if (result != CAL_OK) {
        return result;
    }
    
    /* Solve for each column of the inverse */
    for (uint32_t col = 0; col < n; col++) {
        /* Create permuted identity column vector */
        for (uint32_t i = 0; i < n; i++) {
            b[i] = (P[i] == col) ? (cal_real_t)1.0 : (cal_real_t)0.0;
        }
        
        /* Solve L * y = b */
        cal_matrix_forward_substitution(LU, b, y, n);
        
        /* Solve U * x = y */
        cal_matrix_backward_substitution(LU, y, x, n);
        
        /* Store result in column of B */
        for (uint32_t i = 0; i < n; i++) {
            B->data[i * n + col] = x[i];
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Perform LU decomposition with partial pivoting: P*A = L*U
 * 
 * Public interface for LU decomposition.
 * Decomposes matrix A into L and U stored in a single matrix.
 */
cal_error_t cal_matrix_lu_decomposition(const cal_matrix_t* A, cal_matrix_t* LU, uint32_t* P) {
    /* Parameter validation */
    if (A == NULL || LU == NULL || P == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->data == NULL || LU->data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Check that matrix is square */
    if (A->rows != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    /* Check output matrix dimensions */
    if (LU->rows != A->rows || LU->cols != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    uint32_t n = A->rows;
    
    if (n > CAL_MAX_MATRIX_SIZE) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    /* Call internal LU decomposition function */
    return cal_matrix_lu_decompose(A, LU->data, P, n);
}

/**
 * @brief Perform QR decomposition using Gram-Schmidt process: A = Q*R
 * 
 * Uses modified Gram-Schmidt algorithm for better numerical stability.
 */
cal_error_t cal_matrix_qr_decomposition(const cal_matrix_t* A, cal_matrix_t* Q, cal_matrix_t* R) {
    /* Parameter validation */
    if (A == NULL || Q == NULL || R == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->data == NULL || Q->data == NULL || R->data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    uint32_t m = A->rows;
    uint32_t n = A->cols;
    
    /* Check that m >= n (tall or square matrix) */
    if (m < n) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    /* Check output matrix dimensions */
    if (Q->rows != m || Q->cols != n) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    if (R->rows != n || R->cols != n) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    const cal_real_t epsilon = (cal_real_t)1e-10;
    
    /* Initialize R to zero */
    for (uint32_t i = 0; i < n * n; i++) {
        R->data[i] = (cal_real_t)0.0;
    }
    
    /* Copy A to Q initially */
    for (uint32_t i = 0; i < m * n; i++) {
        Q->data[i] = A->data[i];
    }
    
    /* Modified Gram-Schmidt process */
    for (uint32_t j = 0; j < n; j++) {
        /* Compute norm of column j */
        cal_real_t norm = (cal_real_t)0.0;
        for (uint32_t i = 0; i < m; i++) {
            cal_real_t val = Q->data[i * n + j];
            norm += val * val;
        }
        norm = CAL_SQRT(norm);
        
        /* Check for linear dependence */
        if (norm < epsilon) {
            return CAL_ERROR_SINGULAR_MATRIX;
        }
        
        /* Store norm in R[j,j] */
        R->data[j * n + j] = norm;
        
        /* Normalize column j of Q */
        for (uint32_t i = 0; i < m; i++) {
            Q->data[i * n + j] /= norm;
        }
        
        /* Orthogonalize remaining columns against column j */
        for (uint32_t k = j + 1; k < n; k++) {
            /* Compute projection: R[j,k] = Q[:,j]^T * Q[:,k] */
            cal_real_t projection = (cal_real_t)0.0;
            for (uint32_t i = 0; i < m; i++) {
                projection += Q->data[i * n + j] * Q->data[i * n + k];
            }
            
            /* Store in R */
            R->data[j * n + k] = projection;
            
            /* Subtract projection from column k: Q[:,k] -= R[j,k] * Q[:,j] */
            for (uint32_t i = 0; i < m; i++) {
                Q->data[i * n + k] -= projection * Q->data[i * n + j];
            }
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Perform Cholesky decomposition: A = L*L^T
 * 
 * Decomposes a symmetric positive-definite matrix into lower triangular matrix L.
 * Uses the Cholesky-Banachiewicz algorithm.
 */
cal_error_t cal_matrix_cholesky_decomposition(const cal_matrix_t* A, cal_matrix_t* L) {
    /* Parameter validation */
    if (A == NULL || L == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->data == NULL || L->data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Check that matrix is square */
    if (A->rows != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    /* Check output matrix dimensions */
    if (L->rows != A->rows || L->cols != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    uint32_t n = A->rows;
    const cal_real_t epsilon = (cal_real_t)1e-10;
    
    /* Initialize L to zero */
    for (uint32_t i = 0; i < n * n; i++) {
        L->data[i] = (cal_real_t)0.0;
    }
    
    /* Cholesky-Banachiewicz algorithm */
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j <= i; j++) {
            cal_real_t sum = (cal_real_t)0.0;
            
            if (j == i) {
                /* Diagonal element: L[i,i] = sqrt(A[i,i] - sum(L[i,k]^2)) */
                for (uint32_t k = 0; k < j; k++) {
                    cal_real_t val = L->data[i * n + k];
                    sum += val * val;
                }
                
                cal_real_t diag = A->data[i * n + i] - sum;
                
                /* Check for positive-definiteness */
                if (diag <= epsilon) {
                    return CAL_ERROR_INVALID_PARAM;  /* Matrix is not positive-definite */
                }
                
                L->data[i * n + i] = CAL_SQRT(diag);
            } else {
                /* Off-diagonal element: L[i,j] = (A[i,j] - sum(L[i,k]*L[j,k])) / L[j,j] */
                for (uint32_t k = 0; k < j; k++) {
                    sum += L->data[i * n + k] * L->data[j * n + k];
                }
                
                L->data[i * n + j] = (A->data[i * n + j] - sum) / L->data[j * n + j];
            }
        }
    }
    
    return CAL_OK;
}
