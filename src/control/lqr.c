/**
 * @file lqr.c
 * @brief Linear Quadratic Regulator (LQR) Control Algorithm Implementation
 */

#include "cal_lqr.h"
#include "cal_math.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

/**
 * @brief Helper function to allocate matrix data
 */
static cal_error_t allocate_matrix(cal_matrix_t* mat, uint32_t rows, uint32_t cols) {
    if (mat == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    mat->rows = rows;
    mat->cols = cols;
    mat->data = (cal_real_t*)calloc(rows * cols, sizeof(cal_real_t));
    
    if (mat->data == NULL) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    return CAL_OK;
}

/**
 * @brief Helper function to free matrix data
 */
static void free_matrix(cal_matrix_t* mat) {
    if (mat != NULL && mat->data != NULL) {
        free(mat->data);
        mat->data = NULL;
        mat->rows = 0;
        mat->cols = 0;
    }
}

/**
 * @brief Helper function to compute Frobenius norm of matrix difference
 */
static cal_real_t matrix_diff_norm(const cal_matrix_t* A, const cal_matrix_t* B) {
    if (A == NULL || B == NULL || A->data == NULL || B->data == NULL) {
        return INFINITY;
    }
    
    if (A->rows != B->rows || A->cols != B->cols) {
        return INFINITY;
    }
    
    cal_real_t sum = 0.0;
    uint32_t size = A->rows * A->cols;
    
    for (uint32_t i = 0; i < size; i++) {
        cal_real_t diff = A->data[i] - B->data[i];
        sum += diff * diff;
    }
    
    return cal_sqrt(sum);
}

/**
 * @brief Solve discrete-time Algebraic Riccati Equation using iterative method
 * P = A'*P*A - A'*P*B*(R + B'*P*B)^(-1)*B'*P*A + Q
 * 
 * This uses the discrete-time formulation which is more numerically stable.
 */
static cal_error_t solve_dare_iterative(const cal_matrix_t* A, const cal_matrix_t* B,
                                        const cal_matrix_t* Q, const cal_matrix_t* R,
                                        cal_matrix_t* P, cal_real_t tolerance, uint32_t max_iter) {
    if (A == NULL || B == NULL || Q == NULL || R == NULL || P == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    uint32_t n = A->rows;
    uint32_t m = B->cols;
    cal_error_t err;
    
    // Allocate temporary matrices
    cal_matrix_t A_T, B_T, P_old, temp_nn, temp_nm, temp_mm, temp_mm_inv;
    
    err = allocate_matrix(&A_T, n, n);
    if (err != CAL_OK) return err;
    
    err = allocate_matrix(&B_T, m, n);
    if (err != CAL_OK) {
        free_matrix(&A_T);
        return err;
    }
    
    err = allocate_matrix(&P_old, n, n);
    if (err != CAL_OK) {
        free_matrix(&A_T);
        free_matrix(&B_T);
        return err;
    }
    
    err = allocate_matrix(&temp_nn, n, n);
    if (err != CAL_OK) {
        free_matrix(&A_T);
        free_matrix(&B_T);
        free_matrix(&P_old);
        return err;
    }
    
    err = allocate_matrix(&temp_nm, n, m);
    if (err != CAL_OK) {
        free_matrix(&A_T);
        free_matrix(&B_T);
        free_matrix(&P_old);
        free_matrix(&temp_nn);
        return err;
    }
    
    err = allocate_matrix(&temp_mm, m, m);
    if (err != CAL_OK) {
        free_matrix(&A_T);
        free_matrix(&B_T);
        free_matrix(&P_old);
        free_matrix(&temp_nn);
        free_matrix(&temp_nm);
        return err;
    }
    
    err = allocate_matrix(&temp_mm_inv, m, m);
    if (err != CAL_OK) {
        free_matrix(&A_T);
        free_matrix(&B_T);
        free_matrix(&P_old);
        free_matrix(&temp_nn);
        free_matrix(&temp_nm);
        free_matrix(&temp_mm);
        return err;
    }
    
    // Compute A', B'
    err = cal_matrix_transpose(A, &A_T);
    if (err != CAL_OK) goto cleanup;
    
    err = cal_matrix_transpose(B, &B_T);
    if (err != CAL_OK) goto cleanup;
    
    // Initialize P = Q
    memcpy(P->data, Q->data, n * n * sizeof(cal_real_t));
    
    // Discrete-time Riccati iteration
    // P_new = A'*P*A - A'*P*B*(R + B'*P*B)^(-1)*B'*P*A + Q
    
    for (uint32_t iter = 0; iter < max_iter; iter++) {
        // Save old P
        memcpy(P_old.data, P->data, n * n * sizeof(cal_real_t));
        
        // Compute temp_nm = P * B
        err = cal_matrix_multiply(P, B, &temp_nm);
        if (err != CAL_OK) goto cleanup;
        
        // Compute temp_mm = B' * temp_nm = B' * P * B
        err = cal_matrix_multiply(&B_T, &temp_nm, &temp_mm);
        if (err != CAL_OK) goto cleanup;
        
        // temp_mm = R + B' * P * B
        for (uint32_t i = 0; i < m * m; i++) {
            temp_mm.data[i] += R->data[i];
        }
        
        // Compute inverse: temp_mm_inv = (R + B' * P * B)^(-1)
        err = cal_matrix_inverse_gauss(&temp_mm, &temp_mm_inv);
        if (err != CAL_OK) goto cleanup;
        
        // Recompute temp_nm = P * B (for next step)
        err = cal_matrix_multiply(P, B, &temp_nm);
        if (err != CAL_OK) goto cleanup;
        
        // temp_nn = A' * P
        err = cal_matrix_multiply(&A_T, P, &temp_nn);
        if (err != CAL_OK) goto cleanup;
        
        // Allocate temp matrices for intermediate results
        cal_matrix_t temp1_mn, temp2_nn, temp3_nm;
        err = allocate_matrix(&temp1_mn, m, n);
        if (err != CAL_OK) goto cleanup;
        
        err = allocate_matrix(&temp2_nn, n, n);
        if (err != CAL_OK) {
            free_matrix(&temp1_mn);
            goto cleanup;
        }
        
        err = allocate_matrix(&temp3_nm, n, m);
        if (err != CAL_OK) {
            free_matrix(&temp1_mn);
            free_matrix(&temp2_nn);
            goto cleanup;
        }
        
        // Compute: A' * P * A
        // temp_nn = A' * P (already computed above)
        // temp2_nn = temp_nn * A = A' * P * A
        err = cal_matrix_multiply(&temp_nn, A, &temp2_nn);
        if (err != CAL_OK) {
            free_matrix(&temp1_mn);
            free_matrix(&temp2_nn);
            free_matrix(&temp3_nm);
            goto cleanup;
        }
        
        // Compute: A' * P * B * (R + B' * P * B)^(-1) * B' * P * A
        // temp3_nm = A' * P * B
        err = cal_matrix_multiply(&temp_nn, B, &temp3_nm);
        if (err != CAL_OK) {
            free_matrix(&temp1_mn);
            free_matrix(&temp2_nn);
            free_matrix(&temp3_nm);
            goto cleanup;
        }
        
        // temp1_mn = (R + B' * P * B)^(-1) * B' * P
        err = cal_matrix_multiply(&temp_mm_inv, &B_T, &temp1_mn);
        if (err != CAL_OK) {
            free_matrix(&temp1_mn);
            free_matrix(&temp2_nn);
            free_matrix(&temp3_nm);
            goto cleanup;
        }
        
        // temp_nn = temp1_mn * P = (R + B' * P * B)^(-1) * B' * P
        cal_matrix_t temp4_mn;
        err = allocate_matrix(&temp4_mn, m, n);
        if (err != CAL_OK) {
            free_matrix(&temp1_mn);
            free_matrix(&temp2_nn);
            free_matrix(&temp3_nm);
            goto cleanup;
        }
        
        err = cal_matrix_multiply(&temp1_mn, P, &temp4_mn);
        if (err != CAL_OK) {
            free_matrix(&temp1_mn);
            free_matrix(&temp2_nn);
            free_matrix(&temp3_nm);
            free_matrix(&temp4_mn);
            goto cleanup;
        }
        
        // temp_nn = temp3_nm * temp4_mn = A' * P * B * (...)^(-1) * B' * P
        cal_matrix_t temp5_nn;
        err = allocate_matrix(&temp5_nn, n, n);
        if (err != CAL_OK) {
            free_matrix(&temp1_mn);
            free_matrix(&temp2_nn);
            free_matrix(&temp3_nm);
            free_matrix(&temp4_mn);
            goto cleanup;
        }
        
        err = cal_matrix_multiply(&temp3_nm, &temp4_mn, &temp5_nn);
        if (err != CAL_OK) {
            free_matrix(&temp1_mn);
            free_matrix(&temp2_nn);
            free_matrix(&temp3_nm);
            free_matrix(&temp4_mn);
            free_matrix(&temp5_nn);
            goto cleanup;
        }
        
        // temp_nn = temp5_nn * A = A' * P * B * (...)^(-1) * B' * P * A
        cal_matrix_t temp6_nn;
        err = allocate_matrix(&temp6_nn, n, n);
        if (err != CAL_OK) {
            free_matrix(&temp1_mn);
            free_matrix(&temp2_nn);
            free_matrix(&temp3_nm);
            free_matrix(&temp4_mn);
            free_matrix(&temp5_nn);
            goto cleanup;
        }
        
        err = cal_matrix_multiply(&temp5_nn, A, &temp6_nn);
        if (err != CAL_OK) {
            free_matrix(&temp1_mn);
            free_matrix(&temp2_nn);
            free_matrix(&temp3_nm);
            free_matrix(&temp4_mn);
            free_matrix(&temp5_nn);
            free_matrix(&temp6_nn);
            goto cleanup;
        }
        
        // P = A' * P * A - temp6_nn + Q
        for (uint32_t i = 0; i < n * n; i++) {
            P->data[i] = temp2_nn.data[i] - temp6_nn.data[i] + Q->data[i];
        }
        
        free_matrix(&temp1_mn);
        free_matrix(&temp2_nn);
        free_matrix(&temp3_nm);
        free_matrix(&temp4_mn);
        free_matrix(&temp5_nn);
        free_matrix(&temp6_nn);
        
        // Check convergence
        cal_real_t diff = matrix_diff_norm(P, &P_old);
        if (diff < tolerance) {
            err = CAL_OK;
            break;
        }
        
        if (iter == max_iter - 1) {
            err = CAL_ERROR_NOT_CONVERGED;
        }
    }
    
cleanup:
    free_matrix(&A_T);
    free_matrix(&B_T);
    free_matrix(&P_old);
    free_matrix(&temp_nn);
    free_matrix(&temp_nm);
    free_matrix(&temp_mm);
    free_matrix(&temp_mm_inv);
    
    return err;
}

cal_error_t cal_lqr_init(cal_lqr_t* lqr, uint32_t n_states, uint32_t n_inputs) {
    if (lqr == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (n_states == 0 || n_inputs == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    lqr->n_states = n_states;
    lqr->n_inputs = n_inputs;
    lqr->tolerance = 1e-6;
    lqr->max_iterations = 1000;
    
    // Allocate matrices
    cal_error_t err;
    
    err = allocate_matrix(&lqr->A, n_states, n_states);
    if (err != CAL_OK) return err;
    
    err = allocate_matrix(&lqr->B, n_states, n_inputs);
    if (err != CAL_OK) {
        free_matrix(&lqr->A);
        return err;
    }
    
    err = allocate_matrix(&lqr->Q, n_states, n_states);
    if (err != CAL_OK) {
        free_matrix(&lqr->A);
        free_matrix(&lqr->B);
        return err;
    }
    
    err = allocate_matrix(&lqr->R, n_inputs, n_inputs);
    if (err != CAL_OK) {
        free_matrix(&lqr->A);
        free_matrix(&lqr->B);
        free_matrix(&lqr->Q);
        return err;
    }
    
    err = allocate_matrix(&lqr->K, n_inputs, n_states);
    if (err != CAL_OK) {
        free_matrix(&lqr->A);
        free_matrix(&lqr->B);
        free_matrix(&lqr->Q);
        free_matrix(&lqr->R);
        return err;
    }
    
    err = allocate_matrix(&lqr->P, n_states, n_states);
    if (err != CAL_OK) {
        free_matrix(&lqr->A);
        free_matrix(&lqr->B);
        free_matrix(&lqr->Q);
        free_matrix(&lqr->R);
        free_matrix(&lqr->K);
        return err;
    }
    
    return CAL_OK;
}

cal_error_t cal_lqr_set_system(cal_lqr_t* lqr,
                               const cal_real_t* A_data,
                               const cal_real_t* B_data) {
    if (lqr == NULL || A_data == NULL || B_data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Copy A matrix
    memcpy(lqr->A.data, A_data, lqr->n_states * lqr->n_states * sizeof(cal_real_t));
    
    // Copy B matrix
    memcpy(lqr->B.data, B_data, lqr->n_states * lqr->n_inputs * sizeof(cal_real_t));
    
    return CAL_OK;
}

cal_error_t cal_lqr_set_cost(cal_lqr_t* lqr,
                             const cal_real_t* Q_data,
                             const cal_real_t* R_data) {
    if (lqr == NULL || Q_data == NULL || R_data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Copy Q matrix
    memcpy(lqr->Q.data, Q_data, lqr->n_states * lqr->n_states * sizeof(cal_real_t));
    
    // Copy R matrix
    memcpy(lqr->R.data, R_data, lqr->n_inputs * lqr->n_inputs * sizeof(cal_real_t));
    
    return CAL_OK;
}

cal_error_t cal_lqr_set_solver_params(cal_lqr_t* lqr,
                                      cal_real_t tolerance,
                                      uint32_t max_iterations) {
    if (lqr == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (tolerance <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    lqr->tolerance = tolerance;
    lqr->max_iterations = max_iterations;
    
    return CAL_OK;
}

cal_error_t cal_lqr_compute_gain(cal_lqr_t* lqr) {
    if (lqr == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    cal_error_t err;
    
    // Solve the discrete-time Algebraic Riccati Equation
    // (using discrete-time formulation for better numerical stability)
    err = solve_dare_iterative(&lqr->A, &lqr->B, &lqr->Q, &lqr->R, 
                               &lqr->P, lqr->tolerance, lqr->max_iterations);
    if (err != CAL_OK) {
        return err;
    }
    
    // Compute optimal gain: K = R^(-1) * B' * P
    uint32_t n = lqr->n_states;
    uint32_t m = lqr->n_inputs;
    
    cal_matrix_t R_inv, B_T, temp;
    
    err = allocate_matrix(&R_inv, m, m);
    if (err != CAL_OK) return err;
    
    err = allocate_matrix(&B_T, m, n);
    if (err != CAL_OK) {
        free_matrix(&R_inv);
        return err;
    }
    
    err = allocate_matrix(&temp, m, n);
    if (err != CAL_OK) {
        free_matrix(&R_inv);
        free_matrix(&B_T);
        return err;
    }
    
    // Compute R^(-1)
    err = cal_matrix_inverse_gauss(&lqr->R, &R_inv);
    if (err != CAL_OK) {
        free_matrix(&R_inv);
        free_matrix(&B_T);
        free_matrix(&temp);
        return err;
    }
    
    // Compute B'
    err = cal_matrix_transpose(&lqr->B, &B_T);
    if (err != CAL_OK) {
        free_matrix(&R_inv);
        free_matrix(&B_T);
        free_matrix(&temp);
        return err;
    }
    
    // temp = B' * P
    err = cal_matrix_multiply(&B_T, &lqr->P, &temp);
    if (err != CAL_OK) {
        free_matrix(&R_inv);
        free_matrix(&B_T);
        free_matrix(&temp);
        return err;
    }
    
    // K = R^(-1) * temp
    err = cal_matrix_multiply(&R_inv, &temp, &lqr->K);
    
    free_matrix(&R_inv);
    free_matrix(&B_T);
    free_matrix(&temp);
    
    return err;
}

cal_error_t cal_lqr_control(const cal_lqr_t* lqr,
                            const cal_real_t* state,
                            cal_real_t* control) {
    if (lqr == NULL || state == NULL || control == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Compute u = -K * x
    for (uint32_t i = 0; i < lqr->n_inputs; i++) {
        cal_real_t sum = 0.0;
        for (uint32_t j = 0; j < lqr->n_states; j++) {
            sum += lqr->K.data[i * lqr->n_states + j] * state[j];
        }
        control[i] = -sum;
    }
    
    return CAL_OK;
}

cal_error_t cal_lqr_free(cal_lqr_t* lqr) {
    if (lqr == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    free_matrix(&lqr->A);
    free_matrix(&lqr->B);
    free_matrix(&lqr->Q);
    free_matrix(&lqr->R);
    free_matrix(&lqr->K);
    free_matrix(&lqr->P);
    
    lqr->n_states = 0;
    lqr->n_inputs = 0;
    
    return CAL_OK;
}
