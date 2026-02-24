/**
 * @file pole_placement.c
 * @brief Pole Placement Control Algorithm Implementation
 */

#include "cal_pole_placement.h"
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
 * @brief Helper function to set matrix to identity
 */
static void set_identity(cal_matrix_t* mat) {
    if (mat == NULL || mat->data == NULL) return;
    
    memset(mat->data, 0, mat->rows * mat->cols * sizeof(cal_real_t));
    for (uint32_t i = 0; i < mat->rows && i < mat->cols; i++) {
        mat->data[i * mat->cols + i] = 1.0;
    }
}

cal_error_t cal_pole_placement_init(cal_pole_placement_t* pp, uint32_t n_states, uint32_t n_inputs) {
    if (pp == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (n_states == 0 || n_inputs == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Currently only support SISO systems
    if (n_inputs != 1) {
        return CAL_ERROR_NOT_IMPLEMENTED;
    }
    
    pp->n_states = n_states;
    pp->n_inputs = n_inputs;
    
    // Allocate matrices
    cal_error_t err;
    
    err = allocate_matrix(&pp->A, n_states, n_states);
    if (err != CAL_OK) return err;
    
    err = allocate_matrix(&pp->B, n_states, n_inputs);
    if (err != CAL_OK) {
        free_matrix(&pp->A);
        return err;
    }
    
    err = allocate_matrix(&pp->K, n_inputs, n_states);
    if (err != CAL_OK) {
        free_matrix(&pp->A);
        free_matrix(&pp->B);
        return err;
    }
    
    // Allocate desired poles array
    pp->desired_poles = (cal_real_t*)calloc(n_states, sizeof(cal_real_t));
    if (pp->desired_poles == NULL) {
        free_matrix(&pp->A);
        free_matrix(&pp->B);
        free_matrix(&pp->K);
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    return CAL_OK;
}

cal_error_t cal_pole_placement_set_system(cal_pole_placement_t* pp,
                                          const cal_real_t* A_data,
                                          const cal_real_t* B_data) {
    if (pp == NULL || A_data == NULL || B_data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Copy A matrix
    memcpy(pp->A.data, A_data, pp->n_states * pp->n_states * sizeof(cal_real_t));
    
    // Copy B matrix
    memcpy(pp->B.data, B_data, pp->n_states * pp->n_inputs * sizeof(cal_real_t));
    
    return CAL_OK;
}

cal_error_t cal_pole_placement_set_poles(cal_pole_placement_t* pp, const cal_real_t* poles) {
    if (pp == NULL || poles == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    memcpy(pp->desired_poles, poles, pp->n_states * sizeof(cal_real_t));
    
    return CAL_OK;
}

cal_error_t cal_pole_placement_compute_gain(cal_pole_placement_t* pp) {
    if (pp == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    uint32_t n = pp->n_states;
    cal_error_t err;
    
    // Step 1: Compute controllability matrix C = [B AB A^2B ... A^(n-1)B]
    cal_matrix_t C;
    err = allocate_matrix(&C, n, n);
    if (err != CAL_OK) return err;
    
    // Temporary matrices for A^i * B
    cal_matrix_t temp1, temp2;
    err = allocate_matrix(&temp1, n, 1);
    if (err != CAL_OK) {
        free_matrix(&C);
        return err;
    }
    
    err = allocate_matrix(&temp2, n, 1);
    if (err != CAL_OK) {
        free_matrix(&C);
        free_matrix(&temp1);
        return err;
    }
    
    // Copy B to first column of C
    for (uint32_t i = 0; i < n; i++) {
        C.data[i * n + 0] = pp->B.data[i];
    }
    
    // Copy B to temp1
    memcpy(temp1.data, pp->B.data, n * sizeof(cal_real_t));
    
    // Compute A^i * B for i = 1 to n-1
    for (uint32_t col = 1; col < n; col++) {
        // temp2 = A * temp1
        err = cal_matrix_multiply(&pp->A, &temp1, &temp2);
        if (err != CAL_OK) {
            free_matrix(&C);
            free_matrix(&temp1);
            free_matrix(&temp2);
            return err;
        }
        
        // Copy temp2 to column col of C
        for (uint32_t i = 0; i < n; i++) {
            C.data[i * n + col] = temp2.data[i];
        }
        
        // temp1 = temp2 for next iteration
        memcpy(temp1.data, temp2.data, n * sizeof(cal_real_t));
    }
    
    free_matrix(&temp1);
    free_matrix(&temp2);
    
    // Step 2: Compute inverse of controllability matrix
    cal_matrix_t C_inv;
    err = allocate_matrix(&C_inv, n, n);
    if (err != CAL_OK) {
        free_matrix(&C);
        return err;
    }
    
    err = cal_matrix_inverse_gauss(&C, &C_inv);
    if (err != CAL_OK) {
        free_matrix(&C);
        free_matrix(&C_inv);
        return err;  // System is not controllable
    }
    
    free_matrix(&C);
    
    // Step 3: Compute characteristic polynomial coefficients
    // alpha(s) = s^n + a_(n-1)*s^(n-1) + ... + a_1*s + a_0
    // For desired poles p_1, p_2, ..., p_n:
    // alpha(s) = (s - p_1)(s - p_2)...(s - p_n)
    
    cal_real_t* alpha = (cal_real_t*)calloc(n + 1, sizeof(cal_real_t));
    if (alpha == NULL) {
        free_matrix(&C_inv);
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // Initialize: alpha(s) = 1
    alpha[n] = 1.0;
    
    // Multiply by (s - p_i) for each pole
    for (uint32_t i = 0; i < n; i++) {
        cal_real_t pole = pp->desired_poles[i];
        
        // Multiply current polynomial by (s - pole)
        for (int32_t j = 0; j < (int32_t)n; j++) {
            alpha[j] = alpha[j] - pole * alpha[j + 1];
        }
    }
    
    // Step 4: Evaluate alpha(A) = A^n + a_(n-1)*A^(n-1) + ... + a_1*A + a_0*I
    cal_matrix_t alpha_A;
    err = allocate_matrix(&alpha_A, n, n);
    if (err != CAL_OK) {
        free(alpha);
        free_matrix(&C_inv);
        return err;
    }
    
    // Initialize alpha_A = a_0 * I
    set_identity(&alpha_A);
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j < n; j++) {
            alpha_A.data[i * n + j] *= alpha[0];
        }
    }
    
    // Compute powers of A and add to alpha_A
    cal_matrix_t A_power, A_power_next;
    err = allocate_matrix(&A_power, n, n);
    if (err != CAL_OK) {
        free(alpha);
        free_matrix(&C_inv);
        free_matrix(&alpha_A);
        return err;
    }
    
    err = allocate_matrix(&A_power_next, n, n);
    if (err != CAL_OK) {
        free(alpha);
        free_matrix(&C_inv);
        free_matrix(&alpha_A);
        free_matrix(&A_power);
        return err;
    }
    
    // A_power = A
    memcpy(A_power.data, pp->A.data, n * n * sizeof(cal_real_t));
    
    for (uint32_t k = 1; k <= n; k++) {
        // Add a_k * A^k to alpha_A
        for (uint32_t i = 0; i < n; i++) {
            for (uint32_t j = 0; j < n; j++) {
                alpha_A.data[i * n + j] += alpha[k] * A_power.data[i * n + j];
            }
        }
        
        // Compute next power: A_power_next = A * A_power
        if (k < n) {
            err = cal_matrix_multiply(&pp->A, &A_power, &A_power_next);
            if (err != CAL_OK) {
                free(alpha);
                free_matrix(&C_inv);
                free_matrix(&alpha_A);
                free_matrix(&A_power);
                free_matrix(&A_power_next);
                return err;
            }
            memcpy(A_power.data, A_power_next.data, n * n * sizeof(cal_real_t));
        }
    }
    
    free(alpha);
    free_matrix(&A_power);
    free_matrix(&A_power_next);
    
    // Step 5: Compute K = [0 0 ... 0 1] * C_inv * alpha_A
    // First compute: temp = C_inv * alpha_A
    cal_matrix_t temp;
    err = allocate_matrix(&temp, n, n);
    if (err != CAL_OK) {
        free_matrix(&C_inv);
        free_matrix(&alpha_A);
        return err;
    }
    
    err = cal_matrix_multiply(&C_inv, &alpha_A, &temp);
    if (err != CAL_OK) {
        free_matrix(&C_inv);
        free_matrix(&alpha_A);
        free_matrix(&temp);
        return err;
    }
    
    free_matrix(&C_inv);
    free_matrix(&alpha_A);
    
    // K = last row of temp (since [0 0 ... 0 1] selects last row)
    for (uint32_t j = 0; j < n; j++) {
        pp->K.data[j] = temp.data[(n - 1) * n + j];
    }
    
    free_matrix(&temp);
    
    return CAL_OK;
}

cal_error_t cal_pole_placement_control(const cal_pole_placement_t* pp,
                                       const cal_real_t* state,
                                       cal_real_t* control) {
    if (pp == NULL || state == NULL || control == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Compute u = -K * x
    cal_real_t sum = 0.0;
    for (uint32_t i = 0; i < pp->n_states; i++) {
        sum += pp->K.data[i] * state[i];
    }
    
    control[0] = -sum;
    
    return CAL_OK;
}

cal_error_t cal_pole_placement_free(cal_pole_placement_t* pp) {
    if (pp == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    free_matrix(&pp->A);
    free_matrix(&pp->B);
    free_matrix(&pp->K);
    
    if (pp->desired_poles != NULL) {
        free(pp->desired_poles);
        pp->desired_poles = NULL;
    }
    
    pp->n_states = 0;
    pp->n_inputs = 0;
    
    return CAL_OK;
}
