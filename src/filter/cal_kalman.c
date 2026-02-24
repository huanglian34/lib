/**
 * @file cal_kalman.c
 * @brief Kalman filter implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_kalman.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* Helper function prototypes for matrix operations */
static cal_error_t matrix_multiply(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C);
static cal_error_t matrix_multiply_transpose(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C);
static cal_error_t matrix_transpose_multiply(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C);
static cal_error_t matrix_add(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C);
static cal_error_t matrix_subtract(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C);
static cal_error_t matrix_copy(const cal_matrix_t* src, cal_matrix_t* dst);
static cal_error_t matrix_set_identity(cal_matrix_t* mat);
static cal_error_t matrix_invert(const cal_matrix_t* A, cal_matrix_t* A_inv);
static cal_error_t allocate_matrix(cal_matrix_t* mat, uint32_t rows, uint32_t cols);
static void free_matrix(cal_matrix_t* mat);

/**
 * @brief Initialize Kalman filter
 */
cal_error_t cal_kalman_init(cal_kalman_t* kalman, 
                            const cal_kalman_config_t* config,
                            const cal_matrix_t* initial_state,
                            const cal_matrix_t* initial_covariance)
{
    if (kalman == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->state_dim == 0 || config->measurement_dim == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Store dimensions */
    kalman->state_dim = config->state_dim;
    kalman->input_dim = config->input_dim;
    kalman->measurement_dim = config->measurement_dim;
    
    uint32_t n = config->state_dim;
    uint32_t p = config->measurement_dim;
    
    /* Store references to system matrices */
    kalman->A = config->A;
    kalman->B = config->B;
    kalman->H = config->H;
    kalman->Q = config->Q;
    kalman->R = config->R;
    
    /* Allocate state and covariance */
    cal_error_t err;
    err = allocate_matrix(&kalman->x, n, 1);
    if (err != CAL_OK) return err;
    
    err = allocate_matrix(&kalman->P, n, n);
    if (err != CAL_OK) {
        free_matrix(&kalman->x);
        return err;
    }
    
    /* Allocate working memory */
    err = allocate_matrix(&kalman->x_pred, n, 1);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&kalman->P_pred, n, n);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&kalman->K, n, p);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&kalman->innovation, p, 1);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&kalman->S, p, p);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&kalman->temp_nn, n, n);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&kalman->temp_np, n, p);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&kalman->temp_pn, p, n);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&kalman->temp_pp, p, p);
    if (err != CAL_OK) goto cleanup;
    
    /* Initialize state and covariance */
    return cal_kalman_reset(kalman, initial_state, initial_covariance);
    
cleanup:
    cal_kalman_free(kalman);
    return err;
}

/**
 * @brief Prediction step
 */
cal_error_t cal_kalman_predict(cal_kalman_t* kalman, const cal_matrix_t* u)
{
    if (kalman == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    cal_error_t err;
    
    /* x_pred = A*x */
    err = matrix_multiply(&kalman->A, &kalman->x, &kalman->x_pred);
    if (err != CAL_OK) return err;
    
    /* If control input exists: x_pred += B*u */
    if (u != NULL && kalman->input_dim > 0) {
        /* Compute B*u and add to x_pred element by element */
        for (uint32_t i = 0; i < kalman->state_dim; i++) {
            cal_real_t bu_i = 0.0;
            for (uint32_t j = 0; j < kalman->input_dim; j++) {
                bu_i += kalman->B.data[i * kalman->input_dim + j] * u->data[j];
            }
            kalman->x_pred.data[i] += bu_i;
        }
    }
    
    /* P_pred = A*P*A' + Q */
    /* First: temp_nn = A*P */
    err = matrix_multiply(&kalman->A, &kalman->P, &kalman->temp_nn);
    if (err != CAL_OK) return err;
    
    /* Then: P_pred = temp_nn*A' */
    err = matrix_multiply_transpose(&kalman->temp_nn, &kalman->A, &kalman->P_pred);
    if (err != CAL_OK) return err;
    
    /* Finally: P_pred += Q */
    err = matrix_add(&kalman->P_pred, &kalman->Q, &kalman->P_pred);
    if (err != CAL_OK) return err;
    
    return CAL_OK;
}

/**
 * @brief Update step
 */
cal_error_t cal_kalman_update(cal_kalman_t* kalman, const cal_matrix_t* z)
{
    if (kalman == NULL || z == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    cal_error_t err;
    
    /* innovation = z - H*x_pred */
    err = matrix_multiply(&kalman->H, &kalman->x_pred, &kalman->innovation);
    if (err != CAL_OK) return err;
    
    err = matrix_subtract(z, &kalman->innovation, &kalman->innovation);
    if (err != CAL_OK) return err;
    
    /* S = H*P_pred*H' + R */
    /* First: temp_pn = H*P_pred */
    err = matrix_multiply(&kalman->H, &kalman->P_pred, &kalman->temp_pn);
    if (err != CAL_OK) return err;
    
    /* Then: S = temp_pn*H' */
    err = matrix_multiply_transpose(&kalman->temp_pn, &kalman->H, &kalman->S);
    if (err != CAL_OK) return err;
    
    /* Finally: S += R */
    err = matrix_add(&kalman->S, &kalman->R, &kalman->S);
    if (err != CAL_OK) return err;
    
    /* K = P_pred*H' * inv(S) */
    /* First: temp_np = P_pred*H' */
    err = matrix_multiply_transpose(&kalman->P_pred, &kalman->H, &kalman->temp_np);
    if (err != CAL_OK) return err;
    
    /* Then: temp_pp = inv(S) */
    err = matrix_invert(&kalman->S, &kalman->temp_pp);
    if (err != CAL_OK) return err;
    
    /* Finally: K = temp_np * temp_pp */
    err = matrix_multiply(&kalman->temp_np, &kalman->temp_pp, &kalman->K);
    if (err != CAL_OK) return err;
    
    /* x = x_pred + K*innovation */
    err = matrix_multiply(&kalman->K, &kalman->innovation, &kalman->x);
    if (err != CAL_OK) return err;
    
    err = matrix_add(&kalman->x_pred, &kalman->x, &kalman->x);
    if (err != CAL_OK) return err;
    
    /* P = (I - K*H)*P_pred */
    /* First: temp_nn = K*H */
    err = matrix_multiply(&kalman->K, &kalman->H, &kalman->temp_nn);
    if (err != CAL_OK) return err;
    
    /* Then: temp_nn = I - temp_nn */
    for (uint32_t i = 0; i < kalman->state_dim; i++) {
        for (uint32_t j = 0; j < kalman->state_dim; j++) {
            uint32_t idx = i * kalman->state_dim + j;
            if (i == j) {
                kalman->temp_nn.data[idx] = (cal_real_t)1.0 - kalman->temp_nn.data[idx];
            } else {
                kalman->temp_nn.data[idx] = -kalman->temp_nn.data[idx];
            }
        }
    }
    
    /* Finally: P = temp_nn * P_pred */
    err = matrix_multiply(&kalman->temp_nn, &kalman->P_pred, &kalman->P);
    if (err != CAL_OK) return err;
    
    return CAL_OK;
}

/**
 * @brief Get current state estimate
 */
cal_error_t cal_kalman_get_state(const cal_kalman_t* kalman, cal_matrix_t* state)
{
    if (kalman == NULL || state == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    return matrix_copy(&kalman->x, state);
}

/**
 * @brief Get current covariance estimate
 */
cal_error_t cal_kalman_get_covariance(const cal_kalman_t* kalman, cal_matrix_t* covariance)
{
    if (kalman == NULL || covariance == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    return matrix_copy(&kalman->P, covariance);
}

/**
 * @brief Reset Kalman filter
 */
cal_error_t cal_kalman_reset(cal_kalman_t* kalman,
                             const cal_matrix_t* initial_state,
                             const cal_matrix_t* initial_covariance)
{
    if (kalman == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Initialize state */
    if (initial_state != NULL) {
        cal_error_t err = matrix_copy(initial_state, &kalman->x);
        if (err != CAL_OK) return err;
    } else {
        /* Zero initialization */
        if (kalman->x.data != NULL) {
            memset(kalman->x.data, 0, kalman->state_dim * sizeof(cal_real_t));
        }
    }
    
    /* Initialize covariance */
    if (initial_covariance != NULL) {
        cal_error_t err = matrix_copy(initial_covariance, &kalman->P);
        if (err != CAL_OK) return err;
    } else {
        /* Identity matrix initialization */
        cal_error_t err = matrix_set_identity(&kalman->P);
        if (err != CAL_OK) return err;
    }
    
    return CAL_OK;
}

/**
 * @brief Free Kalman filter memory
 */
cal_error_t cal_kalman_free(cal_kalman_t* kalman)
{
    if (kalman == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    free_matrix(&kalman->x);
    free_matrix(&kalman->P);
    free_matrix(&kalman->x_pred);
    free_matrix(&kalman->P_pred);
    free_matrix(&kalman->K);
    free_matrix(&kalman->innovation);
    free_matrix(&kalman->S);
    free_matrix(&kalman->temp_nn);
    free_matrix(&kalman->temp_np);
    free_matrix(&kalman->temp_pn);
    free_matrix(&kalman->temp_pp);
    
    return CAL_OK;
}

/* ========== Helper Matrix Operations ========== */

/**
 * @brief Allocate matrix memory
 */
static cal_error_t allocate_matrix(cal_matrix_t* mat, uint32_t rows, uint32_t cols)
{
    if (mat == NULL || rows == 0 || cols == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    mat->rows = rows;
    mat->cols = cols;
    mat->data = (cal_real_t*)malloc(rows * cols * sizeof(cal_real_t));
    
    if (mat->data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    memset(mat->data, 0, rows * cols * sizeof(cal_real_t));
    return CAL_OK;
}

/**
 * @brief Free matrix memory
 */
static void free_matrix(cal_matrix_t* mat)
{
    if (mat != NULL && mat->data != NULL) {
        free(mat->data);
        mat->data = NULL;
        mat->rows = 0;
        mat->cols = 0;
    }
}

/**
 * @brief Matrix multiplication: C = A * B
 */
static cal_error_t matrix_multiply(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C)
{
    if (A == NULL || B == NULL || C == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->cols != B->rows) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    if (C->rows != A->rows || C->cols != B->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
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
 * @brief Matrix multiplication with transpose: C = A * B'
 */
static cal_error_t matrix_multiply_transpose(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C)
{
    if (A == NULL || B == NULL || C == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->cols != B->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    if (C->rows != A->rows || C->cols != B->rows) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    for (uint32_t i = 0; i < A->rows; i++) {
        for (uint32_t j = 0; j < B->rows; j++) {
            cal_real_t sum = 0.0;
            for (uint32_t k = 0; k < A->cols; k++) {
                sum += A->data[i * A->cols + k] * B->data[j * B->cols + k];
            }
            C->data[i * C->cols + j] = sum;
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Matrix multiplication with transpose: C = A' * B
 */
static cal_error_t matrix_transpose_multiply(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C)
{
    if (A == NULL || B == NULL || C == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->rows != B->rows) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    if (C->rows != A->cols || C->cols != B->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    for (uint32_t i = 0; i < A->cols; i++) {
        for (uint32_t j = 0; j < B->cols; j++) {
            cal_real_t sum = 0.0;
            for (uint32_t k = 0; k < A->rows; k++) {
                sum += A->data[k * A->cols + i] * B->data[k * B->cols + j];
            }
            C->data[i * C->cols + j] = sum;
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Matrix addition: C = A + B
 */
static cal_error_t matrix_add(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C)
{
    if (A == NULL || B == NULL || C == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->rows != B->rows || A->cols != B->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    if (C->rows != A->rows || C->cols != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    uint32_t size = A->rows * A->cols;
    for (uint32_t i = 0; i < size; i++) {
        C->data[i] = A->data[i] + B->data[i];
    }
    
    return CAL_OK;
}

/**
 * @brief Matrix subtraction: C = A - B
 */
static cal_error_t matrix_subtract(const cal_matrix_t* A, const cal_matrix_t* B, cal_matrix_t* C)
{
    if (A == NULL || B == NULL || C == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->rows != B->rows || A->cols != B->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    if (C->rows != A->rows || C->cols != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    uint32_t size = A->rows * A->cols;
    for (uint32_t i = 0; i < size; i++) {
        C->data[i] = A->data[i] - B->data[i];
    }
    
    return CAL_OK;
}

/**
 * @brief Matrix copy: dst = src
 */
static cal_error_t matrix_copy(const cal_matrix_t* src, cal_matrix_t* dst)
{
    if (src == NULL || dst == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (dst->rows != src->rows || dst->cols != src->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    uint32_t size = src->rows * src->cols;
    memcpy(dst->data, src->data, size * sizeof(cal_real_t));
    
    return CAL_OK;
}

/**
 * @brief Set matrix to identity
 */
static cal_error_t matrix_set_identity(cal_matrix_t* mat)
{
    if (mat == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (mat->rows != mat->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    memset(mat->data, 0, mat->rows * mat->cols * sizeof(cal_real_t));
    
    for (uint32_t i = 0; i < mat->rows; i++) {
        mat->data[i * mat->cols + i] = (cal_real_t)1.0;
    }
    
    return CAL_OK;
}

/**
 * @brief Matrix inversion using Gauss-Jordan elimination
 * 
 * This is a simple implementation suitable for small matrices (< 10x10).
 * For larger matrices, more sophisticated methods should be used.
 */
static cal_error_t matrix_invert(const cal_matrix_t* A, cal_matrix_t* A_inv)
{
    if (A == NULL || A_inv == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->rows != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    if (A_inv->rows != A->rows || A_inv->cols != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    uint32_t n = A->rows;
    
    /* Create augmented matrix [A | I] */
    cal_real_t* aug = (cal_real_t*)malloc(n * 2 * n * sizeof(cal_real_t));
    if (aug == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Initialize augmented matrix */
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j < n; j++) {
            aug[i * 2 * n + j] = A->data[i * n + j];
            aug[i * 2 * n + n + j] = (i == j) ? (cal_real_t)1.0 : (cal_real_t)0.0;
        }
    }
    
    /* Gauss-Jordan elimination */
    const cal_real_t epsilon = (cal_real_t)1e-10;
    
    for (uint32_t i = 0; i < n; i++) {
        /* Find pivot */
        uint32_t pivot_row = i;
        cal_real_t max_val = (cal_real_t)fabs(aug[i * 2 * n + i]);
        
        for (uint32_t k = i + 1; k < n; k++) {
            cal_real_t val = (cal_real_t)fabs(aug[k * 2 * n + i]);
            if (val > max_val) {
                max_val = val;
                pivot_row = k;
            }
        }
        
        /* Check for singular matrix */
        if (max_val < epsilon) {
            free(aug);
            return CAL_ERROR_SINGULAR_MATRIX;
        }
        
        /* Swap rows if needed */
        if (pivot_row != i) {
            for (uint32_t j = 0; j < 2 * n; j++) {
                cal_real_t temp = aug[i * 2 * n + j];
                aug[i * 2 * n + j] = aug[pivot_row * 2 * n + j];
                aug[pivot_row * 2 * n + j] = temp;
            }
        }
        
        /* Scale pivot row */
        cal_real_t pivot = aug[i * 2 * n + i];
        for (uint32_t j = 0; j < 2 * n; j++) {
            aug[i * 2 * n + j] /= pivot;
        }
        
        /* Eliminate column */
        for (uint32_t k = 0; k < n; k++) {
            if (k != i) {
                cal_real_t factor = aug[k * 2 * n + i];
                for (uint32_t j = 0; j < 2 * n; j++) {
                    aug[k * 2 * n + j] -= factor * aug[i * 2 * n + j];
                }
            }
        }
    }
    
    /* Extract inverse matrix from augmented matrix */
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j < n; j++) {
            A_inv->data[i * n + j] = aug[i * 2 * n + n + j];
        }
    }
    
    free(aug);
    return CAL_OK;
}
