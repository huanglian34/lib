/**
 * @file cal_unscented_kalman_filter.c
 * @brief Unscented Kalman Filter implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_unscented_kalman_filter.h"
#include "cal_matrix.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* Helper function to allocate matrix */
static cal_error_t allocate_matrix(cal_matrix_t* mat, uint32_t rows, uint32_t cols) {
    if (mat == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    mat->rows = rows;
    mat->cols = cols;
    mat->data = (cal_real_t*)calloc(rows * cols, sizeof(cal_real_t));
    
    if (mat->data == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    return CAL_OK;
}

/* Helper function to free matrix */
static void free_matrix(cal_matrix_t* mat) {
    if (mat != NULL && mat->data != NULL) {
        free(mat->data);
        mat->data = NULL;
        mat->rows = 0;
        mat->cols = 0;
    }
}

/* Helper function to set identity matrix */
static void set_identity(cal_matrix_t* mat) {
    if (mat == NULL || mat->data == NULL) {
        return;
    }
    
    memset(mat->data, 0, mat->rows * mat->cols * sizeof(cal_real_t));
    
    uint32_t min_dim = (mat->rows < mat->cols) ? mat->rows : mat->cols;
    for (uint32_t i = 0; i < min_dim; i++) {
        mat->data[i * mat->cols + i] = 1.0;
    }
}

/* Helper function to copy matrix */
static cal_error_t copy_matrix(const cal_matrix_t* src, cal_matrix_t* dst) {
    if (src == NULL || dst == NULL || src->data == NULL || dst->data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (src->rows != dst->rows || src->cols != dst->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    memcpy(dst->data, src->data, src->rows * src->cols * sizeof(cal_real_t));
    return CAL_OK;
}

/* Compute Cholesky decomposition: P = L*L' */
static cal_error_t cholesky_decomposition(const cal_matrix_t* P, cal_matrix_t* L) {
    if (P == NULL || L == NULL || P->data == NULL || L->data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (P->rows != P->cols || L->rows != L->cols || P->rows != L->rows) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    uint32_t n = P->rows;
    memset(L->data, 0, n * n * sizeof(cal_real_t));
    
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j <= i; j++) {
            cal_real_t sum = 0.0;
            
            if (i == j) {
                for (uint32_t k = 0; k < j; k++) {
                    sum += L->data[j * n + k] * L->data[j * n + k];
                }
                cal_real_t val = P->data[j * n + j] - sum;
                if (val <= (cal_real_t)0.0) {
                    return CAL_ERROR_INVALID_PARAM;  /* Not positive definite */
                }
                L->data[j * n + j] = (cal_real_t)sqrt(val);
            } else {
                for (uint32_t k = 0; k < j; k++) {
                    sum += L->data[i * n + k] * L->data[j * n + k];
                }
                L->data[i * n + j] = (P->data[i * n + j] - sum) / L->data[j * n + j];
            }
        }
    }
    
    return CAL_OK;
}

/* Generate sigma points */
static cal_error_t generate_sigma_points(cal_ukf_t* ukf) {
    uint32_t n = ukf->state_dim;
    cal_real_t c = (cal_real_t)sqrt((cal_real_t)n + ukf->lambda);
    
    /* Compute Cholesky decomposition of P: P = L*L' */
    cal_error_t err = cholesky_decomposition(&ukf->P, &ukf->temp_nn);
    if (err != CAL_OK) {
        return err;
    }
    
    /* First sigma point: x */
    for (uint32_t i = 0; i < n; i++) {
        ukf->sigma_points.data[i * ukf->num_sigma_points + 0] = ukf->x.data[i];
    }
    
    /* Next n sigma points: x + c*L */
    for (uint32_t j = 0; j < n; j++) {
        for (uint32_t i = 0; i < n; i++) {
            ukf->sigma_points.data[i * ukf->num_sigma_points + (j + 1)] = 
                ukf->x.data[i] + c * ukf->temp_nn.data[i * n + j];
        }
    }
    
    /* Last n sigma points: x - c*L */
    for (uint32_t j = 0; j < n; j++) {
        for (uint32_t i = 0; i < n; i++) {
            ukf->sigma_points.data[i * ukf->num_sigma_points + (n + j + 1)] = 
                ukf->x.data[i] - c * ukf->temp_nn.data[i * n + j];
        }
    }
    
    return CAL_OK;
}

cal_error_t cal_ukf_init(cal_ukf_t* ukf,
                         const cal_ukf_config_t* config,
                         const cal_matrix_t* initial_state,
                         const cal_matrix_t* initial_covariance) {
    if (ukf == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->state_dim == 0 || config->measurement_dim == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->state_transition == NULL || config->measurement_fn == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Store dimensions */
    ukf->state_dim = config->state_dim;
    ukf->input_dim = config->input_dim;
    ukf->measurement_dim = config->measurement_dim;
    ukf->num_sigma_points = 2 * config->state_dim + 1;
    
    /* Store function pointers */
    ukf->state_transition = config->state_transition;
    ukf->measurement_fn = config->measurement_fn;
    ukf->user_data = config->user_data;
    
    /* Store UKF parameters */
    ukf->alpha = (config->alpha > (cal_real_t)0.0) ? config->alpha : (cal_real_t)1e-3;
    ukf->beta = (config->beta >= (cal_real_t)0.0) ? config->beta : (cal_real_t)2.0;
    ukf->kappa = config->kappa;
    
    /* Compute lambda */
    uint32_t n = config->state_dim;
    ukf->lambda = ukf->alpha * ukf->alpha * ((cal_real_t)n + ukf->kappa) - (cal_real_t)n;
    
    /* Allocate weights */
    ukf->Wm = (cal_real_t*)malloc(ukf->num_sigma_points * sizeof(cal_real_t));
    ukf->Wc = (cal_real_t*)malloc(ukf->num_sigma_points * sizeof(cal_real_t));
    
    if (ukf->Wm == NULL || ukf->Wc == NULL) {
        free(ukf->Wm);
        free(ukf->Wc);
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Compute weights */
    ukf->Wm[0] = ukf->lambda / ((cal_real_t)n + ukf->lambda);
    ukf->Wc[0] = ukf->Wm[0] + ((cal_real_t)1.0 - ukf->alpha * ukf->alpha + ukf->beta);
    
    for (uint32_t i = 1; i < ukf->num_sigma_points; i++) {
        ukf->Wm[i] = (cal_real_t)1.0 / ((cal_real_t)2.0 * ((cal_real_t)n + ukf->lambda));
        ukf->Wc[i] = ukf->Wm[i];
    }
    
    /* Allocate state and covariance */
    cal_error_t err = allocate_matrix(&ukf->x, config->state_dim, 1);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->P, config->state_dim, config->state_dim);
    if (err != CAL_OK) goto cleanup;
    
    /* Allocate noise covariance matrices */
    err = allocate_matrix(&ukf->Q, config->state_dim, config->state_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->R, config->measurement_dim, config->measurement_dim);
    if (err != CAL_OK) goto cleanup;
    
    /* Copy noise covariance matrices */
    if (config->Q.data != NULL) {
        err = copy_matrix(&config->Q, &ukf->Q);
        if (err != CAL_OK) goto cleanup;
    }
    
    if (config->R.data != NULL) {
        err = copy_matrix(&config->R, &ukf->R);
        if (err != CAL_OK) goto cleanup;
    }
    
    /* Allocate sigma points */
    err = allocate_matrix(&ukf->sigma_points, config->state_dim, ukf->num_sigma_points);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->sigma_points_pred, config->state_dim, ukf->num_sigma_points);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->sigma_points_meas, config->measurement_dim, ukf->num_sigma_points);
    if (err != CAL_OK) goto cleanup;
    
    /* Allocate working matrices */
    err = allocate_matrix(&ukf->x_pred, config->state_dim, 1);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->P_pred, config->state_dim, config->state_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->z_pred, config->measurement_dim, 1);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->Pzz, config->measurement_dim, config->measurement_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->Pxz, config->state_dim, config->measurement_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->K, config->state_dim, config->measurement_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->innovation, config->measurement_dim, 1);
    if (err != CAL_OK) goto cleanup;
    
    /* Allocate temporary matrices */
    err = allocate_matrix(&ukf->temp_nn, config->state_dim, config->state_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->temp_nn2, config->state_dim, config->state_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->temp_np, config->state_dim, config->measurement_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->temp_pp, config->measurement_dim, config->measurement_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->temp_n1, config->state_dim, 1);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ukf->temp_p1, config->measurement_dim, 1);
    if (err != CAL_OK) goto cleanup;
    
    /* Initialize state */
    if (initial_state != NULL && initial_state->data != NULL) {
        err = copy_matrix(initial_state, &ukf->x);
        if (err != CAL_OK) goto cleanup;
    }
    
    /* Initialize covariance */
    if (initial_covariance != NULL && initial_covariance->data != NULL) {
        err = copy_matrix(initial_covariance, &ukf->P);
        if (err != CAL_OK) goto cleanup;
    } else {
        set_identity(&ukf->P);
    }
    
    return CAL_OK;
    
cleanup:
    cal_ukf_free(ukf);
    return err;
}

cal_error_t cal_ukf_predict(cal_ukf_t* ukf, const cal_matrix_t* u, cal_real_t dt) {
    if (ukf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    cal_error_t err;
    uint32_t n = ukf->state_dim;
    
    /* Step 1: Generate sigma points */
    err = generate_sigma_points(ukf);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 2: Propagate sigma points through state transition function */
    cal_matrix_t sigma_col = {.rows = n, .cols = 1, .data = NULL};
    cal_matrix_t sigma_pred_col = {.rows = n, .cols = 1, .data = NULL};
    
    for (uint32_t i = 0; i < ukf->num_sigma_points; i++) {
        /* Extract i-th sigma point column */
        sigma_col.data = &ukf->sigma_points.data[i];
        sigma_pred_col.data = &ukf->sigma_points_pred.data[i];
        
        /* Propagate through state transition */
        err = ukf->state_transition(&sigma_col, u, dt, &sigma_pred_col, ukf->user_data);
        if (err != CAL_OK) {
            return err;
        }
    }
    
    /* Step 3: Compute predicted mean */
    memset(ukf->x_pred.data, 0, n * sizeof(cal_real_t));
    
    for (uint32_t i = 0; i < ukf->num_sigma_points; i++) {
        for (uint32_t j = 0; j < n; j++) {
            ukf->x_pred.data[j] += ukf->Wm[i] * ukf->sigma_points_pred.data[j * ukf->num_sigma_points + i];
        }
    }
    
    /* Step 4: Compute predicted covariance */
    memset(ukf->P_pred.data, 0, n * n * sizeof(cal_real_t));
    
    for (uint32_t i = 0; i < ukf->num_sigma_points; i++) {
        /* Compute deviation: temp_n1 = sigma_point - x_pred */
        for (uint32_t j = 0; j < n; j++) {
            ukf->temp_n1.data[j] = ukf->sigma_points_pred.data[j * ukf->num_sigma_points + i] - ukf->x_pred.data[j];
        }
        
        /* Add weighted outer product to P_pred */
        for (uint32_t j = 0; j < n; j++) {
            for (uint32_t k = 0; k < n; k++) {
                ukf->P_pred.data[j * n + k] += ukf->Wc[i] * ukf->temp_n1.data[j] * ukf->temp_n1.data[k];
            }
        }
    }
    
    /* Add process noise: P_pred = P_pred + Q */
    err = cal_matrix_add(&ukf->P_pred, &ukf->Q, &ukf->P_pred);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Update state and covariance */
    copy_matrix(&ukf->x_pred, &ukf->x);
    copy_matrix(&ukf->P_pred, &ukf->P);
    
    return CAL_OK;
}

cal_error_t cal_ukf_update(cal_ukf_t* ukf, const cal_matrix_t* z) {
    if (ukf == NULL || z == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (z->rows != ukf->measurement_dim || z->cols != 1) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    cal_error_t err;
    uint32_t n = ukf->state_dim;
    uint32_t p = ukf->measurement_dim;
    
    /* Step 1: Generate sigma points from current state */
    err = generate_sigma_points(ukf);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 2: Propagate sigma points through measurement function */
    cal_matrix_t sigma_col = {.rows = n, .cols = 1, .data = NULL};
    cal_matrix_t meas_col = {.rows = p, .cols = 1, .data = NULL};
    
    for (uint32_t i = 0; i < ukf->num_sigma_points; i++) {
        /* Extract i-th sigma point column */
        sigma_col.data = &ukf->sigma_points.data[i];
        meas_col.data = &ukf->sigma_points_meas.data[i];
        
        /* Propagate through measurement function */
        err = ukf->measurement_fn(&sigma_col, &meas_col, ukf->user_data);
        if (err != CAL_OK) {
            return err;
        }
    }
    
    /* Step 3: Compute predicted measurement mean */
    memset(ukf->z_pred.data, 0, p * sizeof(cal_real_t));
    
    for (uint32_t i = 0; i < ukf->num_sigma_points; i++) {
        for (uint32_t j = 0; j < p; j++) {
            ukf->z_pred.data[j] += ukf->Wm[i] * ukf->sigma_points_meas.data[j * ukf->num_sigma_points + i];
        }
    }
    
    /* Step 4: Compute innovation covariance Pzz */
    memset(ukf->Pzz.data, 0, p * p * sizeof(cal_real_t));
    
    for (uint32_t i = 0; i < ukf->num_sigma_points; i++) {
        /* Compute deviation: temp_p1 = meas_sigma_point - z_pred */
        for (uint32_t j = 0; j < p; j++) {
            ukf->temp_p1.data[j] = ukf->sigma_points_meas.data[j * ukf->num_sigma_points + i] - ukf->z_pred.data[j];
        }
        
        /* Add weighted outer product to Pzz */
        for (uint32_t j = 0; j < p; j++) {
            for (uint32_t k = 0; k < p; k++) {
                ukf->Pzz.data[j * p + k] += ukf->Wc[i] * ukf->temp_p1.data[j] * ukf->temp_p1.data[k];
            }
        }
    }
    
    /* Add measurement noise: Pzz = Pzz + R */
    err = cal_matrix_add(&ukf->Pzz, &ukf->R, &ukf->Pzz);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 5: Compute cross-covariance Pxz */
    memset(ukf->Pxz.data, 0, n * p * sizeof(cal_real_t));
    
    for (uint32_t i = 0; i < ukf->num_sigma_points; i++) {
        /* Compute state deviation */
        for (uint32_t j = 0; j < n; j++) {
            ukf->temp_n1.data[j] = ukf->sigma_points.data[j * ukf->num_sigma_points + i] - ukf->x.data[j];
        }
        
        /* Compute measurement deviation */
        for (uint32_t j = 0; j < p; j++) {
            ukf->temp_p1.data[j] = ukf->sigma_points_meas.data[j * ukf->num_sigma_points + i] - ukf->z_pred.data[j];
        }
        
        /* Add weighted outer product to Pxz */
        for (uint32_t j = 0; j < n; j++) {
            for (uint32_t k = 0; k < p; k++) {
                ukf->Pxz.data[j * p + k] += ukf->Wc[i] * ukf->temp_n1.data[j] * ukf->temp_p1.data[k];
            }
        }
    }
    
    /* Step 6: Compute Kalman gain K = Pxz * inv(Pzz) */
    err = cal_matrix_inverse_gauss(&ukf->Pzz, &ukf->temp_pp);
    if (err != CAL_OK) {
        return err;
    }
    
    err = cal_matrix_multiply(&ukf->Pxz, &ukf->temp_pp, &ukf->K);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 7: Compute innovation */
    err = cal_matrix_sub(z, &ukf->z_pred, &ukf->innovation);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 8: Update state: x = x + K * innovation */
    err = cal_matrix_multiply(&ukf->K, &ukf->innovation, &ukf->temp_n1);
    if (err != CAL_OK) {
        return err;
    }
    
    err = cal_matrix_add(&ukf->x, &ukf->temp_n1, &ukf->x);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 9: Update covariance: P = P - K * Pzz * K' */
    err = cal_matrix_multiply(&ukf->K, &ukf->Pzz, &ukf->temp_np);
    if (err != CAL_OK) {
        return err;
    }
    
    err = cal_matrix_transpose(&ukf->K, &ukf->temp_np);
    if (err != CAL_OK) {
        return err;
    }
    
    err = cal_matrix_multiply(&ukf->temp_np, &ukf->temp_np, &ukf->temp_nn);
    if (err != CAL_OK) {
        return err;
    }
    
    err = cal_matrix_sub(&ukf->P, &ukf->temp_nn, &ukf->P);
    if (err != CAL_OK) {
        return err;
    }
    
    return CAL_OK;
}

cal_error_t cal_ukf_get_state(const cal_ukf_t* ukf, cal_matrix_t* state) {
    if (ukf == NULL || state == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    return copy_matrix(&ukf->x, state);
}

cal_error_t cal_ukf_get_covariance(const cal_ukf_t* ukf, cal_matrix_t* covariance) {
    if (ukf == NULL || covariance == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    return copy_matrix(&ukf->P, covariance);
}

cal_error_t cal_ukf_reset(cal_ukf_t* ukf,
                          const cal_matrix_t* initial_state,
                          const cal_matrix_t* initial_covariance) {
    if (ukf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    cal_error_t err;
    
    /* Reset state */
    if (initial_state != NULL && initial_state->data != NULL) {
        err = copy_matrix(initial_state, &ukf->x);
        if (err != CAL_OK) return err;
    } else {
        memset(ukf->x.data, 0, ukf->x.rows * ukf->x.cols * sizeof(cal_real_t));
    }
    
    /* Reset covariance */
    if (initial_covariance != NULL && initial_covariance->data != NULL) {
        err = copy_matrix(initial_covariance, &ukf->P);
        if (err != CAL_OK) return err;
    } else {
        set_identity(&ukf->P);
    }
    
    return CAL_OK;
}

cal_error_t cal_ukf_free(cal_ukf_t* ukf) {
    if (ukf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    free(ukf->Wm);
    free(ukf->Wc);
    
    free_matrix(&ukf->x);
    free_matrix(&ukf->P);
    free_matrix(&ukf->Q);
    free_matrix(&ukf->R);
    free_matrix(&ukf->sigma_points);
    free_matrix(&ukf->sigma_points_pred);
    free_matrix(&ukf->sigma_points_meas);
    free_matrix(&ukf->x_pred);
    free_matrix(&ukf->P_pred);
    free_matrix(&ukf->z_pred);
    free_matrix(&ukf->Pzz);
    free_matrix(&ukf->Pxz);
    free_matrix(&ukf->K);
    free_matrix(&ukf->innovation);
    free_matrix(&ukf->temp_nn);
    free_matrix(&ukf->temp_nn2);
    free_matrix(&ukf->temp_np);
    free_matrix(&ukf->temp_pp);
    free_matrix(&ukf->temp_n1);
    free_matrix(&ukf->temp_p1);
    
    return CAL_OK;
}
