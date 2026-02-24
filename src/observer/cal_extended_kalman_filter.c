/**
 * @file cal_extended_kalman_filter.c
 * @brief Extended Kalman Filter implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_extended_kalman_filter.h"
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

cal_error_t cal_ekf_init(cal_ekf_t* ekf,
                         const cal_ekf_config_t* config,
                         const cal_matrix_t* initial_state,
                         const cal_matrix_t* initial_covariance) {
    if (ekf == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->state_dim == 0 || config->measurement_dim == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->state_transition == NULL || config->state_jacobian == NULL ||
        config->measurement_fn == NULL || config->measurement_jacobian == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Store dimensions */
    ekf->state_dim = config->state_dim;
    ekf->input_dim = config->input_dim;
    ekf->measurement_dim = config->measurement_dim;
    
    /* Store function pointers */
    ekf->state_transition = config->state_transition;
    ekf->state_jacobian = config->state_jacobian;
    ekf->measurement_fn = config->measurement_fn;
    ekf->measurement_jacobian = config->measurement_jacobian;
    ekf->user_data = config->user_data;
    
    /* Allocate state and covariance */
    cal_error_t err = allocate_matrix(&ekf->x, config->state_dim, 1);
    if (err != CAL_OK) return err;
    
    err = allocate_matrix(&ekf->P, config->state_dim, config->state_dim);
    if (err != CAL_OK) {
        free_matrix(&ekf->x);
        return err;
    }
    
    /* Allocate noise covariance matrices */
    err = allocate_matrix(&ekf->Q, config->state_dim, config->state_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->R, config->measurement_dim, config->measurement_dim);
    if (err != CAL_OK) goto cleanup;
    
    /* Copy noise covariance matrices */
    if (config->Q.data != NULL) {
        err = copy_matrix(&config->Q, &ekf->Q);
        if (err != CAL_OK) goto cleanup;
    }
    
    if (config->R.data != NULL) {
        err = copy_matrix(&config->R, &ekf->R);
        if (err != CAL_OK) goto cleanup;
    }
    
    /* Allocate working matrices */
    err = allocate_matrix(&ekf->x_pred, config->state_dim, 1);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->P_pred, config->state_dim, config->state_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->F, config->state_dim, config->state_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->H, config->measurement_dim, config->state_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->K, config->state_dim, config->measurement_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->innovation, config->measurement_dim, 1);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->z_pred, config->measurement_dim, 1);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->S, config->measurement_dim, config->measurement_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->temp_nn, config->state_dim, config->state_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->temp_nn2, config->state_dim, config->state_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->temp_np, config->state_dim, config->measurement_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->temp_pn, config->measurement_dim, config->state_dim);
    if (err != CAL_OK) goto cleanup;
    
    err = allocate_matrix(&ekf->temp_pp, config->measurement_dim, config->measurement_dim);
    if (err != CAL_OK) goto cleanup;
    
    /* Initialize state */
    if (initial_state != NULL && initial_state->data != NULL) {
        err = copy_matrix(initial_state, &ekf->x);
        if (err != CAL_OK) goto cleanup;
    }
    
    /* Initialize covariance */
    if (initial_covariance != NULL && initial_covariance->data != NULL) {
        err = copy_matrix(initial_covariance, &ekf->P);
        if (err != CAL_OK) goto cleanup;
    } else {
        set_identity(&ekf->P);
    }
    
    return CAL_OK;
    
cleanup:
    cal_ekf_free(ekf);
    return err;
}

cal_error_t cal_ekf_predict(cal_ekf_t* ekf, const cal_matrix_t* u, cal_real_t dt) {
    if (ekf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    cal_error_t err;
    
    /* Step 1: Compute predicted state x_pred = f(x, u, dt) */
    err = ekf->state_transition(&ekf->x, u, dt, &ekf->x_pred, ekf->user_data);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 2: Compute state transition Jacobian F = ∂f/∂x |_(x,u) */
    err = ekf->state_jacobian(&ekf->x, u, dt, &ekf->F, ekf->user_data);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 3: Compute predicted covariance P_pred = F*P*F' + Q */
    
    /* temp_nn = P * F' */
    err = cal_matrix_transpose(&ekf->F, &ekf->temp_nn2);
    if (err != CAL_OK) return err;
    
    err = cal_matrix_multiply(&ekf->P, &ekf->temp_nn2, &ekf->temp_nn);
    if (err != CAL_OK) return err;
    
    /* P_pred = F * temp_nn */
    err = cal_matrix_multiply(&ekf->F, &ekf->temp_nn, &ekf->P_pred);
    if (err != CAL_OK) return err;
    
    /* P_pred = P_pred + Q */
    err = cal_matrix_add(&ekf->P_pred, &ekf->Q, &ekf->P_pred);
    if (err != CAL_OK) return err;
    
    return CAL_OK;
}

cal_error_t cal_ekf_update(cal_ekf_t* ekf, const cal_matrix_t* z) {
    if (ekf == NULL || z == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (z->rows != ekf->measurement_dim || z->cols != 1) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    cal_error_t err;
    
    /* Step 1: Compute measurement Jacobian H = ∂h/∂x |_x_pred */
    err = ekf->measurement_jacobian(&ekf->x_pred, &ekf->H, ekf->user_data);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 2: Compute predicted measurement z_pred = h(x_pred) */
    err = ekf->measurement_fn(&ekf->x_pred, &ekf->z_pred, ekf->user_data);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 3: Compute innovation y = z - z_pred */
    err = cal_matrix_sub(z, &ekf->z_pred, &ekf->innovation);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 4: Compute innovation covariance S = H*P_pred*H' + R */
    
    /* temp_pn = H * P_pred */
    err = cal_matrix_multiply(&ekf->H, &ekf->P_pred, &ekf->temp_pn);
    if (err != CAL_OK) return err;
    
    /* temp_pp = temp_pn * H' */
    err = cal_matrix_transpose(&ekf->H, &ekf->temp_np);
    if (err != CAL_OK) return err;
    
    err = cal_matrix_multiply(&ekf->temp_pn, &ekf->temp_np, &ekf->temp_pp);
    if (err != CAL_OK) return err;
    
    /* S = temp_pp + R */
    err = cal_matrix_add(&ekf->temp_pp, &ekf->R, &ekf->S);
    if (err != CAL_OK) return err;
    
    /* Step 5: Compute Kalman gain K = P_pred*H' * inv(S) */
    
    /* Compute inv(S) and store in temp_pp */
    err = cal_matrix_inverse_gauss(&ekf->S, &ekf->temp_pp);
    if (err != CAL_OK) {
        return err;
    }
    
    /* temp_np = P_pred * H' */
    err = cal_matrix_transpose(&ekf->H, &ekf->temp_pn);
    if (err != CAL_OK) return err;
    
    err = cal_matrix_multiply(&ekf->P_pred, &ekf->temp_pn, &ekf->temp_np);
    if (err != CAL_OK) return err;
    
    /* K = temp_np * inv(S) */
    err = cal_matrix_multiply(&ekf->temp_np, &ekf->temp_pp, &ekf->K);
    if (err != CAL_OK) return err;
    
    /* Step 6: Update state x = x_pred + K*y */
    
    /* temp_x = K * innovation */
    err = cal_matrix_multiply(&ekf->K, &ekf->innovation, &ekf->x);
    if (err != CAL_OK) return err;
    
    /* x = x_pred + temp_x */
    err = cal_matrix_add(&ekf->x_pred, &ekf->x, &ekf->x);
    if (err != CAL_OK) return err;
    
    /* Step 7: Update covariance P = (I - K*H)*P_pred */
    
    /* temp_nn = K * H */
    err = cal_matrix_multiply(&ekf->K, &ekf->H, &ekf->temp_nn);
    if (err != CAL_OK) return err;
    
    /* temp_nn2 = I - temp_nn */
    set_identity(&ekf->temp_nn2);
    err = cal_matrix_sub(&ekf->temp_nn2, &ekf->temp_nn, &ekf->temp_nn2);
    if (err != CAL_OK) return err;
    
    /* P = temp_nn2 * P_pred */
    err = cal_matrix_multiply(&ekf->temp_nn2, &ekf->P_pred, &ekf->P);
    if (err != CAL_OK) return err;
    
    return CAL_OK;
}

cal_error_t cal_ekf_get_state(const cal_ekf_t* ekf, cal_matrix_t* state) {
    if (ekf == NULL || state == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    return copy_matrix(&ekf->x, state);
}

cal_error_t cal_ekf_get_covariance(const cal_ekf_t* ekf, cal_matrix_t* covariance) {
    if (ekf == NULL || covariance == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    return copy_matrix(&ekf->P, covariance);
}

cal_error_t cal_ekf_reset(cal_ekf_t* ekf,
                          const cal_matrix_t* initial_state,
                          const cal_matrix_t* initial_covariance) {
    if (ekf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    cal_error_t err;
    
    /* Reset state */
    if (initial_state != NULL && initial_state->data != NULL) {
        err = copy_matrix(initial_state, &ekf->x);
        if (err != CAL_OK) return err;
    } else {
        memset(ekf->x.data, 0, ekf->x.rows * ekf->x.cols * sizeof(cal_real_t));
    }
    
    /* Reset covariance */
    if (initial_covariance != NULL && initial_covariance->data != NULL) {
        err = copy_matrix(initial_covariance, &ekf->P);
        if (err != CAL_OK) return err;
    } else {
        set_identity(&ekf->P);
    }
    
    return CAL_OK;
}

cal_error_t cal_ekf_free(cal_ekf_t* ekf) {
    if (ekf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    free_matrix(&ekf->x);
    free_matrix(&ekf->P);
    free_matrix(&ekf->Q);
    free_matrix(&ekf->R);
    free_matrix(&ekf->x_pred);
    free_matrix(&ekf->P_pred);
    free_matrix(&ekf->F);
    free_matrix(&ekf->H);
    free_matrix(&ekf->K);
    free_matrix(&ekf->innovation);
    free_matrix(&ekf->z_pred);
    free_matrix(&ekf->S);
    free_matrix(&ekf->temp_nn);
    free_matrix(&ekf->temp_nn2);
    free_matrix(&ekf->temp_np);
    free_matrix(&ekf->temp_pn);
    free_matrix(&ekf->temp_pp);
    
    return CAL_OK;
}
