/**
 * @file cal_kalman.h
 * @brief Kalman filter implementation for Control Algorithms Library
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements a discrete-time Kalman filter for state estimation.
 * The Kalman filter is an optimal recursive estimator that combines predictions
 * from a system model with noisy measurements to estimate the system state.
 * 
 * Algorithm:
 * Prediction step:
 *   x_pred = A*x + B*u
 *   P_pred = A*P*A' + Q
 * 
 * Update step:
 *   K = P_pred*H' / (H*P_pred*H' + R)
 *   x = x_pred + K*(z - H*x_pred)
 *   P = (I - K*H)*P_pred
 * 
 * Where:
 *   x: state vector (n x 1)
 *   P: state covariance matrix (n x n)
 *   A: state transition matrix (n x n)
 *   B: control input matrix (n x m)
 *   u: control input vector (m x 1)
 *   Q: process noise covariance (n x n)
 *   H: measurement matrix (p x n)
 *   R: measurement noise covariance (p x p)
 *   z: measurement vector (p x 1)
 *   K: Kalman gain (n x p)
 */

#ifndef CAL_KALMAN_H
#define CAL_KALMAN_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Kalman filter configuration structure
 */
typedef struct {
    uint32_t state_dim;      /**< State vector dimension (n) */
    uint32_t input_dim;      /**< Control input dimension (m) */
    uint32_t measurement_dim; /**< Measurement dimension (p) */
    
    cal_matrix_t A;          /**< State transition matrix (n x n) */
    cal_matrix_t B;          /**< Control input matrix (n x m) */
    cal_matrix_t H;          /**< Measurement matrix (p x n) */
    cal_matrix_t Q;          /**< Process noise covariance (n x n) */
    cal_matrix_t R;          /**< Measurement noise covariance (p x p) */
} cal_kalman_config_t;

/**
 * @brief Kalman filter state structure
 */
typedef struct {
    uint32_t state_dim;      /**< State vector dimension (n) */
    uint32_t input_dim;      /**< Control input dimension (m) */
    uint32_t measurement_dim; /**< Measurement dimension (p) */
    
    cal_matrix_t x;          /**< State estimate vector (n x 1) */
    cal_matrix_t P;          /**< State covariance matrix (n x n) */
    
    /* System matrices (references to config) */
    cal_matrix_t A;          /**< State transition matrix (n x n) */
    cal_matrix_t B;          /**< Control input matrix (n x m) */
    cal_matrix_t H;          /**< Measurement matrix (p x n) */
    cal_matrix_t Q;          /**< Process noise covariance (n x n) */
    cal_matrix_t R;          /**< Measurement noise covariance (p x p) */
    
    /* Working memory for intermediate calculations */
    cal_matrix_t x_pred;     /**< Predicted state (n x 1) */
    cal_matrix_t P_pred;     /**< Predicted covariance (n x n) */
    cal_matrix_t K;          /**< Kalman gain (n x p) */
    cal_matrix_t innovation; /**< Innovation (measurement residual) (p x 1) */
    cal_matrix_t S;          /**< Innovation covariance (p x p) */
    
    /* Additional working matrices */
    cal_matrix_t temp_nn;    /**< Temporary n x n matrix */
    cal_matrix_t temp_np;    /**< Temporary n x p matrix */
    cal_matrix_t temp_pn;    /**< Temporary p x n matrix */
    cal_matrix_t temp_pp;    /**< Temporary p x p matrix */
} cal_kalman_t;

/**
 * @brief Initialize Kalman filter
 * 
 * Allocates memory for the filter state and working matrices.
 * 
 * @param kalman Pointer to Kalman filter structure
 * @param config Pointer to configuration structure
 * @param initial_state Pointer to initial state vector (n x 1), can be NULL for zero initialization
 * @param initial_covariance Pointer to initial covariance matrix (n x n), can be NULL for identity matrix
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_kalman_init(cal_kalman_t* kalman, 
                            const cal_kalman_config_t* config,
                            const cal_matrix_t* initial_state,
                            const cal_matrix_t* initial_covariance);

/**
 * @brief Prediction step of Kalman filter
 * 
 * Predicts the next state and covariance based on the system model:
 *   x_pred = A*x + B*u
 *   P_pred = A*P*A' + Q
 * 
 * @param kalman Pointer to Kalman filter structure
 * @param u Pointer to control input vector (m x 1), can be NULL if no control input
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_kalman_predict(cal_kalman_t* kalman, const cal_matrix_t* u);

/**
 * @brief Update step of Kalman filter
 * 
 * Updates the state estimate based on measurement:
 *   K = P_pred*H' / (H*P_pred*H' + R)
 *   x = x_pred + K*(z - H*x_pred)
 *   P = (I - K*H)*P_pred
 * 
 * @param kalman Pointer to Kalman filter structure
 * @param z Pointer to measurement vector (p x 1)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_kalman_update(cal_kalman_t* kalman, const cal_matrix_t* z);

/**
 * @brief Get current state estimate
 * 
 * @param kalman Pointer to Kalman filter structure
 * @param state Pointer to output state vector (n x 1)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_kalman_get_state(const cal_kalman_t* kalman, cal_matrix_t* state);

/**
 * @brief Get current covariance estimate
 * 
 * @param kalman Pointer to Kalman filter structure
 * @param covariance Pointer to output covariance matrix (n x n)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_kalman_get_covariance(const cal_kalman_t* kalman, cal_matrix_t* covariance);

/**
 * @brief Reset Kalman filter to initial state
 * 
 * @param kalman Pointer to Kalman filter structure
 * @param initial_state Pointer to initial state vector (n x 1), can be NULL for zero initialization
 * @param initial_covariance Pointer to initial covariance matrix (n x n), can be NULL for identity matrix
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_kalman_reset(cal_kalman_t* kalman,
                             const cal_matrix_t* initial_state,
                             const cal_matrix_t* initial_covariance);

/**
 * @brief Free Kalman filter memory
 * 
 * Deallocates all memory allocated by cal_kalman_init.
 * 
 * @param kalman Pointer to Kalman filter structure
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_kalman_free(cal_kalman_t* kalman);

#ifdef __cplusplus
}
#endif

#endif /* CAL_KALMAN_H */
