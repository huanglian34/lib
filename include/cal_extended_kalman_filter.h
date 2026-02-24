/**
 * @file cal_extended_kalman_filter.h
 * @brief Extended Kalman Filter (EKF) implementation for Control Algorithms Library
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements an Extended Kalman Filter for nonlinear state estimation.
 * The EKF extends the standard Kalman filter to handle nonlinear system dynamics
 * and measurement models by linearizing them using Jacobian matrices.
 * 
 * Algorithm:
 * Prediction step:
 *   x_pred = f(x, u)                    // Nonlinear state transition
 *   F = ∂f/∂x |_(x,u)                   // Jacobian of state transition
 *   P_pred = F*P*F' + Q
 * 
 * Update step:
 *   H = ∂h/∂x |_x_pred                  // Jacobian of measurement function
 *   K = P_pred*H' / (H*P_pred*H' + R)
 *   y = z - h(x_pred)                   // Innovation (measurement residual)
 *   x = x_pred + K*y
 *   P = (I - K*H)*P_pred
 * 
 * Where:
 *   x: state vector (n x 1)
 *   P: state covariance matrix (n x n)
 *   f: nonlinear state transition function
 *   h: nonlinear measurement function
 *   F: Jacobian of f with respect to x (n x n)
 *   H: Jacobian of h with respect to x (p x n)
 *   u: control input vector (m x 1)
 *   Q: process noise covariance (n x n)
 *   R: measurement noise covariance (p x p)
 *   z: measurement vector (p x 1)
 *   K: Kalman gain (n x p)
 * 
 * @note Requirements: 9.2
 */

#ifndef CAL_EXTENDED_KALMAN_FILTER_H
#define CAL_EXTENDED_KALMAN_FILTER_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Forward declaration */
struct cal_ekf_s;

/**
 * @brief Nonlinear state transition function pointer
 * 
 * Computes the predicted state: x_pred = f(x, u, dt)
 * 
 * @param x Current state vector (n x 1)
 * @param u Control input vector (m x 1), can be NULL
 * @param dt Time step
 * @param x_pred Output predicted state vector (n x 1)
 * @param user_data User-provided data pointer
 * @return CAL_OK on success, error code otherwise
 */
typedef cal_error_t (*cal_ekf_state_transition_fn)(
    const cal_matrix_t* x,
    const cal_matrix_t* u,
    cal_real_t dt,
    cal_matrix_t* x_pred,
    void* user_data
);

/**
 * @brief Jacobian of state transition function pointer
 * 
 * Computes the Jacobian matrix: F = ∂f/∂x |_(x,u)
 * 
 * @param x Current state vector (n x 1)
 * @param u Control input vector (m x 1), can be NULL
 * @param dt Time step
 * @param F Output Jacobian matrix (n x n)
 * @param user_data User-provided data pointer
 * @return CAL_OK on success, error code otherwise
 */
typedef cal_error_t (*cal_ekf_state_jacobian_fn)(
    const cal_matrix_t* x,
    const cal_matrix_t* u,
    cal_real_t dt,
    cal_matrix_t* F,
    void* user_data
);

/**
 * @brief Nonlinear measurement function pointer
 * 
 * Computes the predicted measurement: z_pred = h(x)
 * 
 * @param x State vector (n x 1)
 * @param z_pred Output predicted measurement vector (p x 1)
 * @param user_data User-provided data pointer
 * @return CAL_OK on success, error code otherwise
 */
typedef cal_error_t (*cal_ekf_measurement_fn)(
    const cal_matrix_t* x,
    cal_matrix_t* z_pred,
    void* user_data
);

/**
 * @brief Jacobian of measurement function pointer
 * 
 * Computes the Jacobian matrix: H = ∂h/∂x |_x
 * 
 * @param x State vector (n x 1)
 * @param H Output Jacobian matrix (p x n)
 * @param user_data User-provided data pointer
 * @return CAL_OK on success, error code otherwise
 */
typedef cal_error_t (*cal_ekf_measurement_jacobian_fn)(
    const cal_matrix_t* x,
    cal_matrix_t* H,
    void* user_data
);

/**
 * @brief Extended Kalman Filter configuration structure
 */
typedef struct {
    uint32_t state_dim;                           /**< State vector dimension (n) */
    uint32_t input_dim;                           /**< Control input dimension (m) */
    uint32_t measurement_dim;                     /**< Measurement dimension (p) */
    
    cal_ekf_state_transition_fn state_transition; /**< Nonlinear state transition function */
    cal_ekf_state_jacobian_fn state_jacobian;     /**< Jacobian of state transition */
    cal_ekf_measurement_fn measurement_fn;        /**< Nonlinear measurement function */
    cal_ekf_measurement_jacobian_fn measurement_jacobian; /**< Jacobian of measurement */
    
    cal_matrix_t Q;                               /**< Process noise covariance (n x n) */
    cal_matrix_t R;                               /**< Measurement noise covariance (p x p) */
    
    void* user_data;                              /**< User-provided data for callback functions */
} cal_ekf_config_t;

/**
 * @brief Extended Kalman Filter state structure
 */
typedef struct cal_ekf_s {
    uint32_t state_dim;                           /**< State vector dimension (n) */
    uint32_t input_dim;                           /**< Control input dimension (m) */
    uint32_t measurement_dim;                     /**< Measurement dimension (p) */
    
    cal_matrix_t x;                               /**< State estimate vector (n x 1) */
    cal_matrix_t P;                               /**< State covariance matrix (n x n) */
    
    /* Function pointers */
    cal_ekf_state_transition_fn state_transition;
    cal_ekf_state_jacobian_fn state_jacobian;
    cal_ekf_measurement_fn measurement_fn;
    cal_ekf_measurement_jacobian_fn measurement_jacobian;
    
    /* Noise covariance matrices */
    cal_matrix_t Q;                               /**< Process noise covariance (n x n) */
    cal_matrix_t R;                               /**< Measurement noise covariance (p x p) */
    
    /* Working memory for intermediate calculations */
    cal_matrix_t x_pred;                          /**< Predicted state (n x 1) */
    cal_matrix_t P_pred;                          /**< Predicted covariance (n x n) */
    cal_matrix_t F;                               /**< State transition Jacobian (n x n) */
    cal_matrix_t H;                               /**< Measurement Jacobian (p x n) */
    cal_matrix_t K;                               /**< Kalman gain (n x p) */
    cal_matrix_t innovation;                      /**< Innovation (measurement residual) (p x 1) */
    cal_matrix_t z_pred;                          /**< Predicted measurement (p x 1) */
    cal_matrix_t S;                               /**< Innovation covariance (p x p) */
    
    /* Additional working matrices */
    cal_matrix_t temp_nn;                         /**< Temporary n x n matrix */
    cal_matrix_t temp_nn2;                        /**< Temporary n x n matrix 2 */
    cal_matrix_t temp_np;                         /**< Temporary n x p matrix */
    cal_matrix_t temp_pn;                         /**< Temporary p x n matrix */
    cal_matrix_t temp_pp;                         /**< Temporary p x p matrix */
    
    void* user_data;                              /**< User-provided data pointer */
} cal_ekf_t;

/**
 * @brief Initialize Extended Kalman Filter
 * 
 * Allocates memory for the filter state and working matrices.
 * 
 * @param ekf Pointer to EKF structure
 * @param config Pointer to configuration structure
 * @param initial_state Pointer to initial state vector (n x 1), can be NULL for zero initialization
 * @param initial_covariance Pointer to initial covariance matrix (n x n), can be NULL for identity matrix
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ekf_init(cal_ekf_t* ekf,
                         const cal_ekf_config_t* config,
                         const cal_matrix_t* initial_state,
                         const cal_matrix_t* initial_covariance);

/**
 * @brief Prediction step of Extended Kalman Filter
 * 
 * Predicts the next state and covariance using nonlinear model:
 *   x_pred = f(x, u, dt)
 *   F = ∂f/∂x |_(x,u)
 *   P_pred = F*P*F' + Q
 * 
 * @param ekf Pointer to EKF structure
 * @param u Pointer to control input vector (m x 1), can be NULL if no control input
 * @param dt Time step
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ekf_predict(cal_ekf_t* ekf, const cal_matrix_t* u, cal_real_t dt);

/**
 * @brief Update step of Extended Kalman Filter
 * 
 * Updates the state estimate based on measurement using linearized model:
 *   H = ∂h/∂x |_x_pred
 *   y = z - h(x_pred)
 *   S = H*P_pred*H' + R
 *   K = P_pred*H' * inv(S)
 *   x = x_pred + K*y
 *   P = (I - K*H)*P_pred
 * 
 * @param ekf Pointer to EKF structure
 * @param z Pointer to measurement vector (p x 1)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ekf_update(cal_ekf_t* ekf, const cal_matrix_t* z);

/**
 * @brief Get current state estimate
 * 
 * @param ekf Pointer to EKF structure
 * @param state Pointer to output state vector (n x 1)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ekf_get_state(const cal_ekf_t* ekf, cal_matrix_t* state);

/**
 * @brief Get current covariance estimate
 * 
 * @param ekf Pointer to EKF structure
 * @param covariance Pointer to output covariance matrix (n x n)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ekf_get_covariance(const cal_ekf_t* ekf, cal_matrix_t* covariance);

/**
 * @brief Reset Extended Kalman Filter to initial state
 * 
 * @param ekf Pointer to EKF structure
 * @param initial_state Pointer to initial state vector (n x 1), can be NULL for zero initialization
 * @param initial_covariance Pointer to initial covariance matrix (n x n), can be NULL for identity matrix
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ekf_reset(cal_ekf_t* ekf,
                          const cal_matrix_t* initial_state,
                          const cal_matrix_t* initial_covariance);

/**
 * @brief Free Extended Kalman Filter memory
 * 
 * Deallocates all memory allocated by cal_ekf_init.
 * 
 * @param ekf Pointer to EKF structure
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ekf_free(cal_ekf_t* ekf);

#ifdef __cplusplus
}
#endif

#endif /* CAL_EXTENDED_KALMAN_FILTER_H */
