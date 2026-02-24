/**
 * @file cal_unscented_kalman_filter.h
 * @brief Unscented Kalman Filter (UKF) implementation for Control Algorithms Library
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements an Unscented Kalman Filter for nonlinear state estimation.
 * The UKF uses the unscented transformation to handle nonlinear system dynamics
 * and measurement models without requiring Jacobian calculations.
 * 
 * Algorithm:
 * 1. Generate sigma points around current state
 * 2. Propagate sigma points through nonlinear state transition
 * 3. Compute predicted mean and covariance from transformed sigma points
 * 4. Propagate sigma points through measurement function
 * 5. Compute predicted measurement and innovation covariance
 * 6. Compute Kalman gain and update state
 * 
 * Advantages over EKF:
 * - No need to compute Jacobian matrices
 * - Better accuracy for highly nonlinear systems
 * - Captures mean and covariance to 2nd order (vs 1st order for EKF)
 * 
 * Where:
 *   x: state vector (n x 1)
 *   P: state covariance matrix (n x n)
 *   f: nonlinear state transition function
 *   h: nonlinear measurement function
 *   u: control input vector (m x 1)
 *   Q: process noise covariance (n x n)
 *   R: measurement noise covariance (p x p)
 *   z: measurement vector (p x 1)
 *   α, β, κ: UKF tuning parameters
 * 
 * @note Requirements: 9.3
 */

#ifndef CAL_UNSCENTED_KALMAN_FILTER_H
#define CAL_UNSCENTED_KALMAN_FILTER_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Forward declaration */
struct cal_ukf_s;

/**
 * @brief Nonlinear state transition function pointer for UKF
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
typedef cal_error_t (*cal_ukf_state_transition_fn)(
    const cal_matrix_t* x,
    const cal_matrix_t* u,
    cal_real_t dt,
    cal_matrix_t* x_pred,
    void* user_data
);

/**
 * @brief Nonlinear measurement function pointer for UKF
 * 
 * Computes the predicted measurement: z_pred = h(x)
 * 
 * @param x State vector (n x 1)
 * @param z_pred Output predicted measurement vector (p x 1)
 * @param user_data User-provided data pointer
 * @return CAL_OK on success, error code otherwise
 */
typedef cal_error_t (*cal_ukf_measurement_fn)(
    const cal_matrix_t* x,
    cal_matrix_t* z_pred,
    void* user_data
);

/**
 * @brief Unscented Kalman Filter configuration structure
 */
typedef struct {
    uint32_t state_dim;                           /**< State vector dimension (n) */
    uint32_t input_dim;                           /**< Control input dimension (m) */
    uint32_t measurement_dim;                     /**< Measurement dimension (p) */
    
    cal_ukf_state_transition_fn state_transition; /**< Nonlinear state transition function */
    cal_ukf_measurement_fn measurement_fn;        /**< Nonlinear measurement function */
    
    cal_matrix_t Q;                               /**< Process noise covariance (n x n) */
    cal_matrix_t R;                               /**< Measurement noise covariance (p x p) */
    
    /* UKF tuning parameters */
    cal_real_t alpha;                             /**< Spread of sigma points (typically 1e-3) */
    cal_real_t beta;                              /**< Prior knowledge of distribution (2 for Gaussian) */
    cal_real_t kappa;                             /**< Secondary scaling parameter (typically 0 or 3-n) */
    
    void* user_data;                              /**< User-provided data for callback functions */
} cal_ukf_config_t;

/**
 * @brief Unscented Kalman Filter state structure
 */
typedef struct cal_ukf_s {
    uint32_t state_dim;                           /**< State vector dimension (n) */
    uint32_t input_dim;                           /**< Control input dimension (m) */
    uint32_t measurement_dim;                     /**< Measurement dimension (p) */
    uint32_t num_sigma_points;                    /**< Number of sigma points (2n+1) */
    
    cal_matrix_t x;                               /**< State estimate vector (n x 1) */
    cal_matrix_t P;                               /**< State covariance matrix (n x n) */
    
    /* Function pointers */
    cal_ukf_state_transition_fn state_transition;
    cal_ukf_measurement_fn measurement_fn;
    
    /* Noise covariance matrices */
    cal_matrix_t Q;                               /**< Process noise covariance (n x n) */
    cal_matrix_t R;                               /**< Measurement noise covariance (p x p) */
    
    /* UKF parameters */
    cal_real_t alpha;
    cal_real_t beta;
    cal_real_t kappa;
    cal_real_t lambda;                            /**< Composite scaling parameter */
    
    /* Weights */
    cal_real_t* Wm;                               /**< Weights for mean (2n+1) */
    cal_real_t* Wc;                               /**< Weights for covariance (2n+1) */
    
    /* Sigma points */
    cal_matrix_t sigma_points;                    /**< Sigma points (n x (2n+1)) */
    cal_matrix_t sigma_points_pred;               /**< Predicted sigma points (n x (2n+1)) */
    cal_matrix_t sigma_points_meas;               /**< Measurement sigma points (p x (2n+1)) */
    
    /* Working memory */
    cal_matrix_t x_pred;                          /**< Predicted state (n x 1) */
    cal_matrix_t P_pred;                          /**< Predicted covariance (n x n) */
    cal_matrix_t z_pred;                          /**< Predicted measurement (p x 1) */
    cal_matrix_t Pzz;                             /**< Innovation covariance (p x p) */
    cal_matrix_t Pxz;                             /**< Cross-covariance (n x p) */
    cal_matrix_t K;                               /**< Kalman gain (n x p) */
    cal_matrix_t innovation;                      /**< Innovation (p x 1) */
    
    /* Temporary matrices */
    cal_matrix_t temp_nn;                         /**< Temporary n x n matrix */
    cal_matrix_t temp_nn2;                        /**< Temporary n x n matrix 2 */
    cal_matrix_t temp_np;                         /**< Temporary n x p matrix */
    cal_matrix_t temp_pp;                         /**< Temporary p x p matrix */
    cal_matrix_t temp_n1;                         /**< Temporary n x 1 vector */
    cal_matrix_t temp_p1;                         /**< Temporary p x 1 vector */
    
    void* user_data;                              /**< User-provided data pointer */
} cal_ukf_t;

/**
 * @brief Initialize Unscented Kalman Filter
 * 
 * Allocates memory for the filter state and working matrices.
 * 
 * @param ukf Pointer to UKF structure
 * @param config Pointer to configuration structure
 * @param initial_state Pointer to initial state vector (n x 1), can be NULL for zero initialization
 * @param initial_covariance Pointer to initial covariance matrix (n x n), can be NULL for identity matrix
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ukf_init(cal_ukf_t* ukf,
                         const cal_ukf_config_t* config,
                         const cal_matrix_t* initial_state,
                         const cal_matrix_t* initial_covariance);

/**
 * @brief Prediction step of Unscented Kalman Filter
 * 
 * Predicts the next state and covariance using unscented transformation:
 * 1. Generate sigma points
 * 2. Propagate through state transition function
 * 3. Compute predicted mean and covariance
 * 
 * @param ukf Pointer to UKF structure
 * @param u Pointer to control input vector (m x 1), can be NULL if no control input
 * @param dt Time step
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ukf_predict(cal_ukf_t* ukf, const cal_matrix_t* u, cal_real_t dt);

/**
 * @brief Update step of Unscented Kalman Filter
 * 
 * Updates the state estimate based on measurement using unscented transformation:
 * 1. Propagate sigma points through measurement function
 * 2. Compute predicted measurement and innovation covariance
 * 3. Compute cross-covariance and Kalman gain
 * 4. Update state and covariance
 * 
 * @param ukf Pointer to UKF structure
 * @param z Pointer to measurement vector (p x 1)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ukf_update(cal_ukf_t* ukf, const cal_matrix_t* z);

/**
 * @brief Get current state estimate
 * 
 * @param ukf Pointer to UKF structure
 * @param state Pointer to output state vector (n x 1)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ukf_get_state(const cal_ukf_t* ukf, cal_matrix_t* state);

/**
 * @brief Get current covariance estimate
 * 
 * @param ukf Pointer to UKF structure
 * @param covariance Pointer to output covariance matrix (n x n)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ukf_get_covariance(const cal_ukf_t* ukf, cal_matrix_t* covariance);

/**
 * @brief Reset Unscented Kalman Filter to initial state
 * 
 * @param ukf Pointer to UKF structure
 * @param initial_state Pointer to initial state vector (n x 1), can be NULL for zero initialization
 * @param initial_covariance Pointer to initial covariance matrix (n x n), can be NULL for identity matrix
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ukf_reset(cal_ukf_t* ukf,
                          const cal_matrix_t* initial_state,
                          const cal_matrix_t* initial_covariance);

/**
 * @brief Free Unscented Kalman Filter memory
 * 
 * Deallocates all memory allocated by cal_ukf_init.
 * 
 * @param ukf Pointer to UKF structure
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_ukf_free(cal_ukf_t* ukf);

#ifdef __cplusplus
}
#endif

#endif /* CAL_UNSCENTED_KALMAN_FILTER_H */
