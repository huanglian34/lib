/**
 * @file cal_lqr.h
 * @brief Linear Quadratic Regulator (LQR) Control Algorithm
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements the Linear Quadratic Regulator (LQR) for state-space systems.
 * LQR is an optimal control method that minimizes a quadratic cost function.
 * 
 * For a system: x_dot = A*x + B*u
 * Design control law: u = -K*x
 * To minimize cost: J = integral(x'*Q*x + u'*R*u) dt
 * 
 * The optimal gain K is computed from the solution P of the Algebraic Riccati Equation (ARE):
 * A'*P + P*A - P*B*R^(-1)*B'*P + Q = 0
 * K = R^(-1)*B'*P
 * 
 * This implementation uses an iterative method to solve the ARE.
 */

#ifndef CAL_LQR_H
#define CAL_LQR_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_matrix.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief LQR controller configuration
 */
typedef struct {
    uint32_t n_states;          /**< Number of states */
    uint32_t n_inputs;          /**< Number of inputs */
    cal_matrix_t A;             /**< State matrix (n × n) */
    cal_matrix_t B;             /**< Input matrix (n × m) */
    cal_matrix_t Q;             /**< State cost matrix (n × n, symmetric positive semi-definite) */
    cal_matrix_t R;             /**< Input cost matrix (m × m, symmetric positive definite) */
    cal_matrix_t K;             /**< Optimal feedback gain matrix (m × n) */
    cal_matrix_t P;             /**< Solution to Riccati equation (n × n) */
    cal_real_t tolerance;       /**< Convergence tolerance for ARE solver */
    uint32_t max_iterations;    /**< Maximum iterations for ARE solver */
} cal_lqr_t;

/**
 * @brief Initialize LQR controller
 * 
 * Allocates memory for matrices and initializes the controller structure.
 * 
 * @param[in,out] lqr LQR controller instance
 * @param[in] n_states Number of states
 * @param[in] n_inputs Number of inputs
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 8.4.2
 */
cal_error_t cal_lqr_init(cal_lqr_t* lqr, uint32_t n_states, uint32_t n_inputs);

/**
 * @brief Set system matrices A and B
 * 
 * @param[in,out] lqr LQR controller instance
 * @param[in] A_data State matrix data (n × n, row-major)
 * @param[in] B_data Input matrix data (n × m, row-major)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 8.4.2
 */
cal_error_t cal_lqr_set_system(cal_lqr_t* lqr,
                               const cal_real_t* A_data,
                               const cal_real_t* B_data);

/**
 * @brief Set cost matrices Q and R
 * 
 * Q should be symmetric positive semi-definite (penalizes state deviation).
 * R should be symmetric positive definite (penalizes control effort).
 * 
 * @param[in,out] lqr LQR controller instance
 * @param[in] Q_data State cost matrix data (n × n, row-major)
 * @param[in] R_data Input cost matrix data (m × m, row-major)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 8.4.2
 */
cal_error_t cal_lqr_set_cost(cal_lqr_t* lqr,
                             const cal_real_t* Q_data,
                             const cal_real_t* R_data);

/**
 * @brief Set solver parameters
 * 
 * @param[in,out] lqr LQR controller instance
 * @param[in] tolerance Convergence tolerance (default: 1e-6)
 * @param[in] max_iterations Maximum iterations (default: 1000)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 8.4.2
 */
cal_error_t cal_lqr_set_solver_params(cal_lqr_t* lqr,
                                      cal_real_t tolerance,
                                      uint32_t max_iterations);

/**
 * @brief Compute optimal feedback gain K by solving the Algebraic Riccati Equation
 * 
 * Solves the continuous-time ARE:
 * A'*P + P*A - P*B*R^(-1)*B'*P + Q = 0
 * 
 * Then computes optimal gain:
 * K = R^(-1)*B'*P
 * 
 * Algorithm (Iterative method):
 * 1. Initialize P = Q
 * 2. Repeat until convergence:
 *    a. Compute K = R^(-1)*B'*P
 *    b. Compute A_cl = A - B*K (closed-loop A matrix)
 *    c. Solve Lyapunov equation: A_cl'*P_new + P_new*A_cl + Q + K'*R*K = 0
 *    d. Check convergence: ||P_new - P|| < tolerance
 *    e. P = P_new
 * 
 * @param[in,out] lqr LQR controller instance
 * @return CAL_OK on success, CAL_ERROR_NOT_CONVERGED if solver fails to converge, error code otherwise
 * 
 * @note Requirements: 8.4.2
 * @note System must be stabilizable
 * @note (Q, A) must be detectable
 */
cal_error_t cal_lqr_compute_gain(cal_lqr_t* lqr);

/**
 * @brief Compute control input using optimal state feedback
 * 
 * Computes control input: u = -K*x
 * 
 * @param[in] lqr LQR controller instance
 * @param[in] state Current state vector (size n)
 * @param[out] control Control input vector (size m)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 8.4.4
 */
cal_error_t cal_lqr_control(const cal_lqr_t* lqr,
                            const cal_real_t* state,
                            cal_real_t* control);

/**
 * @brief Free LQR controller resources
 * 
 * @param[in,out] lqr LQR controller instance
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 8.4.2
 */
cal_error_t cal_lqr_free(cal_lqr_t* lqr);

#ifdef __cplusplus
}
#endif

#endif /* CAL_LQR_H */
