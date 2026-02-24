/**
 * @file cal_pole_placement.h
 * @brief Pole Placement Control Algorithm
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements pole placement control for state-space systems.
 * Pole placement is a state feedback control design method that places
 * the closed-loop poles at desired locations to achieve desired system dynamics.
 * 
 * For a system: x_dot = A*x + B*u
 * Design control law: u = -K*x
 * Such that closed-loop system: x_dot = (A - B*K)*x
 * has eigenvalues at desired pole locations.
 * 
 * This implementation uses Ackermann's formula for SISO systems:
 * K = [0 0 ... 0 1] * [B AB A^2B ... A^(n-1)B]^(-1) * alpha(A)
 * where alpha(s) is the desired characteristic polynomial.
 */

#ifndef CAL_POLE_PLACEMENT_H
#define CAL_POLE_PLACEMENT_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_matrix.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Pole placement controller configuration
 */
typedef struct {
    uint32_t n_states;          /**< Number of states */
    uint32_t n_inputs;          /**< Number of inputs (currently only SISO supported) */
    cal_matrix_t A;             /**< State matrix (n × n) */
    cal_matrix_t B;             /**< Input matrix (n × 1 for SISO) */
    cal_matrix_t K;             /**< Feedback gain matrix (1 × n for SISO) */
    cal_real_t* desired_poles;  /**< Desired closed-loop poles (size n) */
} cal_pole_placement_t;

/**
 * @brief Initialize pole placement controller
 * 
 * Allocates memory for matrices and initializes the controller structure.
 * 
 * @param[in,out] pp Pole placement controller instance
 * @param[in] n_states Number of states
 * @param[in] n_inputs Number of inputs (must be 1 for current implementation)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 8.4.1
 */
cal_error_t cal_pole_placement_init(cal_pole_placement_t* pp, uint32_t n_states, uint32_t n_inputs);

/**
 * @brief Set system matrices A and B
 * 
 * @param[in,out] pp Pole placement controller instance
 * @param[in] A_data State matrix data (n × n, row-major)
 * @param[in] B_data Input matrix data (n × 1)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 8.4.1
 */
cal_error_t cal_pole_placement_set_system(cal_pole_placement_t* pp, 
                                          const cal_real_t* A_data,
                                          const cal_real_t* B_data);

/**
 * @brief Set desired pole locations
 * 
 * @param[in,out] pp Pole placement controller instance
 * @param[in] poles Desired closed-loop poles (size n)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 8.4.1
 */
cal_error_t cal_pole_placement_set_poles(cal_pole_placement_t* pp, const cal_real_t* poles);

/**
 * @brief Compute feedback gain matrix K using Ackermann's formula
 * 
 * Computes the state feedback gain K such that the closed-loop system
 * x_dot = (A - B*K)*x has eigenvalues at the desired pole locations.
 * 
 * Algorithm (Ackermann's formula for SISO systems):
 * 1. Compute controllability matrix: C = [B AB A^2B ... A^(n-1)B]
 * 2. Compute desired characteristic polynomial: alpha(s) = prod(s - pole_i)
 * 3. Evaluate alpha(A) = A^n + a_(n-1)*A^(n-1) + ... + a_1*A + a_0*I
 * 4. K = [0 0 ... 0 1] * C^(-1) * alpha(A)
 * 
 * @param[in,out] pp Pole placement controller instance
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 8.4.1
 * @note System must be controllable (controllability matrix must be invertible)
 */
cal_error_t cal_pole_placement_compute_gain(cal_pole_placement_t* pp);

/**
 * @brief Compute control input using state feedback
 * 
 * Computes control input: u = -K*x
 * 
 * @param[in] pp Pole placement controller instance
 * @param[in] state Current state vector (size n)
 * @param[out] control Control input (size 1 for SISO)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 8.4.4
 */
cal_error_t cal_pole_placement_control(const cal_pole_placement_t* pp,
                                       const cal_real_t* state,
                                       cal_real_t* control);

/**
 * @brief Free pole placement controller resources
 * 
 * @param[in,out] pp Pole placement controller instance
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 8.4.1
 */
cal_error_t cal_pole_placement_free(cal_pole_placement_t* pp);

#ifdef __cplusplus
}
#endif

#endif /* CAL_POLE_PLACEMENT_H */
