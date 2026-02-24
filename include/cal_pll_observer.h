/**
 * @file cal_pll_observer.h
 * @brief Phase-Locked Loop (PLL) Observer for Control Algorithms Library
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements a Phase-Locked Loop (PLL) observer for motor control
 * and grid synchronization applications. The PLL tracks the phase and frequency
 * of a sinusoidal signal.
 * 
 * Algorithm:
 * The PLL consists of three main components:
 * 1. Phase Detector (PD): Computes phase error
 * 2. Loop Filter (LF): PI controller that filters the error
 * 3. Voltage Controlled Oscillator (VCO): Generates estimated phase
 * 
 * For motor control (tracking rotor position):
 * Phase error is computed from back-EMF or flux:
 *   ε = atan2(β_component, α_component) - θ_est
 * 
 * PI controller updates frequency estimate:
 *   ω_est = ω_ff + K_p*ε + K_i*∫ε dt
 * 
 * VCO integrates frequency to get phase:
 *   θ_est = ∫ω_est dt
 * 
 * For grid synchronization (tracking grid voltage):
 * Phase error from Park transformation:
 *   ε = V_q  (when V_d is aligned with grid voltage)
 * 
 * Where:
 *   ε: Phase error
 *   θ_est: Estimated phase/position
 *   ω_est: Estimated frequency/speed
 *   ω_ff: Feedforward frequency (optional)
 *   K_p, K_i: PI controller gains
 * 
 * @note Requirements: 9.8
 */

#ifndef CAL_PLL_OBSERVER_H
#define CAL_PLL_OBSERVER_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief PLL observer type
 */
typedef enum {
    CAL_PLL_TYPE_MOTOR,               /**< Motor control PLL (tracks rotor position) */
    CAL_PLL_TYPE_GRID                 /**< Grid synchronization PLL (tracks grid phase) */
} cal_pll_type_t;

/**
 * @brief PLL observer configuration structure
 */
typedef struct {
    cal_pll_type_t type;              /**< PLL type */
    
    /* PI controller gains */
    cal_real_t Kp;                    /**< Proportional gain */
    cal_real_t Ki;                    /**< Integral gain */
    
    /* Feedforward frequency (optional) */
    cal_real_t omega_ff;              /**< Feedforward frequency/speed (rad/s) */
    
    /* Limits */
    cal_real_t omega_max;             /**< Maximum frequency/speed (rad/s) */
    cal_real_t omega_min;             /**< Minimum frequency/speed (rad/s) */
    
    /* Sample time */
    cal_real_t Ts;                    /**< Sample time (s) */
} cal_pll_config_t;

/**
 * @brief PLL observer state structure
 */
typedef struct {
    cal_pll_type_t type;
    
    /* Configuration */
    cal_real_t Kp;
    cal_real_t Ki;
    cal_real_t omega_ff;
    cal_real_t omega_max;
    cal_real_t omega_min;
    cal_real_t Ts;
    
    /* Estimated states */
    cal_real_t theta_est;             /**< Estimated phase/position (rad) */
    cal_real_t omega_est;             /**< Estimated frequency/speed (rad/s) */
    
    /* PI controller state */
    cal_real_t error;                 /**< Phase error */
    cal_real_t error_integral;        /**< Integral of error */
    
} cal_pll_observer_t;

/**
 * @brief Initialize PLL observer
 * 
 * @param observer Pointer to PLL observer structure
 * @param config Pointer to configuration structure
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_pll_observer_init(cal_pll_observer_t* observer,
                                  const cal_pll_config_t* config);

/**
 * @brief Execute PLL observer step for motor control
 * 
 * Tracks rotor position using back-EMF or flux components in αβ frame.
 * Phase error is computed as: ε = atan2(β, α) - θ_est
 * 
 * @param observer Pointer to PLL observer structure
 * @param alpha α-axis component (back-EMF or flux)
 * @param beta β-axis component (back-EMF or flux)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_pll_observer_execute_motor(cal_pll_observer_t* observer,
                                           cal_real_t alpha,
                                           cal_real_t beta);

/**
 * @brief Execute PLL observer step for grid synchronization
 * 
 * Tracks grid voltage phase using Park transformation.
 * Phase error is the q-axis voltage when d-axis is aligned with grid.
 * 
 * @param observer Pointer to PLL observer structure
 * @param V_alpha α-axis grid voltage
 * @param V_beta β-axis grid voltage
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_pll_observer_execute_grid(cal_pll_observer_t* observer,
                                          cal_real_t V_alpha,
                                          cal_real_t V_beta);

/**
 * @brief Get estimated phase/position
 * 
 * @param observer Pointer to PLL observer structure
 * @param theta Pointer to output estimated phase (rad)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_pll_observer_get_phase(const cal_pll_observer_t* observer,
                                       cal_real_t* theta);

/**
 * @brief Get estimated frequency/speed
 * 
 * @param observer Pointer to PLL observer structure
 * @param omega Pointer to output estimated frequency (rad/s)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_pll_observer_get_frequency(const cal_pll_observer_t* observer,
                                           cal_real_t* omega);

/**
 * @brief Reset PLL observer to initial state
 * 
 * @param observer Pointer to PLL observer structure
 * @param initial_theta Initial phase/position (rad), use 0.0 if unknown
 * @param initial_omega Initial frequency/speed (rad/s), use omega_ff if unknown
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_pll_observer_reset(cal_pll_observer_t* observer,
                                   cal_real_t initial_theta,
                                   cal_real_t initial_omega);

/**
 * @brief Set PI controller gains
 * 
 * Allows runtime adjustment of PI gains for tuning.
 * 
 * @param observer Pointer to PLL observer structure
 * @param Kp Proportional gain
 * @param Ki Integral gain
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_pll_observer_set_gains(cal_pll_observer_t* observer,
                                       cal_real_t Kp,
                                       cal_real_t Ki);

/**
 * @brief Set feedforward frequency
 * 
 * @param observer Pointer to PLL observer structure
 * @param omega_ff Feedforward frequency/speed (rad/s)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_pll_observer_set_feedforward(cal_pll_observer_t* observer,
                                             cal_real_t omega_ff);

#ifdef __cplusplus
}
#endif

#endif /* CAL_PLL_OBSERVER_H */
