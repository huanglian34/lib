/**
 * @file cal_mras_observer.h
 * @brief Model Reference Adaptive System (MRAS) Observer for Control Algorithms Library
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements a Model Reference Adaptive System (MRAS) observer for
 * motor control applications. MRAS is commonly used for sensorless control to
 * estimate rotor position and speed.
 * 
 * Algorithm:
 * The MRAS observer uses two models:
 * 1. Reference model: Based on stator equations (voltage model)
 * 2. Adjustable model: Based on rotor equations (current model)
 * 
 * The error between the two models is used to adapt the estimated speed/position
 * using a PI controller or other adaptation mechanism.
 * 
 * For PMSM motor:
 * Reference model (voltage model):
 *   ψ_α = ∫(V_α - R_s*I_α)dt
 *   ψ_β = ∫(V_β - R_s*I_β)dt
 * 
 * Adjustable model (current model):
 *   ψ_α' = L_s*I_α + ψ_f*cos(θ)
 *   ψ_β' = L_s*I_β + ψ_f*sin(θ)
 * 
 * Adaptation law:
 *   ε = ψ_α*ψ_β' - ψ_β*ψ_α'  (cross product error)
 *   ω_est = K_p*ε + K_i*∫ε dt
 *   θ_est = ∫ω_est dt
 * 
 * Where:
 *   V_α, V_β: Stator voltages in αβ frame
 *   I_α, I_β: Stator currents in αβ frame
 *   ψ_α, ψ_β: Flux linkages from reference model
 *   ψ_α', ψ_β': Flux linkages from adjustable model
 *   R_s: Stator resistance
 *   L_s: Stator inductance
 *   ψ_f: Permanent magnet flux linkage
 *   θ: Rotor position
 *   ω: Rotor speed
 *   K_p, K_i: Adaptation gains
 * 
 * @note Requirements: 9.7
 */

#ifndef CAL_MRAS_OBSERVER_H
#define CAL_MRAS_OBSERVER_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief MRAS observer configuration structure
 */
typedef struct {
    /* Motor parameters */
    cal_real_t Rs;                    /**< Stator resistance (Ohm) */
    cal_real_t Ls;                    /**< Stator inductance (H) */
    cal_real_t flux_linkage;          /**< Permanent magnet flux linkage (Wb) */
    
    /* Adaptation gains */
    cal_real_t Kp;                    /**< Proportional gain for speed adaptation */
    cal_real_t Ki;                    /**< Integral gain for speed adaptation */
    
    /* Limits */
    cal_real_t speed_max;             /**< Maximum speed (rad/s) */
    cal_real_t speed_min;             /**< Minimum speed (rad/s) */
    
    /* Sample time */
    cal_real_t Ts;                    /**< Sample time (s) */
} cal_mras_config_t;

/**
 * @brief MRAS observer state structure
 */
typedef struct {
    /* Configuration */
    cal_real_t Rs;
    cal_real_t Ls;
    cal_real_t flux_linkage;
    cal_real_t Kp;
    cal_real_t Ki;
    cal_real_t speed_max;
    cal_real_t speed_min;
    cal_real_t Ts;
    
    /* Reference model state (voltage model) */
    cal_real_t flux_alpha_ref;        /**< α-axis flux from reference model */
    cal_real_t flux_beta_ref;         /**< β-axis flux from reference model */
    
    /* Adjustable model state (current model) */
    cal_real_t flux_alpha_adj;        /**< α-axis flux from adjustable model */
    cal_real_t flux_beta_adj;         /**< β-axis flux from adjustable model */
    
    /* Estimated states */
    cal_real_t theta_est;             /**< Estimated rotor position (rad) */
    cal_real_t omega_est;             /**< Estimated rotor speed (rad/s) */
    
    /* Adaptation mechanism */
    cal_real_t error;                 /**< Cross product error */
    cal_real_t error_integral;        /**< Integral of error */
    
} cal_mras_observer_t;

/**
 * @brief Initialize MRAS observer
 * 
 * @param observer Pointer to MRAS observer structure
 * @param config Pointer to configuration structure
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_mras_observer_init(cal_mras_observer_t* observer,
                                   const cal_mras_config_t* config);

/**
 * @brief Execute MRAS observer step
 * 
 * Updates the estimated rotor position and speed based on measured voltages and currents.
 * 
 * @param observer Pointer to MRAS observer structure
 * @param V_alpha α-axis stator voltage (V)
 * @param V_beta β-axis stator voltage (V)
 * @param I_alpha α-axis stator current (A)
 * @param I_beta β-axis stator current (A)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_mras_observer_execute(cal_mras_observer_t* observer,
                                      cal_real_t V_alpha,
                                      cal_real_t V_beta,
                                      cal_real_t I_alpha,
                                      cal_real_t I_beta);

/**
 * @brief Get estimated rotor position
 * 
 * @param observer Pointer to MRAS observer structure
 * @param theta Pointer to output estimated position (rad)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_mras_observer_get_position(const cal_mras_observer_t* observer,
                                           cal_real_t* theta);

/**
 * @brief Get estimated rotor speed
 * 
 * @param observer Pointer to MRAS observer structure
 * @param omega Pointer to output estimated speed (rad/s)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_mras_observer_get_speed(const cal_mras_observer_t* observer,
                                        cal_real_t* omega);

/**
 * @brief Reset MRAS observer to initial state
 * 
 * @param observer Pointer to MRAS observer structure
 * @param initial_theta Initial rotor position (rad), use 0.0 if unknown
 * @param initial_omega Initial rotor speed (rad/s), use 0.0 if unknown
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_mras_observer_reset(cal_mras_observer_t* observer,
                                    cal_real_t initial_theta,
                                    cal_real_t initial_omega);

/**
 * @brief Set adaptation gains
 * 
 * Allows runtime adjustment of adaptation gains for tuning.
 * 
 * @param observer Pointer to MRAS observer structure
 * @param Kp Proportional gain
 * @param Ki Integral gain
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_mras_observer_set_gains(cal_mras_observer_t* observer,
                                        cal_real_t Kp,
                                        cal_real_t Ki);

#ifdef __cplusplus
}
#endif

#endif /* CAL_MRAS_OBSERVER_H */
