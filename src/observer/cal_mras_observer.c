/**
 * @file cal_mras_observer.c
 * @brief Model Reference Adaptive System (MRAS) Observer implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_mras_observer.h"
#include "cal_math.h"
#include <string.h>
#include <math.h>

cal_error_t cal_mras_observer_init(cal_mras_observer_t* observer,
                                   const cal_mras_config_t* config) {
    if (observer == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->Rs <= (cal_real_t)0.0 || config->Ls <= (cal_real_t)0.0 || config->flux_linkage <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->Ts <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Store configuration */
    observer->Rs = config->Rs;
    observer->Ls = config->Ls;
    observer->flux_linkage = config->flux_linkage;
    observer->Kp = config->Kp;
    observer->Ki = config->Ki;
    observer->speed_max = config->speed_max;
    observer->speed_min = config->speed_min;
    observer->Ts = config->Ts;
    
    /* Initialize states to zero */
    observer->flux_alpha_ref = (cal_real_t)0.0;
    observer->flux_beta_ref = (cal_real_t)0.0;
    observer->flux_alpha_adj = (cal_real_t)0.0;
    observer->flux_beta_adj = (cal_real_t)0.0;
    observer->theta_est = (cal_real_t)0.0;
    observer->omega_est = (cal_real_t)0.0;
    observer->error = (cal_real_t)0.0;
    observer->error_integral = (cal_real_t)0.0;
    
    return CAL_OK;
}

cal_error_t cal_mras_observer_execute(cal_mras_observer_t* observer,
                                      cal_real_t V_alpha,
                                      cal_real_t V_beta,
                                      cal_real_t I_alpha,
                                      cal_real_t I_beta) {
    if (observer == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Step 1: Update reference model (voltage model) */
    /* ψ_α = ∫(V_α - R_s*I_α)dt */
    /* ψ_β = ∫(V_β - R_s*I_β)dt */
    
    cal_real_t bemf_alpha = V_alpha - observer->Rs * I_alpha;
    cal_real_t bemf_beta = V_beta - observer->Rs * I_beta;
    
    /* Integrate using forward Euler */
    observer->flux_alpha_ref += bemf_alpha * observer->Ts;
    observer->flux_beta_ref += bemf_beta * observer->Ts;
    
    /* Step 2: Update adjustable model (current model) */
    /* ψ_α' = L_s*I_α + ψ_f*cos(θ) */
    /* ψ_β' = L_s*I_β + ψ_f*sin(θ) */
    
    cal_real_t cos_theta = (cal_real_t)cos(observer->theta_est);
    cal_real_t sin_theta = (cal_real_t)sin(observer->theta_est);
    
    observer->flux_alpha_adj = observer->Ls * I_alpha + observer->flux_linkage * cos_theta;
    observer->flux_beta_adj = observer->Ls * I_beta + observer->flux_linkage * sin_theta;
    
    /* Step 3: Compute adaptation error (cross product) */
    /* ε = ψ_α*ψ_β' - ψ_β*ψ_α' */
    
    observer->error = observer->flux_alpha_ref * observer->flux_beta_adj - 
                      observer->flux_beta_ref * observer->flux_alpha_adj;
    
    /* Step 4: Update speed estimate using PI adaptation law */
    /* ω_est = K_p*ε + K_i*∫ε dt */
    
    observer->error_integral += observer->error * observer->Ts;
    
    observer->omega_est = observer->Kp * observer->error + 
                          observer->Ki * observer->error_integral;
    
    /* Apply speed limits */
    if (observer->omega_est > observer->speed_max) {
        observer->omega_est = observer->speed_max;
        /* Anti-windup: stop integral accumulation */
        observer->error_integral -= observer->error * observer->Ts;
    } else if (observer->omega_est < observer->speed_min) {
        observer->omega_est = observer->speed_min;
        /* Anti-windup: stop integral accumulation */
        observer->error_integral -= observer->error * observer->Ts;
    }
    
    /* Step 5: Update position estimate */
    /* θ_est = ∫ω_est dt */
    
    observer->theta_est += observer->omega_est * observer->Ts;
    
    /* Normalize angle to [0, 2π) */
    while (observer->theta_est >= (cal_real_t)CAL_2PI) {
        observer->theta_est -= (cal_real_t)CAL_2PI;
    }
    while (observer->theta_est < (cal_real_t)0.0) {
        observer->theta_est += (cal_real_t)CAL_2PI;
    }
    
    return CAL_OK;
}

cal_error_t cal_mras_observer_get_position(const cal_mras_observer_t* observer,
                                           cal_real_t* theta) {
    if (observer == NULL || theta == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    *theta = observer->theta_est;
    return CAL_OK;
}

cal_error_t cal_mras_observer_get_speed(const cal_mras_observer_t* observer,
                                        cal_real_t* omega) {
    if (observer == NULL || omega == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    *omega = observer->omega_est;
    return CAL_OK;
}

cal_error_t cal_mras_observer_reset(cal_mras_observer_t* observer,
                                    cal_real_t initial_theta,
                                    cal_real_t initial_omega) {
    if (observer == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Reset flux estimates */
    observer->flux_alpha_ref = (cal_real_t)0.0;
    observer->flux_beta_ref = (cal_real_t)0.0;
    observer->flux_alpha_adj = (cal_real_t)0.0;
    observer->flux_beta_adj = (cal_real_t)0.0;
    
    /* Set initial position and speed */
    observer->theta_est = initial_theta;
    observer->omega_est = initial_omega;
    
    /* Reset adaptation mechanism */
    observer->error = (cal_real_t)0.0;
    observer->error_integral = (cal_real_t)0.0;
    
    return CAL_OK;
}

cal_error_t cal_mras_observer_set_gains(cal_mras_observer_t* observer,
                                        cal_real_t Kp,
                                        cal_real_t Ki) {
    if (observer == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    observer->Kp = Kp;
    observer->Ki = Ki;
    
    return CAL_OK;
}
