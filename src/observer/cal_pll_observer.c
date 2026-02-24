/**
 * @file cal_pll_observer.c
 * @brief Phase-Locked Loop (PLL) Observer implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_pll_observer.h"
#include "cal_math.h"
#include <string.h>
#include <math.h>

/* Normalize angle to [-π, π] */
static cal_real_t normalize_angle(cal_real_t angle) {
    while (angle > (cal_real_t)CAL_PI) {
        angle -= (cal_real_t)CAL_2PI;
    }
    while (angle < (cal_real_t)(-CAL_PI)) {
        angle += (cal_real_t)CAL_2PI;
    }
    return angle;
}

cal_error_t cal_pll_observer_init(cal_pll_observer_t* observer,
                                  const cal_pll_config_t* config) {
    if (observer == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->Ts <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Store configuration */
    observer->type = config->type;
    observer->Kp = config->Kp;
    observer->Ki = config->Ki;
    observer->omega_ff = config->omega_ff;
    observer->omega_max = config->omega_max;
    observer->omega_min = config->omega_min;
    observer->Ts = config->Ts;
    
    /* Initialize states */
    observer->theta_est = (cal_real_t)0.0;
    observer->omega_est = config->omega_ff;
    observer->error = (cal_real_t)0.0;
    observer->error_integral = (cal_real_t)0.0;
    
    return CAL_OK;
}

cal_error_t cal_pll_observer_execute_motor(cal_pll_observer_t* observer,
                                           cal_real_t alpha,
                                           cal_real_t beta) {
    if (observer == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Step 1: Compute phase from αβ components */
    /* θ_measured = atan2(β, α) */
    cal_real_t theta_measured = (cal_real_t)atan2(beta, alpha);
    
    /* Step 2: Compute phase error */
    /* ε = θ_measured - θ_est */
    observer->error = normalize_angle(theta_measured - observer->theta_est);
    
    /* Step 3: Update frequency estimate using PI controller */
    /* ω_est = ω_ff + K_p*ε + K_i*∫ε dt */
    observer->error_integral += observer->error * observer->Ts;
    
    observer->omega_est = observer->omega_ff + 
                          observer->Kp * observer->error + 
                          observer->Ki * observer->error_integral;
    
    /* Apply frequency limits */
    if (observer->omega_est > observer->omega_max) {
        observer->omega_est = observer->omega_max;
        /* Anti-windup: stop integral accumulation */
        observer->error_integral -= observer->error * observer->Ts;
    } else if (observer->omega_est < observer->omega_min) {
        observer->omega_est = observer->omega_min;
        /* Anti-windup: stop integral accumulation */
        observer->error_integral -= observer->error * observer->Ts;
    }
    
    /* Step 4: Update phase estimate (VCO) */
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

cal_error_t cal_pll_observer_execute_grid(cal_pll_observer_t* observer,
                                          cal_real_t V_alpha,
                                          cal_real_t V_beta) {
    if (observer == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Step 1: Park transformation to get dq components */
    /* V_d = V_α*cos(θ) + V_β*sin(θ) */
    /* V_q = -V_α*sin(θ) + V_β*cos(θ) */
    
    cal_real_t cos_theta = (cal_real_t)cos(observer->theta_est);
    cal_real_t sin_theta = (cal_real_t)sin(observer->theta_est);
    
    cal_real_t V_d = V_alpha * cos_theta + V_beta * sin_theta;
    cal_real_t V_q = -V_alpha * sin_theta + V_beta * cos_theta;
    
    /* Step 2: Phase error is V_q (when d-axis is aligned with grid) */
    /* For small errors: V_q ≈ V_magnitude * sin(error) ≈ V_magnitude * error */
    /* Normalize by V_d to make error independent of voltage magnitude */
    
    cal_real_t V_magnitude = (cal_real_t)sqrt(V_d * V_d + V_q * V_q);
    
    if (V_magnitude > (cal_real_t)1e-6) {
        observer->error = V_q / V_magnitude;
    } else {
        observer->error = (cal_real_t)0.0;
    }
    
    /* Step 3: Update frequency estimate using PI controller */
    /* ω_est = ω_ff + K_p*ε + K_i*∫ε dt */
    observer->error_integral += observer->error * observer->Ts;
    
    observer->omega_est = observer->omega_ff + 
                          observer->Kp * observer->error + 
                          observer->Ki * observer->error_integral;
    
    /* Apply frequency limits */
    if (observer->omega_est > observer->omega_max) {
        observer->omega_est = observer->omega_max;
        /* Anti-windup: stop integral accumulation */
        observer->error_integral -= observer->error * observer->Ts;
    } else if (observer->omega_est < observer->omega_min) {
        observer->omega_est = observer->omega_min;
        /* Anti-windup: stop integral accumulation */
        observer->error_integral -= observer->error * observer->Ts;
    }
    
    /* Step 4: Update phase estimate (VCO) */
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

cal_error_t cal_pll_observer_get_phase(const cal_pll_observer_t* observer,
                                       cal_real_t* theta) {
    if (observer == NULL || theta == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    *theta = observer->theta_est;
    return CAL_OK;
}

cal_error_t cal_pll_observer_get_frequency(const cal_pll_observer_t* observer,
                                           cal_real_t* omega) {
    if (observer == NULL || omega == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    *omega = observer->omega_est;
    return CAL_OK;
}

cal_error_t cal_pll_observer_reset(cal_pll_observer_t* observer,
                                   cal_real_t initial_theta,
                                   cal_real_t initial_omega) {
    if (observer == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Set initial phase and frequency */
    observer->theta_est = initial_theta;
    observer->omega_est = initial_omega;
    
    /* Reset PI controller state */
    observer->error = (cal_real_t)0.0;
    observer->error_integral = (cal_real_t)0.0;
    
    return CAL_OK;
}

cal_error_t cal_pll_observer_set_gains(cal_pll_observer_t* observer,
                                       cal_real_t Kp,
                                       cal_real_t Ki) {
    if (observer == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    observer->Kp = Kp;
    observer->Ki = Ki;
    
    return CAL_OK;
}

cal_error_t cal_pll_observer_set_feedforward(cal_pll_observer_t* observer,
                                             cal_real_t omega_ff) {
    if (observer == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    observer->omega_ff = omega_ff;
    
    return CAL_OK;
}
