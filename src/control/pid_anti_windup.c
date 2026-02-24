/**
 * @file pid_anti_windup.c
 * @brief Anti-windup PID controller implementation
 * 
 * Anti-windup PID controller prevents integral windup when the control output
 * saturates. This implementation uses the back-calculation method where the
 * integral term is adjusted when output saturation occurs.
 * 
 * Integral windup occurs when the integral term accumulates excessively during
 * periods when the control output is saturated. This can lead to poor transient
 * response and overshoot when the system eventually responds.
 * 
 * Mathematical formula:
 * output_raw = Kp * error + Ki * integral + Kd * (error - prev_error)
 * output = saturate(output_raw, output_min, output_max)
 * 
 * If output is saturated:
 *   integral = integral - Kb * (output_raw - output)
 * 
 * Where:
 * - Kb: Back-calculation gain (anti-windup gain)
 * - output_raw: Unsaturated output
 * - output: Saturated output
 * - The term (output_raw - output) represents the saturation error
 * 
 * The back-calculation method adjusts the integral term to prevent it from
 * growing unbounded when the output is saturated.
 */

#include "cal_pid.h"
#include "cal_math.h"
#include <math.h>

/**
 * @brief Initialize anti-windup PID controller
 */
cal_error_t cal_pid_anti_windup_init(cal_pid_t* pid, const cal_pid_config_t* config,
                                     cal_real_t back_calculation_gain) {
    /* Parameter validation */
    if (pid == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Validate limit ranges */
    if (config->integral_min > config->integral_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->output_min > config->output_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Initialize parameters */
    pid->kp = config->kp;
    pid->ki = config->ki;
    pid->kd = config->kd;
    pid->integral_max = config->integral_max;
    pid->integral_min = config->integral_min;
    pid->output_max = config->output_max;
    pid->output_min = config->output_min;
    
    /* Set back-calculation gain */
    /* If back_calculation_gain <= 0, use default value of 1/Ki */
    if (back_calculation_gain <= 0.0f) {
        /* Use default: Kb = 1/Ki (if Ki != 0) */
        if (config->ki != 0.0f) {
            pid->back_calculation_gain = 1.0f / config->ki;
        } else {
            /* If Ki is zero, set Kb to 1.0 as a safe default */
            pid->back_calculation_gain = 1.0f;
        }
    } else {
        pid->back_calculation_gain = back_calculation_gain;
    }
    
    /* Initialize state */
    pid->integral = 0.0;
    pid->prev_error = 0.0;
    pid->prev_prev_error = 0.0;
    
    return CAL_OK;
}

/**
 * @brief Execute anti-windup PID control calculation
 * 
 * Calculates control output with back-calculation anti-windup.
 * When the output saturates, the integral term is adjusted to prevent windup.
 */
cal_error_t cal_pid_anti_windup_execute(cal_pid_t* pid, cal_real_t setpoint,
                                        cal_real_t feedback, cal_real_t* output) {
    /* Parameter validation */
    if (pid == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Calculate error */
    cal_real_t error = setpoint - feedback;
    
    /* Calculate proportional term */
    cal_real_t p_term = pid->kp * error;
    
    /* Update integral term (before anti-windup adjustment) */
    pid->integral += error;
    
    /* Apply integral limits */
    if (pid->integral > pid->integral_max) {
        pid->integral = pid->integral_max;
    } else if (pid->integral < pid->integral_min) {
        pid->integral = pid->integral_min;
    }
    
    /* Calculate integral term */
    cal_real_t i_term = pid->ki * pid->integral;
    
    /* Calculate derivative term */
    cal_real_t d_term = pid->kd * (error - pid->prev_error);
    
    /* Calculate unsaturated output */
    cal_real_t output_raw = p_term + i_term + d_term;
    
    /* Apply output saturation */
    cal_real_t output_saturated = output_raw;
    if (output_saturated > pid->output_max) {
        output_saturated = pid->output_max;
    } else if (output_saturated < pid->output_min) {
        output_saturated = pid->output_min;
    }
    
    /* Back-calculation anti-windup adjustment */
    /* If output is saturated, adjust the integral term */
    if (output_raw != output_saturated) {
        /* Calculate saturation error */
        cal_real_t saturation_error = output_raw - output_saturated;
        
        /* Adjust integral term using back-calculation */
        /* integral = integral - Kb * saturation_error / Ki */
        /* This is equivalent to: integral_adjustment = -Kb * saturation_error / Ki */
        if (pid->ki != 0.0) {
            cal_real_t integral_adjustment = -pid->back_calculation_gain * saturation_error / pid->ki;
            pid->integral += integral_adjustment;
            
            /* Ensure integral stays within limits after adjustment */
            if (pid->integral > pid->integral_max) {
                pid->integral = pid->integral_max;
            } else if (pid->integral < pid->integral_min) {
                pid->integral = pid->integral_min;
            }
        }
    }
    
    /* Save current error for next iteration */
    pid->prev_error = error;
    
    /* Return saturated output */
    *output = output_saturated;
    
    return CAL_OK;
}
