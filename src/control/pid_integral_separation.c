/**
 * @file pid_integral_separation.c
 * @brief Integral separation PID controller implementation
 * 
 * Integral separation PID is a variant of PID control that only activates
 * the integral term when the error is within a certain threshold. This prevents
 * integral windup during large errors and improves system response during
 * large setpoint changes or disturbances.
 * 
 * Mathematical formula:
 * - When |error| > separation_threshold:
 *   output = Kp * error + Kd * (error - prev_error)
 * 
 * - When |error| <= separation_threshold:
 *   output = Kp * error + Ki * sum(error) + Kd * (error - prev_error)
 * 
 * Where:
 * - separation_threshold: Error threshold for integral separation
 * - When error is large, integral term is disabled
 * - When error is small, full PID control is used
 */

#include "cal_pid.h"
#include "cal_math.h"
#include <math.h>

/**
 * @brief Initialize integral separation PID controller
 */
cal_error_t cal_pid_integral_separation_init(cal_pid_t* pid, const cal_pid_config_t* config,
                                             cal_real_t separation_threshold) {
    /* Parameter validation */
    if (pid == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Validate separation threshold */
    if (separation_threshold < 0.0) {
        return CAL_ERROR_INVALID_PARAM;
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
    
    /* Store separation threshold */
    pid->separation_threshold = separation_threshold;
    
    /* Initialize state */
    pid->integral = 0.0;
    pid->prev_error = 0.0;
    pid->prev_prev_error = 0.0;
    
    return CAL_OK;
}

/**
 * @brief Execute integral separation PID control calculation
 * 
 * Calculates control output with integral separation logic.
 * The integral term is only active when the error magnitude is below
 * the separation threshold.
 */
cal_error_t cal_pid_integral_separation_execute(cal_pid_t* pid, cal_real_t setpoint,
                                                cal_real_t feedback, cal_real_t* output) {
    /* Parameter validation */
    if (pid == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Calculate error */
    cal_real_t error = setpoint - feedback;
    
    /* Get separation threshold */
    cal_real_t separation_threshold = pid->separation_threshold;
    
    /* Calculate proportional term */
    cal_real_t p_term = pid->kp * error;
    
    /* Calculate integral term with separation logic */
    cal_real_t i_term = 0.0;
    cal_real_t error_abs = cal_abs(error);
    
    if (error_abs <= separation_threshold) {
        /* Error is small enough, enable integral term */
        pid->integral += error;
        
        /* Integral clamping */
        if (pid->integral > pid->integral_max) {
            pid->integral = pid->integral_max;
        } else if (pid->integral < pid->integral_min) {
            pid->integral = pid->integral_min;
        }
    }
    /* else: Error is too large, don't accumulate integral (keep current value) */
    
    /* Always use the integral term in output calculation */
    i_term = pid->ki * pid->integral;
    
    /* Calculate derivative term */
    cal_real_t d_term = pid->kd * (error - pid->prev_error);
    
    /* Save current error for next iteration */
    pid->prev_error = error;
    
    /* Calculate total output */
    cal_real_t result = p_term + i_term + d_term;
    
    /* Output clamping */
    if (result > pid->output_max) {
        result = pid->output_max;
    } else if (result < pid->output_min) {
        result = pid->output_min;
    }
    
    *output = result;
    
    return CAL_OK;
}
