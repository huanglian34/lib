/**
 * @file pid_incremental.c
 * @brief Incremental PID controller implementation
 * 
 * Incremental PID controller calculates the control output increment (Δu) 
 * instead of the absolute control value. This is useful for systems where
 * the control signal is accumulated or when you want to avoid integral windup.
 * 
 * Mathematical formula:
 * Δu(k) = Kp * [e(k) - e(k-1)] + Ki * e(k) + Kd * [e(k) - 2*e(k-1) + e(k-2)]
 * 
 * Where:
 * - Δu(k): Control output increment at time k
 * - e(k): Current error (setpoint - feedback)
 * - e(k-1): Previous error
 * - e(k-2): Error from two steps ago
 * - Kp, Ki, Kd: PID gains
 */

#include "cal_pid.h"
#include "cal_math.h"
#include <math.h>

/**
 * @brief Initialize incremental PID controller
 */
cal_error_t cal_pid_incremental_init(cal_pid_t* pid, const cal_pid_config_t* config) {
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
    
    /* Initialize state - for incremental PID, we track error history */
    pid->integral = 0.0;        /* Not used in incremental form */
    pid->prev_error = 0.0;      /* e(k-1) */
    pid->prev_prev_error = 0.0; /* e(k-2) */
    
    return CAL_OK;
}

/**
 * @brief Execute incremental PID control calculation
 * 
 * Calculates the control output increment based on current and past errors.
 * The user is responsible for accumulating this increment to get the actual control signal.
 */
cal_error_t cal_pid_incremental_execute(cal_pid_t* pid, cal_real_t setpoint, 
                                        cal_real_t feedback, cal_real_t* output_increment) {
    /* Parameter validation */
    if (pid == NULL || output_increment == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Calculate current error */
    cal_real_t error = setpoint - feedback;
    
    /* Calculate proportional increment: Kp * [e(k) - e(k-1)] */
    cal_real_t p_increment = pid->kp * (error - pid->prev_error);
    
    /* Calculate integral increment: Ki * e(k) */
    cal_real_t i_increment = pid->ki * error;
    
    /* Calculate derivative increment: Kd * [e(k) - 2*e(k-1) + e(k-2)] */
    cal_real_t d_increment = pid->kd * (error - (cal_real_t)2.0 * pid->prev_error + pid->prev_prev_error);
    
    /* Calculate total output increment */
    cal_real_t result = p_increment + i_increment + d_increment;
    
    /* Apply output increment limits (if needed) */
    if (result > pid->output_max) {
        result = pid->output_max;
    } else if (result < pid->output_min) {
        result = pid->output_min;
    }
    
    /* Update error history for next iteration */
    pid->prev_prev_error = pid->prev_error;  /* e(k-2) = e(k-1) */
    pid->prev_error = error;                 /* e(k-1) = e(k) */
    
    *output_increment = result;
    
    return CAL_OK;
}
