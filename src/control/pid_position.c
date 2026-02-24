/**
 * @file pid_position.c
 * @brief Position-based PID controller implementation
 */

#include "cal_pid.h"
#include "cal_math.h"
#include <math.h>

/**
 * @brief Initialize position-based PID controller
 */
cal_error_t cal_pid_init(cal_pid_t* pid, const cal_pid_config_t* config) {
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
    
    /* Initialize state */
    pid->integral = 0.0;
    pid->prev_error = 0.0;
    pid->prev_prev_error = 0.0;
    
    return CAL_OK;
}

/**
 * @brief Execute position-based PID control calculation
 */
cal_error_t cal_pid_execute(cal_pid_t* pid, cal_real_t setpoint, 
                            cal_real_t feedback, cal_real_t* output) {
    /* Parameter validation */
    if (pid == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Calculate error */
    cal_real_t error = setpoint - feedback;
    
    /* Calculate proportional term */
    cal_real_t p_term = pid->kp * error;
    
    /* Calculate integral term */
    pid->integral += error;
    
    /* Integral clamping */
    if (pid->integral > pid->integral_max) {
        pid->integral = pid->integral_max;
    } else if (pid->integral < pid->integral_min) {
        pid->integral = pid->integral_min;
    }
    
    cal_real_t i_term = pid->ki * pid->integral;
    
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

/**
 * @brief Reset PID controller state
 */
cal_error_t cal_pid_reset(cal_pid_t* pid) {
    /* Parameter validation */
    if (pid == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Clear state */
    pid->integral = 0.0;
    pid->prev_error = 0.0;
    pid->prev_prev_error = 0.0;
    
    return CAL_OK;
}

/**
 * @brief Set PID proportional gain
 */
cal_error_t cal_pid_set_kp(cal_pid_t* pid, cal_real_t kp) {
    if (pid == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    pid->kp = kp;
    return CAL_OK;
}

/**
 * @brief Set PID integral gain
 */
cal_error_t cal_pid_set_ki(cal_pid_t* pid, cal_real_t ki) {
    if (pid == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    pid->ki = ki;
    return CAL_OK;
}

/**
 * @brief Set PID derivative gain
 */
cal_error_t cal_pid_set_kd(cal_pid_t* pid, cal_real_t kd) {
    if (pid == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    pid->kd = kd;
    return CAL_OK;
}

/**
 * @brief Set PID integral limits
 */
cal_error_t cal_pid_set_integral_limits(cal_pid_t* pid, cal_real_t min, cal_real_t max) {
    if (pid == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (min > max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    pid->integral_min = min;
    pid->integral_max = max;
    
    /* Clamp current integral value if it exceeds new limits */
    if (pid->integral > max) {
        pid->integral = max;
    } else if (pid->integral < min) {
        pid->integral = min;
    }
    
    return CAL_OK;
}

/**
 * @brief Set PID output limits
 */
cal_error_t cal_pid_set_output_limits(cal_pid_t* pid, cal_real_t min, cal_real_t max) {
    if (pid == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (min > max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    pid->output_min = min;
    pid->output_max = max;
    
    return CAL_OK;
}
