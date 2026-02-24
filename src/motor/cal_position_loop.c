/**
 * @file cal_position_loop.c
 * @brief Position loop PID controller implementation
 */

#include "cal_position_loop.h"
#include "cal_math.h"
#include <string.h>

/**
 * @brief Saturation limiting function
 */
static inline cal_real_t saturate(cal_real_t value, cal_real_t min, cal_real_t max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

cal_error_t cal_position_loop_init(cal_position_loop_t* controller, 
                                    const cal_position_loop_config_t* config) {
    /* Parameter validation */
    if (controller == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Validate parameter validity */
    if (config->sample_time <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->integral_min >= config->integral_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->error_min >= config->error_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->output_min >= config->output_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Initialize parameters */
    controller->kp = config->kp;
    controller->ki = config->ki;
    controller->kd = config->kd;
    
    controller->integral = 0.0;
    controller->prev_error = 0.0;
    
    controller->integral_max = config->integral_max;
    controller->integral_min = config->integral_min;
    
    controller->error_max = config->error_max;
    controller->error_min = config->error_min;
    
    controller->output_max = config->output_max;
    controller->output_min = config->output_min;
    
    controller->sample_time = config->sample_time;
    
    return CAL_OK;
}

cal_error_t cal_position_loop_execute(cal_position_loop_t* controller,
                                       cal_real_t position_ref,
                                       cal_real_t position_feedback,
                                       cal_real_t* speed_ref) {
    /* Parameter validation */
    if (controller == NULL || speed_ref == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Calculate position error */
    cal_real_t error = position_ref - position_feedback;
    
    /* Apply position error limiting */
    cal_real_t error_limited = saturate(error, controller->error_min, controller->error_max);
    
    /* Calculate proportional term */
    cal_real_t p_term = controller->kp * error_limited;
    
    /* Calculate integral term (using trapezoidal integration) */
    cal_real_t integral_increment = controller->ki * error_limited * controller->sample_time;
    
    /* Temporary integral calculation (for anti-windup) */
    cal_real_t temp_integral = controller->integral + integral_increment;
    
    /* Integral limiting */
    temp_integral = saturate(temp_integral, controller->integral_min, controller->integral_max);
    
    /* Calculate derivative term */
    /* Using backward difference: d_error/dt = (error - prev_error) / sample_time */
    cal_real_t d_term = controller->kd * (error_limited - controller->prev_error) / controller->sample_time;
    
    /* Calculate PID output (speed reference) */
    cal_real_t output = p_term + temp_integral + d_term;
    
    /* Output speed limiting */
    cal_real_t output_limited = saturate(output, controller->output_min, controller->output_max);
    
    /* Integral anti-windup (Back-calculation anti-windup) */
    /* If output saturates, do not update integral term */
    if ((output > controller->output_max && error_limited > 0.0) ||
        (output < controller->output_min && error_limited < 0.0)) {
        /* Output saturated and error would worsen saturation, do not update integral */
    } else {
        controller->integral = temp_integral;
    }
    
    /* Update previous error for next iteration */
    controller->prev_error = error_limited;
    
    /* Output result */
    *speed_ref = output_limited;
    
    return CAL_OK;
}

cal_error_t cal_position_loop_reset(cal_position_loop_t* controller) {
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    controller->integral = 0.0;
    controller->prev_error = 0.0;
    
    return CAL_OK;
}

cal_error_t cal_position_loop_set_params(cal_position_loop_t* controller,
                                          cal_real_t kp,
                                          cal_real_t ki,
                                          cal_real_t kd) {
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    controller->kp = kp;
    controller->ki = ki;
    controller->kd = kd;
    
    return CAL_OK;
}

cal_error_t cal_position_loop_set_output_limits(cal_position_loop_t* controller,
                                                 cal_real_t min,
                                                 cal_real_t max) {
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (min >= max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    controller->output_min = min;
    controller->output_max = max;
    
    return CAL_OK;
}

cal_error_t cal_position_loop_set_error_limits(cal_position_loop_t* controller,
                                                cal_real_t error_min,
                                                cal_real_t error_max) {
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (error_min >= error_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    controller->error_min = error_min;
    controller->error_max = error_max;
    
    return CAL_OK;
}
