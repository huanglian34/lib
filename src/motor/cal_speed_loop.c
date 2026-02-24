/**
 * @file cal_speed_loop.c
 * @brief Speed loop PI controller implementation
 */

#include "cal_speed_loop.h"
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

cal_error_t cal_speed_loop_init(cal_speed_loop_t* controller, 
                                 const cal_speed_loop_config_t* config) {
    // Parameter validation
    if (controller == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Validate parameter validity
    if (config->sample_time <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->integral_min >= config->integral_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->output_min >= config->output_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->accel_min >= config->accel_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Initialize parameters
    controller->kp = config->kp;
    controller->ki = config->ki;
    
    controller->integral = 0.0;
    
    controller->integral_max = config->integral_max;
    controller->integral_min = config->integral_min;
    
    controller->output_max = config->output_max;
    controller->output_min = config->output_min;
    
    controller->accel_max = config->accel_max;
    controller->accel_min = config->accel_min;
    
    controller->prev_speed_ref = 0.0;
    
    controller->sample_time = config->sample_time;
    
    return CAL_OK;
}

cal_error_t cal_speed_loop_execute(cal_speed_loop_t* controller,
                                    cal_real_t speed_ref,
                                    cal_real_t speed_feedback,
                                    cal_real_t* iq_ref) {
    // Parameter validation
    if (controller == NULL || iq_ref == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Apply acceleration limiting to speed reference
    // Calculate the maximum allowed speed change based on acceleration limits
    cal_real_t max_speed_change = controller->accel_max * controller->sample_time;
    cal_real_t min_speed_change = controller->accel_min * controller->sample_time;
    
    // Calculate the desired speed change
    cal_real_t speed_change = speed_ref - controller->prev_speed_ref;
    
    // Limit the speed change
    speed_change = saturate(speed_change, min_speed_change, max_speed_change);
    
    // Calculate the limited speed reference
    cal_real_t speed_ref_limited = controller->prev_speed_ref + speed_change;
    
    // Update previous speed reference for next iteration
    controller->prev_speed_ref = speed_ref_limited;
    
    // Calculate speed error using the limited reference
    cal_real_t error = speed_ref_limited - speed_feedback;
    
    // Calculate proportional term
    cal_real_t p_term = controller->kp * error;
    
    // Calculate integral term (using trapezoidal integration)
    cal_real_t integral_increment = controller->ki * error * controller->sample_time;
    
    // Temporary integral calculation (for anti-windup)
    cal_real_t temp_integral = controller->integral + integral_increment;
    
    // Integral limiting
    temp_integral = saturate(temp_integral, controller->integral_min, controller->integral_max);
    
    // Calculate PI output (current reference)
    cal_real_t output = p_term + temp_integral;
    
    // Output current limiting
    cal_real_t output_limited = saturate(output, controller->output_min, controller->output_max);
    
    // Integral anti-windup (Back-calculation anti-windup)
    // If output saturates, do not update integral term
    if ((output > controller->output_max && error > 0.0) ||
        (output < controller->output_min && error < 0.0)) {
        // Output saturated and error would worsen saturation, do not update integral
    } else {
        controller->integral = temp_integral;
    }
    
    // Output result
    *iq_ref = output_limited;
    
    return CAL_OK;
}

cal_error_t cal_speed_loop_reset(cal_speed_loop_t* controller) {
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    controller->integral = 0.0;
    controller->prev_speed_ref = 0.0;
    
    return CAL_OK;
}

cal_error_t cal_speed_loop_set_params(cal_speed_loop_t* controller,
                                       cal_real_t kp,
                                       cal_real_t ki) {
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    controller->kp = kp;
    controller->ki = ki;
    
    return CAL_OK;
}

cal_error_t cal_speed_loop_set_output_limits(cal_speed_loop_t* controller,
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

cal_error_t cal_speed_loop_set_accel_limits(cal_speed_loop_t* controller,
                                             cal_real_t accel_min,
                                             cal_real_t accel_max) {
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (accel_min >= accel_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    controller->accel_min = accel_min;
    controller->accel_max = accel_max;
    
    return CAL_OK;
}
