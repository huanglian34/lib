/**
 * @file cal_current_loop.c
 * @brief Current loop PI controller implementation
 */

#include "cal_current_loop.h"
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

cal_error_t cal_current_loop_init(cal_current_loop_t* controller, 
                                   const cal_current_loop_config_t* config) {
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
    
    // Initialize parameters
    controller->kp_d = config->kp_d;
    controller->ki_d = config->ki_d;
    controller->kp_q = config->kp_q;
    controller->ki_q = config->ki_q;
    
    controller->integral_d = 0.0;
    controller->integral_q = 0.0;
    
    controller->integral_max = config->integral_max;
    controller->integral_min = config->integral_min;
    
    controller->output_max = config->output_max;
    controller->output_min = config->output_min;
    
    controller->Ld = config->Ld;
    controller->Lq = config->Lq;
    controller->Rs = config->Rs;
    controller->flux_linkage = config->flux_linkage;
    
    controller->sample_time = config->sample_time;
    
    return CAL_OK;
}

cal_error_t cal_current_loop_execute(cal_current_loop_t* controller,
                                      cal_real_t id_ref,
                                      cal_real_t iq_ref,
                                      cal_real_t id_feedback,
                                      cal_real_t iq_feedback,
                                      cal_real_t omega_e,
                                      cal_dq_t* output) {
    // Parameter validation
    if (controller == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Calculate current error
    cal_real_t error_d = id_ref - id_feedback;
    cal_real_t error_q = iq_ref - iq_feedback;
    
    // Calculate proportional term
    cal_real_t p_d = controller->kp_d * error_d;
    cal_real_t p_q = controller->kp_q * error_q;
    
    // Calculate integral term (using trapezoidal integration)
    cal_real_t integral_increment_d = controller->ki_d * error_d * controller->sample_time;
    cal_real_t integral_increment_q = controller->ki_q * error_q * controller->sample_time;
    
    // Temporary output calculation (for anti-windup)
    cal_real_t temp_integral_d = controller->integral_d + integral_increment_d;
    cal_real_t temp_integral_q = controller->integral_q + integral_increment_q;
    
    // Integral limiting
    temp_integral_d = saturate(temp_integral_d, controller->integral_min, controller->integral_max);
    temp_integral_q = saturate(temp_integral_q, controller->integral_min, controller->integral_max);
    
    // Calculate PI output (without feedforward)
    cal_real_t vd_pi = p_d + temp_integral_d;
    cal_real_t vq_pi = p_q + temp_integral_q;
    
    // Feedforward decoupling compensation
    // Vd = Vd_PI - omega_e * Lq * Iq
    // Vq = Vq_PI + omega_e * (Ld * Id + flux_linkage)
    cal_real_t vd_decoupling = -omega_e * controller->Lq * iq_feedback;
    cal_real_t vq_decoupling = omega_e * (controller->Ld * id_feedback + controller->flux_linkage);
    
    // Total output voltage
    cal_real_t vd_total = vd_pi + vd_decoupling;
    cal_real_t vq_total = vq_pi + vq_decoupling;
    
    // Output limiting
    vd_total = saturate(vd_total, controller->output_min, controller->output_max);
    vq_total = saturate(vq_total, controller->output_min, controller->output_max);
    
    // Integral anti-windup (Back-calculation anti-windup)
    // If output saturates, do not update integral term
    cal_real_t vd_before_limit = vd_pi + vd_decoupling;
    cal_real_t vq_before_limit = vq_pi + vq_decoupling;
    
    // Check if d-axis is saturated
    if ((vd_before_limit > controller->output_max && error_d > 0.0) ||
        (vd_before_limit < controller->output_min && error_d < 0.0)) {
        // Output saturated and error would worsen saturation, do not update integral
    } else {
        controller->integral_d = temp_integral_d;
    }
    
    // Check if q-axis is saturated
    if ((vq_before_limit > controller->output_max && error_q > 0.0) ||
        (vq_before_limit < controller->output_min && error_q < 0.0)) {
        // Output saturated and error would worsen saturation, do not update integral
    } else {
        controller->integral_q = temp_integral_q;
    }
    
    // Output result
    output->d = vd_total;
    output->q = vq_total;
    
    return CAL_OK;
}

cal_error_t cal_current_loop_reset(cal_current_loop_t* controller) {
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    controller->integral_d = 0.0;
    controller->integral_q = 0.0;
    
    return CAL_OK;
}

cal_error_t cal_current_loop_set_d_params(cal_current_loop_t* controller,
                                           cal_real_t kp,
                                           cal_real_t ki) {
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    controller->kp_d = kp;
    controller->ki_d = ki;
    
    return CAL_OK;
}

cal_error_t cal_current_loop_set_q_params(cal_current_loop_t* controller,
                                           cal_real_t kp,
                                           cal_real_t ki) {
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    controller->kp_q = kp;
    controller->ki_q = ki;
    
    return CAL_OK;
}

cal_error_t cal_current_loop_set_output_limits(cal_current_loop_t* controller,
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
