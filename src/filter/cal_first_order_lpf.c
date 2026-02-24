/**
 * @file cal_first_order_lpf.c
 * @brief First-order low-pass filter implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_first_order_lpf.h"
#include "cal_config.h"
#include <math.h>

/**
 * @brief Calculate filter coefficient alpha from cutoff and sampling frequencies
 * 
 * @param cutoff_freq Cutoff frequency in Hz
 * @param sample_freq Sampling frequency in Hz
 * @return Filter coefficient alpha
 */
static cal_real_t calculate_alpha(cal_real_t cutoff_freq, cal_real_t sample_freq) {
    // Time constant: τ = 1 / (2π * fc)
    cal_real_t tau = (cal_real_t)(1.0 / (2.0 * CAL_PI * cutoff_freq));
    
    // Sampling period: Ts = 1 / fs
    cal_real_t ts = (cal_real_t)(1.0 / sample_freq);
    
    // Filter coefficient: α = Ts / (Ts + τ)
    cal_real_t alpha = ts / (ts + tau);
    
    return alpha;
}

cal_error_t cal_first_order_lpf_init(cal_first_order_lpf_t* lpf, 
                                      const cal_first_order_lpf_config_t* config) {
    // Parameter validation
    if (lpf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Validate cutoff frequency (must be positive)
    if (config->cutoff_freq <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Validate sampling frequency (must be positive)
    if (config->sample_freq <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Validate Nyquist criterion: cutoff frequency must be less than half the sampling frequency
    if (config->cutoff_freq >= config->sample_freq / (cal_real_t)2.0) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // Calculate filter coefficient
    lpf->alpha = calculate_alpha(config->cutoff_freq, config->sample_freq);
    
    // Initialize state
    lpf->prev_output = (cal_real_t)0.0;
    lpf->initialized = true;
    
    return CAL_OK;
}

cal_error_t cal_first_order_lpf_execute(cal_first_order_lpf_t* lpf, 
                                         cal_real_t input, 
                                         cal_real_t* output) {
    // Parameter validation
    if (lpf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (!lpf->initialized) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Apply first-order low-pass filter equation:
    // y[k] = α * x[k] + (1 - α) * y[k-1]
    cal_real_t filtered = lpf->alpha * input + ((cal_real_t)1.0 - lpf->alpha) * lpf->prev_output;
    
    // Update state
    lpf->prev_output = filtered;
    
    // Store output
    *output = filtered;
    
    return CAL_OK;
}

cal_error_t cal_first_order_lpf_reset(cal_first_order_lpf_t* lpf) {
    // Parameter validation
    if (lpf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Reset state
    lpf->prev_output = (cal_real_t)0.0;
    
    return CAL_OK;
}

cal_error_t cal_first_order_lpf_set_cutoff(cal_first_order_lpf_t* lpf,
                                            cal_real_t cutoff_freq,
                                            cal_real_t sample_freq) {
    // Parameter validation
    if (lpf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Validate cutoff frequency (must be positive)
    if (cutoff_freq <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Validate sampling frequency (must be positive)
    if (sample_freq <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Validate Nyquist criterion
    if (cutoff_freq >= sample_freq / (cal_real_t)2.0) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // Recalculate filter coefficient
    lpf->alpha = calculate_alpha(cutoff_freq, sample_freq);
    
    return CAL_OK;
}
