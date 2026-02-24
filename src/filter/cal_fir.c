/**
 * @file cal_fir.c
 * @brief Generic FIR filter implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_fir.h"
#include "cal_config.h"
#include <string.h>

cal_error_t cal_fir_init(cal_fir_t* filter, const cal_fir_config_t* config) {
    // Parameter validation
    if (filter == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->coeffs == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Validate number of taps
    if (config->num_taps == 0 || config->num_taps > CAL_FIR_MAX_TAPS) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // Copy filter coefficients
    filter->num_taps = config->num_taps;
    for (uint32_t i = 0; i < config->num_taps; i++) {
        filter->coeffs[i] = config->coeffs[i];
    }
    
    // Initialize input buffer to zero
    for (uint32_t i = 0; i < CAL_FIR_MAX_TAPS; i++) {
        filter->buffer[i] = (cal_real_t)0.0;
    }
    
    // Initialize buffer index
    filter->index = 0;
    
    filter->initialized = true;
    
    return CAL_OK;
}

cal_error_t cal_fir_execute(cal_fir_t* filter, cal_real_t input, cal_real_t* output) {
    // Parameter validation
    if (filter == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (!filter->initialized) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Store current input in circular buffer
    filter->buffer[filter->index] = input;
    
    // Calculate convolution sum: y[n] = Σ h[k] * x[n-k]
    cal_real_t sum = (cal_real_t)0.0;
    uint32_t buf_idx = filter->index;
    
    for (uint32_t i = 0; i < filter->num_taps; i++) {
        sum += filter->coeffs[i] * filter->buffer[buf_idx];
        
        // Move backwards in circular buffer
        if (buf_idx == 0) {
            buf_idx = filter->num_taps - 1;
        } else {
            buf_idx--;
        }
    }
    
    // Update buffer index (move forward)
    filter->index++;
    if (filter->index >= filter->num_taps) {
        filter->index = 0;
    }
    
    *output = sum;
    
    return CAL_OK;
}

cal_error_t cal_fir_reset(cal_fir_t* filter) {
    // Parameter validation
    if (filter == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Clear input buffer
    for (uint32_t i = 0; i < CAL_FIR_MAX_TAPS; i++) {
        filter->buffer[i] = (cal_real_t)0.0;
    }
    
    // Reset buffer index
    filter->index = 0;
    
    return CAL_OK;
}

cal_error_t cal_fir_set_coefficients(cal_fir_t* filter, const cal_fir_config_t* config) {
    // Parameter validation
    if (filter == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->coeffs == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Validate number of taps
    if (config->num_taps == 0 || config->num_taps > CAL_FIR_MAX_TAPS) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // Copy filter coefficients
    filter->num_taps = config->num_taps;
    for (uint32_t i = 0; i < config->num_taps; i++) {
        filter->coeffs[i] = config->coeffs[i];
    }
    
    return CAL_OK;
}
