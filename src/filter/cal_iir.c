/**
 * @file cal_iir.c
 * @brief Generic IIR filter implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_iir.h"
#include "cal_config.h"
#include <string.h>

cal_error_t cal_iir_init(cal_iir_t* filter, const cal_iir_config_t* config) {
    // Parameter validation
    if (filter == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->b_coeffs == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->a_coeffs == NULL && config->num_a > 0) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Validate coefficient counts
    if (config->num_b == 0 || config->num_b > CAL_IIR_MAX_ORDER + 1) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    if (config->num_a > CAL_IIR_MAX_ORDER) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // Copy feedforward coefficients
    filter->num_b = config->num_b;
    for (uint32_t i = 0; i < config->num_b; i++) {
        filter->b_coeffs[i] = config->b_coeffs[i];
    }
    
    // Copy feedback coefficients
    filter->num_a = config->num_a;
    for (uint32_t i = 0; i < config->num_a; i++) {
        filter->a_coeffs[i] = config->a_coeffs[i];
    }
    
    // Initialize history buffers to zero
    for (uint32_t i = 0; i < CAL_IIR_MAX_ORDER + 1; i++) {
        filter->x_buffer[i] = (cal_real_t)0.0;
    }
    
    for (uint32_t i = 0; i < CAL_IIR_MAX_ORDER; i++) {
        filter->y_buffer[i] = (cal_real_t)0.0;
    }
    
    // Initialize buffer indices
    filter->x_index = 0;
    filter->y_index = 0;
    
    filter->initialized = true;
    
    return CAL_OK;
}

cal_error_t cal_iir_execute(cal_iir_t* filter, cal_real_t input, cal_real_t* output) {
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
    filter->x_buffer[filter->x_index] = input;
    
    // Calculate feedforward (numerator) sum: b0*x[n] + b1*x[n-1] + ... + bM*x[n-M]
    cal_real_t feedforward_sum = (cal_real_t)0.0;
    uint32_t x_idx = filter->x_index;
    
    for (uint32_t i = 0; i < filter->num_b; i++) {
        feedforward_sum += filter->b_coeffs[i] * filter->x_buffer[x_idx];
        
        // Move backwards in circular buffer
        if (x_idx == 0) {
            x_idx = filter->num_b - 1;
        } else {
            x_idx--;
        }
    }
    
    // Calculate feedback (denominator) sum: -a1*y[n-1] - a2*y[n-2] - ... - aN*y[n-N]
    cal_real_t feedback_sum = (cal_real_t)0.0;
    uint32_t y_idx = filter->y_index;
    
    for (uint32_t i = 0; i < filter->num_a; i++) {
        feedback_sum += filter->a_coeffs[i] * filter->y_buffer[y_idx];
        
        // Move backwards in circular buffer
        if (y_idx == 0) {
            y_idx = filter->num_a - 1;
        } else {
            y_idx--;
        }
    }
    
    // Calculate output: y[n] = feedforward_sum - feedback_sum
    cal_real_t result = feedforward_sum - feedback_sum;
    
    // Update output buffer index (move forward)
    filter->y_index++;
    if (filter->y_index >= filter->num_a) {
        filter->y_index = 0;
    }
    
    // Store output in circular buffer
    filter->y_buffer[filter->y_index] = result;
    
    // Update input buffer index (move forward)
    filter->x_index++;
    if (filter->x_index >= filter->num_b) {
        filter->x_index = 0;
    }
    
    *output = result;
    
    return CAL_OK;
}

cal_error_t cal_iir_reset(cal_iir_t* filter) {
    // Parameter validation
    if (filter == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Clear input history buffer
    for (uint32_t i = 0; i < CAL_IIR_MAX_ORDER + 1; i++) {
        filter->x_buffer[i] = (cal_real_t)0.0;
    }
    
    // Clear output history buffer
    for (uint32_t i = 0; i < CAL_IIR_MAX_ORDER; i++) {
        filter->y_buffer[i] = (cal_real_t)0.0;
    }
    
    // Reset buffer indices
    filter->x_index = 0;
    filter->y_index = 0;
    
    return CAL_OK;
}

cal_error_t cal_iir_set_coefficients(cal_iir_t* filter, const cal_iir_config_t* config) {
    // Parameter validation
    if (filter == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->b_coeffs == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->a_coeffs == NULL && config->num_a > 0) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Validate coefficient counts
    if (config->num_b == 0 || config->num_b > CAL_IIR_MAX_ORDER + 1) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    if (config->num_a > CAL_IIR_MAX_ORDER) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // Copy feedforward coefficients
    filter->num_b = config->num_b;
    for (uint32_t i = 0; i < config->num_b; i++) {
        filter->b_coeffs[i] = config->b_coeffs[i];
    }
    
    // Copy feedback coefficients
    filter->num_a = config->num_a;
    for (uint32_t i = 0; i < config->num_a; i++) {
        filter->a_coeffs[i] = config->a_coeffs[i];
    }
    
    return CAL_OK;
}
