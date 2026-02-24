/**
 * @file cal_moving_average.c
 * @brief Moving average filter implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_moving_average.h"
#include "cal_config.h"
#include <stdlib.h>
#include <string.h>

cal_error_t cal_moving_average_init(cal_moving_average_t* ma, 
                                     const cal_moving_average_config_t* config) {
    // Parameter validation
    if (ma == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Validate window size (must be at least 1)
    if (config->window_size == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Allocate circular buffer
    ma->buffer = (cal_real_t*)malloc(config->window_size * sizeof(cal_real_t));
    if (ma->buffer == NULL) {
        return CAL_ERROR_INVALID_PARAM;  // Memory allocation failed
    }
    
    // Initialize buffer to zero
    memset(ma->buffer, 0, config->window_size * sizeof(cal_real_t));
    
    // Initialize state
    ma->window_size = config->window_size;
    ma->index = 0;
    ma->count = 0;
    ma->sum = (cal_real_t)0.0;
    ma->initialized = true;
    
    return CAL_OK;
}

cal_error_t cal_moving_average_execute(cal_moving_average_t* ma, 
                                        cal_real_t input, 
                                        cal_real_t* output) {
    // Parameter validation
    if (ma == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (!ma->initialized || ma->buffer == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Remove the oldest sample from the sum (if buffer is full)
    if (ma->count >= ma->window_size) {
        ma->sum -= ma->buffer[ma->index];
    }
    
    // Add the new sample to the buffer and sum
    ma->buffer[ma->index] = input;
    ma->sum += input;
    
    // Update count (saturate at window_size)
    if (ma->count < ma->window_size) {
        ma->count++;
    }
    
    // Advance circular buffer index
    ma->index++;
    if (ma->index >= ma->window_size) {
        ma->index = 0;
    }
    
    // Compute average over available samples
    *output = ma->sum / (cal_real_t)ma->count;
    
    return CAL_OK;
}

cal_error_t cal_moving_average_reset(cal_moving_average_t* ma) {
    // Parameter validation
    if (ma == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (!ma->initialized || ma->buffer == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Clear buffer
    memset(ma->buffer, 0, ma->window_size * sizeof(cal_real_t));
    
    // Reset state
    ma->index = 0;
    ma->count = 0;
    ma->sum = (cal_real_t)0.0;
    
    return CAL_OK;
}

cal_error_t cal_moving_average_destroy(cal_moving_average_t* ma) {
    // Parameter validation
    if (ma == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Free buffer if allocated
    if (ma->buffer != NULL) {
        free(ma->buffer);
        ma->buffer = NULL;
    }
    
    // Reset state
    ma->window_size = 0;
    ma->index = 0;
    ma->count = 0;
    ma->sum = (cal_real_t)0.0;
    ma->initialized = false;
    
    return CAL_OK;
}
