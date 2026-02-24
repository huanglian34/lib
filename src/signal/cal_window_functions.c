/**
 * @file cal_window_functions.c
 * @brief Window functions implementation
 */

#include "cal_window_functions.h"
#include "cal_math.h"
#include <math.h>

/**
 * @brief Hanning Window
 */
cal_error_t cal_window_hanning(cal_real_t* window, uint32_t length) {
    // Parameter validation
    if (window == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (length == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Special case: length is 1
    if (length == 1) {
        window[0] = (cal_real_t)1.0;
        return CAL_OK;
    }
    
    // Calculate Hanning window
    // w(n) = 0.5 * (1 - cos(2*pi*n/(N-1)))
    const cal_real_t factor = (cal_real_t)CAL_2PI / (cal_real_t)(length - 1);
    
    for (uint32_t n = 0; n < length; n++) {
        cal_real_t angle = factor * (cal_real_t)n;
        window[n] = (cal_real_t)0.5 * ((cal_real_t)1.0 - (cal_real_t)cos(angle));
    }
    
    return CAL_OK;
}

/**
 * @brief Hamming Window
 */
cal_error_t cal_window_hamming(cal_real_t* window, uint32_t length) {
    // Parameter validation
    if (window == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (length == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Special case: length is 1
    if (length == 1) {
        window[0] = (cal_real_t)1.0;
        return CAL_OK;
    }
    
    // Calculate Hamming window
    // w(n) = 0.54 - 0.46 * cos(2*pi*n/(N-1))
    const cal_real_t factor = (cal_real_t)CAL_2PI / (cal_real_t)(length - 1);
    
    for (uint32_t n = 0; n < length; n++) {
        cal_real_t angle = factor * (cal_real_t)n;
        window[n] = (cal_real_t)0.54 - (cal_real_t)0.46 * (cal_real_t)cos(angle);
    }
    
    return CAL_OK;
}

/**
 * @brief Blackman Window
 */
cal_error_t cal_window_blackman(cal_real_t* window, uint32_t length) {
    // Parameter validation
    if (window == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (length == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Special case: length is 1
    if (length == 1) {
        window[0] = (cal_real_t)1.0;
        return CAL_OK;
    }
    
    // Calculate Blackman window
    // w(n) = 0.42 - 0.5 * cos(2*pi*n/(N-1)) + 0.08 * cos(4*pi*n/(N-1))
    const cal_real_t factor = (cal_real_t)CAL_2PI / (cal_real_t)(length - 1);
    
    for (uint32_t n = 0; n < length; n++) {
        cal_real_t angle = factor * (cal_real_t)n;
        cal_real_t cos1 = (cal_real_t)cos(angle);
        cal_real_t cos2 = (cal_real_t)cos((cal_real_t)2.0 * angle);
        window[n] = (cal_real_t)0.42 - (cal_real_t)0.5 * cos1 + (cal_real_t)0.08 * cos2;
    }
    
    return CAL_OK;
}

/**
 * @brief Apply window function to signal
 */
cal_error_t cal_window_apply(cal_real_t* signal, const cal_real_t* window, uint32_t length) {
    // Parameter validation
    if (signal == NULL || window == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (length == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Apply window function (element-wise multiplication)
    for (uint32_t i = 0; i < length; i++) {
        signal[i] *= window[i];
    }
    
    return CAL_OK;
}
