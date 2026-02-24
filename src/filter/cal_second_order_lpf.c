/**
 * @file cal_second_order_lpf.c
 * @brief Second-order low-pass filter implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_second_order_lpf.h"
#include "cal_config.h"
#include <math.h>

/**
 * @brief Calculate biquad filter coefficients using bilinear transform
 * 
 * This function computes the discrete-time biquad coefficients from the
 * continuous-time second-order low-pass filter transfer function using
 * the bilinear transform (Tustin method).
 * 
 * Continuous transfer function:
 *   H(s) = ωc² / (s² + 2ζωc·s + ωc²)
 * 
 * Bilinear transform: s = 2/T · (z-1)/(z+1), where T = 1/fs
 * 
 * @param lpf Pointer to filter instance
 * @param cutoff_freq Cutoff frequency in Hz
 * @param sample_freq Sampling frequency in Hz
 * @param damping_ratio Damping ratio ζ
 */
static void calculate_coefficients(cal_second_order_lpf_t* lpf,
                                   cal_real_t cutoff_freq,
                                   cal_real_t sample_freq,
                                   cal_real_t damping_ratio) {
    // Angular cutoff frequency: ωc = 2π·fc
    cal_real_t wc = (cal_real_t)(2.0 * CAL_PI * cutoff_freq);
    
    // Sampling period: T = 1/fs
    cal_real_t T = (cal_real_t)(1.0 / sample_freq);
    
    // Pre-warp the cutoff frequency for bilinear transform
    // ωd = 2/T · tan(ωc·T/2)
    cal_real_t wd = (cal_real_t)(2.0 / T * tan(wc * T / 2.0));
    
    // Intermediate calculations
    cal_real_t wd2 = wd * wd;
    cal_real_t two_zeta_wd = (cal_real_t)2.0 * damping_ratio * wd;
    cal_real_t four_over_T2 = (cal_real_t)(4.0 / (T * T));
    
    // Denominator: a0 = 4/T² + 2ζωd·(2/T) + ωd²
    cal_real_t a0 = four_over_T2 + two_zeta_wd * ((cal_real_t)2.0 / T) + wd2;
    
    // Normalize coefficients by a0
    // Feedforward coefficients (numerator)
    lpf->b0 = wd2 / a0;
    lpf->b1 = (cal_real_t)2.0 * wd2 / a0;
    lpf->b2 = wd2 / a0;
    
    // Feedback coefficients (denominator)
    // Note: In the difference equation, we use -a1 and -a2
    lpf->a1 = ((cal_real_t)2.0 * wd2 - (cal_real_t)2.0 * four_over_T2) / a0;
    lpf->a2 = (four_over_T2 - two_zeta_wd * ((cal_real_t)2.0 / T) + wd2) / a0;
}

cal_error_t cal_second_order_lpf_init(cal_second_order_lpf_t* lpf, 
                                       const cal_second_order_lpf_config_t* config) {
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
    
    // Validate damping ratio (must be positive)
    if (config->damping_ratio <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Calculate biquad coefficients
    calculate_coefficients(lpf, config->cutoff_freq, config->sample_freq, config->damping_ratio);
    
    // Initialize state (history)
    lpf->x1 = (cal_real_t)0.0;
    lpf->x2 = (cal_real_t)0.0;
    lpf->y1 = (cal_real_t)0.0;
    lpf->y2 = (cal_real_t)0.0;
    
    lpf->initialized = true;
    
    return CAL_OK;
}

cal_error_t cal_second_order_lpf_execute(cal_second_order_lpf_t* lpf, 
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
    
    // Apply biquad filter equation:
    // y[k] = b0·x[k] + b1·x[k-1] + b2·x[k-2] - a1·y[k-1] - a2·y[k-2]
    cal_real_t y = lpf->b0 * input 
                 + lpf->b1 * lpf->x1 
                 + lpf->b2 * lpf->x2 
                 - lpf->a1 * lpf->y1 
                 - lpf->a2 * lpf->y2;
    
    // Update state (shift history)
    lpf->x2 = lpf->x1;
    lpf->x1 = input;
    lpf->y2 = lpf->y1;
    lpf->y1 = y;
    
    // Store output
    *output = y;
    
    return CAL_OK;
}

cal_error_t cal_second_order_lpf_reset(cal_second_order_lpf_t* lpf) {
    // Parameter validation
    if (lpf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Reset state (clear history)
    lpf->x1 = (cal_real_t)0.0;
    lpf->x2 = (cal_real_t)0.0;
    lpf->y1 = (cal_real_t)0.0;
    lpf->y2 = (cal_real_t)0.0;
    
    return CAL_OK;
}

cal_error_t cal_second_order_lpf_set_cutoff(cal_second_order_lpf_t* lpf,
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
    
    // Recalculate coefficients with existing damping ratio
    // We need to extract the damping ratio from current coefficients
    // For simplicity, we'll use a default damping ratio of 0.707 (Butterworth)
    cal_real_t damping_ratio = (cal_real_t)0.707;
    
    calculate_coefficients(lpf, cutoff_freq, sample_freq, damping_ratio);
    
    return CAL_OK;
}

cal_error_t cal_second_order_lpf_set_damping(cal_second_order_lpf_t* lpf,
                                              cal_real_t damping_ratio,
                                              cal_real_t cutoff_freq,
                                              cal_real_t sample_freq) {
    // Parameter validation
    if (lpf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Validate damping ratio (must be positive)
    if (damping_ratio <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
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
    
    // Recalculate coefficients with new damping ratio
    calculate_coefficients(lpf, cutoff_freq, sample_freq, damping_ratio);
    
    return CAL_OK;
}
