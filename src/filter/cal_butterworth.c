/**
 * @file cal_butterworth.c
 * @brief Butterworth filter implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_butterworth.h"
#include "cal_config.h"
#include <math.h>

/**
 * @brief Calculate pole angles for Butterworth filter
 * 
 * Butterworth poles are equally spaced on a unit circle in the s-plane.
 * For an nth-order filter, poles are at angles:
 *   θ_k = π/2 + (2k+1)π/(2n), for k = 0, 1, ..., n-1
 * 
 * @param order Filter order
 * @param pole_index Pole index (0 to order-1)
 * @return Pole angle in radians
 */
static cal_real_t get_pole_angle(uint32_t order, uint32_t pole_index) {
    return (cal_real_t)(CAL_PI / 2.0 + (2.0 * pole_index + 1.0) * CAL_PI / (2.0 * order));
}

/**
 * @brief Calculate biquad coefficients for a second-order section
 * 
 * This function computes the discrete-time biquad coefficients from the
 * continuous-time pole pair using the bilinear transform.
 * 
 * For a pole pair at s = σ ± jω, the continuous transfer function is:
 *   H(s) = ωc² / (s² - 2σ·s + σ² + ω²)
 * 
 * @param biquad Pointer to biquad section
 * @param pole_angle Pole angle in radians
 * @param cutoff_freq Cutoff frequency in Hz
 * @param sample_freq Sampling frequency in Hz
 */
static void calculate_biquad_coefficients(cal_butterworth_biquad_t* biquad,
                                          cal_real_t pole_angle,
                                          cal_real_t cutoff_freq,
                                          cal_real_t sample_freq) {
    // Angular cutoff frequency: ωc = 2π·fc
    cal_real_t wc = (cal_real_t)(2.0 * CAL_PI * cutoff_freq);
    
    // Sampling period: T = 1/fs
    cal_real_t T = (cal_real_t)(1.0 / sample_freq);
    
    // Pre-warp the cutoff frequency for bilinear transform
    cal_real_t wd = (cal_real_t)(2.0 / T * tan(wc * T / 2.0));
    
    // Pole location in s-plane (normalized to unit circle, then scaled by wd)
    cal_real_t sigma = wd * (cal_real_t)cos(pole_angle);  // Real part
    cal_real_t omega = wd * (cal_real_t)sin(pole_angle);  // Imaginary part
    
    // Continuous-time coefficients: s² + 2ζωn·s + ωn²
    // For Butterworth: ωn = wd, 2ζωn = -2σ
    cal_real_t c1 = (cal_real_t)(-2.0) * sigma;  // Coefficient of s
    cal_real_t c0 = sigma * sigma + omega * omega;  // Constant term
    
    // Bilinear transform: s = 2/T · (z-1)/(z+1)
    cal_real_t two_over_T = (cal_real_t)(2.0 / T);
    cal_real_t four_over_T2 = (cal_real_t)(4.0 / (T * T));
    
    // Denominator: a0 = 4/T² + c1·(2/T) + c0
    cal_real_t a0 = four_over_T2 + c1 * two_over_T + c0;
    
    // Normalize coefficients by a0
    // Feedforward coefficients (numerator: c0 for low-pass)
    biquad->b0 = c0 / a0;
    biquad->b1 = (cal_real_t)2.0 * c0 / a0;
    biquad->b2 = c0 / a0;
    
    // Feedback coefficients (denominator)
    biquad->a1 = ((cal_real_t)2.0 * c0 - (cal_real_t)2.0 * four_over_T2) / a0;
    biquad->a2 = (four_over_T2 - c1 * two_over_T + c0) / a0;
    
    // Initialize state
    biquad->x1 = (cal_real_t)0.0;
    biquad->x2 = (cal_real_t)0.0;
    biquad->y1 = (cal_real_t)0.0;
    biquad->y2 = (cal_real_t)0.0;
}

/**
 * @brief Calculate first-order section coefficients
 * 
 * For odd-order filters, there is one real pole at s = -ωc.
 * The first-order transfer function is:
 *   H(s) = ωc / (s + ωc)
 * 
 * @param biquad Pointer to biquad section (used as first-order)
 * @param cutoff_freq Cutoff frequency in Hz
 * @param sample_freq Sampling frequency in Hz
 */
static void calculate_first_order_coefficients(cal_butterworth_biquad_t* biquad,
                                               cal_real_t cutoff_freq,
                                               cal_real_t sample_freq) {
    // Angular cutoff frequency: ωc = 2π·fc
    cal_real_t wc = (cal_real_t)(2.0 * CAL_PI * cutoff_freq);
    
    // Sampling period: T = 1/fs
    cal_real_t T = (cal_real_t)(1.0 / sample_freq);
    
    // Pre-warp the cutoff frequency
    cal_real_t wd = (cal_real_t)(2.0 / T * tan(wc * T / 2.0));
    
    // Bilinear transform for first-order: H(z) = (wd·T/2) · (1+z^-1) / (1 + (wd·T/2-1)·z^-1)
    cal_real_t alpha = wd * T / (cal_real_t)2.0;
    cal_real_t a0 = (cal_real_t)1.0 + alpha;
    
    // Coefficients
    biquad->b0 = alpha / a0;
    biquad->b1 = alpha / a0;
    biquad->b2 = (cal_real_t)0.0;  // No z^-2 term
    
    biquad->a1 = (alpha - (cal_real_t)1.0) / a0;
    biquad->a2 = (cal_real_t)0.0;  // No z^-2 term
    
    // Initialize state
    biquad->x1 = (cal_real_t)0.0;
    biquad->x2 = (cal_real_t)0.0;
    biquad->y1 = (cal_real_t)0.0;
    biquad->y2 = (cal_real_t)0.0;
}

/**
 * @brief Design Butterworth filter sections
 * 
 * Decomposes the filter into cascaded biquad sections.
 * 
 * @param filter Pointer to filter instance
 * @param cutoff_freq Cutoff frequency in Hz
 * @param sample_freq Sampling frequency in Hz
 */
static void design_filter(cal_butterworth_t* filter,
                         cal_real_t cutoff_freq,
                         cal_real_t sample_freq) {
    uint32_t order = filter->order;
    
    // Calculate number of second-order sections
    filter->num_sections = (order + 1) / 2;
    
    // For odd-order filters, the first section is first-order
    if (order % 2 == 1) {
        calculate_first_order_coefficients(&filter->sections[0], cutoff_freq, sample_freq);
        
        // Calculate remaining second-order sections
        for (uint32_t i = 1; i < filter->num_sections; i++) {
            uint32_t pole_index = 2 * i - 1;  // Pole pair index
            cal_real_t pole_angle = get_pole_angle(order, pole_index);
            calculate_biquad_coefficients(&filter->sections[i], pole_angle, cutoff_freq, sample_freq);
        }
    } else {
        // All sections are second-order
        for (uint32_t i = 0; i < filter->num_sections; i++) {
            uint32_t pole_index = 2 * i;  // Pole pair index
            cal_real_t pole_angle = get_pole_angle(order, pole_index);
            calculate_biquad_coefficients(&filter->sections[i], pole_angle, cutoff_freq, sample_freq);
        }
    }
}

cal_error_t cal_butterworth_init(cal_butterworth_t* filter, 
                                  const cal_butterworth_config_t* config) {
    // Parameter validation
    if (filter == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Validate filter order
    if (config->order < 1 || config->order > CAL_BUTTERWORTH_MAX_ORDER) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // Validate cutoff frequency (must be positive)
    if (config->cutoff_freq <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Validate sampling frequency (must be positive)
    if (config->sample_freq <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Validate Nyquist criterion
    if (config->cutoff_freq >= config->sample_freq / (cal_real_t)2.0) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // Store filter order
    filter->order = config->order;
    
    // Design filter (calculate all biquad coefficients)
    design_filter(filter, config->cutoff_freq, config->sample_freq);
    
    filter->initialized = true;
    
    return CAL_OK;
}

cal_error_t cal_butterworth_execute(cal_butterworth_t* filter, 
                                     cal_real_t input, 
                                     cal_real_t* output) {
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
    
    // Cascade the input through all biquad sections
    cal_real_t signal = input;
    
    for (uint32_t i = 0; i < filter->num_sections; i++) {
        cal_butterworth_biquad_t* biquad = &filter->sections[i];
        
        // Apply biquad equation:
        // y[k] = b0·x[k] + b1·x[k-1] + b2·x[k-2] - a1·y[k-1] - a2·y[k-2]
        cal_real_t y = biquad->b0 * signal 
                     + biquad->b1 * biquad->x1 
                     + biquad->b2 * biquad->x2 
                     - biquad->a1 * biquad->y1 
                     - biquad->a2 * biquad->y2;
        
        // Update state (shift history)
        biquad->x2 = biquad->x1;
        biquad->x1 = signal;
        biquad->y2 = biquad->y1;
        biquad->y1 = y;
        
        // Output of this section becomes input to next section
        signal = y;
    }
    
    // Final output
    *output = signal;
    
    return CAL_OK;
}

cal_error_t cal_butterworth_reset(cal_butterworth_t* filter) {
    // Parameter validation
    if (filter == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Reset state in all biquad sections
    for (uint32_t i = 0; i < filter->num_sections; i++) {
        filter->sections[i].x1 = (cal_real_t)0.0;
        filter->sections[i].x2 = (cal_real_t)0.0;
        filter->sections[i].y1 = (cal_real_t)0.0;
        filter->sections[i].y2 = (cal_real_t)0.0;
    }
    
    return CAL_OK;
}

cal_error_t cal_butterworth_set_cutoff(cal_butterworth_t* filter,
                                        cal_real_t cutoff_freq,
                                        cal_real_t sample_freq) {
    // Parameter validation
    if (filter == NULL) {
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
    
    // Redesign filter with new cutoff frequency
    design_filter(filter, cutoff_freq, sample_freq);
    
    return CAL_OK;
}
