/**
 * @file cal_second_order_lpf.h
 * @brief Second-order low-pass filter implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements a second-order low-pass filter using the biquad
 * (bi-quadratic) filter structure. The filter provides better roll-off
 * characteristics compared to first-order filters.
 * 
 * Transfer function (continuous):
 *   H(s) = ωc² / (s² + 2ζωc·s + ωc²)
 * 
 * where ωc = 2π·fc is the cutoff angular frequency, and ζ is the damping ratio.
 * 
 * Discrete-time implementation using bilinear transform (Tustin method):
 *   y[k] = b0·x[k] + b1·x[k-1] + b2·x[k-2] - a1·y[k-1] - a2·y[k-2]
 */

#ifndef CAL_SECOND_ORDER_LPF_H
#define CAL_SECOND_ORDER_LPF_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Second-order low-pass filter configuration
 */
typedef struct {
    cal_real_t cutoff_freq;   /**< Cutoff frequency in Hz */
    cal_real_t sample_freq;   /**< Sampling frequency in Hz */
    cal_real_t damping_ratio; /**< Damping ratio ζ (typically 0.707 for Butterworth) */
} cal_second_order_lpf_config_t;

/**
 * @brief Second-order low-pass filter state
 */
typedef struct {
    /* Biquad filter coefficients */
    cal_real_t b0;  /**< Feedforward coefficient 0 */
    cal_real_t b1;  /**< Feedforward coefficient 1 */
    cal_real_t b2;  /**< Feedforward coefficient 2 */
    cal_real_t a1;  /**< Feedback coefficient 1 */
    cal_real_t a2;  /**< Feedback coefficient 2 */
    
    /* Filter state (history) */
    cal_real_t x1;  /**< Input history x[k-1] */
    cal_real_t x2;  /**< Input history x[k-2] */
    cal_real_t y1;  /**< Output history y[k-1] */
    cal_real_t y2;  /**< Output history y[k-2] */
    
    bool initialized;  /**< Initialization flag */
} cal_second_order_lpf_t;

/**
 * @brief Initialize second-order low-pass filter
 * 
 * Calculates the biquad filter coefficients using the bilinear transform.
 * 
 * @param lpf Pointer to filter instance
 * @param config Pointer to filter configuration
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_second_order_lpf_init(cal_second_order_lpf_t* lpf, 
                                       const cal_second_order_lpf_config_t* config);

/**
 * @brief Execute second-order low-pass filter
 * 
 * Applies the biquad filter equation:
 *   y[k] = b0·x[k] + b1·x[k-1] + b2·x[k-2] - a1·y[k-1] - a2·y[k-2]
 * 
 * @param lpf Pointer to filter instance
 * @param input Input signal value
 * @param output Pointer to store filtered output
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_second_order_lpf_execute(cal_second_order_lpf_t* lpf, 
                                          cal_real_t input, 
                                          cal_real_t* output);

/**
 * @brief Reset second-order low-pass filter state
 * 
 * Clears the filter history (x[k-1], x[k-2], y[k-1], y[k-2]) to zero.
 * 
 * @param lpf Pointer to filter instance
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_second_order_lpf_reset(cal_second_order_lpf_t* lpf);

/**
 * @brief Set cutoff frequency of the filter
 * 
 * Recalculates the biquad coefficients with the new cutoff frequency.
 * 
 * @param lpf Pointer to filter instance
 * @param cutoff_freq New cutoff frequency in Hz
 * @param sample_freq Sampling frequency in Hz
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_second_order_lpf_set_cutoff(cal_second_order_lpf_t* lpf,
                                             cal_real_t cutoff_freq,
                                             cal_real_t sample_freq);

/**
 * @brief Set damping ratio of the filter
 * 
 * Recalculates the biquad coefficients with the new damping ratio.
 * Common values:
 *   - ζ = 0.707 (1/√2): Butterworth response (maximally flat)
 *   - ζ = 1.0: Critically damped
 *   - ζ < 1.0: Underdamped (may have overshoot)
 *   - ζ > 1.0: Overdamped
 * 
 * @param lpf Pointer to filter instance
 * @param damping_ratio New damping ratio ζ
 * @param cutoff_freq Cutoff frequency in Hz
 * @param sample_freq Sampling frequency in Hz
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_second_order_lpf_set_damping(cal_second_order_lpf_t* lpf,
                                              cal_real_t damping_ratio,
                                              cal_real_t cutoff_freq,
                                              cal_real_t sample_freq);

#ifdef __cplusplus
}
#endif

#endif /* CAL_SECOND_ORDER_LPF_H */
