/**
 * @file cal_first_order_lpf.h
 * @brief First-order low-pass filter (RC filter) implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements a first-order low-pass filter using the discrete-time
 * approximation of an RC filter. The filter equation is:
 * 
 *   y[k] = α * x[k] + (1 - α) * y[k-1]
 * 
 * where α = Ts / (Ts + τ), Ts is the sampling period, and τ is the time constant.
 * The cutoff frequency is fc = 1 / (2π * τ).
 */

#ifndef CAL_FIRST_ORDER_LPF_H
#define CAL_FIRST_ORDER_LPF_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief First-order low-pass filter configuration
 */
typedef struct {
    cal_real_t cutoff_freq;  /**< Cutoff frequency in Hz */
    cal_real_t sample_freq;  /**< Sampling frequency in Hz */
} cal_first_order_lpf_config_t;

/**
 * @brief First-order low-pass filter state
 */
typedef struct {
    cal_real_t alpha;        /**< Filter coefficient α = Ts / (Ts + τ) */
    cal_real_t prev_output;  /**< Previous output y[k-1] */
    bool initialized;        /**< Initialization flag */
} cal_first_order_lpf_t;

/**
 * @brief Initialize first-order low-pass filter
 * 
 * @param lpf Pointer to filter instance
 * @param config Pointer to filter configuration
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_first_order_lpf_init(cal_first_order_lpf_t* lpf, 
                                      const cal_first_order_lpf_config_t* config);

/**
 * @brief Execute first-order low-pass filter
 * 
 * @param lpf Pointer to filter instance
 * @param input Input signal value
 * @param output Pointer to store filtered output
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_first_order_lpf_execute(cal_first_order_lpf_t* lpf, 
                                         cal_real_t input, 
                                         cal_real_t* output);

/**
 * @brief Reset first-order low-pass filter state
 * 
 * @param lpf Pointer to filter instance
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_first_order_lpf_reset(cal_first_order_lpf_t* lpf);

/**
 * @brief Set cutoff frequency of the filter
 * 
 * @param lpf Pointer to filter instance
 * @param cutoff_freq New cutoff frequency in Hz
 * @param sample_freq Sampling frequency in Hz
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_first_order_lpf_set_cutoff(cal_first_order_lpf_t* lpf,
                                            cal_real_t cutoff_freq,
                                            cal_real_t sample_freq);

#ifdef __cplusplus
}
#endif

#endif /* CAL_FIRST_ORDER_LPF_H */
