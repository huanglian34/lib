/**
 * @file cal_fir.h
 * @brief Generic FIR (Finite Impulse Response) filter implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements a generic FIR filter framework that can be configured
 * with arbitrary coefficients. FIR filters have only feedforward coefficients,
 * making them inherently stable and providing linear phase response when
 * coefficients are symmetric.
 * 
 * The filter implements the convolution equation:
 *   y[n] = h[0]*x[n] + h[1]*x[n-1] + h[2]*x[n-2] + ... + h[M]*x[n-M]
 * 
 * where:
 *   - h[i] are the filter coefficients (impulse response), M+1 coefficients
 *   - x[n] is the input signal
 *   - y[n] is the output signal
 *   - M is the filter order
 * 
 * The filter maintains a circular buffer for input samples.
 * 
 * Common FIR filter types that can be implemented:
 *   - Low-pass filters
 *   - High-pass filters
 *   - Band-pass filters
 *   - Band-stop filters
 *   - Differentiators
 *   - Hilbert transformers
 *   - Custom linear-phase filters
 * 
 * FIR filter design methods:
 *   - Window method (Hamming, Hanning, Blackman, etc.)
 *   - Frequency sampling method
 *   - Parks-McClellan (optimal equiripple)
 */

#ifndef CAL_FIR_H
#define CAL_FIR_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Maximum supported filter order (number of taps - 1) */
#define CAL_FIR_MAX_ORDER 128

/** Maximum number of filter taps (coefficients) */
#define CAL_FIR_MAX_TAPS (CAL_FIR_MAX_ORDER + 1)

/**
 * @brief FIR filter configuration
 */
typedef struct {
    const cal_real_t* coeffs;  /**< Filter coefficients (impulse response), size: num_taps */
    uint32_t num_taps;         /**< Number of filter taps (M+1) */
} cal_fir_config_t;

/**
 * @brief FIR filter state
 */
typedef struct {
    cal_real_t coeffs[CAL_FIR_MAX_TAPS];   /**< Filter coefficients */
    cal_real_t buffer[CAL_FIR_MAX_TAPS];   /**< Circular input buffer */
    uint32_t num_taps;                     /**< Number of filter taps */
    uint32_t index;                        /**< Current index in circular buffer */
    bool initialized;                      /**< Initialization flag */
} cal_fir_t;

/**
 * @brief Initialize FIR filter
 * 
 * Configures the filter with the specified coefficients and initializes
 * the input buffer to zero.
 * 
 * @param filter Pointer to filter instance
 * @param config Pointer to filter configuration
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_fir_init(cal_fir_t* filter, const cal_fir_config_t* config);

/**
 * @brief Execute FIR filter
 * 
 * Applies the FIR filter to a single input sample and produces one output sample.
 * This implements the convolution sum.
 * 
 * @param filter Pointer to filter instance
 * @param input Input signal value
 * @param output Pointer to store filtered output
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_fir_execute(cal_fir_t* filter, cal_real_t input, cal_real_t* output);

/**
 * @brief Reset FIR filter state
 * 
 * Clears the input buffer to zero.
 * 
 * @param filter Pointer to filter instance
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_fir_reset(cal_fir_t* filter);

/**
 * @brief Set FIR filter coefficients
 * 
 * Updates the filter coefficients without clearing the input buffer.
 * Use with caution as this may cause transients.
 * 
 * @param filter Pointer to filter instance
 * @param config Pointer to new filter configuration
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_fir_set_coefficients(cal_fir_t* filter, const cal_fir_config_t* config);

#ifdef __cplusplus
}
#endif

#endif /* CAL_FIR_H */
