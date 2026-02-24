/**
 * @file cal_iir.h
 * @brief Generic IIR (Infinite Impulse Response) filter implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements a generic IIR filter framework that can be configured
 * with arbitrary coefficients. IIR filters have both feedforward (numerator)
 * and feedback (denominator) coefficients, providing efficient implementation
 * of recursive filters.
 * 
 * The filter implements the difference equation:
 *   y[n] = (b0*x[n] + b1*x[n-1] + ... + bM*x[n-M]) - (a1*y[n-1] + ... + aN*y[n-N])
 * 
 * where:
 *   - b[i] are the feedforward (numerator) coefficients (M+1 coefficients)
 *   - a[i] are the feedback (denominator) coefficients (N coefficients, a0=1 assumed)
 *   - x[n] is the input signal
 *   - y[n] is the output signal
 * 
 * The filter maintains history buffers for both input and output samples.
 * 
 * Common IIR filter types that can be implemented:
 *   - Butterworth filters
 *   - Chebyshev filters
 *   - Elliptic filters
 *   - Bessel filters
 *   - Custom recursive filters
 */

#ifndef CAL_IIR_H
#define CAL_IIR_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Maximum supported filter order */
#define CAL_IIR_MAX_ORDER 16

/**
 * @brief IIR filter configuration
 */
typedef struct {
    const cal_real_t* b_coeffs;  /**< Feedforward coefficients (numerator), size: num_b */
    const cal_real_t* a_coeffs;  /**< Feedback coefficients (denominator), size: num_a, a0=1 assumed */
    uint32_t num_b;              /**< Number of feedforward coefficients (M+1) */
    uint32_t num_a;              /**< Number of feedback coefficients (N, excluding a0) */
} cal_iir_config_t;

/**
 * @brief IIR filter state
 */
typedef struct {
    cal_real_t b_coeffs[CAL_IIR_MAX_ORDER + 1];  /**< Feedforward coefficients */
    cal_real_t a_coeffs[CAL_IIR_MAX_ORDER];      /**< Feedback coefficients */
    cal_real_t x_buffer[CAL_IIR_MAX_ORDER + 1];  /**< Input history buffer */
    cal_real_t y_buffer[CAL_IIR_MAX_ORDER];      /**< Output history buffer */
    uint32_t num_b;                              /**< Number of feedforward coefficients */
    uint32_t num_a;                              /**< Number of feedback coefficients */
    uint32_t x_index;                            /**< Current index in input buffer */
    uint32_t y_index;                            /**< Current index in output buffer */
    bool initialized;                            /**< Initialization flag */
} cal_iir_t;

/**
 * @brief Initialize IIR filter
 * 
 * Configures the filter with the specified coefficients and initializes
 * the history buffers to zero.
 * 
 * @param filter Pointer to filter instance
 * @param config Pointer to filter configuration
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_iir_init(cal_iir_t* filter, const cal_iir_config_t* config);

/**
 * @brief Execute IIR filter
 * 
 * Applies the IIR filter to a single input sample and produces one output sample.
 * 
 * @param filter Pointer to filter instance
 * @param input Input signal value
 * @param output Pointer to store filtered output
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_iir_execute(cal_iir_t* filter, cal_real_t input, cal_real_t* output);

/**
 * @brief Reset IIR filter state
 * 
 * Clears all history buffers (input and output) to zero.
 * 
 * @param filter Pointer to filter instance
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_iir_reset(cal_iir_t* filter);

/**
 * @brief Set IIR filter coefficients
 * 
 * Updates the filter coefficients without clearing the history buffers.
 * Use with caution as this may cause transients.
 * 
 * @param filter Pointer to filter instance
 * @param config Pointer to new filter configuration
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_iir_set_coefficients(cal_iir_t* filter, const cal_iir_config_t* config);

#ifdef __cplusplus
}
#endif

#endif /* CAL_IIR_H */
