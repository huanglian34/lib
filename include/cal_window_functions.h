/**
 * @file cal_window_functions.h
 * @brief Window functions implementation
 * 
 * This module provides common window functions for signal processing and spectrum analysis.
 * Window functions are used to reduce spectral leakage and improve spectrum analysis quality.
 */

#ifndef CAL_WINDOW_FUNCTIONS_H
#define CAL_WINDOW_FUNCTIONS_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Hanning Window
 * 
 * The Hanning window is a commonly used window function with good frequency resolution
 * and sidelobe suppression characteristics.
 * 
 * Formula: w(n) = 0.5 * (1 - cos(2*pi*n/(N-1)))
 * 
 * @param[out] window Output window function values array
 * @param[in] length Window function length (number of samples)
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Input pointer is NULL
 *         - CAL_ERROR_INVALID_PARAM: Invalid length parameter (<= 0)
 */
cal_error_t cal_window_hanning(cal_real_t* window, uint32_t length);

/**
 * @brief Hamming Window
 * 
 * The Hamming window is an improved version of the Hanning window with better
 * sidelobe suppression characteristics.
 * 
 * Formula: w(n) = 0.54 - 0.46 * cos(2*pi*n/(N-1))
 * 
 * @param[out] window Output window function values array
 * @param[in] length Window function length (number of samples)
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Input pointer is NULL
 *         - CAL_ERROR_INVALID_PARAM: Invalid length parameter (<= 0)
 */
cal_error_t cal_window_hamming(cal_real_t* window, uint32_t length);

/**
 * @brief Blackman Window
 * 
 * The Blackman window has excellent sidelobe suppression characteristics,
 * but has a wider main lobe.
 * 
 * Formula: w(n) = 0.42 - 0.5 * cos(2*pi*n/(N-1)) + 0.08 * cos(4*pi*n/(N-1))
 * 
 * @param[out] window Output window function values array
 * @param[in] length Window function length (number of samples)
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Input pointer is NULL
 *         - CAL_ERROR_INVALID_PARAM: Invalid length parameter (<= 0)
 */
cal_error_t cal_window_blackman(cal_real_t* window, uint32_t length);

/**
 * @brief Apply window function to signal
 * 
 * Apply window function to input signal (in-place operation).
 * 
 * @param[in,out] signal Input/output signal array (in-place operation)
 * @param[in] window Window function values array
 * @param[in] length Signal and window function length
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Input pointer is NULL
 *         - CAL_ERROR_INVALID_PARAM: Invalid length parameter (<= 0)
 */
cal_error_t cal_window_apply(cal_real_t* signal, const cal_real_t* window, uint32_t length);

#ifdef __cplusplus
}
#endif

#endif /* CAL_WINDOW_FUNCTIONS_H */
