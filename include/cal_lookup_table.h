/**
 * @file cal_lookup_table.h
 * @brief Lookup table based trigonometric functions
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module provides fast trigonometric function implementations using
 * lookup tables with linear interpolation for improved accuracy.
 */

#ifndef CAL_LOOKUP_TABLE_H
#define CAL_LOOKUP_TABLE_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the sine lookup table
 * 
 * This function must be called once before using lookup table functions.
 * It generates a sine lookup table with CAL_SIN_TABLE_SIZE entries
 * covering the range [0, 2π].
 * 
 * @return CAL_OK on success
 */
cal_error_t cal_lookup_table_init(void);

/**
 * @brief Fast sine function using lookup table with linear interpolation
 * 
 * @param x Angle in radians
 * @return Sine of x
 * 
 * @note This function uses linear interpolation between table entries
 *       for improved accuracy compared to nearest-neighbor lookup.
 */
cal_real_t cal_sin_lut(cal_real_t x);

/**
 * @brief Fast cosine function using lookup table with linear interpolation
 * 
 * @param x Angle in radians
 * @return Cosine of x
 * 
 * @note Implemented as cal_sin_lut(x + π/2)
 */
cal_real_t cal_cos_lut(cal_real_t x);

/**
 * @brief Fast sine and cosine computation using lookup table
 * 
 * This function computes both sine and cosine simultaneously, which is
 * more efficient than calling cal_sin_lut and cal_cos_lut separately.
 * 
 * @param x Angle in radians
 * @param sin_x Pointer to store sine result
 * @param cos_x Pointer to store cosine result
 * @return CAL_OK on success, CAL_ERROR_NULL_POINTER if pointers are NULL
 */
cal_error_t cal_sincos_lut(cal_real_t x, cal_real_t* sin_x, cal_real_t* cos_x);

#ifdef __cplusplus
}
#endif

#endif /* CAL_LOOKUP_TABLE_H */
