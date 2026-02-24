/**
 * @file cal_linear_interp.h
 * @brief Linear interpolation algorithms
 * 
 * This module provides 1D linear interpolation and 2D bilinear interpolation.
 * 
 * 1D Linear Interpolation:
 *   Given two data points (x0, y0) and (x1, y1), calculate interpolated y at x
 *   Formula: y = y0 + (y1 - y0) * (x - x0) / (x1 - x0)
 * 
 * 2D Bilinear Interpolation:
 *   Given four corner values, calculate interpolated value at any point in rectangle
 *   First perform two linear interpolations in x direction, then one in y direction
 */

#ifndef CAL_LINEAR_INTERP_H
#define CAL_LINEAR_INTERP_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 1D linear interpolation
 * 
 * Performs linear interpolation between two data points.
 * 
 * @param x0 x coordinate of first data point
 * @param y0 y value of first data point
 * @param x1 x coordinate of second data point
 * @param y1 y value of second data point
 * @param x x coordinate to interpolate at
 * @param y Output: interpolation result (must not be NULL)
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: y is NULL
 *         - CAL_ERROR_INVALID_PARAM: x0 == x1 (cannot interpolate)
 * 
 * @note When x is outside [x0, x1], the function performs extrapolation
 * @note When x == x0, returns y0; when x == x1, returns y1
 */
cal_error_t cal_linear_interp_1d(
    cal_real_t x0,
    cal_real_t y0,
    cal_real_t x1,
    cal_real_t y1,
    cal_real_t x,
    cal_real_t* y
);

/**
 * @brief 2D bilinear interpolation
 * 
 * Performs bilinear interpolation between four corner points of a rectangle.
 * 
 * Rectangle corner layout:
 *   (x0, y1) --- (x1, y1)
 *      |            |
 *      |    (x,y)   |
 *      |            |
 *   (x0, y0) --- (x1, y0)
 * 
 * @param x0 Left boundary x coordinate
 * @param x1 Right boundary x coordinate
 * @param y0 Bottom boundary y coordinate
 * @param y1 Top boundary y coordinate
 * @param q00 Value at bottom-left corner (x0, y0)
 * @param q10 Value at bottom-right corner (x1, y0)
 * @param q01 Value at top-left corner (x0, y1)
 * @param q11 Value at top-right corner (x1, y1)
 * @param x x coordinate to interpolate at
 * @param y y coordinate to interpolate at
 * @param result Output: interpolation result (must not be NULL)
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: result is NULL
 *         - CAL_ERROR_INVALID_PARAM: x0 == x1 or y0 == y1 (cannot interpolate)
 * 
 * @note When (x, y) is outside the rectangle, the function performs extrapolation
 * @note At corner points, returns the corresponding corner value
 */
cal_error_t cal_bilinear_interp_2d(
    cal_real_t x0,
    cal_real_t x1,
    cal_real_t y0,
    cal_real_t y1,
    cal_real_t q00,
    cal_real_t q10,
    cal_real_t q01,
    cal_real_t q11,
    cal_real_t x,
    cal_real_t y,
    cal_real_t* result
);

#ifdef __cplusplus
}
#endif

#endif // CAL_LINEAR_INTERP_H
