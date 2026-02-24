/**
 * @file cal_linear_interp.c
 * @brief Linear interpolation algorithms implementation
 */

#include "cal_linear_interp.h"
#include "cal_math.h"
#include <math.h>

/**
 * @brief 1D linear interpolation implementation
 */
cal_error_t cal_linear_interp_1d(
    cal_real_t x0,
    cal_real_t y0,
    cal_real_t x1,
    cal_real_t y1,
    cal_real_t x,
    cal_real_t* y
)
{
    // Parameter validation
    if (y == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }

    // Check if x0 and x1 are the same (using small tolerance)
    const cal_real_t epsilon = (cal_real_t)1e-10;
    cal_real_t dx = x1 - x0;
    if (fabs(dx) < epsilon) {
        return CAL_ERROR_INVALID_PARAM;
    }

    // Calculate interpolation
    // y = y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    cal_real_t t = (x - x0) / dx;
    *y = y0 + (y1 - y0) * t;

    return CAL_OK;
}

/**
 * @brief 2D bilinear interpolation implementation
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
)
{
    // Parameter validation
    if (result == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }

    // Check if x and y ranges are valid
    const cal_real_t epsilon = (cal_real_t)1e-10;
    cal_real_t dx = x1 - x0;
    cal_real_t dy = y1 - y0;
    
    if (fabs(dx) < epsilon) {
        return CAL_ERROR_INVALID_PARAM;
    }
    if (fabs(dy) < epsilon) {
        return CAL_ERROR_INVALID_PARAM;
    }

    // Calculate normalized coordinates
    cal_real_t tx = (x - x0) / dx;
    cal_real_t ty = (y - y0) / dy;

    // Bilinear interpolation formula:
    // First interpolate twice in x direction
    // r0 = q00 * (1 - tx) + q10 * tx  (at y = y0)
    // r1 = q01 * (1 - tx) + q11 * tx  (at y = y1)
    // Then interpolate once in y direction
    // result = r0 * (1 - ty) + r1 * ty

    cal_real_t one = (cal_real_t)1.0;
    cal_real_t r0 = q00 * (one - tx) + q10 * tx;
    cal_real_t r1 = q01 * (one - tx) + q11 * tx;
    *result = r0 * (one - ty) + r1 * ty;

    return CAL_OK;
}
