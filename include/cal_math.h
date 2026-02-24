/**
 * @file cal_math.h
 * @brief Mathematical function interfaces for Control Algorithms Library
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_MATH_H
#define CAL_MATH_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========== Basic Math Functions ========== */

/**
 * @brief Saturate value within limits
 * @param value Input value
 * @param min Minimum limit
 * @param max Maximum limit
 * @return Saturated value
 */
cal_real_t cal_saturate(cal_real_t value, cal_real_t min, cal_real_t max);

/**
 * @brief Limit value within bounds
 * @param value Input value
 * @param limit Absolute limit
 * @return Limited value in range [-limit, +limit]
 */
cal_real_t cal_limit(cal_real_t value, cal_real_t limit);

/**
 * @brief Sign function
 * @param value Input value
 * @return 1.0 if value >= 0, -1.0 if value < 0
 */
cal_real_t cal_sign(cal_real_t value);

/**
 * @brief Absolute value
 * @param value Input value
 * @return Absolute value
 */
cal_real_t cal_abs(cal_real_t value);

/**
 * @brief Floating-point absolute value (alias for cal_abs)
 * @param value Input value
 * @return Absolute value
 */
cal_real_t cal_fabs(cal_real_t value);

/**
 * @brief Maximum of two values
 * @param a First value
 * @param b Second value
 * @return Maximum value
 */
cal_real_t cal_max(cal_real_t a, cal_real_t b);

/**
 * @brief Minimum of two values
 * @param a First value
 * @param b Second value
 * @return Minimum value
 */
cal_real_t cal_min(cal_real_t a, cal_real_t b);

/**
 * @brief Safe division with zero protection
 * @param numerator Numerator
 * @param denominator Denominator
 * @return Division result, or CAL_REAL_MAX if denominator is near zero
 */
cal_real_t cal_safe_divide(cal_real_t numerator, cal_real_t denominator);

/* ========== Trigonometric Functions ========== */

/**
 * @brief Sine function
 * @param x Angle in radians
 * @return Sine of x
 */
cal_real_t cal_sin(cal_real_t x);

/**
 * @brief Cosine function
 * @param x Angle in radians
 * @return Cosine of x
 */
cal_real_t cal_cos(cal_real_t x);

/**
 * @brief Tangent function
 * @param x Angle in radians
 * @return Tangent of x
 */
cal_real_t cal_tan(cal_real_t x);

/**
 * @brief Two-argument arctangent function
 * @param y Y coordinate
 * @param x X coordinate
 * @return Angle in radians in range [-π, π]
 */
cal_real_t cal_atan2(cal_real_t y, cal_real_t x);

/* ========== Square Root Functions ========== */

/**
 * @brief Square root function
 * @param x Input value (must be non-negative)
 * @return Square root of x, or 0 if x < 0
 */
cal_real_t cal_sqrt(cal_real_t x);

/**
 * @brief Inverse square root function (1/sqrt(x))
 * @param x Input value (must be positive)
 * @return Inverse square root of x, or CAL_REAL_MAX if x <= 0
 */
cal_real_t cal_isqrt(cal_real_t x);

#ifdef __cplusplus
}
#endif

#endif /* CAL_MATH_H */
