/**
 * @file cal_math.c
 * @brief Basic mathematical functions implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_math.h"
#include <math.h>

cal_real_t cal_saturate(cal_real_t value, cal_real_t min, cal_real_t max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

cal_real_t cal_limit(cal_real_t value, cal_real_t limit) {
    return cal_saturate(value, -limit, limit);
}

cal_real_t cal_sign(cal_real_t value) {
    return (value >= (cal_real_t)0.0) ? (cal_real_t)1.0 : (cal_real_t)-1.0;
}

cal_real_t cal_abs(cal_real_t value) {
#ifdef CAL_USE_DOUBLE_PRECISION
    return fabs(value);
#else
    return (cal_real_t)fabsf(value);
#endif
}

cal_real_t cal_fabs(cal_real_t value) {
    return cal_abs(value);
}

cal_real_t cal_max(cal_real_t a, cal_real_t b) {
    return (a > b) ? a : b;
}

cal_real_t cal_min(cal_real_t a, cal_real_t b) {
    return (a < b) ? a : b;
}

cal_real_t cal_safe_divide(cal_real_t numerator, cal_real_t denominator) {
    if (cal_abs(denominator) < CAL_EPSILON) {
        return (denominator >= 0) ? CAL_REAL_MAX : -CAL_REAL_MAX;
    }
    return numerator / denominator;
}

/* ========== Trigonometric Functions ========== */

cal_real_t cal_sin(cal_real_t x) {
#ifdef CAL_USE_DOUBLE_PRECISION
    return sin(x);
#else
    return sinf(x);
#endif
}

cal_real_t cal_cos(cal_real_t x) {
#ifdef CAL_USE_DOUBLE_PRECISION
    return cos(x);
#else
    return cosf(x);
#endif
}

cal_real_t cal_tan(cal_real_t x) {
#ifdef CAL_USE_DOUBLE_PRECISION
    return tan(x);
#else
    return tanf(x);
#endif
}

cal_real_t cal_atan2(cal_real_t y, cal_real_t x) {
#ifdef CAL_USE_DOUBLE_PRECISION
    return atan2(y, x);
#else
    return atan2f(y, x);
#endif
}

/* ========== Square Root Functions ========== */

cal_real_t cal_sqrt(cal_real_t x) {
    if (x < (cal_real_t)0.0) {
        return (cal_real_t)0.0;  // Return 0 for negative input
    }
#ifdef CAL_USE_DOUBLE_PRECISION
    return sqrt(x);
#else
    return sqrtf(x);
#endif
}

cal_real_t cal_isqrt(cal_real_t x) {
    if (x <= CAL_EPSILON) {
        return CAL_REAL_MAX;  // Return max value for zero or negative input
    }
#ifdef CAL_USE_DOUBLE_PRECISION
    return 1.0 / sqrt(x);
#else
    return 1.0f / sqrtf(x);
#endif
}
