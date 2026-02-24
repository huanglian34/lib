/**
 * @file cal_cordic.h
 * @brief CORDIC algorithm implementation for trigonometric calculations
 * @author Control Algorithms Library
 * @date 2024
 * 
 * CORDIC (COordinate Rotation DIgital Computer) is an efficient algorithm
 * for computing trigonometric functions using only shifts and additions.
 * 
 * Two modes are supported:
 * - Rotation mode: Rotate vector (x,y) by angle z
 * - Vectoring mode: Calculate magnitude and angle of vector (x,y)
 */

#ifndef CAL_CORDIC_H
#define CAL_CORDIC_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/* CORDIC configuration */
#define CAL_CORDIC_ITERATIONS 16  /**< Number of CORDIC iterations (affects precision) */

/**
 * @brief CORDIC operation mode
 */
typedef enum {
    CAL_CORDIC_MODE_ROTATION,  /**< Rotation mode: rotate vector by angle */
    CAL_CORDIC_MODE_VECTORING  /**< Vectoring mode: calculate magnitude and angle */
} cal_cordic_mode_t;

/**
 * @brief CORDIC rotation mode
 * 
 * Rotates vector (x, y) by angle z.
 * 
 * Output:
 * - x_out = K * (x * cos(z) - y * sin(z))
 * - y_out = K * (x * sin(z) + y * cos(z))
 * - z_out ~= 0
 * 
 * where K ~= 1.646760258 is the CORDIC gain factor
 * 
 * @param x Initial x coordinate
 * @param y Initial y coordinate
 * @param z Rotation angle in radians
 * @param x_out Pointer to output x coordinate
 * @param y_out Pointer to output y coordinate
 * @param z_out Pointer to residual angle (should be near zero)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_cordic_rotation(cal_real_t x, cal_real_t y, cal_real_t z,
                                cal_real_t* x_out, cal_real_t* y_out, cal_real_t* z_out);

/**
 * @brief CORDIC vectoring mode
 * 
 * Calculates magnitude and angle of vector (x, y).
 * 
 * Output:
 * - x_out = K * sqrt(x^2 + y^2)
 * - y_out ~= 0
 * - z_out = atan2(y, x)
 * 
 * where K ~= 1.646760258 is the CORDIC gain factor
 * 
 * @param x Initial x coordinate
 * @param y Initial y coordinate
 * @param z Initial angle (typically 0)
 * @param x_out Pointer to output magnitude (scaled by K)
 * @param y_out Pointer to residual y (should be near zero)
 * @param z_out Pointer to calculated angle in radians
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_cordic_vectoring(cal_real_t x, cal_real_t y, cal_real_t z,
                                 cal_real_t* x_out, cal_real_t* y_out, cal_real_t* z_out);

/**
 * @brief Calculate sine and cosine using CORDIC
 * 
 * More efficient than calling cal_sin and cal_cos separately.
 * 
 * @param angle Angle in radians
 * @param sin_out Pointer to output sine value
 * @param cos_out Pointer to output cosine value
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_cordic_sincos(cal_real_t angle, cal_real_t* sin_out, cal_real_t* cos_out);

/**
 * @brief Calculate atan2 using CORDIC
 * 
 * @param y Y coordinate
 * @param x X coordinate
 * @param angle_out Pointer to output angle in radians
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_cordic_atan2(cal_real_t y, cal_real_t x, cal_real_t* angle_out);

/**
 * @brief Calculate magnitude (sqrt(x^2 + y^2)) using CORDIC
 * 
 * @param x X coordinate
 * @param y Y coordinate
 * @param magnitude_out Pointer to output magnitude
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_cordic_magnitude(cal_real_t x, cal_real_t y, cal_real_t* magnitude_out);

#ifdef __cplusplus
}
#endif

#endif /* CAL_CORDIC_H */
