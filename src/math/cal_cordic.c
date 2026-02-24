/**
 * @file cal_cordic.c
 * @brief CORDIC algorithm implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_cordic.h"
#include "cal_config.h"
#include <math.h>

/* CORDIC arctangent lookup table for circular rotation */
static const cal_real_t cordic_atan_table[CAL_CORDIC_ITERATIONS] = {
    (cal_real_t)7.8539816339744830962e-01,  /* atan(2^0)  = 45.0 degrees */
    (cal_real_t)4.6364760900080611621e-01,  /* atan(2^-1) = 26.565 degrees */
    (cal_real_t)2.4497866312686415417e-01,  /* atan(2^-2) = 14.036 degrees */
    (cal_real_t)1.2435499454676143503e-01,  /* atan(2^-3) = 7.125 degrees */
    (cal_real_t)6.2418809995957348474e-02,  /* atan(2^-4) = 3.576 degrees */
    (cal_real_t)3.1239833430268276254e-02,  /* atan(2^-5) = 1.790 degrees */
    (cal_real_t)1.5623728620476830803e-02,  /* atan(2^-6) = 0.895 degrees */
    (cal_real_t)7.8123410601011112965e-03,  /* atan(2^-7) = 0.448 degrees */
    (cal_real_t)3.9062301319669718276e-03,  /* atan(2^-8) = 0.224 degrees */
    (cal_real_t)1.9531225164788186851e-03,  /* atan(2^-9) = 0.112 degrees */
    (cal_real_t)9.7656218955931943040e-04,  /* atan(2^-10) */
    (cal_real_t)4.8828121119489827547e-04,  /* atan(2^-11) */
    (cal_real_t)2.4414062014936176402e-04,  /* atan(2^-12) */
    (cal_real_t)1.2207031189367020424e-04,  /* atan(2^-13) */
    (cal_real_t)6.1035156174208775022e-05,  /* atan(2^-14) */
    (cal_real_t)3.0517578115526096862e-05   /* atan(2^-15) */
};

/* CORDIC gain factor K = product of sqrt(1 + 2^(-2i)) for i=0 to infinity
 * K = 1.646760258121065648 */
static const cal_real_t cordic_gain = (cal_real_t)1.646760258121065648;

/* Inverse of CORDIC gain factor */
static const cal_real_t cordic_gain_inv = (cal_real_t)0.607252935008881256;

/**
 * @brief Normalize angle to range [-pi, pi]
 */
static cal_real_t normalize_angle(cal_real_t angle) {
    while (angle > (cal_real_t)CAL_PI) {
        angle -= (cal_real_t)CAL_2PI;
    }
    while (angle < -(cal_real_t)CAL_PI) {
        angle += (cal_real_t)CAL_2PI;
    }
    return angle;
}

cal_error_t cal_cordic_rotation(cal_real_t x, cal_real_t y, cal_real_t z,
                                cal_real_t* x_out, cal_real_t* y_out, cal_real_t* z_out) {
    /* Parameter validation */
    if (x_out == NULL || y_out == NULL || z_out == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Normalize angle to [-pi, pi] */
    z = normalize_angle(z);
    
    /* Handle angles outside [-pi/2, pi/2] by quadrant transformation */
    cal_real_t x_work = x;
    cal_real_t y_work = y;
    cal_real_t z_work = z;
    
    if (z > (cal_real_t)CAL_PI_2) {
        /* Rotate by pi and adjust angle */
        x_work = -x;
        y_work = -y;
        z_work = z - (cal_real_t)CAL_PI;
    } else if (z < -(cal_real_t)CAL_PI_2) {
        /* Rotate by -pi and adjust angle */
        x_work = -x;
        y_work = -y;
        z_work = z + (cal_real_t)CAL_PI;
    }
    
    /* CORDIC rotation iterations */
    cal_real_t x_temp, y_temp;
    cal_real_t poweroftwo = (cal_real_t)1.0;
    
    for (int i = 0; i < CAL_CORDIC_ITERATIONS; i++) {
        /* Determine rotation direction */
        int sigma = (z_work >= (cal_real_t)0.0) ? 1 : -1;
        
        /* Perform rotation */
        x_temp = x_work - (cal_real_t)sigma * y_work * poweroftwo;
        y_temp = y_work + (cal_real_t)sigma * x_work * poweroftwo;
        z_work = z_work - (cal_real_t)sigma * cordic_atan_table[i];
        
        /* Update for next iteration */
        x_work = x_temp;
        y_work = y_temp;
        poweroftwo *= (cal_real_t)0.5;
    }
    
    /* Store results */
    *x_out = x_work;
    *y_out = y_work;
    *z_out = z_work;
    
    return CAL_OK;
}

cal_error_t cal_cordic_vectoring(cal_real_t x, cal_real_t y, cal_real_t z,
                                 cal_real_t* x_out, cal_real_t* y_out, cal_real_t* z_out) {
    /* Parameter validation */
    if (x_out == NULL || y_out == NULL || z_out == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Handle quadrants - CORDIC vectoring works in quadrants I and IV */
    cal_real_t x_work = x;
    cal_real_t y_work = y;
    cal_real_t z_work = z;
    
    if (x < (cal_real_t)0.0) {
        if (y >= (cal_real_t)0.0) {
            /* Quadrant II: rotate by -pi/2 */
            x_work = y;
            y_work = -x;
            z_work = z + (cal_real_t)CAL_PI_2;
        } else {
            /* Quadrant III: rotate by pi/2 */
            x_work = -y;
            y_work = x;
            z_work = z - (cal_real_t)CAL_PI_2;
        }
    }
    
    /* CORDIC vectoring iterations */
    cal_real_t x_temp, y_temp;
    cal_real_t poweroftwo = (cal_real_t)1.0;
    
    for (int i = 0; i < CAL_CORDIC_ITERATIONS; i++) {
        /* Determine rotation direction (opposite of y sign) */
        int sigma = (y_work >= (cal_real_t)0.0) ? 1 : -1;
        
        /* Perform rotation */
        x_temp = x_work + (cal_real_t)sigma * y_work * poweroftwo;
        y_temp = y_work - (cal_real_t)sigma * x_work * poweroftwo;
        z_work = z_work + (cal_real_t)sigma * cordic_atan_table[i];
        
        /* Update for next iteration */
        x_work = x_temp;
        y_work = y_temp;
        poweroftwo *= (cal_real_t)0.5;
    }
    
    /* Store results */
    *x_out = x_work;
    *y_out = y_work;
    *z_out = z_work;
    
    return CAL_OK;
}

cal_error_t cal_cordic_sincos(cal_real_t angle, cal_real_t* sin_out, cal_real_t* cos_out) {
    /* Parameter validation */
    if (sin_out == NULL || cos_out == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Use rotation mode with initial vector (1/K, 0) to get (cos, sin) */
    cal_real_t x_out, y_out, z_out;
    cal_error_t result = cal_cordic_rotation(cordic_gain_inv, (cal_real_t)0.0, angle,
                                             &x_out, &y_out, &z_out);
    
    if (result != CAL_OK) {
        return result;
    }
    
    *cos_out = x_out;
    *sin_out = y_out;
    
    return CAL_OK;
}

cal_error_t cal_cordic_atan2(cal_real_t y, cal_real_t x, cal_real_t* angle_out) {
    /* Parameter validation */
    if (angle_out == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Handle special case: both x and y are zero */
    if (x == (cal_real_t)0.0 && y == (cal_real_t)0.0) {
        *angle_out = (cal_real_t)0.0;
        return CAL_OK;
    }
    
    /* Use vectoring mode to calculate angle */
    cal_real_t x_out, y_out, z_out;
    cal_error_t result = cal_cordic_vectoring(x, y, (cal_real_t)0.0, &x_out, &y_out, &z_out);
    
    if (result != CAL_OK) {
        return result;
    }
    
    *angle_out = z_out;
    
    return CAL_OK;
}

cal_error_t cal_cordic_magnitude(cal_real_t x, cal_real_t y, cal_real_t* magnitude_out) {
    /* Parameter validation */
    if (magnitude_out == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Handle special case: both x and y are zero */
    if (x == (cal_real_t)0.0 && y == (cal_real_t)0.0) {
        *magnitude_out = (cal_real_t)0.0;
        return CAL_OK;
    }
    
    /* Use vectoring mode to calculate magnitude */
    cal_real_t x_out, y_out, z_out;
    cal_error_t result = cal_cordic_vectoring(x, y, (cal_real_t)0.0, &x_out, &y_out, &z_out);
    
    if (result != CAL_OK) {
        return result;
    }
    
    /* x_out contains K * magnitude, so divide by K */
    *magnitude_out = x_out * cordic_gain_inv;
    
    return CAL_OK;
}
