/**
 * @file cal_park.c
 * @brief Park transform implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_park.h"
#include "cal_config.h"
#include <math.h>

/**
 * @brief Forward Park transform (alpha-beta -> dq) - C implementation
 * 
 * Mathematical formulas:
 *   Id =  I_alpha * cos(theta) + I_beta * sin(theta)
 *   Iq = -I_alpha * sin(theta) + I_beta * cos(theta)
 * 
 * This is the power-invariant form of Park transform.
 */
cal_error_t park_transform_c(const cal_alphabeta_t* alphabeta, cal_real_t theta, cal_dq_t* dq)
{
    /* Parameter validation */
    if (alphabeta == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (dq == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Check for NaN or infinite values */
    if (!isfinite(alphabeta->alpha) || !isfinite(alphabeta->beta)) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (!isfinite(theta)) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Calculate sine and cosine of theta */
    cal_real_t cos_theta = (cal_real_t)cos(theta);
    cal_real_t sin_theta = (cal_real_t)sin(theta);
    
    /* Perform Park transform */
    dq->d =  alphabeta->alpha * cos_theta + alphabeta->beta * sin_theta;
    dq->q = -alphabeta->alpha * sin_theta + alphabeta->beta * cos_theta;
    
    return CAL_OK;
}

/**
 * @brief Inverse Park transform (dq -> alpha-beta) - C implementation
 * 
 * Mathematical formulas:
 *   I_alpha = Id * cos(theta) - Iq * sin(theta)
 *   I_beta  = Id * sin(theta) + Iq * cos(theta)
 * 
 * This is the inverse of the power-invariant Park transform.
 */
cal_error_t inverse_park_transform_c(const cal_dq_t* dq, cal_real_t theta, cal_alphabeta_t* alphabeta)
{
    /* Parameter validation */
    if (dq == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (alphabeta == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Check for NaN or infinite values */
    if (!isfinite(dq->d) || !isfinite(dq->q)) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (!isfinite(theta)) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Calculate sine and cosine of theta */
    cal_real_t cos_theta = (cal_real_t)cos(theta);
    cal_real_t sin_theta = (cal_real_t)sin(theta);
    
    /* Perform inverse Park transform */
    alphabeta->alpha = dq->d * cos_theta - dq->q * sin_theta;
    alphabeta->beta  = dq->d * sin_theta + dq->q * cos_theta;
    
    return CAL_OK;
}
