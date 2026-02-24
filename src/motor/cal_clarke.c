/**
 * @file cal_clarke.c
 * @brief Clarke transform implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_clarke.h"
#include "cal_config.h"
#include <math.h>

/**
 * @brief Forward Clarke transform (abc -> alpha-beta) - C implementation
 * 
 * Mathematical formulas:
 *   I_alpha = Ia
 *   I_beta = (Ia + 2*Ib) / sqrt(3)
 * 
 * This is the power-invariant form of Clarke transform.
 */
cal_error_t clarke_transform_c(const cal_abc_t* abc, cal_alphabeta_t* alphabeta)
{
    /* Parameter validation */
    if (abc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (alphabeta == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Check for NaN or infinite values */
    if (!isfinite(abc->a) || !isfinite(abc->b) || !isfinite(abc->c)) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Perform Clarke transform */
    alphabeta->alpha = abc->a;
    alphabeta->beta = (abc->a + 2.0f * abc->b) * (cal_real_t)CAL_1_SQRT3;
    
    return CAL_OK;
}

/**
 * @brief Inverse Clarke transform (alpha-beta -> abc) - C implementation
 * 
 * Mathematical formulas:
 *   Ia = I_alpha
 *   Ib = (-I_alpha + sqrt(3)*I_beta) / 2
 *   Ic = (-I_alpha - sqrt(3)*I_beta) / 2
 * 
 * The output is a balanced three-phase system where Ia + Ib + Ic = 0.
 */
cal_error_t inverse_clarke_transform_c(const cal_alphabeta_t* alphabeta, cal_abc_t* abc)
{
    /* Parameter validation */
    if (alphabeta == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (abc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Check for NaN or infinite values */
    if (!isfinite(alphabeta->alpha) || !isfinite(alphabeta->beta)) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Perform inverse Clarke transform */
    abc->a = alphabeta->alpha;
    abc->b = (-alphabeta->alpha + (cal_real_t)CAL_SQRT3 * alphabeta->beta) * 0.5f;
    abc->c = (-alphabeta->alpha - (cal_real_t)CAL_SQRT3 * alphabeta->beta) * 0.5f;
    
    return CAL_OK;
}
