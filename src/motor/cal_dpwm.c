/**
 * @file cal_dpwm.c
 * @brief Discontinuous PWM (DPWM) modulation algorithm implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * DPWM (Discontinuous Pulse Width Modulation) is a PWM technique that reduces
 * switching losses by clamping one phase to either the upper or lower DC rail
 * for a portion of the fundamental period. This reduces the number of switching
 * events by approximately 33% compared to continuous modulation methods like SPWM.
 * 
 * Mathematical principle:
 * DPWM works by adding a common-mode offset to all three phases such that one
 * phase is clamped to 0 or 1 (duty cycle). The selection of which phase to clamp
 * depends on the DPWM type:
 * 
 * - DPWM0: Clamps the phase with maximum absolute value
 * - DPWM1: Clamps the minimum phase to 0 (lower rail)
 * - DPWM2: Clamps the maximum phase to 1 (upper rail)
 * - DPWM3: Alternates between DPWM1 and DPWM2 every 60°
 * - DPWMMAX: Clamps the maximum phase
 * - DPWMMIN: Clamps the minimum phase
 * 
 * The common-mode offset does not affect line-to-line voltages in a three-phase
 * system, so the output voltage remains correct while reducing switching losses.
 */

#include "cal_dpwm.h"
#include "cal_math.h"
#include <math.h>

/**
 * @brief Helper function to find minimum of three values
 */
static cal_real_t min3(cal_real_t a, cal_real_t b, cal_real_t c)
{
    cal_real_t min_val = a;
    if (b < min_val) min_val = b;
    if (c < min_val) min_val = c;
    return min_val;
}

/**
 * @brief Helper function to find maximum of three values
 */
static cal_real_t max3(cal_real_t a, cal_real_t b, cal_real_t c)
{
    cal_real_t max_val = a;
    if (b > max_val) max_val = b;
    if (c > max_val) max_val = c;
    return max_val;
}

uint8_t cal_dpwm_get_sector(const cal_alphabeta_t* alphabeta)
{
    if (alphabeta == NULL) {
        return 0;
    }

    // Calculate angle using atan2
    cal_real_t angle = cal_atan2(alphabeta->beta, alphabeta->alpha);
    
    // Normalize angle to [0, 2π)
    if (angle < (cal_real_t)(0.0)) {
        angle += (cal_real_t)(CAL_2PI);
    }
    
    // Determine sector (0-5)
    // Sector 0: [0°, 60°), Sector 1: [60°, 120°), etc.
    uint8_t sector = (uint8_t)(angle / (CAL_PI / (cal_real_t)(3.0)));
    
    // Ensure sector is in range [0, 5]
    if (sector > 5) {
        sector = 5;
    }
    
    return sector;
}

cal_error_t cal_dpwm_modulate(const cal_abc_t* v_ref,
                               const cal_dpwm_config_t* config,
                               cal_dpwm_output_t* output)
{
    if (v_ref == NULL || config == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }

    if (config->vdc <= CAL_EPSILON) {
        return CAL_ERROR_DIVISION_BY_ZERO;
    }

    if (config->modulation_index < (cal_real_t)(0.0) || 
        config->modulation_index > (cal_real_t)(1.0)) {
        return CAL_ERROR_OUT_OF_RANGE;
    }

    // Calculate the maximum reference voltage magnitude
    cal_real_t v_max = max3(cal_fabs(v_ref->a), 
                            cal_fabs(v_ref->b), 
                            cal_fabs(v_ref->c));

    // Normalize reference voltages to [-1, 1] range
    cal_real_t v_norm_a, v_norm_b, v_norm_c;
    cal_real_t ma = config->modulation_index;
    
    if (v_max > CAL_EPSILON) {
        // Scale reference voltages by modulation index
        v_norm_a = (v_ref->a / v_max) * ma;
        v_norm_b = (v_ref->b / v_max) * ma;
        v_norm_c = (v_ref->c / v_max) * ma;
    } else {
        // Zero reference voltages - output 50% duty cycle
        output->duty.a = (cal_real_t)(0.5);
        output->duty.b = (cal_real_t)(0.5);
        output->duty.c = (cal_real_t)(0.5);
        output->clamped_phase = 0;
        output->ma = ma;
        return CAL_OK;
    }

    // Calculate common-mode offset based on DPWM type
    cal_real_t offset = (cal_real_t)(0.0);
    cal_real_t v_min = min3(v_norm_a, v_norm_b, v_norm_c);
    cal_real_t v_max_norm = max3(v_norm_a, v_norm_b, v_norm_c);
    
    switch (config->type) {
        case CAL_DPWM0:
            // Clamp phase with maximum absolute value
            if (cal_fabs(v_max_norm) > cal_fabs(v_min)) {
                // Clamp maximum to upper rail
                offset = (cal_real_t)(1.0) - v_max_norm;
                output->clamped_phase = (v_norm_a == v_max_norm) ? 0 : 
                                       (v_norm_b == v_max_norm) ? 1 : 2;
            } else {
                // Clamp minimum to lower rail
                offset = (cal_real_t)(0.0) - v_min;
                output->clamped_phase = (v_norm_a == v_min) ? 0 : 
                                       (v_norm_b == v_min) ? 1 : 2;
            }
            break;
            
        case CAL_DPWM1:
            // Clamp minimum phase to lower rail (0)
            offset = (cal_real_t)(0.0) - v_min;
            output->clamped_phase = (v_norm_a == v_min) ? 0 : 
                                   (v_norm_b == v_min) ? 1 : 2;
            break;
            
        case CAL_DPWM2:
            // Clamp maximum phase to upper rail (1)
            offset = (cal_real_t)(1.0) - v_max_norm;
            output->clamped_phase = (v_norm_a == v_max_norm) ? 0 : 
                                   (v_norm_b == v_max_norm) ? 1 : 2;
            break;
            
        case CAL_DPWM3:
            // DPWM3 requires sector information - use centered offset as fallback
            // For proper DPWM3, use cal_dpwm_modulate_alphabeta
            offset = (cal_real_t)(-0.5) * (v_max_norm + v_min);
            output->clamped_phase = 0;
            break;
            
        case CAL_DPWMMAX:
            // Clamp maximum phase
            offset = (cal_real_t)(0.5) - v_max_norm;
            output->clamped_phase = (v_norm_a == v_max_norm) ? 0 : 
                                   (v_norm_b == v_max_norm) ? 1 : 2;
            break;
            
        case CAL_DPWMMIN:
            // Clamp minimum phase
            offset = (cal_real_t)(0.5) - v_min;
            output->clamped_phase = (v_norm_a == v_min) ? 0 : 
                                   (v_norm_b == v_min) ? 1 : 2;
            break;
            
        default:
            return CAL_ERROR_INVALID_PARAM;
    }

    // Apply offset and convert to duty cycles
    // duty = 0.5 * (1 + normalized_voltage + offset)
    output->duty.a = (cal_real_t)(0.5) * ((cal_real_t)(1.0) + v_norm_a + offset);
    output->duty.b = (cal_real_t)(0.5) * ((cal_real_t)(1.0) + v_norm_b + offset);
    output->duty.c = (cal_real_t)(0.5) * ((cal_real_t)(1.0) + v_norm_c + offset);

    // Saturate duty cycles to [0, 1] range
    output->duty.a = cal_saturate(output->duty.a, (cal_real_t)(0.0), (cal_real_t)(1.0));
    output->duty.b = cal_saturate(output->duty.b, (cal_real_t)(0.0), (cal_real_t)(1.0));
    output->duty.c = cal_saturate(output->duty.c, (cal_real_t)(0.0), (cal_real_t)(1.0));

    output->ma = ma;

    return CAL_OK;
}

cal_error_t cal_dpwm_modulate_alphabeta(const cal_alphabeta_t* alphabeta,
                                         const cal_dpwm_config_t* config,
                                         cal_dpwm_output_t* output)
{
    if (alphabeta == NULL || config == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }

    if (config->vdc <= CAL_EPSILON) {
        return CAL_ERROR_DIVISION_BY_ZERO;
    }

    // Convert αβ frame to three-phase reference voltages using inverse Clarke transform
    // Va = Vα
    // Vb = -0.5 * Vα + (√3/2) * Vβ
    // Vc = -0.5 * Vα - (√3/2) * Vβ
    
    cal_abc_t v_ref;
    v_ref.a = alphabeta->alpha;
    v_ref.b = (cal_real_t)(-0.5) * alphabeta->alpha + 
              (cal_real_t)(CAL_SQRT3_2) * alphabeta->beta;
    v_ref.c = (cal_real_t)(-0.5) * alphabeta->alpha - 
              (cal_real_t)(CAL_SQRT3_2) * alphabeta->beta;

    // For DPWM3, determine sector and alternate between DPWM1 and DPWM2
    cal_dpwm_config_t modified_config = *config;
    
    if (config->type == CAL_DPWM3) {
        uint8_t sector = cal_dpwm_get_sector(alphabeta);
        
        // Alternate between DPWM1 (even sectors) and DPWM2 (odd sectors)
        if (sector % 2 == 0) {
            modified_config.type = CAL_DPWM1;
        } else {
            modified_config.type = CAL_DPWM2;
        }
    }

    // Apply DPWM modulation
    return cal_dpwm_modulate(&v_ref, &modified_config, output);
}
