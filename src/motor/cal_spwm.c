/**
 * @file cal_spwm.c
 * @brief Sinusoidal PWM (SPWM) modulation algorithm implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * SPWM (Sinusoidal Pulse Width Modulation) is a PWM technique where the
 * duty cycle of the PWM signal varies sinusoidally. The modulation is
 * achieved by comparing a sinusoidal reference signal with a triangular
 * carrier wave.
 * 
 * Mathematical principle:
 * For three-phase system with phase angle θ:
 * - Phase A: Va = Vdc * ma * sin(θ)
 * - Phase B: Vb = Vdc * ma * sin(θ - 2π/3)
 * - Phase C: Vc = Vdc * ma * sin(θ + 2π/3)
 * 
 * Duty cycle calculation:
 * duty = 0.5 * (1 + normalized_voltage)
 * where normalized_voltage = V_ref / (Vdc/2)
 */

#include "cal_spwm.h"
#include "cal_math.h"
#include <math.h>

cal_error_t cal_spwm_modulate(const cal_abc_t* v_ref,
                               const cal_spwm_config_t* config,
                               cal_spwm_output_t* output)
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
    cal_real_t v_max = cal_max(cal_max(cal_fabs(v_ref->a), 
                                        cal_fabs(v_ref->b)), 
                                cal_fabs(v_ref->c));

    // Calculate actual modulation index
    cal_real_t ma = config->modulation_index;
    
    // Normalize reference voltages to [-1, 1] range
    cal_real_t v_norm_a, v_norm_b, v_norm_c;
    
    if (v_max > CAL_EPSILON) {
        // Scale reference voltages by modulation index
        v_norm_a = (v_ref->a / v_max) * ma;
        v_norm_b = (v_ref->b / v_max) * ma;
        v_norm_c = (v_ref->c / v_max) * ma;
    } else {
        // Zero reference voltages
        v_norm_a = (cal_real_t)(0.0);
        v_norm_b = (cal_real_t)(0.0);
        v_norm_c = (cal_real_t)(0.0);
    }

    // Calculate duty cycles: duty = 0.5 * (1 + normalized_voltage)
    // This maps [-1, 1] voltage range to [0, 1] duty cycle range
    output->duty.a = (cal_real_t)(0.5) * ((cal_real_t)(1.0) + v_norm_a);
    output->duty.b = (cal_real_t)(0.5) * ((cal_real_t)(1.0) + v_norm_b);
    output->duty.c = (cal_real_t)(0.5) * ((cal_real_t)(1.0) + v_norm_c);

    // Saturate duty cycles to [0, 1] range
    output->duty.a = cal_saturate(output->duty.a, (cal_real_t)(0.0), (cal_real_t)(1.0));
    output->duty.b = cal_saturate(output->duty.b, (cal_real_t)(0.0), (cal_real_t)(1.0));
    output->duty.c = cal_saturate(output->duty.c, (cal_real_t)(0.0), (cal_real_t)(1.0));

    output->ma = ma;

    return CAL_OK;
}

cal_error_t cal_spwm_modulate_alphabeta(const cal_alphabeta_t* alphabeta,
                                         const cal_spwm_config_t* config,
                                         cal_spwm_output_t* output)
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

    // Apply SPWM modulation
    return cal_spwm_modulate(&v_ref, config, output);
}
