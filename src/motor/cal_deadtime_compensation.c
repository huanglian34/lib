/**
 * @file cal_deadtime_compensation.c
 * @brief Dead-time compensation algorithm implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * Dead-time compensation is essential for high-performance motor control,
 * especially at low speeds where the voltage error due to dead-time becomes
 * significant relative to the fundamental voltage.
 * 
 * Physical principle:
 * In a three-phase inverter, dead-time is inserted between turning off one
 * switch and turning on the complementary switch to prevent shoot-through.
 * During dead-time, the current freewheels through the body diode, causing
 * a voltage error that depends on the current direction.
 * 
 * Voltage error model:
 * - If current > 0 (flowing from DC+ to motor): V_error = -Vdc * (Td * fsw)
 * - If current < 0 (flowing from motor to DC-): V_error = +Vdc * (Td * fsw)
 * - If current ≈ 0: V_error ≈ 0 (transition region)
 * 
 * Where:
 * - Td = dead-time duration
 * - fsw = switching frequency
 * - Vdc = DC bus voltage
 * 
 * Compensation strategy:
 * The duty cycle is adjusted to compensate for the voltage error:
 * duty_compensated = duty_original + (V_error / Vdc)
 *                  = duty_original + sign(current) * (Td * fsw)
 */

#include "cal_deadtime_compensation.h"
#include "cal_math.h"
#include "cal_clarke.h"
#include "cal_park.h"
#include <math.h>

/**
 * @brief Calculate sign of a value with dead-zone
 * 
 * Returns -1, 0, or +1 based on the value, with a small dead-zone
 * around zero to avoid compensation during current zero-crossing.
 * 
 * @param value Input value
 * @param threshold Dead-zone threshold
 * @return -1.0, 0.0, or +1.0
 */
static cal_real_t sign_with_deadzone(cal_real_t value, cal_real_t threshold)
{
    if (value > threshold) {
        return (cal_real_t)(1.0);
    } else if (value < -threshold) {
        return (cal_real_t)(-1.0);
    } else {
        return (cal_real_t)(0.0);
    }
}

cal_error_t cal_deadtime_compensate(const cal_abc_t* duty_original,
                                     const cal_abc_t* current,
                                     const cal_deadtime_comp_config_t* config,
                                     cal_deadtime_comp_output_t* output)
{
    // Parameter validation
    if (duty_original == NULL || current == NULL || 
        config == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }

    if (config->vdc <= CAL_EPSILON) {
        return CAL_ERROR_DIVISION_BY_ZERO;
    }

    if (config->switching_freq <= CAL_EPSILON) {
        return CAL_ERROR_INVALID_PARAM;
    }

    if (config->dead_time < (cal_real_t)(0.0)) {
        return CAL_ERROR_OUT_OF_RANGE;
    }

    // Calculate normalized dead-time effect
    // duty_error = (dead_time * switching_freq)
    cal_real_t duty_error_magnitude = config->dead_time * config->switching_freq;

    // Current threshold for dead-zone (1% of typical current)
    // This prevents compensation oscillation during zero-crossing
    const cal_real_t current_threshold = (cal_real_t)(0.01);

    // Calculate voltage error for each phase based on current direction
    // V_error = sign(current) * Vdc * duty_error_magnitude
    cal_real_t sign_a = sign_with_deadzone(current->a, current_threshold);
    cal_real_t sign_b = sign_with_deadzone(current->b, current_threshold);
    cal_real_t sign_c = sign_with_deadzone(current->c, current_threshold);

    output->voltage_error.a = sign_a * config->vdc * duty_error_magnitude;
    output->voltage_error.b = sign_b * config->vdc * duty_error_magnitude;
    output->voltage_error.c = sign_c * config->vdc * duty_error_magnitude;

    // Calculate compensated duty cycles
    // duty_comp = duty_original + (V_error / Vdc)
    //           = duty_original + sign(current) * duty_error_magnitude
    output->duty_compensated.a = duty_original->a + sign_a * duty_error_magnitude;
    output->duty_compensated.b = duty_original->b + sign_b * duty_error_magnitude;
    output->duty_compensated.c = duty_original->c + sign_c * duty_error_magnitude;

    // Saturate compensated duty cycles to valid range [0, 1]
    output->duty_compensated.a = cal_saturate(output->duty_compensated.a, 
                                               (cal_real_t)(0.0), 
                                               (cal_real_t)(1.0));
    output->duty_compensated.b = cal_saturate(output->duty_compensated.b, 
                                               (cal_real_t)(0.0), 
                                               (cal_real_t)(1.0));
    output->duty_compensated.c = cal_saturate(output->duty_compensated.c, 
                                               (cal_real_t)(0.0), 
                                               (cal_real_t)(1.0));

    return CAL_OK;
}

cal_error_t cal_deadtime_compensate_alphabeta(const cal_abc_t* duty_original,
                                               const cal_alphabeta_t* current_alphabeta,
                                               const cal_deadtime_comp_config_t* config,
                                               cal_deadtime_comp_output_t* output)
{
    // Parameter validation
    if (duty_original == NULL || current_alphabeta == NULL || 
        config == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }

    // Convert αβ frame currents to three-phase currents using inverse Clarke transform
    // Ia = Iα
    // Ib = -0.5 * Iα + (√3/2) * Iβ
    // Ic = -0.5 * Iα - (√3/2) * Iβ
    cal_abc_t current_abc;
    cal_error_t result = inverse_clarke_transform(current_alphabeta, &current_abc);
    if (result != CAL_OK) {
        return result;
    }

    // Apply dead-time compensation with three-phase currents
    return cal_deadtime_compensate(duty_original, &current_abc, config, output);
}

cal_error_t cal_deadtime_compensate_dq(const cal_abc_t* duty_original,
                                        const cal_dq_t* current_dq,
                                        cal_real_t theta,
                                        const cal_deadtime_comp_config_t* config,
                                        cal_deadtime_comp_output_t* output)
{
    // Parameter validation
    if (duty_original == NULL || current_dq == NULL || 
        config == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }

    // Convert dq frame currents to αβ frame using inverse Park transform
    cal_alphabeta_t current_alphabeta;
    cal_error_t result = inverse_park_transform(current_dq, theta, &current_alphabeta);
    if (result != CAL_OK) {
        return result;
    }

    // Convert αβ frame currents to three-phase currents
    cal_abc_t current_abc;
    result = inverse_clarke_transform(&current_alphabeta, &current_abc);
    if (result != CAL_OK) {
        return result;
    }

    // Apply dead-time compensation with three-phase currents
    return cal_deadtime_compensate(duty_original, &current_abc, config, output);
}
