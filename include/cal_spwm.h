/**
 * @file cal_spwm.h
 * @brief Sinusoidal PWM (SPWM) modulation algorithm
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_SPWM_H
#define CAL_SPWM_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief SPWM configuration structure
 */
typedef struct {
    cal_real_t vdc;              /**< DC bus voltage */
    cal_real_t modulation_index; /**< Modulation index (0.0 to 1.0) */
} cal_spwm_config_t;

/**
 * @brief SPWM output structure
 */
typedef struct {
    cal_abc_t duty;              /**< Three-phase duty cycles (0.0 to 1.0) */
    cal_real_t ma;               /**< Actual modulation index used */
} cal_spwm_output_t;

/**
 * @brief Calculate SPWM duty cycles from three-phase reference voltages
 * 
 * Implements sinusoidal PWM modulation by comparing sinusoidal reference
 * signals with a triangular carrier wave. The duty cycle is calculated as:
 * duty = 0.5 * (1 + ma * sin(theta))
 * 
 * @param v_ref Three-phase reference voltages (Vα, Vβ, Vγ)
 * @param config SPWM configuration
 * @param output SPWM output (duty cycles)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_spwm_modulate(const cal_abc_t* v_ref,
                               const cal_spwm_config_t* config,
                               cal_spwm_output_t* output);

/**
 * @brief Calculate SPWM duty cycles from αβ frame voltages
 * 
 * Converts αβ frame voltages to three-phase reference voltages and
 * applies SPWM modulation.
 * 
 * @param alphabeta Voltage vector in αβ frame
 * @param config SPWM configuration
 * @param output SPWM output (duty cycles)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_spwm_modulate_alphabeta(const cal_alphabeta_t* alphabeta,
                                         const cal_spwm_config_t* config,
                                         cal_spwm_output_t* output);

#ifdef __cplusplus
}
#endif

#endif /* CAL_SPWM_H */
