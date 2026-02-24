/**
 * @file cal_deadtime_compensation.h
 * @brief Dead-time compensation algorithm for PWM
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_DEADTIME_COMPENSATION_H
#define CAL_DEADTIME_COMPENSATION_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Dead-time compensation configuration structure
 */
typedef struct {
    cal_real_t dead_time;        /**< Dead-time duration in seconds */
    cal_real_t switching_freq;   /**< PWM switching frequency in Hz */
    cal_real_t vdc;              /**< DC bus voltage */
} cal_deadtime_comp_config_t;

/**
 * @brief Dead-time compensation output structure
 */
typedef struct {
    cal_abc_t duty_compensated;  /**< Compensated three-phase duty cycles */
    cal_abc_t voltage_error;     /**< Estimated voltage error due to dead-time */
} cal_deadtime_comp_output_t;

/**
 * @brief Apply dead-time compensation to three-phase duty cycles
 * 
 * Dead-time is inserted in power electronics to prevent shoot-through
 * current when both upper and lower switches are on simultaneously.
 * However, dead-time causes voltage distortion that affects motor control
 * performance, especially at low speeds.
 * 
 * This algorithm compensates for the voltage error caused by dead-time by:
 * 1. Calculating the voltage error based on current direction
 * 2. Adjusting the duty cycle to compensate for the error
 * 
 * Voltage error calculation:
 * V_error = (dead_time * switching_freq) * Vdc * sign(current)
 * 
 * Duty cycle compensation:
 * duty_comp = duty_original + (V_error / Vdc)
 * 
 * @param duty_original Original three-phase duty cycles (0.0 to 1.0)
 * @param current Three-phase currents (used to determine polarity)
 * @param config Dead-time compensation configuration
 * @param output Compensated duty cycles and voltage error
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_deadtime_compensate(const cal_abc_t* duty_original,
                                     const cal_abc_t* current,
                                     const cal_deadtime_comp_config_t* config,
                                     cal_deadtime_comp_output_t* output);

/**
 * @brief Apply dead-time compensation using αβ frame currents
 * 
 * Converts αβ frame currents to three-phase currents and applies
 * dead-time compensation.
 * 
 * @param duty_original Original three-phase duty cycles (0.0 to 1.0)
 * @param current_alphabeta Current vector in αβ frame
 * @param config Dead-time compensation configuration
 * @param output Compensated duty cycles and voltage error
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_deadtime_compensate_alphabeta(const cal_abc_t* duty_original,
                                               const cal_alphabeta_t* current_alphabeta,
                                               const cal_deadtime_comp_config_t* config,
                                               cal_deadtime_comp_output_t* output);

/**
 * @brief Apply dead-time compensation using dq frame currents
 * 
 * Converts dq frame currents to three-phase currents and applies
 * dead-time compensation. Requires rotor angle for transformation.
 * 
 * @param duty_original Original three-phase duty cycles (0.0 to 1.0)
 * @param current_dq Current vector in dq frame
 * @param theta Rotor electrical angle in radians
 * @param config Dead-time compensation configuration
 * @param output Compensated duty cycles and voltage error
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_deadtime_compensate_dq(const cal_abc_t* duty_original,
                                        const cal_dq_t* current_dq,
                                        cal_real_t theta,
                                        const cal_deadtime_comp_config_t* config,
                                        cal_deadtime_comp_output_t* output);

#ifdef __cplusplus
}
#endif

#endif /* CAL_DEADTIME_COMPENSATION_H */
