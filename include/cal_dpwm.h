/**
 * @file cal_dpwm.h
 * @brief Discontinuous PWM (DPWM) modulation algorithm
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_DPWM_H
#define CAL_DPWM_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief DPWM modulation types
 * 
 * Different DPWM strategies clamp different phases at different times:
 * - DPWM0: Clamps the phase with maximum absolute value
 * - DPWM1: Clamps the phase with minimum value to lower rail
 * - DPWM2: Clamps the phase with maximum value to upper rail
 * - DPWM3: Alternates between DPWM1 and DPWM2 every 60 degrees
 * - DPWMMAX: Clamps the phase with maximum value
 * - DPWMMIN: Clamps the phase with minimum value
 */
typedef enum {
    CAL_DPWM0 = 0,      /**< Clamp phase with maximum absolute value */
    CAL_DPWM1 = 1,      /**< Clamp minimum phase to lower rail */
    CAL_DPWM2 = 2,      /**< Clamp maximum phase to upper rail */
    CAL_DPWM3 = 3,      /**< Alternate DPWM1/DPWM2 every 60° */
    CAL_DPWMMAX = 4,    /**< Clamp maximum phase */
    CAL_DPWMMIN = 5     /**< Clamp minimum phase */
} cal_dpwm_type_t;

/**
 * @brief DPWM configuration structure
 */
typedef struct {
    cal_real_t vdc;              /**< DC bus voltage */
    cal_dpwm_type_t type;        /**< DPWM modulation type */
    cal_real_t modulation_index; /**< Modulation index (0.0 to 1.0) */
} cal_dpwm_config_t;

/**
 * @brief DPWM output structure
 */
typedef struct {
    cal_abc_t duty;              /**< Three-phase duty cycles (0.0 to 1.0) */
    uint8_t clamped_phase;       /**< Clamped phase: 0=A, 1=B, 2=C */
    cal_real_t ma;               /**< Actual modulation index used */
} cal_dpwm_output_t;

/**
 * @brief Calculate DPWM duty cycles from three-phase reference voltages
 * 
 * Implements discontinuous PWM modulation by clamping one phase to either
 * the upper or lower rail, reducing switching losses by 33% compared to
 * continuous modulation methods like SPWM.
 * 
 * The algorithm:
 * 1. Normalize reference voltages
 * 2. Determine which phase to clamp based on DPWM type
 * 3. Calculate offset to clamp the selected phase
 * 4. Apply offset to all phases and convert to duty cycles
 * 
 * @param v_ref Three-phase reference voltages (Va, Vb, Vc)
 * @param config DPWM configuration
 * @param output DPWM output (duty cycles)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_dpwm_modulate(const cal_abc_t* v_ref,
                               const cal_dpwm_config_t* config,
                               cal_dpwm_output_t* output);

/**
 * @brief Calculate DPWM duty cycles from αβ frame voltages
 * 
 * Converts αβ frame voltages to three-phase reference voltages and
 * applies DPWM modulation.
 * 
 * @param alphabeta Voltage vector in αβ frame
 * @param config DPWM configuration
 * @param output DPWM output (duty cycles)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_dpwm_modulate_alphabeta(const cal_alphabeta_t* alphabeta,
                                         const cal_dpwm_config_t* config,
                                         cal_dpwm_output_t* output);

/**
 * @brief Get sector from αβ voltages (helper function)
 * 
 * Determines the sector (0-5) based on the angle of the voltage vector.
 * Used internally for DPWM3 type which alternates strategy every 60°.
 * 
 * @param alphabeta Voltage vector in αβ frame
 * @return Sector number (0-5)
 */
uint8_t cal_dpwm_get_sector(const cal_alphabeta_t* alphabeta);

#ifdef __cplusplus
}
#endif

#endif /* CAL_DPWM_H */
