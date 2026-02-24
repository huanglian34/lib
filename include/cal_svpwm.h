/**
 * @file cal_svpwm.h
 * @brief Space Vector PWM (SVPWM) modulation algorithm
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_SVPWM_H
#define CAL_SVPWM_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief SVPWM configuration structure
 */
typedef struct {
    cal_real_t vdc;              /**< DC bus voltage */
    cal_real_t ts;               /**< Sampling period (PWM period) */
    cal_real_t overmodulation;   /**< Overmodulation handling: 0=error, 1=saturate */
} cal_svpwm_config_t;

/**
 * @brief SVPWM output structure
 */
typedef struct {
    cal_abc_t duty;              /**< Three-phase duty cycles (0.0 to 1.0) */
    uint8_t sector;              /**< Sector number (1-6) */
    cal_real_t t1;               /**< Action time for first vector */
    cal_real_t t2;               /**< Action time for second vector */
    cal_real_t t0;               /**< Action time for zero vector */
} cal_svpwm_output_t;

/**
 * @brief Determine the sector of voltage vector
 * 
 * Determines which sector (1-6) the voltage vector (Vα, Vβ) is located in.
 * Sector mapping:
 * - Sector 1: [0°, 60°)
 * - Sector 2: [60°, 120°)
 * - Sector 3: [120°, 180°)
 * - Sector 4: [180°, 240°)
 * - Sector 5: [240°, 300°)
 * - Sector 6: [300°, 360°)
 * 
 * @param alphabeta Voltage vector in αβ frame
 * @param sector Output sector number (1-6)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_svpwm_get_sector(const cal_alphabeta_t* alphabeta, uint8_t* sector);

/**
 * @brief Calculate action times for SVPWM
 * 
 * Calculates the action times T1, T2, and T0 for the basic vectors
 * based on the voltage vector and sector.
 * 
 * @param alphabeta Voltage vector in αβ frame
 * @param vdc DC bus voltage
 * @param ts Sampling period (PWM period)
 * @param sector Sector number (1-6)
 * @param t1 Output action time for first vector
 * @param t2 Output action time for second vector
 * @param t0 Output action time for zero vector
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_svpwm_calc_times(const cal_alphabeta_t* alphabeta,
                                  cal_real_t vdc,
                                  cal_real_t ts,
                                  uint8_t sector,
                                  cal_real_t* t1,
                                  cal_real_t* t2,
                                  cal_real_t* t0);

/**
 * @brief Calculate duty cycles from action times
 * 
 * Converts action times to three-phase duty cycles based on the sector.
 * Uses seven-segment switching sequence for optimal harmonic performance.
 * 
 * @param sector Sector number (1-6)
 * @param t1 Action time for first vector
 * @param t2 Action time for second vector
 * @param t0 Action time for zero vector
 * @param duty Output three-phase duty cycles (0.0 to 1.0)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_svpwm_calc_duty(uint8_t sector,
                                 cal_real_t t1,
                                 cal_real_t t2,
                                 cal_real_t t0,
                                 cal_abc_t* duty);

/**
 * @brief Complete SVPWM modulation
 * 
 * Performs complete SVPWM modulation: sector determination, action time
 * calculation, and duty cycle generation.
 * 
 * @param alphabeta Voltage vector in αβ frame
 * @param config SVPWM configuration
 * @param output SVPWM output (duty cycles, sector, times)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_svpwm_modulate(const cal_alphabeta_t* alphabeta,
                                const cal_svpwm_config_t* config,
                                cal_svpwm_output_t* output);

#ifdef __cplusplus
}
#endif

#endif /* CAL_SVPWM_H */
