/**
 * @file cal_svpwm_asm.h
 * @brief ARM Cortex-M assembly optimized SVPWM interface
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This header provides the interface to assembly-optimized SVPWM
 * implementations for ARM Cortex-M processors with FPU.
 */

#ifndef CAL_SVPWM_ASM_H
#define CAL_SVPWM_ASM_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Determine the sector of voltage vector - Assembly optimized
 * 
 * ARM Cortex-M assembly implementation using FPU instructions for optimal performance.
 * Optimized sector determination using efficient comparison operations.
 * 
 * @param[in] alphabeta Voltage vector in αβ frame
 * @param[out] sector Output sector number (1-6)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note This function is optimized for ARM Cortex-M4/M7 with FPU
 * @note Assumes single-precision floating point (float)
 */
cal_error_t cal_svpwm_get_sector_asm(const cal_alphabeta_t* alphabeta, uint8_t* sector);

/**
 * @brief Calculate duty cycles from action times - Assembly optimized
 * 
 * ARM Cortex-M assembly implementation using FPU instructions for optimal performance.
 * Optimized duty cycle calculation with efficient sector-based switching.
 * 
 * @param[in] sector Sector number (1-6)
 * @param[in] t1 Action time for first vector
 * @param[in] t2 Action time for second vector
 * @param[in] t0 Action time for zero vector
 * @param[out] duty Output three-phase duty cycles (0.0 to 1.0)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note This function is optimized for ARM Cortex-M4/M7 with FPU
 * @note Assumes single-precision floating point (float)
 */
cal_error_t cal_svpwm_calc_duty_asm(uint8_t sector,
                                     cal_real_t t1,
                                     cal_real_t t2,
                                     cal_real_t t0,
                                     cal_abc_t* duty);

#ifdef __cplusplus
}
#endif

#endif /* CAL_SVPWM_ASM_H */
