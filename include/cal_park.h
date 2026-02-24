/**
 * @file cal_park.h
 * @brief Park transform (alpha-beta to dq) and inverse Park transform
 * @author Control Algorithms Library
 * @date 2024
 * 
 * Park transform converts two-phase stationary frame (alpha-beta) to two-phase
 * rotating frame (dq). This is a fundamental transformation in FOC
 * (Field Oriented Control) for motor control applications.
 * 
 * Forward Park Transform:
 *   Id =  I_alpha * cos(theta) + I_beta * sin(theta)
 *   Iq = -I_alpha * sin(theta) + I_beta * cos(theta)
 * 
 * Inverse Park Transform:
 *   I_alpha = Id * cos(theta) - Iq * sin(theta)
 *   I_beta  = Id * sin(theta) + Iq * cos(theta)
 * 
 * where theta is the rotor electrical angle in radians.
 */

#ifndef CAL_PARK_H
#define CAL_PARK_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* C language implementations */
cal_error_t park_transform_c(const cal_alphabeta_t* alphabeta, cal_real_t theta, cal_dq_t* dq);
cal_error_t inverse_park_transform_c(const cal_dq_t* dq, cal_real_t theta, cal_alphabeta_t* alphabeta);

/* Assembly optimized implementations (ARM Cortex-M) */
#ifdef CAL_ASM_CORTEX_M
cal_error_t park_transform_asm(const cal_alphabeta_t* alphabeta, cal_real_t theta, cal_dq_t* dq);
cal_error_t inverse_park_transform_asm(const cal_dq_t* dq, cal_real_t theta, cal_alphabeta_t* alphabeta);
#endif

/* Select implementation based on configuration */
#if defined(CAL_USE_ASM_OPTIMIZATION) && defined(CAL_ASM_CORTEX_M)
    #define park_transform park_transform_asm
    #define inverse_park_transform inverse_park_transform_asm
#else
    #define park_transform park_transform_c
    #define inverse_park_transform inverse_park_transform_c
#endif

/**
 * @brief Forward Park transform (alpha-beta -> dq)
 * 
 * Converts two-phase stationary frame to two-phase rotating frame.
 * This macro resolves to either the C or assembly-optimized implementation
 * based on the CAL_USE_ASM_OPTIMIZATION configuration.
 * 
 * @param[in] alphabeta Pointer to two-phase stationary frame input (alpha-beta)
 * @param[in] theta Rotor electrical angle in radians
 * @param[out] dq Pointer to two-phase rotating frame output (dq)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note theta should be in the range [0, 2*PI], but the function handles any value
 * @note The transform preserves power (power-invariant form)
 * @note When CAL_USE_ASM_OPTIMIZATION is enabled on ARM Cortex-M, uses FPU-optimized assembly
 */

/**
 * @brief Inverse Park transform (dq -> alpha-beta)
 * 
 * Converts two-phase rotating frame back to two-phase stationary frame.
 * This macro resolves to either the C or assembly-optimized implementation
 * based on the CAL_USE_ASM_OPTIMIZATION configuration.
 * 
 * @param[in] dq Pointer to two-phase rotating frame input (dq)
 * @param[in] theta Rotor electrical angle in radians
 * @param[out] alphabeta Pointer to two-phase stationary frame output (alpha-beta)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note theta should be in the range [0, 2*PI], but the function handles any value
 * @note When CAL_USE_ASM_OPTIMIZATION is enabled on ARM Cortex-M, uses FPU-optimized assembly
 */

#ifdef __cplusplus
}
#endif

#endif /* CAL_PARK_H */
