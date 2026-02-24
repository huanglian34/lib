/**
 * @file cal_trig_asm.h
 * @brief ARM Cortex-M assembly optimized trigonometric functions
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This file provides assembly-optimized implementations of trigonometric
 * functions for ARM Cortex-M processors with FPU.
 */

#ifndef CAL_TRIG_ASM_H
#define CAL_TRIG_ASM_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize trigonometric lookup table
 * 
 * This function must be called once before using assembly-optimized
 * trigonometric functions. It generates a sine lookup table.
 * 
 * @return CAL_OK on success
 */
cal_error_t cal_trig_asm_init(void);

/**
 * @brief Fast sine function using lookup table - Assembly optimized
 * 
 * @param x Angle in radians
 * @return Sine of x
 */
cal_real_t cal_sin_asm(cal_real_t x);

/**
 * @brief Fast cosine function using lookup table - Assembly optimized
 * 
 * @param x Angle in radians
 * @return Cosine of x
 */
cal_real_t cal_cos_asm(cal_real_t x);

/**
 * @brief Fast sine and cosine computation - Assembly optimized
 * 
 * Computes both sine and cosine simultaneously, more efficient than
 * calling cal_sin_asm and cal_cos_asm separately.
 * 
 * @param x Angle in radians
 * @param sin_x Pointer to store sine result
 * @param cos_x Pointer to store cosine result
 * @return CAL_OK on success, CAL_ERROR_NULL_POINTER if pointers are NULL
 */
cal_error_t cal_sincos_asm(cal_real_t x, cal_real_t* sin_x, cal_real_t* cos_x);

#ifdef __cplusplus
}
#endif

#endif /* CAL_TRIG_ASM_H */
