/**
 * @file cal_clarke_asm.h
 * @brief ARM Cortex-M assembly optimized Clarke transform interface
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This header provides the interface to assembly-optimized Clarke transform
 * implementations for ARM Cortex-M processors with FPU.
 */

#ifndef CAL_CLARKE_ASM_H
#define CAL_CLARKE_ASM_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Forward Clarke transform (abc -> alpha-beta) - Assembly optimized
 * 
 * ARM Cortex-M assembly implementation using FPU instructions for optimal performance.
 * 
 * @param[in] abc Pointer to three-phase input (abc frame)
 * @param[out] alphabeta Pointer to two-phase output (alpha-beta frame)
 * @return CAL_OK on success, CAL_ERROR_NULL_POINTER if any pointer is NULL
 * 
 * @note This function is optimized for ARM Cortex-M4/M7 with FPU
 * @note Assumes single-precision floating point (float)
 */
cal_error_t clarke_transform_asm(const cal_abc_t* abc, cal_alphabeta_t* alphabeta);

/**
 * @brief Inverse Clarke transform (alpha-beta -> abc) - Assembly optimized
 * 
 * ARM Cortex-M assembly implementation using FPU instructions for optimal performance.
 * 
 * @param[in] alphabeta Pointer to two-phase input (alpha-beta frame)
 * @param[out] abc Pointer to three-phase output (abc frame)
 * @return CAL_OK on success, CAL_ERROR_NULL_POINTER if any pointer is NULL
 * 
 * @note This function is optimized for ARM Cortex-M4/M7 with FPU
 * @note Assumes single-precision floating point (float)
 * @note The output will be a balanced three-phase system where Ia + Ib + Ic = 0
 */
cal_error_t inverse_clarke_transform_asm(const cal_alphabeta_t* alphabeta, cal_abc_t* abc);

#ifdef __cplusplus
}
#endif

#endif /* CAL_CLARKE_ASM_H */
