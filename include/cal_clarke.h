/**
 * @file cal_clarke.h
 * @brief Clarke transform (abc to alpha-beta) and inverse Clarke transform
 * @author Control Algorithms Library
 * @date 2024
 * 
 * Clarke transform converts three-phase quantities (abc) to two-phase
 * stationary frame (alpha-beta). This is a fundamental transformation in FOC
 * (Field Oriented Control) for motor control applications.
 * 
 * Forward Clarke Transform:
 *   I_alpha = Ia
 *   I_beta = (Ia + 2*Ib) / sqrt(3)
 * 
 * Inverse Clarke Transform:
 *   Ia = I_alpha
 *   Ib = (-I_alpha + sqrt(3)*I_beta) / 2
 *   Ic = (-I_alpha - sqrt(3)*I_beta) / 2
 */

#ifndef CAL_CLARKE_H
#define CAL_CLARKE_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* C language implementations (always available) */
cal_error_t clarke_transform_c(const cal_abc_t* abc, cal_alphabeta_t* alphabeta);
cal_error_t inverse_clarke_transform_c(const cal_alphabeta_t* alphabeta, cal_abc_t* abc);

/* Assembly optimized implementations (platform-specific) */
#ifdef CAL_ASM_CORTEX_M
    cal_error_t clarke_transform_asm(const cal_abc_t* abc, cal_alphabeta_t* alphabeta);
    cal_error_t inverse_clarke_transform_asm(const cal_alphabeta_t* alphabeta, cal_abc_t* abc);
#endif

/* Select implementation based on configuration */
#if defined(CAL_USE_ASM_OPTIMIZATION) && defined(CAL_ASM_CORTEX_M)
    #define clarke_transform clarke_transform_asm
    #define inverse_clarke_transform inverse_clarke_transform_asm
#else
    #define clarke_transform clarke_transform_c
    #define inverse_clarke_transform inverse_clarke_transform_c
#endif

/**
 * @brief Forward Clarke transform (abc -> alpha-beta)
 * 
 * Converts three-phase quantities to two-phase stationary frame.
 * This macro resolves to either the C or assembly-optimized implementation
 * based on the CAL_USE_ASM_OPTIMIZATION configuration.
 * 
 * @param[in] abc Pointer to three-phase input (abc frame)
 * @param[out] alphabeta Pointer to two-phase output (alpha-beta frame)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note This function assumes balanced three-phase system where Ia + Ib + Ic = 0
 * @note The transform preserves power (power-invariant form)
 * @note When CAL_USE_ASM_OPTIMIZATION is enabled on ARM Cortex-M, uses FPU-optimized assembly
 */
/* clarke_transform is defined by macro above */

/**
 * @brief Inverse Clarke transform (alpha-beta -> abc)
 * 
 * Converts two-phase stationary frame back to three-phase quantities.
 * This macro resolves to either the C or assembly-optimized implementation
 * based on the CAL_USE_ASM_OPTIMIZATION configuration.
 * 
 * @param[in] alphabeta Pointer to two-phase input (alpha-beta frame)
 * @param[out] abc Pointer to three-phase output (abc frame)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note The output will be a balanced three-phase system where Ia + Ib + Ic = 0
 * @note When CAL_USE_ASM_OPTIMIZATION is enabled on ARM Cortex-M, uses FPU-optimized assembly
 */
/* inverse_clarke_transform is defined by macro above */

#ifdef __cplusplus
}
#endif

#endif /* CAL_CLARKE_H */
