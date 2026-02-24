/**
 * @file cal_clarke_asm.s
 * @brief ARM Cortex-M assembly optimized Clarke transform implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This file provides assembly-optimized implementations of Clarke transform
 * for ARM Cortex-M processors with FPU (Floating Point Unit).
 * 
 * Optimizations:
 * - Direct FPU register usage for minimal memory access
 * - Instruction pipelining for better performance
 * - Reduced function call overhead
 * 
 * Target: ARM Cortex-M4/M7 with FPU (VFPv4)
 */

    .syntax unified
    .cpu cortex-m4
    .fpu fpv4-sp-d16
    .thumb
    .text
    .align 2

/* Constants */
    .section .rodata
    .align 2
const_1_sqrt3:
    .float 0.57735026918962576450  /* 1/sqrt(3) */
const_sqrt3:
    .float 1.73205080756887729352  /* sqrt(3) */
const_0_5:
    .float 0.5                      /* 0.5 */
const_2_0:
    .float 2.0                      /* 2.0 */

    .text

/**
 * @brief Forward Clarke transform (abc -> alpha-beta) - Assembly optimized
 * 
 * C prototype:
 *   cal_error_t clarke_transform_asm(const cal_abc_t* abc, cal_alphabeta_t* alphabeta);
 * 
 * Parameters:
 *   r0 - pointer to cal_abc_t input (abc->a, abc->b, abc->c)
 *   r1 - pointer to cal_alphabeta_t output (alphabeta->alpha, alphabeta->beta)
 * 
 * Returns:
 *   r0 - CAL_OK (0) on success, error code otherwise
 * 
 * Mathematical formulas:
 *   alpha = a
 *   beta = (a + 2*b) / sqrt(3)
 * 
 * Register usage:
 *   s0 - abc->a
 *   s1 - abc->b
 *   s2 - temporary for calculation
 *   s3 - constant 2.0
 *   s4 - constant 1/sqrt(3)
 */
    .global clarke_transform_asm
    .type clarke_transform_asm, %function
clarke_transform_asm:
    /* Parameter validation - check for NULL pointers */
    cbz     r0, .Lclarke_null_error     /* if (abc == NULL) return error */
    cbz     r1, .Lclarke_null_error     /* if (alphabeta == NULL) return error */
    
    /* Load constants */
    ldr     r2, =const_2_0
    vldr.32 s3, [r2]                    /* s3 = 2.0 */
    ldr     r2, =const_1_sqrt3
    vldr.32 s4, [r2]                    /* s4 = 1/sqrt(3) */
    
    /* Load input values from abc structure */
    vldr.32 s0, [r0, #0]                /* s0 = abc->a */
    vldr.32 s1, [r0, #4]                /* s1 = abc->b */
    /* Note: abc->c is not needed for Clarke transform */
    
    /* Calculate alpha = a */
    vstr.32 s0, [r1, #0]                /* alphabeta->alpha = a */
    
    /* Calculate beta = (a + 2*b) / sqrt(3) */
    vmul.f32 s2, s1, s3                 /* s2 = 2*b */
    vadd.f32 s2, s2, s0                 /* s2 = a + 2*b */
    vmul.f32 s2, s2, s4                 /* s2 = (a + 2*b) / sqrt(3) */
    vstr.32 s2, [r1, #4]                /* alphabeta->beta = s2 */
    
    /* Return CAL_OK (0) */
    movs    r0, #0
    bx      lr

.Lclarke_null_error:
    /* Return CAL_ERROR_NULL_POINTER (1) */
    movs    r0, #1
    bx      lr

    .size clarke_transform_asm, .-clarke_transform_asm


/**
 * @brief Inverse Clarke transform (alpha-beta -> abc) - Assembly optimized
 * 
 * C prototype:
 *   cal_error_t inverse_clarke_transform_asm(const cal_alphabeta_t* alphabeta, cal_abc_t* abc);
 * 
 * Parameters:
 *   r0 - pointer to cal_alphabeta_t input (alphabeta->alpha, alphabeta->beta)
 *   r1 - pointer to cal_abc_t output (abc->a, abc->b, abc->c)
 * 
 * Returns:
 *   r0 - CAL_OK (0) on success, error code otherwise
 * 
 * Mathematical formulas:
 *   a = alpha
 *   b = (-alpha + sqrt(3)*beta) / 2
 *   c = (-alpha - sqrt(3)*beta) / 2
 * 
 * Register usage:
 *   s0 - alphabeta->alpha
 *   s1 - alphabeta->beta
 *   s2 - temporary for calculation
 *   s3 - constant sqrt(3)
 *   s4 - constant 0.5
 *   s5 - -alpha
 *   s6 - sqrt(3)*beta
 */
    .global inverse_clarke_transform_asm
    .type inverse_clarke_transform_asm, %function
inverse_clarke_transform_asm:
    /* Parameter validation - check for NULL pointers */
    cbz     r0, .Linv_clarke_null_error /* if (alphabeta == NULL) return error */
    cbz     r1, .Linv_clarke_null_error /* if (abc == NULL) return error */
    
    /* Load constants */
    ldr     r2, =const_sqrt3
    vldr.32 s3, [r2]                    /* s3 = sqrt(3) */
    ldr     r2, =const_0_5
    vldr.32 s4, [r2]                    /* s4 = 0.5 */
    
    /* Load input values from alphabeta structure */
    vldr.32 s0, [r0, #0]                /* s0 = alphabeta->alpha */
    vldr.32 s1, [r0, #4]                /* s1 = alphabeta->beta */
    
    /* Calculate a = alpha */
    vstr.32 s0, [r1, #0]                /* abc->a = alpha */
    
    /* Calculate common terms */
    vneg.f32 s5, s0                     /* s5 = -alpha */
    vmul.f32 s6, s1, s3                 /* s6 = sqrt(3)*beta */
    
    /* Calculate b = (-alpha + sqrt(3)*beta) / 2 */
    vadd.f32 s2, s5, s6                 /* s2 = -alpha + sqrt(3)*beta */
    vmul.f32 s2, s2, s4                 /* s2 = (-alpha + sqrt(3)*beta) / 2 */
    vstr.32 s2, [r1, #4]                /* abc->b = s2 */
    
    /* Calculate c = (-alpha - sqrt(3)*beta) / 2 */
    vsub.f32 s2, s5, s6                 /* s2 = -alpha - sqrt(3)*beta */
    vmul.f32 s2, s2, s4                 /* s2 = (-alpha - sqrt(3)*beta) / 2 */
    vstr.32 s2, [r1, #8]                /* abc->c = s2 */
    
    /* Return CAL_OK (0) */
    movs    r0, #0
    bx      lr

.Linv_clarke_null_error:
    /* Return CAL_ERROR_NULL_POINTER (1) */
    movs    r0, #1
    bx      lr

    .size inverse_clarke_transform_asm, .-inverse_clarke_transform_asm

    .end
