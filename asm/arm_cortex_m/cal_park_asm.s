/**
 * @file cal_park_asm.s
 * @brief ARM Cortex-M assembly optimized Park transform implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This file provides assembly-optimized implementations of Park transform
 * for ARM Cortex-M processors with FPU (Floating Point Unit).
 * 
 * Optimizations:
 * - Direct FPU register usage for minimal memory access
 * - Instruction pipelining for better performance
 * - Reduced function call overhead
 * - Efficient trigonometric function calls
 * 
 * Target: ARM Cortex-M4/M7 with FPU (VFPv4)
 */

    .syntax unified
    .cpu cortex-m4
    .fpu fpv4-sp-d16
    .thumb
    .text
    .align 2

/**
 * @brief Forward Park transform (alpha-beta -> dq) - Assembly optimized
 * 
 * C prototype:
 *   cal_error_t park_transform_asm(const cal_alphabeta_t* alphabeta, cal_real_t theta, cal_dq_t* dq);
 * 
 * Parameters:
 *   r0 - pointer to cal_alphabeta_t input (alphabeta->alpha, alphabeta->beta)
 *   s0 - theta (rotor electrical angle in radians)
 *   r1 - pointer to cal_dq_t output (dq->d, dq->q)
 * 
 * Returns:
 *   r0 - CAL_OK (0) on success, error code otherwise
 * 
 * Mathematical formulas:
 *   Id =  I_alpha * cos(theta) + I_beta * sin(theta)
 *   Iq = -I_alpha * sin(theta) + I_beta * cos(theta)
 * 
 * Register usage:
 *   s0 - theta (input)
 *   s1 - alphabeta->alpha
 *   s2 - alphabeta->beta
 *   s3 - cos(theta)
 *   s4 - sin(theta)
 *   s5 - temporary for Id calculation
 *   s6 - temporary for Iq calculation
 *   r4 - saved dq pointer
 *   r5 - saved alphabeta pointer
 */
    .global park_transform_asm
    .type park_transform_asm, %function
park_transform_asm:
    /* Save registers */
    push    {r4, r5, lr}
    
    /* Parameter validation - check for NULL pointers */
    cbz     r0, .Lpark_null_error       /* if (alphabeta == NULL) return error */
    cbz     r1, .Lpark_null_error       /* if (dq == NULL) return error */
    
    /* Save pointers */
    mov     r5, r0                      /* r5 = alphabeta pointer */
    mov     r4, r1                      /* r4 = dq pointer */
    
    /* Load input values from alphabeta structure */
    vldr.32 s1, [r5, #0]                /* s1 = alphabeta->alpha */
    vldr.32 s2, [r5, #4]                /* s2 = alphabeta->beta */
    
    /* theta is already in s0 */
    /* Calculate cos(theta) - call cosf */
    vmov    r0, s0                      /* Move theta to r0 for function call */
    bl      cosf                        /* Call cosf(theta) */
    vmov    s3, r0                      /* s3 = cos(theta) */
    
    /* Calculate sin(theta) - call sinf */
    vmov    r0, s0                      /* Move theta to r0 for function call */
    bl      sinf                        /* Call sinf(theta) */
    vmov    s4, r0                      /* s4 = sin(theta) */
    
    /* Calculate Id = I_alpha * cos(theta) + I_beta * sin(theta) */
    vmul.f32 s5, s1, s3                 /* s5 = I_alpha * cos(theta) */
    vmul.f32 s6, s2, s4                 /* s6 = I_beta * sin(theta) */
    vadd.f32 s5, s5, s6                 /* s5 = I_alpha * cos(theta) + I_beta * sin(theta) */
    vstr.32 s5, [r4, #0]                /* dq->d = s5 */
    
    /* Calculate Iq = -I_alpha * sin(theta) + I_beta * cos(theta) */
    vmul.f32 s5, s1, s4                 /* s5 = I_alpha * sin(theta) */
    vneg.f32 s5, s5                     /* s5 = -I_alpha * sin(theta) */
    vmul.f32 s6, s2, s3                 /* s6 = I_beta * cos(theta) */
    vadd.f32 s5, s5, s6                 /* s5 = -I_alpha * sin(theta) + I_beta * cos(theta) */
    vstr.32 s5, [r4, #4]                /* dq->q = s5 */
    
    /* Return CAL_OK (0) */
    movs    r0, #0
    pop     {r4, r5, pc}

.Lpark_null_error:
    /* Return CAL_ERROR_NULL_POINTER (1) */
    movs    r0, #1
    pop     {r4, r5, pc}

    .size park_transform_asm, .-park_transform_asm


/**
 * @brief Inverse Park transform (dq -> alpha-beta) - Assembly optimized
 * 
 * C prototype:
 *   cal_error_t inverse_park_transform_asm(const cal_dq_t* dq, cal_real_t theta, cal_alphabeta_t* alphabeta);
 * 
 * Parameters:
 *   r0 - pointer to cal_dq_t input (dq->d, dq->q)
 *   s0 - theta (rotor electrical angle in radians)
 *   r1 - pointer to cal_alphabeta_t output (alphabeta->alpha, alphabeta->beta)
 * 
 * Returns:
 *   r0 - CAL_OK (0) on success, error code otherwise
 * 
 * Mathematical formulas:
 *   I_alpha = Id * cos(theta) - Iq * sin(theta)
 *   I_beta  = Id * sin(theta) + Iq * cos(theta)
 * 
 * Register usage:
 *   s0 - theta (input)
 *   s1 - dq->d
 *   s2 - dq->q
 *   s3 - cos(theta)
 *   s4 - sin(theta)
 *   s5 - temporary for I_alpha calculation
 *   s6 - temporary for I_beta calculation
 *   r4 - saved alphabeta pointer
 *   r5 - saved dq pointer
 */
    .global inverse_park_transform_asm
    .type inverse_park_transform_asm, %function
inverse_park_transform_asm:
    /* Save registers */
    push    {r4, r5, lr}
    
    /* Parameter validation - check for NULL pointers */
    cbz     r0, .Linv_park_null_error   /* if (dq == NULL) return error */
    cbz     r1, .Linv_park_null_error   /* if (alphabeta == NULL) return error */
    
    /* Save pointers */
    mov     r5, r0                      /* r5 = dq pointer */
    mov     r4, r1                      /* r4 = alphabeta pointer */
    
    /* Load input values from dq structure */
    vldr.32 s1, [r5, #0]                /* s1 = dq->d */
    vldr.32 s2, [r5, #4]                /* s2 = dq->q */
    
    /* theta is already in s0 */
    /* Calculate cos(theta) - call cosf */
    vmov    r0, s0                      /* Move theta to r0 for function call */
    bl      cosf                        /* Call cosf(theta) */
    vmov    s3, r0                      /* s3 = cos(theta) */
    
    /* Calculate sin(theta) - call sinf */
    vmov    r0, s0                      /* Move theta to r0 for function call */
    bl      sinf                        /* Call sinf(theta) */
    vmov    s4, r0                      /* s4 = sin(theta) */
    
    /* Calculate I_alpha = Id * cos(theta) - Iq * sin(theta) */
    vmul.f32 s5, s1, s3                 /* s5 = Id * cos(theta) */
    vmul.f32 s6, s2, s4                 /* s6 = Iq * sin(theta) */
    vsub.f32 s5, s5, s6                 /* s5 = Id * cos(theta) - Iq * sin(theta) */
    vstr.32 s5, [r4, #0]                /* alphabeta->alpha = s5 */
    
    /* Calculate I_beta = Id * sin(theta) + Iq * cos(theta) */
    vmul.f32 s5, s1, s4                 /* s5 = Id * sin(theta) */
    vmul.f32 s6, s2, s3                 /* s6 = Iq * cos(theta) */
    vadd.f32 s5, s5, s6                 /* s5 = Id * sin(theta) + Iq * cos(theta) */
    vstr.32 s5, [r4, #4]                /* alphabeta->beta = s5 */
    
    /* Return CAL_OK (0) */
    movs    r0, #0
    pop     {r4, r5, pc}

.Linv_park_null_error:
    /* Return CAL_ERROR_NULL_POINTER (1) */
    movs    r0, #1
    pop     {r4, r5, pc}

    .size inverse_park_transform_asm, .-inverse_park_transform_asm

    .end
