/**
 * @file cal_svpwm_asm.s
 * @brief ARM Cortex-M assembly optimized SVPWM implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This file provides assembly-optimized implementations of SVPWM algorithms
 * for ARM Cortex-M processors with FPU (Floating Point Unit).
 * 
 * Optimizations:
 * - Direct FPU register usage for minimal memory access
 * - Optimized sector determination using efficient comparisons
 * - Branch table for duty cycle calculation
 * - Reduced function call overhead
 * - Instruction pipelining for better performance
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
const_sqrt3_2:
    .float 0.86602540378443864676  /* sqrt(3)/2 */
const_neg_sqrt3_2:
    .float -0.86602540378443864676 /* -sqrt(3)/2 */
const_0_5_svpwm:
    .float 0.5                      /* 0.5 */
const_neg_0_5:
    .float -0.5                     /* -0.5 */
const_zero:
    .float 0.0                      /* 0.0 */

/* Sector lookup table */
    .align 2
sector_map:
    .byte 0, 2, 6, 1, 4, 3, 5, 0

    .text

/**
 * @brief Determine the sector of voltage vector - Assembly optimized
 * 
 * C prototype:
 *   cal_error_t cal_svpwm_get_sector_asm(const cal_alphabeta_t* alphabeta, uint8_t* sector);
 * 
 * Parameters:
 *   r0 - pointer to cal_alphabeta_t input (alphabeta->alpha, alphabeta->beta)
 *   r1 - pointer to uint8_t output (sector)
 * 
 * Returns:
 *   r0 - CAL_OK (0) on success, error code otherwise
 * 
 * Algorithm:
 *   u_ref1 = vbeta
 *   u_ref2 = -sqrt(3)/2 * valpha - 0.5 * vbeta
 *   u_ref3 = sqrt(3)/2 * valpha - 0.5 * vbeta
 *   
 *   n = 0
 *   if (u_ref1 > 0) n += 4
 *   if (u_ref2 > 0) n += 2
 *   if (u_ref3 > 0) n += 1
 *   sector = sector_map[n]
 * 
 * Register usage:
 *   s0 - valpha (alphabeta->alpha)
 *   s1 - vbeta (alphabeta->beta)
 *   s2 - u_ref1
 *   s3 - u_ref2
 *   s4 - u_ref3
 *   s5 - constant sqrt(3)/2
 *   s6 - constant -0.5
 *   s7 - constant 0.0 for comparison
 *   r2 - n (sector index)
 *   r3 - temporary
 */
    .global cal_svpwm_get_sector_asm
    .type cal_svpwm_get_sector_asm, %function
cal_svpwm_get_sector_asm:
    /* Parameter validation - check for NULL pointers */
    cbz     r0, .Lsector_null_error     /* if (alphabeta == NULL) return error */
    cbz     r1, .Lsector_null_error     /* if (sector == NULL) return error */
    
    /* Load constants */
    ldr     r3, =const_sqrt3_2
    vldr.32 s5, [r3]                    /* s5 = sqrt(3)/2 */
    ldr     r3, =const_neg_0_5
    vldr.32 s6, [r3]                    /* s6 = -0.5 */
    ldr     r3, =const_zero
    vldr.32 s7, [r3]                    /* s7 = 0.0 */
    
    /* Load input values */
    vldr.32 s0, [r0, #0]                /* s0 = valpha */
    vldr.32 s1, [r0, #4]                /* s1 = vbeta */
    
    /* Calculate u_ref1 = vbeta */
    vmov.f32 s2, s1                     /* s2 = vbeta */
    
    /* Calculate u_ref2 = -sqrt(3)/2 * valpha - 0.5 * vbeta */
    ldr     r3, =const_neg_sqrt3_2
    vldr.32 s3, [r3]                    /* s3 = -sqrt(3)/2 */
    vmul.f32 s3, s3, s0                 /* s3 = -sqrt(3)/2 * valpha */
    vmul.f32 s4, s6, s1                 /* s4 = -0.5 * vbeta */
    vadd.f32 s3, s3, s4                 /* s3 = u_ref2 */
    
    /* Calculate u_ref3 = sqrt(3)/2 * valpha - 0.5 * vbeta */
    vmul.f32 s4, s5, s0                 /* s4 = sqrt(3)/2 * valpha */
    vmul.f32 s5, s6, s1                 /* s5 = -0.5 * vbeta */
    vadd.f32 s4, s4, s5                 /* s4 = u_ref3 */
    
    /* Initialize n = 0 */
    movs    r2, #0                      /* r2 = n = 0 */
    
    /* if (u_ref1 > 0) n += 4 */
    vcmp.f32 s2, s7                     /* compare u_ref1 with 0.0 */
    vmrs    APSR_nzcv, FPSCR            /* transfer FP flags to ARM flags */
    ble     .Lcheck_ref2                /* if u_ref1 <= 0, skip */
    adds    r2, r2, #4                  /* n += 4 */
    
.Lcheck_ref2:
    /* if (u_ref2 > 0) n += 2 */
    vcmp.f32 s3, s7                     /* compare u_ref2 with 0.0 */
    vmrs    APSR_nzcv, FPSCR            /* transfer FP flags to ARM flags */
    ble     .Lcheck_ref3                /* if u_ref2 <= 0, skip */
    adds    r2, r2, #2                  /* n += 2 */
    
.Lcheck_ref3:
    /* if (u_ref3 > 0) n += 1 */
    vcmp.f32 s4, s7                     /* compare u_ref3 with 0.0 */
    vmrs    APSR_nzcv, FPSCR            /* transfer FP flags to ARM flags */
    ble     .Llookup_sector             /* if u_ref3 <= 0, skip */
    adds    r2, r2, #1                  /* n += 1 */
    
.Llookup_sector:
    /* sector = sector_map[n] */
    ldr     r3, =sector_map
    ldrb    r2, [r3, r2]                /* r2 = sector_map[n] */
    
    /* Validate sector (1-6) */
    cmp     r2, #1
    blt     .Lsector_invalid            /* if sector < 1, error */
    cmp     r2, #6
    bgt     .Lsector_invalid            /* if sector > 6, error */
    
    /* Store result */
    strb    r2, [r1]                    /* *sector = r2 */
    
    /* Return CAL_OK (0) */
    movs    r0, #0
    bx      lr

.Lsector_null_error:
    /* Return CAL_ERROR_NULL_POINTER (1) */
    movs    r0, #1
    bx      lr

.Lsector_invalid:
    /* Return CAL_ERROR_INVALID_PARAM (2) */
    movs    r0, #2
    bx      lr

    .size cal_svpwm_get_sector_asm, .-cal_svpwm_get_sector_asm


/**
 * @brief Calculate duty cycles from action times - Assembly optimized
 * 
 * C prototype:
 *   cal_error_t cal_svpwm_calc_duty_asm(uint8_t sector, cal_real_t t1, 
 *                                        cal_real_t t2, cal_real_t t0, cal_abc_t* duty);
 * 
 * Parameters:
 *   r0 - sector (1-6)
 *   s0 - t1 (action time for first vector)
 *   s1 - t2 (action time for second vector)
 *   s2 - t0 (action time for zero vector)
 *   r1 - pointer to cal_abc_t output (duty->a, duty->b, duty->c)
 * 
 * Returns:
 *   r0 - CAL_OK (0) on success, error code otherwise
 * 
 * Algorithm:
 *   ts = t1 + t2 + t0
 *   t0_half = t0 * 0.5
 *   
 *   Based on sector, calculate ta, tb, tc:
 *   Sector 1: ta = t0_half + t1 + t2, tb = t0_half + t2, tc = t0_half
 *   Sector 2: ta = t0_half + t1, tb = t0_half + t1 + t2, tc = t0_half
 *   Sector 3: ta = t0_half, tb = t0_half + t1 + t2, tc = t0_half + t2
 *   Sector 4: ta = t0_half, tb = t0_half + t1, tc = t0_half + t1 + t2
 *   Sector 5: ta = t0_half + t2, tb = t0_half, tc = t0_half + t1 + t2
 *   Sector 6: ta = t0_half + t1 + t2, tb = t0_half, tc = t0_half + t1
 *   
 *   duty->a = ta / ts
 *   duty->b = tb / ts
 *   duty->c = tc / ts
 * 
 * Register usage:
 *   s0 - t1
 *   s1 - t2
 *   s2 - t0
 *   s3 - ts (t1 + t2 + t0)
 *   s4 - t0_half
 *   s5 - ta
 *   s6 - tb
 *   s7 - tc
 *   s8 - constant 0.5
 *   r2 - saved duty pointer
 *   r3 - sector (adjusted for branch table)
 */
    .global cal_svpwm_calc_duty_asm
    .type cal_svpwm_calc_duty_asm, %function
cal_svpwm_calc_duty_asm:
    /* Parameter validation */
    cbz     r1, .Lduty_null_error       /* if (duty == NULL) return error */
    
    /* Validate sector (1-6) */
    cmp     r0, #1
    blt     .Lduty_invalid_sector       /* if sector < 1, error */
    cmp     r0, #6
    bgt     .Lduty_invalid_sector       /* if sector > 6, error */
    
    /* Save duty pointer */
    mov     r2, r1                      /* r2 = duty pointer */
    
    /* Load constant 0.5 */
    ldr     r3, =const_0_5_svpwm
    vldr.32 s8, [r3]                    /* s8 = 0.5 */
    
    /* Calculate ts = t1 + t2 + t0 */
    vadd.f32 s3, s0, s1                 /* s3 = t1 + t2 */
    vadd.f32 s3, s3, s2                 /* s3 = t1 + t2 + t0 = ts */
    
    /* Check for division by zero */
    ldr     r3, =const_zero
    vldr.32 s9, [r3]                    /* s9 = 0.0 */
    vcmp.f32 s3, s9                     /* compare ts with 0.0 */
    vmrs    APSR_nzcv, FPSCR            /* transfer FP flags to ARM flags */
    ble     .Lduty_div_zero             /* if ts <= 0, error */
    
    /* Calculate t0_half = t0 * 0.5 */
    vmul.f32 s4, s2, s8                 /* s4 = t0 * 0.5 */
    
    /* Branch to sector-specific calculation */
    /* Adjust sector to 0-based index for branch table */
    subs    r3, r0, #1                  /* r3 = sector - 1 (0-5) */
    
    /* Use TBB (Table Branch Byte) for efficient branching */
    tbb     [pc, r3]
.Lbranch_table:
    .byte   (.Lsector1 - .Lbranch_table) / 2
    .byte   (.Lsector2 - .Lbranch_table) / 2
    .byte   (.Lsector3 - .Lbranch_table) / 2
    .byte   (.Lsector4 - .Lbranch_table) / 2
    .byte   (.Lsector5 - .Lbranch_table) / 2
    .byte   (.Lsector6 - .Lbranch_table) / 2
    .align 2

.Lsector1:
    /* Sector 1: ta = t0_half + t1 + t2, tb = t0_half + t2, tc = t0_half */
    vadd.f32 s5, s4, s0                 /* s5 = t0_half + t1 */
    vadd.f32 s5, s5, s1                 /* s5 = t0_half + t1 + t2 = ta */
    vadd.f32 s6, s4, s1                 /* s6 = t0_half + t2 = tb */
    vmov.f32 s7, s4                     /* s7 = t0_half = tc */
    b       .Lcalc_duty

.Lsector2:
    /* Sector 2: ta = t0_half + t1, tb = t0_half + t1 + t2, tc = t0_half */
    vadd.f32 s5, s4, s0                 /* s5 = t0_half + t1 = ta */
    vadd.f32 s6, s4, s0                 /* s6 = t0_half + t1 */
    vadd.f32 s6, s6, s1                 /* s6 = t0_half + t1 + t2 = tb */
    vmov.f32 s7, s4                     /* s7 = t0_half = tc */
    b       .Lcalc_duty

.Lsector3:
    /* Sector 3: ta = t0_half, tb = t0_half + t1 + t2, tc = t0_half + t2 */
    vmov.f32 s5, s4                     /* s5 = t0_half = ta */
    vadd.f32 s6, s4, s0                 /* s6 = t0_half + t1 */
    vadd.f32 s6, s6, s1                 /* s6 = t0_half + t1 + t2 = tb */
    vadd.f32 s7, s4, s1                 /* s7 = t0_half + t2 = tc */
    b       .Lcalc_duty

.Lsector4:
    /* Sector 4: ta = t0_half, tb = t0_half + t1, tc = t0_half + t1 + t2 */
    vmov.f32 s5, s4                     /* s5 = t0_half = ta */
    vadd.f32 s6, s4, s0                 /* s6 = t0_half + t1 = tb */
    vadd.f32 s7, s4, s0                 /* s7 = t0_half + t1 */
    vadd.f32 s7, s7, s1                 /* s7 = t0_half + t1 + t2 = tc */
    b       .Lcalc_duty

.Lsector5:
    /* Sector 5: ta = t0_half + t2, tb = t0_half, tc = t0_half + t1 + t2 */
    vadd.f32 s5, s4, s1                 /* s5 = t0_half + t2 = ta */
    vmov.f32 s6, s4                     /* s6 = t0_half = tb */
    vadd.f32 s7, s4, s0                 /* s7 = t0_half + t1 */
    vadd.f32 s7, s7, s1                 /* s7 = t0_half + t1 + t2 = tc */
    b       .Lcalc_duty

.Lsector6:
    /* Sector 6: ta = t0_half + t1 + t2, tb = t0_half, tc = t0_half + t1 */
    vadd.f32 s5, s4, s0                 /* s5 = t0_half + t1 */
    vadd.f32 s5, s5, s1                 /* s5 = t0_half + t1 + t2 = ta */
    vmov.f32 s6, s4                     /* s6 = t0_half = tb */
    vadd.f32 s7, s4, s0                 /* s7 = t0_half + t1 = tc */
    /* Fall through to .Lcalc_duty */

.Lcalc_duty:
    /* Calculate duty cycles: duty = t / ts */
    vdiv.f32 s5, s5, s3                 /* s5 = ta / ts */
    vdiv.f32 s6, s6, s3                 /* s6 = tb / ts */
    vdiv.f32 s7, s7, s3                 /* s7 = tc / ts */
    
    /* Store results */
    vstr.32 s5, [r2, #0]                /* duty->a = s5 */
    vstr.32 s6, [r2, #4]                /* duty->b = s6 */
    vstr.32 s7, [r2, #8]                /* duty->c = s7 */
    
    /* Return CAL_OK (0) */
    movs    r0, #0
    bx      lr

.Lduty_null_error:
    /* Return CAL_ERROR_NULL_POINTER (1) */
    movs    r0, #1
    bx      lr

.Lduty_invalid_sector:
    /* Return CAL_ERROR_INVALID_PARAM (2) */
    movs    r0, #2
    bx      lr

.Lduty_div_zero:
    /* Return CAL_ERROR_DIVISION_BY_ZERO (3) */
    movs    r0, #3
    bx      lr

    .size cal_svpwm_calc_duty_asm, .-cal_svpwm_calc_duty_asm

    .end
