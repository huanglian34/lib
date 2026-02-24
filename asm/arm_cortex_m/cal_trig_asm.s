/**
 * @file cal_trig_asm.s
 * @brief ARM Cortex-M assembly optimized trigonometric functions
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This file provides assembly-optimized implementations of trigonometric
 * functions using lookup table with linear interpolation.
 * 
 * Optimizations:
 * - Direct FPU register usage for minimal memory access
 * - Efficient lookup table indexing
 * - Linear interpolation for improved accuracy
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
const_2pi:
    .float 6.28318530717958647692      /* 2*PI */
const_pi_2:
    .float 1.57079632679489661923      /* PI/2 */
const_table_size:
    .word 1024                          /* CAL_SIN_TABLE_SIZE */
const_table_size_float:
    .float 1024.0                       /* CAL_SIN_TABLE_SIZE as float */
const_inv_2pi:
    .float 0.15915494309189533577      /* 1/(2*PI) */
const_zero:
    .float 0.0
const_one:
    .float 1.0

    .section .bss
    .align 2
    .global sin_table_asm
sin_table_asm:
    .space 4096                         /* 1024 floats * 4 bytes */

    .section .data
    .align 2
table_initialized:
    .byte 0

    .text

/**
 * @brief Initialize sine lookup table
 * 
 * C prototype:
 *   cal_error_t cal_trig_asm_init(void);
 * 
 * Returns:
 *   r0 - CAL_OK (0) on success
 * 
 * This function generates a sine lookup table for [0, 2π]
 * by calling the standard library sinf function.
 */
    .global cal_trig_asm_init
    .type cal_trig_asm_init, %function
cal_trig_asm_init:
    push    {r4, r5, lr}
    
    /* Check if already initialized */
    ldr     r4, =table_initialized
    ldrb    r5, [r4]
    cmp     r5, #0
    bne     .Linit_done
    
    /* Load constants */
    ldr     r1, =const_2pi
    vldr.32 s2, [r1]                    /* s2 = 2*PI */
    ldr     r1, =const_table_size_float
    vldr.32 s3, [r1]                    /* s3 = table_size (float) */
    
    /* Calculate angle step: 2*PI / table_size */
    vdiv.f32 s4, s2, s3                 /* s4 = angle_step */
    
    /* Initialize loop counter */
    movs    r5, #0                      /* i = 0 */
    ldr     r1, =const_table_size
    ldr     r2, [r1]                    /* r2 = table_size */
    ldr     r3, =sin_table_asm          /* r3 = table base address */
    
    /* Load zero for initial angle */
    ldr     r1, =const_zero
    vldr.32 s5, [r1]                    /* s5 = current angle = 0 */
    
.Linit_loop:
    /* Call sinf(angle) */
    vmov    s0, s5                      /* s0 = angle (argument) */
    bl      sinf                        /* Call standard library sinf */
    /* Result in s0 */
    
    /* Store result in table */
    vstr.32 s0, [r3, r5, lsl #2]        /* sin_table[i] = sinf(angle) */
    
    /* Increment angle */
    vadd.f32 s5, s5, s4                 /* angle += angle_step */
    
    /* Increment counter */
    adds    r5, r5, #1
    cmp     r5, r2
    blt     .Linit_loop
    
    /* Mark as initialized */
    ldr     r4, =table_initialized
    movs    r5, #1
    strb    r5, [r4]
    
.Linit_done:
    movs    r0, #0                      /* Return CAL_OK */
    pop     {r4, r5, pc}
    
    .size cal_trig_asm_init, .-cal_trig_asm_init


/**
 * @brief Normalize angle to range [0, 2π)
 * 
 * Internal helper function
 * Input: s0 = angle
 * Output: s0 = normalized angle
 * Clobbers: s1, s2, s3
 */
    .type normalize_angle, %function
normalize_angle:
    /* Load constants */
    ldr     r2, =const_2pi
    vldr.32 s1, [r2]                    /* s1 = 2*PI */
    ldr     r2, =const_inv_2pi
    vldr.32 s2, [r2]                    /* s2 = 1/(2*PI) */
    
    /* Calculate: x = x - floor(x / (2*PI)) * (2*PI) */
    vmul.f32 s3, s0, s2                 /* s3 = x / (2*PI) */
    
    /* Convert to integer (floor) */
    vcvt.s32.f32 s3, s3                 /* s3 = floor(x / (2*PI)) as int */
    vcvt.f32.s32 s3, s3                 /* s3 = floor(x / (2*PI)) as float */
    
    /* Calculate remainder */
    vmul.f32 s3, s3, s1                 /* s3 = floor * (2*PI) */
    vsub.f32 s0, s0, s3                 /* s0 = x - floor * (2*PI) */
    
    /* Handle negative angles */
    ldr     r2, =const_zero
    vldr.32 s2, [r2]
    vcmp.f32 s0, s2
    vmrs    apsr_nzcv, fpscr
    bge     .Lnorm_done
    
    /* Add 2*PI if negative */
    vadd.f32 s0, s0, s1
    
.Lnorm_done:
    bx      lr
    
    .size normalize_angle, .-normalize_angle


/**
 * @brief Fast sine function using lookup table - Assembly optimized
 * 
 * C prototype:
 *   cal_real_t cal_sin_asm(cal_real_t x);
 * 
 * Parameters:
 *   s0 - angle in radians
 * 
 * Returns:
 *   s0 - sine of angle
 * 
 * Register usage:
 *   s0 - input angle / output result
 *   s1 - table_size / 2*PI
 *   s2 - index as float
 *   s3 - fractional part
 *   s4 - y0 (table[index0])
 *   s5 - y1 (table[index1])
 *   r0 - index0
 *   r1 - index1
 *   r2 - table base address
 *   r3 - table_size
 */
    .global cal_sin_asm
    .type cal_sin_asm, %function
cal_sin_asm:
    push    {r4, lr}
    
    /* Ensure table is initialized */
    ldr     r4, =table_initialized
    ldrb    r4, [r4]
    cmp     r4, #0
    bne     .Lsin_table_ready
    
    /* Initialize table */
    bl      cal_trig_asm_init
    
.Lsin_table_ready:
    /* Normalize angle to [0, 2π) */
    bl      normalize_angle
    /* s0 now contains normalized angle */
    
    /* Calculate table index: index = angle * table_size / (2*PI) */
    ldr     r2, =const_table_size_float
    vldr.32 s1, [r2]                    /* s1 = table_size */
    ldr     r2, =const_2pi
    vldr.32 s2, [r2]                    /* s2 = 2*PI */
    
    vmul.f32 s2, s0, s1                 /* s2 = angle * table_size */
    ldr     r2, =const_2pi
    vldr.32 s3, [r2]
    vdiv.f32 s2, s2, s3                 /* s2 = angle * table_size / (2*PI) */
    
    /* Get integer index */
    vcvt.u32.f32 s3, s2                 /* s3 = floor(index) as unsigned int */
    vmov    r0, s3                      /* r0 = index0 */
    
    /* Calculate fractional part */
    vcvt.f32.u32 s3, s3                 /* s3 = index0 as float */
    vsub.f32 s3, s2, s3                 /* s3 = frac = index_float - index0 */
    
    /* Calculate index1 = (index0 + 1) % table_size */
    adds    r1, r0, #1                  /* r1 = index0 + 1 */
    ldr     r3, =const_table_size
    ldr     r3, [r3]                    /* r3 = table_size */
    cmp     r1, r3
    blt     .Lsin_no_wrap
    subs    r1, r1, r3                  /* Wrap around */
.Lsin_no_wrap:
    
    /* Load table values */
    ldr     r2, =sin_table_asm          /* r2 = table base */
    vldr.32 s4, [r2, r0, lsl #2]        /* s4 = table[index0] */
    vldr.32 s5, [r2, r1, lsl #2]        /* s5 = table[index1] */
    
    /* Linear interpolation: result = y0 + frac * (y1 - y0) */
    vsub.f32 s5, s5, s4                 /* s5 = y1 - y0 */
    vmul.f32 s5, s5, s3                 /* s5 = frac * (y1 - y0) */
    vadd.f32 s0, s4, s5                 /* s0 = y0 + frac * (y1 - y0) */
    
    pop     {r4, pc}
    
    .size cal_sin_asm, .-cal_sin_asm


/**
 * @brief Fast cosine function using lookup table - Assembly optimized
 * 
 * C prototype:
 *   cal_real_t cal_cos_asm(cal_real_t x);
 * 
 * Parameters:
 *   s0 - angle in radians
 * 
 * Returns:
 *   s0 - cosine of angle
 * 
 * Implementation: cos(x) = sin(x + π/2)
 */
    .global cal_cos_asm
    .type cal_cos_asm, %function
cal_cos_asm:
    push    {lr}
    
    /* Add π/2 to angle */
    ldr     r2, =const_pi_2
    vldr.32 s1, [r2]
    vadd.f32 s0, s0, s1                 /* s0 = x + π/2 */
    
    /* Call sin function */
    bl      cal_sin_asm
    
    pop     {pc}
    
    .size cal_cos_asm, .-cal_cos_asm


/**
 * @brief Fast sine and cosine computation - Assembly optimized
 * 
 * C prototype:
 *   cal_error_t cal_sincos_asm(cal_real_t x, cal_real_t* sin_x, cal_real_t* cos_x);
 * 
 * Parameters:
 *   s0 - angle in radians
 *   r0 - pointer to sin_x output
 *   r1 - pointer to cos_x output
 * 
 * Returns:
 *   r0 - CAL_OK (0) on success, CAL_ERROR_NULL_POINTER (1) if pointers are NULL
 * 
 * This function computes both sine and cosine simultaneously,
 * which is more efficient than calling cal_sin_asm and cal_cos_asm separately.
 */
    .global cal_sincos_asm
    .type cal_sincos_asm, %function
cal_sincos_asm:
    push    {r4, r5, r6, lr}
    
    /* Save pointers */
    mov     r4, r0                      /* r4 = sin_x pointer */
    mov     r5, r1                      /* r5 = cos_x pointer */
    
    /* Parameter validation */
    cbz     r4, .Lsincos_null_error
    cbz     r5, .Lsincos_null_error
    
    /* Save input angle */
    vmov    r6, s0                      /* Save angle in r6 */
    
    /* Ensure table is initialized */
    ldr     r0, =table_initialized
    ldrb    r0, [r0]
    cmp     r0, #0
    bne     .Lsincos_table_ready
    
    /* Initialize table */
    bl      cal_trig_asm_init
    
.Lsincos_table_ready:
    /* Restore angle */
    vmov    s0, r6
    
    /* Normalize angle to [0, 2π) */
    bl      normalize_angle
    /* s0 now contains normalized angle */
    
    /* Calculate sine using lookup table */
    /* Calculate table index: index = angle * table_size / (2*PI) */
    ldr     r0, =const_table_size_float
    vldr.32 s1, [r0]                    /* s1 = table_size */
    ldr     r0, =const_2pi
    vldr.32 s2, [r0]                    /* s2 = 2*PI */
    
    vmul.f32 s2, s0, s1                 /* s2 = angle * table_size */
    ldr     r0, =const_2pi
    vldr.32 s3, [r0]
    vdiv.f32 s2, s2, s3                 /* s2 = angle * table_size / (2*PI) */
    
    /* Get integer index */
    vcvt.u32.f32 s3, s2                 /* s3 = floor(index) */
    vmov    r0, s3                      /* r0 = index0 */
    
    /* Calculate fractional part */
    vcvt.f32.u32 s3, s3                 /* s3 = index0 as float */
    vsub.f32 s3, s2, s3                 /* s3 = frac */
    
    /* Calculate index1 = (index0 + 1) % table_size */
    adds    r1, r0, #1
    ldr     r2, =const_table_size
    ldr     r2, [r2]
    cmp     r1, r2
    blt     .Lsincos_no_wrap_sin
    subs    r1, r1, r2
.Lsincos_no_wrap_sin:
    
    /* Load table values for sine */
    ldr     r2, =sin_table_asm
    vldr.32 s4, [r2, r0, lsl #2]        /* s4 = table[index0] */
    vldr.32 s5, [r2, r1, lsl #2]        /* s5 = table[index1] */
    
    /* Linear interpolation for sine */
    vsub.f32 s5, s5, s4                 /* s5 = y1 - y0 */
    vmul.f32 s5, s5, s3                 /* s5 = frac * (y1 - y0) */
    vadd.f32 s6, s4, s5                 /* s6 = sin result */
    
    /* Store sine result */
    vstr.32 s6, [r4]
    
    /* Calculate cosine using lookup table (offset by π/2) */
    ldr     r0, =const_pi_2
    vldr.32 s1, [r0]
    vadd.f32 s0, s0, s1                 /* angle_cos = angle + π/2 */
    
    /* Wrap if needed */
    ldr     r0, =const_2pi
    vldr.32 s2, [r0]
    vcmp.f32 s0, s2
    vmrs    apsr_nzcv, fpscr
    blt     .Lsincos_no_wrap_angle
    vsub.f32 s0, s0, s2
.Lsincos_no_wrap_angle:
    
    /* Calculate table index for cosine */
    ldr     r0, =const_table_size_float
    vldr.32 s1, [r0]
    vmul.f32 s2, s0, s1
    ldr     r0, =const_2pi
    vldr.32 s3, [r0]
    vdiv.f32 s2, s2, s3
    
    /* Get integer index */
    vcvt.u32.f32 s3, s2
    vmov    r0, s3
    
    /* Calculate fractional part */
    vcvt.f32.u32 s3, s3
    vsub.f32 s3, s2, s3
    
    /* Calculate index1 */
    adds    r1, r0, #1
    ldr     r2, =const_table_size
    ldr     r2, [r2]
    cmp     r1, r2
    blt     .Lsincos_no_wrap_cos
    subs    r1, r1, r2
.Lsincos_no_wrap_cos:
    
    /* Load table values for cosine */
    ldr     r2, =sin_table_asm
    vldr.32 s4, [r2, r0, lsl #2]
    vldr.32 s5, [r2, r1, lsl #2]
    
    /* Linear interpolation for cosine */
    vsub.f32 s5, s5, s4
    vmul.f32 s5, s5, s3
    vadd.f32 s6, s4, s5
    
    /* Store cosine result */
    vstr.32 s6, [r5]
    
    /* Return CAL_OK */
    movs    r0, #0
    pop     {r4, r5, r6, pc}

.Lsincos_null_error:
    /* Return CAL_ERROR_NULL_POINTER (1) */
    movs    r0, #1
    pop     {r4, r5, r6, pc}
    
    .size cal_sincos_asm, .-cal_sincos_asm

    .end
