/**
 * @file cal_trig_asm.c
 * @brief C wrapper for ARM assembly trigonometric functions
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_trig_asm.h"

/* External assembly functions */
extern cal_error_t cal_trig_asm_init(void);
extern cal_real_t cal_sin_asm(cal_real_t x);
extern cal_real_t cal_cos_asm(cal_real_t x);
extern cal_error_t cal_sincos_asm(cal_real_t x, cal_real_t* sin_x, cal_real_t* cos_x);

/* C wrappers simply call the assembly implementations */
/* These are provided for clarity and to ensure proper linkage */
