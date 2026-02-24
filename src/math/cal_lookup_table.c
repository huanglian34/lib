/**
 * @file cal_lookup_table.c
 * @brief Implementation of lookup table based trigonometric functions
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_lookup_table.h"
#include <math.h>

/* Static sine lookup table */
static cal_real_t sin_table[CAL_SIN_TABLE_SIZE];
static bool table_initialized = false;

/**
 * @brief Normalize angle to range [0, 2π)
 * @param x Angle in radians
 * @return Normalized angle
 */
static cal_real_t normalize_angle(cal_real_t x) {
    /* Reduce angle to [0, 2π) range */
    x = (cal_real_t)fmod((double)x, CAL_2PI);
    if (x < 0.0) {
        x += (cal_real_t)CAL_2PI;
    }
    return x;
}

cal_error_t cal_lookup_table_init(void) {
    /* Generate sine lookup table for [0, 2π] */
    for (uint32_t i = 0; i < CAL_SIN_TABLE_SIZE; i++) {
        cal_real_t angle = (cal_real_t)i * (cal_real_t)CAL_2PI / (cal_real_t)CAL_SIN_TABLE_SIZE;
        sin_table[i] = (cal_real_t)sin((double)angle);
    }
    
    table_initialized = true;
    return CAL_OK;
}

cal_real_t cal_sin_lut(cal_real_t x) {
    /* Initialize table if not already done */
    if (!table_initialized) {
        cal_lookup_table_init();
    }
    
    /* Normalize angle to [0, 2π) */
    x = normalize_angle(x);
    
    /* Calculate table index with fractional part */
    cal_real_t index_float = x * (cal_real_t)CAL_SIN_TABLE_SIZE / (cal_real_t)CAL_2PI;
    uint32_t index0 = (uint32_t)index_float;
    uint32_t index1 = (index0 + 1) % CAL_SIN_TABLE_SIZE;
    
    /* Calculate interpolation factor */
    cal_real_t frac = index_float - (cal_real_t)index0;
    
    /* Linear interpolation between two table entries */
    cal_real_t y0 = sin_table[index0];
    cal_real_t y1 = sin_table[index1];
    
    return y0 + frac * (y1 - y0);
}

cal_real_t cal_cos_lut(cal_real_t x) {
    /* cos(x) = sin(x + π/2) */
    return cal_sin_lut(x + (cal_real_t)CAL_PI_2);
}

cal_error_t cal_sincos_lut(cal_real_t x, cal_real_t* sin_x, cal_real_t* cos_x) {
    /* Check for null pointers */
    if (sin_x == NULL || cos_x == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Initialize table if not already done */
    if (!table_initialized) {
        cal_lookup_table_init();
    }
    
    /* Normalize angle to [0, 2π) */
    x = normalize_angle(x);
    
    /* Calculate sine using lookup table */
    cal_real_t index_float = x * (cal_real_t)CAL_SIN_TABLE_SIZE / (cal_real_t)CAL_2PI;
    uint32_t index0 = (uint32_t)index_float;
    uint32_t index1 = (index0 + 1) % CAL_SIN_TABLE_SIZE;
    cal_real_t frac = index_float - (cal_real_t)index0;
    
    cal_real_t y0_sin = sin_table[index0];
    cal_real_t y1_sin = sin_table[index1];
    *sin_x = y0_sin + frac * (y1_sin - y0_sin);
    
    /* Calculate cosine using lookup table (offset by π/2) */
    cal_real_t x_cos = x + (cal_real_t)CAL_PI_2;
    if (x_cos >= (cal_real_t)CAL_2PI) {
        x_cos -= (cal_real_t)CAL_2PI;
    }
    
    index_float = x_cos * (cal_real_t)CAL_SIN_TABLE_SIZE / (cal_real_t)CAL_2PI;
    index0 = (uint32_t)index_float;
    index1 = (index0 + 1) % CAL_SIN_TABLE_SIZE;
    frac = index_float - (cal_real_t)index0;
    
    cal_real_t y0_cos = sin_table[index0];
    cal_real_t y1_cos = sin_table[index1];
    *cos_x = y0_cos + frac * (y1_cos - y0_cos);
    
    return CAL_OK;
}
