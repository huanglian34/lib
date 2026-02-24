/**
 * @file cal_config.h
 * @brief Configuration options for Control Algorithms Library
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_CONFIG_H
#define CAL_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ========== Floating Point Precision ========== */
/* Uncomment to use double precision, otherwise single precision is used */
/* #define CAL_USE_DOUBLE_PRECISION */

/* ========== Assembly Optimization ========== */
/* Uncomment to enable assembly optimization */
/* #define CAL_USE_ASM_OPTIMIZATION */

#ifdef CAL_USE_ASM_OPTIMIZATION
    #if defined(__ARM_ARCH_7M__) || defined(__ARM_ARCH_7EM__)
        #define CAL_ASM_CORTEX_M
    #elif defined(__ARM_ARCH_7A__)
        #define CAL_ASM_CORTEX_A
    #elif defined(__riscv)
        #define CAL_ASM_RISCV
    #endif
#endif

/* ========== Mathematical Constants ========== */
#define CAL_PI          3.14159265358979323846
#define CAL_2PI         6.28318530717958647692
#define CAL_PI_2        1.57079632679489661923
#define CAL_PI_4        0.78539816339744830962
#define CAL_SQRT3       1.73205080756887729352
#define CAL_SQRT3_2     0.86602540378443864676
#define CAL_1_SQRT3     0.57735026918962576450
#define CAL_2_SQRT3     1.15470053837925152901
#define CAL_SQRT2       1.41421356237309504880
#define CAL_1_SQRT2     0.70710678118654752440

/* ========== Lookup Table Configuration ========== */
#define CAL_SIN_TABLE_SIZE  1024  /**< Sine lookup table size */

/* ========== Matrix Configuration ========== */
#define CAL_MAX_MATRIX_SIZE  16   /**< Maximum matrix dimension */

/* ========== Filter Configuration ========== */
#define CAL_MAX_FILTER_ORDER  8   /**< Maximum filter order */

/* ========== Numerical Thresholds ========== */
#ifdef CAL_USE_DOUBLE_PRECISION
    #define CAL_EPSILON     1e-10  /**< Small value threshold for double precision */
    #define CAL_REAL_MAX    1e308  /**< Maximum value for double precision */
#else
    #define CAL_EPSILON     1e-6f  /**< Small value threshold for single precision */
    #define CAL_REAL_MAX    1e38f  /**< Maximum value for single precision */
#endif

/* ========== Utility Macros ========== */
#ifdef CAL_USE_DOUBLE_PRECISION
    #define CAL_ABS(x)      fabs(x)   /**< Absolute value for double precision */
    #define CAL_SQRT(x)     sqrt(x)   /**< Square root for double precision */
#else
    #define CAL_ABS(x)      fabsf(x)  /**< Absolute value for single precision */
    #define CAL_SQRT(x)     sqrtf(x)  /**< Square root for single precision */
#endif

#ifdef __cplusplus
}
#endif

#endif /* CAL_CONFIG_H */
