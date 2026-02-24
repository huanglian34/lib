/**
 * @file cal_types.h
 * @brief Core data type definitions for Control Algorithms Library
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_TYPES_H
#define CAL_TYPES_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Floating point precision configuration */
#ifdef CAL_USE_DOUBLE_PRECISION
    typedef double cal_real_t;
#else
    typedef float cal_real_t;
#endif

/**
 * @brief Three-phase quantity structure (abc frame)
 */
typedef struct {
    cal_real_t a;  /**< Phase A value */
    cal_real_t b;  /**< Phase B value */
    cal_real_t c;  /**< Phase C value */
} cal_abc_t;

/**
 * @brief Two-phase stationary frame (αβ frame)
 */
typedef struct {
    cal_real_t alpha;  /**< Alpha axis value */
    cal_real_t beta;   /**< Beta axis value */
} cal_alphabeta_t;

/**
 * @brief Two-phase rotating frame (dq frame)
 */
typedef struct {
    cal_real_t d;  /**< Direct axis value */
    cal_real_t q;  /**< Quadrature axis value */
} cal_dq_t;

/**
 * @brief PID controller parameters and state
 */
typedef struct {
    cal_real_t kp;            /**< Proportional gain */
    cal_real_t ki;            /**< Integral gain */
    cal_real_t kd;            /**< Derivative gain */
    cal_real_t integral;      /**< Integral accumulator */
    cal_real_t prev_error;    /**< Previous error for derivative */
    cal_real_t prev_prev_error; /**< Error from two steps ago (for incremental PID) */
    cal_real_t integral_max;  /**< Integral upper limit */
    cal_real_t integral_min;  /**< Integral lower limit */
    cal_real_t output_max;    /**< Output upper limit */
    cal_real_t output_min;    /**< Output lower limit */
    cal_real_t separation_threshold; /**< Integral separation threshold (for integral separation PID) */
    cal_real_t back_calculation_gain; /**< Back-calculation gain for anti-windup (for anti-windup PID) */
} cal_pid_t;

/**
 * @brief Matrix structure
 */
typedef struct {
    cal_real_t* data;  /**< Pointer to matrix data (row-major order) */
    uint32_t rows;     /**< Number of rows */
    uint32_t cols;     /**< Number of columns */
} cal_matrix_t;

/**
 * @brief Filter state structure
 */
typedef struct {
    cal_real_t* buffer;  /**< Circular buffer for filter history */
    uint32_t size;       /**< Buffer size */
    uint32_t index;      /**< Current buffer index */
    cal_real_t output;   /**< Current filter output */
} cal_filter_state_t;

#ifdef __cplusplus
}
#endif

#endif /* CAL_TYPES_H */
