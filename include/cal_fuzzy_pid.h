/**
 * @file cal_fuzzy_pid.h
 * @brief Fuzzy PID controller interface
 * 
 * This file defines the data structures and API interface for fuzzy PID controller.
 * Fuzzy PID controller uses fuzzy logic to adaptively adjust PID parameters based on
 * error and error rate, providing better performance for nonlinear systems.
 * 
 * The fuzzy PID controller consists of three main stages:
 * 1. Fuzzification: Convert crisp inputs (error, error_rate) to fuzzy values
 * 2. Fuzzy Inference: Apply fuzzy rules to determine parameter adjustments
 * 3. Defuzzification: Convert fuzzy outputs to crisp parameter adjustments
 * 
 * Fuzzy membership functions:
 * - NB (Negative Big)
 * - NM (Negative Medium)
 * - NS (Negative Small)
 * - ZO (Zero)
 * - PS (Positive Small)
 * - PM (Positive Medium)
 * - PB (Positive Big)
 */

#ifndef CAL_FUZZY_PID_H
#define CAL_FUZZY_PID_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Fuzzy membership function types
 */
typedef enum {
    CAL_FUZZY_NB = 0,  /**< Negative Big */
    CAL_FUZZY_NM,      /**< Negative Medium */
    CAL_FUZZY_NS,      /**< Negative Small */
    CAL_FUZZY_ZO,      /**< Zero */
    CAL_FUZZY_PS,      /**< Positive Small */
    CAL_FUZZY_PM,      /**< Positive Medium */
    CAL_FUZZY_PB,      /**< Positive Big */
    CAL_FUZZY_MF_COUNT /**< Total number of membership functions */
} cal_fuzzy_mf_t;

/**
 * @brief Fuzzy PID controller configuration
 */
typedef struct {
    cal_real_t kp_base;         /**< Base proportional gain */
    cal_real_t ki_base;         /**< Base integral gain */
    cal_real_t kd_base;         /**< Base derivative gain */
    cal_real_t error_max;       /**< Maximum error for normalization */
    cal_real_t error_rate_max;  /**< Maximum error rate for normalization */
    cal_real_t output_max;      /**< Output upper limit */
    cal_real_t output_min;      /**< Output lower limit */
} cal_fuzzy_pid_config_t;

/**
 * @brief Fuzzy PID controller state
 */
typedef struct {
    cal_real_t kp_base;         /**< Base proportional gain */
    cal_real_t ki_base;         /**< Base integral gain */
    cal_real_t kd_base;         /**< Base derivative gain */
    cal_real_t kp;              /**< Current proportional gain */
    cal_real_t ki;              /**< Current integral gain */
    cal_real_t kd;              /**< Current derivative gain */
    cal_real_t error_max;       /**< Maximum error for normalization */
    cal_real_t error_rate_max;  /**< Maximum error rate for normalization */
    cal_real_t output_max;      /**< Output upper limit */
    cal_real_t output_min;      /**< Output lower limit */
    cal_real_t integral;        /**< Integral accumulator */
    cal_real_t prev_error;      /**< Previous error */
} cal_fuzzy_pid_t;

/**
 * @brief Initialize fuzzy PID controller
 * 
 * @param fuzzy_pid Fuzzy PID controller instance pointer
 * @param config Fuzzy PID configuration parameters pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter
 */
cal_error_t cal_fuzzy_pid_init(cal_fuzzy_pid_t* fuzzy_pid, const cal_fuzzy_pid_config_t* config);

/**
 * @brief Execute fuzzy PID control calculation
 * 
 * @param fuzzy_pid Fuzzy PID controller instance pointer
 * @param setpoint Setpoint value (target value)
 * @param feedback Feedback value (current value)
 * @param output Output pointer to store calculation result
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_fuzzy_pid_execute(cal_fuzzy_pid_t* fuzzy_pid, cal_real_t setpoint,
                                  cal_real_t feedback, cal_real_t* output);

/**
 * @brief Reset fuzzy PID controller state
 * 
 * @param fuzzy_pid Fuzzy PID controller instance pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_fuzzy_pid_reset(cal_fuzzy_pid_t* fuzzy_pid);

#ifdef __cplusplus
}
#endif

#endif /* CAL_FUZZY_PID_H */
