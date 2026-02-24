/**
 * @file cal_pid.h
 * @brief Position-based PID controller interface
 * 
 * This file defines the data structures and API interface for position-based PID controller.
 * Position-based PID controller calculates control output based on error, output is absolute position value.
 * 
 * Mathematical formula:
 * output = Kp * error + Ki * sum(error) + Kd * (error - prev_error)
 * 
 * Where:
 * - Kp: Proportional gain
 * - Ki: Integral gain
 * - Kd: Derivative gain
 * - error: Current error (setpoint - feedback)
 * - sum(error): Accumulated error (integral term)
 * - prev_error: Previous error
 */

#ifndef CAL_PID_H
#define CAL_PID_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief PID controller configuration parameters structure
 */
typedef struct {
    cal_real_t kp;              /**< Proportional gain */
    cal_real_t ki;              /**< Integral gain */
    cal_real_t kd;              /**< Derivative gain */
    cal_real_t integral_max;    /**< Integral upper limit */
    cal_real_t integral_min;    /**< Integral lower limit */
    cal_real_t output_max;      /**< Output upper limit */
    cal_real_t output_min;      /**< Output lower limit */
} cal_pid_config_t;

/* Note: cal_pid_t is defined in cal_types.h */

/**
 * @brief Initialize position-based PID controller
 * 
 * @param pid PID controller instance pointer
 * @param config PID configuration parameters pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter (e.g., limit range error)
 */
cal_error_t cal_pid_init(cal_pid_t* pid, const cal_pid_config_t* config);

/**
 * @brief Execute position-based PID control calculation
 * 
 * Calculate control output based on setpoint and feedback values.
 * 
 * @param pid PID controller instance pointer
 * @param setpoint Setpoint value (target value)
 * @param feedback Feedback value (current value)
 * @param output Output pointer to store calculation result
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_pid_execute(cal_pid_t* pid, cal_real_t setpoint, 
                            cal_real_t feedback, cal_real_t* output);

/**
 * @brief Reset PID controller state
 * 
 * Clear integral accumulator and previous error, restore controller to initial state.
 * 
 * @param pid PID controller instance pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_pid_reset(cal_pid_t* pid);

/**
 * @brief Set PID proportional gain
 * 
 * @param pid PID controller instance pointer
 * @param kp Proportional gain
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_pid_set_kp(cal_pid_t* pid, cal_real_t kp);

/**
 * @brief Set PID integral gain
 * 
 * @param pid PID controller instance pointer
 * @param ki Integral gain
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_pid_set_ki(cal_pid_t* pid, cal_real_t ki);

/**
 * @brief Set PID derivative gain
 * 
 * @param pid PID controller instance pointer
 * @param kd Derivative gain
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_pid_set_kd(cal_pid_t* pid, cal_real_t kd);

/**
 * @brief Set PID integral limits
 * 
 * @param pid PID controller instance pointer
 * @param min Integral lower limit
 * @param max Integral upper limit
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter (min > max)
 */
cal_error_t cal_pid_set_integral_limits(cal_pid_t* pid, cal_real_t min, cal_real_t max);

/**
 * @brief Set PID output limits
 * 
 * @param pid PID controller instance pointer
 * @param min Output lower limit
 * @param max Output upper limit
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter (min > max)
 */
cal_error_t cal_pid_set_output_limits(cal_pid_t* pid, cal_real_t min, cal_real_t max);

/**
 * @brief Initialize incremental PID controller
 * 
 * Incremental PID controller calculates control output increment instead of absolute value.
 * The output is the change in control signal: Δu(k) = u(k) - u(k-1)
 * 
 * Mathematical formula:
 * Δu(k) = Kp * [e(k) - e(k-1)] + Ki * e(k) + Kd * [e(k) - 2*e(k-1) + e(k-2)]
 * 
 * Where:
 * - e(k): Current error
 * - e(k-1): Previous error
 * - e(k-2): Error from two steps ago
 * 
 * @param pid PID controller instance pointer
 * @param config PID configuration parameters pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter
 */
cal_error_t cal_pid_incremental_init(cal_pid_t* pid, const cal_pid_config_t* config);

/**
 * @brief Execute incremental PID control calculation
 * 
 * Calculate control output increment based on setpoint and feedback values.
 * The output is the increment to be added to the previous control signal.
 * 
 * @param pid PID controller instance pointer
 * @param setpoint Setpoint value (target value)
 * @param feedback Feedback value (current value)
 * @param output_increment Output pointer to store the control increment
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_pid_incremental_execute(cal_pid_t* pid, cal_real_t setpoint, 
                                        cal_real_t feedback, cal_real_t* output_increment);

/**
 * @brief Initialize integral separation PID controller
 * 
 * Integral separation PID controller only activates the integral term when
 * the error is within a certain threshold. This prevents integral windup
 * during large errors and improves system response.
 * 
 * Mathematical formula:
 * - When |error| > separation_threshold:
 *   output = Kp * error + Kd * (error - prev_error)
 * 
 * - When |error| <= separation_threshold:
 *   output = Kp * error + Ki * sum(error) + Kd * (error - prev_error)
 * 
 * @param pid PID controller instance pointer
 * @param config PID configuration parameters pointer
 * @param separation_threshold Error threshold for integral separation (must be >= 0)
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter (negative threshold or invalid limits)
 */
cal_error_t cal_pid_integral_separation_init(cal_pid_t* pid, const cal_pid_config_t* config,
                                             cal_real_t separation_threshold);

/**
 * @brief Execute integral separation PID control calculation
 * 
 * Calculate control output with integral separation logic.
 * The integral term is only active when the error magnitude is below
 * the separation threshold.
 * 
 * @param pid PID controller instance pointer
 * @param setpoint Setpoint value (target value)
 * @param feedback Feedback value (current value)
 * @param output Output pointer to store calculation result
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_pid_integral_separation_execute(cal_pid_t* pid, cal_real_t setpoint,
                                                cal_real_t feedback, cal_real_t* output);

/**
 * @brief Initialize anti-windup PID controller
 * 
 * Anti-windup PID controller prevents integral windup when the control output
 * saturates. This implementation uses the back-calculation method where the
 * integral term is adjusted when output saturation occurs.
 * 
 * Mathematical formula:
 * output_raw = Kp * error + Ki * integral + Kd * (error - prev_error)
 * output = saturate(output_raw, output_min, output_max)
 * 
 * If output is saturated:
 *   integral = integral - Kb * (output_raw - output)
 * 
 * Where:
 * - Kb: Back-calculation gain (anti-windup gain)
 * - output_raw: Unsaturated output
 * - output: Saturated output
 * 
 * @param pid PID controller instance pointer
 * @param config PID configuration parameters pointer
 * @param back_calculation_gain Back-calculation gain for anti-windup (Kb)
 *                              If <= 0, defaults to 1/Ki
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter (invalid limits)
 */
cal_error_t cal_pid_anti_windup_init(cal_pid_t* pid, const cal_pid_config_t* config,
                                     cal_real_t back_calculation_gain);

/**
 * @brief Execute anti-windup PID control calculation
 * 
 * Calculate control output with back-calculation anti-windup.
 * When the output saturates, the integral term is adjusted to prevent windup.
 * 
 * @param pid PID controller instance pointer
 * @param setpoint Setpoint value (target value)
 * @param feedback Feedback value (current value)
 * @param output Output pointer to store calculation result
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_pid_anti_windup_execute(cal_pid_t* pid, cal_real_t setpoint,
                                        cal_real_t feedback, cal_real_t* output);

#ifdef __cplusplus
}
#endif

#endif /* CAL_PID_H */
