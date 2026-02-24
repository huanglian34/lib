/**
 * @file cal_speed_loop.h
 * @brief Speed Loop PI Controller
 * 
 * Implements speed loop control with acceleration limiting and 
 * output current limiting
 */

#ifndef CAL_SPEED_LOOP_H
#define CAL_SPEED_LOOP_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Speed loop PI controller parameters structure
 */
typedef struct {
    cal_real_t kp;             /**< Proportional gain */
    cal_real_t ki;             /**< Integral gain */
    
    cal_real_t integral;       /**< Integral accumulator */
    
    cal_real_t integral_max;   /**< Integral limit maximum */
    cal_real_t integral_min;   /**< Integral limit minimum */
    
    cal_real_t output_max;     /**< Output current limit maximum */
    cal_real_t output_min;     /**< Output current limit minimum */
    
    cal_real_t accel_max;      /**< Maximum acceleration limit */
    cal_real_t accel_min;      /**< Minimum acceleration limit (deceleration) */
    
    cal_real_t prev_speed_ref; /**< Previous speed reference (for acceleration limiting) */
    
    cal_real_t sample_time;    /**< Sampling time */
} cal_speed_loop_t;

/**
 * @brief Speed loop controller configuration structure
 */
typedef struct {
    cal_real_t kp;             /**< Proportional gain */
    cal_real_t ki;             /**< Integral gain */
    
    cal_real_t integral_max;   /**< Integral limit maximum */
    cal_real_t integral_min;   /**< Integral limit minimum */
    
    cal_real_t output_max;     /**< Output current limit maximum */
    cal_real_t output_min;     /**< Output current limit minimum */
    
    cal_real_t accel_max;      /**< Maximum acceleration limit (rad/s^2) */
    cal_real_t accel_min;      /**< Minimum acceleration limit (rad/s^2) */
    
    cal_real_t sample_time;    /**< Sampling time */
} cal_speed_loop_config_t;

/**
 * @brief Initialize speed loop PI controller
 * 
 * @param[out] controller Speed loop controller instance pointer
 * @param[in] config Configuration parameters pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter
 */
cal_error_t cal_speed_loop_init(cal_speed_loop_t* controller, 
                                 const cal_speed_loop_config_t* config);

/**
 * @brief Execute speed loop PI control
 * 
 * Implements speed loop control with acceleration limiting and 
 * output current limiting. The acceleration limiting is applied to 
 * the speed reference before calculating the error.
 * 
 * @param[in,out] controller Speed loop controller instance pointer
 * @param[in] speed_ref Speed reference (rad/s)
 * @param[in] speed_feedback Speed feedback (rad/s)
 * @param[out] iq_ref Output q-axis current reference
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_speed_loop_execute(cal_speed_loop_t* controller,
                                    cal_real_t speed_ref,
                                    cal_real_t speed_feedback,
                                    cal_real_t* iq_ref);

/**
 * @brief Reset speed loop PI controller state
 * 
 * @param[in,out] controller Speed loop controller instance pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_speed_loop_reset(cal_speed_loop_t* controller);

/**
 * @brief Set PI parameters
 * 
 * @param[in,out] controller Speed loop controller instance pointer
 * @param[in] kp Proportional gain
 * @param[in] ki Integral gain
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_speed_loop_set_params(cal_speed_loop_t* controller,
                                       cal_real_t kp,
                                       cal_real_t ki);

/**
 * @brief Set output current limits
 * 
 * @param[in,out] controller Speed loop controller instance pointer
 * @param[in] min Minimum output current value
 * @param[in] max Maximum output current value
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter (min >= max)
 */
cal_error_t cal_speed_loop_set_output_limits(cal_speed_loop_t* controller,
                                              cal_real_t min,
                                              cal_real_t max);

/**
 * @brief Set acceleration limits
 * 
 * @param[in,out] controller Speed loop controller instance pointer
 * @param[in] accel_min Minimum acceleration (deceleration) limit (rad/s^2)
 * @param[in] accel_max Maximum acceleration limit (rad/s^2)
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter (accel_min >= accel_max)
 */
cal_error_t cal_speed_loop_set_accel_limits(cal_speed_loop_t* controller,
                                             cal_real_t accel_min,
                                             cal_real_t accel_max);

#ifdef __cplusplus
}
#endif

#endif /* CAL_SPEED_LOOP_H */
