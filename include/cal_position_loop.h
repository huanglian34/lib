/**
 * @file cal_position_loop.h
 * @brief Position Loop PID Controller
 * 
 * Implements position loop control with position error limiting and 
 * output speed limiting
 */

#ifndef CAL_POSITION_LOOP_H
#define CAL_POSITION_LOOP_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Position loop PID controller parameters structure
 */
typedef struct {
    cal_real_t kp;             /**< Proportional gain */
    cal_real_t ki;             /**< Integral gain */
    cal_real_t kd;             /**< Derivative gain */
    
    cal_real_t integral;       /**< Integral accumulator */
    cal_real_t prev_error;     /**< Previous error (for derivative calculation) */
    
    cal_real_t integral_max;   /**< Integral limit maximum */
    cal_real_t integral_min;   /**< Integral limit minimum */
    
    cal_real_t error_max;      /**< Position error limit maximum */
    cal_real_t error_min;      /**< Position error limit minimum */
    
    cal_real_t output_max;     /**< Output speed limit maximum */
    cal_real_t output_min;     /**< Output speed limit minimum */
    
    cal_real_t sample_time;    /**< Sampling time */
} cal_position_loop_t;

/**
 * @brief Position loop controller configuration structure
 */
typedef struct {
    cal_real_t kp;             /**< Proportional gain */
    cal_real_t ki;             /**< Integral gain */
    cal_real_t kd;             /**< Derivative gain */
    
    cal_real_t integral_max;   /**< Integral limit maximum */
    cal_real_t integral_min;   /**< Integral limit minimum */
    
    cal_real_t error_max;      /**< Position error limit maximum */
    cal_real_t error_min;      /**< Position error limit minimum */
    
    cal_real_t output_max;     /**< Output speed limit maximum (rad/s) */
    cal_real_t output_min;     /**< Output speed limit minimum (rad/s) */
    
    cal_real_t sample_time;    /**< Sampling time */
} cal_position_loop_config_t;

/**
 * @brief Initialize position loop PID controller
 * 
 * @param[out] controller Position loop controller instance pointer
 * @param[in] config Configuration parameters pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter
 */
cal_error_t cal_position_loop_init(cal_position_loop_t* controller, 
                                    const cal_position_loop_config_t* config);

/**
 * @brief Execute position loop PID control
 * 
 * Implements position loop control with position error limiting and 
 * output speed limiting. The position error is limited before calculating 
 * the control output.
 * 
 * @param[in,out] controller Position loop controller instance pointer
 * @param[in] position_ref Position reference (rad)
 * @param[in] position_feedback Position feedback (rad)
 * @param[out] speed_ref Output speed reference (rad/s)
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_position_loop_execute(cal_position_loop_t* controller,
                                       cal_real_t position_ref,
                                       cal_real_t position_feedback,
                                       cal_real_t* speed_ref);

/**
 * @brief Reset position loop PID controller state
 * 
 * @param[in,out] controller Position loop controller instance pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_position_loop_reset(cal_position_loop_t* controller);

/**
 * @brief Set PID parameters
 * 
 * @param[in,out] controller Position loop controller instance pointer
 * @param[in] kp Proportional gain
 * @param[in] ki Integral gain
 * @param[in] kd Derivative gain
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_position_loop_set_params(cal_position_loop_t* controller,
                                          cal_real_t kp,
                                          cal_real_t ki,
                                          cal_real_t kd);

/**
 * @brief Set output speed limits
 * 
 * @param[in,out] controller Position loop controller instance pointer
 * @param[in] min Minimum output speed value (rad/s)
 * @param[in] max Maximum output speed value (rad/s)
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter (min >= max)
 */
cal_error_t cal_position_loop_set_output_limits(cal_position_loop_t* controller,
                                                 cal_real_t min,
                                                 cal_real_t max);

/**
 * @brief Set position error limits
 * 
 * @param[in,out] controller Position loop controller instance pointer
 * @param[in] error_min Minimum position error limit (rad)
 * @param[in] error_max Maximum position error limit (rad)
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter (error_min >= error_max)
 */
cal_error_t cal_position_loop_set_error_limits(cal_position_loop_t* controller,
                                                cal_real_t error_min,
                                                cal_real_t error_max);

#ifdef __cplusplus
}
#endif

#endif /* CAL_POSITION_LOOP_H */
