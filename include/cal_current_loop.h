/**
 * @file cal_current_loop.h
 * @brief Current Loop PI Controller
 * 
 * Implements dq-axis current loop control with feedforward decoupling 
 * compensation and integral anti-windup
 */

#ifndef CAL_CURRENT_LOOP_H
#define CAL_CURRENT_LOOP_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Current loop PI controller parameters structure
 */
typedef struct {
    cal_real_t kp_d;           /**< d-axis proportional gain */
    cal_real_t ki_d;           /**< d-axis integral gain */
    cal_real_t kp_q;           /**< q-axis proportional gain */
    cal_real_t ki_q;           /**< q-axis integral gain */
    
    cal_real_t integral_d;     /**< d-axis integral accumulator */
    cal_real_t integral_q;     /**< q-axis integral accumulator */
    
    cal_real_t integral_max;   /**< Integral limit maximum */
    cal_real_t integral_min;   /**< Integral limit minimum */
    
    cal_real_t output_max;     /**< Output limit maximum */
    cal_real_t output_min;     /**< Output limit minimum */
    
    cal_real_t Ld;             /**< d-axis inductance (for decoupling) */
    cal_real_t Lq;             /**< q-axis inductance (for decoupling) */
    cal_real_t Rs;             /**< Stator resistance */
    cal_real_t flux_linkage;   /**< Permanent magnet flux linkage */
    
    cal_real_t sample_time;    /**< Sampling time */
} cal_current_loop_t;

/**
 * @brief Current loop controller configuration structure
 */
typedef struct {
    cal_real_t kp_d;           /**< d-axis proportional gain */
    cal_real_t ki_d;           /**< d-axis integral gain */
    cal_real_t kp_q;           /**< q-axis proportional gain */
    cal_real_t ki_q;           /**< q-axis integral gain */
    
    cal_real_t integral_max;   /**< Integral limit maximum */
    cal_real_t integral_min;   /**< Integral limit minimum */
    
    cal_real_t output_max;     /**< Output limit maximum */
    cal_real_t output_min;     /**< Output limit minimum */
    
    cal_real_t Ld;             /**< d-axis inductance */
    cal_real_t Lq;             /**< q-axis inductance */
    cal_real_t Rs;             /**< Stator resistance */
    cal_real_t flux_linkage;   /**< Permanent magnet flux linkage */
    
    cal_real_t sample_time;    /**< Sampling time */
} cal_current_loop_config_t;

/**
 * @brief Initialize current loop PI controller
 * 
 * @param[out] controller Current loop controller instance pointer
 * @param[in] config Configuration parameters pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter
 */
cal_error_t cal_current_loop_init(cal_current_loop_t* controller, 
                                   const cal_current_loop_config_t* config);

/**
 * @brief Execute current loop PI control
 * 
 * Implements dq-axis current loop control with feedforward decoupling 
 * compensation and integral anti-windup
 * 
 * @param[in,out] controller Current loop controller instance pointer
 * @param[in] id_ref d-axis current reference
 * @param[in] iq_ref q-axis current reference
 * @param[in] id_feedback d-axis current feedback
 * @param[in] iq_feedback q-axis current feedback
 * @param[in] omega_e Electrical angular velocity (for decoupling)
 * @param[out] output Output voltage (dq-axis)
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_current_loop_execute(cal_current_loop_t* controller,
                                      cal_real_t id_ref,
                                      cal_real_t iq_ref,
                                      cal_real_t id_feedback,
                                      cal_real_t iq_feedback,
                                      cal_real_t omega_e,
                                      cal_dq_t* output);

/**
 * @brief Reset current loop PI controller state
 * 
 * @param[in,out] controller Current loop controller instance pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_current_loop_reset(cal_current_loop_t* controller);

/**
 * @brief Set d-axis PI parameters
 * 
 * @param[in,out] controller Current loop controller instance pointer
 * @param[in] kp d-axis proportional gain
 * @param[in] ki d-axis integral gain
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_current_loop_set_d_params(cal_current_loop_t* controller,
                                           cal_real_t kp,
                                           cal_real_t ki);

/**
 * @brief Set q-axis PI parameters
 * 
 * @param[in,out] controller Current loop controller instance pointer
 * @param[in] kp q-axis proportional gain
 * @param[in] ki q-axis integral gain
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_current_loop_set_q_params(cal_current_loop_t* controller,
                                           cal_real_t kp,
                                           cal_real_t ki);

/**
 * @brief Set output limits
 * 
 * @param[in,out] controller Current loop controller instance pointer
 * @param[in] min Minimum output value
 * @param[in] max Maximum output value
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter (min >= max)
 */
cal_error_t cal_current_loop_set_output_limits(cal_current_loop_t* controller,
                                                cal_real_t min,
                                                cal_real_t max);

#ifdef __cplusplus
}
#endif

#endif /* CAL_CURRENT_LOOP_H */
