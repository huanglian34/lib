/**
 * @file cal_sliding_mode_observer.h
 * @brief 滑模观测器（Sliding Mode Observer, SMO）
 * 
 * 用于电机控制中的转子位置和速度估计
 */

#ifndef CAL_SLIDING_MODE_OBSERVER_H
#define CAL_SLIDING_MODE_OBSERVER_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 滑模观测器配置参数
 */
typedef struct {
    cal_real_t k_slide;         /**< 滑模增益 */
    cal_real_t k_filter;        /**< 低通滤波器系数 */
    cal_real_t sample_time;     /**< 采样时间 (s) */
    cal_real_t stator_resistance; /**< 定子电阻 (Ohm) */
    cal_real_t stator_inductance; /**< 定子电感 (H) */
    cal_real_t bemf_constant;   /**< 反电动势常数 (V/rad/s) */
} cal_smo_config_t;

/**
 * @brief 滑模观测器状态
 */
typedef struct {
    cal_smo_config_t config;    /**< 配置参数 */
    
    // 估计的电流
    cal_alphabeta_t i_est;      /**< 估计的αβ电流 */
    
    // 滑模面
    cal_alphabeta_t z;          /**< 滑模变量 */
    
    // 反电动势估计
    cal_alphabeta_t bemf_est;   /**< 估计的反电动势 */
    
    // 位置和速度估计
    cal_real_t theta_est;       /**< 估计的转子位置 (rad) */
    cal_real_t omega_est;       /**< 估计的转子速度 (rad/s) */
    
    // 低通滤波器状态
    cal_alphabeta_t bemf_filtered; /**< 滤波后的反电动势 */
} cal_smo_t;

/**
 * @brief 初始化滑模观测器
 * 
 * @param smo 滑模观测器实例指针
 * @param config 配置参数指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_smo_init(cal_smo_t* smo, const cal_smo_config_t* config);

/**
 * @brief 执行滑模观测器
 * 
 * @param smo 滑模观测器实例指针
 * @param v_alphabeta 输入电压αβ分量
 * @param i_alphabeta 测量电流αβ分量
 * @return cal_error_t 错误码
 */
cal_error_t cal_smo_execute(cal_smo_t* smo, 
                            const cal_alphabeta_t* v_alphabeta,
                            const cal_alphabeta_t* i_alphabeta);

/**
 * @brief 获取估计的转子位置
 * 
 * @param smo 滑模观测器实例指针
 * @param theta 输出位置指针 (rad)
 * @return cal_error_t 错误码
 */
cal_error_t cal_smo_get_position(const cal_smo_t* smo, cal_real_t* theta);

/**
 * @brief 获取估计的转子速度
 * 
 * @param smo 滑模观测器实例指针
 * @param omega 输出速度指针 (rad/s)
 * @return cal_error_t 错误码
 */
cal_error_t cal_smo_get_speed(const cal_smo_t* smo, cal_real_t* omega);

/**
 * @brief 重置滑模观测器状态
 * 
 * @param smo 滑模观测器实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_smo_reset(cal_smo_t* smo);

#ifdef __cplusplus
}
#endif

#endif /* CAL_SLIDING_MODE_OBSERVER_H */
