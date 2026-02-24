/**
 * @file cal_hfi.h
 * @brief 高频注入法 - 用于低速无感位置估计
 * 
 * 高频注入法通过注入高频信号并分析响应来估计转子位置，
 * 适用于低速和零速工况。
 */

#ifndef CAL_HFI_H
#define CAL_HFI_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 高频注入法配置参数
 */
typedef struct {
    cal_real_t injection_freq;      /**< 注入频率 (Hz) */
    cal_real_t injection_voltage;   /**< 注入电压幅值 (V) */
    cal_real_t lpf_cutoff;          /**< 低通滤波器截止频率 (Hz) */
    cal_real_t observer_gain;       /**< 观测器增益 */
    cal_real_t sample_time;         /**< 采样时间 (s) */
} cal_hfi_config_t;

/**
 * @brief 高频注入法状态
 */
typedef struct {
    cal_hfi_config_t config;        /**< 配置参数 */
    cal_real_t injection_angle;     /**< 注入信号角度 (rad) */
    cal_real_t estimated_angle;     /**< 估计的转子角度 (rad) */
    cal_real_t estimated_speed;     /**< 估计的转子速度 (rad/s) */
    cal_real_t prev_angle;          /**< 上次估计角度 (rad) */
    cal_real_t lpf_alpha;           /**< 低通滤波器系数 */
    cal_real_t error_filtered;      /**< 滤波后的误差信号 */
} cal_hfi_t;

/**
 * @brief 初始化高频注入法
 * 
 * @param hfi 高频注入实例指针
 * @param config 配置参数指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_hfi_init(cal_hfi_t* hfi, const cal_hfi_config_t* config);

/**
 * @brief 执行高频注入法（单步）
 * 
 * @param hfi 高频注入实例指针
 * @param id_measured 测量的d轴电流 (A)
 * @param iq_measured 测量的q轴电流 (A)
 * @param angle 输出估计角度指针 (rad)
 * @param speed 输出估计速度指针 (rad/s)
 * @param vd_injection 输出d轴注入电压指针 (V)
 * @param vq_injection 输出q轴注入电压指针 (V)
 * @return cal_error_t 错误码
 */
cal_error_t cal_hfi_execute(cal_hfi_t* hfi, 
                            cal_real_t id_measured, 
                            cal_real_t iq_measured,
                            cal_real_t* angle, 
                            cal_real_t* speed,
                            cal_real_t* vd_injection,
                            cal_real_t* vq_injection);

/**
 * @brief 重置高频注入法
 * 
 * @param hfi 高频注入实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_hfi_reset(cal_hfi_t* hfi);

#ifdef __cplusplus
}
#endif

#endif /* CAL_HFI_H */
