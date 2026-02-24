/**
 * @file cal_repetitive_control.h
 * @brief 重复控制算法 - Repetitive Control for Torque Ripple Suppression
 * 
 * 该模块实现重复控制算法，用于抑制周期性转矩脉动。重复控制器基于内模原理，
 * 通过学习和补偿周期性扰动，可以有效抑制电机运行中的周期性转矩脉动。
 * 
 * This module implements repetitive control algorithm for periodic torque ripple suppression.
 * Based on internal model principle, the repetitive controller learns and compensates
 * periodic disturbances to effectively suppress periodic torque ripple in motor operation.
 */

#ifndef CAL_REPETITIVE_CONTROL_H
#define CAL_REPETITIVE_CONTROL_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 重复控制器配置结构 - Repetitive controller configuration
 */
typedef struct {
    uint32_t period_samples;      /**< 周期采样点数 (Period in samples, N) */
    cal_real_t learning_gain;     /**< 学习增益 (Learning gain, kr, typically 0.9-0.99) */
    cal_real_t q_filter;          /**< Q滤波器系数 (Q-filter coefficient, typically 0.9-0.95) */
    cal_real_t compensation_gain; /**< 补偿增益 (Compensation gain, kc) */
    cal_real_t output_limit;      /**< 输出限幅 (Output limit) */
} cal_repetitive_control_config_t;

/**
 * @brief 重复控制器状态结构 - Repetitive controller state
 */
typedef struct {
    cal_repetitive_control_config_t config;  /**< 配置参数 (Configuration) */
    cal_real_t* delay_buffer;                /**< 延迟缓冲区 (Delay buffer for N samples) */
    uint32_t buffer_index;                   /**< 缓冲区索引 (Buffer index) */
    cal_real_t prev_error;                   /**< 上次误差 (Previous error) */
    cal_real_t prev_output;                  /**< 上次输出 (Previous output) */
} cal_repetitive_control_t;

/**
 * @brief 初始化重复控制器
 * Initialize repetitive controller
 * 
 * @param rc 重复控制器实例指针 (Pointer to repetitive controller instance)
 * @param config 配置参数指针 (Pointer to configuration)
 * @param buffer 延迟缓冲区指针 (Pointer to delay buffer, must be at least period_samples size)
 * @return cal_error_t 错误码 (Error code)
 */
cal_error_t cal_repetitive_control_init(
    cal_repetitive_control_t* rc,
    const cal_repetitive_control_config_t* config,
    cal_real_t* buffer
);

/**
 * @brief 执行重复控制器
 * Execute repetitive controller
 * 
 * 重复控制器算法：
 * u(k) = Q(z) * [kr * u(k-N) + kc * e(k)]
 * 
 * 其中：
 * - u(k): 当前输出
 * - u(k-N): N个采样周期前的输出
 * - e(k): 当前误差
 * - kr: 学习增益
 * - kc: 补偿增益
 * - Q(z): 低通滤波器
 * - N: 周期采样点数
 * 
 * @param rc 重复控制器实例指针 (Pointer to repetitive controller instance)
 * @param error 当前误差 (Current error)
 * @param output 输出补偿值指针 (Pointer to output compensation)
 * @return cal_error_t 错误码 (Error code)
 */
cal_error_t cal_repetitive_control_execute(
    cal_repetitive_control_t* rc,
    cal_real_t error,
    cal_real_t* output
);

/**
 * @brief 重置重复控制器
 * Reset repetitive controller
 * 
 * @param rc 重复控制器实例指针 (Pointer to repetitive controller instance)
 * @return cal_error_t 错误码 (Error code)
 */
cal_error_t cal_repetitive_control_reset(cal_repetitive_control_t* rc);

/**
 * @brief 设置学习增益
 * Set learning gain
 * 
 * @param rc 重复控制器实例指针 (Pointer to repetitive controller instance)
 * @param learning_gain 学习增益 (Learning gain, 0 < kr < 1)
 * @return cal_error_t 错误码 (Error code)
 */
cal_error_t cal_repetitive_control_set_learning_gain(
    cal_repetitive_control_t* rc,
    cal_real_t learning_gain
);

/**
 * @brief 设置补偿增益
 * Set compensation gain
 * 
 * @param rc 重复控制器实例指针 (Pointer to repetitive controller instance)
 * @param compensation_gain 补偿增益 (Compensation gain)
 * @return cal_error_t 错误码 (Error code)
 */
cal_error_t cal_repetitive_control_set_compensation_gain(
    cal_repetitive_control_t* rc,
    cal_real_t compensation_gain
);

#ifdef __cplusplus
}
#endif

#endif /* CAL_REPETITIVE_CONTROL_H */
