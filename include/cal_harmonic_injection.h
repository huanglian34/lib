/**
 * @file cal_harmonic_injection.h
 * @brief 谐波电流注入法 - Harmonic Current Injection for Torque Ripple Suppression
 * 
 * 该模块实现谐波电流注入法，用于抑制电机转矩脉动。通过在电流参考值中注入特定次数的谐波分量，
 * 可以有效补偿由于电机非理想特性（如反电动势谐波、磁链谐波等）引起的转矩脉动。
 * 
 * This module implements harmonic current injection method for torque ripple suppression.
 * By injecting specific harmonic components into current references, it can effectively
 * compensate torque ripple caused by motor non-idealities (e.g., back-EMF harmonics, flux harmonics).
 */

#ifndef CAL_HARMONIC_INJECTION_H
#define CAL_HARMONIC_INJECTION_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 谐波分量结构 - Harmonic component structure
 */
typedef struct {
    uint32_t order;        /**< 谐波次数 (Harmonic order, e.g., 5, 7, 11, 13) */
    cal_real_t amplitude;  /**< 谐波幅值 (Harmonic amplitude) */
    cal_real_t phase;      /**< 谐波相位 (Harmonic phase in radians) */
} cal_harmonic_component_t;

/**
 * @brief 谐波注入配置结构 - Harmonic injection configuration
 */
typedef struct {
    uint32_t num_harmonics;                /**< 谐波分量数量 (Number of harmonic components) */
    cal_harmonic_component_t* harmonics;   /**< 谐波分量数组 (Array of harmonic components) */
    cal_real_t max_injection_current;      /**< 最大注入电流限幅 (Maximum injection current limit) */
} cal_harmonic_injection_config_t;

/**
 * @brief 谐波注入状态结构 - Harmonic injection state
 */
typedef struct {
    cal_harmonic_injection_config_t config;  /**< 配置参数 (Configuration) */
    cal_real_t theta_elec;                   /**< 当前电角度 (Current electrical angle) */
} cal_harmonic_injection_t;

/**
 * @brief 初始化谐波注入算法
 * Initialize harmonic injection algorithm
 * 
 * @param hi 谐波注入实例指针 (Pointer to harmonic injection instance)
 * @param config 配置参数指针 (Pointer to configuration)
 * @return cal_error_t 错误码 (Error code)
 */
cal_error_t cal_harmonic_injection_init(
    cal_harmonic_injection_t* hi,
    const cal_harmonic_injection_config_t* config
);

/**
 * @brief 计算谐波注入电流
 * Calculate harmonic injection currents
 * 
 * 根据当前电角度和配置的谐波分量，计算需要注入的dq轴电流补偿值。
 * Based on current electrical angle and configured harmonics, calculate dq-axis current compensation.
 * 
 * @param hi 谐波注入实例指针 (Pointer to harmonic injection instance)
 * @param theta_elec 电角度 (Electrical angle in radians)
 * @param id_compensation d轴电流补偿输出 (d-axis current compensation output)
 * @param iq_compensation q轴电流补偿输出 (q-axis current compensation output)
 * @return cal_error_t 错误码 (Error code)
 */
cal_error_t cal_harmonic_injection_execute(
    cal_harmonic_injection_t* hi,
    cal_real_t theta_elec,
    cal_real_t* id_compensation,
    cal_real_t* iq_compensation
);

/**
 * @brief 设置谐波分量
 * Set harmonic component
 * 
 * @param hi 谐波注入实例指针 (Pointer to harmonic injection instance)
 * @param index 谐波索引 (Harmonic index)
 * @param order 谐波次数 (Harmonic order)
 * @param amplitude 谐波幅值 (Harmonic amplitude)
 * @param phase 谐波相位 (Harmonic phase)
 * @return cal_error_t 错误码 (Error code)
 */
cal_error_t cal_harmonic_injection_set_harmonic(
    cal_harmonic_injection_t* hi,
    uint32_t index,
    uint32_t order,
    cal_real_t amplitude,
    cal_real_t phase
);

/**
 * @brief 重置谐波注入算法
 * Reset harmonic injection algorithm
 * 
 * @param hi 谐波注入实例指针 (Pointer to harmonic injection instance)
 * @return cal_error_t 错误码 (Error code)
 */
cal_error_t cal_harmonic_injection_reset(cal_harmonic_injection_t* hi);

#ifdef __cplusplus
}
#endif

#endif /* CAL_HARMONIC_INJECTION_H */
