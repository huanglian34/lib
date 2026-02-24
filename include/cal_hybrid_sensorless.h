/**
 * @file cal_hybrid_sensorless.h
 * @brief 混合无感控制算法 - 结合低速高频注入和高速反电动势观测
 * 
 * 混合无感控制在低速时使用高频注入法，高速时使用反电动势观测法，
 * 并在中速区域平滑切换。
 */

#ifndef CAL_HYBRID_SENSORLESS_H
#define CAL_HYBRID_SENSORLESS_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_hfi.h"
#include "cal_sliding_mode_observer.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 无感控制模式
 */
typedef enum {
    CAL_SENSORLESS_MODE_HFI,        /**< 高频注入模式 (低速) */
    CAL_SENSORLESS_MODE_TRANSITION, /**< 过渡模式 (中速) */
    CAL_SENSORLESS_MODE_BEMF        /**< 反电动势观测模式 (高速) */
} cal_sensorless_mode_t;

/**
 * @brief 混合无感控制配置参数
 */
typedef struct {
    cal_hfi_config_t hfi_config;            /**< 高频注入配置 */
    cal_smo_config_t smo_config;            /**< 滑模观测器配置 */
    cal_real_t transition_speed_low;        /**< 过渡区低速阈值 (rad/s) */
    cal_real_t transition_speed_high;       /**< 过渡区高速阈值 (rad/s) */
    cal_real_t sample_time;                 /**< 采样时间 (s) */
} cal_hybrid_sensorless_config_t;

/**
 * @brief 混合无感控制状态
 */
typedef struct {
    cal_hybrid_sensorless_config_t config;  /**< 配置参数 */
    cal_hfi_t hfi;                          /**< 高频注入实例 */
    cal_smo_t smo;                          /**< 滑模观测器实例 */
    cal_sensorless_mode_t mode;             /**< 当前模式 */
    cal_real_t blend_factor;                /**< 混合因子 (0=HFI, 1=BEMF) */
    cal_real_t estimated_angle;             /**< 估计角度 (rad) */
    cal_real_t estimated_speed;             /**< 估计速度 (rad/s) */
} cal_hybrid_sensorless_t;

/**
 * @brief 初始化混合无感控制
 * 
 * @param hybrid 混合无感控制实例指针
 * @param config 配置参数指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_hybrid_sensorless_init(cal_hybrid_sensorless_t* hybrid, 
                                       const cal_hybrid_sensorless_config_t* config);

/**
 * @brief 执行混合无感控制（单步）
 * 
 * @param hybrid 混合无感控制实例指针
 * @param ia 测量的a相电流 (A)
 * @param ib 测量的b相电流 (A)
 * @param ic 测量的c相电流 (A)
 * @param va 施加的a相电压 (V)
 * @param vb 施加的b相电压 (V)
 * @param vc 施加的c相电压 (V)
 * @param angle 输出估计角度指针 (rad)
 * @param speed 输出估计速度指针 (rad/s)
 * @param vd_injection 输出d轴注入电压指针 (V)
 * @param vq_injection 输出q轴注入电压指针 (V)
 * @return cal_error_t 错误码
 */
cal_error_t cal_hybrid_sensorless_execute(cal_hybrid_sensorless_t* hybrid,
                                          cal_real_t ia, cal_real_t ib, cal_real_t ic,
                                          cal_real_t va, cal_real_t vb, cal_real_t vc,
                                          cal_real_t* angle, cal_real_t* speed,
                                          cal_real_t* vd_injection, cal_real_t* vq_injection);

/**
 * @brief 重置混合无感控制
 * 
 * @param hybrid 混合无感控制实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_hybrid_sensorless_reset(cal_hybrid_sensorless_t* hybrid);

/**
 * @brief 获取当前无感控制模式
 * 
 * @param hybrid 混合无感控制实例指针
 * @return cal_sensorless_mode_t 当前模式
 */
cal_sensorless_mode_t cal_hybrid_sensorless_get_mode(const cal_hybrid_sensorless_t* hybrid);

#ifdef __cplusplus
}
#endif

#endif /* CAL_HYBRID_SENSORLESS_H */
