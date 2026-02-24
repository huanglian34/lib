/**
 * @file cal_half_bridge.h
 * @brief 半桥变换器控制算法
 * 
 * 本模块实现半桥DC-DC变换器的控制算法，包括：
 * - 电压模式控制（Voltage Mode Control）
 * - 电流模式控制（Current Mode Control）
 * - 死区时间管理（Dead-Time Management）
 * 
 * 半桥变换器特点：
 * - 两个开关管和两个电容组成半桥结构
 * - 相比全桥，开关管数量减半，成本更低
 * - 常用于中小功率隔离型DC-DC变换器
 * - 输出功率约为全桥的一半
 * 
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_HALF_BRIDGE_H
#define CAL_HALF_BRIDGE_H

#ifdef _MSC_VER
#pragma execution_character_set("utf-8")
#endif

#include "cal_types.h"
#include "cal_error.h"
#include "cal_pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 半桥变换器PWM输出结构
 * 
 * 定义两个开关管的PWM占空比
 * Q1为上管，Q2为下管
 */
typedef struct {
    cal_real_t q1_duty;  /**< Q1开关管占空比 [0, 1] */
    cal_real_t q2_duty;  /**< Q2开关管占空比 [0, 1] */
} cal_half_bridge_pwm_t;

/**
 * @brief 半桥变换器电压模式控制器结构
 * 
 * 使用占空比调制实现输出电压控制
 * 占空比决定了传输功率的大小
 */
typedef struct {
    cal_pid_t voltage_pid;      /**< 电压环PID控制器 */
    cal_real_t v_ref;           /**< 输出电压参考值 (V) */
    cal_real_t v_in;            /**< 输入电压 (V) */
    cal_real_t v_out;           /**< 输出电压反馈 (V) */
    cal_real_t duty_cycle;      /**< 占空比 [0, 1] */
    cal_real_t duty_min;        /**< 最小占空比限制 */
    cal_real_t duty_max;        /**< 最大占空比限制（通常<0.5） */
    cal_real_t dead_time;       /**< 死区时间 (秒) */
    cal_real_t switching_freq;  /**< 开关频率 (Hz) */
    cal_real_t feedforward_gain; /**< 电压前馈增益 */
    uint8_t enable_feedforward; /**< 是否启用前馈补偿 */
} cal_half_bridge_voltage_mode_t;

/**
 * @brief 半桥变换器电流模式控制器结构
 * 
 * 双环控制：外环电压环，内环电流环
 * 通过占空比调制控制变压器原边电流
 */
typedef struct {
    cal_pid_t voltage_pid;      /**< 电压环PID控制器（外环） */
    cal_pid_t current_pid;      /**< 电流环PID控制器（内环） */
    cal_real_t v_ref;           /**< 输出电压参考值 (V) */
    cal_real_t v_in;            /**< 输入电压 (V) */
    cal_real_t v_out;           /**< 输出电压反馈 (V) */
    cal_real_t i_ref;           /**< 原边电流参考值 (A) */
    cal_real_t i_pri;           /**< 原边电流反馈 (A) */
    cal_real_t duty_cycle;      /**< 占空比 [0, 1] */
    cal_real_t duty_min;        /**< 最小占空比限制 */
    cal_real_t duty_max;        /**< 最大占空比限制（通常<0.5） */
    cal_real_t dead_time;       /**< 死区时间 (秒) */
    cal_real_t switching_freq;  /**< 开关频率 (Hz) */
    cal_real_t i_limit;         /**< 电流限幅值 (A) */
    uint8_t enable_current_limit; /**< 是否启用电流限制 */
} cal_half_bridge_current_mode_t;

/**
 * @brief 半桥变换器电压模式控制器配置结构
 */
typedef struct {
    cal_pid_config_t voltage_pid_config; /**< 电压环PID配置 */
    cal_real_t duty_min;        /**< 最小占空比 [0, 1] */
    cal_real_t duty_max;        /**< 最大占空比 [0, 1]（建议<0.5） */
    cal_real_t dead_time;       /**< 死区时间 (秒) */
    cal_real_t switching_freq;  /**< 开关频率 (Hz) */
    cal_real_t feedforward_gain; /**< 前馈增益 */
    uint8_t enable_feedforward; /**< 启用前馈补偿 */
} cal_half_bridge_voltage_mode_config_t;

/**
 * @brief 半桥变换器电流模式控制器配置结构
 */
typedef struct {
    cal_pid_config_t voltage_pid_config; /**< 电压环PID配置 */
    cal_pid_config_t current_pid_config; /**< 电流环PID配置 */
    cal_real_t duty_min;        /**< 最小占空比 [0, 1] */
    cal_real_t duty_max;        /**< 最大占空比 [0, 1]（建议<0.5） */
    cal_real_t dead_time;       /**< 死区时间 (秒) */
    cal_real_t switching_freq;  /**< 开关频率 (Hz) */
    cal_real_t i_limit;         /**< 电流限幅值 (A) */
    uint8_t enable_current_limit; /**< 启用电流限制 */
} cal_half_bridge_current_mode_config_t;

/* ========== 电压模式控制函数 ========== */

/**
 * @brief 初始化半桥变换器电压模式控制器
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] config 配置参数指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_half_bridge_voltage_mode_init(
    cal_half_bridge_voltage_mode_t* controller,
    const cal_half_bridge_voltage_mode_config_t* config
);

/**
 * @brief 执行半桥变换器电压模式控制
 * 
 * 根据输出电压反馈和参考值，计算PWM占空比。
 * 
 * 控制算法：
 * 1. 计算电压误差：e = v_ref - v_out
 * 2. PID控制器计算占空比
 * 3. 可选：添加电压前馈补偿
 * 4. 限幅输出占空比
 * 5. 生成两路PWM信号（含死区时间）
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] v_ref 输出电压参考值 (V)
 * @param[in] v_out 输出电压反馈值 (V)
 * @param[in] v_in 输入电压 (V)
 * @param[out] pwm PWM输出结构指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_half_bridge_voltage_mode_execute(
    cal_half_bridge_voltage_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t v_in,
    cal_half_bridge_pwm_t* pwm
);

/**
 * @brief 重置半桥变换器电压模式控制器
 * 
 * @param[in,out] controller 控制器实例指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 */
cal_error_t cal_half_bridge_voltage_mode_reset(cal_half_bridge_voltage_mode_t* controller);

/**
 * @brief 设置半桥变换器电压模式控制器的电压参考值
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] v_ref 电压参考值 (V)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_half_bridge_voltage_mode_set_vref(
    cal_half_bridge_voltage_mode_t* controller,
    cal_real_t v_ref
);

/* ========== 电流模式控制函数 ========== */

/**
 * @brief 初始化半桥变换器电流模式控制器
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] config 配置参数指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_half_bridge_current_mode_init(
    cal_half_bridge_current_mode_t* controller,
    const cal_half_bridge_current_mode_config_t* config
);

/**
 * @brief 执行半桥变换器电流模式控制
 * 
 * 双环控制算法：
 * 1. 外环（电压环）：根据电压误差计算电流参考值
 * 2. 电流限幅：限制电流参考值在安全范围内
 * 3. 内环（电流环）：根据电流误差计算占空比
 * 4. 占空比限幅
 * 5. 生成两路PWM信号（含死区时间）
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] v_ref 输出电压参考值 (V)
 * @param[in] v_out 输出电压反馈值 (V)
 * @param[in] i_pri 原边电流反馈值 (A)
 * @param[in] v_in 输入电压 (V)
 * @param[out] pwm PWM输出结构指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_half_bridge_current_mode_execute(
    cal_half_bridge_current_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t i_pri,
    cal_real_t v_in,
    cal_half_bridge_pwm_t* pwm
);

/**
 * @brief 重置半桥变换器电流模式控制器
 * 
 * @param[in,out] controller 控制器实例指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 */
cal_error_t cal_half_bridge_current_mode_reset(cal_half_bridge_current_mode_t* controller);

/**
 * @brief 设置半桥变换器电流模式控制器的电压参考值
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] v_ref 电压参考值 (V)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_half_bridge_current_mode_set_vref(
    cal_half_bridge_current_mode_t* controller,
    cal_real_t v_ref
);

/**
 * @brief 设置半桥变换器电流模式控制器的电流限制
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] i_limit 电流限制值 (A)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_half_bridge_current_mode_set_current_limit(
    cal_half_bridge_current_mode_t* controller,
    cal_real_t i_limit
);

/* ========== PWM生成辅助函数 ========== */

/**
 * @brief 根据占空比生成半桥PWM信号
 * 
 * 生成两路互补PWM信号，包含死区时间管理
 * 
 * @param[in] duty_cycle 占空比 [0, 1]
 * @param[in] dead_time 死区时间 (秒)
 * @param[in] switching_freq 开关频率 (Hz)
 * @param[out] pwm PWM输出结构指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_half_bridge_generate_pwm(
    cal_real_t duty_cycle,
    cal_real_t dead_time,
    cal_real_t switching_freq,
    cal_half_bridge_pwm_t* pwm
);

#ifdef __cplusplus
}
#endif

#endif /* CAL_HALF_BRIDGE_H */
