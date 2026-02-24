/**
 * @file cal_buck_boost.h
 * @brief Buck-Boost变换器控制算法
 * 
 * 本模块实现Buck-Boost DC-DC变换器的控制算法，包括：
 * - 电压模式控制（Voltage Mode Control）
 * - 电流模式控制（Current Mode Control）
 * 
 * Buck-Boost变换器是一种可升压或降压的DC-DC变换器，输出电压可以高于或低于输入电压。
 * 输出电压极性与输入电压相反（反相Buck-Boost）。
 * 
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_BUCK_BOOST_H
#define CAL_BUCK_BOOST_H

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
 * @brief Buck-Boost变换器电压模式控制器结构
 * 
 * 电压模式控制直接使用输出电压反馈，通过PID控制器计算占空比。
 * 优点：实现简单，动态响应好
 * 缺点：对负载变化响应较慢，需要补偿网络
 * 
 * Buck-Boost变换器特性：
 * - 输出电压 Vout = -Vin * D / (1 - D)，其中D为占空比
 * - 输出电压可以大于、等于或小于输入电压
 * - 输出电压极性与输入电压相反（反相）
 * - 占空比范围：0 < D < 1
 */
typedef struct {
    cal_pid_t voltage_pid;      /**< 电压环PID控制器 */
    cal_real_t v_ref;           /**< 输出电压参考值 (V) */
    cal_real_t v_in;            /**< 输入电压 (V) */
    cal_real_t v_out;           /**< 输出电压反馈 (V) */
    cal_real_t duty_cycle;      /**< 计算得到的占空比 [0, 1] */
    cal_real_t duty_min;        /**< 最小占空比限制 */
    cal_real_t duty_max;        /**< 最大占空比限制 */
    cal_real_t feedforward_gain; /**< 电压前馈增益 */
    uint8_t enable_feedforward; /**< 是否启用前馈补偿 */
} cal_buck_boost_voltage_mode_t;

/**
 * @brief Buck-Boost变换器电流模式控制器结构
 * 
 * 电流模式控制采用双环控制：
 * - 内环：电感电流环（快速响应）
 * - 外环：输出电压环（稳态精度）
 * 
 * 优点：动态响应快，自动限流保护，补偿简单
 * 缺点：需要电流采样，实现稍复杂
 * 
 * Buck-Boost变换器电流模式控制特点：
 * - 电感电流连续模式（CCM）下性能最佳
 * - 需要考虑输出电压极性反转
 */
typedef struct {
    cal_pid_t voltage_pid;      /**< 电压环PID控制器（外环） */
    cal_pid_t current_pid;      /**< 电流环PID控制器（内环） */
    cal_real_t v_ref;           /**< 输出电压参考值 (V) */
    cal_real_t v_in;            /**< 输入电压 (V) */
    cal_real_t v_out;           /**< 输出电压反馈 (V) */
    cal_real_t i_ref;           /**< 电感电流参考值 (A) */
    cal_real_t i_L;             /**< 电感电流反馈 (A) */
    cal_real_t duty_cycle;      /**< 计算得到的占空比 [0, 1] */
    cal_real_t duty_min;        /**< 最小占空比限制 */
    cal_real_t duty_max;        /**< 最大占空比限制 */
    cal_real_t i_limit;         /**< 电流限幅值 (A) */
    uint8_t enable_current_limit; /**< 是否启用电流限制 */
} cal_buck_boost_current_mode_t;

/**
 * @brief Buck-Boost变换器电压模式控制器配置结构
 */
typedef struct {
    cal_pid_config_t voltage_pid_config; /**< 电压环PID配置 */
    cal_real_t duty_min;        /**< 最小占空比 [0, 1] */
    cal_real_t duty_max;        /**< 最大占空比 [0, 1] */
    cal_real_t feedforward_gain; /**< 前馈增益 */
    uint8_t enable_feedforward; /**< 启用前馈补偿 */
} cal_buck_boost_voltage_mode_config_t;

/**
 * @brief Buck-Boost变换器电流模式控制器配置结构
 */
typedef struct {
    cal_pid_config_t voltage_pid_config; /**< 电压环PID配置 */
    cal_pid_config_t current_pid_config; /**< 电流环PID配置 */
    cal_real_t duty_min;        /**< 最小占空比 [0, 1] */
    cal_real_t duty_max;        /**< 最大占空比 [0, 1] */
    cal_real_t i_limit;         /**< 电流限幅值 (A) */
    uint8_t enable_current_limit; /**< 启用电流限制 */
} cal_buck_boost_current_mode_config_t;

/* ========== 电压模式控制函数 ========== */

/**
 * @brief 初始化Buck-Boost变换器电压模式控制器
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] config 配置参数指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_buck_boost_voltage_mode_init(
    cal_buck_boost_voltage_mode_t* controller,
    const cal_buck_boost_voltage_mode_config_t* config
);

/**
 * @brief 执行Buck-Boost变换器电压模式控制
 * 
 * 根据输出电压反馈和参考值，计算PWM占空比。
 * 
 * 控制算法：
 * 1. 计算电压误差：e = v_ref - v_out
 * 2. PID控制器计算控制量
 * 3. 可选：添加电压前馈补偿 duty_ff = |v_ref| / (|v_ref| + v_in)
 * 4. 限幅输出占空比
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] v_ref 输出电压参考值 (V)
 * @param[in] v_out 输出电压反馈值 (V)
 * @param[in] v_in 输入电压 (V)
 * @param[out] duty_cycle 计算得到的占空比 [0, 1]
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_buck_boost_voltage_mode_execute(
    cal_buck_boost_voltage_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t v_in,
    cal_real_t* duty_cycle
);

/**
 * @brief 重置Buck-Boost变换器电压模式控制器
 * 
 * 清除PID控制器的积分和历史状态
 * 
 * @param[in,out] controller 控制器实例指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 */
cal_error_t cal_buck_boost_voltage_mode_reset(cal_buck_boost_voltage_mode_t* controller);

/**
 * @brief 设置Buck-Boost变换器电压模式控制器的电压参考值
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] v_ref 电压参考值 (V)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 */
cal_error_t cal_buck_boost_voltage_mode_set_vref(
    cal_buck_boost_voltage_mode_t* controller,
    cal_real_t v_ref
);

/* ========== 电流模式控制函数 ========== */

/**
 * @brief 初始化Buck-Boost变换器电流模式控制器
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] config 配置参数指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_buck_boost_current_mode_init(
    cal_buck_boost_current_mode_t* controller,
    const cal_buck_boost_current_mode_config_t* config
);

/**
 * @brief 执行Buck-Boost变换器电流模式控制
 * 
 * 双环控制算法：
 * 1. 外环（电压环）：根据电压误差计算电流参考值
 *    i_ref = voltage_pid(v_ref - v_out)
 * 2. 电流限幅：限制电流参考值在安全范围内
 * 3. 内环（电流环）：根据电流误差计算占空比
 *    duty = current_pid(i_ref - i_L)
 * 4. 占空比限幅
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] v_ref 输出电压参考值 (V)
 * @param[in] v_out 输出电压反馈值 (V)
 * @param[in] i_L 电感电流反馈值 (A)
 * @param[in] v_in 输入电压 (V)
 * @param[out] duty_cycle 计算得到的占空比 [0, 1]
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_buck_boost_current_mode_execute(
    cal_buck_boost_current_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t i_L,
    cal_real_t v_in,
    cal_real_t* duty_cycle
);

/**
 * @brief 重置Buck-Boost变换器电流模式控制器
 * 
 * 清除电压环和电流环PID控制器的积分和历史状态
 * 
 * @param[in,out] controller 控制器实例指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 */
cal_error_t cal_buck_boost_current_mode_reset(cal_buck_boost_current_mode_t* controller);

/**
 * @brief 设置Buck-Boost变换器电流模式控制器的电压参考值
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] v_ref 电压参考值 (V)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 */
cal_error_t cal_buck_boost_current_mode_set_vref(
    cal_buck_boost_current_mode_t* controller,
    cal_real_t v_ref
);

/**
 * @brief 设置Buck-Boost变换器电流模式控制器的电流限制
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] i_limit 电流限制值 (A)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数（负电流）
 */
cal_error_t cal_buck_boost_current_mode_set_current_limit(
    cal_buck_boost_current_mode_t* controller,
    cal_real_t i_limit
);

#ifdef __cplusplus
}
#endif

#endif /* CAL_BUCK_BOOST_H */
