/**
 * @file cal_overcurrent_protection.h
 * @brief 过流保护算法
 * 
 * 本模块实现电源控制器的过流保护功能。过流保护监测电流反馈，
 * 当电流超过设定阈值时触发保护动作，防止设备损坏。
 * 
 * 过流保护特点：
 * - 瞬时过流保护：电流超过阈值立即触发
 * - 延时过流保护：电流超过阈值持续一定时间后触发
 * - 可配置保护阈值和延时时间
 * - 保护触发后需要手动复位
 * - 支持保护动作计数
 * 
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_OVERCURRENT_PROTECTION_H
#define CAL_OVERCURRENT_PROTECTION_H

#ifdef _MSC_VER
#pragma execution_character_set("utf-8")
#endif

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 过流保护状态枚举
 */
typedef enum {
    CAL_OCP_NORMAL = 0,             /**< 正常状态 */
    CAL_OCP_WARNING,                /**< 警告状态（电流接近阈值） */
    CAL_OCP_TRIGGERED               /**< 保护触发状态 */
} cal_ocp_state_t;

/**
 * @brief 过流保护控制器结构
 */
typedef struct {
    cal_real_t i_threshold;         /**< 过流保护阈值 (A) */
    cal_real_t i_warning;           /**< 过流警告阈值 (A)，通常为阈值的80-90% */
    cal_real_t delay_time;          /**< 延时保护时间 (s) */
    cal_real_t sample_time;         /**< 采样时间 (s) */
    cal_real_t over_current_time;   /**< 过流持续时间累计 (s) */
    uint32_t trigger_count;         /**< 保护触发次数 */
    cal_ocp_state_t state;          /**< 保护状态 */
    uint8_t enable_instant;         /**< 启用瞬时过流保护 */
    uint8_t enable_delay;           /**< 启用延时过流保护 */
} cal_overcurrent_protection_t;

/**
 * @brief 过流保护控制器配置结构
 */
typedef struct {
    cal_real_t i_threshold;         /**< 过流保护阈值 (A) */
    cal_real_t i_warning;           /**< 过流警告阈值 (A)，0表示不启用警告 */
    cal_real_t delay_time;          /**< 延时保护时间 (s)，0表示仅瞬时保护 */
    cal_real_t sample_time;         /**< 控制器采样时间 (s) */
    uint8_t enable_instant;         /**< 启用瞬时过流保护 */
    uint8_t enable_delay;           /**< 启用延时过流保护 */
} cal_overcurrent_protection_config_t;

/**
 * @brief 初始化过流保护控制器
 * 
 * @param[in,out] ocp 过流保护控制器实例指针
 * @param[in] config 配置参数指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_overcurrent_protection_init(
    cal_overcurrent_protection_t* ocp,
    const cal_overcurrent_protection_config_t* config
);

/**
 * @brief 执行过流保护检测
 * 
 * 每个控制周期调用一次，检测电流是否超过保护阈值。
 * 
 * 算法：
 * 1. 检查瞬时过流：如果电流超过阈值且启用瞬时保护，立即触发
 * 2. 检查延时过流：如果电流超过阈值，累计过流时间
 *    - 如果过流时间超过延时时间且启用延时保护，触发保护
 * 3. 如果电流低于阈值，清除过流时间累计
 * 4. 检查警告状态：如果电流超过警告阈值，设置警告状态
 * 
 * @param[in,out] ocp 过流保护控制器实例指针
 * @param[in] i_current 当前电流值 (A)
 * @return cal_error_t 错误码
 *         - CAL_OK: 正常或警告状态
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_OVERFLOW: 保护触发
 */
cal_error_t cal_overcurrent_protection_execute(
    cal_overcurrent_protection_t* ocp,
    cal_real_t i_current
);

/**
 * @brief 检查保护是否触发
 * 
 * @param[in] ocp 过流保护控制器实例指针
 * @return uint8_t 1表示触发，0表示未触发或空指针
 */
uint8_t cal_overcurrent_protection_is_triggered(const cal_overcurrent_protection_t* ocp);

/**
 * @brief 检查是否处于警告状态
 * 
 * @param[in] ocp 过流保护控制器实例指针
 * @return uint8_t 1表示警告，0表示正常或空指针
 */
uint8_t cal_overcurrent_protection_is_warning(const cal_overcurrent_protection_t* ocp);

/**
 * @brief 重置过流保护控制器
 * 
 * 清除保护触发状态和过流时间累计，但保留触发次数计数。
 * 
 * @param[in,out] ocp 过流保护控制器实例指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 */
cal_error_t cal_overcurrent_protection_reset(cal_overcurrent_protection_t* ocp);

/**
 * @brief 清除过流保护触发次数计数
 * 
 * @param[in,out] ocp 过流保护控制器实例指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 */
cal_error_t cal_overcurrent_protection_clear_count(cal_overcurrent_protection_t* ocp);

/**
 * @brief 获取过流保护触发次数
 * 
 * @param[in] ocp 过流保护控制器实例指针
 * @return uint32_t 触发次数，如果空指针返回0
 */
uint32_t cal_overcurrent_protection_get_trigger_count(const cal_overcurrent_protection_t* ocp);

/**
 * @brief 设置过流保护阈值
 * 
 * @param[in,out] ocp 过流保护控制器实例指针
 * @param[in] i_threshold 新的过流保护阈值 (A)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数（非正电流）
 */
cal_error_t cal_overcurrent_protection_set_threshold(
    cal_overcurrent_protection_t* ocp,
    cal_real_t i_threshold
);

#ifdef __cplusplus
}
#endif

#endif /* CAL_OVERCURRENT_PROTECTION_H */
