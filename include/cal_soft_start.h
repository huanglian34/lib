/**
 * @file cal_soft_start.h
 * @brief 软启动算法
 * 
 * 本模块实现电源控制器的软启动功能。软启动通过逐渐增加输出电压参考值，
 * 避免启动时的电流冲击和电压过冲，保护电源和负载。
 * 
 * 软启动算法特点：
 * - 线性斜坡启动：输出电压参考值线性增加
 * - 可配置启动时间
 * - 启动完成检测
 * - 支持启动中止和重启
 * 
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_SOFT_START_H
#define CAL_SOFT_START_H

#ifdef _MSC_VER
#pragma execution_character_set("utf-8")
#endif

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 软启动状态枚举
 */
typedef enum {
    CAL_SOFT_START_IDLE = 0,        /**< 空闲状态，未启动 */
    CAL_SOFT_START_RAMPING,         /**< 斜坡上升中 */
    CAL_SOFT_START_COMPLETED        /**< 启动完成 */
} cal_soft_start_state_t;

/**
 * @brief 软启动控制器结构
 */
typedef struct {
    cal_real_t v_target;            /**< 目标输出电压 (V) */
    cal_real_t v_current;           /**< 当前输出电压参考值 (V) */
    cal_real_t ramp_rate;           /**< 斜坡上升速率 (V/s) */
    cal_real_t sample_time;         /**< 采样时间 (s) */
    cal_real_t v_step;              /**< 每次采样的电压增量 (V) */
    cal_soft_start_state_t state;   /**< 软启动状态 */
} cal_soft_start_t;

/**
 * @brief 软启动控制器配置结构
 */
typedef struct {
    cal_real_t startup_time;        /**< 启动时间 (s)，从0V到目标电压的时间 */
    cal_real_t sample_time;         /**< 控制器采样时间 (s) */
} cal_soft_start_config_t;

/**
 * @brief 初始化软启动控制器
 * 
 * @param[in,out] soft_start 软启动控制器实例指针
 * @param[in] config 配置参数指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数（启动时间或采样时间非正）
 */
cal_error_t cal_soft_start_init(
    cal_soft_start_t* soft_start,
    const cal_soft_start_config_t* config
);

/**
 * @brief 启动软启动过程
 * 
 * 设置目标电压并开始软启动斜坡上升过程。
 * 
 * @param[in,out] soft_start 软启动控制器实例指针
 * @param[in] v_target 目标输出电压 (V)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数（负电压）
 */
cal_error_t cal_soft_start_begin(
    cal_soft_start_t* soft_start,
    cal_real_t v_target
);

/**
 * @brief 执行软启动控制
 * 
 * 每个控制周期调用一次，更新当前电压参考值。
 * 
 * 算法：
 * 1. 如果处于RAMPING状态，增加当前电压参考值
 * 2. 如果达到目标电压，切换到COMPLETED状态
 * 3. 返回当前电压参考值
 * 
 * @param[in,out] soft_start 软启动控制器实例指针
 * @param[out] v_ref 输出电压参考值 (V)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 */
cal_error_t cal_soft_start_execute(
    cal_soft_start_t* soft_start,
    cal_real_t* v_ref
);

/**
 * @brief 检查软启动是否完成
 * 
 * @param[in] soft_start 软启动控制器实例指针
 * @return uint8_t 1表示完成，0表示未完成或空指针
 */
uint8_t cal_soft_start_is_completed(const cal_soft_start_t* soft_start);

/**
 * @brief 重置软启动控制器
 * 
 * 将控制器重置到IDLE状态，清除当前电压参考值。
 * 
 * @param[in,out] soft_start 软启动控制器实例指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 */
cal_error_t cal_soft_start_reset(cal_soft_start_t* soft_start);

/**
 * @brief 中止软启动过程
 * 
 * 立即停止软启动，保持当前电压参考值。
 * 
 * @param[in,out] soft_start 软启动控制器实例指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 */
cal_error_t cal_soft_start_abort(cal_soft_start_t* soft_start);

#ifdef __cplusplus
}
#endif

#endif /* CAL_SOFT_START_H */
