/**
 * @file cal_voltage_limit_weakening.h
 * @brief 电压限幅弱磁控制算法
 * 
 * 实现基于电压限幅的弱磁控制算法，用于扩展电机的调速范围。
 * 当电机速度提高导致反电动势接近直流母线电压时，通过注入负d轴电流
 * 来削弱磁场，从而允许更高的速度运行。
 */

#ifndef CAL_VOLTAGE_LIMIT_WEAKENING_H
#define CAL_VOLTAGE_LIMIT_WEAKENING_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 电压限幅弱磁控制器配置结构
 */
typedef struct {
    cal_real_t v_max;           /**< 最大电压限制（V） */
    cal_real_t id_min;          /**< d轴电流最小值（负值，A） */
    cal_real_t ki_weakening;    /**< 弱磁积分系数 */
    cal_real_t dt;              /**< 采样时间（s） */
} cal_voltage_weakening_config_t;

/**
 * @brief 电压限幅弱磁控制器状态结构
 */
typedef struct {
    cal_real_t v_max;           /**< 最大电压限制 */
    cal_real_t id_min;          /**< d轴电流最小值 */
    cal_real_t ki_weakening;    /**< 弱磁积分系数 */
    cal_real_t dt;              /**< 采样时间 */
    cal_real_t id_weakening;    /**< 弱磁d轴电流累积值 */
} cal_voltage_weakening_t;

/**
 * @brief 初始化电压限幅弱磁控制器
 * 
 * @param weakening 弱磁控制器实例指针
 * @param config 配置参数指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_voltage_weakening_init(
    cal_voltage_weakening_t* weakening,
    const cal_voltage_weakening_config_t* config
);

/**
 * @brief 执行电压限幅弱磁控制
 * 
 * @param weakening 弱磁控制器实例指针
 * @param vd 当前d轴电压（V）
 * @param vq 当前q轴电压（V）
 * @param id_ref 原始d轴电流参考值（A）
 * @param id_weakening_out 输出弱磁后的d轴电流参考值（A）
 * @return cal_error_t 错误码
 */
cal_error_t cal_voltage_weakening_execute(
    cal_voltage_weakening_t* weakening,
    cal_real_t vd,
    cal_real_t vq,
    cal_real_t id_ref,
    cal_real_t* id_weakening_out
);

/**
 * @brief 重置电压限幅弱磁控制器
 * 
 * @param weakening 弱磁控制器实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_voltage_weakening_reset(cal_voltage_weakening_t* weakening);

#ifdef __cplusplus
}
#endif

#endif /* CAL_VOLTAGE_LIMIT_WEAKENING_H */
