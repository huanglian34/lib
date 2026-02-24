/**
 * @file cal_inductance_id.h
 * @brief 定子电感辨识算法
 * 
 * 本模块实现定子电感辨识算法，用于自动获取电机定子电感参数。
 * 
 * 算法原理：
 * 在电机静止状态下，施加阶跃电压，测量电流上升过程，根据RL电路特性计算电感：
 * V = R*i + L*di/dt
 * L = (V - R*i) / (di/dt)
 * 
 * 使用线性回归方法拟合电流上升曲线，提高辨识精度。
 */

#ifndef CAL_INDUCTANCE_ID_H
#define CAL_INDUCTANCE_ID_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 电感辨识配置结构
 */
typedef struct {
    cal_real_t test_voltage;      /**< 测试电压 (V) */
    cal_real_t resistance;        /**< 已知定子电阻 (Ω) */
    cal_real_t max_current;       /**< 最大测试电流限制 (A) */
    uint32_t sample_count;        /**< 采样次数 */
    cal_real_t sample_interval;   /**< 采样间隔 (s) */
} cal_inductance_id_config_t;

/**
 * @brief 电感辨识状态结构
 */
typedef struct {
    cal_inductance_id_config_t config;  /**< 配置参数 */
    cal_real_t* time_samples;           /**< 时间采样缓冲区 (s) */
    cal_real_t* current_samples;        /**< 电流采样缓冲区 (A) */
    uint32_t sample_index;              /**< 当前采样索引 */
    cal_real_t inductance;              /**< 辨识结果 (H) */
    cal_real_t confidence;              /**< 置信度 (0-1) */
    uint8_t is_complete;                /**< 辨识是否完成 */
} cal_inductance_id_t;

/**
 * @brief 初始化电感辨识
 * 
 * @param id 电感辨识实例指针
 * @param config 配置参数指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_inductance_id_init(cal_inductance_id_t* id, const cal_inductance_id_config_t* config);

/**
 * @brief 添加采样数据
 * 
 * @param id 电感辨识实例指针
 * @param time 采样时间 (s)
 * @param current 测量电流 (A)
 * @return cal_error_t 错误码
 */
cal_error_t cal_inductance_id_add_sample(cal_inductance_id_t* id, cal_real_t time, cal_real_t current);

/**
 * @brief 计算电感辨识结果
 * 
 * 使用线性回归方法拟合电流上升曲线，计算电感值。
 * 
 * @param id 电感辨识实例指针
 * @param inductance 输出电感值指针 (H)
 * @param confidence 输出置信度指针 (0-1)
 * @return cal_error_t 错误码
 */
cal_error_t cal_inductance_id_calculate(cal_inductance_id_t* id, cal_real_t* inductance, cal_real_t* confidence);

/**
 * @brief 重置电感辨识
 * 
 * @param id 电感辨识实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_inductance_id_reset(cal_inductance_id_t* id);

/**
 * @brief 释放电感辨识资源
 * 
 * @param id 电感辨识实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_inductance_id_deinit(cal_inductance_id_t* id);

#ifdef __cplusplus
}
#endif

#endif // CAL_INDUCTANCE_ID_H
