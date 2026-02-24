/**
 * @file cal_resistance_id.h
 * @brief 定子电阻辨识算法
 * 
 * 本模块实现定子电阻辨识算法，用于自动获取电机定子电阻参数。
 * 
 * 算法原理：
 * 在电机静止状态下，施加直流电压，测量稳态电流，根据欧姆定律计算电阻：
 * Rs = Vdc / Idc
 * 
 * 为提高精度，采用多次测量取平均值的方法。
 */

#ifndef CAL_RESISTANCE_ID_H
#define CAL_RESISTANCE_ID_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 电阻辨识配置结构
 */
typedef struct {
    cal_real_t test_voltage;      /**< 测试电压 (V) */
    cal_real_t min_current;       /**< 最小测试电流阈值 (A) */
    uint32_t sample_count;        /**< 采样次数 */
    cal_real_t sample_interval;   /**< 采样间隔 (s) */
} cal_resistance_id_config_t;

/**
 * @brief 电阻辨识状态结构
 */
typedef struct {
    cal_resistance_id_config_t config;  /**< 配置参数 */
    cal_real_t* voltage_samples;        /**< 电压采样缓冲区 */
    cal_real_t* current_samples;        /**< 电流采样缓冲区 */
    uint32_t sample_index;              /**< 当前采样索引 */
    cal_real_t resistance;              /**< 辨识结果 (Ω) */
    cal_real_t confidence;              /**< 置信度 (0-1) */
    uint8_t is_complete;                /**< 辨识是否完成 */
} cal_resistance_id_t;

/**
 * @brief 初始化电阻辨识
 * 
 * @param id 电阻辨识实例指针
 * @param config 配置参数指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_resistance_id_init(cal_resistance_id_t* id, const cal_resistance_id_config_t* config);

/**
 * @brief 添加采样数据
 * 
 * @param id 电阻辨识实例指针
 * @param voltage 测量电压 (V)
 * @param current 测量电流 (A)
 * @return cal_error_t 错误码
 */
cal_error_t cal_resistance_id_add_sample(cal_resistance_id_t* id, cal_real_t voltage, cal_real_t current);

/**
 * @brief 计算电阻辨识结果
 * 
 * @param id 电阻辨识实例指针
 * @param resistance 输出电阻值指针 (Ω)
 * @param confidence 输出置信度指针 (0-1)
 * @return cal_error_t 错误码
 */
cal_error_t cal_resistance_id_calculate(cal_resistance_id_t* id, cal_real_t* resistance, cal_real_t* confidence);

/**
 * @brief 重置电阻辨识
 * 
 * @param id 电阻辨识实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_resistance_id_reset(cal_resistance_id_t* id);

/**
 * @brief 释放电阻辨识资源
 * 
 * @param id 电阻辨识实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_resistance_id_deinit(cal_resistance_id_t* id);

#ifdef __cplusplus
}
#endif

#endif // CAL_RESISTANCE_ID_H
