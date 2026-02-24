/**
 * @file cal_if_startup.h
 * @brief I/F启动算法 - 用于无感电机启动
 * 
 * I/F启动通过开环方式控制电机从静止加速到一定速度，
 * 然后切换到闭环无感控制算法。
 */

#ifndef CAL_IF_STARTUP_H
#define CAL_IF_STARTUP_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief I/F启动配置参数
 */
typedef struct {
    cal_real_t start_freq;      /**< 启动频率 (Hz) */
    cal_real_t end_freq;        /**< 结束频率 (Hz) */
    cal_real_t accel_time;      /**< 加速时间 (s) */
    cal_real_t start_current;   /**< 启动电流 (A) */
    cal_real_t sample_time;     /**< 采样时间 (s) */
} cal_if_startup_config_t;

/**
 * @brief I/F启动状态
 */
typedef struct {
    cal_if_startup_config_t config;  /**< 配置参数 */
    cal_real_t current_freq;         /**< 当前频率 (Hz) */
    cal_real_t current_angle;        /**< 当前角度 (rad) */
    cal_real_t freq_increment;       /**< 频率增量 (Hz/step) */
    cal_real_t elapsed_time;         /**< 已运行时间 (s) */
    uint8_t is_complete;             /**< 启动是否完成 */
} cal_if_startup_t;

/**
 * @brief 初始化I/F启动算法
 * 
 * @param startup I/F启动实例指针
 * @param config 配置参数指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_if_startup_init(cal_if_startup_t* startup, const cal_if_startup_config_t* config);

/**
 * @brief 执行I/F启动算法（单步）
 * 
 * @param startup I/F启动实例指针
 * @param angle 输出角度指针 (rad)
 * @param iq_ref 输出q轴电流参考值指针 (A)
 * @return cal_error_t 错误码
 */
cal_error_t cal_if_startup_execute(cal_if_startup_t* startup, cal_real_t* angle, cal_real_t* iq_ref);

/**
 * @brief 重置I/F启动算法
 * 
 * @param startup I/F启动实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_if_startup_reset(cal_if_startup_t* startup);

/**
 * @brief 检查I/F启动是否完成
 * 
 * @param startup I/F启动实例指针
 * @return uint8_t 1表示完成，0表示未完成
 */
uint8_t cal_if_startup_is_complete(const cal_if_startup_t* startup);

#ifdef __cplusplus
}
#endif

#endif /* CAL_IF_STARTUP_H */
