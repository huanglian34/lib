/**
 * @file cal_sliding_mode.h
 * @brief 滑模控制（Sliding Mode Control, SMC）
 * 
 * 滑模控制是一种非线性鲁棒控制方法，具有以下特点：
 * 1. 对参数变化和外部扰动具有强鲁棒性
 * 2. 响应速度快
 * 3. 实现简单
 * 
 * 滑模控制包含三个核心部分：
 * 1. 滑模面设计：定义系统期望的动态特性
 * 2. 趋近律：设计控制律使系统状态趋近滑模面
 * 3. 抖振抑制：减少高频抖振现象
 * 
 * 数学原理：
 * - 滑模面：s = c*e + de/dt，其中e为误差
 * - 趋近律：ds/dt = -ε*sgn(s) - k*s
 * - 控制律：u = u_eq + u_sw
 *   - u_eq：等效控制（保持在滑模面上）
 *   - u_sw：切换控制（驱动状态到滑模面）
 */

#ifndef CAL_SLIDING_MODE_H
#define CAL_SLIDING_MODE_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 趋近律类型
 */
typedef enum {
    CAL_SMC_CONSTANT_RATE,      /**< 等速趋近律：ds/dt = -ε*sgn(s) */
    CAL_SMC_EXPONENTIAL,         /**< 指数趋近律：ds/dt = -ε*sgn(s) - k*s */
    CAL_SMC_POWER_RATE,          /**< 幂次趋近律：ds/dt = -ε*|s|^α*sgn(s) - k*s */
    CAL_SMC_FAST_TERMINAL        /**< 快速终端趋近律：ds/dt = -α*|s|^p*sgn(s) - β*|s|^q*sgn(s) */
} cal_smc_reaching_law_t;

/**
 * @brief 抖振抑制方法
 */
typedef enum {
    CAL_SMC_NO_SUPPRESSION,      /**< 无抖振抑制（标准符号函数） */
    CAL_SMC_BOUNDARY_LAYER,      /**< 边界层法（饱和函数） */
    CAL_SMC_SMOOTH_FUNCTION,     /**< 平滑函数法（双曲正切函数） */
    CAL_SMC_OBSERVER_BASED       /**< 基于观测器的方法 */
} cal_smc_chattering_suppression_t;

/**
 * @brief 滑模控制器配置参数
 */
typedef struct {
    cal_real_t c;                           /**< 滑模面系数（c > 0） */
    cal_smc_reaching_law_t reaching_law;    /**< 趋近律类型 */
    cal_real_t epsilon;                     /**< 趋近律参数ε（ε > 0） */
    cal_real_t k;                           /**< 趋近律参数k（k > 0） */
    cal_real_t alpha;                       /**< 幂次/终端趋近律参数α */
    cal_real_t beta;                        /**< 快速终端趋近律参数β */
    cal_real_t p;                           /**< 幂次参数p（0 < p < 1） */
    cal_real_t q;                           /**< 幂次参数q（p < q < 1） */
    cal_smc_chattering_suppression_t suppression; /**< 抖振抑制方法 */
    cal_real_t boundary_thickness;          /**< 边界层厚度δ（δ > 0） */
    cal_real_t smooth_factor;               /**< 平滑因子（用于双曲正切函数） */
    cal_real_t output_max;                  /**< 输出上限 */
    cal_real_t output_min;                  /**< 输出下限 */
    cal_real_t sample_time;                 /**< 采样时间（秒） */
} cal_smc_config_t;

/**
 * @brief 滑模控制器状态
 */
typedef struct {
    cal_smc_config_t config;    /**< 配置参数 */
    cal_real_t prev_error;      /**< 上一次误差 */
    cal_real_t prev_s;          /**< 上一次滑模面值 */
    cal_real_t integral_s;      /**< 滑模面积分（用于某些趋近律） */
} cal_smc_t;

/**
 * @brief 初始化滑模控制器
 * 
 * @param smc 滑模控制器实例指针
 * @param config 配置参数指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_smc_init(cal_smc_t* smc, const cal_smc_config_t* config);

/**
 * @brief 执行滑模控制计算
 * 
 * @param smc 滑模控制器实例指针
 * @param setpoint 设定值（目标值）
 * @param feedback 反馈值（当前值）
 * @param output 输出指针，存储计算结果
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_smc_execute(cal_smc_t* smc, cal_real_t setpoint, 
                            cal_real_t feedback, cal_real_t* output);

/**
 * @brief 重置滑模控制器状态
 * 
 * @param smc 滑模控制器实例指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_smc_reset(cal_smc_t* smc);

/**
 * @brief 获取当前滑模面值
 * 
 * @param smc 滑模控制器实例指针
 * @param s 输出滑模面值指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_smc_get_sliding_surface(const cal_smc_t* smc, cal_real_t* s);

/**
 * @brief 设置滑模面系数
 * 
 * @param smc 滑模控制器实例指针
 * @param c 滑模面系数（c > 0）
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_smc_set_sliding_coefficient(cal_smc_t* smc, cal_real_t c);

/**
 * @brief 设置趋近律参数
 * 
 * @param smc 滑模控制器实例指针
 * @param epsilon 趋近律参数ε（ε > 0）
 * @param k 趋近律参数k（k > 0）
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_smc_set_reaching_params(cal_smc_t* smc, cal_real_t epsilon, cal_real_t k);

/**
 * @brief 设置边界层厚度（用于抖振抑制）
 * 
 * @param smc 滑模控制器实例指针
 * @param thickness 边界层厚度δ（δ > 0）
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_smc_set_boundary_thickness(cal_smc_t* smc, cal_real_t thickness);

#ifdef __cplusplus
}
#endif

#endif /* CAL_SLIDING_MODE_H */
