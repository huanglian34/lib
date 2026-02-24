/**
 * @file cal_rls.h
 * @brief 递推最小二乘法（RLS）参数辨识算法
 * 
 * 本模块实现递推最小二乘法（Recursive Least Squares, RLS）算法，
 * 用于在线参数辨识和自适应控制。
 * 
 * 算法原理：
 * RLS算法是一种在线参数估计方法，通过递推方式更新参数估计值。
 * 
 * 标准RLS递推公式：
 * K(k) = P(k-1) * φ(k) / (λ + φ(k)^T * P(k-1) * φ(k))
 * θ(k) = θ(k-1) + K(k) * (y(k) - φ(k)^T * θ(k-1))
 * P(k) = (P(k-1) - K(k) * φ(k)^T * P(k-1)) / λ
 * 
 * 其中：
 * - θ(k): 参数估计向量
 * - φ(k): 回归向量（输入数据）
 * - y(k): 输出测量值
 * - P(k): 协方差矩阵
 * - K(k): 增益向量
 * - λ: 遗忘因子 (0 < λ ≤ 1)
 * 
 * 遗忘因子λ的作用：
 * - λ = 1: 标准RLS，所有数据权重相同
 * - λ < 1: 指数遗忘RLS，旧数据权重指数衰减，适用于时变系统
 * - 典型值：λ = 0.95 ~ 0.99
 */

#ifndef CAL_RLS_H
#define CAL_RLS_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief RLS算法配置结构
 */
typedef struct {
    uint32_t param_count;         /**< 参数个数（θ向量维度） */
    cal_real_t forgetting_factor; /**< 遗忘因子 λ (0 < λ ≤ 1) */
    cal_real_t initial_covariance; /**< 初始协方差矩阵对角元素值（通常为大正数，如1000） */
} cal_rls_config_t;

/**
 * @brief RLS算法状态结构
 */
typedef struct {
    cal_rls_config_t config;      /**< 配置参数 */
    cal_real_t* theta;            /**< 参数估计向量 θ (param_count x 1) */
    cal_real_t* P;                /**< 协方差矩阵 P (param_count x param_count) */
    cal_real_t* K;                /**< 增益向量 K (param_count x 1) */
    cal_real_t* temp_vector;      /**< 临时向量缓冲区 (param_count x 1) */
    cal_real_t* temp_matrix;      /**< 临时矩阵缓冲区 (param_count x param_count) */
    uint32_t update_count;        /**< 更新次数计数器 */
} cal_rls_t;

/**
 * @brief 初始化RLS算法
 * 
 * @param rls RLS实例指针
 * @param config 配置参数指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_rls_init(cal_rls_t* rls, const cal_rls_config_t* config);

/**
 * @brief 更新RLS参数估计
 * 
 * 使用新的测量数据更新参数估计值。
 * 
 * @param rls RLS实例指针
 * @param phi 回归向量 φ(k) (param_count x 1)
 * @param y 输出测量值 y(k)
 * @return cal_error_t 错误码
 */
cal_error_t cal_rls_update(cal_rls_t* rls, const cal_real_t* phi, cal_real_t y);

/**
 * @brief 获取当前参数估计值
 * 
 * @param rls RLS实例指针
 * @param theta 输出参数估计向量指针 (param_count x 1)
 * @return cal_error_t 错误码
 */
cal_error_t cal_rls_get_parameters(const cal_rls_t* rls, cal_real_t* theta);

/**
 * @brief 设置遗忘因子
 * 
 * 允许在运行时动态调整遗忘因子。
 * 
 * @param rls RLS实例指针
 * @param forgetting_factor 新的遗忘因子 (0 < λ ≤ 1)
 * @return cal_error_t 错误码
 */
cal_error_t cal_rls_set_forgetting_factor(cal_rls_t* rls, cal_real_t forgetting_factor);

/**
 * @brief 重置RLS算法
 * 
 * 重置参数估计值和协方差矩阵到初始状态。
 * 
 * @param rls RLS实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_rls_reset(cal_rls_t* rls);

/**
 * @brief 释放RLS算法资源
 * 
 * @param rls RLS实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_rls_deinit(cal_rls_t* rls);

#ifdef __cplusplus
}
#endif

#endif // CAL_RLS_H
