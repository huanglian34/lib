/**
 * @file cal_luenberger_observer.h
 * @brief 龙伯格观测器（Luenberger Observer）
 * 
 * 用于状态估计的经典观测器设计方法
 * 适用于线性系统的状态估计
 */

#ifndef CAL_LUENBERGER_OBSERVER_H
#define CAL_LUENBERGER_OBSERVER_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_matrix.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 龙伯格观测器配置参数
 */
typedef struct {
    uint32_t state_dim;         /**< 状态维度 n */
    uint32_t output_dim;        /**< 输出维度 p */
    uint32_t input_dim;         /**< 输入维度 m */
    cal_real_t sample_time;     /**< 采样时间 (s) */
    
    // 系统矩阵（离散时间）
    cal_matrix_t A;             /**< 状态转移矩阵 (n x n) */
    cal_matrix_t B;             /**< 输入矩阵 (n x m) */
    cal_matrix_t C;             /**< 输出矩阵 (p x n) */
    
    // 观测器增益矩阵
    cal_matrix_t L;             /**< 观测器增益矩阵 (n x p) */
} cal_luenberger_config_t;

/**
 * @brief 龙伯格观测器状态
 */
typedef struct {
    cal_luenberger_config_t config; /**< 配置参数 */
    
    cal_matrix_t x_est;         /**< 估计的状态向量 (n x 1) */
    cal_matrix_t y_est;         /**< 估计的输出向量 (p x 1) */
    
    // 工作缓冲区
    cal_matrix_t temp_n1;       /**< 临时向量 (n x 1) */
    cal_matrix_t temp_n2;       /**< 临时向量 (n x 1) */
    cal_matrix_t temp_p1;       /**< 临时向量 (p x 1) */
} cal_luenberger_t;

/**
 * @brief 初始化龙伯格观测器
 * 
 * @param observer 观测器实例指针
 * @param config 配置参数指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_luenberger_init(cal_luenberger_t* observer, 
                                const cal_luenberger_config_t* config);

/**
 * @brief 释放龙伯格观测器资源
 * 
 * @param observer 观测器实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_luenberger_free(cal_luenberger_t* observer);

/**
 * @brief 执行龙伯格观测器（状态估计）
 * 
 * 观测器方程：
 * x_est(k+1) = A*x_est(k) + B*u(k) + L*(y(k) - C*x_est(k))
 * 
 * @param observer 观测器实例指针
 * @param u 输入向量 (m x 1)
 * @param y 测量输出向量 (p x 1)
 * @return cal_error_t 错误码
 */
cal_error_t cal_luenberger_execute(cal_luenberger_t* observer,
                                   const cal_matrix_t* u,
                                   const cal_matrix_t* y);

/**
 * @brief 获取估计的状态向量
 * 
 * @param observer 观测器实例指针
 * @param x_est 输出状态向量指针 (n x 1)
 * @return cal_error_t 错误码
 */
cal_error_t cal_luenberger_get_state(const cal_luenberger_t* observer,
                                     cal_matrix_t* x_est);

/**
 * @brief 设置初始状态估计
 * 
 * @param observer 观测器实例指针
 * @param x0 初始状态向量 (n x 1)
 * @return cal_error_t 错误码
 */
cal_error_t cal_luenberger_set_initial_state(cal_luenberger_t* observer,
                                             const cal_matrix_t* x0);

/**
 * @brief 重置龙伯格观测器状态
 * 
 * @param observer 观测器实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_luenberger_reset(cal_luenberger_t* observer);

/**
 * @brief 设计观测器增益矩阵（极点配置法）
 * 
 * 根据期望的观测器极点设计增益矩阵L
 * 注意：这是一个辅助函数，实际应用中可能需要使用MATLAB等工具离线计算
 * 
 * @param A 状态转移矩阵 (n x n)
 * @param C 输出矩阵 (p x n)
 * @param poles 期望的观测器极点数组 (长度为n)
 * @param L 输出增益矩阵 (n x p)
 * @return cal_error_t 错误码
 */
cal_error_t cal_luenberger_design_gain(const cal_matrix_t* A,
                                       const cal_matrix_t* C,
                                       const cal_real_t* poles,
                                       cal_matrix_t* L);

#ifdef __cplusplus
}
#endif

#endif /* CAL_LUENBERGER_OBSERVER_H */
