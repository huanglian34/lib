/**
 * @file cal_mpc.h
 * @brief 模型预测控制（Model Predictive Control, MPC）
 * 
 * 模型预测控制是一种先进的控制策略，具有以下特点：
 * 1. 基于系统模型进行多步预测
 * 2. 滚动优化求解最优控制序列
 * 3. 能够显式处理约束条件
 * 4. 只实施当前时刻的控制量，下一时刻重新优化
 * 
 * MPC控制器包含三个核心部分：
 * 1. 预测模型：基于状态空间模型预测未来输出
 * 2. 滚动优化：在预测时域内求解最优控制序列
 * 3. 约束处理：处理输入、输出和状态约束
 * 
 * 数学原理：
 * - 状态空间模型：x(k+1) = A*x(k) + B*u(k)
 *                  y(k) = C*x(k)
 * - 目标函数：J = Σ[||y(k+i) - r(k+i)||²_Q + ||u(k+i)||²_R]
 * - 约束条件：u_min ≤ u(k+i) ≤ u_max
 *            y_min ≤ y(k+i) ≤ y_max
 * 
 * 本实现采用简化的MPC算法：
 * - 使用梯度下降法求解优化问题
 * - 支持输入和输出约束
 * - 适用于单输入单输出（SISO）系统
 */

#ifndef CAL_MPC_H
#define CAL_MPC_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief MPC控制器配置参数
 */
typedef struct {
    uint32_t prediction_horizon;    /**< 预测时域长度 N_p */
    uint32_t control_horizon;       /**< 控制时域长度 N_c (N_c ≤ N_p) */
    uint32_t state_dim;             /**< 状态维度 n_x */
    cal_real_t* A;                  /**< 状态转移矩阵 A (n_x × n_x) */
    cal_real_t* B;                  /**< 控制输入矩阵 B (n_x × 1) */
    cal_real_t* C;                  /**< 输出矩阵 C (1 × n_x) */
    cal_real_t Q;                   /**< 输出误差权重 */
    cal_real_t R;                   /**< 控制输入权重 */
    cal_real_t u_min;               /**< 控制输入下限 */
    cal_real_t u_max;               /**< 控制输入上限 */
    cal_real_t y_min;               /**< 输出下限 */
    cal_real_t y_max;               /**< 输出上限 */
    cal_real_t sample_time;         /**< 采样时间（秒） */
    uint32_t max_iterations;        /**< 优化最大迭代次数 */
    cal_real_t tolerance;           /**< 优化收敛容差 */
} cal_mpc_config_t;

/**
 * @brief MPC控制器状态
 */
typedef struct {
    cal_mpc_config_t config;        /**< 配置参数 */
    cal_real_t* state;              /**< 当前状态向量 x (n_x × 1) */
    cal_real_t* u_sequence;         /**< 控制序列 (N_c × 1) */
    cal_real_t* y_predicted;        /**< 预测输出序列 (N_p × 1) */
    cal_real_t* x_predicted;        /**< 预测状态序列 (N_p × n_x) */
    cal_real_t prev_u;              /**< 上一时刻控制输入 */
} cal_mpc_t;

/**
 * @brief 初始化MPC控制器
 * 
 * @param mpc MPC控制器实例指针
 * @param config 配置参数指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_mpc_init(cal_mpc_t* mpc, const cal_mpc_config_t* config);

/**
 * @brief 执行MPC控制计算
 * 
 * @param mpc MPC控制器实例指针
 * @param reference 参考值（设定值）
 * @param measurement 测量值（当前输出）
 * @param output 输出指针，存储计算的控制量
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_mpc_execute(cal_mpc_t* mpc, cal_real_t reference, 
                            cal_real_t measurement, cal_real_t* output);

/**
 * @brief 重置MPC控制器状态
 * 
 * @param mpc MPC控制器实例指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_mpc_reset(cal_mpc_t* mpc);

/**
 * @brief 释放MPC控制器资源
 * 
 * @param mpc MPC控制器实例指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_mpc_free(cal_mpc_t* mpc);

/**
 * @brief 设置状态向量
 * 
 * @param mpc MPC控制器实例指针
 * @param state 状态向量指针 (n_x × 1)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_mpc_set_state(cal_mpc_t* mpc, const cal_real_t* state);

/**
 * @brief 获取预测输出序列
 * 
 * @param mpc MPC控制器实例指针
 * @param y_predicted 输出缓冲区指针 (N_p × 1)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_mpc_get_predicted_output(const cal_mpc_t* mpc, cal_real_t* y_predicted);

/**
 * @brief 设置约束条件
 * 
 * @param mpc MPC控制器实例指针
 * @param u_min 控制输入下限
 * @param u_max 控制输入上限
 * @param y_min 输出下限
 * @param y_max 输出上限
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_mpc_set_constraints(cal_mpc_t* mpc, cal_real_t u_min, cal_real_t u_max,
                                    cal_real_t y_min, cal_real_t y_max);

/**
 * @brief 设置权重参数
 * 
 * @param mpc MPC控制器实例指针
 * @param Q 输出误差权重
 * @param R 控制输入权重
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_mpc_set_weights(cal_mpc_t* mpc, cal_real_t Q, cal_real_t R);

#ifdef __cplusplus
}
#endif

#endif /* CAL_MPC_H */
