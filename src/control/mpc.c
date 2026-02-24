/**
 * @file mpc.c
 * @brief 模型预测控制（Model Predictive Control, MPC）实现
 * 
 * 实现了基于梯度下降的简化MPC算法，适用于SISO系统
 */

#include "cal_mpc.h"
#include "cal_math.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

/**
 * @brief 矩阵向量乘法：y = A * x
 * 
 * @param A 矩阵 (m × n)
 * @param x 向量 (n × 1)
 * @param y 结果向量 (m × 1)
 * @param m 矩阵行数
 * @param n 矩阵列数
 */
static void matrix_vector_multiply(const cal_real_t* A, const cal_real_t* x, 
                                   cal_real_t* y, uint32_t m, uint32_t n) {
    for (uint32_t i = 0; i < m; i++) {
        y[i] = (cal_real_t)0.0;
        for (uint32_t j = 0; j < n; j++) {
            y[i] += A[i * n + j] * x[j];
        }
    }
}

/**
 * @brief 向量加法：z = x + y
 * 
 * @param x 向量1 (n × 1)
 * @param y 向量2 (n × 1)
 * @param z 结果向量 (n × 1)
 * @param n 向量维度
 */
static void vector_add(const cal_real_t* x, const cal_real_t* y, 
                      cal_real_t* z, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) {
        z[i] = x[i] + y[i];
    }
}

/**
 * @brief 向量数乘：y = alpha * x
 * 
 * @param x 输入向量 (n × 1)
 * @param alpha 标量
 * @param y 结果向量 (n × 1)
 * @param n 向量维度
 */
static void vector_scale(const cal_real_t* x, cal_real_t alpha, 
                        cal_real_t* y, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) {
        y[i] = alpha * x[i];
    }
}

/**
 * @brief 约束投影：将值限制在[min, max]范围内
 * 
 * @param value 输入值
 * @param min 下限
 * @param max 上限
 * @return 约束后的值
 */
static cal_real_t constrain(cal_real_t value, cal_real_t min, cal_real_t max) {
    if (value < min) {
        return min;
    } else if (value > max) {
        return max;
    } else {
        return value;
    }
}

/**
 * @brief 预测未来状态和输出
 * 
 * @param mpc MPC控制器实例指针
 * @param u_sequence 控制序列 (N_c × 1)
 */
static void predict_trajectory(cal_mpc_t* mpc, const cal_real_t* u_sequence) {
    uint32_t n_x = mpc->config.state_dim;
    uint32_t N_p = mpc->config.prediction_horizon;
    uint32_t N_c = mpc->config.control_horizon;
    
    /* 临时状态向量 */
    cal_real_t* x_temp = (cal_real_t*)malloc(n_x * sizeof(cal_real_t));
    cal_real_t* x_next = (cal_real_t*)malloc(n_x * sizeof(cal_real_t));
    cal_real_t* Bu = (cal_real_t*)malloc(n_x * sizeof(cal_real_t));
    
    if (x_temp == NULL || x_next == NULL || Bu == NULL) {
        /* 内存分配失败，使用零预测 */
        for (uint32_t i = 0; i < N_p; i++) {
            mpc->y_predicted[i] = (cal_real_t)0.0;
        }
        free(x_temp);
        free(x_next);
        free(Bu);
        return;
    }
    
    /* 初始化为当前状态 */
    memcpy(x_temp, mpc->state, n_x * sizeof(cal_real_t));
    
    /* 预测时域内的状态和输出 */
    for (uint32_t i = 0; i < N_p; i++) {
        /* 确定当前步的控制输入 */
        cal_real_t u_current;
        if (i < N_c) {
            u_current = u_sequence[i];
        } else {
            /* 控制时域之后，保持最后一个控制量 */
            u_current = u_sequence[N_c - 1];
        }
        
        /* 应用约束 */
        u_current = constrain(u_current, mpc->config.u_min, mpc->config.u_max);
        
        /* 计算 B * u */
        vector_scale(mpc->config.B, u_current, Bu, n_x);
        
        /* 状态更新：x(k+1) = A*x(k) + B*u(k) */
        matrix_vector_multiply(mpc->config.A, x_temp, x_next, n_x, n_x);
        vector_add(x_next, Bu, x_temp, n_x);
        
        /* 保存预测状态 */
        memcpy(&mpc->x_predicted[i * n_x], x_temp, n_x * sizeof(cal_real_t));
        
        /* 计算输出：y(k) = C*x(k) */
        cal_real_t y = (cal_real_t)0.0;
        for (uint32_t j = 0; j < n_x; j++) {
            y += mpc->config.C[j] * x_temp[j];
        }
        
        /* 应用输出约束 */
        y = constrain(y, mpc->config.y_min, mpc->config.y_max);
        
        mpc->y_predicted[i] = y;
    }
    
    free(x_temp);
    free(x_next);
    free(Bu);
}

/**
 * @brief 计算目标函数值
 * 
 * @param mpc MPC控制器实例指针
 * @param reference 参考值
 * @param u_sequence 控制序列 (N_c × 1)
 * @return 目标函数值
 */
static cal_real_t compute_cost(cal_mpc_t* mpc, cal_real_t reference, 
                               const cal_real_t* u_sequence) {
    /* 预测轨迹 */
    predict_trajectory(mpc, u_sequence);
    
    cal_real_t cost = (cal_real_t)0.0;
    uint32_t N_p = mpc->config.prediction_horizon;
    uint32_t N_c = mpc->config.control_horizon;
    
    /* 输出误差代价：Σ Q * (y - r)² */
    for (uint32_t i = 0; i < N_p; i++) {
        cal_real_t error = mpc->y_predicted[i] - reference;
        cost += mpc->config.Q * error * error;
    }
    
    /* 控制输入代价：Σ R * u² */
    for (uint32_t i = 0; i < N_c; i++) {
        cost += mpc->config.R * u_sequence[i] * u_sequence[i];
    }
    
    /* 控制增量代价（平滑性）：Σ R * Δu² */
    cal_real_t prev_u = mpc->prev_u;
    for (uint32_t i = 0; i < N_c; i++) {
        cal_real_t delta_u = u_sequence[i] - prev_u;
        cost += (cal_real_t)0.1 * mpc->config.R * delta_u * delta_u;
        prev_u = u_sequence[i];
    }
    
    return cost;
}

/**
 * @brief 使用梯度下降法优化控制序列
 * 
 * @param mpc MPC控制器实例指针
 * @param reference 参考值
 */
static void optimize_control_sequence(cal_mpc_t* mpc, cal_real_t reference) {
    uint32_t N_c = mpc->config.control_horizon;
    uint32_t max_iter = mpc->config.max_iterations;
    cal_real_t tolerance = mpc->config.tolerance;
    
    /* 梯度和临时控制序列 */
    cal_real_t* gradient = (cal_real_t*)malloc(N_c * sizeof(cal_real_t));
    cal_real_t* u_temp = (cal_real_t*)malloc(N_c * sizeof(cal_real_t));
    
    if (gradient == NULL || u_temp == NULL) {
        /* 内存分配失败，保持当前控制序列 */
        free(gradient);
        free(u_temp);
        return;
    }
    
    /* 初始步长 */
    cal_real_t alpha = (cal_real_t)0.1;
    
    /* 梯度下降迭代 */
    for (uint32_t iter = 0; iter < max_iter; iter++) {
        /* 计算当前代价 */
        cal_real_t cost_current = compute_cost(mpc, reference, mpc->u_sequence);
        
        /* 数值梯度计算（有限差分法） */
        const cal_real_t epsilon = (cal_real_t)1e-4;
        for (uint32_t i = 0; i < N_c; i++) {
            /* 保存原值 */
            cal_real_t u_original = mpc->u_sequence[i];
            
            /* 前向差分 */
            mpc->u_sequence[i] = u_original + epsilon;
            cal_real_t cost_plus = compute_cost(mpc, reference, mpc->u_sequence);
            
            /* 计算梯度 */
            gradient[i] = (cost_plus - cost_current) / epsilon;
            
            /* 恢复原值 */
            mpc->u_sequence[i] = u_original;
        }
        
        /* 梯度下降更新 */
        cal_real_t gradient_norm = (cal_real_t)0.0;
        for (uint32_t i = 0; i < N_c; i++) {
            u_temp[i] = mpc->u_sequence[i] - alpha * gradient[i];
            /* 应用约束投影 */
            u_temp[i] = constrain(u_temp[i], mpc->config.u_min, mpc->config.u_max);
            gradient_norm += gradient[i] * gradient[i];
        }
        gradient_norm = (cal_real_t)sqrt((double)gradient_norm);
        
        /* 检查收敛 */
        if (gradient_norm < tolerance) {
            memcpy(mpc->u_sequence, u_temp, N_c * sizeof(cal_real_t));
            break;
        }
        
        /* 线搜索：确保代价下降 */
        cal_real_t cost_new = compute_cost(mpc, reference, u_temp);
        if (cost_new < cost_current) {
            /* 接受更新 */
            memcpy(mpc->u_sequence, u_temp, N_c * sizeof(cal_real_t));
            /* 增加步长 */
            alpha *= (cal_real_t)1.1;
            if (alpha > (cal_real_t)1.0) {
                alpha = (cal_real_t)1.0;
            }
        } else {
            /* 拒绝更新，减小步长 */
            alpha *= (cal_real_t)0.5;
            if (alpha < (cal_real_t)1e-6) {
                break;  /* 步长过小，停止优化 */
            }
        }
    }
    
    free(gradient);
    free(u_temp);
}

/**
 * @brief 初始化MPC控制器
 */
cal_error_t cal_mpc_init(cal_mpc_t* mpc, const cal_mpc_config_t* config) {
    /* 参数验证 */
    if (mpc == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->A == NULL || config->B == NULL || config->C == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->prediction_horizon == 0 || config->control_horizon == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->control_horizon > config->prediction_horizon) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->state_dim == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->Q < (cal_real_t)0.0 || config->R < (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->u_min > config->u_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->y_min > config->y_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->sample_time <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* 复制配置参数 */
    mpc->config = *config;
    
    /* 分配内存 */
    uint32_t n_x = config->state_dim;
    uint32_t N_p = config->prediction_horizon;
    uint32_t N_c = config->control_horizon;
    
    mpc->state = (cal_real_t*)calloc(n_x, sizeof(cal_real_t));
    mpc->u_sequence = (cal_real_t*)calloc(N_c, sizeof(cal_real_t));
    mpc->y_predicted = (cal_real_t*)calloc(N_p, sizeof(cal_real_t));
    mpc->x_predicted = (cal_real_t*)calloc(N_p * n_x, sizeof(cal_real_t));
    
    if (mpc->state == NULL || mpc->u_sequence == NULL || 
        mpc->y_predicted == NULL || mpc->x_predicted == NULL) {
        /* 内存分配失败，清理并返回错误 */
        free(mpc->state);
        free(mpc->u_sequence);
        free(mpc->y_predicted);
        free(mpc->x_predicted);
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* 初始化状态 */
    mpc->prev_u = (cal_real_t)0.0;
    
    return CAL_OK;
}

/**
 * @brief 执行MPC控制计算
 */
cal_error_t cal_mpc_execute(cal_mpc_t* mpc, cal_real_t reference, 
                            cal_real_t measurement, cal_real_t* output) {
    /* 参数验证 */
    if (mpc == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* 状态估计（简化：假设状态可观测或使用观测器） */
    /* 这里使用简单的输出反馈更新第一个状态 */
    if (mpc->config.state_dim > 0) {
        mpc->state[0] = measurement;
    }
    
    /* 滚动优化：求解最优控制序列 */
    optimize_control_sequence(mpc, reference);
    
    /* 实施控制：只使用控制序列的第一个元素 */
    cal_real_t u_optimal = mpc->u_sequence[0];
    
    /* 应用约束 */
    u_optimal = constrain(u_optimal, mpc->config.u_min, mpc->config.u_max);
    
    /* 保存当前控制量 */
    mpc->prev_u = u_optimal;
    
    /* 滚动时域：将控制序列向前移动一步 */
    uint32_t N_c = mpc->config.control_horizon;
    for (uint32_t i = 0; i < N_c - 1; i++) {
        mpc->u_sequence[i] = mpc->u_sequence[i + 1];
    }
    /* 最后一个元素保持不变 */
    
    *output = u_optimal;
    
    return CAL_OK;
}

/**
 * @brief 重置MPC控制器状态
 */
cal_error_t cal_mpc_reset(cal_mpc_t* mpc) {
    /* 参数验证 */
    if (mpc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* 重置状态向量 */
    if (mpc->state != NULL) {
        memset(mpc->state, 0, mpc->config.state_dim * sizeof(cal_real_t));
    }
    
    /* 重置控制序列 */
    if (mpc->u_sequence != NULL) {
        memset(mpc->u_sequence, 0, mpc->config.control_horizon * sizeof(cal_real_t));
    }
    
    /* 重置预测序列 */
    if (mpc->y_predicted != NULL) {
        memset(mpc->y_predicted, 0, mpc->config.prediction_horizon * sizeof(cal_real_t));
    }
    
    if (mpc->x_predicted != NULL) {
        memset(mpc->x_predicted, 0, 
               mpc->config.prediction_horizon * mpc->config.state_dim * sizeof(cal_real_t));
    }
    
    /* 重置上一时刻控制量 */
    mpc->prev_u = (cal_real_t)0.0;
    
    return CAL_OK;
}

/**
 * @brief 释放MPC控制器资源
 */
cal_error_t cal_mpc_free(cal_mpc_t* mpc) {
    /* 参数验证 */
    if (mpc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* 释放内存 */
    free(mpc->state);
    free(mpc->u_sequence);
    free(mpc->y_predicted);
    free(mpc->x_predicted);
    
    /* 清空指针 */
    mpc->state = NULL;
    mpc->u_sequence = NULL;
    mpc->y_predicted = NULL;
    mpc->x_predicted = NULL;
    
    return CAL_OK;
}

/**
 * @brief 设置状态向量
 */
cal_error_t cal_mpc_set_state(cal_mpc_t* mpc, const cal_real_t* state) {
    /* 参数验证 */
    if (mpc == NULL || state == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* 复制状态向量 */
    memcpy(mpc->state, state, mpc->config.state_dim * sizeof(cal_real_t));
    
    return CAL_OK;
}

/**
 * @brief 获取预测输出序列
 */
cal_error_t cal_mpc_get_predicted_output(const cal_mpc_t* mpc, cal_real_t* y_predicted) {
    /* 参数验证 */
    if (mpc == NULL || y_predicted == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* 复制预测输出序列 */
    memcpy(y_predicted, mpc->y_predicted, 
           mpc->config.prediction_horizon * sizeof(cal_real_t));
    
    return CAL_OK;
}

/**
 * @brief 设置约束条件
 */
cal_error_t cal_mpc_set_constraints(cal_mpc_t* mpc, cal_real_t u_min, cal_real_t u_max,
                                    cal_real_t y_min, cal_real_t y_max) {
    /* 参数验证 */
    if (mpc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (u_min > u_max || y_min > y_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* 更新约束 */
    mpc->config.u_min = u_min;
    mpc->config.u_max = u_max;
    mpc->config.y_min = y_min;
    mpc->config.y_max = y_max;
    
    return CAL_OK;
}

/**
 * @brief 设置权重参数
 */
cal_error_t cal_mpc_set_weights(cal_mpc_t* mpc, cal_real_t Q, cal_real_t R) {
    /* 参数验证 */
    if (mpc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (Q < (cal_real_t)0.0 || R < (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* 更新权重 */
    mpc->config.Q = Q;
    mpc->config.R = R;
    
    return CAL_OK;
}
