/**
 * @file cal_newton_method.c
 * @brief 牛顿法优化算法实现
 */

#include "cal_newton_method.h"
#include "cal_math.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

/**
 * @brief 获取默认配置参数
 */
void cal_newton_method_default_config(cal_newton_config_t* config) {
    if (config == NULL) {
        return;
    }
    
    config->tolerance = (cal_real_t)1e-6;
    config->max_iterations = 100;
    config->step_size = (cal_real_t)1.0;
    config->use_damping = 0;
    config->damping_factor = (cal_real_t)0.5;
    config->max_damping_iter = 10;
}

/**
 * @brief 初始化牛顿法优化器
 */
cal_error_t cal_newton_method_init(
    cal_newton_t* newton,
    const cal_newton_config_t* config,
    cal_newton_objective_func_t objective,
    cal_newton_gradient_func_t gradient,
    cal_newton_hessian_func_t hessian,
    uint32_t dimension,
    void* user_data
) {
    // 参数验证
    if (newton == NULL || config == NULL || objective == NULL || 
        gradient == NULL || hessian == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (dimension == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->tolerance <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 复制配置
    newton->config = *config;
    newton->objective = objective;
    newton->gradient = gradient;
    newton->hessian = hessian;
    newton->user_data = user_data;
    newton->dimension = dimension;
    
    // 分配内存
    newton->x_current = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    newton->gradient_current = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    newton->hessian_current = (cal_real_t*)malloc(dimension * dimension * sizeof(cal_real_t));
    newton->direction = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    
    if (newton->x_current == NULL || newton->gradient_current == NULL || 
        newton->hessian_current == NULL || newton->direction == NULL) {
        free(newton->x_current);
        free(newton->gradient_current);
        free(newton->hessian_current);
        free(newton->direction);
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 初始化状态
    newton->iteration = 0;
    newton->gradient_norm = (cal_real_t)0.0;
    newton->current_value = (cal_real_t)0.0;
    
    return CAL_OK;
}

/**
 * @brief 重置牛顿法优化器状态
 * 
 * 重置迭代计数器和内部状态，但保留配置参数和目标函数。
 * 允许使用相同的配置重新开始优化。
 */
cal_error_t cal_newton_method_reset(cal_newton_t* newton) {
    if (newton == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 重置迭代状态
    newton->iteration = 0;
    newton->gradient_norm = (cal_real_t)0.0;
    newton->current_value = (cal_real_t)0.0;
    
    // 清零内部缓冲区
    if (newton->x_current != NULL) {
        memset(newton->x_current, 0, newton->dimension * sizeof(cal_real_t));
    }
    if (newton->gradient_current != NULL) {
        memset(newton->gradient_current, 0, newton->dimension * sizeof(cal_real_t));
    }
    if (newton->hessian_current != NULL) {
        memset(newton->hessian_current, 0, newton->dimension * newton->dimension * sizeof(cal_real_t));
    }
    if (newton->direction != NULL) {
        memset(newton->direction, 0, newton->dimension * sizeof(cal_real_t));
    }
    
    return CAL_OK;
}

/**
 * @brief 释放牛顿法优化器资源
 */
void cal_newton_method_free(cal_newton_t* newton) {
    if (newton == NULL) {
        return;
    }
    
    free(newton->x_current);
    free(newton->gradient_current);
    free(newton->hessian_current);
    free(newton->direction);
    
    newton->x_current = NULL;
    newton->gradient_current = NULL;
    newton->hessian_current = NULL;
    newton->direction = NULL;
}

/**
 * @brief 计算梯度范数（L2范数）
 */
cal_real_t cal_newton_gradient_norm(const cal_real_t* gradient, uint32_t n) {
    if (gradient == NULL || n == 0) {
        return (cal_real_t)0.0;
    }
    
    cal_real_t sum = (cal_real_t)0.0;
    for (uint32_t i = 0; i < n; i++) {
        sum += gradient[i] * gradient[i];
    }
    
    return (cal_real_t)sqrt(sum);
}

/**
 * @brief 使用高斯消元法求解线性方程组 Ax = b
 * 
 * @param A 系数矩阵（n×n，会被修改）
 * @param b 右端向量（会被修改）
 * @param x 解向量
 * @param n 维度
 * @return cal_error_t 错误码
 */
static cal_error_t solve_linear_system(cal_real_t* A, cal_real_t* b, cal_real_t* x, uint32_t n) {
    const cal_real_t epsilon = (cal_real_t)1e-10;
    
    // 高斯消元（带部分主元选择）
    for (uint32_t k = 0; k < n; k++) {
        // 寻找主元
        uint32_t pivot_row = k;
        cal_real_t max_val = (cal_real_t)fabs(A[k * n + k]);
        
        for (uint32_t i = k + 1; i < n; i++) {
            cal_real_t val = (cal_real_t)fabs(A[i * n + k]);
            if (val > max_val) {
                max_val = val;
                pivot_row = i;
            }
        }
        
        // 检查奇异性
        if (max_val < epsilon) {
            return CAL_ERROR_SINGULAR_MATRIX;
        }
        
        // 交换行
        if (pivot_row != k) {
            for (uint32_t j = 0; j < n; j++) {
                cal_real_t temp = A[k * n + j];
                A[k * n + j] = A[pivot_row * n + j];
                A[pivot_row * n + j] = temp;
            }
            cal_real_t temp = b[k];
            b[k] = b[pivot_row];
            b[pivot_row] = temp;
        }
        
        // 消元
        for (uint32_t i = k + 1; i < n; i++) {
            cal_real_t factor = A[i * n + k] / A[k * n + k];
            for (uint32_t j = k; j < n; j++) {
                A[i * n + j] -= factor * A[k * n + j];
            }
            b[i] -= factor * b[k];
        }
    }
    
    // 回代求解
    for (int i = (int)n - 1; i >= 0; i--) {
        x[i] = b[i];
        for (uint32_t j = i + 1; j < n; j++) {
            x[i] -= A[i * n + j] * x[j];
        }
        x[i] /= A[i * n + i];
    }
    
    return CAL_OK;
}

/**
 * @brief 求解牛顿方程：H * d = -g
 * 
 * 使用高斯消元法求解线性方程组
 */
cal_error_t cal_newton_solve_direction(
    const cal_real_t* hessian,
    const cal_real_t* gradient,
    cal_real_t* direction,
    uint32_t n
) {
    if (hessian == NULL || gradient == NULL || direction == NULL || n == 0) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 分配临时内存（因为高斯消元会修改矩阵）
    cal_real_t* A = (cal_real_t*)malloc(n * n * sizeof(cal_real_t));
    cal_real_t* b = (cal_real_t*)malloc(n * sizeof(cal_real_t));
    
    if (A == NULL || b == NULL) {
        free(A);
        free(b);
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 复制Hessian矩阵和梯度向量
    memcpy(A, hessian, n * n * sizeof(cal_real_t));
    
    // 设置右端向量 b = -g
    for (uint32_t i = 0; i < n; i++) {
        b[i] = -gradient[i];
    }
    
    // 求解线性方程组
    cal_error_t status = solve_linear_system(A, b, direction, n);
    
    // 释放资源
    free(A);
    free(b);
    
    return status;
}

/**
 * @brief 阻尼线搜索
 * 
 * 在牛顿方向上进行线搜索，确保目标函数值下降
 */
cal_real_t cal_newton_damping_line_search(
    cal_newton_t* newton,
    const cal_real_t* direction
) {
    if (newton == NULL || direction == NULL) {
        return newton->config.step_size;
    }
    
    cal_real_t alpha = newton->config.step_size;
    cal_real_t* x_new = (cal_real_t*)malloc(newton->dimension * sizeof(cal_real_t));
    
    if (x_new == NULL) {
        return alpha;
    }
    
    cal_real_t f_current = newton->current_value;
    
    // 回溯搜索
    for (uint32_t iter = 0; iter < newton->config.max_damping_iter; iter++) {
        // 计算 x_new = x + α*d
        for (uint32_t i = 0; i < newton->dimension; i++) {
            x_new[i] = newton->x_current[i] + alpha * direction[i];
        }
        
        // 计算 f(x_new)
        cal_real_t f_new = newton->objective(x_new, newton->dimension, newton->user_data);
        
        // 检查是否下降
        if (f_new < f_current) {
            free(x_new);
            return alpha;
        }
        
        // 减小步长
        alpha *= newton->config.damping_factor;
    }
    
    free(x_new);
    return alpha;
}

/**
 * @brief 执行单次牛顿法迭代
 */
cal_error_t cal_newton_method_step(cal_newton_t* newton) {
    if (newton == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 计算当前点的梯度
    newton->gradient(newton->x_current, newton->dimension, 
                     newton->gradient_current, newton->user_data);
    
    // 计算梯度范数
    newton->gradient_norm = cal_newton_gradient_norm(newton->gradient_current, 
                                                      newton->dimension);
    
    // 计算当前目标函数值
    newton->current_value = newton->objective(newton->x_current, newton->dimension, 
                                               newton->user_data);
    
    // 计算Hessian矩阵
    newton->hessian(newton->x_current, newton->dimension, 
                    newton->hessian_current, newton->user_data);
    
    // 求解牛顿方程：H * d = -g
    cal_error_t status = cal_newton_solve_direction(
        newton->hessian_current,
        newton->gradient_current,
        newton->direction,
        newton->dimension
    );
    
    if (status != CAL_OK) {
        return status;
    }
    
    // 选择步长
    cal_real_t alpha;
    if (newton->config.use_damping) {
        alpha = cal_newton_damping_line_search(newton, newton->direction);
    } else {
        alpha = newton->config.step_size;
    }
    
    // 更新迭代点：x_{k+1} = x_k + α * d
    for (uint32_t i = 0; i < newton->dimension; i++) {
        newton->x_current[i] += alpha * newton->direction[i];
    }
    
    newton->iteration++;
    
    return CAL_OK;
}

/**
 * @brief 执行牛顿法优化
 */
cal_error_t cal_newton_method_optimize(
    cal_newton_t* newton,
    const cal_real_t* x0,
    cal_newton_result_t* result
) {
    // 参数验证
    if (newton == NULL || x0 == NULL || result == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 初始化迭代点
    memcpy(newton->x_current, x0, newton->dimension * sizeof(cal_real_t));
    newton->iteration = 0;
    
    // 迭代优化
    cal_error_t status = CAL_OK;
    for (uint32_t iter = 0; iter < newton->config.max_iterations; iter++) {
        // 执行一步迭代
        status = cal_newton_method_step(newton);
        if (status != CAL_OK) {
            break;
        }
        
        // 检查收敛条件：梯度范数小于容差
        if (newton->gradient_norm < newton->config.tolerance) {
            status = CAL_OK;
            break;
        }
    }
    
    // 检查是否达到最大迭代次数
    if (newton->iteration >= newton->config.max_iterations && 
        newton->gradient_norm >= newton->config.tolerance) {
        status = CAL_ERROR_NOT_CONVERGED;
    }
    
    // 填充结果
    result->x_optimal = newton->x_current;
    result->f_optimal = newton->current_value;
    result->iterations = newton->iteration;
    result->gradient_norm = newton->gradient_norm;
    result->status = status;
    
    return status;
}
