/**
 * @file cal_gradient_descent.c
 * @brief 梯度下降优化算法实现
 */

#include "cal_gradient_descent.h"
#include "cal_math.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

// 黄金分割比例
#define GOLDEN_RATIO ((cal_real_t)0.618033988749895)

/**
 * @brief 获取默认配置参数
 */
void cal_gradient_descent_default_config(cal_gd_config_t* config) {
    if (config == NULL) {
        return;
    }
    
    config->initial_step_size = (cal_real_t)0.01;
    config->tolerance = (cal_real_t)1e-6;
    config->max_iterations = 1000;
    config->step_strategy = CAL_GD_STEP_FIXED;
    
    // 回溯线搜索参数
    config->armijo_c = (cal_real_t)0.5;
    config->backtrack_factor = (cal_real_t)0.5;
    config->max_backtrack_iter = 20;
    
    // 黄金分割搜索参数
    config->golden_section_tol = (cal_real_t)1e-4;
    config->max_golden_iter = 20;
}

/**
 * @brief 初始化梯度下降优化器
 */
cal_error_t cal_gradient_descent_init(
    cal_gd_t* gd,
    const cal_gd_config_t* config,
    cal_objective_func_t objective,
    cal_gradient_func_t gradient,
    uint32_t dimension,
    void* user_data
) {
    // 参数验证
    if (gd == NULL || config == NULL || objective == NULL || gradient == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (dimension == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->initial_step_size <= 0.0 || config->tolerance <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 复制配置
    gd->config = *config;
    gd->objective = objective;
    gd->gradient = gradient;
    gd->user_data = user_data;
    gd->dimension = dimension;
    
    // 分配内存
    gd->x_current = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    gd->gradient_current = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    
    if (gd->x_current == NULL || gd->gradient_current == NULL) {
        free(gd->x_current);
        free(gd->gradient_current);
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 初始化状态
    gd->iteration = 0;
    gd->gradient_norm = (cal_real_t)0.0;
    gd->step_size = config->initial_step_size;
    gd->current_value = (cal_real_t)0.0;
    
    return CAL_OK;
}

/**
 * @brief 重置梯度下降优化器状态
 * 
 * 重置迭代计数器和内部状态，但保留配置参数和目标函数。
 * 允许使用相同的配置重新开始优化。
 */
cal_error_t cal_gradient_descent_reset(cal_gd_t* gd) {
    if (gd == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 重置迭代状态
    gd->iteration = 0;
    gd->gradient_norm = (cal_real_t)0.0;
    gd->step_size = gd->config.initial_step_size;
    gd->current_value = (cal_real_t)0.0;
    
    // 清零内部缓冲区
    if (gd->x_current != NULL) {
        memset(gd->x_current, 0, gd->dimension * sizeof(cal_real_t));
    }
    if (gd->gradient_current != NULL) {
        memset(gd->gradient_current, 0, gd->dimension * sizeof(cal_real_t));
    }
    
    return CAL_OK;
}

/**
 * @brief 释放梯度下降优化器资源
 */
void cal_gradient_descent_free(cal_gd_t* gd) {
    if (gd == NULL) {
        return;
    }
    
    free(gd->x_current);
    free(gd->gradient_current);
    
    gd->x_current = NULL;
    gd->gradient_current = NULL;
}

/**
 * @brief 计算梯度范数（L2范数）
 */
cal_real_t cal_gradient_norm(const cal_real_t* gradient, uint32_t n) {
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
 * @brief 回溯线搜索（Armijo准则）
 * 
 * Armijo准则：f(x + α*d) <= f(x) + c*α*∇f(x)^T*d
 * 其中 d 是搜索方向（负梯度方向），c 是Armijo常数（通常取0.5）
 */
cal_real_t cal_backtracking_line_search(
    cal_gd_t* gd,
    const cal_real_t* direction,
    cal_real_t initial_step
) {
    if (gd == NULL || direction == NULL) {
        return initial_step;
    }
    
    cal_real_t alpha = initial_step;
    cal_real_t* x_new = (cal_real_t*)malloc(gd->dimension * sizeof(cal_real_t));
    
    if (x_new == NULL) {
        return initial_step;
    }
    
    // 计算 ∇f(x)^T * d
    cal_real_t grad_dot_dir = (cal_real_t)0.0;
    for (uint32_t i = 0; i < gd->dimension; i++) {
        grad_dot_dir += gd->gradient_current[i] * direction[i];
    }
    
    cal_real_t f_current = gd->current_value;
    cal_real_t armijo_threshold = gd->config.armijo_c * grad_dot_dir;
    
    // 回溯搜索
    for (uint32_t iter = 0; iter < gd->config.max_backtrack_iter; iter++) {
        // 计算 x_new = x + α*d
        for (uint32_t i = 0; i < gd->dimension; i++) {
            x_new[i] = gd->x_current[i] + alpha * direction[i];
        }
        
        // 计算 f(x_new)
        cal_real_t f_new = gd->objective(x_new, gd->dimension, gd->user_data);
        
        // 检查Armijo准则
        if (f_new <= f_current + alpha * armijo_threshold) {
            free(x_new);
            return alpha;
        }
        
        // 减小步长
        alpha *= gd->config.backtrack_factor;
    }
    
    free(x_new);
    return alpha;
}

/**
 * @brief 黄金分割搜索
 * 
 * 在区间[0, max_step]内使用黄金分割法寻找最优步长
 */
cal_real_t cal_golden_section_search(
    cal_gd_t* gd,
    const cal_real_t* direction,
    cal_real_t max_step
) {
    if (gd == NULL || direction == NULL || max_step <= 0.0) {
        return gd->config.initial_step_size;
    }
    
    cal_real_t* x_new = (cal_real_t*)malloc(gd->dimension * sizeof(cal_real_t));
    if (x_new == NULL) {
        return gd->config.initial_step_size;
    }
    
    cal_real_t a = (cal_real_t)0.0;
    cal_real_t b = max_step;
    cal_real_t tol = gd->config.golden_section_tol;
    
    // 初始化两个内点
    cal_real_t x1 = b - GOLDEN_RATIO * (b - a);
    cal_real_t x2 = a + GOLDEN_RATIO * (b - a);
    
    // 计算 f(x + x1*d)
    for (uint32_t i = 0; i < gd->dimension; i++) {
        x_new[i] = gd->x_current[i] + x1 * direction[i];
    }
    cal_real_t f1 = gd->objective(x_new, gd->dimension, gd->user_data);
    
    // 计算 f(x + x2*d)
    for (uint32_t i = 0; i < gd->dimension; i++) {
        x_new[i] = gd->x_current[i] + x2 * direction[i];
    }
    cal_real_t f2 = gd->objective(x_new, gd->dimension, gd->user_data);
    
    // 黄金分割迭代
    for (uint32_t iter = 0; iter < gd->config.max_golden_iter; iter++) {
        if ((cal_real_t)fabs(b - a) < tol) {
            break;
        }
        
        if (f1 < f2) {
            b = x2;
            x2 = x1;
            f2 = f1;
            x1 = b - GOLDEN_RATIO * (b - a);
            
            // 计算 f(x + x1*d)
            for (uint32_t i = 0; i < gd->dimension; i++) {
                x_new[i] = gd->x_current[i] + x1 * direction[i];
            }
            f1 = gd->objective(x_new, gd->dimension, gd->user_data);
        } else {
            a = x1;
            x1 = x2;
            f1 = f2;
            x2 = a + GOLDEN_RATIO * (b - a);
            
            // 计算 f(x + x2*d)
            for (uint32_t i = 0; i < gd->dimension; i++) {
                x_new[i] = gd->x_current[i] + x2 * direction[i];
            }
            f2 = gd->objective(x_new, gd->dimension, gd->user_data);
        }
    }
    
    free(x_new);
    return (cal_real_t)((a + b) / 2.0);
}

/**
 * @brief 执行单次梯度下降迭代
 */
cal_error_t cal_gradient_descent_step(cal_gd_t* gd) {
    if (gd == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 计算当前点的梯度
    gd->gradient(gd->x_current, gd->dimension, gd->gradient_current, gd->user_data);
    
    // 计算梯度范数
    gd->gradient_norm = cal_gradient_norm(gd->gradient_current, gd->dimension);
    
    // 计算当前目标函数值
    gd->current_value = gd->objective(gd->x_current, gd->dimension, gd->user_data);
    
    // 选择步长
    cal_real_t* direction = (cal_real_t*)malloc(gd->dimension * sizeof(cal_real_t));
    if (direction == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 搜索方向为负梯度方向
    for (uint32_t i = 0; i < gd->dimension; i++) {
        direction[i] = -gd->gradient_current[i];
    }
    
    // 根据策略选择步长
    switch (gd->config.step_strategy) {
        case CAL_GD_STEP_FIXED:
            gd->step_size = gd->config.initial_step_size;
            break;
            
        case CAL_GD_STEP_BACKTRACKING:
            gd->step_size = cal_backtracking_line_search(gd, direction, gd->config.initial_step_size);
            break;
            
        case CAL_GD_STEP_GOLDEN_SECTION:
            gd->step_size = cal_golden_section_search(gd, direction, gd->config.initial_step_size * (cal_real_t)10.0);
            break;
            
        default:
            gd->step_size = gd->config.initial_step_size;
            break;
    }
    
    // 更新迭代点：x_{k+1} = x_k - α * ∇f(x_k)
    for (uint32_t i = 0; i < gd->dimension; i++) {
        gd->x_current[i] += gd->step_size * direction[i];
    }
    
    free(direction);
    gd->iteration++;
    
    return CAL_OK;
}

/**
 * @brief 执行梯度下降优化
 */
cal_error_t cal_gradient_descent_optimize(
    cal_gd_t* gd,
    const cal_real_t* x0,
    cal_gd_result_t* result
) {
    // 参数验证
    if (gd == NULL || x0 == NULL || result == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 初始化迭代点
    memcpy(gd->x_current, x0, gd->dimension * sizeof(cal_real_t));
    gd->iteration = 0;
    
    // 迭代优化
    cal_error_t status = CAL_OK;
    for (uint32_t iter = 0; iter < gd->config.max_iterations; iter++) {
        // 执行一步迭代
        status = cal_gradient_descent_step(gd);
        if (status != CAL_OK) {
            break;
        }
        
        // 检查收敛条件：梯度范数小于容差
        if (gd->gradient_norm < gd->config.tolerance) {
            status = CAL_OK;
            break;
        }
    }
    
    // 检查是否达到最大迭代次数
    if (gd->iteration >= gd->config.max_iterations && gd->gradient_norm >= gd->config.tolerance) {
        status = CAL_ERROR_NOT_CONVERGED;
    }
    
    // 填充结果
    result->x_optimal = gd->x_current;
    result->f_optimal = gd->current_value;
    result->iterations = gd->iteration;
    result->gradient_norm = gd->gradient_norm;
    result->status = status;
    
    return status;
}
