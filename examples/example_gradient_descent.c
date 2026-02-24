/**
 * @file example_gradient_descent.c
 * @brief 梯度下降算法使用示例
 * 
 * 本示例演示如何使用梯度下降算法求解优化问题。
 * 测试函数：Rosenbrock函数
 * f(x, y) = (1-x)^2 + 100*(y-x^2)^2
 * 最优解：(x*, y*) = (1, 1), f* = 0
 */

#include "cal_gradient_descent.h"
#include <stdio.h>
#include <math.h>

/**
 * @brief Rosenbrock函数（目标函数）
 * f(x, y) = (1-x)^2 + 100*(y-x^2)^2
 */
cal_real_t rosenbrock_function(const cal_real_t* x, uint32_t n, void* user_data) {
    (void)user_data;  // 未使用
    
    if (n != 2) {
        return 0.0;
    }
    
    cal_real_t term1 = 1.0 - x[0];
    cal_real_t term2 = x[1] - x[0] * x[0];
    
    return term1 * term1 + 100.0 * term2 * term2;
}

/**
 * @brief Rosenbrock函数的梯度
 * ∇f = [-2*(1-x) - 400*x*(y-x^2), 200*(y-x^2)]
 */
void rosenbrock_gradient(const cal_real_t* x, uint32_t n, cal_real_t* gradient, void* user_data) {
    (void)user_data;  // 未使用
    
    if (n != 2 || gradient == NULL) {
        return;
    }
    
    cal_real_t x0 = x[0];
    cal_real_t x1 = x[1];
    
    gradient[0] = -2.0 * (1.0 - x0) - 400.0 * x0 * (x1 - x0 * x0);
    gradient[1] = 200.0 * (x1 - x0 * x0);
}

/**
 * @brief 二次函数（简单测试）
 * f(x, y) = x^2 + y^2
 * 最优解：(0, 0), f* = 0
 */
cal_real_t quadratic_function(const cal_real_t* x, uint32_t n, void* user_data) {
    (void)user_data;
    
    cal_real_t sum = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        sum += x[i] * x[i];
    }
    
    return sum;
}

/**
 * @brief 二次函数的梯度
 * ∇f = [2*x, 2*y]
 */
void quadratic_gradient(const cal_real_t* x, uint32_t n, cal_real_t* gradient, void* user_data) {
    (void)user_data;
    
    for (uint32_t i = 0; i < n; i++) {
        gradient[i] = 2.0 * x[i];
    }
}

/**
 * @brief 测试固定步长梯度下降
 */
void test_fixed_step_gradient_descent(void) {
    printf("\n=== 测试固定步长梯度下降（二次函数） ===\n");
    
    // 配置参数
    cal_gd_config_t config;
    cal_gradient_descent_default_config(&config);
    config.initial_step_size = 0.1;
    config.tolerance = 1e-6;
    config.max_iterations = 1000;
    config.step_strategy = CAL_GD_STEP_FIXED;
    
    // 初始化优化器
    cal_gd_t gd;
    cal_error_t err = cal_gradient_descent_init(
        &gd, &config, quadratic_function, quadratic_gradient, 2, NULL
    );
    
    if (err != CAL_OK) {
        printf("初始化失败，错误码：%d\n", err);
        return;
    }
    
    // 初始点
    cal_real_t x0[2] = {5.0, 5.0};
    
    // 执行优化
    cal_gd_result_t result;
    err = cal_gradient_descent_optimize(&gd, x0, &result);
    
    // 输出结果
    printf("优化状态：%s\n", err == CAL_OK ? "收敛" : "未收敛");
    printf("迭代次数：%u\n", result.iterations);
    printf("最优解：(%.6f, %.6f)\n", result.x_optimal[0], result.x_optimal[1]);
    printf("最优值：%.10f\n", result.f_optimal);
    printf("梯度范数：%.10f\n", result.gradient_norm);
    
    // 释放资源
    cal_gradient_descent_free(&gd);
}

/**
 * @brief 测试回溯线搜索梯度下降
 */
void test_backtracking_gradient_descent(void) {
    printf("\n=== 测试回溯线搜索梯度下降（Rosenbrock函数） ===\n");
    
    // 配置参数
    cal_gd_config_t config;
    cal_gradient_descent_default_config(&config);
    config.initial_step_size = 1.0;
    config.tolerance = 1e-6;
    config.max_iterations = 10000;
    config.step_strategy = CAL_GD_STEP_BACKTRACKING;
    config.armijo_c = 0.5;
    config.backtrack_factor = 0.5;
    
    // 初始化优化器
    cal_gd_t gd;
    cal_error_t err = cal_gradient_descent_init(
        &gd, &config, rosenbrock_function, rosenbrock_gradient, 2, NULL
    );
    
    if (err != CAL_OK) {
        printf("初始化失败，错误码：%d\n", err);
        return;
    }
    
    // 初始点
    cal_real_t x0[2] = {-1.0, 2.0};
    
    // 执行优化
    cal_gd_result_t result;
    err = cal_gradient_descent_optimize(&gd, x0, &result);
    
    // 输出结果
    printf("优化状态：%s\n", err == CAL_OK ? "收敛" : "未收敛");
    printf("迭代次数：%u\n", result.iterations);
    printf("最优解：(%.6f, %.6f)\n", result.x_optimal[0], result.x_optimal[1]);
    printf("最优值：%.10f\n", result.f_optimal);
    printf("梯度范数：%.10f\n", result.gradient_norm);
    printf("理论最优解：(1.0, 1.0)，理论最优值：0.0\n");
    
    // 释放资源
    cal_gradient_descent_free(&gd);
}

/**
 * @brief 测试黄金分割搜索梯度下降
 */
void test_golden_section_gradient_descent(void) {
    printf("\n=== 测试黄金分割搜索梯度下降（二次函数） ===\n");
    
    // 配置参数
    cal_gd_config_t config;
    cal_gradient_descent_default_config(&config);
    config.initial_step_size = 1.0;
    config.tolerance = 1e-6;
    config.max_iterations = 1000;
    config.step_strategy = CAL_GD_STEP_GOLDEN_SECTION;
    config.golden_section_tol = 1e-4;
    
    // 初始化优化器
    cal_gd_t gd;
    cal_error_t err = cal_gradient_descent_init(
        &gd, &config, quadratic_function, quadratic_gradient, 2, NULL
    );
    
    if (err != CAL_OK) {
        printf("初始化失败，错误码：%d\n", err);
        return;
    }
    
    // 初始点
    cal_real_t x0[2] = {10.0, -10.0};
    
    // 执行优化
    cal_gd_result_t result;
    err = cal_gradient_descent_optimize(&gd, x0, &result);
    
    // 输出结果
    printf("优化状态：%s\n", err == CAL_OK ? "收敛" : "未收敛");
    printf("迭代次数：%u\n", result.iterations);
    printf("最优解：(%.6f, %.6f)\n", result.x_optimal[0], result.x_optimal[1]);
    printf("最优值：%.10f\n", result.f_optimal);
    printf("梯度范数：%.10f\n", result.gradient_norm);
    
    // 释放资源
    cal_gradient_descent_free(&gd);
}

int main(void) {
    printf("梯度下降算法示例\n");
    printf("==================\n");
    
    // 测试不同的步长选择策略
    test_fixed_step_gradient_descent();
    test_backtracking_gradient_descent();
    test_golden_section_gradient_descent();
    
    return 0;
}
