/**
 * @file example_newton_method.c
 * @brief 牛顿法优化算法使用示例
 * 
 * 本示例演示如何使用牛顿法求解优化问题。
 * 测试函数：f(x, y) = x^2 + y^2 - 2x - 4y + 5
 * 最优解：x* = (1, 2), f* = 0
 */

#include "cal_newton_method.h"
#include <stdio.h>
#include <math.h>

/**
 * @brief 目标函数：f(x, y) = x^2 + y^2 - 2x - 4y + 5
 */
cal_real_t objective_function(const cal_real_t* x, uint32_t n, void* user_data) {
    (void)user_data;
    (void)n;
    
    cal_real_t x1 = x[0];
    cal_real_t x2 = x[1];
    
    return x1*x1 + x2*x2 - 2.0*x1 - 4.0*x2 + 5.0;
}

/**
 * @brief 梯度函数：∇f = [2x - 2, 2y - 4]
 */
void gradient_function(const cal_real_t* x, uint32_t n, cal_real_t* gradient, void* user_data) {
    (void)user_data;
    (void)n;
    
    cal_real_t x1 = x[0];
    cal_real_t x2 = x[1];
    
    gradient[0] = 2.0*x1 - 2.0;
    gradient[1] = 2.0*x2 - 4.0;
}

/**
 * @brief Hessian矩阵函数：H = [[2, 0], [0, 2]]
 */
void hessian_function(const cal_real_t* x, uint32_t n, cal_real_t* hessian, void* user_data) {
    (void)x;
    (void)user_data;
    (void)n;
    
    // Hessian矩阵是常数矩阵
    hessian[0] = 2.0;  // H[0,0]
    hessian[1] = 0.0;  // H[0,1]
    hessian[2] = 0.0;  // H[1,0]
    hessian[3] = 2.0;  // H[1,1]
}

/**
 * @brief Rosenbrock函数：f(x, y) = (1-x)^2 + 100(y-x^2)^2
 * 最优解：x* = (1, 1), f* = 0
 */
cal_real_t rosenbrock_function(const cal_real_t* x, uint32_t n, void* user_data) {
    (void)user_data;
    (void)n;
    
    cal_real_t x1 = x[0];
    cal_real_t x2 = x[1];
    
    cal_real_t t1 = 1.0 - x1;
    cal_real_t t2 = x2 - x1*x1;
    
    return t1*t1 + 100.0*t2*t2;
}

/**
 * @brief Rosenbrock函数的梯度
 */
void rosenbrock_gradient(const cal_real_t* x, uint32_t n, cal_real_t* gradient, void* user_data) {
    (void)user_data;
    (void)n;
    
    cal_real_t x1 = x[0];
    cal_real_t x2 = x[1];
    
    gradient[0] = -2.0*(1.0 - x1) - 400.0*x1*(x2 - x1*x1);
    gradient[1] = 200.0*(x2 - x1*x1);
}

/**
 * @brief Rosenbrock函数的Hessian矩阵
 */
void rosenbrock_hessian(const cal_real_t* x, uint32_t n, cal_real_t* hessian, void* user_data) {
    (void)user_data;
    (void)n;
    
    cal_real_t x1 = x[0];
    cal_real_t x2 = x[1];
    
    hessian[0] = 2.0 - 400.0*(x2 - 3.0*x1*x1);  // H[0,0]
    hessian[1] = -400.0*x1;                      // H[0,1]
    hessian[2] = -400.0*x1;                      // H[1,0]
    hessian[3] = 200.0;                          // H[1,1]
}

int main(void) {
    printf("=== 牛顿法优化算法示例 ===\n\n");
    
    // ========== 示例1：简单二次函数 ==========
    printf("示例1：简单二次函数优化\n");
    printf("目标函数：f(x, y) = x^2 + y^2 - 2x - 4y + 5\n");
    printf("理论最优解：x* = (1, 2), f* = 0\n\n");
    
    // 创建牛顿法优化器
    cal_newton_t newton;
    cal_newton_config_t config;
    cal_newton_method_default_config(&config);
    
    config.tolerance = 1e-8;
    config.max_iterations = 50;
    config.use_damping = 0;  // 不使用阻尼（二次函数一步收敛）
    
    cal_error_t status = cal_newton_method_init(
        &newton,
        &config,
        objective_function,
        gradient_function,
        hessian_function,
        2,  // 2维问题
        NULL
    );
    
    if (status != CAL_OK) {
        printf("初始化失败，错误码：%d\n", status);
        return 1;
    }
    
    // 设置初始点
    cal_real_t x0[2] = {0.0, 0.0};
    printf("初始点：x0 = (%.4f, %.4f)\n", x0[0], x0[1]);
    
    // 执行优化
    cal_newton_result_t result;
    status = cal_newton_method_optimize(&newton, x0, &result);
    
    printf("\n优化结果：\n");
    printf("  状态：%s\n", status == CAL_OK ? "收敛" : "未收敛");
    printf("  最优解：x* = (%.8f, %.8f)\n", result.x_optimal[0], result.x_optimal[1]);
    printf("  最优值：f* = %.8f\n", result.f_optimal);
    printf("  迭代次数：%u\n", result.iterations);
    printf("  梯度范数：%.2e\n", result.gradient_norm);
    
    // 验证结果
    cal_real_t error_x = fabs(result.x_optimal[0] - 1.0);
    cal_real_t error_y = fabs(result.x_optimal[1] - 2.0);
    printf("  误差：|x - 1| = %.2e, |y - 2| = %.2e\n", error_x, error_y);
    
    cal_newton_method_free(&newton);
    
    // ========== 示例2：Rosenbrock函数（使用阻尼） ==========
    printf("\n\n示例2：Rosenbrock函数优化（使用阻尼牛顿法）\n");
    printf("目标函数：f(x, y) = (1-x)^2 + 100(y-x^2)^2\n");
    printf("理论最优解：x* = (1, 1), f* = 0\n\n");
    
    cal_newton_t newton2;
    cal_newton_config_t config2;
    cal_newton_method_default_config(&config2);
    
    config2.tolerance = 1e-6;
    config2.max_iterations = 100;
    config2.use_damping = 1;  // 使用阻尼
    config2.step_size = 1.0;
    config2.damping_factor = 0.5;
    config2.max_damping_iter = 20;
    
    status = cal_newton_method_init(
        &newton2,
        &config2,
        rosenbrock_function,
        rosenbrock_gradient,
        rosenbrock_hessian,
        2,
        NULL
    );
    
    if (status != CAL_OK) {
        printf("初始化失败，错误码：%d\n", status);
        return 1;
    }
    
    // 设置初始点（远离最优解）
    cal_real_t x0_rb[2] = {-1.2, 1.0};
    printf("初始点：x0 = (%.4f, %.4f)\n", x0_rb[0], x0_rb[1]);
    printf("初始函数值：f(x0) = %.4f\n", 
           rosenbrock_function(x0_rb, 2, NULL));
    
    // 执行优化
    cal_newton_result_t result2;
    status = cal_newton_method_optimize(&newton2, x0_rb, &result2);
    
    printf("\n优化结果：\n");
    printf("  状态：%s\n", status == CAL_OK ? "收敛" : 
           (status == CAL_ERROR_NOT_CONVERGED ? "未收敛（达到最大迭代次数）" : "错误"));
    printf("  最优解：x* = (%.8f, %.8f)\n", result2.x_optimal[0], result2.x_optimal[1]);
    printf("  最优值：f* = %.8f\n", result2.f_optimal);
    printf("  迭代次数：%u\n", result2.iterations);
    printf("  梯度范数：%.2e\n", result2.gradient_norm);
    
    // 验证结果
    cal_real_t error_x2 = fabs(result2.x_optimal[0] - 1.0);
    cal_real_t error_y2 = fabs(result2.x_optimal[1] - 1.0);
    printf("  误差：|x - 1| = %.2e, |y - 1| = %.2e\n", error_x2, error_y2);
    
    cal_newton_method_free(&newton2);
    
    printf("\n=== 示例完成 ===\n");
    
    return 0;
}
