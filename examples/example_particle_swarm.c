/**
 * @file example_particle_swarm.c
 * @brief 粒子群优化算法使用示例
 * 
 * 本示例演示如何使用粒子群优化算法求解优化问题。
 * 测试函数：Sphere函数 f(x) = sum(x_i^2)
 * 最优解：x* = [0, 0, ..., 0], f(x*) = 0
 */

#include "cal_particle_swarm.h"
#include <stdio.h>
#include <math.h>

/**
 * @brief Sphere测试函数
 * f(x) = sum(x_i^2)
 * 全局最优解：x* = [0, 0, ..., 0], f(x*) = 0
 */
cal_real_t sphere_function(const cal_real_t* x, uint32_t n, void* user_data) {
    (void)user_data; // 未使用
    
    cal_real_t sum = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        sum += x[i] * x[i];
    }
    return sum;
}

/**
 * @brief Rosenbrock测试函数
 * f(x) = sum(100*(x_{i+1} - x_i^2)^2 + (1 - x_i)^2)
 * 全局最优解：x* = [1, 1, ..., 1], f(x*) = 0
 */
cal_real_t rosenbrock_function(const cal_real_t* x, uint32_t n, void* user_data) {
    (void)user_data; // 未使用
    
    cal_real_t sum = 0.0;
    for (uint32_t i = 0; i < n - 1; i++) {
        cal_real_t term1 = x[i + 1] - x[i] * x[i];
        cal_real_t term2 = 1.0 - x[i];
        sum += 100.0 * term1 * term1 + term2 * term2;
    }
    return sum;
}

/**
 * @brief Rastrigin测试函数
 * f(x) = 10*n + sum(x_i^2 - 10*cos(2*pi*x_i))
 * 全局最优解：x* = [0, 0, ..., 0], f(x*) = 0
 */
cal_real_t rastrigin_function(const cal_real_t* x, uint32_t n, void* user_data) {
    (void)user_data; // 未使用
    
    const cal_real_t A = 10.0;
    cal_real_t sum = A * n;
    
    for (uint32_t i = 0; i < n; i++) {
        sum += x[i] * x[i] - A * cos(2.0 * CAL_PI * x[i]);
    }
    return sum;
}

/**
 * @brief 打印优化结果
 */
void print_result(const char* name, const cal_pso_result_t* result, uint32_t dimension) {
    printf("\n=== %s ===\n", name);
    printf("状态: %s\n", result->status == CAL_OK ? "收敛" : "未收敛");
    printf("迭代次数: %u\n", result->iterations);
    printf("最优值: %.10f\n", result->f_optimal);
    printf("最优解: [");
    for (uint32_t i = 0; i < dimension; i++) {
        printf("%.6f", result->x_optimal[i]);
        if (i < dimension - 1) printf(", ");
    }
    printf("]\n");
}

int main(void) {
    printf("粒子群优化算法示例\n");
    printf("==================\n\n");
    
    const uint32_t dimension = 5;
    
    // 示例1：优化Sphere函数
    {
        printf("示例1：Sphere函数优化\n");
        printf("目标函数: f(x) = sum(x_i^2)\n");
        printf("理论最优解: x* = [0, 0, ..., 0], f(x*) = 0\n");
        
        cal_pso_t pso;
        cal_pso_config_t config;
        
        // 获取默认配置
        cal_particle_swarm_default_config(&config, dimension);
        
        // 自定义参数
        config.num_particles = 30;
        config.max_iterations = 100;
        config.tolerance = 1e-8;
        
        // 初始化优化器
        cal_error_t err = cal_particle_swarm_init(&pso, &config, sphere_function, dimension, NULL);
        if (err != CAL_OK) {
            printf("初始化失败: %d\n", err);
            return 1;
        }
        
        // 执行优化
        cal_pso_result_t result;
        err = cal_particle_swarm_optimize(&pso, &result);
        
        // 打印结果
        print_result("Sphere函数优化结果", &result, dimension);
        
        // 释放资源
        cal_particle_swarm_free(&pso);
        free(config.lower_bounds);
        free(config.upper_bounds);
    }
    
    // 示例2：优化Rosenbrock函数
    {
        printf("\n示例2：Rosenbrock函数优化\n");
        printf("目标函数: f(x) = sum(100*(x_{i+1} - x_i^2)^2 + (1 - x_i)^2)\n");
        printf("理论最优解: x* = [1, 1, ..., 1], f(x*) = 0\n");
        
        cal_pso_t pso;
        cal_pso_config_t config;
        
        // 获取默认配置
        cal_particle_swarm_default_config(&config, dimension);
        
        // 自定义参数（Rosenbrock函数较难优化，需要更多粒子和迭代）
        config.num_particles = 50;
        config.max_iterations = 200;
        config.tolerance = 1e-6;
        config.inertia_strategy = CAL_PSO_INERTIA_LINEAR_DECREASE;
        
        // 初始化优化器
        cal_error_t err = cal_particle_swarm_init(&pso, &config, rosenbrock_function, dimension, NULL);
        if (err != CAL_OK) {
            printf("初始化失败: %d\n", err);
            return 1;
        }
        
        // 执行优化
        cal_pso_result_t result;
        err = cal_particle_swarm_optimize(&pso, &result);
        
        // 打印结果
        print_result("Rosenbrock函数优化结果", &result, dimension);
        
        // 释放资源
        cal_particle_swarm_free(&pso);
        free(config.lower_bounds);
        free(config.upper_bounds);
    }
    
    // 示例3：优化Rastrigin函数（多峰函数）
    {
        printf("\n示例3：Rastrigin函数优化（多峰函数）\n");
        printf("目标函数: f(x) = 10*n + sum(x_i^2 - 10*cos(2*pi*x_i))\n");
        printf("理论最优解: x* = [0, 0, ..., 0], f(x*) = 0\n");
        
        cal_pso_t pso;
        cal_pso_config_t config;
        
        // 获取默认配置
        cal_particle_swarm_default_config(&config, dimension);
        
        // 自定义参数（多峰函数需要更多粒子）
        config.num_particles = 40;
        config.max_iterations = 150;
        config.tolerance = 1e-6;
        config.inertia_strategy = CAL_PSO_INERTIA_LINEAR_DECREASE;
        
        // Rastrigin函数的搜索范围通常为[-5.12, 5.12]
        for (uint32_t i = 0; i < dimension; i++) {
            config.lower_bounds[i] = -5.12;
            config.upper_bounds[i] = 5.12;
        }
        
        // 初始化优化器
        cal_error_t err = cal_particle_swarm_init(&pso, &config, rastrigin_function, dimension, NULL);
        if (err != CAL_OK) {
            printf("初始化失败: %d\n", err);
            return 1;
        }
        
        // 执行优化
        cal_pso_result_t result;
        err = cal_particle_swarm_optimize(&pso, &result);
        
        // 打印结果
        print_result("Rastrigin函数优化结果", &result, dimension);
        
        // 释放资源
        cal_particle_swarm_free(&pso);
        free(config.lower_bounds);
        free(config.upper_bounds);
    }
    
    printf("\n优化完成！\n");
    
    return 0;
}
