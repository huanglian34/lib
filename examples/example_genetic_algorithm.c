/**
 * @file example_genetic_algorithm.c
 * @brief 遗传算法使用示例
 * 
 * 本示例演示如何使用遗传算法进行参数优化。
 * 示例包括：
 * 1. 优化简单的二次函数（Sphere函数）
 * 2. 优化Rosenbrock函数（经典测试函数）
 * 3. 使用遗传算法优化PID参数
 */

#include "cal_genetic_algorithm.h"
#include "cal_pid.h"
#include <stdio.h>
#include <math.h>

/**
 * @brief 示例1：优化Sphere函数
 * 
 * Sphere函数：f(x) = sum(x_i^2)
 * 最优解：x* = [0, 0, ..., 0]，f(x*) = 0
 * 
 * 由于遗传算法最大化适应度，我们使用 fitness = -f(x)
 */
cal_real_t sphere_fitness(const cal_real_t* x, uint32_t n, void* user_data) {
    (void)user_data;  // 未使用
    
    cal_real_t sum = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        sum += x[i] * x[i];
    }
    
    // 返回负值，使最小化问题变为最大化问题
    return -sum;
}

void example_sphere_optimization(void) {
    printf("=== 示例1：优化Sphere函数 ===\n");
    printf("目标：最小化 f(x) = sum(x_i^2)\n");
    printf("搜索空间：[-5, 5]^3\n\n");
    
    const uint32_t dimension = 3;
    
    // 配置遗传算法
    cal_ga_config_t config;
    cal_genetic_algorithm_default_config(&config, dimension);
    
    config.population_size = 30;
    config.max_generations = 50;
    config.crossover_rate = 0.8;
    config.mutation_rate = 0.1;
    config.selection_type = CAL_GA_SELECTION_TOURNAMENT;
    config.crossover_type = CAL_GA_CROSSOVER_ARITHMETIC;
    
    // 设置边界
    cal_real_t lower_bounds[3] = {-5.0, -5.0, -5.0};
    cal_real_t upper_bounds[3] = {5.0, 5.0, 5.0};
    config.lower_bounds = lower_bounds;
    config.upper_bounds = upper_bounds;
    
    // 初始化遗传算法
    cal_ga_t ga;
    cal_error_t err = cal_genetic_algorithm_init(&ga, &config, sphere_fitness, dimension, NULL);
    
    if (err != CAL_OK) {
        printf("初始化失败，错误码：%d\n", err);
        return;
    }
    
    printf("初始最优适应度：%.6f (f = %.6f)\n", ga.best_fitness, -ga.best_fitness);
    
    // 执行优化
    cal_ga_result_t result;
    err = cal_genetic_algorithm_optimize(&ga, &result);
    
    if (err == CAL_OK) {
        printf("\n优化完成！\n");
        printf("迭代代数：%u\n", result.generations);
        printf("最优适应度：%.6f\n", result.f_optimal);
        printf("最优解对应的函数值：%.6f\n", -result.f_optimal);
        printf("最优解：[");
        for (uint32_t i = 0; i < dimension; i++) {
            printf("%.6f", result.x_optimal[i]);
            if (i < dimension - 1) printf(", ");
        }
        printf("]\n");
    } else {
        printf("优化失败，错误码：%d\n", err);
    }
    
    cal_genetic_algorithm_free(&ga);
    printf("\n");
}

/**
 * @brief 示例2：优化Rosenbrock函数
 * 
 * Rosenbrock函数：f(x,y) = (1-x)^2 + 100*(y-x^2)^2
 * 最优解：x* = [1, 1]，f(x*) = 0
 */
cal_real_t rosenbrock_fitness(const cal_real_t* x, uint32_t n, void* user_data) {
    (void)user_data;
    
    if (n < 2) return 0.0;
    
    cal_real_t sum = 0.0;
    for (uint32_t i = 0; i < n - 1; i++) {
        cal_real_t term1 = 1.0 - x[i];
        cal_real_t term2 = x[i+1] - x[i] * x[i];
        sum += term1 * term1 + 100.0 * term2 * term2;
    }
    
    return -sum;
}

void example_rosenbrock_optimization(void) {
    printf("=== 示例2：优化Rosenbrock函数 ===\n");
    printf("目标：最小化 f(x,y) = (1-x)^2 + 100*(y-x^2)^2\n");
    printf("搜索空间：[-2, 2]^2\n\n");
    
    const uint32_t dimension = 2;
    
    // 配置遗传算法
    cal_ga_config_t config;
    cal_genetic_algorithm_default_config(&config, dimension);
    
    config.population_size = 50;
    config.max_generations = 100;
    config.crossover_rate = 0.9;
    config.mutation_rate = 0.15;
    config.elitism_rate = 0.2;
    config.selection_type = CAL_GA_SELECTION_TOURNAMENT;
    config.crossover_type = CAL_GA_CROSSOVER_ARITHMETIC;
    config.adaptive_mutation = 1;
    
    // 设置边界
    cal_real_t lower_bounds[2] = {-2.0, -2.0};
    cal_real_t upper_bounds[2] = {2.0, 2.0};
    config.lower_bounds = lower_bounds;
    config.upper_bounds = upper_bounds;
    
    // 初始化遗传算法
    cal_ga_t ga;
    cal_error_t err = cal_genetic_algorithm_init(&ga, &config, rosenbrock_fitness, dimension, NULL);
    
    if (err != CAL_OK) {
        printf("初始化失败，错误码：%d\n", err);
        return;
    }
    
    printf("初始最优适应度：%.6f (f = %.6f)\n", ga.best_fitness, -ga.best_fitness);
    
    // 执行优化（显示进度）
    printf("\n优化进度：\n");
    for (uint32_t gen = 0; gen < config.max_generations; gen++) {
        err = cal_genetic_algorithm_step(&ga);
        if (err != CAL_OK) break;
        
        if (gen % 10 == 0 || gen == config.max_generations - 1) {
            printf("代数 %3u: 最优适应度 = %.6f, f = %.6f\n", 
                   gen, ga.best_fitness, -ga.best_fitness);
        }
        
        if (ga.stagnation_count > 20) {
            printf("收敛于代数 %u\n", gen);
            break;
        }
    }
    
    printf("\n优化完成！\n");
    printf("最优解：[%.6f, %.6f]\n", ga.best_individual[0], ga.best_individual[1]);
    printf("最优函数值：%.6f\n", -ga.best_fitness);
    printf("理论最优解：[1.0, 1.0]，理论最优值：0.0\n");
    
    cal_genetic_algorithm_free(&ga);
    printf("\n");
}

/**
 * @brief 示例3：使用遗传算法优化PID参数
 * 
 * 目标：为一阶系统找到最优PID参数，使阶跃响应的性能指标最优
 */

// PID优化的用户数据
typedef struct {
    cal_real_t setpoint;
    cal_real_t initial_value;
    uint32_t simulation_steps;
    cal_real_t dt;
} pid_optimization_data_t;

// 模拟一阶系统：dx/dt = -x + u
cal_real_t simulate_first_order_system(cal_real_t x, cal_real_t u, cal_real_t dt) {
    return x + dt * (-x + u);
}

// PID参数优化的适应度函数
cal_real_t pid_fitness(const cal_real_t* params, uint32_t n, void* user_data) {
    if (n < 3) return -1e10;
    
    pid_optimization_data_t* data = (pid_optimization_data_t*)user_data;
    
    // 参数：[Kp, Ki, Kd]
    cal_real_t kp = params[0];
    cal_real_t ki = params[1];
    cal_real_t kd = params[2];
    
    // 确保参数为正
    if (kp < 0.0 || ki < 0.0 || kd < 0.0) {
        return -1e10;
    }
    
    // 初始化PID控制器
    cal_pid_config_t pid_config = {
        .kp = kp,
        .ki = ki,
        .kd = kd,
        .integral_max = 100.0,
        .integral_min = -100.0,
        .output_max = 10.0,
        .output_min = -10.0
    };
    
    cal_pid_t pid;
    cal_pid_init(&pid, &pid_config);
    
    // 仿真系统响应
    cal_real_t x = data->initial_value;
    cal_real_t ise = 0.0;  // 误差平方积分
    cal_real_t overshoot = 0.0;
    cal_real_t max_value = x;
    
    for (uint32_t i = 0; i < data->simulation_steps; i++) {
        cal_real_t output;
        cal_pid_execute(&pid, data->setpoint, x, &output);
        
        x = simulate_first_order_system(x, output, data->dt);
        
        cal_real_t error = data->setpoint - x;
        ise += error * error * data->dt;
        
        if (x > max_value) {
            max_value = x;
        }
    }
    
    // 计算超调量
    if (max_value > data->setpoint) {
        overshoot = (max_value - data->setpoint) / data->setpoint;
    }
    
    // 适应度函数：最小化ISE和超调量
    // fitness = -ISE - 100*overshoot
    cal_real_t fitness = -ise - 100.0 * overshoot;
    
    return fitness;
}

void example_pid_parameter_optimization(void) {
    printf("=== 示例3：PID参数优化 ===\n");
    printf("目标：为一阶系统优化PID参数\n");
    printf("系统：dx/dt = -x + u\n");
    printf("性能指标：最小化ISE和超调量\n\n");
    
    const uint32_t dimension = 3;  // Kp, Ki, Kd
    
    // 仿真参数
    pid_optimization_data_t sim_data = {
        .setpoint = 1.0,
        .initial_value = 0.0,
        .simulation_steps = 200,
        .dt = 0.01
    };
    
    // 配置遗传算法
    cal_ga_config_t config;
    cal_genetic_algorithm_default_config(&config, dimension);
    
    config.population_size = 40;
    config.max_generations = 50;
    config.crossover_rate = 0.85;
    config.mutation_rate = 0.12;
    config.elitism_rate = 0.15;
    config.selection_type = CAL_GA_SELECTION_TOURNAMENT;
    config.crossover_type = CAL_GA_CROSSOVER_ARITHMETIC;
    config.tournament_size = 3;
    
    // 设置参数边界
    cal_real_t lower_bounds[3] = {0.0, 0.0, 0.0};
    cal_real_t upper_bounds[3] = {10.0, 5.0, 2.0};
    config.lower_bounds = lower_bounds;
    config.upper_bounds = upper_bounds;
    
    // 初始化遗传算法
    cal_ga_t ga;
    cal_error_t err = cal_genetic_algorithm_init(&ga, &config, pid_fitness, dimension, &sim_data);
    
    if (err != CAL_OK) {
        printf("初始化失败，错误码：%d\n", err);
        return;
    }
    
    printf("开始优化...\n");
    
    // 执行优化
    cal_ga_result_t result;
    err = cal_genetic_algorithm_optimize(&ga, &result);
    
    if (err == CAL_OK) {
        printf("\n优化完成！\n");
        printf("迭代代数：%u\n", result.generations);
        printf("最优适应度：%.6f\n", result.f_optimal);
        printf("\n最优PID参数：\n");
        printf("  Kp = %.6f\n", result.x_optimal[0]);
        printf("  Ki = %.6f\n", result.x_optimal[1]);
        printf("  Kd = %.6f\n", result.x_optimal[2]);
    } else {
        printf("优化失败，错误码：%d\n", err);
    }
    
    cal_genetic_algorithm_free(&ga);
    printf("\n");
}

/**
 * @brief 主函数
 */
int main(void) {
    printf("========================================\n");
    printf("遗传算法示例程序\n");
    printf("========================================\n\n");
    
    // 运行示例
    example_sphere_optimization();
    example_rosenbrock_optimization();
    example_pid_parameter_optimization();
    
    printf("所有示例运行完成！\n");
    
    return 0;
}
