/**
 * @file test_genetic_algorithm_simple.c
 * @brief 遗传算法简单测试
 */

#include "cal_genetic_algorithm.h"
#include <stdio.h>
#include <math.h>

/**
 * @brief 测试函数：Sphere函数
 * f(x) = sum(x_i^2)
 * 最优解：x* = [0, 0, 0]，f(x*) = 0
 */
float sphere_fitness(const float* x, unsigned int n, void* user_data) {
    (void)user_data;
    
    float sum = 0.0f;
    for (unsigned int i = 0; i < n; i++) {
        sum += x[i] * x[i];
    }
    
    return -sum;  // 负值，因为GA最大化适应度
}

int main(void) {
    printf("遗传算法简单测试\n");
    printf("==================\n\n");
    
    const unsigned int dimension = 3;
    
    // 配置遗传算法
    cal_ga_config_t config;
    cal_genetic_algorithm_default_config(&config, dimension);
    
    config.population_size = 30;
    config.max_generations = 50;
    config.crossover_rate = 0.8f;
    config.mutation_rate = 0.1f;
    config.selection_type = CAL_GA_SELECTION_TOURNAMENT;
    config.crossover_type = CAL_GA_CROSSOVER_ARITHMETIC;
    
    // 设置边界
    float lower_bounds[3] = {-5.0f, -5.0f, -5.0f};
    float upper_bounds[3] = {5.0f, 5.0f, 5.0f};
    config.lower_bounds = lower_bounds;
    config.upper_bounds = upper_bounds;
    
    // 初始化遗传算法
    cal_ga_t ga;
    cal_error_t err = cal_genetic_algorithm_init(&ga, &config, sphere_fitness, dimension, NULL);
    
    if (err != CAL_OK) {
        printf("初始化失败，错误码：%d\n", err);
        return 1;
    }
    
    printf("目标：最小化 f(x) = sum(x_i^2)\n");
    printf("搜索空间：[-5, 5]^3\n");
    printf("种群大小：%u\n", config.population_size);
    printf("最大代数：%u\n\n", config.max_generations);
    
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
        for (unsigned int i = 0; i < dimension; i++) {
            printf("%.6f", result.x_optimal[i]);
            if (i < dimension - 1) printf(", ");
        }
        printf("]\n");
        printf("\n理论最优解：[0.0, 0.0, 0.0]，理论最优值：0.0\n");
        
        // 检查结果
        float error = -result.f_optimal;
        if (error < 0.1f) {
            printf("\n测试通过！误差 %.6f < 0.1\n", error);
        } else {
            printf("\n警告：误差较大 %.6f\n", error);
        }
    } else {
        printf("优化失败，错误码：%d\n", err);
    }
    
    cal_genetic_algorithm_free(&ga);
    
    return 0;
}
