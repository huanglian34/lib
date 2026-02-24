/**
 * @file test_pso_simple.c
 * @brief 简单的PSO测试程序
 */

#include "cal_particle_swarm.h"
#include <stdio.h>
#include <math.h>

/**
 * @brief 简单的二次函数：f(x) = (x-2)^2 + (y-3)^2
 * 最优解：x=2, y=3, f(x*)=0
 */
cal_real_t simple_function(const cal_real_t* x, uint32_t n, void* user_data) {
    (void)user_data;
    (void)n;
    
    cal_real_t dx = x[0] - 2.0f;
    cal_real_t dy = x[1] - 3.0f;
    return dx * dx + dy * dy;
}

int main(void) {
    printf("粒子群优化算法简单测试\n");
    printf("======================\n\n");
    
    const uint32_t dimension = 2;
    
    cal_pso_t pso;
    cal_pso_config_t config;
    
    // 获取默认配置
    cal_particle_swarm_default_config(&config, dimension);
    
    // 自定义参数
    config.num_particles = 20;
    config.max_iterations = 50;
    config.tolerance = 1e-6f;
    
    printf("配置参数:\n");
    printf("  粒子数量: %u\n", config.num_particles);
    printf("  最大迭代次数: %u\n", config.max_iterations);
    printf("  收敛容差: %.2e\n", config.tolerance);
    printf("  惯性权重: %.2f\n", config.inertia_weight);
    printf("  认知系数: %.2f\n", config.cognitive_coeff);
    printf("  社会系数: %.2f\n\n", config.social_coeff);
    
    // 初始化优化器
    cal_error_t err = cal_particle_swarm_init(&pso, &config, simple_function, dimension, NULL);
    if (err != CAL_OK) {
        printf("初始化失败: %d\n", err);
        return 1;
    }
    
    printf("目标函数: f(x,y) = (x-2)^2 + (y-3)^2\n");
    printf("理论最优解: x=2, y=3, f(x*)=0\n\n");
    
    // 执行优化
    cal_pso_result_t result;
    err = cal_particle_swarm_optimize(&pso, &result);
    
    printf("优化结果:\n");
    printf("  状态: %s\n", result.status == CAL_OK ? "收敛" : "未收敛");
    printf("  迭代次数: %u\n", result.iterations);
    printf("  最优值: %.10f\n", result.f_optimal);
    printf("  最优解: x=%.6f, y=%.6f\n", result.x_optimal[0], result.x_optimal[1]);
    
    // 计算误差
    cal_real_t error_x = fabs(result.x_optimal[0] - 2.0f);
    cal_real_t error_y = fabs(result.x_optimal[1] - 3.0f);
    printf("  误差: Δx=%.6f, Δy=%.6f\n", error_x, error_y);
    
    // 验证结果
    if (result.f_optimal < 0.01f && error_x < 0.1f && error_y < 0.1f) {
        printf("\n✓ 测试通过！PSO成功找到最优解。\n");
    } else {
        printf("\n✗ 测试失败：结果不够精确。\n");
    }
    
    // 释放资源
    cal_particle_swarm_free(&pso);
    free(config.lower_bounds);
    free(config.upper_bounds);
    
    return 0;
}
