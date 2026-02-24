/**
 * @file example_sliding_mode.c
 * @brief 滑模控制器使用示例
 * 
 * 演示如何使用滑模控制器进行位置跟踪控制
 */

#include "cal_sliding_mode.h"
#include <stdio.h>
#include <math.h>

/**
 * @brief 简单的一阶系统模拟
 * 
 * @param x 当前状态
 * @param u 控制输入
 * @param dt 时间步长
 * @return 下一时刻状态
 */
static float simulate_system(float x, float u, float dt) {
    /* 一阶系统：dx/dt = -a*x + b*u + disturbance */
    const float a = 1.0f;  /* 系统参数 */
    const float b = 2.0f;  /* 控制增益 */
    const float disturbance = 0.1f * sinf(10.0f * x);  /* 外部扰动 */
    
    float dx = -a * x + b * u + disturbance;
    return x + dx * dt;
}

int main(void) {
    printf("=== 滑模控制器示例 ===\n\n");
    
    /* 配置滑模控制器 */
    cal_smc_config_t config = {
        .c = 5.0f,                              /* 滑模面系数 */
        .reaching_law = CAL_SMC_EXPONENTIAL,    /* 指数趋近律 */
        .epsilon = 2.0f,                        /* 趋近律参数ε */
        .k = 3.0f,                              /* 趋近律参数k */
        .alpha = 0.5f,                          /* 幂次参数（未使用） */
        .beta = 0.5f,                           /* 终端参数（未使用） */
        .p = 0.5f,                              /* 幂次参数（未使用） */
        .q = 0.7f,                              /* 幂次参数（未使用） */
        .suppression = CAL_SMC_BOUNDARY_LAYER,  /* 边界层法抖振抑制 */
        .boundary_thickness = 0.1f,             /* 边界层厚度 */
        .smooth_factor = 10.0f,                 /* 平滑因子（未使用） */
        .output_max = 10.0f,                    /* 输出上限 */
        .output_min = -10.0f,                   /* 输出下限 */
        .sample_time = 0.01f                    /* 采样时间：10ms */
    };
    
    /* 初始化滑模控制器 */
    cal_smc_t smc;
    cal_error_t result = cal_smc_init(&smc, &config);
    if (result != CAL_OK) {
        printf("错误：滑模控制器初始化失败，错误码：%d\n", result);
        return -1;
    }
    
    printf("滑模控制器配置：\n");
    printf("  滑模面系数 c = %.2f\n", config.c);
    printf("  趋近律类型：指数趋近律\n");
    printf("  趋近律参数：ε = %.2f, k = %.2f\n", config.epsilon, config.k);
    printf("  抖振抑制：边界层法（δ = %.2f）\n", config.boundary_thickness);
    printf("  采样时间：%.3f 秒\n\n", config.sample_time);
    
    /* 仿真参数 */
    const float dt = 0.01f;           /* 时间步长：10ms */
    const float sim_time = 5.0f;      /* 仿真时间：5秒 */
    const int steps = (int)(sim_time / dt);
    
    /* 初始状态 */
    float x = 0.0f;                   /* 系统状态（位置） */
    float setpoint = 1.0f;            /* 目标位置 */
    
    printf("开始仿真（目标位置 = %.2f）...\n\n", setpoint);
    printf("时间(s)  位置    控制输入  滑模面   误差\n");
    printf("-------  ------  --------  -------  ------\n");
    
    /* 仿真循环 */
    for (int i = 0; i < steps; i++) {
        float t = i * dt;
        
        /* 执行滑模控制 */
        float u;
        result = cal_smc_execute(&smc, setpoint, x, &u);
        if (result != CAL_OK) {
            printf("错误：滑模控制执行失败，错误码：%d\n", result);
            return -1;
        }
        
        /* 获取滑模面值 */
        float s;
        cal_smc_get_sliding_surface(&smc, &s);
        
        /* 计算误差 */
        float error = setpoint - x;
        
        /* 每0.5秒打印一次 */
        if (i % 50 == 0) {
            printf("%6.2f   %6.3f  %8.3f  %7.3f  %6.3f\n", t, x, u, s, error);
        }
        
        /* 系统仿真 */
        x = simulate_system(x, u, dt);
        
        /* 在2.5秒时改变目标位置 */
        if (i == steps / 2) {
            setpoint = -0.5f;
            printf("\n>>> 目标位置改变为 %.2f <<<\n\n", setpoint);
        }
    }
    
    printf("\n仿真完成！\n");
    
    /* 测试不同的抖振抑制方法 */
    printf("\n=== 测试不同的抖振抑制方法 ===\n\n");
    
    /* 1. 无抖振抑制 */
    config.suppression = CAL_SMC_NO_SUPPRESSION;
    cal_smc_init(&smc, &config);
    printf("1. 无抖振抑制（标准符号函数）\n");
    
    /* 2. 边界层法 */
    config.suppression = CAL_SMC_BOUNDARY_LAYER;
    config.boundary_thickness = 0.05f;
    cal_smc_init(&smc, &config);
    printf("2. 边界层法（δ = %.2f）\n", config.boundary_thickness);
    
    /* 3. 平滑函数法 */
    config.suppression = CAL_SMC_SMOOTH_FUNCTION;
    config.smooth_factor = 20.0f;
    cal_smc_init(&smc, &config);
    printf("3. 平滑函数法（双曲正切，λ = %.2f）\n", config.smooth_factor);
    
    /* 测试不同的趋近律 */
    printf("\n=== 测试不同的趋近律 ===\n\n");
    
    /* 1. 等速趋近律 */
    config.reaching_law = CAL_SMC_CONSTANT_RATE;
    config.suppression = CAL_SMC_BOUNDARY_LAYER;
    config.boundary_thickness = 0.1f;
    cal_smc_init(&smc, &config);
    printf("1. 等速趋近律：ds/dt = -ε*sgn(s)\n");
    
    /* 2. 指数趋近律 */
    config.reaching_law = CAL_SMC_EXPONENTIAL;
    cal_smc_init(&smc, &config);
    printf("2. 指数趋近律：ds/dt = -ε*sgn(s) - k*s\n");
    
    /* 3. 幂次趋近律 */
    config.reaching_law = CAL_SMC_POWER_RATE;
    config.alpha = 0.5f;
    cal_smc_init(&smc, &config);
    printf("3. 幂次趋近律：ds/dt = -ε*|s|^α*sgn(s) - k*s\n");
    
    /* 4. 快速终端趋近律 */
    config.reaching_law = CAL_SMC_FAST_TERMINAL;
    config.alpha = 1.5f;
    config.beta = 2.0f;
    config.p = 0.5f;
    config.q = 0.7f;
    cal_smc_init(&smc, &config);
    printf("4. 快速终端趋近律：ds/dt = -α*|s|^p*sgn(s) - β*|s|^q*sgn(s)\n");
    
    printf("\n所有测试完成！\n");
    
    return 0;
}
