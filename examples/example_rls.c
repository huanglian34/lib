/**
 * @file example_rls.c
 * @brief 递推最小二乘法（RLS）使用示例
 * 
 * 本示例演示如何使用RLS算法进行在线参数辨识。
 * 
 * 示例场景：
 * 假设有一个一阶系统：y(k) = a * u(k-1) + b
 * 其中 a = 0.8, b = 0.5 是待辨识的参数
 * 
 * 使用RLS算法从输入输出数据中估计参数 a 和 b
 */

#include "cal_rls.h"
#include <stdio.h>
#include <math.h>

// 真实系统参数
#define TRUE_A  0.8
#define TRUE_B  0.5

// 仿真参数
#define NUM_SAMPLES  100

/**
 * @brief 生成测试输入信号（正弦波）
 */
static cal_real_t generate_input(uint32_t k) {
    return sin(2.0 * 3.14159265358979323846 * k / 20.0);
}

/**
 * @brief 真实系统输出（带噪声）
 */
static cal_real_t true_system_output(cal_real_t u_prev) {
    // y(k) = a * u(k-1) + b + noise
    cal_real_t noise = 0.01 * (rand() / (cal_real_t)RAND_MAX - 0.5);
    return TRUE_A * u_prev + TRUE_B + noise;
}

int main(void) {
    printf("=== RLS Parameter Identification Example ===\n\n");
    printf("True system: y(k) = %.2f * u(k-1) + %.2f\n\n", TRUE_A, TRUE_B);
    
    // 配置RLS算法
    cal_rls_config_t config = {
        .param_count = 2,              // 2个参数: a 和 b
        .forgetting_factor = 0.98,     // 遗忘因子
        .initial_covariance = 1000.0   // 初始协方差（大值表示初始不确定性高）
    };
    
    // 初始化RLS
    cal_rls_t rls;
    cal_error_t err = cal_rls_init(&rls, &config);
    if (err != CAL_OK) {
        printf("Error: Failed to initialize RLS (error code: %d)\n", err);
        return -1;
    }
    
    printf("RLS initialized with:\n");
    printf("  - Parameter count: %u\n", config.param_count);
    printf("  - Forgetting factor: %.3f\n", config.forgetting_factor);
    printf("  - Initial covariance: %.1f\n\n", config.initial_covariance);
    
    // 参数估计缓冲区
    cal_real_t theta[2];
    
    // 回归向量 φ = [u(k-1), 1]
    cal_real_t phi[2];
    
    // 初始输入
    cal_real_t u_prev = 0.0;
    
    printf("Starting parameter identification...\n");
    printf("k\tu(k)\ty(k)\ta_est\tb_est\terror_a\terror_b\n");
    printf("-------------------------------------------------------------------\n");
    
    // 运行RLS算法
    for (uint32_t k = 0; k < NUM_SAMPLES; k++) {
        // 生成输入信号
        cal_real_t u = generate_input(k);
        
        // 获取系统输出
        cal_real_t y = true_system_output(u_prev);
        
        // 构造回归向量 φ = [u(k-1), 1]
        phi[0] = u_prev;
        phi[1] = 1.0;
        
        // 更新RLS
        err = cal_rls_update(&rls, phi, y);
        if (err != CAL_OK) {
            printf("Error: RLS update failed at k=%u (error code: %d)\n", k, err);
            break;
        }
        
        // 获取当前参数估计
        err = cal_rls_get_parameters(&rls, theta);
        if (err != CAL_OK) {
            printf("Error: Failed to get parameters (error code: %d)\n", err);
            break;
        }
        
        // 计算估计误差
        cal_real_t error_a = fabs(theta[0] - TRUE_A);
        cal_real_t error_b = fabs(theta[1] - TRUE_B);
        
        // 每10步打印一次结果
        if (k % 10 == 0 || k == NUM_SAMPLES - 1) {
            printf("%u\t%.3f\t%.3f\t%.4f\t%.4f\t%.4f\t%.4f\n", 
                   k, u, y, theta[0], theta[1], error_a, error_b);
        }
        
        // 更新上一时刻输入
        u_prev = u;
    }
    
    printf("\n=== Final Results ===\n");
    printf("True parameters:      a = %.4f, b = %.4f\n", TRUE_A, TRUE_B);
    printf("Estimated parameters: a = %.4f, b = %.4f\n", theta[0], theta[1]);
    printf("Estimation errors:    Δa = %.4f, Δb = %.4f\n", 
           fabs(theta[0] - TRUE_A), fabs(theta[1] - TRUE_B));
    
    // 计算相对误差百分比
    cal_real_t rel_error_a = fabs(theta[0] - TRUE_A) / TRUE_A * 100.0;
    cal_real_t rel_error_b = fabs(theta[1] - TRUE_B) / TRUE_B * 100.0;
    printf("Relative errors:      Δa = %.2f%%, Δb = %.2f%%\n", rel_error_a, rel_error_b);
    
    // 清理资源
    cal_rls_deinit(&rls);
    
    printf("\nRLS example completed successfully!\n");
    
    return 0;
}
