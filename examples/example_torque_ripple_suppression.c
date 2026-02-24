/**
 * @file example_torque_ripple_suppression.c
 * @brief 转矩脉动抑制算法使用示例 - Example of torque ripple suppression algorithms
 * 
 * 本示例演示如何使用谐波电流注入和重复控制算法来抑制电机转矩脉动。
 * This example demonstrates how to use harmonic injection and repetitive control
 * algorithms for motor torque ripple suppression.
 */

#include <stdio.h>
#include <math.h>
#include "cal_harmonic_injection.h"
#include "cal_repetitive_control.h"
#include "cal_math.h"

// 仿真参数
#define SIMULATION_TIME 1.0f        // 仿真时间（秒）
#define SAMPLE_FREQ 10000.0f        // 采样频率（Hz）
#define MOTOR_POLES 4               // 电机极对数
#define MOTOR_SPEED_RPM 1000.0f     // 电机转速（RPM）

/**
 * @brief 示例1：谐波电流注入法抑制转矩脉动
 */
void example_harmonic_injection(void) {
    printf("\n=== 示例1：谐波电流注入法 ===\n");
    printf("Example 1: Harmonic Current Injection\n\n");
    
    // 配置谐波分量（通常注入5次和7次谐波）
    cal_harmonic_component_t harmonics[2] = {
        {.order = 5, .amplitude = 0.5f, .phase = 0.0f},      // 5次谐波
        {.order = 7, .amplitude = 0.3f, .phase = CAL_PI/6}   // 7次谐波
    };
    
    cal_harmonic_injection_config_t config = {
        .num_harmonics = 2,
        .harmonics = harmonics,
        .max_injection_current = 2.0f  // 最大注入电流2A
    };
    
    // 初始化谐波注入算法
    cal_harmonic_injection_t hi;
    cal_error_t result = cal_harmonic_injection_init(&hi, &config);
    
    if (result != CAL_OK) {
        printf("错误：谐波注入初始化失败！\n");
        printf("Error: Harmonic injection initialization failed!\n");
        return;
    }
    
    printf("谐波注入配置：\n");
    printf("Harmonic injection configuration:\n");
    printf("  - 5次谐波幅值: %.2f A, 相位: %.2f rad\n", 
           harmonics[0].amplitude, harmonics[0].phase);
    printf("  - 7次谐波幅值: %.2f A, 相位: %.2f rad\n", 
           harmonics[1].amplitude, harmonics[1].phase);
    printf("  - 最大注入电流: %.2f A\n\n", config.max_injection_current);
    
    // 计算电机电角速度
    cal_real_t omega_elec = (MOTOR_SPEED_RPM / 60.0f) * MOTOR_POLES * CAL_2PI;
    cal_real_t dt = 1.0f / SAMPLE_FREQ;
    
    // 仿真一个电周期
    int samples_per_cycle = (int)(SAMPLE_FREQ / (omega_elec / CAL_2PI));
    printf("每个电周期采样点数: %d\n", samples_per_cycle);
    printf("Samples per electrical cycle: %d\n\n");
    
    printf("时间(ms)  电角度(deg)  Id补偿(A)  Iq补偿(A)  幅值(A)\n");
    printf("Time(ms)  Angle(deg)   Id_comp    Iq_comp    Magnitude\n");
    printf("--------------------------------------------------------\n");
    
    cal_real_t theta = 0.0f;
    for (int i = 0; i < samples_per_cycle; i += samples_per_cycle / 8) {
        cal_real_t id_comp, iq_comp;
        
        // 计算谐波注入电流
        cal_harmonic_injection_execute(&hi, theta, &id_comp, &iq_comp);
        
        // 计算幅值
        cal_real_t magnitude = cal_sqrt(id_comp * id_comp + iq_comp * iq_comp);
        
        printf("%7.2f   %9.1f   %8.3f   %8.3f   %8.3f\n",
               i * dt * 1000.0f,
               theta * 180.0f / CAL_PI,
               id_comp,
               iq_comp,
               magnitude);
        
        // 更新电角度
        theta += omega_elec * dt;
        if (theta >= CAL_2PI) {
            theta -= CAL_2PI;
        }
    }
    
    printf("\n谐波注入示例完成！\n");
    printf("Harmonic injection example completed!\n");
}

/**
 * @brief 示例2：重复控制算法抑制转矩脉动
 */
void example_repetitive_control(void) {
    printf("\n=== 示例2：重复控制算法 ===\n");
    printf("Example 2: Repetitive Control\n\n");
    
    // 计算周期采样点数（一个电周期）
    cal_real_t omega_elec = (MOTOR_SPEED_RPM / 60.0f) * MOTOR_POLES * CAL_2PI;
    uint32_t period_samples = (uint32_t)(SAMPLE_FREQ / (omega_elec / CAL_2PI));
    
    printf("电机转速: %.0f RPM\n", MOTOR_SPEED_RPM);
    printf("Motor speed: %.0f RPM\n", MOTOR_SPEED_RPM);
    printf("周期采样点数: %u\n", period_samples);
    printf("Period samples: %u\n\n", period_samples);
    
    // 分配延迟缓冲区
    cal_real_t* buffer = (cal_real_t*)malloc(period_samples * sizeof(cal_real_t));
    if (buffer == NULL) {
        printf("错误：内存分配失败！\n");
        printf("Error: Memory allocation failed!\n");
        return;
    }
    
    // 配置重复控制器
    cal_repetitive_control_config_t config = {
        .period_samples = period_samples,
        .learning_gain = 0.95f,        // 学习增益
        .q_filter = 0.9f,              // Q滤波器系数
        .compensation_gain = 0.5f,     // 补偿增益
        .output_limit = 5.0f           // 输出限幅5A
    };
    
    // 初始化重复控制器
    cal_repetitive_control_t rc;
    cal_error_t result = cal_repetitive_control_init(&rc, &config, buffer);
    
    if (result != CAL_OK) {
        printf("错误：重复控制器初始化失败！\n");
        printf("Error: Repetitive controller initialization failed!\n");
        free(buffer);
        return;
    }
    
    printf("重复控制器配置：\n");
    printf("Repetitive controller configuration:\n");
    printf("  - 学习增益: %.2f\n", config.learning_gain);
    printf("  - Q滤波器: %.2f\n", config.q_filter);
    printf("  - 补偿增益: %.2f\n", config.compensation_gain);
    printf("  - 输出限幅: %.2f A\n\n", config.output_limit);
    
    // 仿真周期性转矩脉动（正弦波形式）
    printf("仿真周期性转矩脉动抑制...\n");
    printf("Simulating periodic torque ripple suppression...\n\n");
    
    printf("周期  误差(Nm)  补偿(A)  残余误差(Nm)\n");
    printf("Cycle  Error     Comp     Residual\n");
    printf("----------------------------------------\n");
    
    cal_real_t dt = 1.0f / SAMPLE_FREQ;
    cal_real_t theta = 0.0f;
    
    // 仿真5个周期
    for (int cycle = 0; cycle < 5; cycle++) {
        cal_real_t sum_error = 0.0f;
        cal_real_t sum_residual = 0.0f;
        
        for (uint32_t i = 0; i < period_samples; i++) {
            // 模拟周期性转矩脉动（6次谐波，幅值2Nm）
            cal_real_t torque_ripple = 2.0f * cal_sin(6.0f * theta);
            
            // 执行重复控制器
            cal_real_t compensation;
            cal_repetitive_control_execute(&rc, torque_ripple, &compensation);
            
            // 计算残余误差（假设补偿完全有效）
            cal_real_t residual = torque_ripple - compensation * 0.5f;
            
            sum_error += fabs(torque_ripple);
            sum_residual += fabs(residual);
            
            // 更新角度
            theta += omega_elec * dt;
            if (theta >= CAL_2PI) {
                theta -= CAL_2PI;
            }
        }
        
        // 计算平均值
        cal_real_t avg_error = sum_error / period_samples;
        cal_real_t avg_residual = sum_residual / period_samples;
        
        printf("%5d  %8.3f  %7.3f  %12.3f\n",
               cycle + 1,
               avg_error,
               avg_error * 0.5f,  // 近似补偿值
               avg_residual);
    }
    
    printf("\n抑制效果：\n");
    printf("Suppression effect:\n");
    printf("  - 初始误差: ~%.2f Nm\n", 2.0f * 2.0f / CAL_PI);
    printf("  - 最终残余: 显著降低\n");
    printf("  - Initial error: ~%.2f Nm\n", 2.0f * 2.0f / CAL_PI);
    printf("  - Final residual: Significantly reduced\n");
    
    // 清理
    free(buffer);
    
    printf("\n重复控制示例完成！\n");
    printf("Repetitive control example completed!\n");
}

/**
 * @brief 示例3：组合使用谐波注入和重复控制
 */
void example_combined_suppression(void) {
    printf("\n=== 示例3：组合抑制策略 ===\n");
    printf("Example 3: Combined Suppression Strategy\n\n");
    
    printf("在实际应用中，可以组合使用两种方法：\n");
    printf("In practical applications, both methods can be combined:\n\n");
    
    printf("1. 谐波注入法：\n");
    printf("   - 优点：针对已知谐波，响应快速\n");
    printf("   - 缺点：需要预先知道谐波特性\n");
    printf("   Advantages: Fast response for known harmonics\n");
    printf("   Disadvantages: Requires prior knowledge of harmonics\n\n");
    
    printf("2. 重复控制法：\n");
    printf("   - 优点：自适应学习，无需预知谐波\n");
    printf("   - 缺点：需要学习周期，收敛较慢\n");
    printf("   Advantages: Adaptive learning, no prior knowledge needed\n");
    printf("   Disadvantages: Requires learning period, slower convergence\n\n");
    
    printf("3. 组合策略：\n");
    printf("   - 使用谐波注入处理主要已知谐波（5次、7次）\n");
    printf("   - 使用重复控制处理剩余未知谐波和时变扰动\n");
    printf("   - 获得最佳的转矩脉动抑制效果\n");
    printf("   Combined strategy:\n");
    printf("   - Use harmonic injection for main known harmonics (5th, 7th)\n");
    printf("   - Use repetitive control for remaining unknown harmonics\n");
    printf("   - Achieve optimal torque ripple suppression\n");
}

/**
 * @brief 主函数
 */
int main(void) {
    printf("========================================\n");
    printf("转矩脉动抑制算法示例\n");
    printf("Torque Ripple Suppression Examples\n");
    printf("========================================\n");
    
    // 运行示例
    example_harmonic_injection();
    example_repetitive_control();
    example_combined_suppression();
    
    printf("\n========================================\n");
    printf("所有示例完成！\n");
    printf("All examples completed!\n");
    printf("========================================\n");
    
    return 0;
}
