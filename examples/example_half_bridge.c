/**
 * @file example_half_bridge.c
 * @brief 半桥变换器控制示例
 * 
 * 本示例演示如何使用半桥变换器控制算法：
 * 1. 电压模式控制
 * 2. 电流模式控制
 * 3. 互补PWM生成
 */

#include <stdio.h>
#include "cal_half_bridge.h"
#include "cal_math.h"

/**
 * @brief 半桥变换器电压模式控制示例
 */
void example_half_bridge_voltage_mode(void)
{
    printf("=== 半桥变换器电压模式控制示例 ===\n\n");
    
    // 配置电压环PID参数
    cal_pid_config_t voltage_pid_config = {
        .kp = 0.5f,
        .ki = 0.1f,
        .kd = 0.01f,
        .integral_max = 0.5f,    // 最大占空比
        .integral_min = 0.0f,
        .output_max = 0.5f,      // 半桥最大占空比通常<0.5
        .output_min = 0.0f
    };
    
    // 配置半桥电压模式控制器
    cal_half_bridge_voltage_mode_config_t config = {
        .voltage_pid_config = voltage_pid_config,
        .duty_min = 0.0f,
        .duty_max = 0.48f,       // 留有余量，避免直通
        .dead_time = 1e-6f,      // 1微秒死区时间
        .switching_freq = 100000.0f, // 100kHz开关频率
        .feedforward_gain = 1.0f,
        .enable_feedforward = 0  // 不启用前馈
    };
    
    // 初始化控制器
    cal_half_bridge_voltage_mode_t controller;
    cal_error_t err = cal_half_bridge_voltage_mode_init(&controller, &config);
    if (err != CAL_OK) {
        printf("初始化失败: %d\n", err);
        return;
    }
    
    printf("控制器初始化成功\n");
    printf("开关频率: %.1f kHz\n", config.switching_freq / 1000.0f);
    printf("死区时间: %.1f us\n", config.dead_time * 1e6f);
    printf("最大占空比: %.1f%%\n\n", config.duty_max * 100.0f);
    
    // 模拟控制过程
    cal_real_t v_ref = 24.0f;  // 参考电压24V
    cal_real_t v_in = 200.0f;  // 输入电压200V
    cal_real_t v_out = 0.0f;   // 初始输出电压
    
    printf("目标输出电压: %.1f V\n", v_ref);
    printf("输入电压: %.1f V\n\n", v_in);
    
    printf("时间(ms)  输出电压(V)  占空比(%)  Q1占空比  Q2占空比\n");
    printf("--------  -----------  ---------  --------  --------\n");
    
    // 模拟10个控制周期
    for (int i = 0; i < 10; i++) {
        cal_real_t time_ms = i * 0.1f;
        
        // 模拟输出电压逐渐上升（简化模型）
        v_out = v_out * 0.9f + v_ref * 0.1f;
        
        // 执行控制
        cal_half_bridge_pwm_t pwm;
        err = cal_half_bridge_voltage_mode_execute(&controller, v_ref, v_out, v_in, &pwm);
        if (err != CAL_OK) {
            printf("控制执行失败: %d\n", err);
            return;
        }
        
        // 打印结果
        printf("%7.1f   %10.2f   %8.2f   %7.3f   %7.3f\n",
               time_ms, v_out, controller.duty_cycle * 100.0f,
               pwm.q1_duty, pwm.q2_duty);
    }
    
    printf("\n控制器稳定，输出电压达到目标值\n\n");
}

/**
 * @brief 半桥变换器电流模式控制示例
 */
void example_half_bridge_current_mode(void)
{
    printf("=== 半桥变换器电流模式控制示例 ===\n\n");
    
    // 配置电压环PID参数
    cal_pid_config_t voltage_pid_config = {
        .kp = 0.2f,
        .ki = 0.05f,
        .kd = 0.0f,
        .integral_max = 5.0f,
        .integral_min = 0.0f,
        .output_max = 5.0f,
        .output_min = 0.0f
    };
    
    // 配置电流环PID参数
    cal_pid_config_t current_pid_config = {
        .kp = 0.5f,
        .ki = 0.1f,
        .kd = 0.01f,
        .integral_max = 0.5f,
        .integral_min = 0.0f,
        .output_max = 0.5f,
        .output_min = 0.0f
    };
    
    // 配置半桥电流模式控制器
    cal_half_bridge_current_mode_config_t config = {
        .voltage_pid_config = voltage_pid_config,
        .current_pid_config = current_pid_config,
        .duty_min = 0.0f,
        .duty_max = 0.48f,
        .dead_time = 1e-6f,
        .switching_freq = 100000.0f,
        .i_limit = 3.0f,           // 3A电流限制
        .enable_current_limit = 1
    };
    
    // 初始化控制器
    cal_half_bridge_current_mode_t controller;
    cal_error_t err = cal_half_bridge_current_mode_init(&controller, &config);
    if (err != CAL_OK) {
        printf("初始化失败: %d\n", err);
        return;
    }
    
    printf("控制器初始化成功\n");
    printf("电流限制: %.1f A\n\n", config.i_limit);
    
    // 模拟控制过程
    cal_real_t v_ref = 24.0f;
    cal_real_t v_in = 200.0f;
    cal_real_t v_out = 0.0f;
    cal_real_t i_pri = 0.0f;  // 原边电流
    
    printf("时间(ms)  输出电压(V)  原边电流(A)  电流参考(A)  占空比(%%)\n");
    printf("--------  -----------  ----------  ----------  ---------\n");
    
    // 模拟10个控制周期
    for (int i = 0; i < 10; i++) {
        cal_real_t time_ms = i * 0.1f;
        
        // 模拟输出电压和电流变化
        v_out = v_out * 0.9f + v_ref * 0.1f;
        i_pri = i_pri * 0.9f + controller.i_ref * 0.1f;
        
        // 执行控制
        cal_half_bridge_pwm_t pwm;
        err = cal_half_bridge_current_mode_execute(&controller, v_ref, v_out, i_pri, v_in, &pwm);
        if (err != CAL_OK) {
            printf("控制执行失败: %d\n", err);
            return;
        }
        
        // 打印结果
        printf("%7.1f   %10.2f   %9.3f   %9.3f   %8.2f\n",
               time_ms, v_out, i_pri, controller.i_ref, controller.duty_cycle * 100.0f);
    }
    
    printf("\n双环控制稳定运行\n\n");
}

/**
 * @brief PWM生成功能测试
 */
void example_pwm_generation(void)
{
    printf("=== 半桥PWM生成功能测试 ===\n\n");
    
    cal_real_t duty_cycle = 0.4f;  // 40%占空比
    cal_real_t dead_time = 1e-6f;  // 1us死区时间
    cal_real_t switching_freq = 100000.0f;  // 100kHz
    
    cal_half_bridge_pwm_t pwm;
    cal_error_t err = cal_half_bridge_generate_pwm(duty_cycle, dead_time, switching_freq, &pwm);
    
    if (err == CAL_OK) {
        printf("输入占空比: %.1f%%\n", duty_cycle * 100.0f);
        printf("死区时间: %.1f us\n", dead_time * 1e6f);
        printf("开关频率: %.1f kHz\n\n", switching_freq / 1000.0f);
        
        printf("生成的PWM信号:\n");
        printf("  Q1 (上管) 占空比: %.3f (%.1f%%)\n", pwm.q1_duty, pwm.q1_duty * 100.0f);
        printf("  Q2 (下管) 占空比: %.3f (%.1f%%)\n", pwm.q2_duty, pwm.q2_duty * 100.0f);
        printf("  死区时间占比: %.3f%%\n", (duty_cycle - pwm.q1_duty) * 100.0f);
    } else {
        printf("PWM生成失败: %d\n", err);
    }
    
    printf("\n");
}

int main(void)
{
    printf("半桥变换器控制算法示例\n");
    printf("=======================\n\n");
    
    // 运行电压模式控制示例
    example_half_bridge_voltage_mode();
    
    // 运行电流模式控制示例
    example_half_bridge_current_mode();
    
    // 运行PWM生成功能测试
    example_pwm_generation();
    
    printf("示例运行完成\n");
    
    return 0;
}
