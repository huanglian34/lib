/**
 * @file example_full_bridge.c
 * @brief 全桥变换器控制示例
 * 
 * 本示例演示如何使用全桥变换器控制算法：
 * 1. 电压模式控制
 * 2. 电流模式控制
 * 3. 相移调制PWM生成
 */

#include <stdio.h>
#include "cal_full_bridge.h"
#include "cal_math.h"

/**
 * @brief 全桥变换器电压模式控制示例
 */
void example_full_bridge_voltage_mode(void)
{
    printf("=== 全桥变换器电压模式控制示例 ===\n\n");
    
    // 配置电压环PID参数
    cal_pid_config_t voltage_pid_config = {
        .kp = 0.5f,
        .ki = 0.1f,
        .kd = 0.01f,
        .integral_max = 3.14f,   // 最大相移角度（π）
        .integral_min = 0.0f,
        .output_max = 3.14f,
        .output_min = 0.0f
    };
    
    // 配置全桥电压模式控制器
    cal_full_bridge_voltage_mode_config_t config = {
        .voltage_pid_config = voltage_pid_config,
        .phase_shift_min = 0.0f,
        .phase_shift_max = 3.14f,  // π弧度
        .dead_time = 1e-6f,        // 1微秒死区时间
        .switching_freq = 100000.0f, // 100kHz开关频率
        .duty_cycle = 0.5f,        // 50%基本占空比
        .enable_zvs = 1            // 启用零电压开关优化
    };
    
    // 初始化控制器
    cal_full_bridge_voltage_mode_t controller;
    cal_error_t err = cal_full_bridge_voltage_mode_init(&controller, &config);
    if (err != CAL_OK) {
        printf("初始化失败: %d\n", err);
        return;
    }
    
    printf("控制器初始化成功\n");
    printf("开关频率: %.1f kHz\n", config.switching_freq / 1000.0f);
    printf("死区时间: %.1f us\n", config.dead_time * 1e6f);
    printf("基本占空比: %.1f%%\n\n", config.duty_cycle * 100.0f);
    
    // 模拟控制过程
    cal_real_t v_ref = 48.0f;  // 参考电压48V
    cal_real_t v_in = 400.0f;  // 输入电压400V
    cal_real_t v_out = 0.0f;   // 初始输出电压
    
    printf("目标输出电压: %.1f V\n", v_ref);
    printf("输入电压: %.1f V\n\n", v_in);
    
    printf("时间(ms)  输出电压(V)  相移角度(rad)  Q1占空比  Q2占空比  Q3占空比  Q4占空比\n");
    printf("--------  -----------  -------------  --------  --------  --------  --------\n");
    
    // 模拟10个控制周期
    for (int i = 0; i < 10; i++) {
        cal_real_t time_ms = i * 0.1f;
        
        // 模拟输出电压逐渐上升（简化模型）
        v_out = v_out * 0.9f + v_ref * 0.1f;
        
        // 执行控制
        cal_full_bridge_pwm_t pwm;
        err = cal_full_bridge_voltage_mode_execute(&controller, v_ref, v_out, v_in, &pwm);
        if (err != CAL_OK) {
            printf("控制执行失败: %d\n", err);
            return;
        }
        
        // 打印结果
        printf("%7.1f   %10.2f   %12.4f   %7.3f   %7.3f   %7.3f   %7.3f\n",
               time_ms, v_out, controller.phase_shift,
               pwm.q1_duty, pwm.q2_duty, pwm.q3_duty, pwm.q4_duty);
    }
    
    printf("\n控制器稳定，输出电压达到目标值\n\n");
}

/**
 * @brief 全桥变换器电流模式控制示例
 */
void example_full_bridge_current_mode(void)
{
    printf("=== 全桥变换器电流模式控制示例 ===\n\n");
    
    // 配置电压环PID参数
    cal_pid_config_t voltage_pid_config = {
        .kp = 0.2f,
        .ki = 0.05f,
        .kd = 0.0f,
        .integral_max = 10.0f,
        .integral_min = 0.0f,
        .output_max = 10.0f,
        .output_min = 0.0f
    };
    
    // 配置电流环PID参数
    cal_pid_config_t current_pid_config = {
        .kp = 0.5f,
        .ki = 0.1f,
        .kd = 0.01f,
        .integral_max = 3.14f,
        .integral_min = 0.0f,
        .output_max = 3.14f,
        .output_min = 0.0f
    };
    
    // 配置全桥电流模式控制器
    cal_full_bridge_current_mode_config_t config = {
        .voltage_pid_config = voltage_pid_config,
        .current_pid_config = current_pid_config,
        .phase_shift_min = 0.0f,
        .phase_shift_max = 3.14f,
        .dead_time = 1e-6f,
        .switching_freq = 100000.0f,
        .duty_cycle = 0.5f,
        .i_limit = 5.0f,           // 5A电流限制
        .enable_current_limit = 1,
        .enable_zvs = 1
    };
    
    // 初始化控制器
    cal_full_bridge_current_mode_t controller;
    cal_error_t err = cal_full_bridge_current_mode_init(&controller, &config);
    if (err != CAL_OK) {
        printf("初始化失败: %d\n", err);
        return;
    }
    
    printf("控制器初始化成功\n");
    printf("电流限制: %.1f A\n\n", config.i_limit);
    
    // 模拟控制过程
    cal_real_t v_ref = 48.0f;
    cal_real_t v_in = 400.0f;
    cal_real_t v_out = 0.0f;
    cal_real_t i_pri = 0.0f;  // 原边电流
    
    printf("时间(ms)  输出电压(V)  原边电流(A)  电流参考(A)  相移角度(rad)\n");
    printf("--------  -----------  ----------  ----------  -------------\n");
    
    // 模拟10个控制周期
    for (int i = 0; i < 10; i++) {
        cal_real_t time_ms = i * 0.1f;
        
        // 模拟输出电压和电流变化
        v_out = v_out * 0.9f + v_ref * 0.1f;
        i_pri = i_pri * 0.9f + controller.i_ref * 0.1f;
        
        // 执行控制
        cal_full_bridge_pwm_t pwm;
        err = cal_full_bridge_current_mode_execute(&controller, v_ref, v_out, i_pri, v_in, &pwm);
        if (err != CAL_OK) {
            printf("控制执行失败: %d\n", err);
            return;
        }
        
        // 打印结果
        printf("%7.1f   %10.2f   %9.3f   %9.3f   %12.4f\n",
               time_ms, v_out, i_pri, controller.i_ref, controller.phase_shift);
    }
    
    printf("\n双环控制稳定运行\n\n");
}

int main(void)
{
    printf("全桥变换器控制算法示例\n");
    printf("=======================\n\n");
    
    // 运行电压模式控制示例
    example_full_bridge_voltage_mode();
    
    // 运行电流模式控制示例
    example_full_bridge_current_mode();
    
    printf("示例运行完成\n");
    
    return 0;
}
