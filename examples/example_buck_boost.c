/**
 * @file example_buck_boost.c
 * @brief Buck-Boost变换器控制算法使用示例
 * 
 * 本示例演示如何使用Buck-Boost变换器控制算法：
 * 1. 电压模式控制示例
 * 2. 电流模式控制示例
 */

#ifdef _MSC_VER
#pragma execution_character_set("utf-8")
#endif

#include <stdio.h>
#include "cal_buck_boost.h"

/**
 * @brief 电压模式控制示例
 * 
 * 演示Buck-Boost变换器电压模式控制的基本使用
 */
void example_voltage_mode_control(void)
{
    printf("=== Buck-Boost变换器电压模式控制示例 ===\n\n");
    
    // 配置电压环PID控制器
    cal_pid_config_t voltage_pid_config = {
        .kp = 0.5,
        .ki = 0.1,
        .kd = 0.01,
        .integral_max = 1.0,
        .integral_min = 0.0,
        .output_max = 0.9,
        .output_min = 0.0
    };
    
    // 配置Buck-Boost电压模式控制器
    cal_buck_boost_voltage_mode_config_t config = {
        .voltage_pid_config = voltage_pid_config,
        .duty_min = 0.0,
        .duty_max = 0.9,
        .feedforward_gain = 0.8,
        .enable_feedforward = 1
    };
    
    // 初始化控制器
    cal_buck_boost_voltage_mode_t controller;
    cal_error_t err = cal_buck_boost_voltage_mode_init(&controller, &config);
    if (err != CAL_OK) {
        printf("初始化失败，错误码: %d\n", err);
        return;
    }
    
    printf("控制器初始化成功\n");
    printf("目标输出电压: 15.0V\n");
    printf("输入电压: 12.0V\n\n");
    
    // 模拟控制过程
    cal_real_t v_ref = 15.0;  // 目标输出电压 15V（升压）
    cal_real_t v_in = 12.0;   // 输入电压 12V
    cal_real_t v_out = 0.0;   // 初始输出电压
    cal_real_t duty_cycle;
    
    printf("时间(ms)  输出电压(V)  占空比(%%)\n");
    printf("-------------------------------\n");
    
    // 模拟10个控制周期
    for (int i = 0; i < 10; i++) {
        // 执行控制算法
        err = cal_buck_boost_voltage_mode_execute(&controller, v_ref, v_out, v_in, &duty_cycle);
        if (err != CAL_OK) {
            printf("执行失败，错误码: %d\n", err);
            return;
        }
        
        // 模拟系统响应（简化模型）
        // 实际系统中，输出电压由电路动态特性决定
        cal_real_t v_target = v_in * duty_cycle / (1.0 - duty_cycle);
        v_out = v_out * 0.7 + v_target * 0.3;  // 一阶滤波模拟
        
        printf("%4d      %8.3f      %6.2f\n", i, v_out, duty_cycle * 100.0);
    }
    
    printf("\n");
}

/**
 * @brief 电流模式控制示例
 * 
 * 演示Buck-Boost变换器电流模式控制的基本使用
 */
void example_current_mode_control(void)
{
    printf("=== Buck-Boost变换器电流模式控制示例 ===\n\n");
    
    // 配置电压环PID控制器
    cal_pid_config_t voltage_pid_config = {
        .kp = 0.3,
        .ki = 0.05,
        .kd = 0.0,
        .integral_max = 5.0,
        .integral_min = 0.0,
        .output_max = 3.0,
        .output_min = 0.0
    };
    
    // 配置电流环PID控制器
    cal_pid_config_t current_pid_config = {
        .kp = 0.8,
        .ki = 0.2,
        .kd = 0.01,
        .integral_max = 1.0,
        .integral_min = 0.0,
        .output_max = 0.9,
        .output_min = 0.0
    };
    
    // 配置Buck-Boost电流模式控制器
    cal_buck_boost_current_mode_config_t config = {
        .voltage_pid_config = voltage_pid_config,
        .current_pid_config = current_pid_config,
        .duty_min = 0.0,
        .duty_max = 0.9,
        .i_limit = 3.0,
        .enable_current_limit = 1
    };
    
    // 初始化控制器
    cal_buck_boost_current_mode_t controller;
    cal_error_t err = cal_buck_boost_current_mode_init(&controller, &config);
    if (err != CAL_OK) {
        printf("初始化失败，错误码: %d\n", err);
        return;
    }
    
    printf("控制器初始化成功\n");
    printf("目标输出电压: 9.0V\n");
    printf("输入电压: 12.0V\n");
    printf("电流限制: 3.0A\n\n");
    
    // 模拟控制过程
    cal_real_t v_ref = 9.0;   // 目标输出电压 9V（降压）
    cal_real_t v_in = 12.0;   // 输入电压 12V
    cal_real_t v_out = 0.0;   // 初始输出电压
    cal_real_t i_L = 0.0;     // 初始电感电流
    cal_real_t duty_cycle;
    
    printf("时间(ms)  输出电压(V)  电感电流(A)  占空比(%%)\n");
    printf("---------------------------------------------\n");
    
    // 模拟10个控制周期
    for (int i = 0; i < 10; i++) {
        // 执行控制算法
        err = cal_buck_boost_current_mode_execute(&controller, v_ref, v_out, i_L, v_in, &duty_cycle);
        if (err != CAL_OK) {
            printf("执行失败，错误码: %d\n", err);
            return;
        }
        
        // 模拟系统响应（简化模型）
        cal_real_t v_target = v_in * duty_cycle / (1.0 - duty_cycle + 0.01);
        v_out = v_out * 0.7 + v_target * 0.3;
        
        // 模拟电感电流（简化）
        cal_real_t i_target = controller.i_ref;
        i_L = i_L * 0.6 + i_target * 0.4;
        
        printf("%4d      %8.3f      %8.3f      %6.2f\n", 
               i, v_out, i_L, duty_cycle * 100.0);
    }
    
    printf("\n");
}

/**
 * @brief Buck-Boost变换器特性说明
 */
void print_buck_boost_characteristics(void)
{
    printf("=== Buck-Boost变换器特性 ===\n\n");
    
    printf("1. 工作原理：\n");
    printf("   - 输出电压可以高于或低于输入电压\n");
    printf("   - 输出电压极性与输入电压相反（反相）\n");
    printf("   - 电压关系：Vout = -Vin * D / (1 - D)\n\n");
    
    printf("2. 占空比与电压关系：\n");
    printf("   - D < 0.5: 降压模式（|Vout| < Vin）\n");
    printf("   - D = 0.5: |Vout| = Vin\n");
    printf("   - D > 0.5: 升压模式（|Vout| > Vin）\n\n");
    
    printf("3. 控制模式：\n");
    printf("   - 电压模式：直接控制输出电压\n");
    printf("   - 电流模式：双环控制，内环电流+外环电压\n\n");
    
    printf("4. 应用场景：\n");
    printf("   - 电池供电系统（电池电压变化范围大）\n");
    printf("   - 需要输出电压可高可低的场合\n");
    printf("   - 输入电压不稳定的系统\n\n");
}

int main(void)
{
    printf("Buck-Boost变换器控制算法示例\n");
    printf("================================\n\n");
    
    // 打印Buck-Boost变换器特性
    print_buck_boost_characteristics();
    
    // 电压模式控制示例
    example_voltage_mode_control();
    
    // 电流模式控制示例
    example_current_mode_control();
    
    printf("示例运行完成\n");
    
    return 0;
}
