/**
 * @file example_soft_start_protection.c
 * @brief 软启动和过流保护功能示例
 * 
 * 本示例演示如何使用软启动和过流保护功能来保护电源控制器。
 */

#include <stdio.h>
#include "cal_soft_start.h"
#include "cal_overcurrent_protection.h"
#include "cal_buck.h"

int main(void)
{
    printf("=== 软启动和过流保护示例 ===\n\n");
    
    /* ========== 软启动示例 ========== */
    printf("1. 软启动功能演示\n");
    printf("-------------------\n");
    
    // 配置软启动控制器
    cal_soft_start_config_t soft_start_config = {
        .startup_time = 1.0,    // 1秒启动时间
        .sample_time = 0.01     // 10ms采样时间
    };
    
    cal_soft_start_t soft_start;
    cal_error_t err = cal_soft_start_init(&soft_start, &soft_start_config);
    if (err != CAL_OK) {
        printf("软启动初始化失败: %d\n", err);
        return -1;
    }
    
    // 开始软启动，目标电压12V
    cal_real_t v_target = 12.0;
    err = cal_soft_start_begin(&soft_start, v_target);
    if (err != CAL_OK) {
        printf("软启动开始失败: %d\n", err);
        return -1;
    }
    
    printf("目标电压: %.2f V\n", v_target);
    printf("启动时间: %.2f s\n", soft_start_config.startup_time);
    printf("\n时间(s)\t电压参考(V)\t状态\n");
    
    // 模拟软启动过程
    cal_real_t time = 0.0;
    cal_real_t v_ref;
    
    for (int i = 0; i < 120; i++) {  // 1.2秒的模拟
        err = cal_soft_start_execute(&soft_start, &v_ref);
        if (err != CAL_OK) {
            printf("软启动执行失败: %d\n", err);
            break;
        }
        
        // 每100ms打印一次
        if (i % 10 == 0) {
            const char* state_str;
            if (soft_start.state == CAL_SOFT_START_IDLE) {
                state_str = "空闲";
            } else if (soft_start.state == CAL_SOFT_START_RAMPING) {
                state_str = "上升中";
            } else {
                state_str = "完成";
            }
            
            printf("%.2f\t%.2f\t\t%s\n", time, v_ref, state_str);
        }
        
        time += soft_start_config.sample_time;
    }
    
    printf("\n软启动完成: %s\n\n", 
           cal_soft_start_is_completed(&soft_start) ? "是" : "否");
    
    /* ========== 过流保护示例 ========== */
    printf("2. 过流保护功能演示\n");
    printf("-------------------\n");
    
    // 配置过流保护控制器
    cal_overcurrent_protection_config_t ocp_config = {
        .i_threshold = 5.0,     // 5A过流保护阈值
        .i_warning = 4.0,       // 4A警告阈值
        .delay_time = 0.1,      // 100ms延时保护
        .sample_time = 0.001,   // 1ms采样时间
        .enable_instant = 1,    // 启用瞬时保护
        .enable_delay = 1       // 启用延时保护
    };
    
    cal_overcurrent_protection_t ocp;
    err = cal_overcurrent_protection_init(&ocp, &ocp_config);
    if (err != CAL_OK) {
        printf("过流保护初始化失败: %d\n", err);
        return -1;
    }
    
    printf("过流保护阈值: %.2f A\n", ocp_config.i_threshold);
    printf("警告阈值: %.2f A\n", ocp_config.i_warning);
    printf("延时时间: %.3f s\n\n", ocp_config.delay_time);
    
    // 模拟场景1：正常电流
    printf("场景1: 正常电流 (3A)\n");
    cal_real_t i_current = 3.0;
    err = cal_overcurrent_protection_execute(&ocp, i_current);
    printf("电流: %.2f A, 状态: %s, 结果: %s\n\n",
           i_current,
           ocp.state == CAL_OCP_NORMAL ? "正常" : 
           ocp.state == CAL_OCP_WARNING ? "警告" : "触发",
           err == CAL_OK ? "正常" : "保护触发");
    
    // 模拟场景2：警告电流
    printf("场景2: 警告电流 (4.5A)\n");
    i_current = 4.5;
    err = cal_overcurrent_protection_execute(&ocp, i_current);
    printf("电流: %.2f A, 状态: %s, 结果: %s\n\n",
           i_current,
           ocp.state == CAL_OCP_NORMAL ? "正常" : 
           ocp.state == CAL_OCP_WARNING ? "警告" : "触发",
           err == CAL_OK ? "正常" : "保护触发");
    
    // 重置保护
    cal_overcurrent_protection_reset(&ocp);
    
    // 模拟场景3：瞬时过流
    printf("场景3: 瞬时过流 (6A)\n");
    i_current = 6.0;
    err = cal_overcurrent_protection_execute(&ocp, i_current);
    printf("电流: %.2f A, 状态: %s, 结果: %s\n",
           i_current,
           ocp.state == CAL_OCP_NORMAL ? "正常" : 
           ocp.state == CAL_OCP_WARNING ? "警告" : "触发",
           err == CAL_OK ? "正常" : "保护触发");
    printf("触发次数: %u\n\n", cal_overcurrent_protection_get_trigger_count(&ocp));
    
    // 重置保护
    cal_overcurrent_protection_reset(&ocp);
    
    // 模拟场景4：延时过流
    printf("场景4: 延时过流 (5.2A持续150ms)\n");
    i_current = 5.2;
    time = 0.0;
    
    for (int i = 0; i < 200; i++) {  // 200ms模拟
        err = cal_overcurrent_protection_execute(&ocp, i_current);
        
        if (err != CAL_OK) {
            printf("时间: %.3f s, 电流: %.2f A, 保护触发!\n", time, i_current);
            break;
        }
        
        // 每50ms打印一次
        if (i % 50 == 0) {
            printf("时间: %.3f s, 电流: %.2f A, 过流累计: %.3f s\n",
                   time, i_current, ocp.over_current_time);
        }
        
        time += ocp_config.sample_time;
    }
    
    printf("触发次数: %u\n\n", cal_overcurrent_protection_get_trigger_count(&ocp));
    
    /* ========== 集成示例：Buck变换器 + 软启动 + 过流保护 ========== */
    printf("3. 集成示例：Buck变换器控制\n");
    printf("----------------------------\n");
    
    // 配置Buck变换器电压模式控制器
    cal_pid_config_t voltage_pid_config = {
        .kp = 0.1,
        .ki = 10.0,
        .kd = 0.0,
        .integral_max = 1.0,
        .integral_min = 0.0,
        .output_max = 0.9,
        .output_min = 0.0
    };
    
    cal_buck_voltage_mode_config_t buck_config = {
        .voltage_pid_config = voltage_pid_config,
        .duty_min = 0.0,
        .duty_max = 0.9,
        .feedforward_gain = 0.8,
        .enable_feedforward = 1
    };
    
    cal_buck_voltage_mode_t buck;
    err = cal_buck_voltage_mode_init(&buck, &buck_config);
    if (err != CAL_OK) {
        printf("Buck控制器初始化失败: %d\n", err);
        return -1;
    }
    
    // 重置软启动和过流保护
    cal_soft_start_reset(&soft_start);
    cal_overcurrent_protection_reset(&ocp);
    cal_overcurrent_protection_clear_count(&ocp);
    
    // 开始软启动
    v_target = 12.0;
    cal_soft_start_begin(&soft_start, v_target);
    
    printf("Buck变换器启动，目标电压: %.2f V\n", v_target);
    printf("输入电压: 24V\n\n");
    
    printf("时间(s)\t电压参考(V)\t输出电压(V)\t占空比\t\t电流(A)\t状态\n");
    
    // 模拟Buck变换器运行
    time = 0.0;
    cal_real_t v_in = 24.0;
    cal_real_t v_out = 0.0;  // 初始输出电压
    cal_real_t duty_cycle;
    i_current = 0.0;
    
    for (int i = 0; i < 150; i++) {  // 1.5秒模拟
        // 软启动生成电压参考值
        cal_soft_start_execute(&soft_start, &v_ref);
        
        // Buck控制器计算占空比
        cal_buck_voltage_mode_execute(&buck, v_ref, v_out, v_in, &duty_cycle);
        
        // 简化的Buck变换器模型：v_out逐渐跟随v_ref
        // 实际系统中这里应该是物理模型或实际测量值
        v_out += (v_ref - v_out) * 0.1;  // 简单的一阶响应
        
        // 简化的电流模型：i = P_out / v_out，假设负载功率为30W
        cal_real_t p_load = 30.0;
        if (v_out > 0.1) {
            i_current = p_load / v_out;
        }
        
        // 过流保护检测
        err = cal_overcurrent_protection_execute(&ocp, i_current);
        
        const char* status;
        if (err != CAL_OK) {
            status = "过流保护触发!";
        } else if (ocp.state == CAL_OCP_WARNING) {
            status = "警告";
        } else if (!cal_soft_start_is_completed(&soft_start)) {
            status = "软启动中";
        } else {
            status = "正常运行";
        }
        
        // 每100ms打印一次
        if (i % 10 == 0) {
            printf("%.2f\t%.2f\t\t%.2f\t\t%.3f\t\t%.2f\t%s\n",
                   time, v_ref, v_out, duty_cycle, i_current, status);
        }
        
        // 如果过流保护触发，停止模拟
        if (err != CAL_OK) {
            printf("\n过流保护触发，系统停止!\n");
            break;
        }
        
        time += 0.01;  // 10ms步进
    }
    
    printf("\n示例完成!\n");
    
    return 0;
}
