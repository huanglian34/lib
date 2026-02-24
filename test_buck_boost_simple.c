/**
 * @file test_buck_boost_simple.c
 * @brief 简单的Buck-Boost变换器测试程序
 */

#ifdef _MSC_VER
#pragma execution_character_set("utf-8")
#endif

#include <stdio.h>
#include <math.h>
#include "include/cal_buck_boost.h"

int main(void)
{
    printf("Buck-Boost变换器控制算法测试\n");
    printf("================================\n\n");
    
    // 测试1: 电压模式控制初始化
    printf("测试1: 电压模式控制初始化\n");
    
    cal_pid_config_t voltage_pid_config = {
        .kp = 0.5f,
        .ki = 0.1f,
        .kd = 0.01f,
        .integral_max = 1.0f,
        .integral_min = 0.0f,
        .output_max = 0.9f,
        .output_min = 0.0f
    };
    
    cal_buck_boost_voltage_mode_config_t vm_config = {
        .voltage_pid_config = voltage_pid_config,
        .duty_min = 0.0f,
        .duty_max = 0.9f,
        .feedforward_gain = 0.8f,
        .enable_feedforward = 1
    };
    
    cal_buck_boost_voltage_mode_t vm_controller;
    cal_error_t err = cal_buck_boost_voltage_mode_init(&vm_controller, &vm_config);
    
    if (err == CAL_OK) {
        printf("  ✓ 电压模式控制器初始化成功\n");
    } else {
        printf("  ✗ 电压模式控制器初始化失败，错误码: %d\n", err);
        return 1;
    }
    
    // 测试2: 电压模式控制执行
    printf("\n测试2: 电压模式控制执行\n");
    
    cal_real_t v_ref = 15.0f;  // 目标输出电压 15V
    cal_real_t v_in = 12.0f;   // 输入电压 12V
    cal_real_t v_out = 10.0f;  // 当前输出电压 10V
    cal_real_t duty_cycle;
    
    err = cal_buck_boost_voltage_mode_execute(&vm_controller, v_ref, v_out, v_in, &duty_cycle);
    
    if (err == CAL_OK) {
        printf("  ✓ 电压模式控制执行成功\n");
        printf("    输入电压: %.2fV\n", v_in);
        printf("    目标电压: %.2fV\n", v_ref);
        printf("    当前电压: %.2fV\n", v_out);
        printf("    计算占空比: %.2f%%\n", duty_cycle * 100.0f);
        
        // 验证占空比在合理范围内
        if (duty_cycle >= 0.0f && duty_cycle <= 0.9f) {
            printf("  ✓ 占空比在有效范围内\n");
        } else {
            printf("  ✗ 占空比超出范围\n");
        }
    } else {
        printf("  ✗ 电压模式控制执行失败，错误码: %d\n", err);
        return 1;
    }
    
    // 测试3: 电流模式控制初始化
    printf("\n测试3: 电流模式控制初始化\n");
    
    cal_pid_config_t current_pid_config = {
        .kp = 0.8f,
        .ki = 0.2f,
        .kd = 0.01f,
        .integral_max = 1.0f,
        .integral_min = 0.0f,
        .output_max = 0.9f,
        .output_min = 0.0f
    };
    
    cal_buck_boost_current_mode_config_t cm_config = {
        .voltage_pid_config = voltage_pid_config,
        .current_pid_config = current_pid_config,
        .duty_min = 0.0f,
        .duty_max = 0.9f,
        .i_limit = 3.0f,
        .enable_current_limit = 1
    };
    
    cal_buck_boost_current_mode_t cm_controller;
    err = cal_buck_boost_current_mode_init(&cm_controller, &cm_config);
    
    if (err == CAL_OK) {
        printf("  ✓ 电流模式控制器初始化成功\n");
    } else {
        printf("  ✗ 电流模式控制器初始化失败，错误码: %d\n", err);
        return 1;
    }
    
    // 测试4: 电流模式控制执行
    printf("\n测试4: 电流模式控制执行\n");
    
    v_ref = 9.0f;      // 目标输出电压 9V
    v_in = 12.0f;      // 输入电压 12V
    v_out = 8.0f;      // 当前输出电压 8V
    cal_real_t i_L = 1.5f;  // 当前电感电流 1.5A
    
    err = cal_buck_boost_current_mode_execute(&cm_controller, v_ref, v_out, i_L, v_in, &duty_cycle);
    
    if (err == CAL_OK) {
        printf("  ✓ 电流模式控制执行成功\n");
        printf("    输入电压: %.2fV\n", v_in);
        printf("    目标电压: %.2fV\n", v_ref);
        printf("    当前电压: %.2fV\n", v_out);
        printf("    电感电流: %.2fA\n", i_L);
        printf("    电流参考: %.2fA\n", cm_controller.i_ref);
        printf("    计算占空比: %.2f%%\n", duty_cycle * 100.0f);
        
        // 验证占空比在合理范围内
        if (duty_cycle >= 0.0f && duty_cycle <= 0.9f) {
            printf("  ✓ 占空比在有效范围内\n");
        } else {
            printf("  ✗ 占空比超出范围\n");
        }
        
        // 验证电流限制
        if (cm_controller.i_ref <= cm_config.i_limit) {
            printf("  ✓ 电流参考值在限制范围内\n");
        } else {
            printf("  ✗ 电流参考值超出限制\n");
        }
    } else {
        printf("  ✗ 电流模式控制执行失败，错误码: %d\n", err);
        return 1;
    }
    
    // 测试5: 重置功能
    printf("\n测试5: 重置功能\n");
    
    err = cal_buck_boost_voltage_mode_reset(&vm_controller);
    if (err == CAL_OK) {
        printf("  ✓ 电压模式控制器重置成功\n");
    } else {
        printf("  ✗ 电压模式控制器重置失败\n");
    }
    
    err = cal_buck_boost_current_mode_reset(&cm_controller);
    if (err == CAL_OK) {
        printf("  ✓ 电流模式控制器重置成功\n");
    } else {
        printf("  ✗ 电流模式控制器重置失败\n");
    }
    
    // 测试6: 参数设置
    printf("\n测试6: 参数设置\n");
    
    err = cal_buck_boost_voltage_mode_set_vref(&vm_controller, 18.0f);
    if (err == CAL_OK && vm_controller.v_ref == 18.0f) {
        printf("  ✓ 电压参考值设置成功\n");
    } else {
        printf("  ✗ 电压参考值设置失败\n");
    }
    
    err = cal_buck_boost_current_mode_set_current_limit(&cm_controller, 5.0f);
    if (err == CAL_OK && cm_controller.i_limit == 5.0f) {
        printf("  ✓ 电流限制设置成功\n");
    } else {
        printf("  ✗ 电流限制设置失败\n");
    }
    
    // 测试7: 错误处理
    printf("\n测试7: 错误处理\n");
    
    // 测试空指针
    err = cal_buck_boost_voltage_mode_init(NULL, &vm_config);
    if (err == CAL_ERROR_NULL_POINTER) {
        printf("  ✓ 空指针检测正常\n");
    } else {
        printf("  ✗ 空指针检测失败\n");
    }
    
    // 测试无效输入电压
    err = cal_buck_boost_voltage_mode_execute(&vm_controller, 15.0f, 10.0f, 0.0f, &duty_cycle);
    if (err == CAL_ERROR_INVALID_PARAM) {
        printf("  ✓ 无效输入电压检测正常\n");
    } else {
        printf("  ✗ 无效输入电压检测失败\n");
    }
    
    printf("\n================================\n");
    printf("所有测试完成！\n");
    
    return 0;
}
