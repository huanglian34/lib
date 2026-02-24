/**
 * @file test_llc_simple.c
 * @brief 简单的LLC谐振变换器控制测试
 */

#include <stdio.h>
#include "cal_llc_resonant.h"
#include "cal_pid.h"

int main(void)
{
    printf("=== LLC谐振变换器控制简单测试 ===\n\n");
    
    // 1. 测试谐振频率计算
    printf("1. 测试谐振频率计算\n");
    cal_real_t Lr = 100e-6;  // 100 μH
    cal_real_t Cr = 100e-9;  // 100 nF
    cal_real_t fr;
    
    cal_error_t err = cal_llc_calculate_resonant_freq(Lr, Cr, &fr);
    if (err == CAL_OK) {
        printf("   Lr = %.1f μH, Cr = %.1f nF\n", Lr * 1e6, Cr * 1e9);
        printf("   谐振频率 fr = %.1f kHz\n", fr / 1000.0);
        printf("   ✓ 谐振频率计算成功\n\n");
    } else {
        printf("   ✗ 谐振频率计算失败\n\n");
        return -1;
    }
    
    // 2. 测试电感比计算
    printf("2. 测试电感比计算\n");
    cal_real_t Lm = 500e-6;  // 500 μH
    cal_real_t k;
    
    err = cal_llc_calculate_inductance_ratio(Lm, Lr, &k);
    if (err == CAL_OK) {
        printf("   Lm = %.1f μH, Lr = %.1f μH\n", Lm * 1e6, Lr * 1e6);
        printf("   电感比 k = %.2f\n", k);
        printf("   ✓ 电感比计算成功\n\n");
    } else {
        printf("   ✗ 电感比计算失败\n\n");
        return -1;
    }
    
    // 3. 测试控制器初始化
    printf("3. 测试控制器初始化\n");
    
    // 配置PID参数
    cal_pid_config_t pid_config = {
        .kp = 5000.0,
        .ki = 1000.0,
        .kd = 100.0,
        .integral_max = 200000.0,
        .integral_min = 50000.0,
        .output_max = 200000.0,
        .output_min = 50000.0
    };
    
    // 配置谐振参数
    cal_llc_resonant_params_t params = {
        .Lr = Lr,
        .Cr = Cr,
        .Lm = Lm,
        .n = 2.0,
        .fr = fr,
        .Q = 0.5,
        .k = k
    };
    
    // 配置LLC控制器
    cal_llc_resonant_voltage_mode_config_t llc_config = {
        .voltage_pid_config = pid_config,
        .params = params,
        .freq_min = 50000.0,
        .freq_max = 200000.0,
        .dead_time = 200e-9,
        .enable_zvs = 1,
        .enable_freq_tracking = 1
    };
    
    cal_llc_resonant_voltage_mode_t controller;
    err = cal_llc_resonant_voltage_mode_init(&controller, &llc_config);
    if (err == CAL_OK) {
        printf("   ✓ 控制器初始化成功\n");
        printf("   初始开关频率: %.1f kHz\n\n", controller.switching_freq / 1000.0);
    } else {
        printf("   ✗ 控制器初始化失败，错误码=%d\n\n", err);
        return -1;
    }
    
    // 4. 测试控制执行
    printf("4. 测试控制执行\n");
    
    cal_real_t v_ref = 24.0;  // 目标24V
    cal_real_t v_out = 20.0;  // 当前20V
    cal_real_t v_in = 48.0;   // 输入48V
    
    cal_llc_resonant_pwm_t pwm;
    err = cal_llc_resonant_voltage_mode_execute(&controller, v_ref, v_out, v_in, &pwm);
    if (err == CAL_OK) {
        printf("   输入: v_ref=%.1fV, v_out=%.1fV, v_in=%.1fV\n", v_ref, v_out, v_in);
        printf("   输出: 开关频率=%.1f kHz\n", pwm.switching_freq / 1000.0);
        printf("   占空比=%.1f%%, 死区时间=%.0f ns\n", 
               pwm.duty_cycle * 100.0, pwm.dead_time * 1e9);
        printf("   ✓ 控制执行成功\n\n");
    } else {
        printf("   ✗ 控制执行失败，错误码=%d\n\n", err);
        return -1;
    }
    
    // 5. 测试电压增益计算
    printf("5. 测试电压增益计算\n");
    
    cal_real_t gain;
    cal_real_t test_freq = fr;  // 在谐振频率测试
    err = cal_llc_calculate_voltage_gain(&params, test_freq, &gain);
    if (err == CAL_OK) {
        printf("   开关频率 = %.1f kHz (谐振频率)\n", test_freq / 1000.0);
        printf("   电压增益 = %.3f\n", gain);
        printf("   ✓ 电压增益计算成功\n\n");
    } else {
        printf("   ✗ 电压增益计算失败\n\n");
        return -1;
    }
    
    // 6. 测试参数设置
    printf("6. 测试参数设置\n");
    
    err = cal_llc_resonant_voltage_mode_set_vref(&controller, 28.0);
    if (err == CAL_OK) {
        printf("   ✓ 设置电压参考值成功: %.1fV\n", controller.v_ref);
    } else {
        printf("   ✗ 设置电压参考值失败\n");
        return -1;
    }
    
    err = cal_llc_resonant_voltage_mode_set_freq_range(&controller, 40000.0, 250000.0);
    if (err == CAL_OK) {
        printf("   ✓ 设置频率范围成功: %.1f - %.1f kHz\n\n",
               controller.freq_min / 1000.0, controller.freq_max / 1000.0);
    } else {
        printf("   ✗ 设置频率范围失败\n\n");
        return -1;
    }
    
    // 7. 测试控制器重置
    printf("7. 测试控制器重置\n");
    
    err = cal_llc_resonant_voltage_mode_reset(&controller);
    if (err == CAL_OK) {
        printf("   ✓ 控制器重置成功\n");
        printf("   重置后开关频率: %.1f kHz\n\n", controller.switching_freq / 1000.0);
    } else {
        printf("   ✗ 控制器重置失败\n\n");
        return -1;
    }
    
    printf("=== 所有测试通过 ===\n");
    
    return 0;
}
