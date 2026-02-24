/**
 * @file example_power_control_complete.c
 * @brief 完整的电源控制示例
 * 
 * 本示例演示完整的DC-DC变换器控制系统，包括：
 * - Buck变换器电压模式控制
 * - Boost变换器电流模式控制
 * - 软启动功能
 * - 过流保护
 * - 电压前馈补偿
 * - 负载突变响应
 * 
 * 这是一个综合性示例，展示如何将多个算法模块集成在一起实现完整的电源控制系统。
 */

#include <stdio.h>
#include <math.h>
#include "cal_buck.h"
#include "cal_boost.h"
#include "cal_soft_start.h"
#include "cal_overcurrent_protection.h"
#include "cal_first_order_lpf.h"
#include "cal_pid.h"

/* Buck变换器参数 */
#define BUCK_VIN            24.0f       // 输入电压 (V)
#define BUCK_VOUT_TARGET    12.0f       // 目标输出电压 (V)
#define BUCK_L              100e-6f     // 电感 (H)
#define BUCK_C              100e-6f     // 电容 (F)
#define BUCK_RL             10.0f       // 负载电阻 (Ω)
#define BUCK_FREQ           100000.0f   // 开关频率 (Hz)

/* Boost变换器参数 */
#define BOOST_VIN           12.0f       // 输入电压 (V)
#define BOOST_VOUT_TARGET   24.0f       // 目标输出电压 (V)
#define BOOST_L             100e-6f     // 电感 (H)
#define BOOST_C             100e-6f     // 电容 (F)
#define BOOST_RL            20.0f       // 负载电阻 (Ω)
#define BOOST_FREQ          100000.0f   // 开关频率 (Hz)

/* 控制参数 */
#define CONTROL_FREQ        10000.0f    // 控制频率 (Hz)
#define CONTROL_TS          (1.0f / CONTROL_FREQ) // 控制周期 (s)
#define I_LIMIT             5.0f        // 电流限制 (A)

/* Buck变换器状态 */
typedef struct {
    cal_real_t v_in;        // 输入电压 (V)
    cal_real_t v_out;       // 输出电压 (V)
    cal_real_t i_l;         // 电感电流 (A)
    cal_real_t i_load;      // 负载电流 (A)
    cal_real_t duty;        // 占空比
    cal_real_t r_load;      // 负载电阻 (Ω)
} buck_state_t;

/* Boost变换器状态 */
typedef struct {
    cal_real_t v_in;        // 输入电压 (V)
    cal_real_t v_out;       // 输出电压 (V)
    cal_real_t i_l;         // 电感电流 (A)
    cal_real_t i_load;      // 负载电流 (A)
    cal_real_t duty;        // 占空比
    cal_real_t r_load;      // 负载电阻 (Ω)
} boost_state_t;

/* 更新Buck变换器状态（简化模型） */
void update_buck_model(buck_state_t* buck, cal_real_t dt)
{
    /* 电感电流变化率 */
    cal_real_t di_l;
    if (buck->duty > 0.0f) {
        /* 开关导通：di/dt = (Vin - Vout) / L */
        di_l = (buck->v_in * buck->duty - buck->v_out) / BUCK_L;
    } else {
        /* 开关关断：di/dt = -Vout / L */
        di_l = -buck->v_out / BUCK_L;
    }
    
    buck->i_l += di_l * dt;
    
    /* 限制电感电流为非负 */
    if (buck->i_l < 0.0f) {
        buck->i_l = 0.0f;
    }
    
    /* 负载电流 */
    buck->i_load = buck->v_out / buck->r_load;
    
    /* 输出电压变化率：dv/dt = (Il - Iload) / C */
    cal_real_t dv_out = (buck->i_l - buck->i_load) / BUCK_C;
    buck->v_out += dv_out * dt;
    
    /* 限制输出电压 */
    if (buck->v_out < 0.0f) {
        buck->v_out = 0.0f;
    }
    if (buck->v_out > buck->v_in) {
        buck->v_out = buck->v_in;
    }
}

/* 更新Boost变换器状态（简化模型） */
void update_boost_model(boost_state_t* boost, cal_real_t dt)
{
    /* 电感电流变化率 */
    cal_real_t di_l;
    if (boost->duty > 0.0f) {
        /* 开关导通：di/dt = Vin / L */
        di_l = boost->v_in / BOOST_L * boost->duty;
    } else {
        /* 开关关断：di/dt = (Vin - Vout) / L */
        di_l = (boost->v_in - boost->v_out) / BOOST_L;
    }
    
    boost->i_l += di_l * dt;
    
    /* 限制电感电流为非负 */
    if (boost->i_l < 0.0f) {
        boost->i_l = 0.0f;
    }
    
    /* 负载电流 */
    boost->i_load = boost->v_out / boost->r_load;
    
    /* 输出电压变化率：dv/dt = (Il*(1-D) - Iload) / C */
    cal_real_t dv_out = (boost->i_l * (1.0f - boost->duty) - boost->i_load) / BOOST_C;
    boost->v_out += dv_out * dt;
    
    /* 限制输出电压 */
    if (boost->v_out < boost->v_in) {
        boost->v_out = boost->v_in;
    }
}

int main(void)
{
    printf("========================================\n");
    printf("  完整电源控制系统示例\n");
    printf("========================================\n\n");
    
    /* ========================================
     * 第一部分：Buck变换器电压模式控制
     * ======================================== */
    
    printf("========================================\n");
    printf("  第一部分：Buck变换器控制\n");
    printf("========================================\n\n");
    
    printf("Buck变换器参数:\n");
    printf("  输入电压: %.1f V\n", BUCK_VIN);
    printf("  目标输出电压: %.1f V\n", BUCK_VOUT_TARGET);
    printf("  电感: %.1f μH\n", BUCK_L * 1e6f);
    printf("  电容: %.1f μF\n", BUCK_C * 1e6f);
    printf("  开关频率: %.0f kHz\n", BUCK_FREQ / 1000.0f);
    printf("  控制频率: %.0f kHz\n\n", CONTROL_FREQ / 1000.0f);
    
    /* 初始化Buck控制器 */
    cal_pid_config_t buck_pid_config = {
        .kp = 0.5f,
        .ki = 100.0f,
        .kd = 0.0f,
        .integral_max = 1.0f,
        .integral_min = 0.0f,
        .output_max = 0.9f,
        .output_min = 0.0f
    };
    
    cal_buck_voltage_mode_config_t buck_config = {
        .voltage_pid_config = buck_pid_config,
        .duty_min = 0.0f,
        .duty_max = 0.9f,
        .feedforward_gain = 0.5f,  // Vout/Vin的理想占空比
        .enable_feedforward = 1
    };
    
    cal_buck_voltage_mode_t buck_ctrl;
    if (cal_buck_voltage_mode_init(&buck_ctrl, &buck_config) != CAL_OK) {
        printf("Buck控制器初始化失败!\n");
        return -1;
    }
    
    /* 初始化软启动 */
    cal_soft_start_config_t soft_start_config = {
        .startup_time = 0.5f,       // 500ms启动时间
        .sample_time = CONTROL_TS
    };
    
    cal_soft_start_t soft_start;
    if (cal_soft_start_init(&soft_start, &soft_start_config) != CAL_OK) {
        printf("软启动初始化失败!\n");
        return -1;
    }
    
    /* 初始化过流保护 */
    cal_overcurrent_protection_config_t ocp_config = {
        .i_threshold = I_LIMIT,
        .i_warning = I_LIMIT * 0.8f,
        .delay_time = 0.01f,        // 10ms延时
        .sample_time = CONTROL_TS,
        .enable_instant = 1,
        .enable_delay = 1
    };
    
    cal_overcurrent_protection_t ocp;
    if (cal_overcurrent_protection_init(&ocp, &ocp_config) != CAL_OK) {
        printf("过流保护初始化失败!\n");
        return -1;
    }
    
    /* 初始化电压滤波器 */
    cal_first_order_lpf_config_t lpf_config = {
        .cutoff_freq = 1000.0f,     // 1kHz截止频率
        .sample_freq = CONTROL_FREQ
    };
    
    cal_first_order_lpf_t v_filter;
    if (cal_first_order_lpf_init(&v_filter, &lpf_config) != CAL_OK) {
        printf("滤波器初始化失败!\n");
        return -1;
    }
    
    /* 初始化Buck变换器状态 */
    buck_state_t buck = {
        .v_in = BUCK_VIN,
        .v_out = 0.0f,
        .i_l = 0.0f,
        .i_load = 0.0f,
        .duty = 0.0f,
        .r_load = BUCK_RL
    };
    
    /* 开始软启动 */
    cal_soft_start_begin(&soft_start, BUCK_VOUT_TARGET);
    
    printf("阶段1: 软启动 (0-0.5s)\n");
    printf("时间(s)\t电压参考(V)\t输出电压(V)\t电感电流(A)\t占空比\t状态\n");
    printf("-----------------------------------------------------------------------\n");
    
    cal_real_t time = 0.0f;
    cal_real_t v_ref, v_filtered;
    int step = 0;
    
    /* 软启动阶段 */
    while (!cal_soft_start_is_completed(&soft_start) && step < 10000) {
        /* 软启动生成电压参考 */
        cal_soft_start_execute(&soft_start, &v_ref);
        
        /* 电压滤波 */
        cal_first_order_lpf_execute(&v_filter, buck.v_out, &v_filtered);
        
        /* Buck控制器 */
        cal_buck_voltage_mode_execute(&buck_ctrl, v_ref, v_filtered, 
                                     buck.v_in, &buck.duty);
        
        /* 过流保护 */
        cal_error_t err = cal_overcurrent_protection_execute(&ocp, buck.i_l);
        if (err != CAL_OK) {
            printf("\n过流保护触发! 电流: %.2f A\n", buck.i_l);
            buck.duty = 0.0f;
        }
        
        /* 更新Buck模型 */
        update_buck_model(&buck, CONTROL_TS);
        
        /* 每50ms打印一次 */
        if (step % 500 == 0) {
            const char* state = cal_soft_start_is_completed(&soft_start) ? 
                               "完成" : "启动中";
            printf("%.3f\t%.2f\t\t%.2f\t\t%.2f\t\t%.3f\t%s\n",
                   time, v_ref, buck.v_out, buck.i_l, buck.duty, state);
        }
        
        time += CONTROL_TS;
        step++;
    }
    
    printf("\n软启动完成! 输出电压: %.2f V\n\n", buck.v_out);
    
    /* 阶段2: 负载突变测试 */
    printf("阶段2: 负载突变测试 (0.5-2.0s)\n");
    printf("时间(s)\t负载(Ω)\t输出电压(V)\t电感电流(A)\t负载电流(A)\n");
    printf("-----------------------------------------------------------------------\n");
    
    for (int i = 0; i < 15000; i++) {
        /* 负载变化 */
        if (time < 1.0f) {
            buck.r_load = BUCK_RL;          // 10Ω (轻载)
        } else if (time < 1.5f) {
            buck.r_load = BUCK_RL / 2.0f;   // 5Ω (重载)
        } else {
            buck.r_load = BUCK_RL;          // 10Ω (轻载)
        }
        
        /* 电压滤波 */
        cal_first_order_lpf_execute(&v_filter, buck.v_out, &v_filtered);
        
        /* Buck控制器 */
        cal_buck_voltage_mode_execute(&buck_ctrl, BUCK_VOUT_TARGET, v_filtered,
                                     buck.v_in, &buck.duty);
        
        /* 过流保护 */
        cal_error_t err = cal_overcurrent_protection_execute(&ocp, buck.i_l);
        if (err != CAL_OK) {
            printf("\n过流保护触发! 电流: %.2f A\n", buck.i_l);
            buck.duty = 0.0f;
        }
        
        /* 更新Buck模型 */
        update_buck_model(&buck, CONTROL_TS);
        
        /* 每50ms打印一次 */
        if (i % 500 == 0) {
            printf("%.3f\t%.1f\t\t%.2f\t\t%.2f\t\t%.2f\n",
                   time, buck.r_load, buck.v_out, buck.i_l, buck.i_load);
        }
        
        time += CONTROL_TS;
        step++;
    }
    
    printf("\nBuck变换器测试完成!\n\n");
    
    /* ========================================
     * 第二部分：Boost变换器电流模式控制
     * ======================================== */
    
    printf("========================================\n");
    printf("  第二部分：Boost变换器控制\n");
    printf("========================================\n\n");
    
    printf("Boost变换器参数:\n");
    printf("  输入电压: %.1f V\n", BOOST_VIN);
    printf("  目标输出电压: %.1f V\n", BOOST_VOUT_TARGET);
    printf("  电感: %.1f μH\n", BOOST_L * 1e6f);
    printf("  电容: %.1f μF\n", BOOST_C * 1e6f);
    printf("  开关频率: %.0f kHz\n\n", BOOST_FREQ / 1000.0f);
    
    /* 初始化Boost控制器 */
    cal_pid_config_t boost_voltage_pid_config = {
        .kp = 0.2f,
        .ki = 50.0f,
        .kd = 0.0f,
        .integral_max = I_LIMIT,
        .integral_min = 0.0f,
        .output_max = I_LIMIT,
        .output_min = 0.0f
    };
    
    cal_pid_config_t boost_current_pid_config = {
        .kp = 0.1f,
        .ki = 500.0f,
        .kd = 0.0f,
        .integral_max = 0.9f,
        .integral_min = 0.0f,
        .output_max = 0.9f,
        .output_min = 0.0f
    };
    
    cal_boost_current_mode_config_t boost_config = {
        .voltage_pid_config = boost_voltage_pid_config,
        .current_pid_config = boost_current_pid_config,
        .duty_min = 0.0f,
        .duty_max = 0.9f,
        .current_limit = I_LIMIT
    };
    
    cal_boost_current_mode_t boost_ctrl;
    if (cal_boost_current_mode_init(&boost_ctrl, &boost_config) != CAL_OK) {
        printf("Boost控制器初始化失败!\n");
        return -1;
    }
    
    /* 重置软启动和保护 */
    cal_soft_start_reset(&soft_start);
    cal_overcurrent_protection_reset(&ocp);
    cal_overcurrent_protection_clear_count(&ocp);
    cal_first_order_lpf_reset(&v_filter);
    
    /* 初始化Boost变换器状态 */
    boost_state_t boost = {
        .v_in = BOOST_VIN,
        .v_out = BOOST_VIN,  // 初始输出等于输入
        .i_l = 0.0f,
        .i_load = 0.0f,
        .duty = 0.0f,
        .r_load = BOOST_RL
    };
    
    /* 开始软启动 */
    cal_soft_start_begin(&soft_start, BOOST_VOUT_TARGET);
    
    printf("阶段1: 软启动 (2.0-2.5s)\n");
    printf("时间(s)\t电压参考(V)\t输出电压(V)\t电感电流(A)\t占空比\t状态\n");
    printf("-----------------------------------------------------------------------\n");
    
    /* 软启动阶段 */
    while (!cal_soft_start_is_completed(&soft_start) && step < 15000) {
        /* 软启动生成电压参考 */
        cal_soft_start_execute(&soft_start, &v_ref);
        
        /* 电压滤波 */
        cal_first_order_lpf_execute(&v_filter, boost.v_out, &v_filtered);
        
        /* Boost控制器 */
        cal_boost_current_mode_execute(&boost_ctrl, v_ref, v_filtered,
                                      boost.i_l, &boost.duty);
        
        /* 过流保护 */
        cal_error_t err = cal_overcurrent_protection_execute(&ocp, boost.i_l);
        if (err != CAL_OK) {
            printf("\n过流保护触发! 电流: %.2f A\n", boost.i_l);
            boost.duty = 0.0f;
        }
        
        /* 更新Boost模型 */
        update_boost_model(&boost, CONTROL_TS);
        
        /* 每50ms打印一次 */
        if ((step - 10000) % 500 == 0) {
            const char* state = cal_soft_start_is_completed(&soft_start) ? 
                               "完成" : "启动中";
            printf("%.3f\t%.2f\t\t%.2f\t\t%.2f\t\t%.3f\t%s\n",
                   time, v_ref, boost.v_out, boost.i_l, boost.duty, state);
        }
        
        time += CONTROL_TS;
        step++;
    }
    
    printf("\n软启动完成! 输出电压: %.2f V\n\n", boost.v_out);
    
    /* 阶段2: 输入电压变化测试 */
    printf("阶段2: 输入电压变化测试 (2.5-4.0s)\n");
    printf("时间(s)\t输入电压(V)\t输出电压(V)\t电感电流(A)\t占空比\n");
    printf("-----------------------------------------------------------------------\n");
    
    for (int i = 0; i < 15000; i++) {
        /* 输入电压变化 */
        if (time < 3.0f) {
            boost.v_in = BOOST_VIN;         // 12V
        } else if (time < 3.5f) {
            boost.v_in = BOOST_VIN * 0.8f;  // 9.6V (输入电压下降)
        } else {
            boost.v_in = BOOST_VIN * 1.2f;  // 14.4V (输入电压上升)
        }
        
        /* 电压滤波 */
        cal_first_order_lpf_execute(&v_filter, boost.v_out, &v_filtered);
        
        /* Boost控制器 */
        cal_boost_current_mode_execute(&boost_ctrl, BOOST_VOUT_TARGET, v_filtered,
                                      boost.i_l, &boost.duty);
        
        /* 过流保护 */
        cal_error_t err = cal_overcurrent_protection_execute(&ocp, boost.i_l);
        if (err != CAL_OK) {
            printf("\n过流保护触发! 电流: %.2f A\n", boost.i_l);
            boost.duty = 0.0f;
        }
        
        /* 更新Boost模型 */
        update_boost_model(&boost, CONTROL_TS);
        
        /* 每50ms打印一次 */
        if (i % 500 == 0) {
            printf("%.3f\t%.2f\t\t%.2f\t\t%.2f\t\t%.3f\n",
                   time, boost.v_in, boost.v_out, boost.i_l, boost.duty);
        }
        
        time += CONTROL_TS;
        step++;
    }
    
    printf("\nBoost变换器测试完成!\n\n");
    
    /* ========== 总结 ========== */
    printf("========================================\n");
    printf("  电源控制系统示例完成!\n");
    printf("========================================\n\n");
    
    printf("本示例演示了:\n");
    printf("  ✓ Buck变换器电压模式控制 (24V → 12V)\n");
    printf("  ✓ Boost变换器电流模式控制 (12V → 24V)\n");
    printf("  ✓ 软启动功能（500ms平滑启动）\n");
    printf("  ✓ 过流保护（5A限制）\n");
    printf("  ✓ 电压前馈补偿\n");
    printf("  ✓ 负载突变响应（10Ω ↔ 5Ω）\n");
    printf("  ✓ 输入电压变化响应（±20%%）\n");
    printf("  ✓ 一阶低通滤波器\n\n");
    
    printf("总仿真时间: %.2f 秒\n", time);
    printf("总控制周期数: %d\n", step);
    printf("过流保护触发次数: %u\n", cal_overcurrent_protection_get_trigger_count(&ocp));
    
    return 0;
}
