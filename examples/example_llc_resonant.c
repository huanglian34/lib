/**
 * @file example_llc_resonant.c
 * @brief LLC谐振变换器控制算法使用示例
 * 
 * 本示例演示如何使用LLC谐振变换器控制算法：
 * 1. 配置谐振网络参数
 * 2. 初始化电压模式控制器
 * 3. 执行闭环控制
 * 4. 生成PWM信号
 */

#include <stdio.h>
#include <math.h>
#include "cal_llc_resonant.h"
#include "cal_pid.h"

/**
 * @brief 模拟LLC谐振变换器的输出电压
 * 
 * 简化的LLC模型，用于演示控制效果
 * 
 * @param v_in 输入电压 (V)
 * @param switching_freq 开关频率 (Hz)
 * @param resonant_freq 谐振频率 (Hz)
 * @param n 变压器匝比
 * @return 输出电压 (V)
 */
static cal_real_t simulate_llc_output(
    cal_real_t v_in,
    cal_real_t switching_freq,
    cal_real_t resonant_freq,
    cal_real_t n
)
{
    // 简化的LLC增益模型
    cal_real_t fn = switching_freq / resonant_freq;  // 归一化频率
    
    // 简化增益曲线：在谐振频率时增益最大
    cal_real_t gain;
    if (fn > 1.0) {
        // 感性区域：频率越高，增益越低
        gain = 1.0 / (1.0 + 0.5 * (fn - 1.0));
    } else {
        // 容性区域：频率越低，增益也降低
        gain = 1.0 / (1.0 + 0.8 * (1.0 - fn));
    }
    
    // 输出电压 = 输入电压 × 增益 / 匝比
    cal_real_t v_out = v_in * gain / n;
    
    return v_out;
}

int main(void)
{
    printf("=== LLC谐振变换器控制算法示例 ===\n\n");
    
    // ========== 1. 定义谐振网络参数 ==========
    printf("1. 配置谐振网络参数\n");
    
    cal_llc_resonant_params_t resonant_params = {
        .Lr = 100e-6,      // 谐振电感：100 μH
        .Cr = 100e-9,      // 谐振电容：100 nF
        .Lm = 500e-6,      // 励磁电感：500 μH
        .n = 2.0,          // 变压器匝比：2:1
        .fr = 0.0,         // 谐振频率（自动计算）
        .Q = 0.5,          // 品质因数
        .k = 0.0           // 电感比（自动计算）
    };
    
    // 计算谐振频率
    cal_error_t err = cal_llc_calculate_resonant_freq(
        resonant_params.Lr,
        resonant_params.Cr,
        &resonant_params.fr
    );
    if (err != CAL_OK) {
        printf("错误：计算谐振频率失败\n");
        return -1;
    }
    
    printf("   谐振电感 Lr = %.1f μH\n", resonant_params.Lr * 1e6);
    printf("   谐振电容 Cr = %.1f nF\n", resonant_params.Cr * 1e9);
    printf("   励磁电感 Lm = %.1f μH\n", resonant_params.Lm * 1e6);
    printf("   变压器匝比 n = %.1f\n", resonant_params.n);
    printf("   谐振频率 fr = %.1f kHz\n\n", resonant_params.fr / 1000.0);
    
    // ========== 2. 配置电压模式控制器 ==========
    printf("2. 配置电压模式控制器\n");
    
    // PID参数配置
    cal_pid_config_t pid_config = {
        .kp = 5000.0,           // 比例系数（频率调整灵敏度）
        .ki = 1000.0,           // 积分系数
        .kd = 100.0,            // 微分系数
        .integral_max = 200000.0,  // 积分限幅（对应频率范围）
        .integral_min = 50000.0,
        .output_max = 200000.0,    // 输出限幅（最大频率200kHz）
        .output_min = 50000.0      // 输出限幅（最小频率50kHz）
    };
    
    // LLC控制器配置
    cal_llc_resonant_voltage_mode_config_t llc_config = {
        .voltage_pid_config = pid_config,
        .params = resonant_params,
        .freq_min = 50000.0,       // 最小开关频率：50 kHz
        .freq_max = 200000.0,      // 最大开关频率：200 kHz
        .dead_time = 200e-9,       // 死区时间：200 ns
        .enable_zvs = 1,           // 启用零电压开关优化
        .enable_freq_tracking = 1  // 启用谐振频率跟踪
    };
    
    printf("   PID参数：Kp=%.1f, Ki=%.1f, Kd=%.1f\n",
           pid_config.kp, pid_config.ki, pid_config.kd);
    printf("   频率范围：%.1f - %.1f kHz\n",
           llc_config.freq_min / 1000.0, llc_config.freq_max / 1000.0);
    printf("   死区时间：%.0f ns\n", llc_config.dead_time * 1e9);
    printf("   ZVS优化：%s\n", llc_config.enable_zvs ? "启用" : "禁用");
    printf("   频率跟踪：%s\n\n", llc_config.enable_freq_tracking ? "启用" : "禁用");
    
    // ========== 3. 初始化控制器 ==========
    printf("3. 初始化LLC控制器\n");
    
    cal_llc_resonant_voltage_mode_t controller;
    err = cal_llc_resonant_voltage_mode_init(&controller, &llc_config);
    if (err != CAL_OK) {
        printf("错误：初始化控制器失败，错误码=%d\n", err);
        return -1;
    }
    
    printf("   控制器初始化成功\n");
    printf("   初始开关频率：%.1f kHz（谐振频率）\n\n",
           controller.switching_freq / 1000.0);
    
    // ========== 4. 执行闭环控制仿真 ==========
    printf("4. 执行闭环控制仿真\n");
    printf("   目标输出电压：24.0 V\n");
    printf("   输入电压：48.0 V\n\n");
    
    cal_real_t v_ref = 24.0;      // 目标输出电压：24V
    cal_real_t v_in = 48.0;       // 输入电压：48V
    cal_real_t v_out = 0.0;       // 初始输出电压：0V
    
    printf("时间(ms)  输出电压(V)  开关频率(kHz)  误差(V)\n");
    printf("-----------------------------------------------\n");
    
    // 仿真100个控制周期
    for (int i = 0; i < 100; i++) {
        cal_real_t time_ms = i * 0.1;  // 每0.1ms一个控制周期
        
        // 执行控制算法
        cal_llc_resonant_pwm_t pwm;
        err = cal_llc_resonant_voltage_mode_execute(
            &controller,
            v_ref,
            v_out,
            v_in,
            &pwm
        );
        
        if (err != CAL_OK) {
            printf("错误：执行控制失败，错误码=%d\n", err);
            return -1;
        }
        
        // 模拟LLC输出电压（简化模型）
        v_out = simulate_llc_output(
            v_in,
            pwm.switching_freq,
            controller.params.fr,
            controller.params.n
        );
        
        // 添加一些噪声和延迟效果
        v_out = v_out * 0.9 + v_out * 0.1;  // 简单的低通滤波
        
        // 每10个周期打印一次
        if (i % 10 == 0) {
            cal_real_t error = v_ref - v_out;
            printf("%7.1f   %11.2f   %14.1f   %8.2f\n",
                   time_ms, v_out, pwm.switching_freq / 1000.0, error);
        }
    }
    
    printf("\n");
    
    // ========== 5. 测试负载变化响应 ==========
    printf("5. 测试负载变化响应\n");
    printf("   在t=15ms时，输出电压突降至20V（模拟负载增加）\n\n");
    
    printf("时间(ms)  输出电压(V)  开关频率(kHz)  误差(V)\n");
    printf("-----------------------------------------------\n");
    
    // 继续仿真，模拟负载变化
    for (int i = 100; i < 200; i++) {
        cal_real_t time_ms = i * 0.1;
        
        // 在t=15ms时模拟负载突变
        if (i == 150) {
            v_out = 20.0;  // 输出电压突降
            printf("   >>> 负载突变！输出电压降至20V <<<\n");
        }
        
        // 执行控制算法
        cal_llc_resonant_pwm_t pwm;
        err = cal_llc_resonant_voltage_mode_execute(
            &controller,
            v_ref,
            v_out,
            v_in,
            &pwm
        );
        
        if (err != CAL_OK) {
            printf("错误：执行控制失败，错误码=%d\n", err);
            return -1;
        }
        
        // 模拟LLC输出电压
        cal_real_t v_out_new = simulate_llc_output(
            v_in,
            pwm.switching_freq,
            controller.params.fr,
            controller.params.n
        );
        
        // 一阶低通滤波模拟系统响应
        v_out = v_out * 0.8 + v_out_new * 0.2;
        
        // 每10个周期打印一次
        if (i % 10 == 0) {
            cal_real_t error = v_ref - v_out;
            printf("%7.1f   %11.2f   %14.1f   %8.2f\n",
                   time_ms, v_out, pwm.switching_freq / 1000.0, error);
        }
    }
    
    printf("\n");
    
    // ========== 6. 显示最终状态 ==========
    printf("6. 最终控制状态\n");
    printf("   输出电压：%.2f V\n", v_out);
    printf("   开关频率：%.1f kHz\n", controller.switching_freq / 1000.0);
    printf("   谐振频率：%.1f kHz\n", controller.params.fr / 1000.0);
    printf("   频率偏差：%.1f%%\n",
           (controller.switching_freq - controller.params.fr) / controller.params.fr * 100.0);
    
    // 判断是否工作在ZVS区域
    if (controller.switching_freq > controller.params.fr) {
        printf("   工作模式：感性区域（ZVS）\n");
    } else {
        printf("   工作模式：容性区域（ZCS）\n");
    }
    
    printf("\n=== 示例完成 ===\n");
    
    return 0;
}
