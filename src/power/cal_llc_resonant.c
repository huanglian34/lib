/**
 * @file cal_llc_resonant.c
 * @brief LLC谐振变换器控制算法实现
 */

#ifdef _MSC_VER
#pragma execution_character_set("utf-8")
#endif

#include "cal_llc_resonant.h"
#include "cal_math.h"
#include <math.h>
#include <string.h>

/* ========== 谐振参数计算函数实现 ========== */

cal_error_t cal_llc_calculate_resonant_freq(
    cal_real_t Lr,
    cal_real_t Cr,
    cal_real_t* fr
)
{
    // 参数验证
    if (fr == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (Lr <= 0.0 || Cr <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 计算谐振频率：fr = 1 / (2π√(Lr·Cr))
    cal_real_t sqrt_LrCr = (cal_real_t)sqrt(Lr * Cr);
    *fr = (cal_real_t)(1.0 / (CAL_2PI * sqrt_LrCr));
    
    return CAL_OK;
}

cal_error_t cal_llc_calculate_quality_factor(
    cal_real_t Lr,
    cal_real_t Cr,
    cal_real_t R_ac,
    cal_real_t* Q
)
{
    // 参数验证
    if (Q == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (Lr <= 0.0 || Cr <= 0.0 || R_ac <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 计算品质因数：Q = √(Lr/Cr) / R_ac
    cal_real_t sqrt_Lr_Cr = (cal_real_t)sqrt(Lr / Cr);
    *Q = sqrt_Lr_Cr / R_ac;
    
    return CAL_OK;
}

cal_error_t cal_llc_calculate_inductance_ratio(
    cal_real_t Lm,
    cal_real_t Lr,
    cal_real_t* k
)
{
    // 参数验证
    if (k == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (Lm <= 0.0 || Lr <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 计算电感比：k = Lm / Lr
    *k = Lm / Lr;
    
    return CAL_OK;
}

cal_error_t cal_llc_calculate_voltage_gain(
    const cal_llc_resonant_params_t* params,
    cal_real_t fs,
    cal_real_t* gain
)
{
    // 参数验证
    if (params == NULL || gain == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (fs <= 0.0 || params->fr <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 归一化频率：fn = fs / fr
    cal_real_t fn = fs / params->fr;
    
    // 简化的电压增益计算（基于FHA - First Harmonic Approximation）
    // 这是一个近似模型，实际增益曲线更复杂
    // 
    // 在谐振频率附近的简化公式：
    // 当 fn ≈ 1 时，增益接近最大值
    // 当 fn > 1 时，增益下降（感性区域）
    // 当 fn < 1 时，增益也会下降（容性区域，但通常避免工作在此区域）
    
    cal_real_t k = params->k;  // 电感比 Lm/Lr
    cal_real_t Q = params->Q;  // 品质因数
    
    // 简化增益公式（在谐振频率附近）
    // gain ≈ k / (k - 1 + k/(Q²·(fn - 1/fn)²))
    // 
    // 为了数值稳定性，使用更简单的近似：
    // 当 fn = 1 时，gain ≈ k / (k - 1)
    // 当 fn != 1 时，增益随频率偏离而下降
    
    if (fn < 0.5 || fn > 2.0) {
        // 频率偏离过大，增益很小
        *gain = (cal_real_t)0.1;
        return CAL_OK;
    }
    
    // 计算频率偏差
    cal_real_t fn_deviation = fn - (cal_real_t)1.0;
    
    // 基础增益（在谐振频率时）
    cal_real_t gain_base = k / (k - (cal_real_t)1.0 + (cal_real_t)0.01);  // 加小量避免除零
    
    // 频率偏差导致的增益衰减
    cal_real_t gain_attenuation = (cal_real_t)1.0 / ((cal_real_t)1.0 + Q * fn_deviation * fn_deviation);
    
    // 最终增益
    *gain = gain_base * gain_attenuation;
    
    // 限制增益在合理范围内
    if (*gain < (cal_real_t)0.1) {
        *gain = (cal_real_t)0.1;
    } else if (*gain > (cal_real_t)10.0) {
        *gain = (cal_real_t)10.0;
    }
    
    return CAL_OK;
}

/* ========== 电压模式控制实现 ========== */

cal_error_t cal_llc_resonant_voltage_mode_init(
    cal_llc_resonant_voltage_mode_t* controller,
    const cal_llc_resonant_voltage_mode_config_t* config
)
{
    // 参数验证
    if (controller == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 验证频率范围
    if (config->freq_min <= 0.0 || config->freq_max <= 0.0 ||
        config->freq_min > config->freq_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证死区时间
    if (config->dead_time < 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证谐振参数
    if (config->params.Lr <= 0.0 || config->params.Cr <= 0.0 ||
        config->params.Lm <= 0.0 || config->params.n <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 初始化电压环PID控制器
    cal_error_t err = cal_pid_init(&controller->voltage_pid, &config->voltage_pid_config);
    if (err != CAL_OK) {
        return err;
    }
    
    // 复制谐振参数
    controller->params = config->params;
    
    // 如果谐振频率未设置，自动计算
    if (controller->params.fr <= 0.0) {
        err = cal_llc_calculate_resonant_freq(
            controller->params.Lr,
            controller->params.Cr,
            &controller->params.fr
        );
        if (err != CAL_OK) {
            return err;
        }
    }
    
    // 如果电感比未设置，自动计算
    if (controller->params.k <= 0.0) {
        err = cal_llc_calculate_inductance_ratio(
            controller->params.Lm,
            controller->params.Lr,
            &controller->params.k
        );
        if (err != CAL_OK) {
            return err;
        }
    }
    
    // 初始化控制器参数
    controller->v_ref = 0.0;
    controller->v_in = 0.0;
    controller->v_out = 0.0;
    controller->switching_freq = controller->params.fr;  // 初始化为谐振频率
    controller->freq_min = config->freq_min;
    controller->freq_max = config->freq_max;
    controller->dead_time = config->dead_time;
    controller->duty_cycle = (cal_real_t)0.5;  // LLC固定50%占空比
    controller->enable_zvs = config->enable_zvs;
    controller->enable_freq_tracking = config->enable_freq_tracking;
    
    return CAL_OK;
}

cal_error_t cal_llc_resonant_voltage_mode_execute(
    cal_llc_resonant_voltage_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t v_in,
    cal_llc_resonant_pwm_t* pwm
)
{
    // 参数验证
    if (controller == NULL || pwm == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 验证输入电压为正
    if (v_in <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证参考电压为非负
    if (v_ref < 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 更新控制器状态
    controller->v_ref = v_ref;
    controller->v_out = v_out;
    controller->v_in = v_in;
    
    // PID控制器计算频率调整量
    // PID输出直接作为开关频率
    cal_real_t switching_freq;
    cal_error_t err = cal_pid_execute(&controller->voltage_pid, v_ref, v_out, &switching_freq);
    if (err != CAL_OK) {
        return err;
    }
    
    // 谐振频率跟踪优化
    if (controller->enable_freq_tracking) {
        // 根据输入输出电压比，调整工作频率接近谐振频率
        // 这可以提高效率，实现软开关
        
        // 计算期望的电压增益
        cal_real_t desired_gain = (v_ref * controller->params.n) / v_in;
        
        // 如果增益接近1，优先工作在谐振频率附近
        if (desired_gain > (cal_real_t)0.8 && desired_gain < (cal_real_t)1.2) {
            // 将频率拉向谐振频率
            cal_real_t freq_error = switching_freq - controller->params.fr;
            switching_freq = switching_freq - (cal_real_t)0.1 * freq_error;
        }
    }
    
    // 频率限幅
    switching_freq = cal_saturate(switching_freq, controller->freq_min, controller->freq_max);
    
    // ZVS优化：确保工作在感性区域（频率略高于谐振频率）
    if (controller->enable_zvs) {
        // 为了实现ZVS，开关频率应该略高于谐振频率
        cal_real_t zvs_min_freq = controller->params.fr * (cal_real_t)1.05;  // 谐振频率的105%
        if (switching_freq < zvs_min_freq && switching_freq < controller->freq_max) {
            switching_freq = cal_saturate(zvs_min_freq, controller->freq_min, controller->freq_max);
        }
    }
    
    // 更新开关频率
    controller->switching_freq = switching_freq;
    
    // 生成PWM信号
    err = cal_llc_resonant_generate_pwm(
        switching_freq,
        controller->dead_time,
        pwm
    );
    
    return err;
}

cal_error_t cal_llc_resonant_voltage_mode_reset(cal_llc_resonant_voltage_mode_t* controller)
{
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 重置PID控制器
    cal_error_t err = cal_pid_reset(&controller->voltage_pid);
    if (err != CAL_OK) {
        return err;
    }
    
    // 重置状态变量
    controller->v_out = 0.0;
    controller->switching_freq = controller->params.fr;  // 重置为谐振频率
    
    return CAL_OK;
}

cal_error_t cal_llc_resonant_voltage_mode_set_vref(
    cal_llc_resonant_voltage_mode_t* controller,
    cal_real_t v_ref
)
{
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (v_ref < 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    controller->v_ref = v_ref;
    
    return CAL_OK;
}

cal_error_t cal_llc_resonant_voltage_mode_set_freq_range(
    cal_llc_resonant_voltage_mode_t* controller,
    cal_real_t freq_min,
    cal_real_t freq_max
)
{
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (freq_min <= 0.0 || freq_max <= 0.0 || freq_min > freq_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    controller->freq_min = freq_min;
    controller->freq_max = freq_max;
    
    return CAL_OK;
}

/* ========== PWM生成辅助函数实现 ========== */

cal_error_t cal_llc_resonant_generate_pwm(
    cal_real_t switching_freq,
    cal_real_t dead_time,
    cal_llc_resonant_pwm_t* pwm
)
{
    // 参数验证
    if (pwm == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 验证开关频率
    if (switching_freq <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证死区时间
    if (dead_time < 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 计算开关周期
    cal_real_t period = (cal_real_t)(1.0 / switching_freq);
    
    // 确保死区时间不超过半个周期
    if (dead_time > period * (cal_real_t)0.5) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // LLC谐振变换器使用固定50%占空比
    pwm->duty_cycle = (cal_real_t)0.5;
    pwm->switching_freq = switching_freq;
    pwm->dead_time = dead_time;
    
    return CAL_OK;
}
