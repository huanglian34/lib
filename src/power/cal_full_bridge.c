/**
 * @file cal_full_bridge.c
 * @brief 全桥变换器控制算法实现
 */

#ifdef _MSC_VER
#pragma execution_character_set("utf-8")
#endif

#include "cal_full_bridge.h"
#include "cal_math.h"
#include <string.h>

/* ========== 电压模式控制实现 ========== */

cal_error_t cal_full_bridge_voltage_mode_init(
    cal_full_bridge_voltage_mode_t* controller,
    const cal_full_bridge_voltage_mode_config_t* config
)
{
    // 参数验证
    if (controller == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 验证相移角度范围
    if (config->phase_shift_min < 0.0 || config->phase_shift_min > CAL_PI ||
        config->phase_shift_max < 0.0 || config->phase_shift_max > CAL_PI ||
        config->phase_shift_min > config->phase_shift_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证死区时间和开关频率
    if (config->dead_time < 0.0 || config->switching_freq <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证占空比
    if (config->duty_cycle < 0.0 || config->duty_cycle > 1.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 初始化电压环PID控制器
    cal_error_t err = cal_pid_init(&controller->voltage_pid, &config->voltage_pid_config);
    if (err != CAL_OK) {
        return err;
    }
    
    // 初始化控制器参数
    controller->v_ref = 0.0;
    controller->v_in = 0.0;
    controller->v_out = 0.0;
    controller->phase_shift = 0.0;
    controller->phase_shift_min = config->phase_shift_min;
    controller->phase_shift_max = config->phase_shift_max;
    controller->dead_time = config->dead_time;
    controller->switching_freq = config->switching_freq;
    controller->duty_cycle = config->duty_cycle;
    controller->enable_zvs = config->enable_zvs;
    
    return CAL_OK;
}

cal_error_t cal_full_bridge_voltage_mode_execute(
    cal_full_bridge_voltage_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t v_in,
    cal_full_bridge_pwm_t* pwm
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
    
    // PID控制器计算相移角度
    cal_real_t phase_shift;
    cal_error_t err = cal_pid_execute(&controller->voltage_pid, v_ref, v_out, &phase_shift);
    if (err != CAL_OK) {
        return err;
    }
    
    // 相移角度限幅
    phase_shift = cal_saturate(phase_shift, controller->phase_shift_min, controller->phase_shift_max);
    
    // 更新相移角度
    controller->phase_shift = phase_shift;
    
    // 生成PWM信号
    err = cal_full_bridge_generate_pwm(
        phase_shift,
        controller->duty_cycle,
        controller->dead_time,
        controller->switching_freq,
        pwm
    );
    
    return err;
}

cal_error_t cal_full_bridge_voltage_mode_reset(cal_full_bridge_voltage_mode_t* controller)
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
    controller->phase_shift = 0.0;
    
    return CAL_OK;
}

cal_error_t cal_full_bridge_voltage_mode_set_vref(
    cal_full_bridge_voltage_mode_t* controller,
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

/* ========== 电流模式控制实现 ========== */

cal_error_t cal_full_bridge_current_mode_init(
    cal_full_bridge_current_mode_t* controller,
    const cal_full_bridge_current_mode_config_t* config
)
{
    // 参数验证
    if (controller == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 验证相移角度范围
    if (config->phase_shift_min < 0.0 || config->phase_shift_min > CAL_PI ||
        config->phase_shift_max < 0.0 || config->phase_shift_max > CAL_PI ||
        config->phase_shift_min > config->phase_shift_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证死区时间和开关频率
    if (config->dead_time < 0.0 || config->switching_freq <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证占空比
    if (config->duty_cycle < 0.0 || config->duty_cycle > 1.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证电流限制
    if (config->enable_current_limit && config->i_limit <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 初始化电压环PID控制器
    cal_error_t err = cal_pid_init(&controller->voltage_pid, &config->voltage_pid_config);
    if (err != CAL_OK) {
        return err;
    }
    
    // 初始化电流环PID控制器
    err = cal_pid_init(&controller->current_pid, &config->current_pid_config);
    if (err != CAL_OK) {
        return err;
    }
    
    // 初始化控制器参数
    controller->v_ref = 0.0;
    controller->v_in = 0.0;
    controller->v_out = 0.0;
    controller->i_ref = 0.0;
    controller->i_pri = 0.0;
    controller->phase_shift = 0.0;
    controller->phase_shift_min = config->phase_shift_min;
    controller->phase_shift_max = config->phase_shift_max;
    controller->dead_time = config->dead_time;
    controller->switching_freq = config->switching_freq;
    controller->duty_cycle = config->duty_cycle;
    controller->i_limit = config->i_limit;
    controller->enable_current_limit = config->enable_current_limit;
    controller->enable_zvs = config->enable_zvs;
    
    return CAL_OK;
}

cal_error_t cal_full_bridge_current_mode_execute(
    cal_full_bridge_current_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t i_pri,
    cal_real_t v_in,
    cal_full_bridge_pwm_t* pwm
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
    controller->i_pri = i_pri;
    controller->v_in = v_in;
    
    // 外环：电压环控制
    // 电压环PID控制器计算电流参考值
    cal_real_t i_ref;
    cal_error_t err = cal_pid_execute(&controller->voltage_pid, v_ref, v_out, &i_ref);
    if (err != CAL_OK) {
        return err;
    }
    
    // 电流限幅保护
    if (controller->enable_current_limit) {
        i_ref = cal_saturate(i_ref, 0.0, controller->i_limit);
    } else {
        // 即使不启用限流，也要确保电流参考值非负
        i_ref = cal_saturate(i_ref, 0.0, CAL_REAL_MAX);
    }
    
    controller->i_ref = i_ref;
    
    // 内环：电流环控制
    // 电流环PID控制器计算相移角度
    cal_real_t phase_shift;
    err = cal_pid_execute(&controller->current_pid, i_ref, i_pri, &phase_shift);
    if (err != CAL_OK) {
        return err;
    }
    
    // 相移角度限幅
    phase_shift = cal_saturate(phase_shift, controller->phase_shift_min, controller->phase_shift_max);
    
    // 更新相移角度
    controller->phase_shift = phase_shift;
    
    // 生成PWM信号
    err = cal_full_bridge_generate_pwm(
        phase_shift,
        controller->duty_cycle,
        controller->dead_time,
        controller->switching_freq,
        pwm
    );
    
    return err;
}

cal_error_t cal_full_bridge_current_mode_reset(cal_full_bridge_current_mode_t* controller)
{
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 重置电压环PID控制器
    cal_error_t err = cal_pid_reset(&controller->voltage_pid);
    if (err != CAL_OK) {
        return err;
    }
    
    // 重置电流环PID控制器
    err = cal_pid_reset(&controller->current_pid);
    if (err != CAL_OK) {
        return err;
    }
    
    // 重置状态变量
    controller->v_out = 0.0;
    controller->i_ref = 0.0;
    controller->i_pri = 0.0;
    controller->phase_shift = 0.0;
    
    return CAL_OK;
}

cal_error_t cal_full_bridge_current_mode_set_vref(
    cal_full_bridge_current_mode_t* controller,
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

cal_error_t cal_full_bridge_current_mode_set_current_limit(
    cal_full_bridge_current_mode_t* controller,
    cal_real_t i_limit
)
{
    if (controller == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (i_limit <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    controller->i_limit = i_limit;
    controller->enable_current_limit = 1;
    
    return CAL_OK;
}

/* ========== PWM生成辅助函数实现 ========== */

cal_error_t cal_full_bridge_generate_pwm(
    cal_real_t phase_shift,
    cal_real_t duty_cycle,
    cal_real_t dead_time,
    cal_real_t switching_freq,
    cal_full_bridge_pwm_t* pwm
)
{
    // 参数验证
    if (pwm == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 验证相移角度范围
    if (phase_shift < 0.0 || phase_shift > CAL_PI) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证占空比
    if (duty_cycle < 0.0 || duty_cycle > 1.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证死区时间和开关频率
    if (dead_time < 0.0 || switching_freq <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 计算开关周期
    cal_real_t period = (cal_real_t)(1.0 / switching_freq);
    
    // 计算死区时间占空比
    cal_real_t dead_time_duty = (cal_real_t)(dead_time / period);
    
    // 确保死区时间不超过占空比
    if (dead_time_duty > duty_cycle) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 全桥相移调制PWM生成
    // Q1和Q2为一侧桥臂（互补），Q3和Q4为另一侧桥臂（互补）
    // Q3和Q4相对于Q1和Q2有相移
    
    // Q1：上管，基本占空比减去死区时间
    pwm->q1_duty = duty_cycle - dead_time_duty;
    
    // Q2：下管，与Q1互补，考虑死区时间
    pwm->q2_duty = ((cal_real_t)1.0 - duty_cycle) - dead_time_duty;
    
    // Q3：上管，相对Q1有相移，减去死区时间
    pwm->q3_duty = duty_cycle - dead_time_duty;
    
    // Q4：下管，与Q3互补，考虑死区时间
    pwm->q4_duty = ((cal_real_t)1.0 - duty_cycle) - dead_time_duty;
    
    // 存储相移角度
    pwm->phase_shift = phase_shift;
    
    // 确保所有占空比在有效范围内
    pwm->q1_duty = cal_saturate(pwm->q1_duty, (cal_real_t)0.0, (cal_real_t)1.0);
    pwm->q2_duty = cal_saturate(pwm->q2_duty, (cal_real_t)0.0, (cal_real_t)1.0);
    pwm->q3_duty = cal_saturate(pwm->q3_duty, (cal_real_t)0.0, (cal_real_t)1.0);
    pwm->q4_duty = cal_saturate(pwm->q4_duty, (cal_real_t)0.0, (cal_real_t)1.0);
    
    return CAL_OK;
}
