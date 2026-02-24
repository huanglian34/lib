/**
 * @file cal_boost.c
 * @brief Boost变换器控制算法实现
 */

#ifdef _MSC_VER
#pragma execution_character_set("utf-8")
#endif

#include "cal_boost.h"
#include "cal_math.h"
#include <string.h>

/* ========== 电压模式控制实现 ========== */

cal_error_t cal_boost_voltage_mode_init(
    cal_boost_voltage_mode_t* controller,
    const cal_boost_voltage_mode_config_t* config
)
{
    // 参数验证
    if (controller == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 验证占空比范围
    if (config->duty_min < 0.0 || config->duty_min > 1.0 ||
        config->duty_max < 0.0 || config->duty_max > 1.0 ||
        config->duty_min > config->duty_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Boost变换器占空比应该小于1（通常限制在0.9以下）
    if (config->duty_max >= 1.0) {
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
    controller->duty_cycle = 0.0;
    controller->duty_min = config->duty_min;
    controller->duty_max = config->duty_max;
    controller->feedforward_gain = config->feedforward_gain;
    controller->enable_feedforward = config->enable_feedforward;
    
    return CAL_OK;
}

cal_error_t cal_boost_voltage_mode_execute(
    cal_boost_voltage_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t v_in,
    cal_real_t* duty_cycle
)
{
    // 参数验证
    if (controller == NULL || duty_cycle == NULL) {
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
    
    // Boost变换器要求输出电压大于等于输入电压
    // 如果参考电压小于输入电压，这是无效的配置
    if (v_ref < v_in && v_ref > 0.0) {
        // 允许v_ref=0的情况（关闭输出）
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 更新控制器状态
    controller->v_ref = v_ref;
    controller->v_out = v_out;
    controller->v_in = v_in;
    
    // PID控制器计算控制量（PID内部会计算误差）
    cal_real_t pid_output;
    cal_error_t err = cal_pid_execute(&controller->voltage_pid, v_ref, v_out, &pid_output);
    if (err != CAL_OK) {
        return err;
    }
    
    // 计算占空比
    cal_real_t duty = pid_output;
    
    // 可选：添加电压前馈补偿
    // 理想Boost变换器：Vout = Vin / (1 - D)，因此 D = 1 - (Vin / Vout)
    // 为了避免除零，需要检查v_ref
    if (controller->enable_feedforward && v_ref > 0.0) {
        cal_real_t duty_feedforward = controller->feedforward_gain * ((cal_real_t)1.0 - (v_in / v_ref));
        // 确保前馈占空比在合理范围内
        duty_feedforward = cal_saturate(duty_feedforward, (cal_real_t)0.0, controller->duty_max);
        duty += duty_feedforward;
    }
    
    // 占空比限幅
    duty = cal_saturate(duty, controller->duty_min, controller->duty_max);
    
    // 更新输出
    controller->duty_cycle = duty;
    *duty_cycle = duty;
    
    return CAL_OK;
}

cal_error_t cal_boost_voltage_mode_reset(cal_boost_voltage_mode_t* controller)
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
    controller->duty_cycle = 0.0;
    
    return CAL_OK;
}

cal_error_t cal_boost_voltage_mode_set_vref(
    cal_boost_voltage_mode_t* controller,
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

cal_error_t cal_boost_current_mode_init(
    cal_boost_current_mode_t* controller,
    const cal_boost_current_mode_config_t* config
)
{
    // 参数验证
    if (controller == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 验证占空比范围
    if (config->duty_min < 0.0 || config->duty_min > 1.0 ||
        config->duty_max < 0.0 || config->duty_max > 1.0 ||
        config->duty_min > config->duty_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Boost变换器占空比应该小于1（通常限制在0.9以下）
    if (config->duty_max >= 1.0) {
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
    controller->i_L = 0.0;
    controller->duty_cycle = 0.0;
    controller->duty_min = config->duty_min;
    controller->duty_max = config->duty_max;
    controller->i_limit = config->i_limit;
    controller->enable_current_limit = config->enable_current_limit;
    
    return CAL_OK;
}

cal_error_t cal_boost_current_mode_execute(
    cal_boost_current_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t i_L,
    cal_real_t v_in,
    cal_real_t* duty_cycle
)
{
    // 参数验证
    if (controller == NULL || duty_cycle == NULL) {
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
    
    // Boost变换器要求输出电压大于等于输入电压
    if (v_ref < v_in && v_ref > 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 更新控制器状态
    controller->v_ref = v_ref;
    controller->v_out = v_out;
    controller->i_L = i_L;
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
    // 电流环PID控制器计算占空比
    cal_real_t duty;
    err = cal_pid_execute(&controller->current_pid, i_ref, i_L, &duty);
    if (err != CAL_OK) {
        return err;
    }
    
    // 占空比限幅
    duty = cal_saturate(duty, controller->duty_min, controller->duty_max);
    
    // 更新输出
    controller->duty_cycle = duty;
    *duty_cycle = duty;
    
    return CAL_OK;
}

cal_error_t cal_boost_current_mode_reset(cal_boost_current_mode_t* controller)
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
    controller->i_L = 0.0;
    controller->duty_cycle = 0.0;
    
    return CAL_OK;
}

cal_error_t cal_boost_current_mode_set_vref(
    cal_boost_current_mode_t* controller,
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

cal_error_t cal_boost_current_mode_set_current_limit(
    cal_boost_current_mode_t* controller,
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
