/**
 * @file cal_repetitive_control.c
 * @brief 重复控制算法实现 - Repetitive Control Implementation
 */

#include "cal_repetitive_control.h"
#include "cal_math.h"
#include <string.h>

/**
 * @brief 初始化重复控制器
 */
cal_error_t cal_repetitive_control_init(
    cal_repetitive_control_t* rc,
    const cal_repetitive_control_config_t* config,
    cal_real_t* buffer
) {
    // 参数验证
    if (rc == NULL || config == NULL || buffer == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->period_samples == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->learning_gain <= 0.0 || config->learning_gain >= 1.0) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    if (config->q_filter <= 0.0 || config->q_filter > 1.0) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    if (config->output_limit <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 复制配置
    rc->config = *config;
    
    // 初始化延迟缓冲区
    rc->delay_buffer = buffer;
    rc->buffer_index = 0;
    
    // 清零缓冲区
    for (uint32_t i = 0; i < config->period_samples; i++) {
        rc->delay_buffer[i] = 0.0;
    }
    
    // 初始化状态
    rc->prev_error = 0.0;
    rc->prev_output = 0.0;
    
    return CAL_OK;
}

/**
 * @brief 执行重复控制器
 */
cal_error_t cal_repetitive_control_execute(
    cal_repetitive_control_t* rc,
    cal_real_t error,
    cal_real_t* output
) {
    // 参数验证
    if (rc == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (rc->delay_buffer == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 获取N个采样周期前的输出 u(k-N)
    cal_real_t delayed_output = rc->delay_buffer[rc->buffer_index];
    
    // 计算重复控制器输出（未滤波）
    // u_raw(k) = kr * u(k-N) + kc * e(k)
    cal_real_t u_raw = rc->config.learning_gain * delayed_output + 
                       rc->config.compensation_gain * error;
    
    // 应用Q滤波器（一阶低通滤波器）
    // Q(z) = q / (1 - (1-q)z^-1)
    // 离散形式：u(k) = q * u_raw(k) + (1-q) * u(k-1)
    cal_real_t u_filtered = rc->config.q_filter * u_raw + 
                            ((cal_real_t)1.0 - rc->config.q_filter) * rc->prev_output;
    
    // 输出限幅
    cal_real_t u_limited = cal_saturate(u_filtered, 
                                        -rc->config.output_limit, 
                                        rc->config.output_limit);
    
    // 更新延迟缓冲区
    rc->delay_buffer[rc->buffer_index] = u_limited;
    
    // 更新缓冲区索引（循环）
    rc->buffer_index++;
    if (rc->buffer_index >= rc->config.period_samples) {
        rc->buffer_index = 0;
    }
    
    // 更新状态
    rc->prev_error = error;
    rc->prev_output = u_limited;
    
    // 输出补偿值
    *output = u_limited;
    
    return CAL_OK;
}

/**
 * @brief 重置重复控制器
 */
cal_error_t cal_repetitive_control_reset(cal_repetitive_control_t* rc) {
    // 参数验证
    if (rc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (rc->delay_buffer == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 清零延迟缓冲区
    for (uint32_t i = 0; i < rc->config.period_samples; i++) {
        rc->delay_buffer[i] = 0.0;
    }
    
    // 重置索引和状态
    rc->buffer_index = 0;
    rc->prev_error = 0.0;
    rc->prev_output = 0.0;
    
    return CAL_OK;
}

/**
 * @brief 设置学习增益
 */
cal_error_t cal_repetitive_control_set_learning_gain(
    cal_repetitive_control_t* rc,
    cal_real_t learning_gain
) {
    // 参数验证
    if (rc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (learning_gain <= 0.0 || learning_gain >= 1.0) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // 设置学习增益
    rc->config.learning_gain = learning_gain;
    
    return CAL_OK;
}

/**
 * @brief 设置补偿增益
 */
cal_error_t cal_repetitive_control_set_compensation_gain(
    cal_repetitive_control_t* rc,
    cal_real_t compensation_gain
) {
    // 参数验证
    if (rc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 设置补偿增益
    rc->config.compensation_gain = compensation_gain;
    
    return CAL_OK;
}
