/**
 * @file cal_hfi.c
 * @brief 高频注入法实现
 */

#include "cal_hfi.h"
#include "cal_math.h"
#include <string.h>
#include <math.h>

cal_error_t cal_hfi_init(cal_hfi_t* hfi, const cal_hfi_config_t* config) {
    if (hfi == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->injection_freq <= 0.0f || config->injection_voltage <= 0.0f) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->lpf_cutoff <= 0.0f || config->sample_time <= 0.0f) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    memcpy(&hfi->config, config, sizeof(cal_hfi_config_t));
    
    hfi->injection_angle = 0.0f;
    hfi->estimated_angle = 0.0f;
    hfi->estimated_speed = 0.0f;
    hfi->prev_angle = 0.0f;
    hfi->error_filtered = 0.0f;
    
    // 计算一阶低通滤波器系数
    cal_real_t rc = (cal_real_t)(1.0 / (CAL_2PI * config->lpf_cutoff));
    hfi->lpf_alpha = config->sample_time / (rc + config->sample_time);
    
    return CAL_OK;
}

cal_error_t cal_hfi_execute(cal_hfi_t* hfi, 
                            cal_real_t id_measured, 
                            cal_real_t iq_measured,
                            cal_real_t* angle, 
                            cal_real_t* speed,
                            cal_real_t* vd_injection,
                            cal_real_t* vq_injection) {
    if (hfi == NULL || angle == NULL || speed == NULL || 
        vd_injection == NULL || vq_injection == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Suppress unused parameter warning
    (void)id_measured;
    
    // 更新注入信号角度
    hfi->injection_angle += (cal_real_t)(CAL_2PI * hfi->config.injection_freq * hfi->config.sample_time);
    while (hfi->injection_angle >= (cal_real_t)CAL_2PI) {
        hfi->injection_angle -= (cal_real_t)CAL_2PI;
    }
    
    // 生成注入电压 (在估计的d轴方向注入)
    cal_real_t sin_inj = cal_sin(hfi->injection_angle);
    *vd_injection = hfi->config.injection_voltage * sin_inj;
    *vq_injection = 0.0f;
    
    // 提取高频响应信号 (简化模型：使用q轴电流响应)
    // 实际应用中需要更复杂的解调算法
    cal_real_t error_signal = iq_measured * sin_inj;
    
    // 低通滤波
    hfi->error_filtered = hfi->lpf_alpha * error_signal + 
                          ((cal_real_t)1.0 - hfi->lpf_alpha) * hfi->error_filtered;
    
    // 使用观测器更新角度估计
    cal_real_t angle_correction = hfi->config.observer_gain * hfi->error_filtered * 
                                  hfi->config.sample_time;
    hfi->estimated_angle += angle_correction;
    
    // 角度归一化到 [0, 2π)
    while (hfi->estimated_angle >= (cal_real_t)CAL_2PI) {
        hfi->estimated_angle -= (cal_real_t)CAL_2PI;
    }
    while (hfi->estimated_angle < 0.0f) {
        hfi->estimated_angle += (cal_real_t)CAL_2PI;
    }
    
    // 估计速度 (角度差分)
    cal_real_t angle_diff = hfi->estimated_angle - hfi->prev_angle;
    
    // 处理角度跳变
    if (angle_diff > (cal_real_t)CAL_PI) {
        angle_diff -= (cal_real_t)CAL_2PI;
    } else if (angle_diff < (cal_real_t)(-CAL_PI)) {
        angle_diff += (cal_real_t)CAL_2PI;
    }
    
    hfi->estimated_speed = angle_diff / hfi->config.sample_time;
    hfi->prev_angle = hfi->estimated_angle;
    
    *angle = hfi->estimated_angle;
    *speed = hfi->estimated_speed;
    
    return CAL_OK;
}

cal_error_t cal_hfi_reset(cal_hfi_t* hfi) {
    if (hfi == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    hfi->injection_angle = 0.0f;
    hfi->estimated_angle = 0.0f;
    hfi->estimated_speed = 0.0f;
    hfi->prev_angle = 0.0f;
    hfi->error_filtered = 0.0f;
    
    return CAL_OK;
}
