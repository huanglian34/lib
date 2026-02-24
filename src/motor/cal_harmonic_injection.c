/**
 * @file cal_harmonic_injection.c
 * @brief 谐波电流注入法实现 - Harmonic Current Injection Implementation
 */

#include "cal_harmonic_injection.h"
#include "cal_math.h"
#include <string.h>
#include <math.h>

/**
 * @brief 初始化谐波注入算法
 */
cal_error_t cal_harmonic_injection_init(
    cal_harmonic_injection_t* hi,
    const cal_harmonic_injection_config_t* config
) {
    // 参数验证
    if (hi == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->num_harmonics == 0 || config->harmonics == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->max_injection_current <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 复制配置
    hi->config = *config;
    hi->theta_elec = 0.0;
    
    return CAL_OK;
}

/**
 * @brief 计算谐波注入电流
 */
cal_error_t cal_harmonic_injection_execute(
    cal_harmonic_injection_t* hi,
    cal_real_t theta_elec,
    cal_real_t* id_compensation,
    cal_real_t* iq_compensation
) {
    // 参数验证
    if (hi == NULL || id_compensation == NULL || iq_compensation == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (hi->config.harmonics == NULL || hi->config.num_harmonics == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 更新电角度
    hi->theta_elec = theta_elec;
    
    // 初始化补偿电流为零
    cal_real_t id_comp = 0.0;
    cal_real_t iq_comp = 0.0;
    
    // 计算所有谐波分量的叠加
    for (uint32_t i = 0; i < hi->config.num_harmonics; i++) {
        const cal_harmonic_component_t* harmonic = &hi->config.harmonics[i];
        
        // 跳过无效的谐波分量
        if (harmonic->order == 0 || harmonic->amplitude == 0.0) {
            continue;
        }
        
        // 计算谐波角度：n * theta + phase
        cal_real_t harmonic_angle = (cal_real_t)harmonic->order * theta_elec + harmonic->phase;
        
        // 归一化角度到 [0, 2π)
        while (harmonic_angle >= CAL_2PI) {
            harmonic_angle -= (cal_real_t)CAL_2PI;
        }
        while (harmonic_angle < 0.0) {
            harmonic_angle += (cal_real_t)CAL_2PI;
        }
        
        // 计算谐波电流分量
        // d轴分量：A * cos(n*theta + phi)
        // q轴分量：A * sin(n*theta + phi)
        cal_real_t cos_val = cal_cos(harmonic_angle);
        cal_real_t sin_val = cal_sin(harmonic_angle);
        
        id_comp += harmonic->amplitude * cos_val;
        iq_comp += harmonic->amplitude * sin_val;
    }
    
    // 限幅处理
    cal_real_t magnitude = cal_sqrt(id_comp * id_comp + iq_comp * iq_comp);
    if (magnitude > hi->config.max_injection_current) {
        cal_real_t scale = hi->config.max_injection_current / magnitude;
        id_comp *= scale;
        iq_comp *= scale;
    }
    
    // 输出补偿电流
    *id_compensation = id_comp;
    *iq_compensation = iq_comp;
    
    return CAL_OK;
}

/**
 * @brief 设置谐波分量
 */
cal_error_t cal_harmonic_injection_set_harmonic(
    cal_harmonic_injection_t* hi,
    uint32_t index,
    uint32_t order,
    cal_real_t amplitude,
    cal_real_t phase
) {
    // 参数验证
    if (hi == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (index >= hi->config.num_harmonics) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    if (hi->config.harmonics == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 设置谐波分量
    hi->config.harmonics[index].order = order;
    hi->config.harmonics[index].amplitude = amplitude;
    hi->config.harmonics[index].phase = phase;
    
    return CAL_OK;
}

/**
 * @brief 重置谐波注入算法
 */
cal_error_t cal_harmonic_injection_reset(cal_harmonic_injection_t* hi) {
    // 参数验证
    if (hi == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 重置电角度
    hi->theta_elec = 0.0;
    
    return CAL_OK;
}
