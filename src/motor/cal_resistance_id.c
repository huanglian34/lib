/**
 * @file cal_resistance_id.c
 * @brief 定子电阻辨识算法实现
 */

#include "cal_resistance_id.h"
#include "cal_math.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

/**
 * @brief 初始化电阻辨识
 */
cal_error_t cal_resistance_id_init(cal_resistance_id_t* id, const cal_resistance_id_config_t* config) {
    // 参数验证
    if (id == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->test_voltage <= 0.0 || config->min_current <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->sample_count == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 复制配置
    id->config = *config;
    
    // 分配采样缓冲区
    id->voltage_samples = (cal_real_t*)malloc(config->sample_count * sizeof(cal_real_t));
    id->current_samples = (cal_real_t*)malloc(config->sample_count * sizeof(cal_real_t));
    
    if (id->voltage_samples == NULL || id->current_samples == NULL) {
        // 清理已分配的内存
        if (id->voltage_samples != NULL) {
            free(id->voltage_samples);
            id->voltage_samples = NULL;
        }
        if (id->current_samples != NULL) {
            free(id->current_samples);
            id->current_samples = NULL;
        }
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // 初始化状态
    id->sample_index = 0;
    id->resistance = 0.0;
    id->confidence = 0.0;
    id->is_complete = 0;
    
    return CAL_OK;
}

/**
 * @brief 添加采样数据
 */
cal_error_t cal_resistance_id_add_sample(cal_resistance_id_t* id, cal_real_t voltage, cal_real_t current) {
    // 参数验证
    if (id == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (id->voltage_samples == NULL || id->current_samples == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (id->sample_index >= id->config.sample_count) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // 存储采样数据
    id->voltage_samples[id->sample_index] = voltage;
    id->current_samples[id->sample_index] = current;
    id->sample_index++;
    
    // 检查是否完成采样
    if (id->sample_index >= id->config.sample_count) {
        id->is_complete = 1;
    }
    
    return CAL_OK;
}

/**
 * @brief 计算电阻辨识结果
 */
cal_error_t cal_resistance_id_calculate(cal_resistance_id_t* id, cal_real_t* resistance, cal_real_t* confidence) {
    // 参数验证
    if (id == NULL || resistance == NULL || confidence == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (!id->is_complete) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (id->voltage_samples == NULL || id->current_samples == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 计算平均电压和电流
    cal_real_t voltage_sum = 0.0;
    cal_real_t current_sum = 0.0;
    uint32_t valid_samples = 0;
    
    for (uint32_t i = 0; i < id->config.sample_count; i++) {
        // 过滤掉电流过小的采样点（可能是噪声）
        if (fabs(id->current_samples[i]) >= id->config.min_current) {
            voltage_sum += id->voltage_samples[i];
            current_sum += id->current_samples[i];
            valid_samples++;
        }
    }
    
    if (valid_samples == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    cal_real_t voltage_avg = voltage_sum / valid_samples;
    cal_real_t current_avg = current_sum / valid_samples;
    
    // 检查除零
    if (fabs(current_avg) < 1e-6) {
        return CAL_ERROR_DIVISION_BY_ZERO;
    }
    
    // 计算电阻：R = V / I
    id->resistance = voltage_avg / current_avg;
    
    // 计算标准差以评估置信度
    cal_real_t resistance_variance = 0.0;
    for (uint32_t i = 0; i < id->config.sample_count; i++) {
        if (fabs(id->current_samples[i]) >= id->config.min_current) {
            cal_real_t r_sample = id->voltage_samples[i] / id->current_samples[i];
            cal_real_t diff = r_sample - id->resistance;
            resistance_variance += diff * diff;
        }
    }
    resistance_variance /= valid_samples;
    cal_real_t resistance_std = (cal_real_t)sqrt(resistance_variance);
    
    // 计算置信度：标准差越小，置信度越高
    // 使用相对标准差（变异系数）
    cal_real_t cv = resistance_std / cal_abs(id->resistance);
    
    // 置信度映射：cv < 0.01 -> confidence = 1.0, cv > 0.1 -> confidence = 0.0
    if (cv < (cal_real_t)0.01) {
        id->confidence = (cal_real_t)1.0;
    } else if (cv > (cal_real_t)0.1) {
        id->confidence = (cal_real_t)0.0;
    } else {
        id->confidence = (cal_real_t)1.0 - (cv - (cal_real_t)0.01) / (cal_real_t)0.09;
    }
    
    // 输出结果
    *resistance = id->resistance;
    *confidence = id->confidence;
    
    return CAL_OK;
}

/**
 * @brief 重置电阻辨识
 */
cal_error_t cal_resistance_id_reset(cal_resistance_id_t* id) {
    if (id == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    id->sample_index = 0;
    id->resistance = 0.0;
    id->confidence = 0.0;
    id->is_complete = 0;
    
    // 清空缓冲区
    if (id->voltage_samples != NULL) {
        memset(id->voltage_samples, 0, id->config.sample_count * sizeof(cal_real_t));
    }
    if (id->current_samples != NULL) {
        memset(id->current_samples, 0, id->config.sample_count * sizeof(cal_real_t));
    }
    
    return CAL_OK;
}

/**
 * @brief 释放电阻辨识资源
 */
cal_error_t cal_resistance_id_deinit(cal_resistance_id_t* id) {
    if (id == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 释放缓冲区
    if (id->voltage_samples != NULL) {
        free(id->voltage_samples);
        id->voltage_samples = NULL;
    }
    
    if (id->current_samples != NULL) {
        free(id->current_samples);
        id->current_samples = NULL;
    }
    
    // 重置状态
    id->sample_index = 0;
    id->resistance = 0.0;
    id->confidence = 0.0;
    id->is_complete = 0;
    
    return CAL_OK;
}
