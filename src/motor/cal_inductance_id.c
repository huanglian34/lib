/**
 * @file cal_inductance_id.c
 * @brief 定子电感辨识算法实现
 */

#include "cal_inductance_id.h"
#include "cal_math.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

/**
 * @brief 初始化电感辨识
 */
cal_error_t cal_inductance_id_init(cal_inductance_id_t* id, const cal_inductance_id_config_t* config) {
    // 参数验证
    if (id == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->test_voltage <= 0.0 || config->resistance <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->max_current <= 0.0 || config->sample_count == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->sample_interval <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 复制配置
    id->config = *config;
    
    // 分配采样缓冲区
    id->time_samples = (cal_real_t*)malloc(config->sample_count * sizeof(cal_real_t));
    id->current_samples = (cal_real_t*)malloc(config->sample_count * sizeof(cal_real_t));
    
    if (id->time_samples == NULL || id->current_samples == NULL) {
        // 清理已分配的内存
        if (id->time_samples != NULL) {
            free(id->time_samples);
            id->time_samples = NULL;
        }
        if (id->current_samples != NULL) {
            free(id->current_samples);
            id->current_samples = NULL;
        }
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // 初始化状态
    id->sample_index = 0;
    id->inductance = 0.0;
    id->confidence = 0.0;
    id->is_complete = 0;
    
    return CAL_OK;
}

/**
 * @brief 添加采样数据
 */
cal_error_t cal_inductance_id_add_sample(cal_inductance_id_t* id, cal_real_t time, cal_real_t current) {
    // 参数验证
    if (id == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (id->time_samples == NULL || id->current_samples == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (id->sample_index >= id->config.sample_count) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // 检查电流是否超过限制
    if (fabs(current) > id->config.max_current) {
        // 电流超限，停止采样
        id->is_complete = 1;
        return CAL_OK;
    }
    
    // 存储采样数据
    id->time_samples[id->sample_index] = time;
    id->current_samples[id->sample_index] = current;
    id->sample_index++;
    
    // 检查是否完成采样
    if (id->sample_index >= id->config.sample_count) {
        id->is_complete = 1;
    }
    
    return CAL_OK;
}

/**
 * @brief 计算电感辨识结果
 * 
 * 使用线性回归方法拟合电流上升曲线。
 * RL电路的电流响应：i(t) = (V/R) * (1 - exp(-R*t/L))
 * 变换为线性形式：ln(V/R - i) = ln(V/R) - (R/L)*t
 * 设 y = ln(V/R - i), x = t, 则 y = b - a*x, 其中 a = R/L
 * 因此 L = R / a
 */
cal_error_t cal_inductance_id_calculate(cal_inductance_id_t* id, cal_real_t* inductance, cal_real_t* confidence) {
    // 参数验证
    if (id == NULL || inductance == NULL || confidence == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (!id->is_complete) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (id->time_samples == NULL || id->current_samples == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (id->sample_index < 3) {
        // 至少需要3个采样点才能进行拟合
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 计算稳态电流 I_ss = V / R
    cal_real_t i_steady = id->config.test_voltage / id->config.resistance;
    
    // 准备线性回归数据
    // y = ln(I_ss - i), x = t
    uint32_t valid_samples = 0;
    cal_real_t sum_x = 0.0;
    cal_real_t sum_y = 0.0;
    cal_real_t sum_xx = 0.0;
    cal_real_t sum_xy = 0.0;
    
    for (uint32_t i = 0; i < id->sample_index; i++) {
        cal_real_t current_diff = i_steady - id->current_samples[i];
        
        // 确保 current_diff > 0，否则无法取对数
        if (current_diff > (cal_real_t)1e-6) {
            cal_real_t x = id->time_samples[i];
            cal_real_t y = (cal_real_t)log(current_diff);
            
            sum_x += x;
            sum_y += y;
            sum_xx += x * x;
            sum_xy += x * y;
            valid_samples++;
        }
    }
    
    if (valid_samples < 3) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 线性回归：y = b - a*x
    // 计算斜率 a = (n*sum_xy - sum_x*sum_y) / (n*sum_xx - sum_x*sum_x)
    cal_real_t n = (cal_real_t)valid_samples;
    cal_real_t denominator = n * sum_xx - sum_x * sum_x;
    
    if (fabs(denominator) < 1e-10) {
        return CAL_ERROR_DIVISION_BY_ZERO;
    }
    
    cal_real_t slope = (n * sum_xy - sum_x * sum_y) / denominator;
    
    // 斜率应该是负数（电流上升，ln(I_ss - i)下降）
    if (slope >= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 计算电感：L = R / |slope|
    cal_real_t time_constant = (cal_real_t)(-1.0) / slope;  // tau = L/R
    id->inductance = time_constant * id->config.resistance;
    
    // 计算拟合优度（R²）以评估置信度
    cal_real_t mean_y = sum_y / n;
    cal_real_t ss_tot = (cal_real_t)0.0;  // 总平方和
    cal_real_t ss_res = (cal_real_t)0.0;  // 残差平方和
    
    for (uint32_t i = 0; i < id->sample_index; i++) {
        cal_real_t current_diff = i_steady - id->current_samples[i];
        
        if (current_diff > (cal_real_t)1e-6) {
            cal_real_t x = id->time_samples[i];
            cal_real_t y = (cal_real_t)log(current_diff);
            cal_real_t y_pred = (sum_y / n) + slope * (x - sum_x / n);
            
            ss_tot += (y - mean_y) * (y - mean_y);
            ss_res += (y - y_pred) * (y - y_pred);
        }
    }
    
    // 计算R²
    cal_real_t r_squared = (cal_real_t)0.0;
    if (ss_tot > (cal_real_t)1e-10) {
        r_squared = (cal_real_t)1.0 - (ss_res / ss_tot);
    }
    
    // 置信度基于R²：R² > 0.95 -> confidence = 1.0, R² < 0.8 -> confidence = 0.0
    if (r_squared > (cal_real_t)0.95) {
        id->confidence = (cal_real_t)1.0;
    } else if (r_squared < (cal_real_t)0.8) {
        id->confidence = (cal_real_t)0.0;
    } else {
        id->confidence = (r_squared - (cal_real_t)0.8) / (cal_real_t)0.15;
    }
    
    // 限制置信度范围
    if (id->confidence < (cal_real_t)0.0) id->confidence = (cal_real_t)0.0;
    if (id->confidence > (cal_real_t)1.0) id->confidence = (cal_real_t)1.0;
    
    // 输出结果
    *inductance = id->inductance;
    *confidence = id->confidence;
    
    return CAL_OK;
}

/**
 * @brief 重置电感辨识
 */
cal_error_t cal_inductance_id_reset(cal_inductance_id_t* id) {
    if (id == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    id->sample_index = 0;
    id->inductance = 0.0;
    id->confidence = 0.0;
    id->is_complete = 0;
    
    // 清空缓冲区
    if (id->time_samples != NULL) {
        memset(id->time_samples, 0, id->config.sample_count * sizeof(cal_real_t));
    }
    if (id->current_samples != NULL) {
        memset(id->current_samples, 0, id->config.sample_count * sizeof(cal_real_t));
    }
    
    return CAL_OK;
}

/**
 * @brief 释放电感辨识资源
 */
cal_error_t cal_inductance_id_deinit(cal_inductance_id_t* id) {
    if (id == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 释放缓冲区
    if (id->time_samples != NULL) {
        free(id->time_samples);
        id->time_samples = NULL;
    }
    
    if (id->current_samples != NULL) {
        free(id->current_samples);
        id->current_samples = NULL;
    }
    
    // 重置状态
    id->sample_index = 0;
    id->inductance = 0.0;
    id->confidence = 0.0;
    id->is_complete = 0;
    
    return CAL_OK;
}
