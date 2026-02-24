/**
 * @file cal_if_startup.c
 * @brief I/F启动算法实现
 */

#include "cal_if_startup.h"
#include "cal_math.h"
#include <string.h>

cal_error_t cal_if_startup_init(cal_if_startup_t* startup, const cal_if_startup_config_t* config) {
    if (startup == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->start_freq < 0.0f || config->end_freq <= config->start_freq) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->accel_time <= 0.0f || config->sample_time <= 0.0f) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    memcpy(&startup->config, config, sizeof(cal_if_startup_config_t));
    
    startup->current_freq = config->start_freq;
    startup->current_angle = 0.0f;
    startup->elapsed_time = 0.0f;
    startup->is_complete = 0;
    
    // 计算每步的频率增量
    cal_real_t total_steps = config->accel_time / config->sample_time;
    startup->freq_increment = (config->end_freq - config->start_freq) / total_steps;
    
    return CAL_OK;
}

cal_error_t cal_if_startup_execute(cal_if_startup_t* startup, cal_real_t* angle, cal_real_t* iq_ref) {
    if (startup == NULL || angle == NULL || iq_ref == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (startup->is_complete) {
        *angle = startup->current_angle;
        *iq_ref = startup->config.start_current;
        return CAL_OK;
    }
    
    // 更新频率
    startup->current_freq += startup->freq_increment;
    if (startup->current_freq >= startup->config.end_freq) {
        startup->current_freq = startup->config.end_freq;
        startup->is_complete = 1;
    }
    
    // 更新角度 (积分频率)
    startup->current_angle += (cal_real_t)(CAL_2PI * startup->current_freq * startup->config.sample_time);
    
    // 角度归一化到 [0, 2π)
    while (startup->current_angle >= (cal_real_t)CAL_2PI) {
        startup->current_angle -= (cal_real_t)CAL_2PI;
    }
    
    // 更新时间
    startup->elapsed_time += startup->config.sample_time;
    
    *angle = startup->current_angle;
    *iq_ref = startup->config.start_current;
    
    return CAL_OK;
}

cal_error_t cal_if_startup_reset(cal_if_startup_t* startup) {
    if (startup == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    startup->current_freq = startup->config.start_freq;
    startup->current_angle = 0.0f;
    startup->elapsed_time = 0.0f;
    startup->is_complete = 0;
    
    return CAL_OK;
}

uint8_t cal_if_startup_is_complete(const cal_if_startup_t* startup) {
    if (startup == NULL) {
        return 0;
    }
    return startup->is_complete;
}
