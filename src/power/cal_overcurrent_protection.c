/**
 * @file cal_overcurrent_protection.c
 * @brief 过流保护算法实现
 */

#ifdef _MSC_VER
#pragma execution_character_set("utf-8")
#endif

#include "cal_overcurrent_protection.h"
#include "cal_math.h"
#include <string.h>

cal_error_t cal_overcurrent_protection_init(
    cal_overcurrent_protection_t* ocp,
    const cal_overcurrent_protection_config_t* config
)
{
    // 参数验证
    if (ocp == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 验证电流阈值为正
    if (config->i_threshold <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证警告阈值（如果启用）
    if (config->i_warning > 0.0 && config->i_warning >= config->i_threshold) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证延时时间和采样时间为非负
    if (config->delay_time < 0.0 || config->sample_time <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证至少启用一种保护模式
    if (!config->enable_instant && !config->enable_delay) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 如果启用延时保护，延时时间必须为正
    if (config->enable_delay && config->delay_time <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 初始化过流保护控制器
    ocp->i_threshold = config->i_threshold;
    ocp->i_warning = config->i_warning;
    ocp->delay_time = config->delay_time;
    ocp->sample_time = config->sample_time;
    ocp->over_current_time = 0.0;
    ocp->trigger_count = 0;
    ocp->state = CAL_OCP_NORMAL;
    ocp->enable_instant = config->enable_instant;
    ocp->enable_delay = config->enable_delay;
    
    return CAL_OK;
}

cal_error_t cal_overcurrent_protection_execute(
    cal_overcurrent_protection_t* ocp,
    cal_real_t i_current
)
{
    // 参数验证
    if (ocp == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 如果已经触发保护，直接返回错误
    if (ocp->state == CAL_OCP_TRIGGERED) {
        return CAL_ERROR_OVERFLOW;
    }
    
    // 取电流绝对值（支持双向电流）
    cal_real_t i_abs = cal_abs(i_current);
    
    // 检查瞬时过流保护
    if (ocp->enable_instant && i_abs >= ocp->i_threshold) {
        // 瞬时过流，立即触发保护
        ocp->state = CAL_OCP_TRIGGERED;
        ocp->trigger_count++;
        return CAL_ERROR_OVERFLOW;
    }
    
    // 检查延时过流保护
    if (ocp->enable_delay) {
        if (i_abs >= ocp->i_threshold) {
            // 电流超过阈值，累计过流时间
            ocp->over_current_time += ocp->sample_time;
            
            // 检查是否超过延时时间
            if (ocp->over_current_time >= ocp->delay_time) {
                // 延时过流，触发保护
                ocp->state = CAL_OCP_TRIGGERED;
                ocp->trigger_count++;
                return CAL_ERROR_OVERFLOW;
            }
        } else {
            // 电流低于阈值，清除过流时间累计
            ocp->over_current_time = 0.0;
        }
    }
    
    // 检查警告状态
    if (ocp->i_warning > 0.0 && i_abs >= ocp->i_warning) {
        ocp->state = CAL_OCP_WARNING;
    } else {
        ocp->state = CAL_OCP_NORMAL;
    }
    
    return CAL_OK;
}

uint8_t cal_overcurrent_protection_is_triggered(const cal_overcurrent_protection_t* ocp)
{
    if (ocp == NULL) {
        return 0;
    }
    
    return (ocp->state == CAL_OCP_TRIGGERED) ? 1 : 0;
}

uint8_t cal_overcurrent_protection_is_warning(const cal_overcurrent_protection_t* ocp)
{
    if (ocp == NULL) {
        return 0;
    }
    
    return (ocp->state == CAL_OCP_WARNING) ? 1 : 0;
}

cal_error_t cal_overcurrent_protection_reset(cal_overcurrent_protection_t* ocp)
{
    if (ocp == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 重置状态和过流时间累计
    ocp->state = CAL_OCP_NORMAL;
    ocp->over_current_time = 0.0;
    // 注意：不清除trigger_count，保留历史记录
    
    return CAL_OK;
}

cal_error_t cal_overcurrent_protection_clear_count(cal_overcurrent_protection_t* ocp)
{
    if (ocp == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    ocp->trigger_count = 0;
    
    return CAL_OK;
}

uint32_t cal_overcurrent_protection_get_trigger_count(const cal_overcurrent_protection_t* ocp)
{
    if (ocp == NULL) {
        return 0;
    }
    
    return ocp->trigger_count;
}

cal_error_t cal_overcurrent_protection_set_threshold(
    cal_overcurrent_protection_t* ocp,
    cal_real_t i_threshold
)
{
    if (ocp == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (i_threshold <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证警告阈值不能大于等于新的保护阈值
    if (ocp->i_warning > 0.0 && ocp->i_warning >= i_threshold) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    ocp->i_threshold = i_threshold;
    
    return CAL_OK;
}
