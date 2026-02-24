/**
 * @file cal_voltage_limit_weakening.c
 * @brief 电压限幅弱磁控制算法实现
 */

#include "cal_voltage_limit_weakening.h"
#include "cal_math.h"
#include <math.h>

cal_error_t cal_voltage_weakening_init(
    cal_voltage_weakening_t* weakening,
    const cal_voltage_weakening_config_t* config
) {
    if (weakening == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->v_max <= 0.0 || config->ki_weakening < 0.0 || config->dt <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->id_min > 0.0) {
        return CAL_ERROR_INVALID_PARAM;  // id_min应该是负值或零
    }
    
    weakening->v_max = config->v_max;
    weakening->id_min = config->id_min;
    weakening->ki_weakening = config->ki_weakening;
    weakening->dt = config->dt;
    weakening->id_weakening = 0.0;
    
    return CAL_OK;
}

cal_error_t cal_voltage_weakening_execute(
    cal_voltage_weakening_t* weakening,
    cal_real_t vd,
    cal_real_t vq,
    cal_real_t id_ref,
    cal_real_t* id_weakening_out
) {
    if (weakening == NULL || id_weakening_out == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 计算当前电压幅值
    cal_real_t v_magnitude = cal_sqrt(vd * vd + vq * vq);
    
    // 计算电压误差
    cal_real_t v_error = weakening->v_max - v_magnitude;
    
    // 如果电压超过限制，增加弱磁电流（负d轴电流）
    if (v_error < 0.0) {
        // 积分控制，增加负d轴电流
        weakening->id_weakening += weakening->ki_weakening * v_error * weakening->dt;
        
        // 限制弱磁电流在允许范围内
        if (weakening->id_weakening < weakening->id_min) {
            weakening->id_weakening = weakening->id_min;
        }
        if (weakening->id_weakening > 0.0) {
            weakening->id_weakening = 0.0;
        }
    } else {
        // 电压未超限，逐渐减小弱磁电流
        if (weakening->id_weakening < 0.0) {
            weakening->id_weakening += weakening->ki_weakening * v_error * weakening->dt * (cal_real_t)0.5;
            if (weakening->id_weakening > 0.0) {
                weakening->id_weakening = 0.0;
            }
        }
    }
    
    // 输出弱磁后的d轴电流参考值
    *id_weakening_out = id_ref + weakening->id_weakening;
    
    // 确保输出不超过最小限制
    if (*id_weakening_out < weakening->id_min) {
        *id_weakening_out = weakening->id_min;
    }
    
    return CAL_OK;
}

cal_error_t cal_voltage_weakening_reset(cal_voltage_weakening_t* weakening) {
    if (weakening == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    weakening->id_weakening = 0.0;
    
    return CAL_OK;
}
