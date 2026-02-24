/**
 * @file cal_hybrid_sensorless.c
 * @brief 混合无感控制算法实现
 */

#include "cal_hybrid_sensorless.h"
#include "cal_clarke.h"
#include "cal_park.h"
#include "cal_math.h"
#include <string.h>
#include <math.h>

/**
 * @brief 计算混合因子
 * 
 * @param speed 当前速度 (rad/s)
 * @param speed_low 低速阈值 (rad/s)
 * @param speed_high 高速阈值 (rad/s)
 * @return cal_real_t 混合因子 (0到1之间)
 */
static cal_real_t calculate_blend_factor(cal_real_t speed, cal_real_t speed_low, cal_real_t speed_high) {
    cal_real_t abs_speed = cal_abs(speed);
    
    if (abs_speed <= speed_low) {
        return 0.0f;  // 完全使用HFI
    } else if (abs_speed >= speed_high) {
        return 1.0f;  // 完全使用BEMF
    } else {
        // 线性插值
        return (abs_speed - speed_low) / (speed_high - speed_low);
    }
}

/**
 * @brief 角度混合
 * 
 * @param angle1 角度1 (rad)
 * @param angle2 角度2 (rad)
 * @param factor 混合因子 (0到1)
 * @return cal_real_t 混合后的角度 (rad)
 */
static cal_real_t blend_angles(cal_real_t angle1, cal_real_t angle2, cal_real_t factor) {
    // 处理角度跳变
    cal_real_t diff = angle2 - angle1;
    if (diff > (cal_real_t)CAL_PI) {
        angle2 -= (cal_real_t)CAL_2PI;
    } else if (diff < (cal_real_t)(-CAL_PI)) {
        angle2 += (cal_real_t)CAL_2PI;
    }
    
    cal_real_t blended = angle1 * ((cal_real_t)1.0 - factor) + angle2 * factor;
    
    // 归一化到 [0, 2π)
    while (blended >= (cal_real_t)CAL_2PI) {
        blended -= (cal_real_t)CAL_2PI;
    }
    while (blended < 0.0f) {
        blended += (cal_real_t)CAL_2PI;
    }
    
    return blended;
}

cal_error_t cal_hybrid_sensorless_init(cal_hybrid_sensorless_t* hybrid, 
                                       const cal_hybrid_sensorless_config_t* config) {
    if (hybrid == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->transition_speed_low < 0.0f || 
        config->transition_speed_high <= config->transition_speed_low) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    memcpy(&hybrid->config, config, sizeof(cal_hybrid_sensorless_config_t));
    
    // 初始化高频注入
    cal_error_t err = cal_hfi_init(&hybrid->hfi, &config->hfi_config);
    if (err != CAL_OK) {
        return err;
    }
    
    // 初始化滑模观测器
    err = cal_smo_init(&hybrid->smo, &config->smo_config);
    if (err != CAL_OK) {
        return err;
    }
    
    hybrid->mode = CAL_SENSORLESS_MODE_HFI;
    hybrid->blend_factor = 0.0f;
    hybrid->estimated_angle = 0.0f;
    hybrid->estimated_speed = 0.0f;
    
    return CAL_OK;
}

cal_error_t cal_hybrid_sensorless_execute(cal_hybrid_sensorless_t* hybrid,
                                          cal_real_t ia, cal_real_t ib, cal_real_t ic,
                                          cal_real_t va, cal_real_t vb, cal_real_t vc,
                                          cal_real_t* angle, cal_real_t* speed,
                                          cal_real_t* vd_injection, cal_real_t* vq_injection) {
    if (hybrid == NULL || angle == NULL || speed == NULL || 
        vd_injection == NULL || vq_injection == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    cal_error_t err;
    
    // Clarke变换
    cal_abc_t i_abc = {ia, ib, ic};
    cal_abc_t v_abc = {va, vb, vc};
    cal_alphabeta_t i_alphabeta, v_alphabeta;
    
    err = clarke_transform(&i_abc, &i_alphabeta);
    if (err != CAL_OK) return err;
    
    err = clarke_transform(&v_abc, &v_alphabeta);
    if (err != CAL_OK) return err;
    
    // Park变换 (使用当前估计角度)
    cal_dq_t i_dq;
    err = park_transform(&i_alphabeta, hybrid->estimated_angle, &i_dq);
    if (err != CAL_OK) return err;
    
    // 执行高频注入法
    cal_real_t hfi_angle, hfi_speed;
    cal_real_t vd_inj, vq_inj;
    err = cal_hfi_execute(&hybrid->hfi, i_dq.d, i_dq.q, 
                         &hfi_angle, &hfi_speed, &vd_inj, &vq_inj);
    if (err != CAL_OK) return err;
    
    // 执行滑模观测器
    cal_alphabeta_t v_ab = {v_alphabeta.alpha, v_alphabeta.beta};
    cal_alphabeta_t i_ab = {i_alphabeta.alpha, i_alphabeta.beta};
    err = cal_smo_execute(&hybrid->smo, &v_ab, &i_ab);
    if (err != CAL_OK) return err;
    
    // 获取滑模观测器的估计结果
    cal_real_t smo_angle, smo_speed;
    err = cal_smo_get_position(&hybrid->smo, &smo_angle);
    if (err != CAL_OK) return err;
    err = cal_smo_get_speed(&hybrid->smo, &smo_speed);
    if (err != CAL_OK) return err;
    
    // 计算混合因子
    cal_real_t current_speed = (hfi_speed + smo_speed) * (cal_real_t)0.5;  // 使用平均速度
    hybrid->blend_factor = calculate_blend_factor(current_speed,
                                                  hybrid->config.transition_speed_low,
                                                  hybrid->config.transition_speed_high);
    
    // 确定当前模式
    if (hybrid->blend_factor < (cal_real_t)0.1) {
        hybrid->mode = CAL_SENSORLESS_MODE_HFI;
    } else if (hybrid->blend_factor > (cal_real_t)0.9) {
        hybrid->mode = CAL_SENSORLESS_MODE_BEMF;
    } else {
        hybrid->mode = CAL_SENSORLESS_MODE_TRANSITION;
    }
    
    // 混合角度和速度估计
    hybrid->estimated_angle = blend_angles(hfi_angle, smo_angle, hybrid->blend_factor);
    hybrid->estimated_speed = hfi_speed * ((cal_real_t)1.0 - hybrid->blend_factor) + 
                             smo_speed * hybrid->blend_factor;
    
    // 输出结果
    *angle = hybrid->estimated_angle;
    *speed = hybrid->estimated_speed;
    
    // 注入电压随混合因子衰减
    *vd_injection = vd_inj * ((cal_real_t)1.0 - hybrid->blend_factor);
    *vq_injection = vq_inj * ((cal_real_t)1.0 - hybrid->blend_factor);
    
    return CAL_OK;
}

cal_error_t cal_hybrid_sensorless_reset(cal_hybrid_sensorless_t* hybrid) {
    if (hybrid == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    cal_error_t err;
    
    err = cal_hfi_reset(&hybrid->hfi);
    if (err != CAL_OK) return err;
    
    err = cal_smo_reset(&hybrid->smo);
    if (err != CAL_OK) return err;
    
    hybrid->mode = CAL_SENSORLESS_MODE_HFI;
    hybrid->blend_factor = 0.0f;
    hybrid->estimated_angle = 0.0f;
    hybrid->estimated_speed = 0.0f;
    
    return CAL_OK;
}

cal_sensorless_mode_t cal_hybrid_sensorless_get_mode(const cal_hybrid_sensorless_t* hybrid) {
    if (hybrid == NULL) {
        return CAL_SENSORLESS_MODE_HFI;
    }
    return hybrid->mode;
}
