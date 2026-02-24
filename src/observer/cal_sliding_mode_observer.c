/**
 * @file cal_sliding_mode_observer.c
 * @brief 滑模观测器实现
 */

#include "cal_sliding_mode_observer.h"
#include "cal_math.h"
#include <math.h>
#include <string.h>

/**
 * @brief 符号函数（带死区）
 */
static cal_real_t sign_function(cal_real_t x, cal_real_t deadzone) {
    if (x > deadzone) {
        return 1.0;
    } else if (x < -deadzone) {
        return -1.0;
    } else {
        return x / deadzone;  // 线性过渡，减少抖振
    }
}

/**
 * @brief 初始化滑模观测器
 */
cal_error_t cal_smo_init(cal_smo_t* smo, const cal_smo_config_t* config) {
    // 参数验证
    if (smo == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->k_slide <= 0.0 || config->k_filter <= 0.0 || 
        config->sample_time <= 0.0 || config->stator_resistance <= 0.0 ||
        config->stator_inductance <= 0.0 || config->bemf_constant <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 复制配置
    memcpy(&smo->config, config, sizeof(cal_smo_config_t));
    
    // 初始化状态
    smo->i_est.alpha = 0.0;
    smo->i_est.beta = 0.0;
    
    smo->z.alpha = 0.0;
    smo->z.beta = 0.0;
    
    smo->bemf_est.alpha = 0.0;
    smo->bemf_est.beta = 0.0;
    
    smo->bemf_filtered.alpha = 0.0;
    smo->bemf_filtered.beta = 0.0;
    
    smo->theta_est = 0.0;
    smo->omega_est = 0.0;
    
    return CAL_OK;
}

/**
 * @brief 执行滑模观测器
 */
cal_error_t cal_smo_execute(cal_smo_t* smo, 
                            const cal_alphabeta_t* v_alphabeta,
                            const cal_alphabeta_t* i_alphabeta) {
    // 参数验证
    if (smo == NULL || v_alphabeta == NULL || i_alphabeta == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    const cal_real_t Rs = smo->config.stator_resistance;
    const cal_real_t Ls = smo->config.stator_inductance;
    const cal_real_t Ts = smo->config.sample_time;
    const cal_real_t k_slide = smo->config.k_slide;
    const cal_real_t k_filter = smo->config.k_filter;
    const cal_real_t Ke = smo->config.bemf_constant;
    
    // 计算电流误差
    cal_real_t i_error_alpha = i_alphabeta->alpha - smo->i_est.alpha;
    cal_real_t i_error_beta = i_alphabeta->beta - smo->i_est.beta;
    
    // 滑模控制项（使用符号函数）
    const cal_real_t deadzone = (cal_real_t)0.01;  // 死区，减少抖振
    smo->z.alpha = k_slide * sign_function(i_error_alpha, deadzone);
    smo->z.beta = k_slide * sign_function(i_error_beta, deadzone);
    
    // 估计反电动势（滑模变量即为反电动势估计）
    smo->bemf_est.alpha = smo->z.alpha;
    smo->bemf_est.beta = smo->z.beta;
    
    // 低通滤波反电动势（减少抖振）
    smo->bemf_filtered.alpha += k_filter * (smo->bemf_est.alpha - smo->bemf_filtered.alpha);
    smo->bemf_filtered.beta += k_filter * (smo->bemf_est.beta - smo->bemf_filtered.beta);
    
    // 从滤波后的反电动势计算位置
    // theta = atan2(-bemf_alpha, bemf_beta)
    smo->theta_est = (cal_real_t)atan2(-smo->bemf_filtered.alpha, smo->bemf_filtered.beta);
    
    // 归一化角度到 [0, 2π)
    if (smo->theta_est < (cal_real_t)0.0) {
        smo->theta_est += (cal_real_t)(2.0 * CAL_PI);
    }
    
    // 从反电动势幅值计算速度
    // |bemf| = Ke * omega
    cal_real_t bemf_magnitude = (cal_real_t)sqrt(smo->bemf_filtered.alpha * smo->bemf_filtered.alpha +
                                     smo->bemf_filtered.beta * smo->bemf_filtered.beta);
    
    if (Ke > (cal_real_t)1e-10) {
        smo->omega_est = bemf_magnitude / Ke;
    } else {
        smo->omega_est = (cal_real_t)0.0;
    }
    
    // 更新电流估计（电机模型）
    // di/dt = (V - R*i - bemf) / L
    cal_real_t di_alpha = (v_alphabeta->alpha - Rs * smo->i_est.alpha - smo->z.alpha) / Ls;
    cal_real_t di_beta = (v_alphabeta->beta - Rs * smo->i_est.beta - smo->z.beta) / Ls;
    
    // 欧拉积分
    smo->i_est.alpha += di_alpha * Ts;
    smo->i_est.beta += di_beta * Ts;
    
    return CAL_OK;
}

/**
 * @brief 获取估计的转子位置
 */
cal_error_t cal_smo_get_position(const cal_smo_t* smo, cal_real_t* theta) {
    if (smo == NULL || theta == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    *theta = smo->theta_est;
    return CAL_OK;
}

/**
 * @brief 获取估计的转子速度
 */
cal_error_t cal_smo_get_speed(const cal_smo_t* smo, cal_real_t* omega) {
    if (smo == NULL || omega == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    *omega = smo->omega_est;
    return CAL_OK;
}

/**
 * @brief 重置滑模观测器状态
 */
cal_error_t cal_smo_reset(cal_smo_t* smo) {
    if (smo == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    smo->i_est.alpha = 0.0;
    smo->i_est.beta = 0.0;
    
    smo->z.alpha = 0.0;
    smo->z.beta = 0.0;
    
    smo->bemf_est.alpha = 0.0;
    smo->bemf_est.beta = 0.0;
    
    smo->bemf_filtered.alpha = 0.0;
    smo->bemf_filtered.beta = 0.0;
    
    smo->theta_est = 0.0;
    smo->omega_est = 0.0;
    
    return CAL_OK;
}
