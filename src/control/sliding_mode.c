/**
 * @file sliding_mode.c
 * @brief 滑模控制（Sliding Mode Control, SMC）实现
 * 
 * 实现了多种趋近律和抖振抑制方法的滑模控制器
 */

#include "cal_sliding_mode.h"
#include "cal_math.h"
#include <math.h>

/**
 * @brief 符号函数
 * 
 * @param x 输入值
 * @return 符号值：x > 0 返回 1.0，x < 0 返回 -1.0，x = 0 返回 0.0
 */
static cal_real_t sign_function(cal_real_t x) {
    if (x > (cal_real_t)0.0) {
        return (cal_real_t)1.0;
    } else if (x < (cal_real_t)0.0) {
        return (cal_real_t)-1.0;
    } else {
        return (cal_real_t)0.0;
    }
}

/**
 * @brief 饱和函数（边界层法）
 * 
 * @param s 滑模面值
 * @param delta 边界层厚度
 * @return 饱和函数值
 */
static cal_real_t saturation_function(cal_real_t s, cal_real_t delta) {
    if (delta < (cal_real_t)1e-6) {
        return sign_function(s);
    }
    
    cal_real_t ratio = s / delta;
    
    if (ratio > (cal_real_t)1.0) {
        return (cal_real_t)1.0;
    } else if (ratio < (cal_real_t)-1.0) {
        return (cal_real_t)-1.0;
    } else {
        return ratio;
    }
}

/**
 * @brief 双曲正切函数（平滑函数法）
 * 
 * @param s 滑模面值
 * @param lambda 平滑因子
 * @return 双曲正切函数值
 */
static cal_real_t tanh_function(cal_real_t s, cal_real_t lambda) {
    if (lambda < (cal_real_t)1e-6) {
        return sign_function(s);
    }
    
    cal_real_t x = lambda * s;
    
    /* 防止溢出 */
    if (x > (cal_real_t)10.0) {
        return (cal_real_t)1.0;
    } else if (x < (cal_real_t)-10.0) {
        return (cal_real_t)-1.0;
    }
    
    /* tanh(x) = (e^x - e^-x) / (e^x + e^-x) */
    cal_real_t exp_pos = (cal_real_t)exp((double)x);
    cal_real_t exp_neg = (cal_real_t)exp((double)(-x));
    
    return (exp_pos - exp_neg) / (exp_pos + exp_neg);
}

/**
 * @brief 应用抖振抑制
 * 
 * @param smc 滑模控制器实例指针
 * @param s 滑模面值
 * @return 抑制后的符号函数值
 */
static cal_real_t apply_chattering_suppression(const cal_smc_t* smc, cal_real_t s) {
    switch (smc->config.suppression) {
        case CAL_SMC_NO_SUPPRESSION:
            return sign_function(s);
            
        case CAL_SMC_BOUNDARY_LAYER:
            return saturation_function(s, smc->config.boundary_thickness);
            
        case CAL_SMC_SMOOTH_FUNCTION:
            return tanh_function(s, smc->config.smooth_factor);
            
        case CAL_SMC_OBSERVER_BASED:
            /* 基于观测器的方法需要额外的观测器状态，这里简化为边界层法 */
            return saturation_function(s, smc->config.boundary_thickness);
            
        default:
            return sign_function(s);
    }
}

/**
 * @brief 计算趋近律控制项
 * 
 * @param smc 滑模控制器实例指针
 * @param s 滑模面值
 * @return 趋近律控制项
 */
static cal_real_t calculate_reaching_law(const cal_smc_t* smc, cal_real_t s) {
    cal_real_t sgn_s = apply_chattering_suppression(smc, s);
    cal_real_t abs_s = (s < (cal_real_t)0.0) ? -s : s;
    
    switch (smc->config.reaching_law) {
        case CAL_SMC_CONSTANT_RATE:
            /* 等速趋近律：ds/dt = -ε*sgn(s) */
            return -(smc->config.epsilon * sgn_s);
            
        case CAL_SMC_EXPONENTIAL:
            /* 指数趋近律：ds/dt = -ε*sgn(s) - k*s */
            return -(smc->config.epsilon * sgn_s + smc->config.k * s);
            
        case CAL_SMC_POWER_RATE: {
            /* 幂次趋近律：ds/dt = -ε*|s|^α*sgn(s) - k*s */
            cal_real_t power_term = (cal_real_t)pow((double)abs_s, (double)smc->config.alpha);
            return -(smc->config.epsilon * power_term * sgn_s + smc->config.k * s);
        }
            
        case CAL_SMC_FAST_TERMINAL: {
            /* 快速终端趋近律：ds/dt = -α*|s|^p*sgn(s) - β*|s|^q*sgn(s) */
            cal_real_t term1 = (cal_real_t)pow((double)abs_s, (double)smc->config.p);
            cal_real_t term2 = (cal_real_t)pow((double)abs_s, (double)smc->config.q);
            return -(smc->config.alpha * term1 * sgn_s + smc->config.beta * term2 * sgn_s);
        }
            
        default:
            /* 默认使用指数趋近律 */
            return -(smc->config.epsilon * sgn_s + smc->config.k * s);
    }
}

/**
 * @brief 初始化滑模控制器
 */
cal_error_t cal_smc_init(cal_smc_t* smc, const cal_smc_config_t* config) {
    /* 参数验证 */
    if (smc == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* 验证滑模面系数 */
    if (config->c <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* 验证趋近律参数 */
    if (config->epsilon <= (cal_real_t)0.0 || config->k < (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* 验证幂次参数 */
    if (config->reaching_law == CAL_SMC_POWER_RATE || 
        config->reaching_law == CAL_SMC_FAST_TERMINAL) {
        if (config->p <= (cal_real_t)0.0 || config->p >= (cal_real_t)1.0) {
            return CAL_ERROR_INVALID_PARAM;
        }
        if (config->reaching_law == CAL_SMC_FAST_TERMINAL) {
            if (config->q <= config->p || config->q >= (cal_real_t)1.0) {
                return CAL_ERROR_INVALID_PARAM;
            }
        }
    }
    
    /* 验证边界层厚度 */
    if (config->suppression == CAL_SMC_BOUNDARY_LAYER || 
        config->suppression == CAL_SMC_OBSERVER_BASED) {
        if (config->boundary_thickness <= (cal_real_t)0.0) {
            return CAL_ERROR_INVALID_PARAM;
        }
    }
    
    /* 验证平滑因子 */
    if (config->suppression == CAL_SMC_SMOOTH_FUNCTION) {
        if (config->smooth_factor <= (cal_real_t)0.0) {
            return CAL_ERROR_INVALID_PARAM;
        }
    }
    
    /* 验证输出限幅 */
    if (config->output_min > config->output_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* 验证采样时间 */
    if (config->sample_time <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* 复制配置参数 */
    smc->config = *config;
    
    /* 初始化状态 */
    smc->prev_error = (cal_real_t)0.0;
    smc->prev_s = (cal_real_t)0.0;
    smc->integral_s = (cal_real_t)0.0;
    
    return CAL_OK;
}

/**
 * @brief 执行滑模控制计算
 */
cal_error_t cal_smc_execute(cal_smc_t* smc, cal_real_t setpoint, 
                            cal_real_t feedback, cal_real_t* output) {
    /* 参数验证 */
    if (smc == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* 计算误差 */
    cal_real_t error = setpoint - feedback;
    
    /* 计算误差变化率（数值微分） */
    cal_real_t error_rate = (error - smc->prev_error) / smc->config.sample_time;
    
    /* 计算滑模面：s = c*e + de/dt */
    cal_real_t s = smc->config.c * error + error_rate;
    
    /* 计算趋近律控制项 */
    cal_real_t reaching_term = calculate_reaching_law(smc, s);
    
    /* 计算等效控制项（简化模型：假设一阶系统） */
    /* 对于一般系统：u_eq = (1/b) * (x_d_dot + a*x) */
    /* 这里简化为：u_eq = setpoint */
    cal_real_t u_eq = setpoint;
    
    /* 计算切换控制项 */
    /* u_sw = -(1/c) * reaching_term */
    cal_real_t u_sw = -((cal_real_t)1.0 / smc->config.c) * reaching_term;
    
    /* 总控制输出：u = u_eq + u_sw */
    cal_real_t result = u_eq + u_sw;
    
    /* 输出限幅 */
    if (result > smc->config.output_max) {
        result = smc->config.output_max;
    } else if (result < smc->config.output_min) {
        result = smc->config.output_min;
    }
    
    /* 更新状态 */
    smc->prev_error = error;
    smc->prev_s = s;
    
    *output = result;
    
    return CAL_OK;
}

/**
 * @brief 重置滑模控制器状态
 */
cal_error_t cal_smc_reset(cal_smc_t* smc) {
    /* 参数验证 */
    if (smc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* 重置状态 */
    smc->prev_error = (cal_real_t)0.0;
    smc->prev_s = (cal_real_t)0.0;
    smc->integral_s = (cal_real_t)0.0;
    
    return CAL_OK;
}

/**
 * @brief 获取当前滑模面值
 */
cal_error_t cal_smc_get_sliding_surface(const cal_smc_t* smc, cal_real_t* s) {
    /* 参数验证 */
    if (smc == NULL || s == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    *s = smc->prev_s;
    
    return CAL_OK;
}

/**
 * @brief 设置滑模面系数
 */
cal_error_t cal_smc_set_sliding_coefficient(cal_smc_t* smc, cal_real_t c) {
    /* 参数验证 */
    if (smc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (c <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    smc->config.c = c;
    
    return CAL_OK;
}

/**
 * @brief 设置趋近律参数
 */
cal_error_t cal_smc_set_reaching_params(cal_smc_t* smc, cal_real_t epsilon, cal_real_t k) {
    /* 参数验证 */
    if (smc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (epsilon <= (cal_real_t)0.0 || k < (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    smc->config.epsilon = epsilon;
    smc->config.k = k;
    
    return CAL_OK;
}

/**
 * @brief 设置边界层厚度（用于抖振抑制）
 */
cal_error_t cal_smc_set_boundary_thickness(cal_smc_t* smc, cal_real_t thickness) {
    /* 参数验证 */
    if (smc == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (thickness <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    smc->config.boundary_thickness = thickness;
    
    return CAL_OK;
}
