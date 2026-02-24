/**
 * @file cal_mtpa.c
 * @brief MTPA（最大转矩电流比）控制算法实现
 */

#include "cal_mtpa.h"
#include "cal_math.h"
#include <math.h>

cal_error_t cal_mtpa_init(
    cal_mtpa_t* mtpa,
    const cal_mtpa_config_t* config
) {
    if (mtpa == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->ld <= 0.0 || config->lq <= 0.0 || config->flux_linkage <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    mtpa->ld = config->ld;
    mtpa->lq = config->lq;
    mtpa->flux_linkage = config->flux_linkage;
    
    return CAL_OK;
}

cal_error_t cal_mtpa_execute(
    cal_mtpa_t* mtpa,
    cal_real_t iq_ref,
    cal_real_t* id_ref
) {
    if (mtpa == NULL || id_ref == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // MTPA条件推导：
    // 转矩方程：T = 1.5 * p * [flux_linkage * iq + (Ld - Lq) * id * iq]
    // MTPA条件：dT/did = 0
    // 得到：flux_linkage + (Ld - Lq) * id = 0
    // 但这只适用于凸极电机（Ld != Lq）
    
    cal_real_t ld_lq_diff = mtpa->ld - mtpa->lq;
    
    // 对于表贴式永磁同步电机（Ld ≈ Lq），MTPA条件下id = 0
    if (cal_abs(ld_lq_diff) < 1e-6) {
        *id_ref = 0.0;
        return CAL_OK;
    }
    
    // 对于内置式永磁同步电机（Ld < Lq），使用MTPA公式
    // MTPA轨迹：id = -flux_linkage / (2 * (Lq - Ld)) + sqrt((flux_linkage / (2 * (Lq - Ld)))^2 + iq^2)
    // 简化形式：id = -flux_linkage / (4 * (Lq - Ld)) * (1 - sqrt(1 + (4 * (Lq - Ld) * iq / flux_linkage)^2))
    
    // 使用简化的MTPA公式（适用于大多数IPMSM）
    cal_real_t k = mtpa->flux_linkage / ((cal_real_t)2.0 * (mtpa->lq - mtpa->ld));
    
    // 计算MTPA条件下的id
    cal_real_t term = k * k + iq_ref * iq_ref;
    *id_ref = -k + cal_sqrt(term);
    
    // 对于大多数IPMSM，id应该是负值或零
    if (*id_ref > 0.0) {
        *id_ref = 0.0;
    }
    
    return CAL_OK;
}

cal_error_t cal_mtpa_reset(cal_mtpa_t* mtpa) {
    if (mtpa == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // MTPA控制器是无状态的，此函数主要用于保持API一致性
    // 无需执行任何操作
    
    return CAL_OK;
}
