/**
 * @file cal_mtpa.h
 * @brief MTPA（最大转矩电流比）控制算法
 * 
 * 实现MTPA控制算法，用于在给定电流幅值下产生最大转矩。
 * 通过优化d轴和q轴电流的分配，最大化转矩输出，提高电机效率。
 */

#ifndef CAL_MTPA_H
#define CAL_MTPA_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief MTPA控制器配置结构
 */
typedef struct {
    cal_real_t ld;              /**< d轴电感（H） */
    cal_real_t lq;              /**< q轴电感（H） */
    cal_real_t flux_linkage;    /**< 永磁体磁链（Wb） */
} cal_mtpa_config_t;

/**
 * @brief MTPA控制器状态结构
 */
typedef struct {
    cal_real_t ld;              /**< d轴电感 */
    cal_real_t lq;              /**< q轴电感 */
    cal_real_t flux_linkage;    /**< 永磁体磁链 */
} cal_mtpa_t;

/**
 * @brief 初始化MTPA控制器
 * 
 * @param mtpa MTPA控制器实例指针
 * @param config 配置参数指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_mtpa_init(
    cal_mtpa_t* mtpa,
    const cal_mtpa_config_t* config
);

/**
 * @brief 执行MTPA控制，计算最优d轴电流参考值
 * 
 * 根据给定的q轴电流参考值，计算MTPA条件下的d轴电流参考值。
 * 
 * @param mtpa MTPA控制器实例指针
 * @param iq_ref q轴电流参考值（A）
 * @param id_ref 输出d轴电流参考值（A）
 * @return cal_error_t 错误码
 */
cal_error_t cal_mtpa_execute(
    cal_mtpa_t* mtpa,
    cal_real_t iq_ref,
    cal_real_t* id_ref
);

/**
 * @brief 重置MTPA控制器状态
 * 
 * MTPA控制器是无状态的，此函数主要用于保持API一致性。
 * 
 * @param mtpa MTPA控制器实例指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_mtpa_reset(cal_mtpa_t* mtpa);

#ifdef __cplusplus
}
#endif

#endif /* CAL_MTPA_H */
