/**
 * @file cal_soft_start.c
 * @brief 软启动算法实现
 */

#ifdef _MSC_VER
#pragma execution_character_set("utf-8")
#endif

#include "cal_soft_start.h"
#include "cal_math.h"
#include <string.h>

cal_error_t cal_soft_start_init(
    cal_soft_start_t* soft_start,
    const cal_soft_start_config_t* config
)
{
    // 参数验证
    if (soft_start == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 验证启动时间和采样时间为正
    if (config->startup_time <= 0.0 || config->sample_time <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证采样时间不能大于启动时间
    if (config->sample_time > config->startup_time) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 初始化软启动控制器
    soft_start->v_target = 0.0;
    soft_start->v_current = 0.0;
    soft_start->sample_time = config->sample_time;
    soft_start->ramp_rate = 0.0;  // 将在begin时计算
    soft_start->v_step = 0.0;
    soft_start->state = CAL_SOFT_START_IDLE;
    
    // 注意：ramp_rate将在cal_soft_start_begin中根据v_target计算
    // 这里我们存储startup_time用于后续计算
    // 使用v_step临时存储startup_time（这是一个技巧，避免增加结构体成员）
    // 实际上我们应该在begin时计算ramp_rate = v_target / startup_time
    
    // 为了正确实现，我们需要在begin时知道startup_time
    // 最简单的方法是在这里预先计算单位电压的斜坡速率
    soft_start->ramp_rate = (cal_real_t)(1.0 / config->startup_time);  // V/s per volt
    
    return CAL_OK;
}

cal_error_t cal_soft_start_begin(
    cal_soft_start_t* soft_start,
    cal_real_t v_target
)
{
    // 参数验证
    if (soft_start == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 验证目标电压为非负
    if (v_target < 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 设置目标电压
    soft_start->v_target = v_target;
    
    // 计算实际斜坡速率：v_target / startup_time
    // ramp_rate在init时存储的是1/startup_time，现在乘以v_target
    cal_real_t actual_ramp_rate = soft_start->ramp_rate * v_target;
    
    // 计算每次采样的电压增量
    soft_start->v_step = actual_ramp_rate * soft_start->sample_time;
    
    // 重置当前电压为0
    soft_start->v_current = 0.0;
    
    // 切换到RAMPING状态
    soft_start->state = CAL_SOFT_START_RAMPING;
    
    return CAL_OK;
}

cal_error_t cal_soft_start_execute(
    cal_soft_start_t* soft_start,
    cal_real_t* v_ref
)
{
    // 参数验证
    if (soft_start == NULL || v_ref == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 根据状态执行相应操作
    switch (soft_start->state) {
        case CAL_SOFT_START_IDLE:
            // 空闲状态，输出0
            soft_start->v_current = 0.0;
            break;
            
        case CAL_SOFT_START_RAMPING:
            // 斜坡上升中，增加电压参考值
            soft_start->v_current += soft_start->v_step;
            
            // 检查是否达到目标电压
            if (soft_start->v_current >= soft_start->v_target) {
                soft_start->v_current = soft_start->v_target;
                soft_start->state = CAL_SOFT_START_COMPLETED;
            }
            break;
            
        case CAL_SOFT_START_COMPLETED:
            // 启动完成，保持目标电压
            soft_start->v_current = soft_start->v_target;
            break;
            
        default:
            // 未知状态，重置为IDLE
            soft_start->state = CAL_SOFT_START_IDLE;
            soft_start->v_current = 0.0;
            break;
    }
    
    // 输出当前电压参考值
    *v_ref = soft_start->v_current;
    
    return CAL_OK;
}

uint8_t cal_soft_start_is_completed(const cal_soft_start_t* soft_start)
{
    if (soft_start == NULL) {
        return 0;
    }
    
    return (soft_start->state == CAL_SOFT_START_COMPLETED) ? 1 : 0;
}

cal_error_t cal_soft_start_reset(cal_soft_start_t* soft_start)
{
    if (soft_start == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 重置到IDLE状态
    soft_start->state = CAL_SOFT_START_IDLE;
    soft_start->v_current = 0.0;
    soft_start->v_target = 0.0;
    
    return CAL_OK;
}

cal_error_t cal_soft_start_abort(cal_soft_start_t* soft_start)
{
    if (soft_start == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 如果正在RAMPING，切换到COMPLETED状态并保持当前电压
    if (soft_start->state == CAL_SOFT_START_RAMPING) {
        soft_start->state = CAL_SOFT_START_COMPLETED;
        soft_start->v_target = soft_start->v_current;
    }
    
    return CAL_OK;
}
