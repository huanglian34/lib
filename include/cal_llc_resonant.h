/**
 * @file cal_llc_resonant.h
 * @brief LLC谐振变换器控制算法
 * 
 * 本模块实现LLC谐振DC-DC变换器的控制算法，包括：
 * - 频率调制控制（Frequency Modulation Control）
 * - 电压模式控制（Voltage Mode Control）
 * - 谐振频率跟踪（Resonant Frequency Tracking）
 * - 软开关优化（Soft-Switching Optimization）
 * 
 * LLC谐振变换器特点：
 * - 通过调节开关频率控制输出电压
 * - 可实现零电压开关（ZVS）和零电流开关（ZCS）
 * - 高效率，适合宽输入电压范围
 * - 谐振网络由Lr（谐振电感）、Cr（谐振电容）、Lm（励磁电感）组成
 * 
 * 工作原理：
 * - 当开关频率 > 谐振频率：电压增益 < 1（降压）
 * - 当开关频率 = 谐振频率：电压增益 = 1（最高效率点）
 * - 当开关频率 < 谐振频率：电压增益 > 1（升压）
 * 
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_LLC_RESONANT_H
#define CAL_LLC_RESONANT_H

#ifdef _MSC_VER
#pragma execution_character_set("utf-8")
#endif

#include "cal_types.h"
#include "cal_error.h"
#include "cal_pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief LLC谐振变换器PWM输出结构
 * 
 * 定义开关频率和占空比（通常固定为50%）
 */
typedef struct {
    cal_real_t switching_freq;  /**< 开关频率 (Hz) */
    cal_real_t duty_cycle;      /**< 占空比（通常固定为0.5） */
    cal_real_t dead_time;       /**< 死区时间 (秒) */
} cal_llc_resonant_pwm_t;

/**
 * @brief LLC谐振变换器参数结构
 * 
 * 定义谐振网络的电气参数
 */
typedef struct {
    cal_real_t Lr;              /**< 谐振电感 (H) */
    cal_real_t Cr;              /**< 谐振电容 (F) */
    cal_real_t Lm;              /**< 励磁电感 (H) */
    cal_real_t n;               /**< 变压器匝比（原边/副边） */
    cal_real_t fr;              /**< 谐振频率 (Hz) */
    cal_real_t Q;               /**< 品质因数 */
    cal_real_t k;               /**< 电感比 Lm/Lr */
} cal_llc_resonant_params_t;

/**
 * @brief LLC谐振变换器电压模式控制器结构
 * 
 * 使用频率调制实现输出电压控制
 * 通过调节开关频率改变电压增益
 */
typedef struct {
    cal_pid_t voltage_pid;      /**< 电压环PID控制器 */
    cal_llc_resonant_params_t params; /**< 谐振网络参数 */
    cal_real_t v_ref;           /**< 输出电压参考值 (V) */
    cal_real_t v_in;            /**< 输入电压 (V) */
    cal_real_t v_out;           /**< 输出电压反馈 (V) */
    cal_real_t switching_freq;  /**< 当前开关频率 (Hz) */
    cal_real_t freq_min;        /**< 最小开关频率 (Hz) */
    cal_real_t freq_max;        /**< 最大开关频率 (Hz) */
    cal_real_t dead_time;       /**< 死区时间 (秒) */
    cal_real_t duty_cycle;      /**< 占空比（固定为0.5） */
    uint8_t enable_zvs;         /**< 是否启用零电压开关优化 */
    uint8_t enable_freq_tracking; /**< 是否启用谐振频率跟踪 */
} cal_llc_resonant_voltage_mode_t;

/**
 * @brief LLC谐振变换器电压模式控制器配置结构
 */
typedef struct {
    cal_pid_config_t voltage_pid_config; /**< 电压环PID配置 */
    cal_llc_resonant_params_t params; /**< 谐振网络参数 */
    cal_real_t freq_min;        /**< 最小开关频率 (Hz) */
    cal_real_t freq_max;        /**< 最大开关频率 (Hz) */
    cal_real_t dead_time;       /**< 死区时间 (秒) */
    uint8_t enable_zvs;         /**< 启用零电压开关优化 */
    uint8_t enable_freq_tracking; /**< 启用谐振频率跟踪 */
} cal_llc_resonant_voltage_mode_config_t;

/* ========== 谐振参数计算函数 ========== */

/**
 * @brief 计算LLC谐振频率
 * 
 * 谐振频率公式：fr = 1 / (2π√(Lr·Cr))
 * 
 * @param[in] Lr 谐振电感 (H)
 * @param[in] Cr 谐振电容 (F)
 * @param[out] fr 谐振频率 (Hz)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_llc_calculate_resonant_freq(
    cal_real_t Lr,
    cal_real_t Cr,
    cal_real_t* fr
);

/**
 * @brief 计算LLC品质因数
 * 
 * 品质因数公式：Q = √(Lr/Cr) / R_ac
 * 简化计算：Q = ωr·Lr / R_ac
 * 
 * @param[in] Lr 谐振电感 (H)
 * @param[in] Cr 谐振电容 (F)
 * @param[in] R_ac 等效交流负载电阻 (Ω)
 * @param[out] Q 品质因数
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_llc_calculate_quality_factor(
    cal_real_t Lr,
    cal_real_t Cr,
    cal_real_t R_ac,
    cal_real_t* Q
);

/**
 * @brief 计算LLC电感比
 * 
 * 电感比公式：k = Lm / Lr
 * 
 * @param[in] Lm 励磁电感 (H)
 * @param[in] Lr 谐振电感 (H)
 * @param[out] k 电感比
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_llc_calculate_inductance_ratio(
    cal_real_t Lm,
    cal_real_t Lr,
    cal_real_t* k
);

/**
 * @brief 计算LLC电压增益（简化模型）
 * 
 * 简化的电压增益计算，用于估算所需开关频率
 * 实际增益曲线较复杂，此处使用近似公式
 * 
 * @param[in] params 谐振网络参数
 * @param[in] fs 开关频率 (Hz)
 * @param[out] gain 电压增益（Vo/Vin）
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_llc_calculate_voltage_gain(
    const cal_llc_resonant_params_t* params,
    cal_real_t fs,
    cal_real_t* gain
);

/* ========== 电压模式控制函数 ========== */

/**
 * @brief 初始化LLC谐振变换器电压模式控制器
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] config 配置参数指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_llc_resonant_voltage_mode_init(
    cal_llc_resonant_voltage_mode_t* controller,
    const cal_llc_resonant_voltage_mode_config_t* config
);

/**
 * @brief 执行LLC谐振变换器电压模式控制
 * 
 * 根据输出电压反馈和参考值，计算开关频率。
 * 
 * 控制算法：
 * 1. 计算电压误差：e = v_ref - v_out
 * 2. PID控制器计算频率调整量
 * 3. 限幅开关频率在允许范围内
 * 4. 可选：谐振频率跟踪优化
 * 5. 生成PWM信号（固定50%占空比）
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] v_ref 输出电压参考值 (V)
 * @param[in] v_out 输出电压反馈值 (V)
 * @param[in] v_in 输入电压 (V)
 * @param[out] pwm PWM输出结构指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_llc_resonant_voltage_mode_execute(
    cal_llc_resonant_voltage_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t v_in,
    cal_llc_resonant_pwm_t* pwm
);

/**
 * @brief 重置LLC谐振变换器电压模式控制器
 * 
 * @param[in,out] controller 控制器实例指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 */
cal_error_t cal_llc_resonant_voltage_mode_reset(cal_llc_resonant_voltage_mode_t* controller);

/**
 * @brief 设置LLC谐振变换器电压模式控制器的电压参考值
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] v_ref 电压参考值 (V)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_llc_resonant_voltage_mode_set_vref(
    cal_llc_resonant_voltage_mode_t* controller,
    cal_real_t v_ref
);

/**
 * @brief 设置LLC谐振变换器的频率范围
 * 
 * @param[in,out] controller 控制器实例指针
 * @param[in] freq_min 最小开关频率 (Hz)
 * @param[in] freq_max 最大开关频率 (Hz)
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_llc_resonant_voltage_mode_set_freq_range(
    cal_llc_resonant_voltage_mode_t* controller,
    cal_real_t freq_min,
    cal_real_t freq_max
);

/* ========== PWM生成辅助函数 ========== */

/**
 * @brief 根据开关频率生成LLC谐振PWM信号
 * 
 * 生成固定50%占空比的PWM信号，包含死区时间管理
 * 
 * @param[in] switching_freq 开关频率 (Hz)
 * @param[in] dead_time 死区时间 (秒)
 * @param[out] pwm PWM输出结构指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_llc_resonant_generate_pwm(
    cal_real_t switching_freq,
    cal_real_t dead_time,
    cal_llc_resonant_pwm_t* pwm
);

#ifdef __cplusplus
}
#endif

#endif /* CAL_LLC_RESONANT_H */
