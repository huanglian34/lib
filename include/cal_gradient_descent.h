/**
 * @file cal_gradient_descent.h
 * @brief 梯度下降优化算法
 * 
 * 本模块实现梯度下降算法，用于求解无约束优化问题。
 * 支持固定步长和自适应步长（线搜索）两种模式。
 * 
 * 算法原理：
 * x_{k+1} = x_k - α * ∇f(x_k)
 * 其中：
 * - x_k 是当前迭代点
 * - α 是步长（学习率）
 * - ∇f(x_k) 是目标函数在 x_k 处的梯度
 */

#ifndef CAL_GRADIENT_DESCENT_H
#define CAL_GRADIENT_DESCENT_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 目标函数类型定义
 * @param x 输入变量数组
 * @param n 变量维度
 * @param user_data 用户自定义数据指针
 * @return 目标函数值
 */
typedef cal_real_t (*cal_objective_func_t)(const cal_real_t* x, uint32_t n, void* user_data);

/**
 * @brief 梯度函数类型定义
 * @param x 输入变量数组
 * @param n 变量维度
 * @param gradient 输出梯度数组（由调用者分配空间）
 * @param user_data 用户自定义数据指针
 */
typedef void (*cal_gradient_func_t)(const cal_real_t* x, uint32_t n, cal_real_t* gradient, void* user_data);

/**
 * @brief 步长选择策略
 */
typedef enum {
    CAL_GD_STEP_FIXED,          /**< 固定步长 */
    CAL_GD_STEP_BACKTRACKING,   /**< 回溯线搜索（Armijo准则） */
    CAL_GD_STEP_GOLDEN_SECTION  /**< 黄金分割搜索 */
} cal_gd_step_strategy_t;

/**
 * @brief 梯度下降配置参数
 */
typedef struct {
    cal_real_t initial_step_size;       /**< 初始步长（学习率），默认0.01 */
    cal_real_t tolerance;               /**< 收敛容差，默认1e-6 */
    uint32_t max_iterations;            /**< 最大迭代次数，默认1000 */
    cal_gd_step_strategy_t step_strategy; /**< 步长选择策略 */
    
    // 回溯线搜索参数
    cal_real_t armijo_c;                /**< Armijo常数，默认0.5 */
    cal_real_t backtrack_factor;        /**< 回溯因子，默认0.5 */
    uint32_t max_backtrack_iter;        /**< 最大回溯次数，默认20 */
    
    // 黄金分割搜索参数
    cal_real_t golden_section_tol;      /**< 黄金分割搜索容差，默认1e-4 */
    uint32_t max_golden_iter;           /**< 黄金分割最大迭代次数，默认20 */
} cal_gd_config_t;

/**
 * @brief 梯度下降状态结构
 */
typedef struct {
    cal_gd_config_t config;             /**< 配置参数 */
    cal_objective_func_t objective;     /**< 目标函数 */
    cal_gradient_func_t gradient;       /**< 梯度函数 */
    void* user_data;                    /**< 用户自定义数据 */
    
    uint32_t dimension;                 /**< 变量维度 */
    cal_real_t* x_current;              /**< 当前迭代点 */
    cal_real_t* gradient_current;       /**< 当前梯度 */
    cal_real_t current_value;           /**< 当前目标函数值 */
    
    uint32_t iteration;                 /**< 当前迭代次数 */
    cal_real_t gradient_norm;           /**< 梯度范数 */
    cal_real_t step_size;               /**< 当前步长 */
} cal_gd_t;

/**
 * @brief 梯度下降结果
 */
typedef struct {
    cal_real_t* x_optimal;              /**< 最优解 */
    cal_real_t f_optimal;               /**< 最优目标函数值 */
    uint32_t iterations;                /**< 实际迭代次数 */
    cal_real_t gradient_norm;           /**< 最终梯度范数 */
    cal_error_t status;                 /**< 优化状态 */
} cal_gd_result_t;

/**
 * @brief 初始化梯度下降优化器
 * 
 * @param gd 梯度下降状态结构指针
 * @param config 配置参数
 * @param objective 目标函数
 * @param gradient 梯度函数
 * @param dimension 变量维度
 * @param user_data 用户自定义数据指针（可选）
 * @return cal_error_t 错误码
 */
cal_error_t cal_gradient_descent_init(
    cal_gd_t* gd,
    const cal_gd_config_t* config,
    cal_objective_func_t objective,
    cal_gradient_func_t gradient,
    uint32_t dimension,
    void* user_data
);

/**
 * @brief 执行梯度下降优化
 * 
 * @param gd 梯度下降状态结构指针
 * @param x0 初始点
 * @param result 优化结果（由调用者分配空间）
 * @return cal_error_t 错误码
 */
cal_error_t cal_gradient_descent_optimize(
    cal_gd_t* gd,
    const cal_real_t* x0,
    cal_gd_result_t* result
);

/**
 * @brief 执行单次梯度下降迭代
 * 
 * @param gd 梯度下降状态结构指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_gradient_descent_step(cal_gd_t* gd);

/**
 * @brief 重置梯度下降优化器状态
 * 
 * 重置迭代计数器和内部状态，但保留配置参数和目标函数。
 * 允许使用相同的配置重新开始优化。
 * 
 * @param gd 梯度下降状态结构指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_gradient_descent_reset(cal_gd_t* gd);

/**
 * @brief 释放梯度下降优化器资源
 * 
 * @param gd 梯度下降状态结构指针
 */
void cal_gradient_descent_free(cal_gd_t* gd);

/**
 * @brief 获取默认配置参数
 * 
 * @param config 配置参数指针
 */
void cal_gradient_descent_default_config(cal_gd_config_t* config);

/**
 * @brief 计算梯度范数（L2范数）
 * 
 * @param gradient 梯度数组
 * @param n 维度
 * @return cal_real_t 梯度范数
 */
cal_real_t cal_gradient_norm(const cal_real_t* gradient, uint32_t n);

/**
 * @brief 回溯线搜索（Armijo准则）
 * 
 * @param gd 梯度下降状态结构指针
 * @param direction 搜索方向（通常是负梯度方向）
 * @param initial_step 初始步长
 * @return cal_real_t 选择的步长
 */
cal_real_t cal_backtracking_line_search(
    cal_gd_t* gd,
    const cal_real_t* direction,
    cal_real_t initial_step
);

/**
 * @brief 黄金分割搜索
 * 
 * @param gd 梯度下降状态结构指针
 * @param direction 搜索方向
 * @param max_step 最大步长
 * @return cal_real_t 选择的步长
 */
cal_real_t cal_golden_section_search(
    cal_gd_t* gd,
    const cal_real_t* direction,
    cal_real_t max_step
);

#ifdef __cplusplus
}
#endif

#endif // CAL_GRADIENT_DESCENT_H
