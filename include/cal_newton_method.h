/**
 * @file cal_newton_method.h
 * @brief 牛顿法优化算法
 * 
 * 本模块实现牛顿法优化算法，用于求解无约束优化问题。
 * 牛顿法使用二阶导数信息（Hessian矩阵），相比梯度下降具有更快的收敛速度。
 * 
 * 算法原理：
 * x_{k+1} = x_k - H^{-1}(x_k) * ∇f(x_k)
 * 其中：
 * - x_k 是当前迭代点
 * - H(x_k) 是Hessian矩阵（二阶导数矩阵）
 * - ∇f(x_k) 是目标函数在 x_k 处的梯度
 * 
 * 实际实现中，我们求解线性方程组：
 * H(x_k) * d = -∇f(x_k)
 * 然后更新：x_{k+1} = x_k + d
 */

#ifndef CAL_NEWTON_METHOD_H
#define CAL_NEWTON_METHOD_H

#include "cal_types.h"
#include "cal_error.h"
#include "cal_matrix.h"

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
typedef cal_real_t (*cal_newton_objective_func_t)(const cal_real_t* x, uint32_t n, void* user_data);

/**
 * @brief 梯度函数类型定义
 * @param x 输入变量数组
 * @param n 变量维度
 * @param gradient 输出梯度数组（由调用者分配空间）
 * @param user_data 用户自定义数据指针
 */
typedef void (*cal_newton_gradient_func_t)(const cal_real_t* x, uint32_t n, cal_real_t* gradient, void* user_data);

/**
 * @brief Hessian矩阵函数类型定义
 * @param x 输入变量数组
 * @param n 变量维度
 * @param hessian 输出Hessian矩阵（n×n，行主序存储，由调用者分配空间）
 * @param user_data 用户自定义数据指针
 */
typedef void (*cal_newton_hessian_func_t)(const cal_real_t* x, uint32_t n, cal_real_t* hessian, void* user_data);

/**
 * @brief 牛顿法配置参数
 */
typedef struct {
    cal_real_t tolerance;               /**< 收敛容差，默认1e-6 */
    uint32_t max_iterations;            /**< 最大迭代次数，默认100 */
    cal_real_t step_size;               /**< 步长因子（用于阻尼牛顿法），默认1.0 */
    uint8_t use_damping;                /**< 是否使用阻尼（线搜索），默认0 */
    cal_real_t damping_factor;          /**< 阻尼因子，默认0.5 */
    uint32_t max_damping_iter;          /**< 最大阻尼迭代次数，默认10 */
} cal_newton_config_t;

/**
 * @brief 牛顿法状态结构
 */
typedef struct {
    cal_newton_config_t config;         /**< 配置参数 */
    cal_newton_objective_func_t objective; /**< 目标函数 */
    cal_newton_gradient_func_t gradient;   /**< 梯度函数 */
    cal_newton_hessian_func_t hessian;     /**< Hessian矩阵函数 */
    void* user_data;                    /**< 用户自定义数据 */
    
    uint32_t dimension;                 /**< 变量维度 */
    cal_real_t* x_current;              /**< 当前迭代点 */
    cal_real_t* gradient_current;       /**< 当前梯度 */
    cal_real_t* hessian_current;        /**< 当前Hessian矩阵（n×n） */
    cal_real_t* direction;              /**< 牛顿方向 */
    cal_real_t current_value;           /**< 当前目标函数值 */
    
    uint32_t iteration;                 /**< 当前迭代次数 */
    cal_real_t gradient_norm;           /**< 梯度范数 */
} cal_newton_t;

/**
 * @brief 牛顿法优化结果
 */
typedef struct {
    cal_real_t* x_optimal;              /**< 最优解 */
    cal_real_t f_optimal;               /**< 最优目标函数值 */
    uint32_t iterations;                /**< 实际迭代次数 */
    cal_real_t gradient_norm;           /**< 最终梯度范数 */
    cal_error_t status;                 /**< 优化状态 */
} cal_newton_result_t;

/**
 * @brief 初始化牛顿法优化器
 * 
 * @param newton 牛顿法状态结构指针
 * @param config 配置参数
 * @param objective 目标函数
 * @param gradient 梯度函数
 * @param hessian Hessian矩阵函数
 * @param dimension 变量维度
 * @param user_data 用户自定义数据指针（可选）
 * @return cal_error_t 错误码
 */
cal_error_t cal_newton_method_init(
    cal_newton_t* newton,
    const cal_newton_config_t* config,
    cal_newton_objective_func_t objective,
    cal_newton_gradient_func_t gradient,
    cal_newton_hessian_func_t hessian,
    uint32_t dimension,
    void* user_data
);

/**
 * @brief 执行牛顿法优化
 * 
 * @param newton 牛顿法状态结构指针
 * @param x0 初始点
 * @param result 优化结果（由调用者分配空间）
 * @return cal_error_t 错误码
 */
cal_error_t cal_newton_method_optimize(
    cal_newton_t* newton,
    const cal_real_t* x0,
    cal_newton_result_t* result
);

/**
 * @brief 执行单次牛顿法迭代
 * 
 * @param newton 牛顿法状态结构指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_newton_method_step(cal_newton_t* newton);

/**
 * @brief 重置牛顿法优化器状态
 * 
 * 重置迭代计数器和内部状态，但保留配置参数和目标函数。
 * 允许使用相同的配置重新开始优化。
 * 
 * @param newton 牛顿法状态结构指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_newton_method_reset(cal_newton_t* newton);

/**
 * @brief 释放牛顿法优化器资源
 * 
 * @param newton 牛顿法状态结构指针
 */
void cal_newton_method_free(cal_newton_t* newton);

/**
 * @brief 获取默认配置参数
 * 
 * @param config 配置参数指针
 */
void cal_newton_method_default_config(cal_newton_config_t* config);

/**
 * @brief 计算梯度范数（L2范数）
 * 
 * @param gradient 梯度数组
 * @param n 维度
 * @return cal_real_t 梯度范数
 */
cal_real_t cal_newton_gradient_norm(const cal_real_t* gradient, uint32_t n);

/**
 * @brief 求解牛顿方程：H * d = -g
 * 
 * 使用LU分解求解线性方程组
 * 
 * @param hessian Hessian矩阵（n×n，行主序）
 * @param gradient 梯度向量
 * @param direction 输出牛顿方向（由调用者分配空间）
 * @param n 维度
 * @return cal_error_t 错误码
 */
cal_error_t cal_newton_solve_direction(
    const cal_real_t* hessian,
    const cal_real_t* gradient,
    cal_real_t* direction,
    uint32_t n
);

/**
 * @brief 阻尼线搜索
 * 
 * 在牛顿方向上进行线搜索，确保目标函数值下降
 * 
 * @param newton 牛顿法状态结构指针
 * @param direction 搜索方向
 * @return cal_real_t 选择的步长
 */
cal_real_t cal_newton_damping_line_search(
    cal_newton_t* newton,
    const cal_real_t* direction
);

#ifdef __cplusplus
}
#endif

#endif // CAL_NEWTON_METHOD_H
