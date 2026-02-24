/**
 * @file cal_particle_swarm.h
 * @brief 粒子群优化算法
 * 
 * 本模块实现粒子群优化（Particle Swarm Optimization, PSO）算法，
 * 用于求解无约束优化问题。PSO是一种基于群体智能的随机优化算法，
 * 灵感来源于鸟群觅食行为。
 * 
 * 算法原理：
 * 速度更新：v_{i,d}(t+1) = w*v_{i,d}(t) + c1*r1*(pbest_{i,d} - x_{i,d}(t)) + c2*r2*(gbest_d - x_{i,d}(t))
 * 位置更新：x_{i,d}(t+1) = x_{i,d}(t) + v_{i,d}(t+1)
 * 
 * 其中：
 * - x_{i,d}(t) 是第i个粒子在第d维的位置
 * - v_{i,d}(t) 是第i个粒子在第d维的速度
 * - pbest_{i,d} 是第i个粒子的历史最优位置
 * - gbest_d 是全局最优位置
 * - w 是惯性权重
 * - c1, c2 是学习因子（认知和社会参数）
 * - r1, r2 是[0,1]之间的随机数
 */

#ifndef CAL_PARTICLE_SWARM_H
#define CAL_PARTICLE_SWARM_H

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
typedef cal_real_t (*cal_pso_objective_func_t)(const cal_real_t* x, uint32_t n, void* user_data);

/**
 * @brief 惯性权重策略
 */
typedef enum {
    CAL_PSO_INERTIA_CONSTANT,       /**< 恒定惯性权重 */
    CAL_PSO_INERTIA_LINEAR_DECREASE /**< 线性递减惯性权重 */
} cal_pso_inertia_strategy_t;

/**
 * @brief 粒子群优化配置参数
 */
typedef struct {
    uint32_t num_particles;             /**< 粒子数量，默认30 */
    uint32_t max_iterations;            /**< 最大迭代次数，默认100 */
    cal_real_t tolerance;               /**< 收敛容差，默认1e-6 */
    
    // PSO参数
    cal_real_t inertia_weight;          /**< 惯性权重w，默认0.7 */
    cal_real_t cognitive_coeff;         /**< 认知系数c1，默认1.5 */
    cal_real_t social_coeff;            /**< 社会系数c2，默认1.5 */
    
    // 惯性权重策略
    cal_pso_inertia_strategy_t inertia_strategy; /**< 惯性权重策略 */
    cal_real_t inertia_weight_max;      /**< 最大惯性权重（线性递减时使用），默认0.9 */
    cal_real_t inertia_weight_min;      /**< 最小惯性权重（线性递减时使用），默认0.4 */
    
    // 速度限制
    cal_real_t velocity_max;            /**< 最大速度（相对于搜索空间），默认0.2 */
    
    // 边界处理
    cal_real_t* lower_bounds;           /**< 下界（维度数组） */
    cal_real_t* upper_bounds;           /**< 上界（维度数组） */
} cal_pso_config_t;

/**
 * @brief 粒子结构
 */
typedef struct {
    cal_real_t* position;               /**< 当前位置 */
    cal_real_t* velocity;               /**< 当前速度 */
    cal_real_t* pbest_position;         /**< 个体历史最优位置 */
    cal_real_t pbest_value;             /**< 个体历史最优值 */
    cal_real_t current_value;           /**< 当前目标函数值 */
} cal_particle_t;

/**
 * @brief 粒子群优化状态结构
 */
typedef struct {
    cal_pso_config_t config;            /**< 配置参数 */
    cal_pso_objective_func_t objective; /**< 目标函数 */
    void* user_data;                    /**< 用户自定义数据 */
    
    uint32_t dimension;                 /**< 变量维度 */
    cal_particle_t* particles;          /**< 粒子数组 */
    
    cal_real_t* gbest_position;         /**< 全局最优位置 */
    cal_real_t gbest_value;             /**< 全局最优值 */
    
    uint32_t iteration;                 /**< 当前迭代次数 */
    cal_real_t current_inertia;         /**< 当前惯性权重 */
} cal_pso_t;

/**
 * @brief 粒子群优化结果
 */
typedef struct {
    cal_real_t* x_optimal;              /**< 最优解 */
    cal_real_t f_optimal;               /**< 最优目标函数值 */
    uint32_t iterations;                /**< 实际迭代次数 */
    cal_error_t status;                 /**< 优化状态 */
} cal_pso_result_t;

/**
 * @brief 初始化粒子群优化器
 * 
 * @param pso 粒子群状态结构指针
 * @param config 配置参数
 * @param objective 目标函数
 * @param dimension 变量维度
 * @param user_data 用户自定义数据指针（可选）
 * @return cal_error_t 错误码
 */
cal_error_t cal_particle_swarm_init(
    cal_pso_t* pso,
    const cal_pso_config_t* config,
    cal_pso_objective_func_t objective,
    uint32_t dimension,
    void* user_data
);

/**
 * @brief 执行粒子群优化
 * 
 * @param pso 粒子群状态结构指针
 * @param result 优化结果（由调用者分配空间）
 * @return cal_error_t 错误码
 */
cal_error_t cal_particle_swarm_optimize(
    cal_pso_t* pso,
    cal_pso_result_t* result
);

/**
 * @brief 执行单次粒子群迭代
 * 
 * @param pso 粒子群状态结构指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_particle_swarm_step(cal_pso_t* pso);

/**
 * @brief 重置粒子群优化器状态
 * 
 * 重置迭代计数器、粒子位置和速度，但保留配置参数和目标函数。
 * 允许使用相同的配置重新开始优化。
 * 
 * @param pso 粒子群状态结构指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_particle_swarm_reset(cal_pso_t* pso);

/**
 * @brief 释放粒子群优化器资源
 * 
 * @param pso 粒子群状态结构指针
 */
void cal_particle_swarm_free(cal_pso_t* pso);

/**
 * @brief 获取默认配置参数
 * 
 * @param config 配置参数指针
 * @param dimension 变量维度
 */
void cal_particle_swarm_default_config(cal_pso_config_t* config, uint32_t dimension);

/**
 * @brief 初始化粒子位置和速度
 * 
 * @param pso 粒子群状态结构指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_particle_swarm_init_particles(cal_pso_t* pso);

/**
 * @brief 更新粒子速度
 * 
 * @param pso 粒子群状态结构指针
 * @param particle_idx 粒子索引
 * @return cal_error_t 错误码
 */
cal_error_t cal_particle_swarm_update_velocity(cal_pso_t* pso, uint32_t particle_idx);

/**
 * @brief 更新粒子位置
 * 
 * @param pso 粒子群状态结构指针
 * @param particle_idx 粒子索引
 * @return cal_error_t 错误码
 */
cal_error_t cal_particle_swarm_update_position(cal_pso_t* pso, uint32_t particle_idx);

/**
 * @brief 更新惯性权重
 * 
 * @param pso 粒子群状态结构指针
 */
void cal_particle_swarm_update_inertia(cal_pso_t* pso);

/**
 * @brief 生成[0,1]之间的随机数
 * 
 * @return cal_real_t 随机数
 */
cal_real_t cal_pso_random(void);

#ifdef __cplusplus
}
#endif

#endif // CAL_PARTICLE_SWARM_H
