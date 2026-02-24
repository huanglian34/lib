/**
 * @file cal_genetic_algorithm.h
 * @brief 遗传算法（Genetic Algorithm）
 * 
 * 本模块实现遗传算法用于参数优化和全局搜索。遗传算法是一种模拟自然选择和遗传机制的
 * 进化算法，通过选择、交叉和变异操作在搜索空间中寻找最优解。
 * 
 * 算法流程：
 * 1. 初始化种群：随机生成初始个体
 * 2. 适应度评估：计算每个个体的适应度值
 * 3. 选择操作：根据适应度选择优秀个体
 * 4. 交叉操作：两个父代个体交换基因产生子代
 * 5. 变异操作：以一定概率随机改变个体基因
 * 6. 重复2-5直到满足终止条件
 * 
 * 特点：
 * - 支持实数编码
 * - 支持多种选择策略（轮盘赌、锦标赛）
 * - 支持多种交叉策略（单点、两点、均匀、算术）
 * - 支持自适应变异率
 * - 支持精英保留策略
 */

#ifndef CAL_GENETIC_ALGORITHM_H
#define CAL_GENETIC_ALGORITHM_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 适应度函数类型定义
 * @param x 输入变量数组（个体基因）
 * @param n 变量维度
 * @param user_data 用户自定义数据指针
 * @return 适应度值（越大越好）
 */
typedef cal_real_t (*cal_ga_fitness_func_t)(const cal_real_t* x, uint32_t n, void* user_data);

/**
 * @brief 选择策略
 */
typedef enum {
    CAL_GA_SELECTION_ROULETTE,      /**< 轮盘赌选择 */
    CAL_GA_SELECTION_TOURNAMENT     /**< 锦标赛选择 */
} cal_ga_selection_t;

/**
 * @brief 交叉策略
 */
typedef enum {
    CAL_GA_CROSSOVER_SINGLE_POINT,  /**< 单点交叉 */
    CAL_GA_CROSSOVER_TWO_POINT,     /**< 两点交叉 */
    CAL_GA_CROSSOVER_UNIFORM,       /**< 均匀交叉 */
    CAL_GA_CROSSOVER_ARITHMETIC     /**< 算术交叉 */
} cal_ga_crossover_t;

/**
 * @brief 遗传算法配置参数
 */
typedef struct {
    uint32_t population_size;       /**< 种群大小，默认50 */
    uint32_t max_generations;       /**< 最大代数，默认100 */
    cal_real_t tolerance;           /**< 收敛容差，默认1e-6 */
    
    // 遗传操作参数
    cal_real_t crossover_rate;      /**< 交叉概率，默认0.8 */
    cal_real_t mutation_rate;       /**< 变异概率，默认0.1 */
    cal_real_t elitism_rate;        /**< 精英保留比例，默认0.1 */
    
    // 选择和交叉策略
    cal_ga_selection_t selection_type;   /**< 选择策略 */
    cal_ga_crossover_t crossover_type;   /**< 交叉策略 */
    uint32_t tournament_size;            /**< 锦标赛选择的竞争个体数，默认3 */
    
    // 自适应变异
    uint32_t adaptive_mutation;     /**< 是否使用自适应变异率，0=否，1=是 */
    cal_real_t mutation_rate_min;   /**< 最小变异率（自适应时使用），默认0.01 */
    cal_real_t mutation_rate_max;   /**< 最大变异率（自适应时使用），默认0.3 */
    
    // 边界约束
    cal_real_t* lower_bounds;       /**< 下界（维度数组） */
    cal_real_t* upper_bounds;       /**< 上界（维度数组） */
} cal_ga_config_t;

/**
 * @brief 个体结构
 */
typedef struct {
    cal_real_t* genes;              /**< 基因（变量值） */
    cal_real_t fitness;             /**< 适应度值 */
} cal_individual_t;

/**
 * @brief 遗传算法状态结构
 */
typedef struct {
    cal_ga_config_t config;         /**< 配置参数 */
    cal_ga_fitness_func_t fitness_func; /**< 适应度函数 */
    void* user_data;                /**< 用户自定义数据 */
    
    uint32_t dimension;             /**< 变量维度 */
    cal_individual_t* population;   /**< 当前种群 */
    cal_individual_t* offspring;    /**< 子代种群 */
    
    cal_real_t* fitness_sum;        /**< 适应度累积和（用于轮盘赌选择） */
    cal_real_t best_fitness;        /**< 当前最优适应度 */
    cal_real_t* best_individual;    /**< 当前最优个体 */
    
    uint32_t generation;            /**< 当前代数 */
    cal_real_t current_mutation_rate; /**< 当前变异率 */
    uint32_t stagnation_count;      /**< 停滞代数计数 */
} cal_ga_t;

/**
 * @brief 遗传算法优化结果
 */
typedef struct {
    cal_real_t* x_optimal;          /**< 最优解 */
    cal_real_t f_optimal;           /**< 最优适应度值 */
    uint32_t generations;           /**< 实际迭代代数 */
    cal_error_t status;             /**< 优化状态 */
} cal_ga_result_t;

/**
 * @brief 初始化遗传算法
 * 
 * @param ga 遗传算法状态结构指针
 * @param config 配置参数
 * @param fitness_func 适应度函数
 * @param dimension 变量维度
 * @param user_data 用户自定义数据指针（可选）
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 *         - CAL_ERROR_INVALID_PARAM: 无效参数
 */
cal_error_t cal_genetic_algorithm_init(
    cal_ga_t* ga,
    const cal_ga_config_t* config,
    cal_ga_fitness_func_t fitness_func,
    uint32_t dimension,
    void* user_data
);

/**
 * @brief 执行遗传算法优化
 * 
 * @param ga 遗传算法状态结构指针
 * @param result 优化结果（由调用者分配空间）
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_genetic_algorithm_optimize(
    cal_ga_t* ga,
    cal_ga_result_t* result
);

/**
 * @brief 执行单代遗传算法迭代
 * 
 * @param ga 遗传算法状态结构指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_genetic_algorithm_step(cal_ga_t* ga);

/**
 * @brief 重置遗传算法状态
 * 
 * 重置代数计数器、种群和最优解，但保留配置参数和适应度函数。
 * 允许使用相同的配置重新开始优化。
 * 
 * @param ga 遗传算法状态结构指针
 * @return cal_error_t 错误码
 *         - CAL_OK: 成功
 *         - CAL_ERROR_NULL_POINTER: 空指针错误
 */
cal_error_t cal_genetic_algorithm_reset(cal_ga_t* ga);

/**
 * @brief 释放遗传算法资源
 * 
 * @param ga 遗传算法状态结构指针
 */
void cal_genetic_algorithm_free(cal_ga_t* ga);

/**
 * @brief 获取默认配置参数
 * 
 * @param config 配置参数指针
 * @param dimension 变量维度
 */
void cal_genetic_algorithm_default_config(cal_ga_config_t* config, uint32_t dimension);

/**
 * @brief 初始化种群
 * 
 * @param ga 遗传算法状态结构指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_genetic_algorithm_init_population(cal_ga_t* ga);

/**
 * @brief 评估种群适应度
 * 
 * @param ga 遗传算法状态结构指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_genetic_algorithm_evaluate_fitness(cal_ga_t* ga);

/**
 * @brief 选择操作
 * 
 * @param ga 遗传算法状态结构指针
 * @return 选中的个体索引
 */
uint32_t cal_genetic_algorithm_selection(cal_ga_t* ga);

/**
 * @brief 交叉操作
 * 
 * @param ga 遗传算法状态结构指针
 * @param parent1_idx 父代1索引
 * @param parent2_idx 父代2索引
 * @param child1 子代1指针
 * @param child2 子代2指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_genetic_algorithm_crossover(
    cal_ga_t* ga,
    uint32_t parent1_idx,
    uint32_t parent2_idx,
    cal_individual_t* child1,
    cal_individual_t* child2
);

/**
 * @brief 变异操作
 * 
 * @param ga 遗传算法状态结构指针
 * @param individual 个体指针
 * @return cal_error_t 错误码
 */
cal_error_t cal_genetic_algorithm_mutation(cal_ga_t* ga, cal_individual_t* individual);

/**
 * @brief 更新变异率（自适应）
 * 
 * @param ga 遗传算法状态结构指针
 */
void cal_genetic_algorithm_update_mutation_rate(cal_ga_t* ga);

/**
 * @brief 生成[0,1]之间的随机数
 * 
 * @return cal_real_t 随机数
 */
cal_real_t cal_ga_random(void);

#ifdef __cplusplus
}
#endif

#endif // CAL_GENETIC_ALGORITHM_H
