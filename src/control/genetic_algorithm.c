/**
 * @file genetic_algorithm.c
 * @brief 遗传算法实现
 * 
 * 本文件实现遗传算法的核心功能，包括种群初始化、适应度评估、
 * 选择、交叉、变异等操作。
 */

#include "cal_genetic_algorithm.h"
#include "cal_math.h"
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>

/**
 * @brief 生成[0,1]之间的随机数
 */
cal_real_t cal_ga_random(void) {
    return (cal_real_t)rand() / (cal_real_t)RAND_MAX;
}

/**
 * @brief 生成指定范围内的随机数
 */
static cal_real_t random_range(cal_real_t min, cal_real_t max) {
    return min + cal_ga_random() * (max - min);
}

/**
 * @brief 将值限制在边界内
 */
static cal_real_t clamp(cal_real_t value, cal_real_t min, cal_real_t max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

/**
 * @brief 获取默认配置参数
 */
void cal_genetic_algorithm_default_config(cal_ga_config_t* config, uint32_t dimension) {
    (void)dimension;  // 未使用参数
    if (config == NULL) return;
    
    config->population_size = 50;
    config->max_generations = 100;
    config->tolerance = (cal_real_t)1e-6;
    
    config->crossover_rate = (cal_real_t)0.8;
    config->mutation_rate = (cal_real_t)0.1;
    config->elitism_rate = (cal_real_t)0.1;
    
    config->selection_type = CAL_GA_SELECTION_TOURNAMENT;
    config->crossover_type = CAL_GA_CROSSOVER_ARITHMETIC;
    config->tournament_size = 3;
    
    config->adaptive_mutation = 1;
    config->mutation_rate_min = (cal_real_t)0.01;
    config->mutation_rate_max = (cal_real_t)0.3;
    
    config->lower_bounds = NULL;
    config->upper_bounds = NULL;
}

/**
 * @brief 分配个体内存
 */
static cal_error_t allocate_individual(cal_individual_t* individual, uint32_t dimension) {
    individual->genes = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    if (individual->genes == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    individual->fitness = (cal_real_t)0.0;
    return CAL_OK;
}

/**
 * @brief 释放个体内存
 */
static void free_individual(cal_individual_t* individual) {
    if (individual != NULL && individual->genes != NULL) {
        free(individual->genes);
        individual->genes = NULL;
    }
}

/**
 * @brief 复制个体
 */
static void copy_individual(cal_individual_t* dest, const cal_individual_t* src, uint32_t dimension) {
    memcpy(dest->genes, src->genes, dimension * sizeof(cal_real_t));
    dest->fitness = src->fitness;
}

/**
 * @brief 初始化遗传算法
 */
cal_error_t cal_genetic_algorithm_init(
    cal_ga_t* ga,
    const cal_ga_config_t* config,
    cal_ga_fitness_func_t fitness_func,
    uint32_t dimension,
    void* user_data
) {
    if (ga == NULL || config == NULL || fitness_func == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (dimension == 0 || config->population_size == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->crossover_rate < (cal_real_t)0.0 || config->crossover_rate > (cal_real_t)1.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->mutation_rate < (cal_real_t)0.0 || config->mutation_rate > (cal_real_t)1.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 复制配置
    memcpy(&ga->config, config, sizeof(cal_ga_config_t));
    ga->fitness_func = fitness_func;
    ga->user_data = user_data;
    ga->dimension = dimension;
    
    // 分配种群内存
    ga->population = (cal_individual_t*)malloc(config->population_size * sizeof(cal_individual_t));
    ga->offspring = (cal_individual_t*)malloc(config->population_size * sizeof(cal_individual_t));
    ga->fitness_sum = (cal_real_t*)malloc(config->population_size * sizeof(cal_real_t));
    ga->best_individual = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    
    if (ga->population == NULL || ga->offspring == NULL || 
        ga->fitness_sum == NULL || ga->best_individual == NULL) {
        cal_genetic_algorithm_free(ga);
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 为每个个体分配基因内存
    for (uint32_t i = 0; i < config->population_size; i++) {
        if (allocate_individual(&ga->population[i], dimension) != CAL_OK ||
            allocate_individual(&ga->offspring[i], dimension) != CAL_OK) {
            cal_genetic_algorithm_free(ga);
            return CAL_ERROR_NULL_POINTER;
        }
    }
    
    // 初始化状态
    ga->generation = 0;
    ga->best_fitness = (cal_real_t)-1e30;
    ga->current_mutation_rate = config->mutation_rate;
    ga->stagnation_count = 0;
    
    // 初始化随机数生成器
    srand((unsigned int)time(NULL));
    
    // 初始化种群
    return cal_genetic_algorithm_init_population(ga);
}

/**
 * @brief 初始化种群
 */
cal_error_t cal_genetic_algorithm_init_population(cal_ga_t* ga) {
    if (ga == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    for (uint32_t i = 0; i < ga->config.population_size; i++) {
        for (uint32_t j = 0; j < ga->dimension; j++) {
            if (ga->config.lower_bounds != NULL && ga->config.upper_bounds != NULL) {
                ga->population[i].genes[j] = random_range(
                    ga->config.lower_bounds[j],
                    ga->config.upper_bounds[j]
                );
            } else {
                ga->population[i].genes[j] = random_range((cal_real_t)-10.0, (cal_real_t)10.0);
            }
        }
    }
    
    return cal_genetic_algorithm_evaluate_fitness(ga);
}

/**
 * @brief 评估种群适应度
 */
cal_error_t cal_genetic_algorithm_evaluate_fitness(cal_ga_t* ga) {
    if (ga == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    cal_real_t prev_best = ga->best_fitness;
    
    for (uint32_t i = 0; i < ga->config.population_size; i++) {
        ga->population[i].fitness = ga->fitness_func(
            ga->population[i].genes,
            ga->dimension,
            ga->user_data
        );
        
        // 更新最优个体
        if (ga->population[i].fitness > ga->best_fitness) {
            ga->best_fitness = ga->population[i].fitness;
            memcpy(ga->best_individual, ga->population[i].genes, 
                   ga->dimension * sizeof(cal_real_t));
        }
    }
    
    // 计算适应度累积和（用于轮盘赌选择）
    if (ga->config.selection_type == CAL_GA_SELECTION_ROULETTE) {
        // 找到最小适应度
        cal_real_t min_fitness = ga->population[0].fitness;
        for (uint32_t i = 1; i < ga->config.population_size; i++) {
            if (ga->population[i].fitness < min_fitness) {
                min_fitness = ga->population[i].fitness;
            }
        }
        
        // 如果有负适应度，进行偏移使所有适应度为正
        cal_real_t offset = (min_fitness < (cal_real_t)0.0) ? -min_fitness + (cal_real_t)1.0 : (cal_real_t)0.0;
        
        ga->fitness_sum[0] = ga->population[0].fitness + offset;
        for (uint32_t i = 1; i < ga->config.population_size; i++) {
            ga->fitness_sum[i] = ga->fitness_sum[i-1] + ga->population[i].fitness + offset;
        }
    }
    
    // 检查是否停滞
    if (fabs(ga->best_fitness - prev_best) < ga->config.tolerance) {
        ga->stagnation_count++;
    } else {
        ga->stagnation_count = 0;
    }
    
    return CAL_OK;
}

/**
 * @brief 轮盘赌选择
 */
static uint32_t roulette_selection(cal_ga_t* ga) {
    cal_real_t random_value = cal_ga_random() * ga->fitness_sum[ga->config.population_size - 1];
    
    for (uint32_t i = 0; i < ga->config.population_size; i++) {
        if (random_value <= ga->fitness_sum[i]) {
            return i;
        }
    }
    
    return ga->config.population_size - 1;
}

/**
 * @brief 锦标赛选择
 */
static uint32_t tournament_selection(cal_ga_t* ga) {
    uint32_t best_idx = (uint32_t)(cal_ga_random() * ga->config.population_size);
    cal_real_t best_fitness = ga->population[best_idx].fitness;
    
    for (uint32_t i = 1; i < ga->config.tournament_size; i++) {
        uint32_t idx = (uint32_t)(cal_ga_random() * ga->config.population_size);
        if (ga->population[idx].fitness > best_fitness) {
            best_idx = idx;
            best_fitness = ga->population[idx].fitness;
        }
    }
    
    return best_idx;
}

/**
 * @brief 选择操作
 */
uint32_t cal_genetic_algorithm_selection(cal_ga_t* ga) {
    if (ga->config.selection_type == CAL_GA_SELECTION_ROULETTE) {
        return roulette_selection(ga);
    } else {
        return tournament_selection(ga);
    }
}

/**
 * @brief 单点交叉
 */
static void single_point_crossover(cal_ga_t* ga, uint32_t p1, uint32_t p2,
                                   cal_individual_t* c1, cal_individual_t* c2) {
    uint32_t point = 1 + (uint32_t)(cal_ga_random() * (ga->dimension - 1));
    
    for (uint32_t i = 0; i < point; i++) {
        c1->genes[i] = ga->population[p1].genes[i];
        c2->genes[i] = ga->population[p2].genes[i];
    }
    
    for (uint32_t i = point; i < ga->dimension; i++) {
        c1->genes[i] = ga->population[p2].genes[i];
        c2->genes[i] = ga->population[p1].genes[i];
    }
}

/**
 * @brief 两点交叉
 */
static void two_point_crossover(cal_ga_t* ga, uint32_t p1, uint32_t p2,
                               cal_individual_t* c1, cal_individual_t* c2) {
    uint32_t point1 = (uint32_t)(cal_ga_random() * ga->dimension);
    uint32_t point2 = (uint32_t)(cal_ga_random() * ga->dimension);
    
    if (point1 > point2) {
        uint32_t temp = point1;
        point1 = point2;
        point2 = temp;
    }
    
    for (uint32_t i = 0; i < point1; i++) {
        c1->genes[i] = ga->population[p1].genes[i];
        c2->genes[i] = ga->population[p2].genes[i];
    }
    
    for (uint32_t i = point1; i < point2; i++) {
        c1->genes[i] = ga->population[p2].genes[i];
        c2->genes[i] = ga->population[p1].genes[i];
    }
    
    for (uint32_t i = point2; i < ga->dimension; i++) {
        c1->genes[i] = ga->population[p1].genes[i];
        c2->genes[i] = ga->population[p2].genes[i];
    }
}

/**
 * @brief 均匀交叉
 */
static void uniform_crossover(cal_ga_t* ga, uint32_t p1, uint32_t p2,
                             cal_individual_t* c1, cal_individual_t* c2) {
    for (uint32_t i = 0; i < ga->dimension; i++) {
        if (cal_ga_random() < (cal_real_t)0.5) {
            c1->genes[i] = ga->population[p1].genes[i];
            c2->genes[i] = ga->population[p2].genes[i];
        } else {
            c1->genes[i] = ga->population[p2].genes[i];
            c2->genes[i] = ga->population[p1].genes[i];
        }
    }
}

/**
 * @brief 算术交叉
 */
static void arithmetic_crossover(cal_ga_t* ga, uint32_t p1, uint32_t p2,
                                cal_individual_t* c1, cal_individual_t* c2) {
    cal_real_t alpha = cal_ga_random();
    
    for (uint32_t i = 0; i < ga->dimension; i++) {
        c1->genes[i] = alpha * ga->population[p1].genes[i] + 
                       ((cal_real_t)1.0 - alpha) * ga->population[p2].genes[i];
        c2->genes[i] = alpha * ga->population[p2].genes[i] + 
                       ((cal_real_t)1.0 - alpha) * ga->population[p1].genes[i];
        
        // 边界约束
        if (ga->config.lower_bounds != NULL && ga->config.upper_bounds != NULL) {
            c1->genes[i] = clamp(c1->genes[i], ga->config.lower_bounds[i], 
                                ga->config.upper_bounds[i]);
            c2->genes[i] = clamp(c2->genes[i], ga->config.lower_bounds[i], 
                                ga->config.upper_bounds[i]);
        }
    }
}

/**
 * @brief 交叉操作
 */
cal_error_t cal_genetic_algorithm_crossover(
    cal_ga_t* ga,
    uint32_t parent1_idx,
    uint32_t parent2_idx,
    cal_individual_t* child1,
    cal_individual_t* child2
) {
    if (ga == NULL || child1 == NULL || child2 == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    switch (ga->config.crossover_type) {
        case CAL_GA_CROSSOVER_SINGLE_POINT:
            single_point_crossover(ga, parent1_idx, parent2_idx, child1, child2);
            break;
        case CAL_GA_CROSSOVER_TWO_POINT:
            two_point_crossover(ga, parent1_idx, parent2_idx, child1, child2);
            break;
        case CAL_GA_CROSSOVER_UNIFORM:
            uniform_crossover(ga, parent1_idx, parent2_idx, child1, child2);
            break;
        case CAL_GA_CROSSOVER_ARITHMETIC:
            arithmetic_crossover(ga, parent1_idx, parent2_idx, child1, child2);
            break;
        default:
            return CAL_ERROR_INVALID_PARAM;
    }
    
    return CAL_OK;
}

/**
 * @brief 变异操作
 */
cal_error_t cal_genetic_algorithm_mutation(cal_ga_t* ga, cal_individual_t* individual) {
    if (ga == NULL || individual == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    for (uint32_t i = 0; i < ga->dimension; i++) {
        if (cal_ga_random() < ga->current_mutation_rate) {
            if (ga->config.lower_bounds != NULL && ga->config.upper_bounds != NULL) {
                // 高斯变异
                cal_real_t range = ga->config.upper_bounds[i] - ga->config.lower_bounds[i];
                cal_real_t mutation = (cal_ga_random() - (cal_real_t)0.5) * range * (cal_real_t)0.2;
                individual->genes[i] += mutation;
                individual->genes[i] = clamp(individual->genes[i], 
                                            ga->config.lower_bounds[i],
                                            ga->config.upper_bounds[i]);
            } else {
                // 随机重置
                individual->genes[i] = random_range((cal_real_t)-10.0, (cal_real_t)10.0);
            }
        }
    }
    
    return CAL_OK;
}

/**
 * @brief 更新变异率（自适应）
 */
void cal_genetic_algorithm_update_mutation_rate(cal_ga_t* ga) {
    if (ga == NULL || !ga->config.adaptive_mutation) {
        return;
    }
    
    // 如果停滞，增加变异率；否则减少变异率
    if (ga->stagnation_count > 5) {
        ga->current_mutation_rate = ga->config.mutation_rate_max;
    } else if (ga->stagnation_count > 2) {
        ga->current_mutation_rate = (ga->config.mutation_rate_max + ga->config.mutation_rate_min) / (cal_real_t)2.0;
    } else {
        ga->current_mutation_rate = ga->config.mutation_rate_min;
    }
}

/**
 * @brief 执行单代遗传算法迭代
 */
cal_error_t cal_genetic_algorithm_step(cal_ga_t* ga) {
    if (ga == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    uint32_t elite_count = (uint32_t)(ga->config.elitism_rate * ga->config.population_size);
    if (elite_count < 1) elite_count = 1;
    
    // 精英保留：找到最优个体并复制到子代
    uint32_t best_idx = 0;
    for (uint32_t i = 1; i < ga->config.population_size; i++) {
        if (ga->population[i].fitness > ga->population[best_idx].fitness) {
            best_idx = i;
        }
    }
    
    for (uint32_t i = 0; i < elite_count; i++) {
        copy_individual(&ga->offspring[i], &ga->population[best_idx], ga->dimension);
    }
    
    // 生成剩余子代
    for (uint32_t i = elite_count; i < ga->config.population_size; i += 2) {
        // 选择父代
        uint32_t parent1 = cal_genetic_algorithm_selection(ga);
        uint32_t parent2 = cal_genetic_algorithm_selection(ga);
        
        // 交叉
        if (cal_ga_random() < ga->config.crossover_rate) {
            if (i + 1 < ga->config.population_size) {
                cal_genetic_algorithm_crossover(ga, parent1, parent2, 
                                               &ga->offspring[i], &ga->offspring[i+1]);
            } else {
                cal_genetic_algorithm_crossover(ga, parent1, parent2, 
                                               &ga->offspring[i], &ga->offspring[i]);
            }
        } else {
            // 不交叉，直接复制
            copy_individual(&ga->offspring[i], &ga->population[parent1], ga->dimension);
            if (i + 1 < ga->config.population_size) {
                copy_individual(&ga->offspring[i+1], &ga->population[parent2], ga->dimension);
            }
        }
        
        // 变异
        cal_genetic_algorithm_mutation(ga, &ga->offspring[i]);
        if (i + 1 < ga->config.population_size) {
            cal_genetic_algorithm_mutation(ga, &ga->offspring[i+1]);
        }
    }
    
    // 替换种群
    cal_individual_t* temp = ga->population;
    ga->population = ga->offspring;
    ga->offspring = temp;
    
    // 评估新种群
    cal_genetic_algorithm_evaluate_fitness(ga);
    
    // 更新变异率
    cal_genetic_algorithm_update_mutation_rate(ga);
    
    ga->generation++;
    
    return CAL_OK;
}

/**
 * @brief 执行遗传算法优化
 */
cal_error_t cal_genetic_algorithm_optimize(cal_ga_t* ga, cal_ga_result_t* result) {
    if (ga == NULL || result == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    while (ga->generation < ga->config.max_generations) {
        cal_error_t err = cal_genetic_algorithm_step(ga);
        if (err != CAL_OK) {
            result->status = err;
            return err;
        }
        
        // 检查收敛
        if (ga->stagnation_count > 20) {
            break;
        }
    }
    
    // 填充结果
    result->x_optimal = ga->best_individual;
    result->f_optimal = ga->best_fitness;
    result->generations = ga->generation;
    result->status = CAL_OK;
    
    return CAL_OK;
}

/**
 * @brief 重置遗传算法状态
 * 
 * 重置代数计数器、种群和最优解，但保留配置参数和适应度函数。
 * 允许使用相同的配置重新开始优化。
 */
cal_error_t cal_genetic_algorithm_reset(cal_ga_t* ga) {
    if (ga == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 重置迭代状态
    ga->generation = 0;
    ga->best_fitness = (cal_real_t)-1e30;
    ga->current_mutation_rate = ga->config.mutation_rate;
    ga->stagnation_count = 0;
    
    // 重新初始化种群
    return cal_genetic_algorithm_init_population(ga);
}

/**
 * @brief 释放遗传算法资源
 */
void cal_genetic_algorithm_free(cal_ga_t* ga) {
    if (ga == NULL) {
        return;
    }
    
    if (ga->population != NULL) {
        for (uint32_t i = 0; i < ga->config.population_size; i++) {
            free_individual(&ga->population[i]);
        }
        free(ga->population);
        ga->population = NULL;
    }
    
    if (ga->offspring != NULL) {
        for (uint32_t i = 0; i < ga->config.population_size; i++) {
            free_individual(&ga->offspring[i]);
        }
        free(ga->offspring);
        ga->offspring = NULL;
    }
    
    if (ga->fitness_sum != NULL) {
        free(ga->fitness_sum);
        ga->fitness_sum = NULL;
    }
    
    if (ga->best_individual != NULL) {
        free(ga->best_individual);
        ga->best_individual = NULL;
    }
}
