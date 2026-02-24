/**
 * @file cal_particle_swarm.c
 * @brief 粒子群优化算法实现
 */

#include "cal_particle_swarm.h"
#include "cal_math.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>

// 随机数种子初始化标志
static uint8_t random_initialized = 0;

/**
 * @brief 生成[0,1]之间的随机数
 */
cal_real_t cal_pso_random(void) {
    if (!random_initialized) {
        srand((unsigned int)time(NULL));
        random_initialized = 1;
    }
    return (cal_real_t)rand() / (cal_real_t)RAND_MAX;
}

/**
 * @brief 获取默认配置参数
 */
void cal_particle_swarm_default_config(cal_pso_config_t* config, uint32_t dimension) {
    if (config == NULL) {
        return;
    }
    
    config->num_particles = 30;
    config->max_iterations = 100;
    config->tolerance = (cal_real_t)1e-6;
    
    config->inertia_weight = (cal_real_t)0.7;
    config->cognitive_coeff = (cal_real_t)1.5;
    config->social_coeff = (cal_real_t)1.5;
    
    config->inertia_strategy = CAL_PSO_INERTIA_LINEAR_DECREASE;
    config->inertia_weight_max = (cal_real_t)0.9;
    config->inertia_weight_min = (cal_real_t)0.4;
    
    config->velocity_max = (cal_real_t)0.2;
    
    // 默认边界为[-10, 10]
    config->lower_bounds = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    config->upper_bounds = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    
    if (config->lower_bounds != NULL && config->upper_bounds != NULL) {
        for (uint32_t i = 0; i < dimension; i++) {
            config->lower_bounds[i] = (cal_real_t)-10.0;
            config->upper_bounds[i] = (cal_real_t)10.0;
        }
    }
}

/**
 * @brief 初始化粒子
 */
static cal_error_t init_particle(cal_particle_t* particle, uint32_t dimension) {
    if (particle == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    particle->position = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    particle->velocity = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    particle->pbest_position = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    
    if (particle->position == NULL || particle->velocity == NULL || particle->pbest_position == NULL) {
        free(particle->position);
        free(particle->velocity);
        free(particle->pbest_position);
        return CAL_ERROR_INVALID_PARAM;
    }
    
    particle->pbest_value = (cal_real_t)INFINITY;
    particle->current_value = (cal_real_t)INFINITY;
    
    return CAL_OK;
}

/**
 * @brief 释放粒子资源
 */
static void free_particle(cal_particle_t* particle) {
    if (particle == NULL) {
        return;
    }
    
    free(particle->position);
    free(particle->velocity);
    free(particle->pbest_position);
    
    particle->position = NULL;
    particle->velocity = NULL;
    particle->pbest_position = NULL;
}

/**
 * @brief 初始化粒子群优化器
 */
cal_error_t cal_particle_swarm_init(
    cal_pso_t* pso,
    const cal_pso_config_t* config,
    cal_pso_objective_func_t objective,
    uint32_t dimension,
    void* user_data
) {
    // 参数验证
    if (pso == NULL || config == NULL || objective == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (dimension == 0 || config->num_particles == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->lower_bounds == NULL || config->upper_bounds == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 复制配置
    pso->config = *config;
    pso->objective = objective;
    pso->user_data = user_data;
    pso->dimension = dimension;
    
    // 分配粒子数组
    pso->particles = (cal_particle_t*)malloc(config->num_particles * sizeof(cal_particle_t));
    if (pso->particles == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 初始化每个粒子
    for (uint32_t i = 0; i < config->num_particles; i++) {
        cal_error_t err = init_particle(&pso->particles[i], dimension);
        if (err != CAL_OK) {
            // 清理已分配的粒子
            for (uint32_t j = 0; j < i; j++) {
                free_particle(&pso->particles[j]);
            }
            free(pso->particles);
            return err;
        }
    }
    
    // 分配全局最优位置
    pso->gbest_position = (cal_real_t*)malloc(dimension * sizeof(cal_real_t));
    if (pso->gbest_position == NULL) {
        for (uint32_t i = 0; i < config->num_particles; i++) {
            free_particle(&pso->particles[i]);
        }
        free(pso->particles);
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 初始化状态
    pso->gbest_value = (cal_real_t)INFINITY;
    pso->iteration = 0;
    pso->current_inertia = config->inertia_weight;
    
    // 初始化粒子位置和速度
    return cal_particle_swarm_init_particles(pso);
}

/**
 * @brief 初始化粒子位置和速度
 */
cal_error_t cal_particle_swarm_init_particles(cal_pso_t* pso) {
    if (pso == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    for (uint32_t i = 0; i < pso->config.num_particles; i++) {
        cal_particle_t* particle = &pso->particles[i];
        
        for (uint32_t d = 0; d < pso->dimension; d++) {
            // 在边界内随机初始化位置
            cal_real_t range = pso->config.upper_bounds[d] - pso->config.lower_bounds[d];
            particle->position[d] = pso->config.lower_bounds[d] + cal_pso_random() * range;
            
            // 随机初始化速度（范围为[-velocity_max*range, velocity_max*range]）
            cal_real_t v_max = pso->config.velocity_max * range;
            particle->velocity[d] = (cal_pso_random() * (cal_real_t)2.0 - (cal_real_t)1.0) * v_max;
            
            // 初始化个体最优位置为当前位置
            particle->pbest_position[d] = particle->position[d];
        }
        
        // 计算初始目标函数值
        particle->current_value = pso->objective(particle->position, pso->dimension, pso->user_data);
        particle->pbest_value = particle->current_value;
        
        // 更新全局最优
        if (particle->current_value < pso->gbest_value) {
            pso->gbest_value = particle->current_value;
            memcpy(pso->gbest_position, particle->position, pso->dimension * sizeof(cal_real_t));
        }
    }
    
    return CAL_OK;
}

/**
 * @brief 更新惯性权重
 */
void cal_particle_swarm_update_inertia(cal_pso_t* pso) {
    if (pso == NULL) {
        return;
    }
    
    switch (pso->config.inertia_strategy) {
        case CAL_PSO_INERTIA_CONSTANT:
            pso->current_inertia = pso->config.inertia_weight;
            break;
            
        case CAL_PSO_INERTIA_LINEAR_DECREASE:
            // 线性递减：w = w_max - (w_max - w_min) * iter / max_iter
            if (pso->config.max_iterations > 0) {
                cal_real_t ratio = (cal_real_t)pso->iteration / (cal_real_t)pso->config.max_iterations;
                pso->current_inertia = pso->config.inertia_weight_max - 
                    (pso->config.inertia_weight_max - pso->config.inertia_weight_min) * ratio;
            } else {
                pso->current_inertia = pso->config.inertia_weight;
            }
            break;
            
        default:
            pso->current_inertia = pso->config.inertia_weight;
            break;
    }
}

/**
 * @brief 更新粒子速度
 */
cal_error_t cal_particle_swarm_update_velocity(cal_pso_t* pso, uint32_t particle_idx) {
    if (pso == NULL || particle_idx >= pso->config.num_particles) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    cal_particle_t* particle = &pso->particles[particle_idx];
    
    for (uint32_t d = 0; d < pso->dimension; d++) {
        // 生成随机数
        cal_real_t r1 = cal_pso_random();
        cal_real_t r2 = cal_pso_random();
        
        // 计算认知部分（个体经验）
        cal_real_t cognitive = pso->config.cognitive_coeff * r1 * 
            (particle->pbest_position[d] - particle->position[d]);
        
        // 计算社会部分（群体经验）
        cal_real_t social = pso->config.social_coeff * r2 * 
            (pso->gbest_position[d] - particle->position[d]);
        
        // 更新速度：v = w*v + c1*r1*(pbest - x) + c2*r2*(gbest - x)
        particle->velocity[d] = pso->current_inertia * particle->velocity[d] + 
            cognitive + social;
        
        // 速度限制
        cal_real_t range = pso->config.upper_bounds[d] - pso->config.lower_bounds[d];
        cal_real_t v_max = pso->config.velocity_max * range;
        
        if (particle->velocity[d] > v_max) {
            particle->velocity[d] = v_max;
        } else if (particle->velocity[d] < -v_max) {
            particle->velocity[d] = -v_max;
        }
    }
    
    return CAL_OK;
}

/**
 * @brief 更新粒子位置
 */
cal_error_t cal_particle_swarm_update_position(cal_pso_t* pso, uint32_t particle_idx) {
    if (pso == NULL || particle_idx >= pso->config.num_particles) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    cal_particle_t* particle = &pso->particles[particle_idx];
    
    for (uint32_t d = 0; d < pso->dimension; d++) {
        // 更新位置：x = x + v
        particle->position[d] += particle->velocity[d];
        
        // 边界处理：如果超出边界，则限制在边界内并反转速度
        if (particle->position[d] < pso->config.lower_bounds[d]) {
            particle->position[d] = pso->config.lower_bounds[d];
            particle->velocity[d] = -particle->velocity[d];
        } else if (particle->position[d] > pso->config.upper_bounds[d]) {
            particle->position[d] = pso->config.upper_bounds[d];
            particle->velocity[d] = -particle->velocity[d];
        }
    }
    
    // 计算新位置的目标函数值
    particle->current_value = pso->objective(particle->position, pso->dimension, pso->user_data);
    
    // 更新个体最优
    if (particle->current_value < particle->pbest_value) {
        particle->pbest_value = particle->current_value;
        memcpy(particle->pbest_position, particle->position, pso->dimension * sizeof(cal_real_t));
        
        // 更新全局最优
        if (particle->current_value < pso->gbest_value) {
            pso->gbest_value = particle->current_value;
            memcpy(pso->gbest_position, particle->position, pso->dimension * sizeof(cal_real_t));
        }
    }
    
    return CAL_OK;
}

/**
 * @brief 执行单次粒子群迭代
 */
cal_error_t cal_particle_swarm_step(cal_pso_t* pso) {
    if (pso == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 更新惯性权重
    cal_particle_swarm_update_inertia(pso);
    
    // 更新所有粒子
    for (uint32_t i = 0; i < pso->config.num_particles; i++) {
        // 更新速度
        cal_error_t err = cal_particle_swarm_update_velocity(pso, i);
        if (err != CAL_OK) {
            return err;
        }
        
        // 更新位置
        err = cal_particle_swarm_update_position(pso, i);
        if (err != CAL_OK) {
            return err;
        }
    }
    
    pso->iteration++;
    
    return CAL_OK;
}

/**
 * @brief 执行粒子群优化
 */
cal_error_t cal_particle_swarm_optimize(
    cal_pso_t* pso,
    cal_pso_result_t* result
) {
    // 参数验证
    if (pso == NULL || result == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 重置迭代计数
    pso->iteration = 0;
    
    cal_real_t prev_gbest = pso->gbest_value;
    uint32_t stagnant_count = 0;
    const uint32_t stagnant_threshold = 10; // 连续10次迭代无改进则认为收敛
    
    // 迭代优化
    cal_error_t status = CAL_OK;
    for (uint32_t iter = 0; iter < pso->config.max_iterations; iter++) {
        // 执行一步迭代
        status = cal_particle_swarm_step(pso);
        if (status != CAL_OK) {
            break;
        }
        
        // 检查收敛条件：全局最优值变化小于容差
        cal_real_t improvement = (cal_real_t)fabs(prev_gbest - pso->gbest_value);
        if (improvement < pso->config.tolerance) {
            stagnant_count++;
            if (stagnant_count >= stagnant_threshold) {
                status = CAL_OK;
                break;
            }
        } else {
            stagnant_count = 0;
        }
        
        prev_gbest = pso->gbest_value;
    }
    
    // 检查是否达到最大迭代次数
    if (pso->iteration >= pso->config.max_iterations && stagnant_count < stagnant_threshold) {
        status = CAL_ERROR_NOT_CONVERGED;
    }
    
    // 填充结果
    result->x_optimal = pso->gbest_position;
    result->f_optimal = pso->gbest_value;
    result->iterations = pso->iteration;
    result->status = status;
    
    return status;
}

/**
 * @brief 重置粒子群优化器状态
 * 
 * 重置迭代计数器、粒子位置和速度，但保留配置参数和目标函数。
 * 允许使用相同的配置重新开始优化。
 */
cal_error_t cal_particle_swarm_reset(cal_pso_t* pso) {
    if (pso == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 重置迭代状态
    pso->gbest_value = (cal_real_t)INFINITY;
    pso->iteration = 0;
    pso->current_inertia = pso->config.inertia_weight;
    
    // 重新初始化粒子位置和速度
    return cal_particle_swarm_init_particles(pso);
}

/**
 * @brief 释放粒子群优化器资源
 */
void cal_particle_swarm_free(cal_pso_t* pso) {
    if (pso == NULL) {
        return;
    }
    
    // 释放所有粒子
    if (pso->particles != NULL) {
        for (uint32_t i = 0; i < pso->config.num_particles; i++) {
            free_particle(&pso->particles[i]);
        }
        free(pso->particles);
        pso->particles = NULL;
    }
    
    // 释放全局最优位置
    free(pso->gbest_position);
    pso->gbest_position = NULL;
}
