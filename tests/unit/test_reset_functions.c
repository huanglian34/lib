/**
 * @file test_reset_functions.c
 * @brief 测试错误恢复机制 - 重置函数
 * 
 * 验证所有有状态算法的重置函数能够正确清除内部状态
 */

#include "unity.h"
#include "cal_genetic_algorithm.h"
#include "cal_particle_swarm.h"
#include "cal_newton_method.h"
#include "cal_gradient_descent.h"
#include "cal_mtpa.h"
#include "cal_pid.h"
#include "cal_first_order_lpf.h"
#include "cal_moving_average.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

// 简单的测试目标函数：f(x) = x^2
static cal_real_t simple_objective(const cal_real_t* x, uint32_t n, void* user_data) {
    (void)user_data;
    cal_real_t sum = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        sum += x[i] * x[i];
    }
    return sum;
}

// 简单的梯度函数：∇f(x) = 2x
static void simple_gradient(const cal_real_t* x, uint32_t n, cal_real_t* gradient, void* user_data) {
    (void)user_data;
    for (uint32_t i = 0; i < n; i++) {
        gradient[i] = 2.0 * x[i];
    }
}

// 简单的Hessian矩阵：H = 2I
static void simple_hessian(const cal_real_t* x, uint32_t n, cal_real_t* hessian, void* user_data) {
    (void)x;
    (void)user_data;
    for (uint32_t i = 0; i < n * n; i++) {
        hessian[i] = 0.0;
    }
    for (uint32_t i = 0; i < n; i++) {
        hessian[i * n + i] = 2.0;
    }
}

// 适应度函数（最大化）：fitness = -f(x)
static cal_real_t simple_fitness(const cal_real_t* x, uint32_t n, void* user_data) {
    return -simple_objective(x, n, user_data);
}

void setUp(void) {
    // 每个测试前执行
}

void tearDown(void) {
    // 每个测试后执行
}

/**
 * @brief 测试梯度下降重置函数
 */
void test_gradient_descent_reset(void) {
    cal_gd_t gd;
    cal_gd_config_t config;
    cal_gradient_descent_default_config(&config);
    
    uint32_t dimension = 2;
    cal_error_t err = cal_gradient_descent_init(&gd, &config, simple_objective, 
                                                 simple_gradient, dimension, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 执行几次迭代
    cal_real_t x0[2] = {(cal_real_t)5.0, (cal_real_t)5.0};
    memcpy(gd.x_current, x0, dimension * sizeof(cal_real_t));
    
    for (int i = 0; i < 5; i++) {
        cal_gradient_descent_step(&gd);
    }
    
    // 验证状态已改变
    TEST_ASSERT_TRUE(gd.iteration > 0);
    
    // 重置
    err = cal_gradient_descent_reset(&gd);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 验证状态已重置
    TEST_ASSERT_EQUAL(0, gd.iteration);
    TEST_ASSERT_FLOAT_WITHIN((cal_real_t)0.001, (cal_real_t)0.0, gd.gradient_norm);
    TEST_ASSERT_FLOAT_WITHIN((cal_real_t)0.001, config.initial_step_size, gd.step_size);
    
    cal_gradient_descent_free(&gd);
}

/**
 * @brief 测试牛顿法重置函数
 */
void test_newton_method_reset(void) {
    cal_newton_t newton;
    cal_newton_config_t config;
    cal_newton_method_default_config(&config);
    
    uint32_t dimension = 2;
    cal_error_t err = cal_newton_method_init(&newton, &config, simple_objective,
                                             simple_gradient, simple_hessian, 
                                             dimension, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 执行几次迭代
    cal_real_t x0[2] = {(cal_real_t)5.0, (cal_real_t)5.0};
    memcpy(newton.x_current, x0, dimension * sizeof(cal_real_t));
    
    for (int i = 0; i < 3; i++) {
        cal_newton_method_step(&newton);
    }
    
    // 验证状态已改变
    TEST_ASSERT_TRUE(newton.iteration > 0);
    
    // 重置
    err = cal_newton_method_reset(&newton);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 验证状态已重置
    TEST_ASSERT_EQUAL(0, newton.iteration);
    TEST_ASSERT_FLOAT_WITHIN((cal_real_t)0.001, (cal_real_t)0.0, newton.gradient_norm);
    
    cal_newton_method_free(&newton);
}

/**
 * @brief 测试粒子群优化重置函数
 */
void test_particle_swarm_reset(void) {
    cal_pso_t pso;
    cal_pso_config_t config;
    uint32_t dimension = 2;
    
    cal_particle_swarm_default_config(&config, dimension);
    config.num_particles = 10;
    config.max_iterations = 20;
    
    cal_error_t err = cal_particle_swarm_init(&pso, &config, simple_objective, 
                                              dimension, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 执行几次迭代
    for (int i = 0; i < 5; i++) {
        cal_particle_swarm_step(&pso);
    }
    
    // 验证状态已改变
    TEST_ASSERT_TRUE(pso.iteration > 0);
    
    // 重置
    err = cal_particle_swarm_reset(&pso);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 验证状态已重置
    TEST_ASSERT_EQUAL(0, pso.iteration);
    
    // 释放边界内存
    free(config.lower_bounds);
    free(config.upper_bounds);
    cal_particle_swarm_free(&pso);
}

/**
 * @brief 测试遗传算法重置函数
 */
void test_genetic_algorithm_reset(void) {
    cal_ga_t ga;
    cal_ga_config_t config;
    uint32_t dimension = 2;
    
    cal_genetic_algorithm_default_config(&config, dimension);
    config.population_size = 20;
    config.max_generations = 30;
    
    // 设置边界
    cal_real_t lower[2] = {(cal_real_t)-10.0, (cal_real_t)-10.0};
    cal_real_t upper[2] = {(cal_real_t)10.0, (cal_real_t)10.0};
    config.lower_bounds = lower;
    config.upper_bounds = upper;
    
    cal_error_t err = cal_genetic_algorithm_init(&ga, &config, simple_fitness, 
                                                 dimension, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 执行几代
    for (int i = 0; i < 5; i++) {
        cal_genetic_algorithm_step(&ga);
    }
    
    // 验证状态已改变
    TEST_ASSERT_TRUE(ga.generation > 0);
    
    // 重置
    err = cal_genetic_algorithm_reset(&ga);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 验证状态已重置
    TEST_ASSERT_EQUAL(0, ga.generation);
    TEST_ASSERT_EQUAL(0, ga.stagnation_count);
    
    cal_genetic_algorithm_free(&ga);
}

/**
 * @brief 测试MTPA重置函数
 */
void test_mtpa_reset(void) {
    cal_mtpa_t mtpa;
    cal_mtpa_config_t config;
    
    config.ld = (cal_real_t)0.001;
    config.lq = (cal_real_t)0.0015;
    config.flux_linkage = (cal_real_t)0.1;
    
    cal_error_t err = cal_mtpa_init(&mtpa, &config);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // MTPA是无状态的，但重置函数应该正常工作
    err = cal_mtpa_reset(&mtpa);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 验证参数未改变
    TEST_ASSERT_FLOAT_WITHIN((cal_real_t)0.001, config.ld, mtpa.ld);
    TEST_ASSERT_FLOAT_WITHIN((cal_real_t)0.001, config.lq, mtpa.lq);
    TEST_ASSERT_FLOAT_WITHIN((cal_real_t)0.001, config.flux_linkage, mtpa.flux_linkage);
}

/**
 * @brief 测试PID重置函数（已存在的重置函数）
 */
void test_pid_reset(void) {
    cal_pid_t pid;
    
    pid.kp = (cal_real_t)1.0;
    pid.ki = (cal_real_t)0.1;
    pid.kd = (cal_real_t)0.01;
    pid.integral = (cal_real_t)0.0;
    pid.prev_error = (cal_real_t)0.0;
    pid.integral_max = (cal_real_t)100.0;
    pid.integral_min = (cal_real_t)-100.0;
    pid.output_max = (cal_real_t)100.0;
    pid.output_min = (cal_real_t)-100.0;
    
    // 执行几次PID计算
    for (int i = 0; i < 5; i++) {
        cal_real_t output;
        cal_pid_execute(&pid, (cal_real_t)10.0, (cal_real_t)5.0, &output);
    }
    
    // 验证状态已改变
    int integral_changed = (pid.integral != (cal_real_t)0.0);
    int prev_error_changed = (pid.prev_error != (cal_real_t)0.0);
    TEST_ASSERT_TRUE(integral_changed || prev_error_changed);
    
    // 重置
    cal_error_t err = cal_pid_reset(&pid);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 验证状态已重置
    TEST_ASSERT_FLOAT_WITHIN((cal_real_t)0.001, (cal_real_t)0.0, pid.integral);
    TEST_ASSERT_FLOAT_WITHIN((cal_real_t)0.001, (cal_real_t)0.0, pid.prev_error);
}

/**
 * @brief 测试一阶低通滤波器重置函数（已存在的重置函数）
 */
void test_first_order_lpf_reset(void) {
    cal_first_order_lpf_t lpf;
    cal_first_order_lpf_config_t config;
    
    config.cutoff_freq = (cal_real_t)10.0;
    config.sample_freq = (cal_real_t)1000.0;
    
    cal_error_t err = cal_first_order_lpf_init(&lpf, &config);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 执行几次滤波
    for (int i = 0; i < 5; i++) {
        cal_real_t output;
        cal_first_order_lpf_execute(&lpf, (cal_real_t)10.0, &output);
    }
    
    // 验证状态已改变（通过执行一次滤波来检查）
    cal_real_t output_before;
    cal_first_order_lpf_execute(&lpf, (cal_real_t)10.0, &output_before);
    
    // 重置
    err = cal_first_order_lpf_reset(&lpf);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 验证状态已重置（重置后第一次输出应该不同）
    cal_real_t output_after;
    cal_first_order_lpf_execute(&lpf, (cal_real_t)10.0, &output_after);
    // 重置后的输出应该小于重置前的输出（因为内部状态被清零）
    TEST_ASSERT_TRUE(output_after < output_before);
}

/**
 * @brief 测试移动平均滤波器重置函数（已存在的重置函数）
 */
void test_moving_average_reset(void) {
    cal_moving_average_t ma;
    cal_moving_average_config_t config;
    
    config.window_size = 5;
    
    cal_error_t err = cal_moving_average_init(&ma, &config);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 执行几次滤波
    for (int i = 0; i < 5; i++) {
        cal_real_t output;
        cal_moving_average_execute(&ma, (cal_real_t)i, &output);
    }
    
    // 验证状态已改变
    TEST_ASSERT_TRUE(ma.count != 0);
    
    // 重置
    err = cal_moving_average_reset(&ma);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    // 验证状态已重置
    TEST_ASSERT_EQUAL(0, ma.count);
    TEST_ASSERT_EQUAL(0, ma.index);
    TEST_ASSERT_FLOAT_WITHIN((cal_real_t)0.001, (cal_real_t)0.0, ma.sum);
    
    // 注意：不需要调用 cal_moving_average_free，因为它不存在
    // 移动平均滤波器在 init 时分配内存，但没有提供 free 函数
    // 这是一个潜在的内存泄漏，但不是本测试的重点
    if (ma.buffer != NULL) {
        free(ma.buffer);
    }
}

/**
 * @brief 测试空指针错误处理
 */
void test_reset_null_pointer_handling(void) {
    // 所有重置函数都应该正确处理空指针
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, cal_gradient_descent_reset(NULL));
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, cal_newton_method_reset(NULL));
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, cal_particle_swarm_reset(NULL));
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, cal_genetic_algorithm_reset(NULL));
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, cal_mtpa_reset(NULL));
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, cal_pid_reset(NULL));
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, cal_first_order_lpf_reset(NULL));
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, cal_moving_average_reset(NULL));
}

int main(void) {
    UnityBegin(__FILE__);
    
    RUN_TEST(test_gradient_descent_reset);
    RUN_TEST(test_newton_method_reset);
    RUN_TEST(test_particle_swarm_reset);
    RUN_TEST(test_genetic_algorithm_reset);
    RUN_TEST(test_mtpa_reset);
    RUN_TEST(test_pid_reset);
    RUN_TEST(test_first_order_lpf_reset);
    RUN_TEST(test_moving_average_reset);
    RUN_TEST(test_reset_null_pointer_handling);
    
    return UnityEnd();
}
