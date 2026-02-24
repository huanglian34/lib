/**
 * @file test_torque_ripple_suppression.c
 * @brief 转矩脉动抑制算法单元测试 - Unit tests for torque ripple suppression algorithms
 */

#include "unity.h"
#include "cal_harmonic_injection.h"
#include "cal_repetitive_control.h"
#include "cal_math.h"
#include <math.h>

// 测试辅助函数
#define FLOAT_TOLERANCE 0.001f

void setUp(void) {
    // 每个测试前的设置
}

void tearDown(void) {
    // 每个测试后的清理
}

// ============================================================================
// 谐波注入测试 - Harmonic Injection Tests
// ============================================================================

/**
 * @brief 测试谐波注入初始化
 */
void test_harmonic_injection_init(void) {
    cal_harmonic_injection_t hi;
    cal_harmonic_component_t harmonics[2];
    
    cal_harmonic_injection_config_t config = {
        .num_harmonics = 2,
        .harmonics = harmonics,
        .max_injection_current = 10.0f
    };
    
    cal_error_t result = cal_harmonic_injection_init(&hi, &config);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_EQUAL(2, hi.config.num_harmonics);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 10.0f, hi.config.max_injection_current);
}

/**
 * @brief 测试谐波注入空指针错误处理
 */
void test_harmonic_injection_null_pointer(void) {
    cal_harmonic_injection_t hi;
    
    cal_error_t result = cal_harmonic_injection_init(&hi, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    result = cal_harmonic_injection_init(NULL, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief 测试谐波注入执行 - 单个5次谐波
 */
void test_harmonic_injection_single_harmonic(void) {
    cal_harmonic_injection_t hi;
    cal_harmonic_component_t harmonics[1] = {
        {.order = 5, .amplitude = 1.0f, .phase = 0.0f}
    };
    
    cal_harmonic_injection_config_t config = {
        .num_harmonics = 1,
        .harmonics = harmonics,
        .max_injection_current = 10.0f
    };
    
    cal_harmonic_injection_init(&hi, &config);
    
    // 测试在theta = 0时
    cal_real_t id_comp, iq_comp;
    cal_error_t result = cal_harmonic_injection_execute(&hi, 0.0f, &id_comp, &iq_comp);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    // 5次谐波在theta=0时：cos(0) = 1, sin(0) = 0
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 1.0f, id_comp);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 0.0f, iq_comp);
    
    // 测试在theta = π/10时（5*π/10 = π/2）
    result = cal_harmonic_injection_execute(&hi, CAL_PI / 10.0f, &id_comp, &iq_comp);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    // cos(π/2) ≈ 0, sin(π/2) ≈ 1
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 0.0f, id_comp);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 1.0f, iq_comp);
}

/**
 * @brief 测试谐波注入执行 - 多个谐波叠加
 */
void test_harmonic_injection_multiple_harmonics(void) {
    cal_harmonic_injection_t hi;
    cal_harmonic_component_t harmonics[2] = {
        {.order = 5, .amplitude = 1.0f, .phase = 0.0f},
        {.order = 7, .amplitude = 0.5f, .phase = 0.0f}
    };
    
    cal_harmonic_injection_config_t config = {
        .num_harmonics = 2,
        .harmonics = harmonics,
        .max_injection_current = 10.0f
    };
    
    cal_harmonic_injection_init(&hi, &config);
    
    // 测试在theta = 0时
    cal_real_t id_comp, iq_comp;
    cal_error_t result = cal_harmonic_injection_execute(&hi, 0.0f, &id_comp, &iq_comp);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    // 5次谐波：cos(0) = 1, 7次谐波：0.5*cos(0) = 0.5
    // 总和：1.0 + 0.5 = 1.5
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 1.5f, id_comp);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 0.0f, iq_comp);
}

/**
 * @brief 测试谐波注入限幅功能
 */
void test_harmonic_injection_limiting(void) {
    cal_harmonic_injection_t hi;
    cal_harmonic_component_t harmonics[1] = {
        {.order = 1, .amplitude = 10.0f, .phase = 0.0f}
    };
    
    cal_harmonic_injection_config_t config = {
        .num_harmonics = 1,
        .harmonics = harmonics,
        .max_injection_current = 5.0f  // 限制为5A
    };
    
    cal_harmonic_injection_init(&hi, &config);
    
    // 测试在theta = 0时，幅值应该被限制
    cal_real_t id_comp, iq_comp;
    cal_error_t result = cal_harmonic_injection_execute(&hi, 0.0f, &id_comp, &iq_comp);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // 计算幅值
    cal_real_t magnitude = cal_sqrt(id_comp * id_comp + iq_comp * iq_comp);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 5.0f, magnitude);
}

/**
 * @brief 测试设置谐波分量
 */
void test_harmonic_injection_set_harmonic(void) {
    cal_harmonic_injection_t hi;
    cal_harmonic_component_t harmonics[2];
    
    cal_harmonic_injection_config_t config = {
        .num_harmonics = 2,
        .harmonics = harmonics,
        .max_injection_current = 10.0f
    };
    
    cal_harmonic_injection_init(&hi, &config);
    
    // 设置第一个谐波
    cal_error_t result = cal_harmonic_injection_set_harmonic(&hi, 0, 5, 2.0f, CAL_PI / 4.0f);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_EQUAL(5, hi.config.harmonics[0].order);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 2.0f, hi.config.harmonics[0].amplitude);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, CAL_PI / 4.0f, hi.config.harmonics[0].phase);
    
    // 测试越界
    result = cal_harmonic_injection_set_harmonic(&hi, 10, 5, 2.0f, 0.0f);
    TEST_ASSERT_EQUAL(CAL_ERROR_OUT_OF_RANGE, result);
}

// ============================================================================
// 重复控制测试 - Repetitive Control Tests
// ============================================================================

/**
 * @brief 测试重复控制器初始化
 */
void test_repetitive_control_init(void) {
    cal_repetitive_control_t rc;
    cal_real_t buffer[100];
    
    cal_repetitive_control_config_t config = {
        .period_samples = 100,
        .learning_gain = 0.95f,
        .q_filter = 0.9f,
        .compensation_gain = 0.5f,
        .output_limit = 10.0f
    };
    
    cal_error_t result = cal_repetitive_control_init(&rc, &config, buffer);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_EQUAL(100, rc.config.period_samples);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 0.95f, rc.config.learning_gain);
    TEST_ASSERT_EQUAL(0, rc.buffer_index);
}

/**
 * @brief 测试重复控制器空指针错误处理
 */
void test_repetitive_control_null_pointer(void) {
    cal_repetitive_control_t rc;
    cal_real_t buffer[100];
    cal_repetitive_control_config_t config = {
        .period_samples = 100,
        .learning_gain = 0.95f,
        .q_filter = 0.9f,
        .compensation_gain = 0.5f,
        .output_limit = 10.0f
    };
    
    cal_error_t result = cal_repetitive_control_init(&rc, &config, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
    
    result = cal_repetitive_control_init(NULL, &config, buffer);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

/**
 * @brief 测试重复控制器参数验证
 */
void test_repetitive_control_invalid_params(void) {
    cal_repetitive_control_t rc;
    cal_real_t buffer[100];
    
    // 测试无效的学习增益
    cal_repetitive_control_config_t config = {
        .period_samples = 100,
        .learning_gain = 1.5f,  // 无效：应该 < 1.0
        .q_filter = 0.9f,
        .compensation_gain = 0.5f,
        .output_limit = 10.0f
    };
    
    cal_error_t result = cal_repetitive_control_init(&rc, &config, buffer);
    TEST_ASSERT_EQUAL(CAL_ERROR_OUT_OF_RANGE, result);
    
    // 测试无效的Q滤波器系数
    config.learning_gain = 0.95f;
    config.q_filter = 1.5f;  // 无效：应该 <= 1.0
    result = cal_repetitive_control_init(&rc, &config, buffer);
    TEST_ASSERT_EQUAL(CAL_ERROR_OUT_OF_RANGE, result);
}

/**
 * @brief 测试重复控制器执行 - 基本功能
 */
void test_repetitive_control_execute_basic(void) {
    cal_repetitive_control_t rc;
    cal_real_t buffer[10];  // 小周期便于测试
    
    cal_repetitive_control_config_t config = {
        .period_samples = 10,
        .learning_gain = 0.9f,
        .q_filter = 0.8f,
        .compensation_gain = 0.5f,
        .output_limit = 10.0f
    };
    
    cal_repetitive_control_init(&rc, &config, buffer);
    
    // 第一次执行
    cal_real_t output;
    cal_error_t result = cal_repetitive_control_execute(&rc, 1.0f, &output);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    // 第一次执行时，延迟缓冲区为0，所以输出主要来自补偿项
    // u = q * (kr * 0 + kc * e) = 0.8 * (0 + 0.5 * 1.0) = 0.4
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 0.4f, output);
}

/**
 * @brief 测试重复控制器周期性学习
 */
void test_repetitive_control_periodic_learning(void) {
    cal_repetitive_control_t rc;
    cal_real_t buffer[5];  // 5个采样点的周期
    
    cal_repetitive_control_config_t config = {
        .period_samples = 5,
        .learning_gain = 0.9f,
        .q_filter = 1.0f,  // 无滤波，便于测试
        .compensation_gain = 0.5f,
        .output_limit = 10.0f
    };
    
    cal_repetitive_control_init(&rc, &config, buffer);
    
    // 执行一个完整周期
    cal_real_t output;
    for (int i = 0; i < 5; i++) {
        cal_repetitive_control_execute(&rc, 1.0f, &output);
    }
    
    // 第二个周期的第一个点应该包含学习到的信息
    cal_repetitive_control_execute(&rc, 1.0f, &output);
    
    // 输出应该大于第一次（因为包含了学习项）
    // u = kr * u(k-5) + kc * e
    TEST_ASSERT_TRUE(output > 0.4f);
}

/**
 * @brief 测试重复控制器输出限幅
 */
void test_repetitive_control_output_limiting(void) {
    cal_repetitive_control_t rc;
    cal_real_t buffer[5];
    
    cal_repetitive_control_config_t config = {
        .period_samples = 5,
        .learning_gain = 0.95f,
        .q_filter = 1.0f,
        .compensation_gain = 5.0f,  // 大增益
        .output_limit = 2.0f  // 小限幅
    };
    
    cal_repetitive_control_init(&rc, &config, buffer);
    
    // 执行多次，输出应该被限制
    cal_real_t output;
    for (int i = 0; i < 20; i++) {
        cal_repetitive_control_execute(&rc, 10.0f, &output);
        TEST_ASSERT_TRUE(fabs(output) <= 2.0f);
    }
}

/**
 * @brief 测试重复控制器重置
 */
void test_repetitive_control_reset(void) {
    cal_repetitive_control_t rc;
    cal_real_t buffer[5];
    
    cal_repetitive_control_config_t config = {
        .period_samples = 5,
        .learning_gain = 0.9f,
        .q_filter = 0.8f,
        .compensation_gain = 0.5f,
        .output_limit = 10.0f
    };
    
    cal_repetitive_control_init(&rc, &config, buffer);
    
    // 执行几次
    cal_real_t output;
    for (int i = 0; i < 10; i++) {
        cal_repetitive_control_execute(&rc, 1.0f, &output);
    }
    
    // 重置
    cal_error_t result = cal_repetitive_control_reset(&rc);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_EQUAL(0, rc.buffer_index);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 0.0f, rc.prev_output);
    
    // 验证缓冲区被清零
    for (uint32_t i = 0; i < 5; i++) {
        TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 0.0f, buffer[i]);
    }
}

/**
 * @brief 测试设置学习增益
 */
void test_repetitive_control_set_learning_gain(void) {
    cal_repetitive_control_t rc;
    cal_real_t buffer[10];
    
    cal_repetitive_control_config_t config = {
        .period_samples = 10,
        .learning_gain = 0.9f,
        .q_filter = 0.8f,
        .compensation_gain = 0.5f,
        .output_limit = 10.0f
    };
    
    cal_repetitive_control_init(&rc, &config, buffer);
    
    // 设置新的学习增益
    cal_error_t result = cal_repetitive_control_set_learning_gain(&rc, 0.95f);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, 0.95f, rc.config.learning_gain);
    
    // 测试无效值
    result = cal_repetitive_control_set_learning_gain(&rc, 1.5f);
    TEST_ASSERT_EQUAL(CAL_ERROR_OUT_OF_RANGE, result);
}

// ============================================================================
// 主测试运行器
// ============================================================================

int main(void) {
    UnityBegin("test_torque_ripple_suppression.c");
    
    // 谐波注入测试
    RUN_TEST(test_harmonic_injection_init);
    RUN_TEST(test_harmonic_injection_null_pointer);
    RUN_TEST(test_harmonic_injection_single_harmonic);
    RUN_TEST(test_harmonic_injection_multiple_harmonics);
    RUN_TEST(test_harmonic_injection_limiting);
    RUN_TEST(test_harmonic_injection_set_harmonic);
    
    // 重复控制测试
    RUN_TEST(test_repetitive_control_init);
    RUN_TEST(test_repetitive_control_null_pointer);
    RUN_TEST(test_repetitive_control_invalid_params);
    RUN_TEST(test_repetitive_control_execute_basic);
    RUN_TEST(test_repetitive_control_periodic_learning);
    RUN_TEST(test_repetitive_control_output_limiting);
    RUN_TEST(test_repetitive_control_reset);
    RUN_TEST(test_repetitive_control_set_learning_gain);
    
    return UnityEnd();
}
