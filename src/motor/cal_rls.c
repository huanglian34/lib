/**
 * @file cal_rls.c
 * @brief 递推最小二乘法（RLS）参数辨识算法实现
 */

#include "cal_rls.h"
#include "cal_math.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

/**
 * @brief 初始化RLS算法
 */
cal_error_t cal_rls_init(cal_rls_t* rls, const cal_rls_config_t* config) {
    // 参数验证
    if (rls == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->param_count == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->forgetting_factor <= 0.0 || config->forgetting_factor > 1.0) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    if (config->initial_covariance <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 复制配置
    rls->config = *config;
    
    uint32_t n = config->param_count;
    
    // 分配内存
    rls->theta = (cal_real_t*)calloc(n, sizeof(cal_real_t));
    rls->P = (cal_real_t*)calloc(n * n, sizeof(cal_real_t));
    rls->K = (cal_real_t*)calloc(n, sizeof(cal_real_t));
    rls->temp_vector = (cal_real_t*)calloc(n, sizeof(cal_real_t));
    rls->temp_matrix = (cal_real_t*)calloc(n * n, sizeof(cal_real_t));
    
    // 检查内存分配
    if (rls->theta == NULL || rls->P == NULL || rls->K == NULL || 
        rls->temp_vector == NULL || rls->temp_matrix == NULL) {
        // 清理已分配的内存
        if (rls->theta != NULL) free(rls->theta);
        if (rls->P != NULL) free(rls->P);
        if (rls->K != NULL) free(rls->K);
        if (rls->temp_vector != NULL) free(rls->temp_vector);
        if (rls->temp_matrix != NULL) free(rls->temp_matrix);
        
        rls->theta = NULL;
        rls->P = NULL;
        rls->K = NULL;
        rls->temp_vector = NULL;
        rls->temp_matrix = NULL;
        
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // 初始化参数估计向量为零
    memset(rls->theta, 0, n * sizeof(cal_real_t));
    
    // 初始化协方差矩阵为对角矩阵 P = initial_covariance * I
    memset(rls->P, 0, n * n * sizeof(cal_real_t));
    for (uint32_t i = 0; i < n; i++) {
        rls->P[i * n + i] = config->initial_covariance;
    }
    
    // 初始化更新计数器
    rls->update_count = 0;
    
    return CAL_OK;
}

/**
 * @brief 更新RLS参数估计
 * 
 * 实现标准RLS递推公式：
 * 1. 计算增益向量: K(k) = P(k-1) * φ(k) / (λ + φ(k)^T * P(k-1) * φ(k))
 * 2. 更新参数估计: θ(k) = θ(k-1) + K(k) * (y(k) - φ(k)^T * θ(k-1))
 * 3. 更新协方差矩阵: P(k) = (P(k-1) - K(k) * φ(k)^T * P(k-1)) / λ
 */
cal_error_t cal_rls_update(cal_rls_t* rls, const cal_real_t* phi, cal_real_t y) {
    // 参数验证
    if (rls == NULL || phi == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (rls->theta == NULL || rls->P == NULL || rls->K == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    uint32_t n = rls->config.param_count;
    cal_real_t lambda = rls->config.forgetting_factor;
    
    // 步骤1: 计算 temp_vector = P * φ
    // temp_vector[i] = sum(P[i][j] * phi[j])
    for (uint32_t i = 0; i < n; i++) {
        rls->temp_vector[i] = 0.0;
        for (uint32_t j = 0; j < n; j++) {
            rls->temp_vector[i] += rls->P[i * n + j] * phi[j];
        }
    }
    
    // 步骤2: 计算分母 denominator = λ + φ^T * P * φ = λ + φ^T * temp_vector
    cal_real_t denominator = lambda;
    for (uint32_t i = 0; i < n; i++) {
        denominator += phi[i] * rls->temp_vector[i];
    }
    
    // 检查除零
    if (fabs(denominator) < 1e-10) {
        return CAL_ERROR_DIVISION_BY_ZERO;
    }
    
    // 步骤3: 计算增益向量 K = temp_vector / denominator
    for (uint32_t i = 0; i < n; i++) {
        rls->K[i] = rls->temp_vector[i] / denominator;
    }
    
    // 步骤4: 计算预测误差 e = y - φ^T * θ
    cal_real_t prediction = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        prediction += phi[i] * rls->theta[i];
    }
    cal_real_t error = y - prediction;
    
    // 步骤5: 更新参数估计 θ = θ + K * e
    for (uint32_t i = 0; i < n; i++) {
        rls->theta[i] += rls->K[i] * error;
    }
    
    // 步骤6: 更新协方差矩阵 P = (P - K * φ^T * P) / λ
    // 首先计算 temp_matrix = K * φ^T * P
    // temp_matrix[i][j] = K[i] * phi^T * P[*][j] = K[i] * temp_vector[j]
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j < n; j++) {
            rls->temp_matrix[i * n + j] = rls->K[i] * rls->temp_vector[j];
        }
    }
    
    // 然后更新 P = (P - temp_matrix) / λ
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j < n; j++) {
            rls->P[i * n + j] = (rls->P[i * n + j] - rls->temp_matrix[i * n + j]) / lambda;
        }
    }
    
    // 增加更新计数
    rls->update_count++;
    
    return CAL_OK;
}

/**
 * @brief 获取当前参数估计值
 */
cal_error_t cal_rls_get_parameters(const cal_rls_t* rls, cal_real_t* theta) {
    // 参数验证
    if (rls == NULL || theta == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (rls->theta == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 复制参数估计值
    memcpy(theta, rls->theta, rls->config.param_count * sizeof(cal_real_t));
    
    return CAL_OK;
}

/**
 * @brief 设置遗忘因子
 */
cal_error_t cal_rls_set_forgetting_factor(cal_rls_t* rls, cal_real_t forgetting_factor) {
    // 参数验证
    if (rls == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (forgetting_factor <= 0.0 || forgetting_factor > 1.0) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // 更新遗忘因子
    rls->config.forgetting_factor = forgetting_factor;
    
    return CAL_OK;
}

/**
 * @brief 重置RLS算法
 */
cal_error_t cal_rls_reset(cal_rls_t* rls) {
    if (rls == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    uint32_t n = rls->config.param_count;
    
    // 重置参数估计向量为零
    if (rls->theta != NULL) {
        memset(rls->theta, 0, n * sizeof(cal_real_t));
    }
    
    // 重置协方差矩阵为对角矩阵
    if (rls->P != NULL) {
        memset(rls->P, 0, n * n * sizeof(cal_real_t));
        for (uint32_t i = 0; i < n; i++) {
            rls->P[i * n + i] = rls->config.initial_covariance;
        }
    }
    
    // 重置更新计数器
    rls->update_count = 0;
    
    return CAL_OK;
}

/**
 * @brief 释放RLS算法资源
 */
cal_error_t cal_rls_deinit(cal_rls_t* rls) {
    if (rls == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 释放所有分配的内存
    if (rls->theta != NULL) {
        free(rls->theta);
        rls->theta = NULL;
    }
    
    if (rls->P != NULL) {
        free(rls->P);
        rls->P = NULL;
    }
    
    if (rls->K != NULL) {
        free(rls->K);
        rls->K = NULL;
    }
    
    if (rls->temp_vector != NULL) {
        free(rls->temp_vector);
        rls->temp_vector = NULL;
    }
    
    if (rls->temp_matrix != NULL) {
        free(rls->temp_matrix);
        rls->temp_matrix = NULL;
    }
    
    // 重置更新计数器
    rls->update_count = 0;
    
    return CAL_OK;
}
