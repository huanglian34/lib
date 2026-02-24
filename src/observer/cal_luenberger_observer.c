/**
 * @file cal_luenberger_observer.c
 * @brief 龙伯格观测器实现
 */

#include "cal_luenberger_observer.h"
#include "cal_math.h"
#include <string.h>
#include <stdlib.h>

/**
 * @brief 初始化龙伯格观测器
 */
cal_error_t cal_luenberger_init(cal_luenberger_t* observer, 
                                const cal_luenberger_config_t* config) {
    // 参数验证
    if (observer == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->state_dim == 0 || config->output_dim == 0 || 
        config->input_dim == 0 || config->sample_time <= 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 验证矩阵维度
    if (config->A.rows != config->state_dim || config->A.cols != config->state_dim ||
        config->B.rows != config->state_dim || config->B.cols != config->input_dim ||
        config->C.rows != config->output_dim || config->C.cols != config->state_dim ||
        config->L.rows != config->state_dim || config->L.cols != config->output_dim) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    // 复制配置
    observer->config = *config;
    
    // 分配状态向量
    observer->x_est.rows = config->state_dim;
    observer->x_est.cols = 1;
    observer->x_est.data = (cal_real_t*)calloc(config->state_dim, sizeof(cal_real_t));
    if (observer->x_est.data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 分配输出向量
    observer->y_est.rows = config->output_dim;
    observer->y_est.cols = 1;
    observer->y_est.data = (cal_real_t*)calloc(config->output_dim, sizeof(cal_real_t));
    if (observer->y_est.data == NULL) {
        free(observer->x_est.data);
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 分配临时缓冲区
    observer->temp_n1.rows = config->state_dim;
    observer->temp_n1.cols = 1;
    observer->temp_n1.data = (cal_real_t*)calloc(config->state_dim, sizeof(cal_real_t));
    if (observer->temp_n1.data == NULL) {
        free(observer->x_est.data);
        free(observer->y_est.data);
        return CAL_ERROR_NULL_POINTER;
    }
    
    observer->temp_n2.rows = config->state_dim;
    observer->temp_n2.cols = 1;
    observer->temp_n2.data = (cal_real_t*)calloc(config->state_dim, sizeof(cal_real_t));
    if (observer->temp_n2.data == NULL) {
        free(observer->x_est.data);
        free(observer->y_est.data);
        free(observer->temp_n1.data);
        return CAL_ERROR_NULL_POINTER;
    }
    
    observer->temp_p1.rows = config->output_dim;
    observer->temp_p1.cols = 1;
    observer->temp_p1.data = (cal_real_t*)calloc(config->output_dim, sizeof(cal_real_t));
    if (observer->temp_p1.data == NULL) {
        free(observer->x_est.data);
        free(observer->y_est.data);
        free(observer->temp_n1.data);
        free(observer->temp_n2.data);
        return CAL_ERROR_NULL_POINTER;
    }
    
    return CAL_OK;
}

/**
 * @brief 释放龙伯格观测器资源
 */
cal_error_t cal_luenberger_free(cal_luenberger_t* observer) {
    if (observer == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (observer->x_est.data != NULL) {
        free(observer->x_est.data);
        observer->x_est.data = NULL;
    }
    
    if (observer->y_est.data != NULL) {
        free(observer->y_est.data);
        observer->y_est.data = NULL;
    }
    
    if (observer->temp_n1.data != NULL) {
        free(observer->temp_n1.data);
        observer->temp_n1.data = NULL;
    }
    
    if (observer->temp_n2.data != NULL) {
        free(observer->temp_n2.data);
        observer->temp_n2.data = NULL;
    }
    
    if (observer->temp_p1.data != NULL) {
        free(observer->temp_p1.data);
        observer->temp_p1.data = NULL;
    }
    
    return CAL_OK;
}

/**
 * @brief 执行龙伯格观测器
 * 
 * 观测器方程：
 * x_est(k+1) = A*x_est(k) + B*u(k) + L*(y(k) - C*x_est(k))
 */
cal_error_t cal_luenberger_execute(cal_luenberger_t* observer,
                                   const cal_matrix_t* u,
                                   const cal_matrix_t* y) {
    // 参数验证
    if (observer == NULL || u == NULL || y == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 验证输入输出维度
    if (u->rows != observer->config.input_dim || u->cols != 1 ||
        y->rows != observer->config.output_dim || y->cols != 1) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    cal_error_t err;
    
    // 步骤1: 计算 y_est = C * x_est
    err = cal_matrix_multiply(&observer->config.C, &observer->x_est, &observer->y_est);
    if (err != CAL_OK) {
        return err;
    }
    
    // 步骤2: 计算输出误差 e = y - y_est
    err = cal_matrix_sub(y, &observer->y_est, &observer->temp_p1);
    if (err != CAL_OK) {
        return err;
    }
    
    // 步骤3: 计算校正项 L * e
    err = cal_matrix_multiply(&observer->config.L, &observer->temp_p1, &observer->temp_n1);
    if (err != CAL_OK) {
        return err;
    }
    
    // 步骤4: 计算 A * x_est
    err = cal_matrix_multiply(&observer->config.A, &observer->x_est, &observer->temp_n2);
    if (err != CAL_OK) {
        return err;
    }
    
    // 步骤5: 计算 B * u 并加到 temp_n2
    cal_matrix_t temp_bu;
    temp_bu.rows = observer->config.state_dim;
    temp_bu.cols = 1;
    temp_bu.data = (cal_real_t*)calloc(observer->config.state_dim, sizeof(cal_real_t));
    if (temp_bu.data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    err = cal_matrix_multiply(&observer->config.B, u, &temp_bu);
    if (err != CAL_OK) {
        free(temp_bu.data);
        return err;
    }
    
    // temp_n2 = A*x_est + B*u
    for (uint32_t i = 0; i < observer->config.state_dim; i++) {
        observer->temp_n2.data[i] += temp_bu.data[i];
    }
    free(temp_bu.data);
    
    // 步骤6: x_est(k+1) = A*x_est + B*u + L*e
    for (uint32_t i = 0; i < observer->config.state_dim; i++) {
        observer->x_est.data[i] = observer->temp_n2.data[i] + observer->temp_n1.data[i];
    }
    
    return CAL_OK;
}

/**
 * @brief 获取估计的状态向量
 */
cal_error_t cal_luenberger_get_state(const cal_luenberger_t* observer,
                                     cal_matrix_t* x_est) {
    if (observer == NULL || x_est == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (x_est->rows != observer->config.state_dim || x_est->cols != 1) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    // 复制状态向量
    memcpy(x_est->data, observer->x_est.data, 
           observer->config.state_dim * sizeof(cal_real_t));
    
    return CAL_OK;
}

/**
 * @brief 设置初始状态估计
 */
cal_error_t cal_luenberger_set_initial_state(cal_luenberger_t* observer,
                                             const cal_matrix_t* x0) {
    if (observer == NULL || x0 == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (x0->rows != observer->config.state_dim || x0->cols != 1) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    // 复制初始状态
    memcpy(observer->x_est.data, x0->data, 
           observer->config.state_dim * sizeof(cal_real_t));
    
    return CAL_OK;
}

/**
 * @brief 重置龙伯格观测器状态
 */
cal_error_t cal_luenberger_reset(cal_luenberger_t* observer) {
    if (observer == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 清零所有状态
    memset(observer->x_est.data, 0, observer->config.state_dim * sizeof(cal_real_t));
    memset(observer->y_est.data, 0, observer->config.output_dim * sizeof(cal_real_t));
    memset(observer->temp_n1.data, 0, observer->config.state_dim * sizeof(cal_real_t));
    memset(observer->temp_n2.data, 0, observer->config.state_dim * sizeof(cal_real_t));
    memset(observer->temp_p1.data, 0, observer->config.output_dim * sizeof(cal_real_t));
    
    return CAL_OK;
}

/**
 * @brief 设计观测器增益矩阵（极点配置法）
 * 
 * 注意：这是一个简化的实现，仅适用于单输出系统（p=1）
 * 对于多输出系统，需要使用更复杂的算法
 */
cal_error_t cal_luenberger_design_gain(const cal_matrix_t* A,
                                       const cal_matrix_t* C,
                                       const cal_real_t* poles,
                                       cal_matrix_t* L) {
    // 参数验证
    if (A == NULL || C == NULL || poles == NULL || L == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (A->rows != A->cols) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    uint32_t n = A->rows;
    
    if (C->cols != n || L->rows != n) {
        return CAL_ERROR_MATRIX_DIMENSION;
    }
    
    // 对于单输出系统（C是1xn矩阵），可以使用Ackermann公式
    // 但这需要计算可观测性矩阵和特征多项式
    // 这里提供一个简化的实现，实际应用中建议使用MATLAB等工具离线计算
    
    // 简化实现：对于2阶系统的直接公式
    if (n == 2 && C->rows == 1) {
        // 对于2阶系统: A = [a11 a12; a21 a22], C = [c1 c2]
        // 期望特征多项式: s^2 + p1*s + p0 = 0
        // 其中 p1 = -(pole[0] + pole[1]), p0 = pole[0] * pole[1]
        
        cal_real_t p1 = -(poles[0] + poles[1]);
        cal_real_t p0 = poles[0] * poles[1];
        
        // 实际特征多项式系数
        cal_real_t a1 = -(A->data[0] + A->data[3]);  // -(a11 + a22)
        cal_real_t a0 = A->data[0] * A->data[3] - A->data[1] * A->data[2];  // det(A)
        
        // 增益计算（简化公式）
        cal_real_t c1 = C->data[0];
        cal_real_t c2 = C->data[1];
        
        if (cal_abs(c1) < 1e-10 && cal_abs(c2) < 1e-10) {
            return CAL_ERROR_INVALID_PARAM;  // C矩阵不可观
        }
        
        // 使用Ackermann公式的简化版本
        L->data[0] = (p1 - a1) * c1 + (p0 - a0) * c2;
        L->data[1] = (p1 - a1) * c2;
        
        return CAL_OK;
    }
    
    // 对于更高阶系统，返回未实现错误
    // 实际应用中应该使用数值方法或离线计算工具
    return CAL_ERROR_NOT_IMPLEMENTED;
}
