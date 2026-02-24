/**
 * @file cal_least_squares.c
 * @brief 最小二乘拟合算法实现
 */

#include "cal_least_squares.h"
#include "cal_math.h"
#include "cal_matrix.h"
#include <math.h>
#include <stdlib.h>

/**
 * @brief 计算决定系数 R²
 * 
 * R² = 1 - (SS_res / SS_tot)
 * SS_res = Σ(yi - y_pred_i)²  (残差平方和)
 * SS_tot = Σ(yi - y_mean)²    (总平方和)
 * 
 * @param[in] y 实际y值数组
 * @param[in] y_pred 预测y值数组
 * @param[in] n 数据点数量
 * @return R²值
 */
static cal_real_t calculate_r_squared(
    const cal_real_t* y,
    const cal_real_t* y_pred,
    uint32_t n
) {
    // 计算y的平均值
    cal_real_t y_mean = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        y_mean += y[i];
    }
    y_mean /= n;
    
    // 计算SS_res和SS_tot
    cal_real_t ss_res = 0.0;
    cal_real_t ss_tot = 0.0;
    
    for (uint32_t i = 0; i < n; i++) {
        cal_real_t residual = y[i] - y_pred[i];
        cal_real_t deviation = y[i] - y_mean;
        ss_res += residual * residual;
        ss_tot += deviation * deviation;
    }
    
    // 避免除零
    if (ss_tot < (cal_real_t)1e-10) {
        return (cal_real_t)1.0;  // 所有y值相同，完美拟合
    }
    
    cal_real_t r_squared = (cal_real_t)1.0 - (ss_res / ss_tot);
    
    // 确保R²在[0, 1]范围内（数值误差可能导致略微超出）
    if (r_squared < (cal_real_t)0.0) r_squared = (cal_real_t)0.0;
    if (r_squared > (cal_real_t)1.0) r_squared = (cal_real_t)1.0;
    
    return r_squared;
}

cal_error_t cal_linear_least_squares(
    const cal_real_t* x,
    const cal_real_t* y,
    uint32_t n,
    cal_linear_fit_result_t* result
) {
    // 参数验证
    if (x == NULL || y == NULL || result == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (n < 2) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 计算所需的统计量
    cal_real_t sum_x = 0.0;
    cal_real_t sum_y = 0.0;
    cal_real_t sum_xy = 0.0;
    cal_real_t sum_x2 = 0.0;
    
    for (uint32_t i = 0; i < n; i++) {
        sum_x += x[i];
        sum_y += y[i];
        sum_xy += x[i] * y[i];
        sum_x2 += x[i] * x[i];
    }
    
    // 计算分母
    cal_real_t denominator = n * sum_x2 - sum_x * sum_x;
    
    // 检查除零（所有x值相同）
    if (fabs(denominator) < (cal_real_t)1e-10) {
        return CAL_ERROR_DIVISION_BY_ZERO;
    }
    
    // 计算斜率和截距
    result->slope = (n * sum_xy - sum_x * sum_y) / denominator;
    result->intercept = (sum_y - result->slope * sum_x) / n;
    
    // 计算预测值和R²
    cal_real_t* y_pred = (cal_real_t*)malloc(n * sizeof(cal_real_t));
    if (y_pred == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    for (uint32_t i = 0; i < n; i++) {
        y_pred[i] = result->slope * x[i] + result->intercept;
    }
    
    result->r_squared = calculate_r_squared(y, y_pred, n);
    
    free(y_pred);
    
    return CAL_OK;
}

cal_error_t cal_polynomial_fit(
    const cal_real_t* x,
    const cal_real_t* y,
    uint32_t n,
    uint32_t degree,
    cal_polynomial_fit_result_t* result
) {
    // 参数验证
    if (x == NULL || y == NULL || result == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (result->coefficients == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (n <= degree) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // 限制最大阶数以避免数值不稳定
    if (degree > 10) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    uint32_t m = degree + 1;  // 系数数量
    
    // 分配工作矩阵
    // X: n x m 范德蒙德矩阵
    // XtX: m x m 矩阵 (X^T * X)
    // Xty: m x 1 向量 (X^T * y)
    
    cal_real_t* X = (cal_real_t*)malloc(n * m * sizeof(cal_real_t));
    cal_real_t* XtX = (cal_real_t*)malloc(m * m * sizeof(cal_real_t));
    cal_real_t* Xty = (cal_real_t*)malloc(m * sizeof(cal_real_t));
    
    if (X == NULL || XtX == NULL || Xty == NULL) {
        free(X);
        free(XtX);
        free(Xty);
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 构建范德蒙德矩阵 X
    // X[i][j] = x[i]^j
    for (uint32_t i = 0; i < n; i++) {
        cal_real_t x_power = (cal_real_t)1.0;
        for (uint32_t j = 0; j < m; j++) {
            X[i * m + j] = x_power;
            x_power *= x[i];
        }
    }
    
    // 计算 X^T * X
    for (uint32_t i = 0; i < m; i++) {
        for (uint32_t j = 0; j < m; j++) {
            cal_real_t sum = 0.0;
            for (uint32_t k = 0; k < n; k++) {
                sum += X[k * m + i] * X[k * m + j];
            }
            XtX[i * m + j] = sum;
        }
    }
    
    // 计算 X^T * y
    for (uint32_t i = 0; i < m; i++) {
        cal_real_t sum = 0.0;
        for (uint32_t k = 0; k < n; k++) {
            sum += X[k * m + i] * y[k];
        }
        Xty[i] = sum;
    }
    
    // 使用高斯消元法求解 XtX * coefficients = Xty
    // 创建增广矩阵 [XtX | Xty]
    cal_real_t* augmented = (cal_real_t*)malloc(m * (m + 1) * sizeof(cal_real_t));
    if (augmented == NULL) {
        free(X);
        free(XtX);
        free(Xty);
        return CAL_ERROR_NULL_POINTER;
    }
    
    for (uint32_t i = 0; i < m; i++) {
        for (uint32_t j = 0; j < m; j++) {
            augmented[i * (m + 1) + j] = XtX[i * m + j];
        }
        augmented[i * (m + 1) + m] = Xty[i];
    }
    
    // 高斯消元 - 前向消元
    for (uint32_t k = 0; k < m; k++) {
        // 寻找主元
        uint32_t pivot_row = k;
        cal_real_t max_val = (cal_real_t)fabs(augmented[k * (m + 1) + k]);
        
        for (uint32_t i = k + 1; i < m; i++) {
            cal_real_t val = (cal_real_t)fabs(augmented[i * (m + 1) + k]);
            if (val > max_val) {
                max_val = val;
                pivot_row = i;
            }
        }
        
        // 检查奇异性
        if (max_val < (cal_real_t)1e-10) {
            free(X);
            free(XtX);
            free(Xty);
            free(augmented);
            return CAL_ERROR_SINGULAR_MATRIX;
        }
        
        // 交换行
        if (pivot_row != k) {
            for (uint32_t j = 0; j <= m; j++) {
                cal_real_t temp = augmented[k * (m + 1) + j];
                augmented[k * (m + 1) + j] = augmented[pivot_row * (m + 1) + j];
                augmented[pivot_row * (m + 1) + j] = temp;
            }
        }
        
        // 消元
        for (uint32_t i = k + 1; i < m; i++) {
            cal_real_t factor = augmented[i * (m + 1) + k] / augmented[k * (m + 1) + k];
            for (uint32_t j = k; j <= m; j++) {
                augmented[i * (m + 1) + j] -= factor * augmented[k * (m + 1) + j];
            }
        }
    }
    
    // 回代求解
    for (int i = m - 1; i >= 0; i--) {
        cal_real_t sum = augmented[i * (m + 1) + m];
        for (uint32_t j = i + 1; j < m; j++) {
            sum -= augmented[i * (m + 1) + j] * result->coefficients[j];
        }
        result->coefficients[i] = sum / augmented[i * (m + 1) + i];
    }
    
    result->degree = degree;
    
    // 计算预测值和R²
    cal_real_t* y_pred = (cal_real_t*)malloc(n * sizeof(cal_real_t));
    if (y_pred == NULL) {
        free(X);
        free(XtX);
        free(Xty);
        free(augmented);
        return CAL_ERROR_NULL_POINTER;
    }
    
    for (uint32_t i = 0; i < n; i++) {
        y_pred[i] = (cal_real_t)0.0;
        cal_real_t x_power = (cal_real_t)1.0;
        for (uint32_t j = 0; j <= degree; j++) {
            y_pred[i] += result->coefficients[j] * x_power;
            x_power *= x[i];
        }
    }
    
    result->r_squared = calculate_r_squared(y, y_pred, n);
    
    // 清理
    free(X);
    free(XtX);
    free(Xty);
    free(augmented);
    free(y_pred);
    
    return CAL_OK;
}

cal_error_t cal_polynomial_evaluate(
    const cal_polynomial_fit_result_t* result,
    cal_real_t x,
    cal_real_t* y
) {
    // 参数验证
    if (result == NULL || y == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (result->coefficients == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 使用霍纳法则（Horner's method）计算多项式值
    // y = a0 + x*(a1 + x*(a2 + x*(a3 + ...)))
    *y = result->coefficients[result->degree];
    
    for (int i = result->degree - 1; i >= 0; i--) {
        *y = *y * x + result->coefficients[i];
    }
    
    return CAL_OK;
}
