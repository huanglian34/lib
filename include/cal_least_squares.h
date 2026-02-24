/**
 * @file cal_least_squares.h
 * @brief 最小二乘拟合算法
 * 
 * 本模块提供线性最小二乘拟合和多项式拟合算法实现。
 * 
 * 功能：
 * - 线性最小二乘拟合（y = a*x + b）
 * - 多项式拟合（y = a0 + a1*x + a2*x^2 + ... + an*x^n）
 * 
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_LEAST_SQUARES_H
#define CAL_LEAST_SQUARES_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 线性最小二乘拟合结果结构
 */
typedef struct {
    cal_real_t slope;       /**< 斜率 a */
    cal_real_t intercept;   /**< 截距 b */
    cal_real_t r_squared;   /**< 决定系数 R² (拟合优度) */
} cal_linear_fit_result_t;

/**
 * @brief 多项式拟合结果结构
 */
typedef struct {
    cal_real_t* coefficients;  /**< 多项式系数数组 [a0, a1, a2, ..., an] */
    uint32_t degree;           /**< 多项式阶数 n */
    cal_real_t r_squared;      /**< 决定系数 R² (拟合优度) */
} cal_polynomial_fit_result_t;

/**
 * @brief 线性最小二乘拟合
 * 
 * 使用最小二乘法拟合线性模型 y = a*x + b
 * 
 * 算法原理：
 * 最小化误差平方和 Σ(yi - (a*xi + b))²
 * 
 * 正规方程：
 * a = (n*Σ(xi*yi) - Σxi*Σyi) / (n*Σ(xi²) - (Σxi)²)
 * b = (Σyi - a*Σxi) / n
 * 
 * @param[in] x 输入数据点的x坐标数组
 * @param[in] y 输入数据点的y坐标数组
 * @param[in] n 数据点数量（至少需要2个点）
 * @param[out] result 拟合结果（斜率、截距、R²）
 * 
 * @return CAL_OK 成功
 * @return CAL_ERROR_NULL_POINTER 输入指针为空
 * @return CAL_ERROR_INVALID_PARAM 数据点数量不足（n < 2）
 * @return CAL_ERROR_DIVISION_BY_ZERO x数据点全部相同（无法拟合）
 * 
 * @note R²值范围[0, 1]，越接近1表示拟合越好
 * @note 如果所有x值相同，无法进行线性拟合
 */
cal_error_t cal_linear_least_squares(
    const cal_real_t* x,
    const cal_real_t* y,
    uint32_t n,
    cal_linear_fit_result_t* result
);

/**
 * @brief 多项式拟合
 * 
 * 使用最小二乘法拟合多项式模型 y = a0 + a1*x + a2*x² + ... + an*x^n
 * 
 * 算法原理：
 * 构建范德蒙德矩阵（Vandermonde matrix）并求解正规方程
 * X^T * X * a = X^T * y
 * 
 * 其中 X 是范德蒙德矩阵：
 * [1  x1  x1²  ...  x1^n]
 * [1  x2  x2²  ...  x2^n]
 * [... ... ... ... ...]
 * [1  xm  xm²  ...  xm^n]
 * 
 * @param[in] x 输入数据点的x坐标数组
 * @param[in] y 输入数据点的y坐标数组
 * @param[in] n 数据点数量
 * @param[in] degree 多项式阶数（0表示常数，1表示线性，2表示二次，等等）
 * @param[out] result 拟合结果（系数数组、阶数、R²）
 * 
 * @return CAL_OK 成功
 * @return CAL_ERROR_NULL_POINTER 输入指针为空
 * @return CAL_ERROR_INVALID_PARAM 参数无效（n <= degree 或 degree过大）
 * @return CAL_ERROR_SINGULAR_MATRIX 矩阵奇异，无法求解
 * 
 * @note 数据点数量必须大于多项式阶数（n > degree）
 * @note 调用者需要预先分配 result->coefficients 数组，大小为 (degree + 1)
 * @note 高阶多项式（degree > 5）可能导致数值不稳定
 * @note R²值范围[0, 1]，越接近1表示拟合越好
 * 
 * @warning 多项式拟合对数据范围敏感，建议对数据进行归一化处理
 */
cal_error_t cal_polynomial_fit(
    const cal_real_t* x,
    const cal_real_t* y,
    uint32_t n,
    uint32_t degree,
    cal_polynomial_fit_result_t* result
);

/**
 * @brief 使用多项式拟合结果计算预测值
 * 
 * 根据拟合得到的多项式系数，计算给定x值对应的y值
 * y = a0 + a1*x + a2*x² + ... + an*x^n
 * 
 * @param[in] result 多项式拟合结果
 * @param[in] x 输入x值
 * @param[out] y 输出预测的y值
 * 
 * @return CAL_OK 成功
 * @return CAL_ERROR_NULL_POINTER 输入指针为空
 */
cal_error_t cal_polynomial_evaluate(
    const cal_polynomial_fit_result_t* result,
    cal_real_t x,
    cal_real_t* y
);

#ifdef __cplusplus
}
#endif

#endif /* CAL_LEAST_SQUARES_H */
