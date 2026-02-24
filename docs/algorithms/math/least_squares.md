# 最小二乘拟合 / Least Squares Fitting

## 概述 / Overview

最小二乘法是一种数学优化技术，通过最小化误差的平方和来寻找数据的最佳函数匹配。它是数据拟合、参数估计和回归分析中最常用的方法之一。

Least squares is a mathematical optimization technique that finds the best function match for data by minimizing the sum of squared errors. It is one of the most commonly used methods in data fitting, parameter estimation, and regression analysis.

## 数学原理 / Mathematical Principles

### 线性最小二乘 / Linear Least Squares

给定数据点 $(x_1, y_1), (x_2, y_2), \ldots, (x_n, y_n)$，寻找函数 $f(x)$ 使得：

$$\min \sum_{i=1}^{n} [y_i - f(x_i)]^2$$

对于线性模型 $f(x) = a_0 + a_1 x + a_2 x^2 + \cdots + a_m x^m$，可以写成矩阵形式：

$$\mathbf{y} = \mathbf{X}\mathbf{a} + \mathbf{e}$$

其中：
- $\mathbf{y} = [y_1, y_2, \ldots, y_n]^T$ 是观测值向量
- $\mathbf{X}$ 是设计矩阵（Vandermonde矩阵）
- $\mathbf{a} = [a_0, a_1, \ldots, a_m]^T$ 是待求系数
- $\mathbf{e}$ 是误差向量

设计矩阵：

$$\mathbf{X} = \begin{bmatrix}
1 & x_1 & x_1^2 & \cdots & x_1^m \\
1 & x_2 & x_2^2 & \cdots & x_2^m \\
\vdots & \vdots & \vdots & \ddots & \vdots \\
1 & x_n & x_n^2 & \cdots & x_n^m
\end{bmatrix}$$

### 正规方程 / Normal Equations

最小二乘解满足正规方程：

$$\mathbf{X}^T\mathbf{X}\mathbf{a} = \mathbf{X}^T\mathbf{y}$$

解为：

$$\mathbf{a} = (\mathbf{X}^T\mathbf{X})^{-1}\mathbf{X}^T\mathbf{y}$$

### 加权最小二乘 / Weighted Least Squares

当数据点具有不同的可靠性时，使用加权最小二乘：

$$\min \sum_{i=1}^{n} w_i[y_i - f(x_i)]^2$$

正规方程变为：

$$\mathbf{X}^T\mathbf{W}\mathbf{X}\mathbf{a} = \mathbf{X}^T\mathbf{W}\mathbf{y}$$

其中 $\mathbf{W} = \text{diag}(w_1, w_2, \ldots, w_n)$ 是权重矩阵。

### 非线性最小二乘 / Nonlinear Least Squares

对于非线性模型 $f(x, \mathbf{a})$，使用迭代方法（如Gauss-Newton法、Levenberg-Marquardt法）求解。

## 算法步骤 / Algorithm Steps

### 线性最小二乘步骤

1. **构建设计矩阵** / Build Design Matrix
   - 根据拟合模型构建 $\mathbf{X}$
   - 对于多项式拟合：$X_{ij} = x_i^j$

2. **计算正规方程矩阵** / Compute Normal Equation Matrix
   - 计算 $\mathbf{A} = \mathbf{X}^T\mathbf{X}$
   - 计算 $\mathbf{b} = \mathbf{X}^T\mathbf{y}$

3. **求解线性方程组** / Solve Linear System
   - 使用Cholesky分解或QR分解
   - 得到系数 $\mathbf{a}$

4. **计算拟合质量** / Evaluate Fit Quality
   - 计算残差：$r_i = y_i - f(x_i)$
   - 计算决定系数 $R^2$

## 参数说明 / Parameters

| 参数 | 说明 | 典型值 |
|------|------|--------|
| `n` | 数据点数量 | 10-10000 |
| `m` | 多项式阶数 | 1-10 |
| `x[]` | 自变量数组 | 问题相关 |
| `y[]` | 因变量数组 | 问题相关 |
| `weights[]` | 权重数组（可选） | 0-1 |
| `method` | 求解方法 | NORMAL/QR/SVD |

## 拟合质量评估 / Fit Quality Metrics

### 1. 残差平方和 / Sum of Squared Residuals (SSR)
$$\text{SSR} = \sum_{i=1}^{n} (y_i - \hat{y}_i)^2$$

### 2. 决定系数 / Coefficient of Determination ($R^2$)
$$R^2 = 1 - \frac{\text{SSR}}{\text{SST}} = 1 - \frac{\sum(y_i - \hat{y}_i)^2}{\sum(y_i - \bar{y})^2}$$

$R^2$ 越接近1，拟合效果越好。

### 3. 均方根误差 / Root Mean Square Error (RMSE)
$$\text{RMSE} = \sqrt{\frac{1}{n}\sum_{i=1}^{n}(y_i - \hat{y}_i)^2}$$

## 使用场景 / Use Cases

1. **传感器标定** / Sensor Calibration
   - 温度传感器线性化
   - 压力传感器校准
   - ADC非线性补偿

2. **系统辨识** / System Identification
   - 电机参数辨识
   - 传递函数拟合
   - 状态空间模型参数估计

3. **曲线拟合** / Curve Fitting
   - 实验数据拟合
   - 趋势分析
   - 数据平滑

4. **预测和外推** / Prediction and Extrapolation
   - 趋势预测
   - 缺失数据填充
   - 信号重建

## 优缺点 / Pros and Cons

### 优点 / Advantages
- **理论完善**：有坚实的统计学基础
- **计算高效**：线性问题有闭式解
- **易于实现**：算法简单直观
- **最优性**：在高斯噪声下是最优估计
- **可扩展**：支持加权、约束等扩展

### 缺点 / Disadvantages
- **对异常值敏感**：平方误差放大异常值影响
- **过拟合风险**：高阶多项式可能过拟合
- **数值稳定性**：正规方程可能病态
- **线性假设**：基本方法仅适用于线性模型

## 代码示例 / Code Example

```c
#include "cal_least_squares.h"
#include <stdio.h>
#include <math.h>

int main(void) {
    // 示例1：线性拟合
    printf("=== 示例1：线性拟合 y = a + bx ===\n");
    
    // 数据点（带噪声的线性数据）
    float x_data[] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f};
    float y_data[] = {2.1f, 3.9f, 6.2f, 7.8f, 10.1f, 11.9f};
    uint32_t n_points = 6;
    
    // 线性拟合（1阶多项式）
    cal_least_squares_t ls;
    cal_error_t err = cal_least_squares_init(&ls, n_points, 1);
    
    if (err != CAL_OK) {
        printf("初始化失败\n");
        return -1;
    }
    
    // 执行拟合
    float coeffs[2];  // a0 + a1*x
    err = cal_least_squares_fit(&ls, x_data, y_data, coeffs);
    
    if (err == CAL_OK) {
        printf("拟合结果: y = %.4f + %.4f*x\n", coeffs[0], coeffs[1]);
        
        // 计算拟合质量
        float r_squared = cal_least_squares_r_squared(&ls);
        float rmse = cal_least_squares_rmse(&ls);
        printf("R² = %.6f\n", r_squared);
        printf("RMSE = %.6f\n", rmse);
        
        // 预测新值
        float x_new = 7.0f;
        float y_pred = cal_least_squares_predict(&ls, x_new, coeffs);
        printf("预测: x=%.1f时, y=%.4f\n", x_new, y_pred);
    }
    
    // 示例2：多项式拟合
    printf("\n=== 示例2：二次多项式拟合 ===\n");
    
    // 二次函数数据
    float x_quad[] = {-2.0f, -1.0f, 0.0f, 1.0f, 2.0f, 3.0f};
    float y_quad[] = {4.2f, 1.1f, 0.05f, 0.95f, 3.8f, 8.9f};
    uint32_t n_quad = 6;
    
    cal_least_squares_t ls_quad;
    err = cal_least_squares_init(&ls_quad, n_quad, 2);  // 2阶多项式
    
    float quad_coeffs[3];  // a0 + a1*x + a2*x²
    err = cal_least_squares_fit(&ls_quad, x_quad, y_quad, quad_coeffs);
    
    if (err == CAL_OK) {
        printf("拟合结果: y = %.4f + %.4f*x + %.4f*x²\n", 
               quad_coeffs[0], quad_coeffs[1], quad_coeffs[2]);
        printf("R² = %.6f\n", cal_least_squares_r_squared(&ls_quad));
    }
    
    // 示例3：传感器标定
    printf("\n=== 示例3：温度传感器标定 ===\n");
    
    // ADC读数 vs 实际温度
    float adc_values[] = {100.0f, 200.0f, 300.0f, 400.0f, 500.0f, 
                          600.0f, 700.0f, 800.0f, 900.0f, 1000.0f};
    float temperatures[] = {-10.2f, 0.1f, 10.3f, 19.8f, 30.2f, 
                            39.9f, 50.1f, 60.3f, 69.8f, 80.1f};
    uint32_t n_calib = 10;
    
    cal_least_squares_t calibration;
    err = cal_least_squares_init(&calibration, n_calib, 1);
    
    float calib_coeffs[2];
    err = cal_least_squares_fit(&calibration, adc_values, temperatures, calib_coeffs);
    
    if (err == CAL_OK) {
        printf("标定公式: T = %.4f + %.6f * ADC\n", 
               calib_coeffs[0], calib_coeffs[1]);
        printf("R² = %.6f\n", cal_least_squares_r_squared(&calibration));
        
        // 使用标定公式
        float adc_reading = 550.0f;
        float temp = calib_coeffs[0] + calib_coeffs[1] * adc_reading;
        printf("ADC读数 %.0f 对应温度: %.2f°C\n", adc_reading, temp);
    }
    
    // 示例4：加权最小二乘
    printf("\n=== 示例4：加权最小二乘拟合 ===\n");
    
    float x_weighted[] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f};
    float y_weighted[] = {2.0f, 4.1f, 5.8f, 8.2f, 9.9f};
    float weights[] = {1.0f, 1.0f, 0.5f, 1.0f, 1.0f};  // 第3个点权重较低
    uint32_t n_weighted = 5;
    
    cal_least_squares_t ls_weighted;
    err = cal_least_squares_init(&ls_weighted, n_weighted, 1);
    
    float weighted_coeffs[2];
    err = cal_least_squares_fit_weighted(&ls_weighted, x_weighted, y_weighted, 
                                          weights, weighted_coeffs);
    
    if (err == CAL_OK) {
        printf("加权拟合: y = %.4f + %.4f*x\n", 
               weighted_coeffs[0], weighted_coeffs[1]);
        
        // 对比无权重拟合
        float unweighted_coeffs[2];
        cal_least_squares_fit(&ls_weighted, x_weighted, y_weighted, unweighted_coeffs);
        printf("无权重拟合: y = %.4f + %.4f*x\n", 
               unweighted_coeffs[0], unweighted_coeffs[1]);
    }
    
    // 清理
    cal_least_squares_free(&ls);
    cal_least_squares_free(&ls_quad);
    cal_least_squares_free(&calibration);
    cal_least_squares_free(&ls_weighted);
    
    return 0;
}
```

## 求解方法比较 / Solution Methods Comparison

| 方法 | 复杂度 | 数值稳定性 | 适用场景 |
|------|--------|-----------|---------|
| 正规方程 | $O(m^2n + m^3)$ | 较差 | 小规模、条件数好 |
| QR分解 | $O(mn^2)$ | 好 | 中等规模、通用 |
| SVD分解 | $O(mn^2)$ | 最好 | 病态问题、秩亏 |
| 迭代法 | $O(kmn)$ | 好 | 大规模稀疏问题 |

## 改进和扩展 / Improvements and Extensions

### 1. 正则化最小二乘 / Regularized Least Squares

**岭回归（Ridge Regression）**：
$$\min \|\mathbf{y} - \mathbf{X}\mathbf{a}\|^2 + \lambda\|\mathbf{a}\|^2$$

**LASSO**：
$$\min \|\mathbf{y} - \mathbf{X}\mathbf{a}\|^2 + \lambda\|\mathbf{a}\|_1$$

### 2. 鲁棒回归 / Robust Regression
使用其他损失函数（如Huber损失）降低异常值影响

### 3. 递推最小二乘 / Recursive Least Squares
在线更新参数，适用于实时系统

### 4. 总体最小二乘 / Total Least Squares
同时考虑 $\mathbf{X}$ 和 $\mathbf{y}$ 的误差

## 参考文献 / References

1. Lawson, C. L., & Hanson, R. J. (1995). Solving Least Squares Problems. SIAM.
2. Björck, Å. (1996). Numerical Methods for Least Squares Problems. SIAM.
3. Golub, G. H., & Van Loan, C. F. (2013). Matrix Computations (4th ed.). Johns Hopkins University Press.

## 相关算法 / Related Algorithms

- [矩阵运算](matrix.md) - 矩阵分解和求逆
- [三次样条插值](cubic_spline.md) - 另一种数据拟合方法
- [递推最小二乘](../motor/rls.md) - 在线参数估计
- [卡尔曼滤波](../filter/kalman.md) - 动态系统状态估计
