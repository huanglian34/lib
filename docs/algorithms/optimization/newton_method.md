# 牛顿法 / Newton's Method

## 概述 / Overview

牛顿法是一种快速收敛的优化算法，通过利用目标函数的二阶导数信息（Hessian矩阵）来寻找函数的极值点。相比梯度下降法，牛顿法具有二次收敛速度，但计算复杂度更高。

Newton's Method is a fast-converging optimization algorithm that uses second-order derivative information (Hessian matrix) of the objective function to find extrema. Compared to gradient descent, Newton's method has quadratic convergence but higher computational complexity.

## 数学原理 / Mathematical Principles

### 一维牛顿法 / 1D Newton's Method

对于一维函数 $f(x)$，寻找其极值点（即 $f'(x) = 0$）：

$$x_{k+1} = x_k - \frac{f'(x_k)}{f''(x_k)}$$

### 多维牛顿法 / Multi-dimensional Newton's Method

对于多维函数 $f(\mathbf{x})$，迭代公式为：

$$\mathbf{x}_{k+1} = \mathbf{x}_k - \mathbf{H}^{-1}(\mathbf{x}_k) \nabla f(\mathbf{x}_k)$$

其中：
- $\nabla f(\mathbf{x}_k)$ 是梯度向量（一阶导数）
- $\mathbf{H}(\mathbf{x}_k)$ 是Hessian矩阵（二阶导数矩阵）

Hessian矩阵定义为：

$$H_{ij} = \frac{\partial^2 f}{\partial x_i \partial x_j}$$

## 算法步骤 / Algorithm Steps

1. **初始化** / Initialization
   - 设置初始点 $\mathbf{x}_0$
   - 设置收敛阈值 $\epsilon$
   - 设置最大迭代次数

2. **迭代过程** / Iteration
   - 计算梯度 $\nabla f(\mathbf{x}_k)$
   - 计算Hessian矩阵 $\mathbf{H}(\mathbf{x}_k)$
   - 求解线性方程组：$\mathbf{H} \Delta \mathbf{x} = -\nabla f$
   - 更新：$\mathbf{x}_{k+1} = \mathbf{x}_k + \Delta \mathbf{x}$

3. **收敛判断** / Convergence Check
   - 如果 $\|\nabla f(\mathbf{x}_k)\| < \epsilon$，停止
   - 如果 $\|\Delta \mathbf{x}\| < \epsilon$，停止
   - 如果达到最大迭代次数，停止

## 参数说明 / Parameters

| 参数 | 说明 | 典型值 |
|------|------|--------|
| `dim` | 优化变量维度 | 1-100 |
| `x0` | 初始点 | 问题相关 |
| `tolerance` | 收敛阈值 | 1e-6 |
| `max_iterations` | 最大迭代次数 | 100 |
| `damping` | 阻尼因子（改进版） | 0.1-1.0 |

## 使用场景 / Use Cases

1. **非线性方程求解** / Nonlinear Equation Solving
   - 求解 $f(x) = 0$
   - 电路分析中的隐式方程

2. **参数优化** / Parameter Optimization
   - 控制器参数整定
   - 模型参数拟合

3. **最优控制** / Optimal Control
   - 轨迹优化
   - 能量最优控制

4. **机器学习** / Machine Learning
   - 逻辑回归
   - 神经网络训练（二阶方法）

## 优缺点 / Pros and Cons

### 优点 / Advantages
- **快速收敛**：二次收敛速度，接近最优点时收敛极快
- **精度高**：能够达到很高的求解精度
- **理论完善**：有完整的收敛性理论支持

### 缺点 / Disadvantages
- **计算复杂**：需要计算和求逆Hessian矩阵，计算量大
- **存储需求**：Hessian矩阵需要 $O(n^2)$ 存储空间
- **初值敏感**：对初始点选择敏感，可能不收敛
- **非凸问题**：可能收敛到鞍点而非极值点

## 代码示例 / Code Example

```c
#include "cal_newton_method.h"
#include <stdio.h>
#include <math.h>

// 目标函数：f(x) = x^2 - 4x + 3
float objective_function(const float* x, uint32_t dim, void* user_data) {
    return x[0] * x[0] - 4.0f * x[0] + 3.0f;
}

// 梯度函数：f'(x) = 2x - 4
void gradient_function(const float* x, float* grad, uint32_t dim, void* user_data) {
    grad[0] = 2.0f * x[0] - 4.0f;
}

// Hessian函数：f''(x) = 2
void hessian_function(const float* x, float* hessian, uint32_t dim, void* user_data) {
    hessian[0] = 2.0f;  // 1x1 Hessian矩阵
}

int main(void) {
    // 初始化牛顿法优化器
    cal_newton_t optimizer;
    cal_newton_config_t config = {
        .dim = 1,
        .tolerance = 1e-6f,
        .max_iterations = 100,
        .damping = 1.0f
    };
    
    cal_error_t err = cal_newton_init(&optimizer, &config);
    if (err != CAL_OK) {
        printf("初始化失败\n");
        return -1;
    }
    
    // 设置回调函数
    cal_newton_set_objective(&optimizer, objective_function, NULL);
    cal_newton_set_gradient(&optimizer, gradient_function, NULL);
    cal_newton_set_hessian(&optimizer, hessian_function, NULL);
    
    // 设置初始点
    float x0[1] = {0.0f};
    cal_newton_set_initial(&optimizer, x0);
    
    // 执行优化
    float x_opt[1];
    uint32_t iterations;
    err = cal_newton_optimize(&optimizer, x_opt, &iterations);
    
    if (err == CAL_OK) {
        printf("优化成功！\n");
        printf("最优解: x = %.6f\n", x_opt[0]);
        printf("最优值: f(x) = %.6f\n", objective_function(x_opt, 1, NULL));
        printf("迭代次数: %u\n", iterations);
    } else {
        printf("优化失败\n");
    }
    
    return 0;
}
```

## 改进方法 / Improvements

### 1. 阻尼牛顿法 / Damped Newton's Method
添加步长因子避免过大步长：
$$\mathbf{x}_{k+1} = \mathbf{x}_k - \alpha \mathbf{H}^{-1} \nabla f$$

### 2. 拟牛顿法 / Quasi-Newton Methods
使用近似Hessian矩阵（如BFGS、L-BFGS）降低计算复杂度

### 3. 信赖域方法 / Trust Region Method
限制每步的搜索范围，提高鲁棒性

### 4. 线搜索 / Line Search
在牛顿方向上进行一维搜索确定最优步长

## 参考文献 / References

1. Nocedal, J., & Wright, S. (2006). Numerical Optimization (2nd ed.). Springer.
2. Boyd, S., & Vandenberghe, L. (2004). Convex Optimization. Cambridge University Press.
3. Dennis, J. E., & Schnabel, R. B. (1996). Numerical Methods for Unconstrained Optimization and Nonlinear Equations. SIAM.

## 相关算法 / Related Algorithms

- [梯度下降算法](gradient_descent.md) - 一阶优化方法
- [粒子群优化](particle_swarm.md) - 无需导数的全局优化
- [遗传算法](genetic_algorithm.md) - 进化计算方法
- [矩阵运算](../math/matrix.md) - Hessian矩阵求逆
