# 牛顿法优化算法实现文档

## 概述

本文档描述了牛顿法（Newton's Method）优化算法的实现，该算法用于求解无约束优化问题。

## 算法原理

牛顿法使用二阶导数信息（Hessian矩阵）来寻找函数的最优解。相比梯度下降法，牛顿法具有更快的收敛速度（二次收敛）。

### 迭代公式

```
x_{k+1} = x_k - H^{-1}(x_k) * ∇f(x_k)
```

其中：
- `x_k` 是当前迭代点
- `H(x_k)` 是Hessian矩阵（二阶导数矩阵）
- `∇f(x_k)` 是目标函数在 x_k 处的梯度

### 实际实现

为了避免直接计算Hessian矩阵的逆，我们求解线性方程组：

```
H(x_k) * d = -∇f(x_k)
```

然后更新：`x_{k+1} = x_k + α * d`

其中 α 是步长因子（可选的阻尼参数）。

## 实现特性

### 核心功能

1. **Hessian矩阵计算**：用户提供Hessian矩阵计算函数
2. **牛顿方向求解**：使用高斯消元法求解线性方程组
3. **阻尼牛顿法**：可选的线搜索功能，确保目标函数值下降
4. **收敛检测**：基于梯度范数的收敛判断

### 线性方程组求解

使用高斯消元法（带部分主元选择）求解 `H * d = -g`：

1. **前向消元**：将Hessian矩阵转换为上三角矩阵
2. **部分主元选择**：提高数值稳定性
3. **回代求解**：求解上三角线性方程组

### 阻尼策略

当启用阻尼时，算法在牛顿方向上进行回溯线搜索：

1. 从初始步长 α = 1.0 开始
2. 检查 `f(x + α*d) < f(x)`
3. 如果不满足，减小步长：`α = α * damping_factor`
4. 重复直到找到合适的步长或达到最大迭代次数

## 使用示例

### 基本用法

```c
#include "cal_newton_method.h"

// 定义目标函数
cal_real_t objective(const cal_real_t* x, uint32_t n, void* user_data) {
    return x[0]*x[0] + x[1]*x[1] - 2.0*x[0] - 4.0*x[1] + 5.0;
}

// 定义梯度函数
void gradient(const cal_real_t* x, uint32_t n, cal_real_t* g, void* user_data) {
    g[0] = 2.0*x[0] - 2.0;
    g[1] = 2.0*x[1] - 4.0;
}

// 定义Hessian矩阵函数
void hessian(const cal_real_t* x, uint32_t n, cal_real_t* H, void* user_data) {
    H[0] = 2.0;  H[1] = 0.0;
    H[2] = 0.0;  H[3] = 2.0;
}

int main() {
    // 初始化优化器
    cal_newton_t newton;
    cal_newton_config_t config;
    cal_newton_method_default_config(&config);
    
    cal_newton_method_init(&newton, &config, objective, gradient, hessian, 2, NULL);
    
    // 设置初始点
    cal_real_t x0[2] = {0.0, 0.0};
    
    // 执行优化
    cal_newton_result_t result;
    cal_newton_method_optimize(&newton, x0, &result);
    
    // 输出结果
    printf("最优解: (%.6f, %.6f)\n", result.x_optimal[0], result.x_optimal[1]);
    printf("最优值: %.6f\n", result.f_optimal);
    
    // 释放资源
    cal_newton_method_free(&newton);
    
    return 0;
}
```

### 使用阻尼牛顿法

对于非凸函数或初始点远离最优解的情况，建议使用阻尼：

```c
cal_newton_config_t config;
cal_newton_method_default_config(&config);

config.use_damping = 1;           // 启用阻尼
config.step_size = 1.0;           // 初始步长
config.damping_factor = 0.5;      // 阻尼因子
config.max_damping_iter = 20;     // 最大线搜索迭代次数
```

## 配置参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `tolerance` | cal_real_t | 1e-6 | 收敛容差（梯度范数） |
| `max_iterations` | uint32_t | 100 | 最大迭代次数 |
| `step_size` | cal_real_t | 1.0 | 步长因子 |
| `use_damping` | uint8_t | 0 | 是否使用阻尼 |
| `damping_factor` | cal_real_t | 0.5 | 阻尼因子 |
| `max_damping_iter` | uint32_t | 10 | 最大阻尼迭代次数 |

## 测试结果

### 测试1：简单二次函数

**目标函数**：`f(x, y) = x^2 + y^2 - 2x - 4y + 5`

**理论最优解**：`x* = (1, 2)`, `f* = 0`

**测试结果**：
- 初始点：`(0, 0)`
- 收敛解：`(1.00000000, 2.00000000)`
- 最优值：`0.00000000`
- 迭代次数：1
- 状态：收敛

**分析**：对于二次函数，牛顿法一步收敛到最优解，验证了算法的正确性。

### 测试2：Rosenbrock函数（使用阻尼）

**目标函数**：`f(x, y) = (1-x)^2 + 100(y-x^2)^2`

**理论最优解**：`x* = (1, 1)`, `f* = 0`

**测试结果**：
- 初始点：`(-1.2, 1.0)`
- 初始函数值：`24.2`
- 收敛解：`(1.00000000, 1.00000000)`
- 最优值：`0.00000000`
- 迭代次数：12
- 状态：收敛

**分析**：Rosenbrock函数是一个经典的非凸测试函数，具有狭长的山谷。使用阻尼牛顿法成功收敛到全局最优解。

## 性能特点

### 优点

1. **快速收敛**：对于凸函数，具有二次收敛速度
2. **高精度**：可以达到很高的求解精度
3. **理论保证**：在最优解附近具有局部二次收敛性

### 缺点

1. **计算成本**：需要计算Hessian矩阵（O(n²)存储，O(n³)求解）
2. **初始点敏感**：对于非凸函数，可能收敛到局部最优解
3. **Hessian要求**：要求Hessian矩阵正定（或使用阻尼）

### 适用场景

- 小到中等规模的优化问题（n < 100）
- 可以解析计算Hessian矩阵的问题
- 需要高精度解的场景
- 凸优化问题或接近最优解的情况

## 与梯度下降的对比

| 特性 | 牛顿法 | 梯度下降 |
|------|--------|----------|
| 收敛速度 | 二次收敛 | 线性收敛 |
| 每次迭代成本 | O(n³) | O(n) |
| 内存需求 | O(n²) | O(n) |
| 步长选择 | 自适应（通过Hessian） | 需要调参 |
| 适用规模 | 小到中等 | 任意规模 |

## 文件结构

```
include/cal_newton_method.h    - 头文件（API定义）
src/math/cal_newton_method.c   - 实现文件
examples/example_newton_method.c - 使用示例
docs/NEWTON_METHOD.md          - 本文档
```

## 依赖

- `cal_types.h` - 数据类型定义
- `cal_error.h` - 错误码定义
- `cal_math.h` - 数学函数
- 标准C库：`stdlib.h`, `string.h`, `math.h`

## 相关需求

- **需求 10.5.2**：算法仓库应当提供牛顿法优化算法实现

## 未来改进

1. **拟牛顿法**：实现BFGS等拟牛顿法，避免显式计算Hessian矩阵
2. **约束优化**：扩展支持约束优化问题
3. **稀疏矩阵**：对于大规模稀疏问题，使用稀疏矩阵求解器
4. **数值Hessian**：提供数值微分计算Hessian矩阵的选项
5. **信赖域方法**：实现信赖域牛顿法，提高全局收敛性

## 参考文献

1. Nocedal, J., & Wright, S. (2006). Numerical Optimization (2nd ed.). Springer.
2. Boyd, S., & Vandenberghe, L. (2004). Convex Optimization. Cambridge University Press.
