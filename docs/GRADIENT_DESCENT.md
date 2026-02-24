# 梯度下降算法实现文档

## 概述

梯度下降算法是一种用于求解无约束优化问题的迭代算法。本实现提供了三种步长选择策略，适用于不同的优化场景。

## 算法原理

梯度下降算法的核心迭代公式为：

```
x_{k+1} = x_k - α * ∇f(x_k)
```

其中：
- `x_k` 是当前迭代点
- `α` 是步长（学习率）
- `∇f(x_k)` 是目标函数在 `x_k` 处的梯度

## 功能特性

### 1. 梯度计算
- 支持用户自定义梯度函数
- 自动计算梯度范数用于收敛判断
- 使用L2范数：`||∇f|| = sqrt(Σ(∂f/∂xi)^2)`

### 2. 步长选择策略

#### 固定步长 (CAL_GD_STEP_FIXED)
- 使用固定的学习率
- 适用于凸函数优化
- 计算效率最高
- 需要手动调整步长参数

#### 回溯线搜索 (CAL_GD_STEP_BACKTRACKING)
- 基于Armijo准则自适应调整步长
- Armijo准则：`f(x + α*d) <= f(x) + c*α*∇f(x)^T*d`
- 从初始步长开始，逐步减小直到满足准则
- 适用于非凸函数优化
- 计算开销适中

#### 黄金分割搜索 (CAL_GD_STEP_GOLDEN_SECTION)
- 在区间[0, max_step]内使用黄金分割法寻找最优步长
- 黄金分割比例：φ = 0.618033988749895
- 精确的线搜索方法
- 计算开销较大，但收敛性好

## API接口

### 初始化

```c
cal_error_t cal_gradient_descent_init(
    cal_gd_t* gd,
    const cal_gd_config_t* config,
    cal_objective_func_t objective,
    cal_gradient_func_t gradient,
    uint32_t dimension,
    void* user_data
);
```

### 执行优化

```c
cal_error_t cal_gradient_descent_optimize(
    cal_gd_t* gd,
    const cal_real_t* x0,
    cal_gd_result_t* result
);
```

### 单步迭代

```c
cal_error_t cal_gradient_descent_step(cal_gd_t* gd);
```

### 释放资源

```c
void cal_gradient_descent_free(cal_gd_t* gd);
```

## 使用示例

### 示例1：固定步长优化二次函数

```c
// 目标函数：f(x, y) = x^2 + y^2
cal_real_t quadratic_function(const cal_real_t* x, uint32_t n, void* user_data) {
    cal_real_t sum = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        sum += x[i] * x[i];
    }
    return sum;
}

// 梯度：∇f = [2*x, 2*y]
void quadratic_gradient(const cal_real_t* x, uint32_t n, cal_real_t* gradient, void* user_data) {
    for (uint32_t i = 0; i < n; i++) {
        gradient[i] = 2.0 * x[i];
    }
}

// 配置参数
cal_gd_config_t config;
cal_gradient_descent_default_config(&config);
config.initial_step_size = 0.1;
config.tolerance = 1e-6;
config.max_iterations = 1000;
config.step_strategy = CAL_GD_STEP_FIXED;

// 初始化优化器
cal_gd_t gd;
cal_gradient_descent_init(&gd, &config, quadratic_function, quadratic_gradient, 2, NULL);

// 初始点
cal_real_t x0[2] = {5.0, 5.0};

// 执行优化
cal_gd_result_t result;
cal_gradient_descent_optimize(&gd, x0, &result);

// 输出结果
printf("最优解：(%.6f, %.6f)\n", result.x_optimal[0], result.x_optimal[1]);
printf("最优值：%.10f\n", result.f_optimal);

// 释放资源
cal_gradient_descent_free(&gd);
```

### 示例2：回溯线搜索优化Rosenbrock函数

```c
// Rosenbrock函数：f(x, y) = (1-x)^2 + 100*(y-x^2)^2
cal_real_t rosenbrock_function(const cal_real_t* x, uint32_t n, void* user_data) {
    cal_real_t term1 = 1.0 - x[0];
    cal_real_t term2 = x[1] - x[0] * x[0];
    return term1 * term1 + 100.0 * term2 * term2;
}

// 梯度：∇f = [-2*(1-x) - 400*x*(y-x^2), 200*(y-x^2)]
void rosenbrock_gradient(const cal_real_t* x, uint32_t n, cal_real_t* gradient, void* user_data) {
    gradient[0] = -2.0 * (1.0 - x[0]) - 400.0 * x[0] * (x[1] - x[0] * x[0]);
    gradient[1] = 200.0 * (x[1] - x[0] * x[0]);
}

// 配置参数
cal_gd_config_t config;
cal_gradient_descent_default_config(&config);
config.initial_step_size = 1.0;
config.tolerance = 1e-6;
config.max_iterations = 10000;
config.step_strategy = CAL_GD_STEP_BACKTRACKING;
config.armijo_c = 0.5;
config.backtrack_factor = 0.5;

// 初始化和优化...
```

## 配置参数说明

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| initial_step_size | cal_real_t | 0.01 | 初始步长（学习率） |
| tolerance | cal_real_t | 1e-6 | 收敛容差（梯度范数阈值） |
| max_iterations | uint32_t | 1000 | 最大迭代次数 |
| step_strategy | cal_gd_step_strategy_t | CAL_GD_STEP_FIXED | 步长选择策略 |
| armijo_c | cal_real_t | 0.5 | Armijo常数（回溯线搜索） |
| backtrack_factor | cal_real_t | 0.5 | 回溯因子（回溯线搜索） |
| max_backtrack_iter | uint32_t | 20 | 最大回溯次数 |
| golden_section_tol | cal_real_t | 1e-4 | 黄金分割搜索容差 |
| max_golden_iter | uint32_t | 20 | 黄金分割最大迭代次数 |

## 收敛条件

算法在以下情况下停止：

1. **收敛**：梯度范数 < tolerance
2. **未收敛**：达到最大迭代次数但梯度范数仍 >= tolerance

## 性能特点

### 时间复杂度
- 每次迭代：O(n)，其中n是变量维度
- 固定步长：最快
- 回溯线搜索：中等（需要多次函数求值）
- 黄金分割搜索：最慢（需要更多函数求值）

### 空间复杂度
- O(n)：存储当前点和梯度

### 适用场景
- 凸优化问题
- 光滑可微函数
- 中小规模问题（维度 < 1000）

## 注意事项

1. **步长选择**：
   - 步长过大可能导致震荡或发散
   - 步长过小收敛速度慢
   - 建议先尝试固定步长，不收敛时使用线搜索

2. **初始点**：
   - 初始点的选择影响收敛速度和最终结果
   - 对于非凸问题，可能收敛到局部最优

3. **梯度计算**：
   - 确保梯度函数实现正确
   - 可以使用数值梯度验证解析梯度

4. **收敛判断**：
   - 梯度范数接近零表示收敛
   - 对于病态问题，可能需要调整容差

## 测试验证

实现包含以下测试：

1. **简单二次函数**：f(x) = x^2
   - 理论最优解：x* = 0
   - 测试结果：收敛到 x* ≈ 0.0000003451

2. **多维二次函数**：f(x, y) = x^2 + y^2
   - 理论最优解：(0, 0)
   - 测试通过

3. **Rosenbrock函数**：f(x, y) = (1-x)^2 + 100*(y-x^2)^2
   - 理论最优解：(1, 1)
   - 使用回溯线搜索可以收敛

## 文件列表

- `include/cal_gradient_descent.h` - 头文件
- `src/math/cal_gradient_descent.c` - 实现文件
- `examples/example_gradient_descent.c` - 使用示例
- `test_gradient_descent_simple.c` - 简单测试

## 参考文献

1. Nocedal, J., & Wright, S. (2006). Numerical Optimization (2nd ed.). Springer.
2. Boyd, S., & Vandenberghe, L. (2004). Convex Optimization. Cambridge University Press.
