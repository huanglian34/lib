# 粒子群优化算法 (Particle Swarm Optimization, PSO)

## 概述

粒子群优化（PSO）是一种基于群体智能的随机优化算法，由Kennedy和Eberhart于1995年提出。该算法灵感来源于鸟群觅食行为，通过模拟粒子在搜索空间中的运动来寻找最优解。

## 算法原理

### 基本概念

- **粒子（Particle）**：搜索空间中的一个候选解
- **位置（Position）**：粒子在搜索空间中的坐标，代表一个候选解
- **速度（Velocity）**：粒子移动的方向和速度
- **个体最优（pbest）**：每个粒子历史上找到的最优位置
- **全局最优（gbest）**：整个粒子群历史上找到的最优位置

### 更新公式

#### 速度更新

```
v_{i,d}(t+1) = w*v_{i,d}(t) + c1*r1*(pbest_{i,d} - x_{i,d}(t)) + c2*r2*(gbest_d - x_{i,d}(t))
```

其中：
- `v_{i,d}(t)` 是第i个粒子在第d维的速度
- `x_{i,d}(t)` 是第i个粒子在第d维的位置
- `w` 是惯性权重（inertia weight）
- `c1` 是认知系数（cognitive coefficient），控制粒子向个体最优移动的程度
- `c2` 是社会系数（social coefficient），控制粒子向全局最优移动的程度
- `r1, r2` 是[0,1]之间的随机数

#### 位置更新

```
x_{i,d}(t+1) = x_{i,d}(t) + v_{i,d}(t+1)
```

### 算法流程

1. **初始化**：在搜索空间内随机初始化粒子的位置和速度
2. **评估**：计算每个粒子的目标函数值
3. **更新个体最优**：如果当前位置优于个体历史最优，则更新pbest
4. **更新全局最优**：如果当前位置优于全局历史最优，则更新gbest
5. **更新速度和位置**：根据更新公式计算新的速度和位置
6. **边界处理**：确保粒子位置在搜索空间边界内
7. **检查收敛**：如果满足收敛条件或达到最大迭代次数，则停止；否则返回步骤2

## 参数说明

### 关键参数

| 参数 | 符号 | 典型值 | 说明 |
|------|------|--------|------|
| 粒子数量 | N | 20-50 | 粒子群的规模，影响搜索的广度 |
| 惯性权重 | w | 0.4-0.9 | 控制粒子保持原有速度的程度 |
| 认知系数 | c1 | 1.5-2.0 | 控制粒子向个体最优移动的程度 |
| 社会系数 | c2 | 1.5-2.0 | 控制粒子向全局最优移动的程度 |
| 最大速度 | v_max | 0.1-0.5 * range | 限制粒子的移动速度 |

### 惯性权重策略

#### 1. 恒定惯性权重
```
w = constant (例如 0.7)
```

#### 2. 线性递减惯性权重
```
w(t) = w_max - (w_max - w_min) * t / t_max
```

典型值：w_max = 0.9, w_min = 0.4

线性递减策略在算法初期保持较大的惯性权重以进行全局搜索，后期减小惯性权重以进行局部精细搜索。

## 实现特点

### 1. 边界处理

当粒子超出搜索空间边界时，采用以下策略：
- 将粒子位置限制在边界上
- 反转该维度的速度，使粒子向内反弹

### 2. 速度限制

为防止粒子速度过大导致搜索不稳定，对速度进行限制：
```
v_max = velocity_max * (upper_bound - lower_bound)
```

### 3. 收敛判断

采用双重收敛判断：
- 全局最优值连续多次迭代变化小于容差
- 达到最大迭代次数

## 使用示例

### 基本用法

```c
#include "cal_particle_swarm.h"

// 定义目标函数
cal_real_t objective_function(const cal_real_t* x, uint32_t n, void* user_data) {
    // 计算目标函数值
    cal_real_t sum = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        sum += x[i] * x[i];
    }
    return sum;
}

int main(void) {
    const uint32_t dimension = 5;
    
    // 创建PSO实例
    cal_pso_t pso;
    cal_pso_config_t config;
    
    // 获取默认配置
    cal_particle_swarm_default_config(&config, dimension);
    
    // 自定义参数
    config.num_particles = 30;
    config.max_iterations = 100;
    config.tolerance = 1e-6;
    
    // 初始化优化器
    cal_error_t err = cal_particle_swarm_init(&pso, &config, 
                                               objective_function, 
                                               dimension, NULL);
    
    // 执行优化
    cal_pso_result_t result;
    err = cal_particle_swarm_optimize(&pso, &result);
    
    // 使用结果
    printf("最优值: %f\n", result.f_optimal);
    printf("最优解: [");
    for (uint32_t i = 0; i < dimension; i++) {
        printf("%f ", result.x_optimal[i]);
    }
    printf("]\n");
    
    // 释放资源
    cal_particle_swarm_free(&pso);
    free(config.lower_bounds);
    free(config.upper_bounds);
    
    return 0;
}
```

### 自定义搜索边界

```c
// 设置自定义搜索边界
for (uint32_t i = 0; i < dimension; i++) {
    config.lower_bounds[i] = -5.0;  // 下界
    config.upper_bounds[i] = 5.0;   // 上界
}
```

### 使用线性递减惯性权重

```c
config.inertia_strategy = CAL_PSO_INERTIA_LINEAR_DECREASE;
config.inertia_weight_max = 0.9;
config.inertia_weight_min = 0.4;
```

## 性能特点

### 优点

1. **简单易实现**：算法概念简单，参数少，易于理解和实现
2. **全局搜索能力强**：适合处理多峰函数和复杂优化问题
3. **并行性好**：粒子之间相对独立，易于并行化
4. **不需要梯度信息**：适用于不可微或梯度难以计算的问题

### 缺点

1. **收敛速度较慢**：相比梯度类方法，收敛速度较慢
2. **易陷入局部最优**：对于某些问题可能过早收敛到局部最优
3. **参数敏感**：性能受参数选择影响较大

### 适用场景

- 多峰函数优化
- 不可微函数优化
- 离散优化问题
- 参数调优和系统辨识
- 神经网络训练
- 控制器参数优化

## 测试函数

### 1. Sphere函数（单峰凸函数）

```
f(x) = sum(x_i^2)
最优解: x* = [0, 0, ..., 0], f(x*) = 0
```

### 2. Rosenbrock函数（非凸函数）

```
f(x) = sum(100*(x_{i+1} - x_i^2)^2 + (1 - x_i)^2)
最优解: x* = [1, 1, ..., 1], f(x*) = 0
```

### 3. Rastrigin函数（多峰函数）

```
f(x) = 10*n + sum(x_i^2 - 10*cos(2*pi*x_i))
最优解: x* = [0, 0, ..., 0], f(x*) = 0
```

## 参数调优建议

### 粒子数量

- 低维问题（n < 10）：20-30个粒子
- 中维问题（10 ≤ n < 30）：30-50个粒子
- 高维问题（n ≥ 30）：50-100个粒子

### 惯性权重

- 探索为主：w = 0.9（或使用线性递减从0.9到0.4）
- 开发为主：w = 0.4
- 平衡探索和开发：w = 0.7

### 学习因子

- 标准PSO：c1 = c2 = 2.0
- 强调个体经验：c1 = 2.5, c2 = 1.5
- 强调群体经验：c1 = 1.5, c2 = 2.5

## 参考文献

1. Kennedy, J., & Eberhart, R. (1995). Particle swarm optimization. Proceedings of ICNN'95 - International Conference on Neural Networks, 4, 1942-1948.

2. Shi, Y., & Eberhart, R. (1998). A modified particle swarm optimizer. 1998 IEEE International Conference on Evolutionary Computation Proceedings, 69-73.

3. Clerc, M., & Kennedy, J. (2002). The particle swarm - explosion, stability, and convergence in a multidimensional complex space. IEEE Transactions on Evolutionary Computation, 6(1), 58-73.

## 相关算法

- 遗传算法（Genetic Algorithm）
- 差分进化（Differential Evolution）
- 模拟退火（Simulated Annealing）
- 蚁群算法（Ant Colony Optimization）
