# 遗传算法 / Genetic Algorithm (GA)

## 概述 / Overview

遗传算法是一种模拟自然选择和遗传机制的全局优化算法。通过选择、交叉和变异等遗传操作，使种群不断进化，最终找到问题的最优解或近似最优解。

Genetic Algorithm is a global optimization algorithm that simulates natural selection and genetic mechanisms. Through genetic operations such as selection, crossover, and mutation, the population continuously evolves to find the optimal or near-optimal solution.

## 数学原理 / Mathematical Principles

### 基本概念 / Basic Concepts

- **个体（Individual）**：一个候选解，通常编码为染色体
- **种群（Population）**：一组个体的集合
- **适应度（Fitness）**：评价个体优劣的函数值
- **染色体（Chromosome）**：个体的编码表示
- **基因（Gene）**：染色体中的一个元素

### 编码方式 / Encoding Methods

1. **二进制编码**：$[1, 0, 1, 1, 0, 1, 0, 1]$
2. **实数编码**：$[2.5, -1.3, 0.8, 4.2]$
3. **整数编码**：$[3, 1, 4, 2, 5]$

### 适应度函数 / Fitness Function

对于最小化问题 $\min f(\mathbf{x})$，适应度可定义为：

$$F(\mathbf{x}) = \frac{1}{1 + f(\mathbf{x})}$$

或者：

$$F(\mathbf{x}) = f_{max} - f(\mathbf{x})$$

## 遗传操作 / Genetic Operations

### 1. 选择（Selection）

**轮盘赌选择**：个体被选中的概率与其适应度成正比

$$P_i = \frac{F_i}{\sum_{j=1}^{N} F_j}$$

**锦标赛选择**：随机选择k个个体，选出最优者

### 2. 交叉（Crossover）

**单点交叉**：
```
父代1: [1, 2, 3 | 4, 5, 6]
父代2: [7, 8, 9 | 10, 11, 12]
       ↓
子代1: [1, 2, 3 | 10, 11, 12]
子代2: [7, 8, 9 | 4, 5, 6]
```

**均匀交叉**：每个基因位独立决定来自哪个父代

**算术交叉**（实数编码）：
$$\mathbf{c}_1 = \alpha \mathbf{p}_1 + (1-\alpha) \mathbf{p}_2$$
$$\mathbf{c}_2 = (1-\alpha) \mathbf{p}_1 + \alpha \mathbf{p}_2$$

### 3. 变异（Mutation）

**位变异**（二进制）：随机翻转某些位
```
变异前: [1, 0, 1, 1, 0, 1]
变异后: [1, 0, 0, 1, 0, 1]  (第3位翻转)
```

**高斯变异**（实数）：
$$x'_i = x_i + \mathcal{N}(0, \sigma^2)$$

## 算法步骤 / Algorithm Steps

1. **初始化种群** / Initialize Population
   - 随机生成N个个体
   - 计算每个个体的适应度

2. **选择** / Selection
   - 根据适应度选择父代个体
   - 保留精英个体（可选）

3. **交叉** / Crossover
   - 以概率 $P_c$ 对选中的父代进行交叉
   - 生成新的子代个体

4. **变异** / Mutation
   - 以概率 $P_m$ 对子代进行变异
   - 增加种群多样性

5. **更新种群** / Update Population
   - 用新个体替换旧个体
   - 计算新种群的适应度

6. **终止判断** / Termination
   - 达到最大代数
   - 适应度满足要求
   - 种群收敛

## 参数说明 / Parameters

| 参数 | 说明 | 典型值 |
|------|------|--------|
| `population_size` | 种群大小 | 50-200 |
| `chromosome_length` | 染色体长度 | 问题相关 |
| `crossover_rate` | 交叉概率 | 0.6-0.9 |
| `mutation_rate` | 变异概率 | 0.001-0.1 |
| `elite_count` | 精英个体数 | 1-5 |
| `max_generations` | 最大代数 | 100-1000 |

### 参数选择建议 / Parameter Selection

- **种群大小**：太小易早熟，太大计算量大
- **交叉率**：通常较高（0.7-0.9）
- **变异率**：通常较低（0.01-0.05），维度越高可适当增大
- **精英策略**：保留1-2个最优个体

## 使用场景 / Use Cases

1. **参数优化** / Parameter Optimization
   - PID控制器参数整定
   - 神经网络权重优化
   - 电机控制参数优化

2. **组合优化** / Combinatorial Optimization
   - 旅行商问题（TSP）
   - 任务调度
   - 资源分配

3. **函数优化** / Function Optimization
   - 多峰函数优化
   - 约束优化问题
   - 多目标优化

4. **机器学习** / Machine Learning
   - 特征选择
   - 超参数调优
   - 神经网络结构搜索

## 优缺点 / Pros and Cons

### 优点 / Advantages
- **全局搜索能力强**：能够跳出局部最优
- **并行性好**：个体评估可并行
- **适用范围广**：不要求函数连续、可导
- **鲁棒性强**：对噪声和不确定性有较强容忍度
- **易于理解**：算法概念直观

### 缺点 / Disadvantages
- **收敛速度慢**：尤其是高精度求解
- **参数敏感**：性能依赖参数设置
- **早熟收敛**：可能过早收敛到局部最优
- **计算量大**：需要大量函数评估
- **编码复杂**：某些问题的编码设计困难

## 代码示例 / Code Example

```c
#include "cal_genetic_algorithm.h"
#include <stdio.h>
#include <math.h>

// 目标函数：Rastrigin函数
float rastrigin_function(const float* x, uint32_t dim, void* user_data) {
    float sum = 10.0f * dim;
    for (uint32_t i = 0; i < dim; i++) {
        sum += x[i] * x[i] - 10.0f * cosf(2.0f * M_PI * x[i]);
    }
    return sum;  // 最小值为0
}

// PID参数优化示例
typedef struct {
    float setpoint;
    float process_gain;
    float time_constant;
} pid_system_t;

float pid_fitness(const float* params, uint32_t dim, void* user_data) {
    // params[0] = Kp, params[1] = Ki, params[2] = Kd
    pid_system_t* sys = (pid_system_t*)user_data;
    
    // 模拟系统响应
    float ise = 0.0f;      // Integral Square Error
    float overshoot = 0.0f;
    float settling_time = 0.0f;
    
    // ... 运行闭环仿真 ...
    
    // 多目标适应度（越小越好）
    float fitness = ise + 5.0f * overshoot + 0.1f * settling_time;
    
    // 转换为最大化问题（GA通常最大化适应度）
    return 1.0f / (1.0f + fitness);
}

int main(void) {
    // 示例1：函数优化
    printf("=== 示例1：Rastrigin函数优化 ===\n");
    
    cal_ga_t ga;
    cal_ga_config_t config = {
        .population_size = 100,
        .chromosome_length = 5,  // 5维问题
        .crossover_rate = 0.8f,
        .mutation_rate = 0.02f,
        .elite_count = 2,
        .max_generations = 200,
        .encoding_type = CAL_GA_ENCODING_REAL  // 实数编码
    };
    
    // 设置搜索边界
    float lower_bounds[5] = {-5.12f, -5.12f, -5.12f, -5.12f, -5.12f};
    float upper_bounds[5] = {5.12f, 5.12f, 5.12f, 5.12f, 5.12f};
    
    cal_error_t err = cal_ga_init(&ga, &config, lower_bounds, upper_bounds);
    if (err != CAL_OK) {
        printf("初始化失败\n");
        return -1;
    }
    
    // 设置适应度函数（最小化问题）
    cal_ga_set_fitness(&ga, rastrigin_function, NULL, true);  // true表示最小化
    
    // 执行优化
    float best_solution[5];
    float best_fitness;
    uint32_t generations;
    
    err = cal_ga_optimize(&ga, best_solution, &best_fitness, &generations);
    
    if (err == CAL_OK) {
        printf("优化成功！\n");
        printf("最优解: [");
        for (uint32_t i = 0; i < 5; i++) {
            printf("%.4f%s", best_solution[i], i < 4 ? ", " : "");
        }
        printf("]\n");
        printf("最优值: %.6f\n", best_fitness);
        printf("进化代数: %u\n", generations);
    }
    
    // 示例2：PID参数优化
    printf("\n=== 示例2：PID参数优化 ===\n");
    
    cal_ga_config_t pid_config = {
        .population_size = 80,
        .chromosome_length = 3,  // Kp, Ki, Kd
        .crossover_rate = 0.85f,
        .mutation_rate = 0.05f,
        .elite_count = 2,
        .max_generations = 150,
        .encoding_type = CAL_GA_ENCODING_REAL
    };
    
    float pid_lower[3] = {0.0f, 0.0f, 0.0f};
    float pid_upper[3] = {10.0f, 5.0f, 2.0f};
    
    cal_ga_t pid_ga;
    err = cal_ga_init(&pid_ga, &pid_config, pid_lower, pid_upper);
    
    pid_system_t system = {
        .setpoint = 100.0f,
        .process_gain = 2.0f,
        .time_constant = 0.5f
    };
    
    cal_ga_set_fitness(&pid_ga, pid_fitness, &system, false);  // false表示最大化
    
    float pid_params[3];
    err = cal_ga_optimize(&pid_ga, pid_params, &best_fitness, &generations);
    
    if (err == CAL_OK) {
        printf("PID参数优化完成！\n");
        printf("Kp = %.4f\n", pid_params[0]);
        printf("Ki = %.4f\n", pid_params[1]);
        printf("Kd = %.4f\n", pid_params[2]);
        printf("适应度: %.6f\n", best_fitness);
        printf("进化代数: %u\n", generations);
    }
    
    // 获取进化历史
    float* history = cal_ga_get_fitness_history(&pid_ga);
    printf("\n适应度进化曲线（每10代）:\n");
    for (uint32_t i = 0; i < generations; i += 10) {
        printf("第%u代: %.6f\n", i, history[i]);
    }
    
    return 0;
}
```

## 改进方法 / Improvements

### 1. 自适应遗传算法 / Adaptive GA
动态调整交叉率和变异率：
$$P_c = P_{c1} - \frac{(P_{c1} - P_{c2})(f - f_{avg})}{f_{max} - f_{avg}}$$
$$P_m = P_{m1} - \frac{(P_{m1} - P_{m2})(f - f_{avg})}{f_{max} - f_{avg}}$$

### 2. 小生境遗传算法 / Niching GA
维持种群多样性，同时搜索多个最优解

### 3. 多目标遗传算法 / Multi-Objective GA
- NSGA-II（非支配排序遗传算法）
- SPEA2（强度Pareto进化算法）

### 4. 混合遗传算法 / Hybrid GA
结合局部搜索算法提高收敛速度和精度

### 5. 并行遗传算法 / Parallel GA
- 主从模型
- 岛屿模型
- 细粒度模型

## 测试函数 / Test Functions

### Sphere函数（单峰）
$$f(\mathbf{x}) = \sum_{i=1}^{n} x_i^2$$

### Rastrigin函数（多峰）
$$f(\mathbf{x}) = 10n + \sum_{i=1}^{n} [x_i^2 - 10\cos(2\pi x_i)]$$

### Ackley函数（多峰）
$$f(\mathbf{x}) = -20\exp\left(-0.2\sqrt{\frac{1}{n}\sum_{i=1}^{n}x_i^2}\right) - \exp\left(\frac{1}{n}\sum_{i=1}^{n}\cos(2\pi x_i)\right) + 20 + e$$

## 参考文献 / References

1. Holland, J. H. (1975). Adaptation in Natural and Artificial Systems. University of Michigan Press.
2. Goldberg, D. E. (1989). Genetic Algorithms in Search, Optimization, and Machine Learning. Addison-Wesley.
3. Deb, K. (2001). Multi-Objective Optimization using Evolutionary Algorithms. Wiley.
4. Mitchell, M. (1998). An Introduction to Genetic Algorithms. MIT Press.

## 相关算法 / Related Algorithms

- [粒子群优化](particle_swarm.md) - 另一种群智能算法
- [梯度下降](gradient_descent.md) - 基于梯度的优化
- [牛顿法](newton_method.md) - 二阶优化方法
- [神经网络PID](../control/neural_pid.md) - GA可用于训练
