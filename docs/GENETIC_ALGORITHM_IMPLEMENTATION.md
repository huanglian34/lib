# 遗传算法实现文档

## 概述

本文档描述控制算法仓库中遗传算法（Genetic Algorithm, GA）的实现细节。遗传算法是一种基于自然选择和遗传机制的进化算法，用于求解优化问题。

## 算法原理

### 基本概念

遗传算法模拟生物进化过程，通过以下操作在搜索空间中寻找最优解：

1. **种群（Population）**：一组候选解的集合
2. **个体（Individual）**：单个候选解，由基因编码表示
3. **适应度（Fitness）**：评估个体优劣的指标
4. **选择（Selection）**：根据适应度选择优秀个体
5. **交叉（Crossover）**：两个父代个体交换基因产生子代
6. **变异（Mutation）**：随机改变个体基因，增加多样性

### 算法流程

```
1. 初始化种群：随机生成N个个体
2. 评估适应度：计算每个个体的适应度值
3. While 未达到终止条件:
   a. 选择：根据适应度选择父代个体
   b. 交叉：父代个体交叉产生子代
   c. 变异：对子代进行变异操作
   d. 评估：计算子代适应度
   e. 替换：用子代替换当前种群
4. 返回最优个体
```

## 实现特性

### 1. 编码方式

本实现采用**实数编码**（Real-valued Encoding）：
- 每个基因直接表示一个实数变量
- 适合连续优化问题
- 无需编码/解码转换

### 2. 选择策略

#### 轮盘赌选择（Roulette Wheel Selection）
- 选择概率与适应度成正比
- 实现：计算适应度累积和，随机选择
- 适用于适应度差异明显的情况

```c
P(i) = fitness(i) / sum(fitness)
```

#### 锦标赛选择（Tournament Selection）
- 随机选择k个个体，选出最优者
- 参数：tournament_size（默认3）
- 优点：不需要全局适应度信息，计算效率高

### 3. 交叉策略

#### 单点交叉（Single-Point Crossover）
```
父代1: [a1, a2, a3, a4, a5]
父代2: [b1, b2, b3, b4, b5]
交叉点: 3
子代1: [a1, a2, a3, b4, b5]
子代2: [b1, b2, b3, a4, a5]
```

#### 两点交叉（Two-Point Crossover）
```
父代1: [a1, a2, a3, a4, a5]
父代2: [b1, b2, b3, b4, b5]
交叉点: 2, 4
子代1: [a1, a2, b3, b4, a5]
子代2: [b1, b2, a3, a4, b5]
```

#### 均匀交叉（Uniform Crossover）
- 每个基因位独立决定来自哪个父代
- 概率：50%来自父代1，50%来自父代2

#### 算术交叉（Arithmetic Crossover）
```
子代1 = α * 父代1 + (1-α) * 父代2
子代2 = α * 父代2 + (1-α) * 父代1
```
其中α ∈ [0, 1]是随机数

### 4. 变异策略

#### 高斯变异
```
gene_new = gene_old + N(0, σ)
```
其中σ与搜索空间范围相关

#### 边界约束
变异后的基因值被限制在[lower_bound, upper_bound]范围内

### 5. 精英保留策略

- 将当前种群中最优的若干个体直接复制到下一代
- 保留比例：elitism_rate（默认10%）
- 作用：防止最优解丢失，加快收敛

### 6. 自适应变异率

根据种群进化状态动态调整变异率：

```c
if (stagnation_count > 5) {
    mutation_rate = mutation_rate_max;  // 停滞时增加变异
} else if (stagnation_count > 2) {
    mutation_rate = (mutation_rate_max + mutation_rate_min) / 2;
} else {
    mutation_rate = mutation_rate_min;  // 正常进化时减少变异
}
```

## 数据结构

### 配置参数（cal_ga_config_t）

```c
typedef struct {
    uint32_t population_size;       // 种群大小，默认50
    uint32_t max_generations;       // 最大代数，默认100
    cal_real_t tolerance;           // 收敛容差
    
    cal_real_t crossover_rate;      // 交叉概率，默认0.8
    cal_real_t mutation_rate;       // 变异概率，默认0.1
    cal_real_t elitism_rate;        // 精英保留比例，默认0.1
    
    cal_ga_selection_t selection_type;   // 选择策略
    cal_ga_crossover_t crossover_type;   // 交叉策略
    uint32_t tournament_size;            // 锦标赛大小
    
    uint32_t adaptive_mutation;     // 是否自适应变异
    cal_real_t mutation_rate_min;   // 最小变异率
    cal_real_t mutation_rate_max;   // 最大变异率
    
    cal_real_t* lower_bounds;       // 下界
    cal_real_t* upper_bounds;       // 上界
} cal_ga_config_t;
```

### 个体结构（cal_individual_t）

```c
typedef struct {
    cal_real_t* genes;              // 基因（变量值）
    cal_real_t fitness;             // 适应度值
} cal_individual_t;
```

### 遗传算法状态（cal_ga_t）

```c
typedef struct {
    cal_ga_config_t config;         // 配置参数
    cal_ga_fitness_func_t fitness_func; // 适应度函数
    void* user_data;                // 用户数据
    
    uint32_t dimension;             // 变量维度
    cal_individual_t* population;   // 当前种群
    cal_individual_t* offspring;    // 子代种群
    
    cal_real_t* fitness_sum;        // 适应度累积和
    cal_real_t best_fitness;        // 最优适应度
    cal_real_t* best_individual;    // 最优个体
    
    uint32_t generation;            // 当前代数
    cal_real_t current_mutation_rate; // 当前变异率
    uint32_t stagnation_count;      // 停滞计数
} cal_ga_t;
```

## API接口

### 初始化

```c
cal_error_t cal_genetic_algorithm_init(
    cal_ga_t* ga,
    const cal_ga_config_t* config,
    cal_ga_fitness_func_t fitness_func,
    uint32_t dimension,
    void* user_data
);
```

### 执行优化

```c
// 完整优化
cal_error_t cal_genetic_algorithm_optimize(
    cal_ga_t* ga,
    cal_ga_result_t* result
);

// 单步迭代
cal_error_t cal_genetic_algorithm_step(cal_ga_t* ga);
```

### 释放资源

```c
void cal_genetic_algorithm_free(cal_ga_t* ga);
```

## 使用示例

### 示例1：优化简单函数

```c
// 适应度函数：最大化 -x^2
cal_real_t fitness_func(const cal_real_t* x, uint32_t n, void* user_data) {
    return -(x[0] * x[0]);  // 最优解：x=0
}

int main() {
    // 配置
    cal_ga_config_t config;
    cal_genetic_algorithm_default_config(&config, 1);
    
    cal_real_t lower = -10.0, upper = 10.0;
    config.lower_bounds = &lower;
    config.upper_bounds = &upper;
    
    // 初始化
    cal_ga_t ga;
    cal_genetic_algorithm_init(&ga, &config, fitness_func, 1, NULL);
    
    // 优化
    cal_ga_result_t result;
    cal_genetic_algorithm_optimize(&ga, &result);
    
    printf("最优解: x = %.6f\n", result.x_optimal[0]);
    printf("最优值: f = %.6f\n", -result.f_optimal);
    
    // 清理
    cal_genetic_algorithm_free(&ga);
    return 0;
}
```

### 示例2：PID参数优化

```c
// 适应度函数：评估PID控制性能
cal_real_t pid_fitness(const cal_real_t* params, uint32_t n, void* user_data) {
    cal_real_t kp = params[0];
    cal_real_t ki = params[1];
    cal_real_t kd = params[2];
    
    // 仿真系统响应，计算性能指标
    cal_real_t ise = simulate_system(kp, ki, kd);
    
    return -ise;  // 最小化ISE
}

int main() {
    cal_ga_config_t config;
    cal_genetic_algorithm_default_config(&config, 3);
    
    cal_real_t lower[3] = {0.0, 0.0, 0.0};
    cal_real_t upper[3] = {10.0, 5.0, 2.0};
    config.lower_bounds = lower;
    config.upper_bounds = upper;
    
    cal_ga_t ga;
    cal_genetic_algorithm_init(&ga, &config, pid_fitness, 3, NULL);
    
    cal_ga_result_t result;
    cal_genetic_algorithm_optimize(&ga, &result);
    
    printf("最优PID参数:\n");
    printf("Kp = %.6f\n", result.x_optimal[0]);
    printf("Ki = %.6f\n", result.x_optimal[1]);
    printf("Kd = %.6f\n", result.x_optimal[2]);
    
    cal_genetic_algorithm_free(&ga);
    return 0;
}
```

## 参数调优指南

### 种群大小（population_size）
- 小种群（20-30）：收敛快，但可能陷入局部最优
- 大种群（50-100）：搜索能力强，但计算量大
- 推荐：30-50

### 交叉率（crossover_rate）
- 高交叉率（0.8-0.95）：加快信息交换
- 低交叉率（0.5-0.7）：保持多样性
- 推荐：0.8-0.9

### 变异率（mutation_rate）
- 高变异率（0.2-0.5）：增加探索能力，但可能破坏好的解
- 低变异率（0.01-0.1）：保持稳定性
- 推荐：0.05-0.15，或使用自适应变异

### 精英保留率（elitism_rate）
- 推荐：0.05-0.2（保留5%-20%的最优个体）

### 选择策略
- 轮盘赌：适用于适应度差异大的问题
- 锦标赛：更通用，推荐使用

### 交叉策略
- 单点/两点交叉：适用于变量间有顺序关系的问题
- 均匀交叉：适用于变量独立的问题
- 算术交叉：适用于连续优化问题（推荐）

## 性能特点

### 优点
1. 全局搜索能力强，不易陷入局部最优
2. 不需要梯度信息，适用于黑盒优化
3. 并行性好，易于并行实现
4. 鲁棒性强，对噪声不敏感

### 缺点
1. 收敛速度较慢
2. 参数较多，需要调优
3. 对高维问题效率较低
4. 精确解精度有限

### 适用场景
- 参数优化（如PID参数整定）
- 多峰函数优化
- 组合优化问题
- 黑盒优化问题
- 不可微优化问题

## 与其他算法对比

| 算法 | 收敛速度 | 全局搜索 | 参数数量 | 适用场景 |
|------|---------|---------|---------|---------|
| 遗传算法 | 中等 | 强 | 多 | 通用优化 |
| 粒子群优化 | 快 | 中等 | 少 | 连续优化 |
| 梯度下降 | 很快 | 弱 | 少 | 可微优化 |
| 模拟退火 | 慢 | 强 | 少 | 组合优化 |

## 实现细节

### 内存管理
- 动态分配种群和个体内存
- 使用双缓冲（population和offspring）避免频繁分配
- 提供free函数释放所有资源

### 随机数生成
- 使用标准库rand()函数
- 初始化时用time()设置种子
- 提供cal_ga_random()辅助函数

### 边界处理
- 初始化时在边界内随机生成
- 变异和交叉后进行边界约束
- 使用clamp函数限制范围

### 收敛判断
- 最大代数限制
- 停滞代数检测（连续20代无改进）
- 容差检测（适应度变化小于tolerance）

## 测试和验证

### 测试函数

1. **Sphere函数**：f(x) = Σx_i²，最优解x*=0
2. **Rosenbrock函数**：f(x,y) = (1-x)² + 100(y-x²)²，最优解(1,1)
3. **Rastrigin函数**：多峰函数，测试全局搜索能力

### 性能指标
- 收敛代数
- 最优解精度
- 成功率（多次运行）
- 计算时间

## 未来改进方向

1. 支持约束优化（罚函数法、可行性规则）
2. 实现多目标遗传算法（NSGA-II）
3. 添加更多交叉和变异策略
4. 支持整数编码和混合编码
5. 实现并行遗传算法
6. 添加局部搜索混合策略

## 参考文献

1. Holland, J. H. (1975). Adaptation in Natural and Artificial Systems.
2. Goldberg, D. E. (1989). Genetic Algorithms in Search, Optimization, and Machine Learning.
3. Deb, K. (2001). Multi-Objective Optimization using Evolutionary Algorithms.

## 总结

本实现提供了一个功能完整、易于使用的遗传算法框架，支持多种选择和交叉策略，具有自适应变异和精英保留等高级特性。适用于各种参数优化问题，特别是PID控制器参数整定等控制系统优化任务。
