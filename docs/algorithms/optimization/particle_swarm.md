# 粒子群优化 / Particle Swarm Optimization (PSO)

## 概述 / Overview

粒子群优化（PSO）是一种基于群体智能的全局优化算法，模拟鸟群觅食行为。每个粒子代表解空间中的一个候选解，通过跟踪个体最优和全局最优来更新位置和速度，最终收敛到最优解。

Particle Swarm Optimization (PSO) is a global optimization algorithm based on swarm intelligence, simulating bird flocking behavior. Each particle represents a candidate solution in the search space, updating its position and velocity by tracking personal best and global best, eventually converging to the optimal solution.

## 数学原理 / Mathematical Principles

### 粒子状态 / Particle State

每个粒子 $i$ 具有：
- 位置：$\mathbf{x}_i$ （当前解）
- 速度：$\mathbf{v}_i$ （搜索方向和步长）
- 个体最优：$\mathbf{p}_i$ （历史最佳位置）
- 全局最优：$\mathbf{g}$ （群体最佳位置）

### 速度更新公式 / Velocity Update

$$\mathbf{v}_i(t+1) = w \mathbf{v}_i(t) + c_1 r_1 (\mathbf{p}_i - \mathbf{x}_i(t)) + c_2 r_2 (\mathbf{g} - \mathbf{x}_i(t))$$

其中：
- $w$ 是惯性权重（inertia weight）
- $c_1$ 是认知系数（cognitive coefficient）
- $c_2$ 是社会系数（social coefficient）
- $r_1, r_2$ 是 [0,1] 区间的随机数

### 位置更新公式 / Position Update

$$\mathbf{x}_i(t+1) = \mathbf{x}_i(t) + \mathbf{v}_i(t+1)$$

### 三个组成部分 / Three Components

1. **惯性项**：$w \mathbf{v}_i(t)$ - 保持当前搜索方向
2. **认知项**：$c_1 r_1 (\mathbf{p}_i - \mathbf{x}_i(t))$ - 向个体最优移动
3. **社会项**：$c_2 r_2 (\mathbf{g} - \mathbf{x}_i(t))$ - 向全局最优移动

## 算法步骤 / Algorithm Steps

1. **初始化** / Initialization
   - 随机初始化粒子位置和速度
   - 设置个体最优为初始位置
   - 计算并设置全局最优

2. **迭代过程** / Iteration
   - 对每个粒子：
     - 计算适应度值
     - 更新个体最优
     - 更新全局最优
     - 更新速度（应用速度限制）
     - 更新位置（应用边界约束）

3. **终止条件** / Termination
   - 达到最大迭代次数
   - 适应度值满足要求
   - 群体收敛（多样性低于阈值）

## 参数说明 / Parameters

| 参数 | 说明 | 典型值 |
|------|------|--------|
| `swarm_size` | 粒子群大小 | 20-50 |
| `dim` | 搜索空间维度 | 问题相关 |
| `w` | 惯性权重 | 0.4-0.9 |
| `c1` | 认知系数 | 1.5-2.0 |
| `c2` | 社会系数 | 1.5-2.0 |
| `v_max` | 最大速度 | 搜索范围的10-20% |
| `max_iterations` | 最大迭代次数 | 100-1000 |

### 参数选择建议 / Parameter Selection

- **惯性权重递减**：从0.9线性递减到0.4，平衡探索和开发
- **认知和社会系数**：通常 $c_1 + c_2 \approx 4.0$
- **粒子数量**：一般为维度的5-10倍

## 使用场景 / Use Cases

1. **PID参数整定** / PID Tuning
   - 自动优化Kp、Ki、Kd参数
   - 多目标优化（超调、稳定时间等）

2. **电机控制参数优化** / Motor Control Parameter Optimization
   - 电流环、速度环参数
   - 弱磁控制参数

3. **路径规划** / Path Planning
   - 机器人路径优化
   - 避障路径搜索

4. **神经网络训练** / Neural Network Training
   - 权重优化
   - 超参数搜索

5. **电源系统优化** / Power System Optimization
   - 变换器参数优化
   - 效率最大化

## 优缺点 / Pros and Cons

### 优点 / Advantages
- **无需梯度**：不需要目标函数可导
- **全局搜索**：能够跳出局部最优
- **实现简单**：算法结构清晰，易于编程
- **并行性好**：粒子独立评估，易于并行化
- **鲁棒性强**：对初始值不敏感

### 缺点 / Disadvantages
- **收敛速度**：后期收敛较慢
- **参数敏感**：性能依赖参数设置
- **早熟收敛**：可能过早收敛到局部最优
- **计算量大**：需要多次函数评估

## 代码示例 / Code Example

```c
#include "cal_particle_swarm.h"
#include <stdio.h>
#include <math.h>

// 目标函数：Sphere函数 f(x) = sum(x_i^2)
float sphere_function(const float* x, uint32_t dim, void* user_data) {
    float sum = 0.0f;
    for (uint32_t i = 0; i < dim; i++) {
        sum += x[i] * x[i];
    }
    return sum;  // 最小值为0，在原点
}

// PID参数优化示例
typedef struct {
    float setpoint;
    float* response_data;
    uint32_t data_length;
} pid_opt_data_t;

float pid_cost_function(const float* params, uint32_t dim, void* user_data) {
    // params[0] = Kp, params[1] = Ki, params[2] = Kd
    pid_opt_data_t* data = (pid_opt_data_t*)user_data;
    
    // 模拟PID控制并计算性能指标
    float ise = 0.0f;  // Integral Square Error
    float overshoot = 0.0f;
    
    // ... 运行PID仿真 ...
    
    // 多目标成本函数
    return ise + 10.0f * overshoot;
}

int main(void) {
    // 示例1：简单函数优化
    printf("=== 示例1：Sphere函数优化 ===\n");
    
    cal_pso_t pso;
    cal_pso_config_t config = {
        .swarm_size = 30,
        .dim = 3,
        .w = 0.7f,
        .c1 = 1.5f,
        .c2 = 1.5f,
        .v_max = 5.0f,
        .max_iterations = 100
    };
    
    // 设置搜索边界
    float lower_bounds[3] = {-10.0f, -10.0f, -10.0f};
    float upper_bounds[3] = {10.0f, 10.0f, 10.0f};
    
    cal_error_t err = cal_pso_init(&pso, &config, lower_bounds, upper_bounds);
    if (err != CAL_OK) {
        printf("初始化失败\n");
        return -1;
    }
    
    // 设置目标函数
    cal_pso_set_objective(&pso, sphere_function, NULL);
    
    // 执行优化
    float best_position[3];
    float best_fitness;
    uint32_t iterations;
    
    err = cal_pso_optimize(&pso, best_position, &best_fitness, &iterations);
    
    if (err == CAL_OK) {
        printf("优化成功！\n");
        printf("最优解: [%.6f, %.6f, %.6f]\n", 
               best_position[0], best_position[1], best_position[2]);
        printf("最优值: %.6f\n", best_fitness);
        printf("迭代次数: %u\n", iterations);
    }
    
    // 示例2：PID参数优化
    printf("\n=== 示例2：PID参数优化 ===\n");
    
    cal_pso_config_t pid_config = {
        .swarm_size = 40,
        .dim = 3,  // Kp, Ki, Kd
        .w = 0.8f,
        .c1 = 2.0f,
        .c2 = 2.0f,
        .v_max = 2.0f,
        .max_iterations = 200
    };
    
    float pid_lower[3] = {0.0f, 0.0f, 0.0f};
    float pid_upper[3] = {10.0f, 5.0f, 2.0f};
    
    cal_pso_t pid_pso;
    err = cal_pso_init(&pid_pso, &pid_config, pid_lower, pid_upper);
    
    pid_opt_data_t opt_data = {
        .setpoint = 100.0f,
        .response_data = NULL,
        .data_length = 1000
    };
    
    cal_pso_set_objective(&pid_pso, pid_cost_function, &opt_data);
    
    float pid_params[3];
    err = cal_pso_optimize(&pid_pso, pid_params, &best_fitness, &iterations);
    
    if (err == CAL_OK) {
        printf("PID参数优化完成！\n");
        printf("Kp = %.4f\n", pid_params[0]);
        printf("Ki = %.4f\n", pid_params[1]);
        printf("Kd = %.4f\n", pid_params[2]);
        printf("成本函数值: %.6f\n", best_fitness);
    }
    
    return 0;
}
```

## 改进方法 / Improvements

### 1. 自适应PSO / Adaptive PSO
动态调整惯性权重和加速系数：
$$w(t) = w_{max} - \frac{w_{max} - w_{min}}{T_{max}} \cdot t$$

### 2. 带收缩因子的PSO / PSO with Constriction Factor
$$\mathbf{v}_i(t+1) = \chi [\mathbf{v}_i(t) + c_1 r_1 (\mathbf{p}_i - \mathbf{x}_i) + c_2 r_2 (\mathbf{g} - \mathbf{x}_i)]$$

其中 $\chi = \frac{2}{|2 - \phi - \sqrt{\phi^2 - 4\phi}|}$，$\phi = c_1 + c_2 > 4$

### 3. 多群体PSO / Multi-Swarm PSO
使用多个子群体并行搜索，定期交换信息

### 4. 混合PSO / Hybrid PSO
结合局部搜索算法（如梯度下降）提高精度

## 测试函数 / Test Functions

### Sphere函数
$$f(\mathbf{x}) = \sum_{i=1}^{n} x_i^2$$
最优解：$\mathbf{x}^* = \mathbf{0}$，$f(\mathbf{x}^*) = 0$

### Rosenbrock函数
$$f(\mathbf{x}) = \sum_{i=1}^{n-1} [100(x_{i+1} - x_i^2)^2 + (1 - x_i)^2]$$
最优解：$\mathbf{x}^* = \mathbf{1}$，$f(\mathbf{x}^*) = 0$

### Rastrigin函数
$$f(\mathbf{x}) = 10n + \sum_{i=1}^{n} [x_i^2 - 10\cos(2\pi x_i)]$$
最优解：$\mathbf{x}^* = \mathbf{0}$，$f(\mathbf{x}^*) = 0$

## 参考文献 / References

1. Kennedy, J., & Eberhart, R. (1995). Particle swarm optimization. Proceedings of ICNN'95.
2. Shi, Y., & Eberhart, R. (1998). A modified particle swarm optimizer. IEEE CEC.
3. Clerc, M., & Kennedy, J. (2002). The particle swarm - explosion, stability, and convergence. IEEE Trans. Evolutionary Computation.

## 相关算法 / Related Algorithms

- [遗传算法](genetic_algorithm.md) - 另一种进化算法
- [梯度下降](gradient_descent.md) - 基于梯度的优化
- [模糊PID](../control/fuzzy_pid.md) - PSO可用于参数优化
