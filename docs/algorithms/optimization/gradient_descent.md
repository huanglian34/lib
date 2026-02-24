# 梯度下降算法 / Gradient Descent Algorithm

## 概述 / Overview

梯度下降是一种迭代优化算法，用于寻找函数的局部最小值。通过沿着梯度的反方向更新参数，逐步逼近最优解。广泛应用于参数整定、机器学习和自适应控制。

Gradient descent is an iterative optimization algorithm for finding local minima of functions. It updates parameters in the opposite direction of the gradient, gradually approaching the optimal solution. Widely used in parameter tuning, machine learning, and adaptive control.

## 数学原理 / Mathematical Principle

### 基本梯度下降 / Basic Gradient Descent

$$\theta_{k+1} = \theta_k - \alpha \nabla f(\theta_k)$$

其中：
- $\theta$ 是参数向量
- $\alpha$ 是学习率
- $\nabla f$ 是目标函数的梯度

### 收敛条件 / Convergence Condition

$$\|\nabla f(\theta_k)\| < \epsilon$$

## 算法变体 / Algorithm Variants

### 1. 批量梯度下降 / Batch Gradient Descent
使用全部数据计算梯度

### 2. 随机梯度下降 / Stochastic Gradient Descent (SGD)
每次使用单个样本计算梯度

### 3. 小批量梯度下降 / Mini-Batch Gradient Descent
使用小批量数据计算梯度

### 4. 动量法 / Momentum
$$v_{k+1} = \beta v_k + \alpha \nabla f(\theta_k)$$
$$\theta_{k+1} = \theta_k - v_{k+1}$$

### 5. Adam优化器 / Adam Optimizer
结合动量和自适应学习率

## 算法实现 / Algorithm Implementation

### 数据结构 / Data Structure

```c
#include <stdint.h>
#include <math.h>
#include <string.h>

typedef enum {
    GD_BATCH,                // 批量梯度下降
    GD_STOCHASTIC,           // 随机梯度下降
    GD_MOMENTUM,             // 动量法
    GD_ADAM                  // Adam优化器
} GradientDescentType;

typedef struct {
    float* params;           // 参数向量
    float* gradient;         // 梯度向量
    float* velocity;         // 速度向量（动量法）
    float* m;                // 一阶矩估计（Adam）
    float* v;                // 二阶矩估计（Adam）
    
    uint32_t dim;            // 参数维度
    float learning_rate;     // 学习率
    float momentum;          // 动量系数
    float beta1;             // Adam参数
    float beta2;             // Adam参数
    float epsilon;           // 数值稳定性参数
    
    uint32_t iteration;      // 迭代次数
    GradientDescentType type; // 算法类型
} GradientDescent;

// 目标函数和梯度函数类型
typedef float (*ObjectiveFunction)(float* params, uint32_t dim, void* user_data);
typedef void (*GradientFunction)(float* params, float* gradient, 
                                uint32_t dim, void* user_data);
```

### 初始化函数 / Initialization Function

```c
GradientDescent* gd_create(uint32_t dim, 
                          GradientDescentType type,
                          float learning_rate) {
    GradientDescent* gd = (GradientDescent*)malloc(sizeof(GradientDescent));
    if (!gd) return NULL;
    
    gd->dim = dim;
    gd->type = type;
    gd->learning_rate = learning_rate;
    gd->iteration = 0;
    
    gd->params = (float*)calloc(dim, sizeof(float));
    gd->gradient = (float*)calloc(dim, sizeof(float));
    
    if (type == GD_MOMENTUM || type == GD_ADAM) {
        gd->velocity = (float*)calloc(dim, sizeof(float));
    } else {
        gd->velocity = NULL;
    }
    
    if (type == GD_ADAM) {
        gd->m = (float*)calloc(dim, sizeof(float));
        gd->v = (float*)calloc(dim, sizeof(float));
        gd->beta1 = 0.9f;
        gd->beta2 = 0.999f;
        gd->epsilon = 1e-8f;
    } else {
        gd->m = NULL;
        gd->v = NULL;
    }
    
    gd->momentum = 0.9f;  // 默认动量系数
    
    return gd;
}

void gd_free(GradientDescent* gd) {
    if (gd) {
        free(gd->params);
        free(gd->gradient);
        if (gd->velocity) free(gd->velocity);
        if (gd->m) free(gd->m);
        if (gd->v) free(gd->v);
        free(gd);
    }
}
```

### 基本梯度下降 / Basic Gradient Descent

```c
void gd_step_basic(GradientDescent* gd,
                  GradientFunction grad_func,
                  void* user_data) {
    // 计算梯度
    grad_func(gd->params, gd->gradient, gd->dim, user_data);
    
    // 更新参数
    for (uint32_t i = 0; i < gd->dim; i++) {
        gd->params[i] -= gd->learning_rate * gd->gradient[i];
    }
    
    gd->iteration++;
}
```

### 动量法 / Momentum Method

```c
void gd_step_momentum(GradientDescent* gd,
                     GradientFunction grad_func,
                     void* user_data) {
    // 计算梯度
    grad_func(gd->params, gd->gradient, gd->dim, user_data);
    
    // 更新速度和参数
    for (uint32_t i = 0; i < gd->dim; i++) {
        gd->velocity[i] = gd->momentum * gd->velocity[i] + 
                         gd->learning_rate * gd->gradient[i];
        gd->params[i] -= gd->velocity[i];
    }
    
    gd->iteration++;
}
```

### Adam优化器 / Adam Optimizer

```c
void gd_step_adam(GradientDescent* gd,
                 GradientFunction grad_func,
                 void* user_data) {
    // 计算梯度
    grad_func(gd->params, gd->gradient, gd->dim, user_data);
    
    gd->iteration++;
    
    // 更新一阶和二阶矩估计
    for (uint32_t i = 0; i < gd->dim; i++) {
        gd->m[i] = gd->beta1 * gd->m[i] + (1.0f - gd->beta1) * gd->gradient[i];
        gd->v[i] = gd->beta2 * gd->v[i] + 
                   (1.0f - gd->beta2) * gd->gradient[i] * gd->gradient[i];
        
        // 偏差修正
        float m_hat = gd->m[i] / (1.0f - powf(gd->beta1, gd->iteration));
        float v_hat = gd->v[i] / (1.0f - powf(gd->beta2, gd->iteration));
        
        // 更新参数
        gd->params[i] -= gd->learning_rate * m_hat / (sqrtf(v_hat) + gd->epsilon);
    }
}
```

### 统一更新接口 / Unified Update Interface

```c
void gd_step(GradientDescent* gd,
            GradientFunction grad_func,
            void* user_data) {
    switch (gd->type) {
        case GD_BATCH:
        case GD_STOCHASTIC:
            gd_step_basic(gd, grad_func, user_data);
            break;
            
        case GD_MOMENTUM:
            gd_step_momentum(gd, grad_func, user_data);
            break;
            
        case GD_ADAM:
            gd_step_adam(gd, grad_func, user_data);
            break;
    }
}
```

### 数值梯度计算 / Numerical Gradient

```c
void gd_numerical_gradient(ObjectiveFunction obj_func,
                          float* params,
                          float* gradient,
                          uint32_t dim,
                          void* user_data,
                          float h) {
    for (uint32_t i = 0; i < dim; i++) {
        float original = params[i];
        
        // f(x + h)
        params[i] = original + h;
        float f_plus = obj_func(params, dim, user_data);
        
        // f(x - h)
        params[i] = original - h;
        float f_minus = obj_func(params, dim, user_data);
        
        // 中心差分
        gradient[i] = (f_plus - f_minus) / (2.0f * h);
        
        // 恢复原值
        params[i] = original;
    }
}
```

### 学习率调度 / Learning Rate Scheduling

```c
typedef enum {
    LR_CONSTANT,             // 恒定学习率
    LR_STEP_DECAY,           // 阶梯衰减
    LR_EXPONENTIAL_DECAY,    // 指数衰减
    LR_COSINE_ANNEALING      // 余弦退火
} LearningRateSchedule;

float gd_get_learning_rate(GradientDescent* gd,
                          LearningRateSchedule schedule,
                          float initial_lr,
                          uint32_t decay_steps,
                          float decay_rate) {
    switch (schedule) {
        case LR_CONSTANT:
            return initial_lr;
            
        case LR_STEP_DECAY:
            return initial_lr * powf(decay_rate, gd->iteration / decay_steps);
            
        case LR_EXPONENTIAL_DECAY:
            return initial_lr * expf(-decay_rate * gd->iteration);
            
        case LR_COSINE_ANNEALING: {
            float progress = (float)gd->iteration / decay_steps;
            return initial_lr * 0.5f * (1.0f + cosf(PI * progress));
        }
            
        default:
            return initial_lr;
    }
}
```

## 使用示例 / Usage Example

### 简单二次函数优化 / Simple Quadratic Function

```c
#include "cal_gradient_descent.h"

// 目标函数：f(x, y) = x^2 + y^2
float quadratic_function(float* params, uint32_t dim, void* user_data) {
    return params[0] * params[0] + params[1] * params[1];
}

// 梯度：∇f = [2x, 2y]
void quadratic_gradient(float* params, float* gradient, 
                       uint32_t dim, void* user_data) {
    gradient[0] = 2.0f * params[0];
    gradient[1] = 2.0f * params[1];
}

int main(void) {
    // 创建优化器
    GradientDescent* gd = gd_create(2, GD_ADAM, 0.1f);
    
    // 初始化参数
    gd->params[0] = 5.0f;
    gd->params[1] = 5.0f;
    
    printf("Initial: x=%.4f, y=%.4f, f=%.4f\n",
           gd->params[0], gd->params[1],
           quadratic_function(gd->params, 2, NULL));
    
    // 优化迭代
    for (int i = 0; i < 100; i++) {
        gd_step(gd, quadratic_gradient, NULL);
        
        if (i % 10 == 0) {
            printf("Iter %d: x=%.4f, y=%.4f, f=%.4f\n",
                   i, gd->params[0], gd->params[1],
                   quadratic_function(gd->params, 2, NULL));
        }
    }
    
    gd_free(gd);
    return 0;
}
```

### PID参数自整定 / PID Auto-Tuning

```c
#include "cal_gradient_descent.h"
#include "cal_pid.h"

typedef struct {
    float* setpoints;
    float* measurements;
    uint32_t num_samples;
} PIDTuningData;

// 目标函数：最小化误差平方和
float pid_cost_function(float* params, uint32_t dim, void* user_data) {
    PIDTuningData* data = (PIDTuningData*)user_data;
    
    PIDController pid;
    pid_init(&pid, params[0], params[1], params[2], 0.01f);
    
    float total_error = 0.0f;
    
    for (uint32_t i = 0; i < data->num_samples; i++) {
        float output = pid_update(&pid, data->setpoints[i], 
                                 data->measurements[i]);
        float error = data->setpoints[i] - data->measurements[i];
        total_error += error * error;
    }
    
    return total_error / data->num_samples;
}

int main(void) {
    // 准备训练数据
    PIDTuningData data;
    data.num_samples = 1000;
    data.setpoints = (float*)malloc(1000 * sizeof(float));
    data.measurements = (float*)malloc(1000 * sizeof(float));
    
    // 填充数据...
    
    // 创建优化器
    GradientDescent* gd = gd_create(3, GD_ADAM, 0.01f);
    
    // 初始PID参数
    gd->params[0] = 1.0f;  // Kp
    gd->params[1] = 0.1f;  // Ki
    gd->params[2] = 0.01f; // Kd
    
    // 优化
    for (int i = 0; i < 500; i++) {
        // 使用数值梯度
        gd_numerical_gradient(pid_cost_function, gd->params,
                            gd->gradient, 3, &data, 1e-4f);
        gd_step(gd, NULL, &data);
        
        if (i % 50 == 0) {
            float cost = pid_cost_function(gd->params, 3, &data);
            printf("Iter %d: Kp=%.4f, Ki=%.4f, Kd=%.4f, Cost=%.4f\n",
                   i, gd->params[0], gd->params[1], gd->params[2], cost);
        }
    }
    
    printf("Optimized PID: Kp=%.4f, Ki=%.4f, Kd=%.4f\n",
           gd->params[0], gd->params[1], gd->params[2]);
    
    gd_free(gd);
    free(data.setpoints);
    free(data.measurements);
    
    return 0;
}
```

## 性能指标 / Performance Metrics

- **收敛速度**：取决于学习率和问题条件数
- **计算复杂度**：O(n)每次迭代
- **内存需求**：O(n)

## 注意事项 / Notes

1. **学习率选择**：过大导致发散，过小收敛慢
2. **局部最优**：可能陷入局部最小值
3. **梯度消失**：深度网络中需要特殊处理
4. **数值稳定性**：注意浮点运算精度

## 参考文献 / References

1. Ruder, S. (2016). *An Overview of Gradient Descent Optimization Algorithms*
2. Kingma, D. P., & Ba, J. (2014). *Adam: A Method for Stochastic Optimization*

## 相关算法 / Related Algorithms

- [牛顿法](newton_method.md)
- [粒子群优化](particle_swarm.md)
- [遗传算法](genetic_algorithm.md)
