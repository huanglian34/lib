# 滑模控制 (Sliding Mode Control)

## 概述 (Overview)

滑模控制是一种变结构控制方法，通过设计切换函数使系统状态在滑模面上滑动到达平衡点。具有很强的鲁棒性，对参数变化和外部扰动不敏感。

## 数学原理 (Mathematical Principles)

### 系统模型

考虑二阶系统：
$$\ddot{x} = f(x, \dot{x}, t) + b(x, \dot{x}, t)u + d(t)$$

其中 $d(t)$ 为扰动，$u$ 为控制输入。

### 滑模面设计

线性滑模面：
$$s = c e + \dot{e}$$

其中 $e = x_d - x$ 为跟踪误差，$c > 0$ 为滑模面参数。

### 控制律设计

典型的滑模控制律：
$$u = u_{eq} + u_{sw}$$

等效控制：
$$u_{eq} = \frac{1}{b}(-f + \ddot{x}_d + c\dot{e})$$

切换控制：
$$u_{sw} = -k \cdot \text{sgn}(s)$$

其中 $k > 0$ 为切换增益，$\text{sgn}(\cdot)$ 为符号函数。

### 趋近律

为减小抖振，采用趋近律：

**指数趋近律**：
$$\dot{s} = -\varepsilon \cdot \text{sgn}(s) - k s, \quad \varepsilon > 0, k > 0$$

**幂次趋近律**：
$$\dot{s} = -k |s|^\alpha \cdot \text{sgn}(s), \quad 0 < \alpha < 1$$

**饱和函数趋近律**：
$$\dot{s} = -k \cdot \text{sat}(s/\phi)$$

其中饱和函数：
$$\text{sat}(s/\phi) = \begin{cases}
1, & s/\phi > 1 \\
s/\phi, & |s/\phi| \leq 1 \\
-1, & s/\phi < -1
\end{cases}$$

## 算法步骤 (Algorithm Steps)

1. 定义跟踪误差：$e = x_d - x$, $\dot{e} = \dot{x}_d - \dot{x}$
2. 计算滑模面：$s = c e + \dot{e}$
3. 计算等效控制：$u_{eq}$
4. 计算切换控制：$u_{sw} = -k \cdot \text{sat}(s/\phi)$
5. 总控制量：$u = u_{eq} + u_{sw}$
6. 输出限幅

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 | 调节方法 |
|------|------|--------|----------|
| $c$ | 滑模面参数 | 1 ~ 100 | 影响收敛速度 |
| $k$ | 切换增益 | 0.1 ~ 10 | 需大于扰动上界 |
| $\phi$ | 边界层厚度 | 0.01 ~ 1 | 权衡抖振和精度 |
| $\varepsilon$ | 趋近律参数 | 0.1 ~ 1 | 影响趋近速度 |

## 使用场景 (Use Cases)

- 机器人控制
- 电机伺服系统
- 飞行器姿态控制
- 不确定性系统
- 强扰动环境
- 需要鲁棒性的场合

## 优缺点 (Pros and Cons)

**优点**：
- 鲁棒性强
- 对参数变化不敏感
- 响应快速
- 易于实现
- 理论完善

**缺点**：
- 存在抖振现象
- 需要状态导数信息
- 高频切换对执行器不利
- 需要扰动上界信息

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

typedef struct {
    float c;                // 滑模面参数
    float k;                // 切换增益
    float phi;              // 边界层厚度
    float dt;               // 采样周期
    float prev_error;       // 上次误差
    float output_min;       // 输出下限
    float output_max;       // 输出上限
} SlidingMode_t;

/**
 * @brief 符号函数
 */
static float sign(float x) {
    if (x > 0) return 1.0f;
    if (x < 0) return -1.0f;
    return 0.0f;
}

/**
 * @brief 饱和函数
 */
static float sat(float x, float phi) {
    if (x > phi) return 1.0f;
    if (x < -phi) return -1.0f;
    return x / phi;
}

/**
 * @brief 限幅函数
 */
static float clamp(float value, float min, float max) {
    if (value > max) return max;
    if (value < min) return min;
    return value;
}

/**
 * @brief 初始化滑模控制器
 */
void SlidingMode_Init(SlidingMode_t *smc, float c, float k, float phi, float dt,
                      float out_min, float out_max) {
    smc->c = c;
    smc->k = k;
    smc->phi = phi;
    smc->dt = dt;
    smc->prev_error = 0.0f;
    smc->output_min = out_min;
    smc->output_max = out_max;
}

/**
 * @brief 滑模控制计算（基本型）
 * @param smc 滑模控制器结构体
 * @param setpoint 目标值
 * @param feedback 反馈值
 * @param velocity 速度反馈（如果没有可用差分估计）
 * @return 控制输出
 */
float SlidingMode_Update(SlidingMode_t *smc, float setpoint, float feedback, float velocity) {
    // 计算误差
    float error = setpoint - feedback;
    
    // 计算误差导数（如果没有速度反馈，用差分近似）
    float d_error;
    if (velocity != 0.0f) {
        d_error = -velocity;  // 假设setpoint恒定
    } else {
        d_error = (error - smc->prev_error) / smc->dt;
    }
    
    // 计算滑模面
    float s = smc->c * error + d_error;
    
    // 计算控制量（使用饱和函数减小抖振）
    float u_sw = -smc->k * sat(s, smc->phi);
    
    // 等效控制项（简化，假设系统为积分器串联）
    float u_eq = smc->c * d_error;
    
    // 总控制量
    float output = u_eq + u_sw;
    
    // 输出限幅
    output = clamp(output, smc->output_min, smc->output_max);
    
    // 保存当前误差
    smc->prev_error = error;
    
    return output;
}

/**
 * @brief 滑模控制计算（指数趋近律）
 */
float SlidingMode_Update_Exponential(SlidingMode_t *smc, float setpoint, float feedback,
                                     float velocity, float epsilon) {
    float error = setpoint - feedback;
    float d_error = (velocity != 0.0f) ? -velocity : (error - smc->prev_error) / smc->dt;
    
    // 滑模面
    float s = smc->c * error + d_error;
    
    // 指数趋近律：u_sw = -epsilon*sgn(s) - k*s
    float u_sw = -epsilon * sign(s) - smc->k * s;
    
    // 等效控制
    float u_eq = smc->c * d_error;
    
    float output = u_eq + u_sw;
    output = clamp(output, smc->output_min, smc->output_max);
    
    smc->prev_error = error;
    return output;
}

/**
 * @brief 滑模控制计算（幂次趋近律）
 */
float SlidingMode_Update_Power(SlidingMode_t *smc, float setpoint, float feedback,
                               float velocity, float alpha) {
    float error = setpoint - feedback;
    float d_error = (velocity != 0.0f) ? -velocity : (error - smc->prev_error) / smc->dt;
    
    // 滑模面
    float s = smc->c * error + d_error;
    
    // 幂次趋近律：u_sw = -k*|s|^alpha*sgn(s)
    float u_sw = -smc->k * powf(fabsf(s), alpha) * sign(s);
    
    // 等效控制
    float u_eq = smc->c * d_error;
    
    float output = u_eq + u_sw;
    output = clamp(output, smc->output_min, smc->output_max);
    
    smc->prev_error = error;
    return output;
}

/**
 * @brief 获取滑模面值（用于调试）
 */
float SlidingMode_GetSurface(SlidingMode_t *smc, float error, float d_error) {
    return smc->c * error + d_error;
}

/**
 * @brief 重置滑模控制器
 */
void SlidingMode_Reset(SlidingMode_t *smc) {
    smc->prev_error = 0.0f;
}

/**
 * @brief 使用示例 - 基本滑模控制
 */
void example_basic(void) {
    SlidingMode_t smc;
    
    // 初始化：c=10, k=5, phi=0.1, dt=0.01s, 输出范围[-100, 100]
    SlidingMode_Init(&smc, 10.0f, 5.0f, 0.1f, 0.01f, -100.0f, 100.0f);
    
    float setpoint = 50.0f;
    float feedback = 0.0f;
    float velocity = 0.0f;
    
    for (int i = 0; i < 1000; i++) {
        float output = SlidingMode_Update(&smc, setpoint, feedback, velocity);
        
        // 监控滑模面
        float error = setpoint - feedback;
        float d_error = -velocity;
        float s = SlidingMode_GetSurface(&smc, error, d_error);
        // printf("s=%.3f, output=%.2f\n", s, output);
    }
}

/**
 * @brief 使用示例 - 指数趋近律
 */
void example_exponential(void) {
    SlidingMode_t smc;
    SlidingMode_Init(&smc, 10.0f, 5.0f, 0.1f, 0.01f, -100.0f, 100.0f);
    
    float setpoint = 50.0f;
    float feedback = 0.0f;
    float velocity = 0.0f;
    float epsilon = 0.5f;  // 趋近律参数
    
    for (int i = 0; i < 1000; i++) {
        float output = SlidingMode_Update_Exponential(&smc, setpoint, feedback, velocity, epsilon);
        // 应用控制输出
    }
}

/**
 * @brief 使用示例 - 幂次趋近律
 */
void example_power(void) {
    SlidingMode_t smc;
    SlidingMode_Init(&smc, 10.0f, 5.0f, 0.1f, 0.01f, -100.0f, 100.0f);
    
    float setpoint = 50.0f;
    float feedback = 0.0f;
    float velocity = 0.0f;
    float alpha = 0.5f;  // 幂次参数
    
    for (int i = 0; i < 1000; i++) {
        float output = SlidingMode_Update_Power(&smc, setpoint, feedback, velocity, alpha);
        // 应用控制输出
    }
}
```

## 抖振抑制方法 (Chattering Reduction)

1. **边界层法**：用饱和函数替代符号函数
2. **高阶滑模**：使用高阶导数信息
3. **观测器法**：用观测器估计扰动
4. **自适应增益**：根据滑模面动态调整增益

## 参考文献 (References)

1. Utkin, V. I. (1992). Sliding Modes in Control and Optimization. Springer-Verlag.
2. Edwards, C., & Spurgeon, S. (1998). Sliding Mode Control: Theory and Applications. CRC Press.
3. 刘金琨. (2015). 滑模变结构控制MATLAB仿真(第3版). 清华大学出版社.
4. Slotine, J. J. E., & Li, W. (1991). Applied Nonlinear Control. Prentice Hall.
