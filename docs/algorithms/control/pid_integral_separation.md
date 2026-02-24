# 积分分离PID控制器 (Integral Separation PID Controller)

## 概述 (Overview)

积分分离PID是一种改进的PID控制算法，在误差较大时取消积分作用，避免积分饱和；在误差较小时引入积分作用，消除稳态误差。这种方法能有效改善系统的动态性能。

## 数学原理 (Mathematical Principles)

### 基本公式

$$u(k) = K_p e(k) + \beta(k) \cdot K_i \sum_{j=0}^k e(j) \Delta t + K_d \frac{e(k) - e(k-1)}{\Delta t}$$

其中积分系数 $\beta(k)$ 定义为：

$$\beta(k) = \begin{cases}
0, & |e(k)| > \varepsilon \\
1, & |e(k)| \leq \varepsilon
\end{cases}$$

或使用渐变形式：

$$\beta(k) = \begin{cases}
0, & |e(k)| > \varepsilon_1 \\
\frac{\varepsilon_1 - |e(k)|}{\varepsilon_1 - \varepsilon_0}, & \varepsilon_0 < |e(k)| \leq \varepsilon_1 \\
1, & |e(k)| \leq \varepsilon_0
\end{cases}$$

其中：
- $\varepsilon$ - 积分分离阈值
- $\varepsilon_0$ - 完全积分阈值
- $\varepsilon_1$ - 开始积分阈值

## 算法步骤 (Algorithm Steps)

### 基本积分分离

1. 计算误差：$e(k) = setpoint - feedback$
2. 判断误差大小，确定积分系数 $\beta(k)$
3. 计算比例项：$P = K_p \times e(k)$
4. 计算积分项：$I = \beta(k) \times K_i \times \sum e(j) \Delta t$
5. 计算微分项：$D = K_d \times [e(k) - e(k-1)] / \Delta t$
6. 计算总输出：$u(k) = P + I + D$
7. 输出限幅并保存历史数据

### 渐变积分分离

1. 计算误差：$e(k) = setpoint - feedback$
2. 根据误差大小计算渐变系数 $\beta(k)$
3. 其余步骤同基本积分分离

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 | 调节方法 |
|------|------|--------|----------|
| $K_p$ | 比例系数 | 0.1 ~ 10 | 同标准PID |
| $K_i$ | 积分系数 | 0.01 ~ 1 | 同标准PID |
| $K_d$ | 微分系数 | 0.001 ~ 0.1 | 同标准PID |
| $\varepsilon$ | 积分分离阈值 | 量程的5%~20% | 根据允许误差设定 |
| $\varepsilon_0$ | 完全积分阈值 | 量程的1%~5% | 小于分离阈值 |
| $\varepsilon_1$ | 开始积分阈值 | 量程的10%~30% | 大于完全积分阈值 |

## 使用场景 (Use Cases)

- 启动时误差很大的系统
- 容易产生积分饱和的系统
- 需要快速响应的场合
- 大惯性系统
- 执行器有饱和限制的系统
- 温度控制、液位控制等过程控制

## 优缺点 (Pros and Cons)

**优点**：
- 有效防止积分饱和
- 改善系统启动性能
- 减小超调量
- 提高系统响应速度
- 适应性强，参数调节相对容易

**缺点**：
- 增加了阈值参数，需要额外调节
- 在阈值附近可能产生抖动
- 渐变形式计算量稍大
- 需要根据具体系统选择合适的阈值

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

typedef enum {
    INTEGRAL_SEP_STEP,      // 阶跃式积分分离
    INTEGRAL_SEP_GRADIENT   // 渐变式积分分离
} IntegralSepMode_t;

typedef struct {
    float kp;                    // 比例系数
    float ki;                    // 积分系数
    float kd;                    // 微分系数
    float dt;                    // 采样周期
    float integral;              // 积分累积值
    float prev_error;            // 上次误差
    float output_min;            // 输出下限
    float output_max;            // 输出上限
    
    // 积分分离参数
    IntegralSepMode_t mode;      // 积分分离模式
    float threshold;             // 积分分离阈值（阶跃式）
    float threshold_low;         // 完全积分阈值（渐变式）
    float threshold_high;        // 开始积分阈值（渐变式）
} PID_IntegralSep_t;

/**
 * @brief 初始化积分分离PID控制器（阶跃式）
 */
void PID_IntegralSep_Init_Step(PID_IntegralSep_t *pid, float kp, float ki, float kd,
                               float dt, float threshold, float out_min, float out_max) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->dt = dt;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output_min = out_min;
    pid->output_max = out_max;
    
    pid->mode = INTEGRAL_SEP_STEP;
    pid->threshold = threshold;
    pid->threshold_low = 0.0f;
    pid->threshold_high = 0.0f;
}

/**
 * @brief 初始化积分分离PID控制器（渐变式）
 */
void PID_IntegralSep_Init_Gradient(PID_IntegralSep_t *pid, float kp, float ki, float kd,
                                   float dt, float threshold_low, float threshold_high,
                                   float out_min, float out_max) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->dt = dt;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output_min = out_min;
    pid->output_max = out_max;
    
    pid->mode = INTEGRAL_SEP_GRADIENT;
    pid->threshold = 0.0f;
    pid->threshold_low = threshold_low;
    pid->threshold_high = threshold_high;
}

/**
 * @brief 计算积分系数
 */
static float calculate_integral_coefficient(PID_IntegralSep_t *pid, float error) {
    float abs_error = fabsf(error);
    float beta = 0.0f;
    
    if (pid->mode == INTEGRAL_SEP_STEP) {
        // 阶跃式：误差小于阈值时积分
        beta = (abs_error <= pid->threshold) ? 1.0f : 0.0f;
    } else {
        // 渐变式：线性过渡
        if (abs_error <= pid->threshold_low) {
            beta = 1.0f;  // 完全积分
        } else if (abs_error >= pid->threshold_high) {
            beta = 0.0f;  // 不积分
        } else {
            // 线性过渡
            beta = (pid->threshold_high - abs_error) / 
                   (pid->threshold_high - pid->threshold_low);
        }
    }
    
    return beta;
}

/**
 * @brief 积分分离PID计算
 */
float PID_IntegralSep_Update(PID_IntegralSep_t *pid, float setpoint, float feedback) {
    // 计算误差
    float error = setpoint - feedback;
    
    // 比例项
    float p_term = pid->kp * error;
    
    // 计算积分系数
    float beta = calculate_integral_coefficient(pid, error);
    
    // 积分项（带积分分离）
    pid->integral += beta * pid->ki * error * pid->dt;
    
    // 微分项
    float d_term = pid->kd * (error - pid->prev_error) / pid->dt;
    
    // 计算输出
    float output = p_term + pid->integral + d_term;
    
    // 输出限幅
    if (output > pid->output_max) {
        output = pid->output_max;
    } else if (output < pid->output_min) {
        output = pid->output_min;
    }
    
    // 保存当前误差
    pid->prev_error = error;
    
    return output;
}

/**
 * @brief 获取当前积分系数（用于调试）
 */
float PID_IntegralSep_GetBeta(PID_IntegralSep_t *pid, float error) {
    return calculate_integral_coefficient(pid, error);
}

/**
 * @brief 重置PID控制器
 */
void PID_IntegralSep_Reset(PID_IntegralSep_t *pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
}

/**
 * @brief 使用示例 - 阶跃式积分分离
 */
void example_step_mode(void) {
    PID_IntegralSep_t pid;
    
    // 初始化：Kp=1.0, Ki=0.1, Kd=0.01, dt=0.01s
    // 积分分离阈值=10.0, 输出范围[-100, 100]
    PID_IntegralSep_Init_Step(&pid, 1.0f, 0.1f, 0.01f, 0.01f, 10.0f, -100.0f, 100.0f);
    
    float setpoint = 50.0f;
    float feedback = 0.0f;
    
    for (int i = 0; i < 1000; i++) {
        float output = PID_IntegralSep_Update(&pid, setpoint, feedback);
        
        // 查看当前积分系数
        float error = setpoint - feedback;
        float beta = PID_IntegralSep_GetBeta(&pid, error);
        // printf("Error: %.2f, Beta: %.2f, Output: %.2f\n", error, beta, output);
    }
}

/**
 * @brief 使用示例 - 渐变式积分分离
 */
void example_gradient_mode(void) {
    PID_IntegralSep_t pid;
    
    // 初始化：Kp=1.0, Ki=0.1, Kd=0.01, dt=0.01s
    // 完全积分阈值=5.0, 开始积分阈值=20.0, 输出范围[-100, 100]
    PID_IntegralSep_Init_Gradient(&pid, 1.0f, 0.1f, 0.01f, 0.01f, 
                                  5.0f, 20.0f, -100.0f, 100.0f);
    
    float setpoint = 50.0f;
    float feedback = 0.0f;
    
    for (int i = 0; i < 1000; i++) {
        float output = PID_IntegralSep_Update(&pid, setpoint, feedback);
        // 应用控制输出
    }
}
```

## 阈值选择指南 (Threshold Selection Guide)

### 阶跃式积分分离

- **小阈值**（量程的5%~10%）：
  - 积分作用启动晚
  - 超调小，但可能有稳态误差
  - 适用于要求稳定性高的场合

- **大阈值**（量程的15%~20%）：
  - 积分作用启动早
  - 消除稳态误差快，但可能超调
  - 适用于要求快速响应的场合

### 渐变式积分分离

- **窄过渡区**（$\varepsilon_1 - \varepsilon_0$ 小）：
  - 接近阶跃式特性
  - 切换明显

- **宽过渡区**（$\varepsilon_1 - \varepsilon_0$ 大）：
  - 平滑过渡
  - 减少抖动

## 参考文献 (References)

1. 刘金琨. (2011). 先进PID控制MATLAB仿真(第3版). 电子工业出版社.
2. 王伟, 张晶涛, 柴天佑. (2011). PID控制器参数整定方法分类与概述. 自动化学报, 37(4), 408-418.
3. 胡寿松. (2013). 自动控制原理(第六版). 科学出版社.
4. Li, Y., Ang, K. H., & Chong, G. C. (2006). PID control system analysis and design. IEEE Control Systems Magazine, 26(1), 32-41.
