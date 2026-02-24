# 位置式PID控制器 (Position PID Controller)

## 概述 (Overview)

位置式PID控制器是最经典的PID控制算法，输出值是控制量的绝对位置。它通过比例(P)、积分(I)、微分(D)三个环节的组合，实现对系统的精确控制。

## 数学原理 (Mathematical Principles)

### 连续时间形式

$$u(t) = K_p e(t) + K_i \int_0^t e(\tau) d\tau + K_d \frac{de(t)}{dt}$$

其中：
- $u(t)$ - 控制输出
- $e(t)$ - 误差信号，$e(t) = r(t) - y(t)$
- $K_p$ - 比例系数
- $K_i$ - 积分系数
- $K_d$ - 微分系数

### 离散时间形式

$$u(k) = K_p e(k) + K_i \sum_{j=0}^k e(j) \Delta t + K_d \frac{e(k) - e(k-1)}{\Delta t}$$

简化为：

$$u(k) = K_p e(k) + I_{sum}(k) + K_d [e(k) - e(k-1)]$$

其中 $I_{sum}(k) = I_{sum}(k-1) + K_i e(k) \Delta t$

## 算法步骤 (Algorithm Steps)

1. 计算误差：$e(k) = setpoint - feedback$
2. 计算比例项：$P = K_p \times e(k)$
3. 累加积分项：$I_{sum} = I_{sum} + K_i \times e(k) \times \Delta t$
4. 计算微分项：$D = K_d \times [e(k) - e(k-1)] / \Delta t$
5. 计算总输出：$u(k) = P + I_{sum} + D$
6. 输出限幅：$u(k) = \text{clamp}(u(k), u_{min}, u_{max})$
7. 保存当前误差：$e(k-1) = e(k)$

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 | 调节方法 |
|------|------|--------|----------|
| $K_p$ | 比例系数 | 0.1 ~ 10 | 增大可加快响应，但过大会振荡 |
| $K_i$ | 积分系数 | 0.01 ~ 1 | 消除稳态误差，过大会超调 |
| $K_d$ | 微分系数 | 0.001 ~ 0.1 | 抑制超调，过大对噪声敏感 |
| $\Delta t$ | 采样周期 | 1ms ~ 100ms | 根据系统动态特性选择 |
| $u_{max}$ | 输出上限 | 系统相关 | 根据执行器能力设定 |
| $u_{min}$ | 输出下限 | 系统相关 | 根据执行器能力设定 |

## 使用场景 (Use Cases)

- 温度控制系统
- 电机速度控制
- 位置伺服系统
- 液位控制
- 压力控制
- 需要消除稳态误差的场合

## 优缺点 (Pros and Cons)

**优点**：
- 原理简单，易于理解和实现
- 适用范围广，鲁棒性好
- 不需要精确的系统模型
- 三个参数独立调节，物理意义明确
- 能够消除稳态误差

**缺点**：
- 积分项累积可能导致积分饱和
- 微分项对噪声敏感
- 参数整定需要经验
- 对非线性系统效果有限
- 每次输出都是绝对值，执行器需要能接受位置指令

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float kp;           // 比例系数
    float ki;           // 积分系数
    float kd;           // 微分系数
    float dt;           // 采样周期
    float integral;     // 积分累积值
    float prev_error;   // 上次误差
    float output_min;   // 输出下限
    float output_max;   // 输出上限
} PID_Position_t;

/**
 * @brief 初始化位置式PID控制器
 */
void PID_Position_Init(PID_Position_t *pid, float kp, float ki, float kd, 
                       float dt, float out_min, float out_max) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->dt = dt;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output_min = out_min;
    pid->output_max = out_max;
}

/**
 * @brief 位置式PID计算
 * @param pid PID控制器结构体
 * @param setpoint 目标值
 * @param feedback 反馈值
 * @return 控制输出
 */
float PID_Position_Update(PID_Position_t *pid, float setpoint, float feedback) {
    // 计算误差
    float error = setpoint - feedback;
    
    // 比例项
    float p_term = pid->kp * error;
    
    // 积分项
    pid->integral += pid->ki * error * pid->dt;
    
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
 * @brief 重置PID控制器
 */
void PID_Position_Reset(PID_Position_t *pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    PID_Position_t pid;
    
    // 初始化：Kp=1.0, Ki=0.1, Kd=0.01, dt=0.01s, 输出范围[-100, 100]
    PID_Position_Init(&pid, 1.0f, 0.1f, 0.01f, 0.01f, -100.0f, 100.0f);
    
    float setpoint = 50.0f;  // 目标值
    float feedback = 0.0f;   // 当前反馈值
    
    // 控制循环
    for (int i = 0; i < 1000; i++) {
        // 获取反馈值（实际应用中从传感器读取）
        // feedback = read_sensor();
        
        // 计算控制输出
        float output = PID_Position_Update(&pid, setpoint, feedback);
        
        // 应用控制输出（实际应用中输出到执行器）
        // apply_control(output);
        
        // 延时一个采样周期
        // delay_ms(10);
    }
}
```

## 参数整定方法 (Tuning Methods)

### 1. Ziegler-Nichols方法
1. 设置 $K_i = 0$, $K_d = 0$
2. 逐渐增大 $K_p$ 直到系统持续振荡
3. 记录临界增益 $K_u$ 和振荡周期 $T_u$
4. 按表格设置参数：
   - $K_p = 0.6 K_u$
   - $K_i = 1.2 K_u / T_u$
   - $K_d = 0.075 K_u T_u$

### 2. 经验调节法
1. 先调 $K_p$：从小到大，直到响应快速但有轻微振荡
2. 再调 $K_i$：从小到大，消除稳态误差
3. 最后调 $K_d$：从小到大，减小超调和振荡

## 参考文献 (References)

1. Åström, K. J., & Hägglund, T. (2006). Advanced PID Control. ISA-The Instrumentation, Systems, and Automation Society.
2. Ziegler, J. G., & Nichols, N. B. (1942). Optimum settings for automatic controllers. Transactions of the ASME, 64(11).
3. 胡寿松. (2013). 自动控制原理(第六版). 科学出版社.
4. Franklin, G. F., Powell, J. D., & Emami-Naeini, A. (2015). Feedback Control of Dynamic Systems (7th ed.). Pearson.
