# 增量式PID控制器 (Incremental PID Controller)

## 概述 (Overview)

增量式PID控制器输出的是控制量的增量，而非绝对位置。每次只输出相对于上次的变化量，适用于需要增量控制的场合，如步进电机、阀门开度调节等。

## 数学原理 (Mathematical Principles)

### 位置式PID公式

$$u(k) = K_p e(k) + K_i \sum_{j=0}^k e(j) + K_d [e(k) - e(k-1)]$$

### 增量式推导

增量式输出为：

$$\Delta u(k) = u(k) - u(k-1)$$

展开得到：

$$\Delta u(k) = K_p [e(k) - e(k-1)] + K_i e(k) + K_d [e(k) - 2e(k-1) + e(k-2)]$$

简化为三个系数形式：

$$\Delta u(k) = A \cdot e(k) + B \cdot e(k-1) + C \cdot e(k-2)$$

其中：
- $A = K_p + K_i + K_d$
- $B = -(K_p + 2K_d)$
- $C = K_d$

## 算法步骤 (Algorithm Steps)

1. 计算当前误差：$e(k) = setpoint - feedback$
2. 计算增量输出：
   $$\Delta u(k) = K_p [e(k) - e(k-1)] + K_i e(k) + K_d [e(k) - 2e(k-1) + e(k-2)]$$
3. 增量限幅：$\Delta u(k) = \text{clamp}(\Delta u(k), \Delta u_{min}, \Delta u_{max})$
4. 累加到总输出：$u(k) = u(k-1) + \Delta u(k)$
5. 总输出限幅：$u(k) = \text{clamp}(u(k), u_{min}, u_{max})$
6. 更新历史误差：$e(k-2) = e(k-1)$, $e(k-1) = e(k)$

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 | 调节方法 |
|------|------|--------|----------|
| $K_p$ | 比例系数 | 0.1 ~ 10 | 影响响应速度 |
| $K_i$ | 积分系数 | 0.01 ~ 1 | 消除稳态误差 |
| $K_d$ | 微分系数 | 0.001 ~ 0.1 | 抑制超调 |
| $\Delta u_{max}$ | 增量上限 | 系统相关 | 限制单次变化幅度 |
| $\Delta u_{min}$ | 增量下限 | 系统相关 | 限制单次变化幅度 |
| $u_{max}$ | 总输出上限 | 系统相关 | 执行器能力限制 |
| $u_{min}$ | 总输出下限 | 系统相关 | 执行器能力限制 |

## 使用场景 (Use Cases)

- 步进电机控制
- 阀门开度调节
- 增量式执行器
- 需要限制变化速率的场合
- 对积分饱和敏感的系统
- 需要手动/自动切换的控制系统

## 优缺点 (Pros and Cons)

**优点**：
- 输出增量，不会因积分项产生大的控制量突变
- 误动作影响小，仅影响一次控制
- 容易实现手动到自动的无扰切换
- 可以方便地限制控制量的变化速率
- 计算机故障时影响较小

**缺点**：
- 需要累加计算总输出
- 需要保存更多历史数据（两次误差）
- 累加过程可能产生累积误差
- 对采样周期变化更敏感

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float kp;              // 比例系数
    float ki;              // 积分系数
    float kd;              // 微分系数
    float error[3];        // 误差历史: [0]=e(k), [1]=e(k-1), [2]=e(k-2)
    float output;          // 当前总输出
    float delta_max;       // 增量上限
    float delta_min;       // 增量下限
    float output_max;      // 输出上限
    float output_min;      // 输出下限
} PID_Incremental_t;

/**
 * @brief 初始化增量式PID控制器
 */
void PID_Incremental_Init(PID_Incremental_t *pid, float kp, float ki, float kd,
                          float delta_min, float delta_max,
                          float out_min, float out_max) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->error[0] = 0.0f;
    pid->error[1] = 0.0f;
    pid->error[2] = 0.0f;
    pid->output = 0.0f;
    pid->delta_min = delta_min;
    pid->delta_max = delta_max;
    pid->output_min = out_min;
    pid->output_max = out_max;
}

/**
 * @brief 增量式PID计算
 * @param pid PID控制器结构体
 * @param setpoint 目标值
 * @param feedback 反馈值
 * @return 控制输出（绝对值）
 */
float PID_Incremental_Update(PID_Incremental_t *pid, float setpoint, float feedback) {
    // 计算当前误差
    pid->error[0] = setpoint - feedback;
    
    // 计算增量输出
    // Δu(k) = Kp[e(k)-e(k-1)] + Ki*e(k) + Kd[e(k)-2e(k-1)+e(k-2)]
    float delta_output = pid->kp * (pid->error[0] - pid->error[1])
                       + pid->ki * pid->error[0]
                       + pid->kd * (pid->error[0] - 2.0f * pid->error[1] + pid->error[2]);
    
    // 增量限幅
    if (delta_output > pid->delta_max) {
        delta_output = pid->delta_max;
    } else if (delta_output < pid->delta_min) {
        delta_output = pid->delta_min;
    }
    
    // 累加到总输出
    pid->output += delta_output;
    
    // 总输出限幅
    if (pid->output > pid->output_max) {
        pid->output = pid->output_max;
    } else if (pid->output < pid->output_min) {
        pid->output = pid->output_min;
    }
    
    // 更新误差历史
    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    
    return pid->output;
}

/**
 * @brief 获取最后一次的增量值
 */
float PID_Incremental_GetDelta(PID_Incremental_t *pid, float setpoint, float feedback) {
    float error = setpoint - feedback;
    
    float delta = pid->kp * (error - pid->error[1])
                + pid->ki * error
                + pid->kd * (error - 2.0f * pid->error[1] + pid->error[2]);
    
    // 增量限幅
    if (delta > pid->delta_max) {
        delta = pid->delta_max;
    } else if (delta < pid->delta_min) {
        delta = pid->delta_min;
    }
    
    return delta;
}

/**
 * @brief 重置PID控制器
 */
void PID_Incremental_Reset(PID_Incremental_t *pid) {
    pid->error[0] = 0.0f;
    pid->error[1] = 0.0f;
    pid->error[2] = 0.0f;
    pid->output = 0.0f;
}

/**
 * @brief 设置当前输出值（用于手动/自动切换）
 */
void PID_Incremental_SetOutput(PID_Incremental_t *pid, float output) {
    pid->output = output;
    if (pid->output > pid->output_max) {
        pid->output = pid->output_max;
    } else if (pid->output < pid->output_min) {
        pid->output = pid->output_min;
    }
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    PID_Incremental_t pid;
    
    // 初始化：Kp=1.0, Ki=0.1, Kd=0.01
    // 增量范围[-10, 10], 输出范围[-100, 100]
    PID_Incremental_Init(&pid, 1.0f, 0.1f, 0.01f, -10.0f, 10.0f, -100.0f, 100.0f);
    
    float setpoint = 50.0f;
    float feedback = 0.0f;
    
    // 控制循环
    for (int i = 0; i < 1000; i++) {
        // 计算控制输出
        float output = PID_Incremental_Update(&pid, setpoint, feedback);
        
        // 应用控制输出
        // apply_control(output);
        
        // 延时
        // delay_ms(10);
    }
}

/**
 * @brief 手动/自动切换示例
 */
void manual_auto_switch_example(void) {
    PID_Incremental_t pid;
    PID_Incremental_Init(&pid, 1.0f, 0.1f, 0.01f, -10.0f, 10.0f, -100.0f, 100.0f);
    
    bool auto_mode = false;
    float manual_output = 30.0f;
    float setpoint = 50.0f;
    float feedback = 25.0f;
    
    if (auto_mode) {
        // 自动模式
        float output = PID_Incremental_Update(&pid, setpoint, feedback);
    } else {
        // 手动模式：设置当前手动输出值，实现无扰切换
        PID_Incremental_SetOutput(&pid, manual_output);
    }
}
```

## 与位置式PID的比较 (Comparison with Position PID)

| 特性 | 位置式PID | 增量式PID |
|------|-----------|-----------|
| 输出形式 | 绝对位置 | 相对增量 |
| 历史数据 | 需要积分累加 | 需要3个误差值 |
| 积分饱和 | 容易发生 | 不易发生 |
| 误动作影响 | 影响持续 | 仅影响一次 |
| 手动/自动切换 | 需要特殊处理 | 容易实现无扰切换 |
| 适用执行器 | 位置型 | 增量型 |

## 参考文献 (References)

1. Åström, K. J., & Hägglund, T. (2006). Advanced PID Control. ISA.
2. 刘金琨. (2011). 先进PID控制MATLAB仿真(第3版). 电子工业出版社.
3. 王伟, 张晶涛, 柴天佑. (2011). PID控制器参数整定方法分类与概述. 自动化学报, 37(4), 408-418.
4. Ellis, G. (2012). Control System Design Guide (4th ed.). Butterworth-Heinemann.
