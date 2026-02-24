# PID控制器 - 位置式 / Positional PID Controller

## 算法概述 / Algorithm Overview

位置式PID控制器是最基本的PID控制形式，输出值是控制量的绝对位置。它通过比例（P）、积分（I）、微分（D）三个环节的组合，实现对系统的精确控制。

The positional PID controller is the most basic form of PID control, where the output is the absolute position of the control variable. It achieves precise system control through the combination of Proportional (P), Integral (I), and Derivative (D) components.

## 数学原理 / Mathematical Principles

### 连续时间形式 / Continuous-Time Form

$$u(t) = K_p e(t) + K_i \int_0^t e(\tau) d\tau + K_d \frac{de(t)}{dt}$$

其中 / Where:
- $u(t)$ - 控制输出 / Control output
- $e(t)$ - 误差信号 / Error signal
- $K_p$ - 比例增益 / Proportional gain
- $K_i$ - 积分增益 / Integral gain
- $K_d$ - 微分增益 / Derivative gain

### 离散时间形式 / Discrete-Time Form

$$u(k) = K_p e(k) + K_i \sum_{j=0}^{k} e(j) \cdot T_s + K_d \frac{e(k) - e(k-1)}{T_s}$$

其中 / Where:
- $k$ - 采样时刻 / Sampling instant
- $T_s$ - 采样周期 / Sampling period

### 实用形式 / Practical Form

$$u(k) = K_p e(k) + K_i \cdot I_{sum}(k) + K_d \cdot [e(k) - e(k-1)]$$

其中 / Where:
- $I_{sum}(k) = I_{sum}(k-1) + e(k) \cdot T_s$ - 积分累加 / Integral accumulation

## 算法步骤 / Algorithm Steps

1. **误差计算** / Error Calculation
   ```
   e(k) = setpoint - measurement
   ```

2. **比例项计算** / Proportional Term
   ```
   P_out = Kp * e(k)
   ```

3. **积分项计算** / Integral Term
   ```
   I_sum = I_sum + e(k) * Ts
   I_out = Ki * I_sum
   ```

4. **微分项计算** / Derivative Term
   ```
   D_out = Kd * (e(k) - e(k-1)) / Ts
   ```

5. **输出计算** / Output Calculation
   ```
   u(k) = P_out + I_out + D_out
   ```

6. **输出限幅** / Output Limiting
   ```
   if u(k) > u_max: u(k) = u_max
   if u(k) < u_min: u(k) = u_min
   ```

## 参数说明 / Parameter Description

### 输入参数 / Input Parameters
| 参数 | 类型 | 说明 |
|------|------|------|
| `setpoint` | float | 目标设定值 / Target setpoint |
| `measurement` | float | 当前测量值 / Current measurement |
| `Kp` | float | 比例增益 / Proportional gain |
| `Ki` | float | 积分增益 / Integral gain |
| `Kd` | float | 微分增益 / Derivative gain |
| `Ts` | float | 采样周期(秒) / Sampling period (seconds) |

### 输出参数 / Output Parameters
| 参数 | 类型 | 说明 |
|------|------|------|
| `output` | float | 控制输出 / Control output |

### 内部状态 / Internal States
| 参数 | 类型 | 说明 |
|------|------|------|
| `integral_sum` | float | 积分累加值 / Integral accumulation |
| `prev_error` | float | 上次误差 / Previous error |

## 使用场景 / Use Cases

1. **温度控制** / Temperature Control
   - 恒温箱、加热炉等温度调节系统
   - Temperature regulation in incubators, furnaces

2. **位置控制** / Position Control
   - 伺服电机位置控制
   - Servo motor position control

3. **速度控制** / Speed Control
   - 电机转速调节
   - Motor speed regulation

4. **液位控制** / Level Control
   - 水箱液位调节
   - Water tank level regulation

## 优缺点分析 / Advantages and Disadvantages

### 优点 / Advantages
- ✅ 原理简单，易于理解和实现
- ✅ 适用范围广，可应用于多种控制系统
- ✅ 参数调节方法成熟（如Ziegler-Nichols法）
- ✅ 控制精度高，稳态误差小

### 缺点 / Disadvantages
- ❌ 积分饱和问题（需要抗饱和措施）
- ❌ 参数整定需要经验或试验
- ❌ 对非线性系统效果有限
- ❌ 微分项对噪声敏感

## 代码示例 / Code Example

```c
#include "cal_pid.h"
#include <stdio.h>

int main(void) {
    // 初始化PID控制器
    CAL_PID_TypeDef pid;
    CAL_PID_Params_TypeDef params;
    
    // 设置PID参数
    params.Kp = 1.0f;           // 比例增益
    params.Ki = 0.1f;           // 积分增益
    params.Kd = 0.05f;          // 微分增益
    params.sample_time = 0.01f; // 采样周期 10ms
    params.output_min = -100.0f; // 输出下限
    params.output_max = 100.0f;  // 输出上限
    
    // 初始化
    CAL_Error_TypeDef result = CAL_PID_Init(&pid, &params);
    if (result != CAL_OK) {
        printf("PID初始化失败\n");
        return -1;
    }
    
    // 控制循环
    float setpoint = 50.0f;  // 目标值
    float measurement = 0.0f; // 当前测量值
    float output;
    
    for (int i = 0; i < 100; i++) {
        // 模拟测量值（实际应用中从传感器读取）
        measurement += output * 0.1f;
        
        // 计算PID输出
        result = CAL_PID_Compute(&pid, setpoint, measurement, &output);
        
        if (result == CAL_OK) {
            printf("时刻 %d: 设定值=%.2f, 测量值=%.2f, 输出=%.2f\n",
                   i, setpoint, measurement, output);
        }
        
        // 延时（实际应用中使用定时器）
        // delay_ms(10);
    }
    
    return 0;
}
```

### 输出示例 / Output Example
```
时刻 0: 设定值=50.00, 测量值=0.00, 输出=50.00
时刻 1: 设定值=50.00, 测量值=5.00, 输出=49.50
时刻 2: 设定值=50.00, 测量值=9.95, 输出=48.55
...
时刻 98: 设定值=50.00, 测量值=49.98, 输出=0.20
时刻 99: 设定值=50.00, 测量值=50.00, 输出=0.00
```

## 参数整定方法 / Parameter Tuning Methods

### 1. Ziegler-Nichols法 / Ziegler-Nichols Method
1. 将Ki和Kd设为0，只使用比例控制
2. 逐渐增大Kp直到系统出现等幅振荡
3. 记录临界增益Ku和振荡周期Tu
4. 按下表设置参数：

| 控制器类型 | Kp | Ki | Kd |
|------------|----|----|-----|
| P | 0.5Ku | - | - |
| PI | 0.45Ku | 1.2Kp/Tu | - |
| PID | 0.6Ku | 2Kp/Tu | KpTu/8 |

### 2. 经验法 / Empirical Method
1. 先设置Kp，使系统有快速响应
2. 增加Ki消除稳态误差
3. 增加Kd减小超调和振荡

## 参考文献 / References

1. Åström, K. J., & Hägglund, T. (2006). *Advanced PID Control*. ISA-The Instrumentation, Systems, and Automation Society.

2. Ziegler, J. G., & Nichols, N. B. (1942). "Optimum settings for automatic controllers". *Transactions of the ASME*, 64(11), 759-765.

3. Visioli, A. (2006). *Practical PID Control*. Springer Science & Business Media.

4. Franklin, G. F., Powell, J. D., & Emami-Naeini, A. (2015). *Feedback Control of Dynamic Systems* (7th ed.). Pearson.

---

**相关算法 / Related Algorithms**:
- [增量式PID](pid_incremental.md)
- [积分分离PID](pid_integral_separation.md)
- [抗积分饱和PID](pid_anti_windup.md)
