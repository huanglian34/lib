# Buck变换器控制 / Buck Converter Control

## 概述 / Overview

Buck变换器（降压变换器）是一种开关模式电源，用于将输入电压降低到所需的输出电压。控制算法确保输出电压稳定并具有良好的动态响应。

The Buck converter (step-down converter) is a switching power supply used to reduce input voltage to the desired output voltage. The control algorithm ensures stable output voltage with good dynamic response.

## 工作原理 / Operating Principle

### 基本拓扑 / Basic Topology

```
Vin ---[S]---+---[L]---+--- Vout
             |         |
            [D]       [C]--- Load
             |         |
            GND       GND
```

- S: 开关管 / Switch (MOSFET)
- D: 续流二极管 / Freewheeling Diode
- L: 电感 / Inductor
- C: 输出电容 / Output Capacitor

### 电压关系 / Voltage Relationship

输出电压与占空比的关系：

$$V_{out} = D \cdot V_{in}$$

其中 $D$ 是占空比（0 < D < 1）。

## 控制策略 / Control Strategies

### 1. 电压模式控制 / Voltage Mode Control

直接控制输出电压，使用单环反馈。

**控制方程**：

$$D(k) = D(k-1) + K_p \cdot e(k) + K_i \cdot \sum e(k)$$

其中：
- $e(k) = V_{ref} - V_{out}(k)$ 是电压误差
- $K_p, K_i$ 是PI控制器参数

### 2. 电流模式控制 / Current Mode Control

内环控制电感电流，外环控制输出电压，具有更好的动态响应。

**双环控制**：

外环（电压环）：
$$I_{ref}(k) = K_{pv} \cdot e_v(k) + K_{iv} \cdot \sum e_v(k)$$

内环（电流环）：
$$D(k) = K_{pi} \cdot (I_{ref}(k) - I_L(k))$$

## 算法实现 / Algorithm Implementation

### 数据结构 / Data Structure

```c
typedef struct {
    // 控制参数 / Control Parameters
    float kp_voltage;        // 电压环比例增益
    float ki_voltage;        // 电压环积分增益
    float kp_current;        // 电流环比例增益
    float ki_current;        // 电流环积分增益
    
    // 参考值 / Reference Values
    float v_ref;             // 参考电压 (V)
    float i_limit;           // 电流限制 (A)
    
    // 状态变量 / State Variables
    float v_error_sum;       // 电压误差积分
    float i_error_sum;       // 电流误差积分
    float duty_cycle;        // 当前占空比
    
    // 限制 / Limits
    float duty_min;          // 最小占空比
    float duty_max;          // 最大占空比
    
    // 采样周期 / Sampling Period
    float ts;                // 采样时间 (s)
} BuckController;
```

### 初始化函数 / Initialization Function

```c
void buck_controller_init(BuckController* ctrl,
                         float v_ref,
                         float kp_v, float ki_v,
                         float kp_i, float ki_i,
                         float ts) {
    ctrl->v_ref = v_ref;
    ctrl->kp_voltage = kp_v;
    ctrl->ki_voltage = ki_v;
    ctrl->kp_current = kp_i;
    ctrl->ki_current = ki_i;
    ctrl->ts = ts;
    
    ctrl->v_error_sum = 0.0f;
    ctrl->i_error_sum = 0.0f;
    ctrl->duty_cycle = 0.0f;
    
    ctrl->duty_min = 0.0f;
    ctrl->duty_max = 0.95f;  // 留5%裕量
    ctrl->i_limit = 5.0f;     // 默认电流限制
}
```

### 电压模式控制 / Voltage Mode Control

```c
float buck_voltage_mode_control(BuckController* ctrl,
                               float v_out) {
    // 计算电压误差
    float v_error = ctrl->v_ref - v_out;
    
    // PI控制器
    ctrl->v_error_sum += v_error * ctrl->ts;
    
    // 抗积分饱和
    if (ctrl->v_error_sum > 1.0f) ctrl->v_error_sum = 1.0f;
    if (ctrl->v_error_sum < -1.0f) ctrl->v_error_sum = -1.0f;
    
    // 计算占空比
    float duty = ctrl->kp_voltage * v_error + 
                 ctrl->ki_voltage * ctrl->v_error_sum;
    
    // 限幅
    if (duty > ctrl->duty_max) duty = ctrl->duty_max;
    if (duty < ctrl->duty_min) duty = ctrl->duty_min;
    
    ctrl->duty_cycle = duty;
    return duty;
}
```

### 电流模式控制 / Current Mode Control

```c
float buck_current_mode_control(BuckController* ctrl,
                               float v_out,
                               float i_inductor) {
    // 外环：电压控制
    float v_error = ctrl->v_ref - v_out;
    ctrl->v_error_sum += v_error * ctrl->ts;
    
    // 抗积分饱和
    if (ctrl->v_error_sum > ctrl->i_limit) 
        ctrl->v_error_sum = ctrl->i_limit;
    if (ctrl->v_error_sum < 0.0f) 
        ctrl->v_error_sum = 0.0f;
    
    // 电压环输出作为电流参考
    float i_ref = ctrl->kp_voltage * v_error + 
                  ctrl->ki_voltage * ctrl->v_error_sum;
    
    // 电流限制
    if (i_ref > ctrl->i_limit) i_ref = ctrl->i_limit;
    
    // 内环：电流控制
    float i_error = i_ref - i_inductor;
    ctrl->i_error_sum += i_error * ctrl->ts;
    
    // 计算占空比
    float duty = ctrl->kp_current * i_error + 
                 ctrl->ki_current * ctrl->i_error_sum;
    
    // 限幅
    if (duty > ctrl->duty_max) duty = ctrl->duty_max;
    if (duty < ctrl->duty_min) duty = ctrl->duty_min;
    
    ctrl->duty_cycle = duty;
    return duty;
}
```

## 参数整定 / Parameter Tuning

### 电压环参数 / Voltage Loop Parameters

根据输出电容和负载特性：

$$K_p = \frac{C}{T_s} \cdot \frac{\omega_c}{2\pi}$$

$$K_i = K_p \cdot \frac{\omega_c}{10}$$

其中 $\omega_c$ 是期望的闭环带宽。

### 电流环参数 / Current Loop Parameters

根据电感值：

$$K_p = \frac{L \cdot f_{sw}}{V_{in}}$$

其中 $f_{sw}$ 是开关频率。

## 使用示例 / Usage Example

```c
#include "cal_buck.h"

int main(void) {
    BuckController buck;
    
    // 初始化：12V输出，100kHz开关频率
    buck_controller_init(&buck,
                        12.0f,      // 参考电压
                        0.5f,       // Kp_voltage
                        50.0f,      // Ki_voltage
                        0.1f,       // Kp_current
                        10.0f,      // Ki_current
                        10e-6f);    // 10us采样周期
    
    // 设置电流限制
    buck.i_limit = 3.0f;  // 3A限流
    
    while (1) {
        // 读取传感器
        float v_out = read_output_voltage();
        float i_L = read_inductor_current();
        
        // 电流模式控制
        float duty = buck_current_mode_control(&buck, v_out, i_L);
        
        // 更新PWM
        set_pwm_duty(duty);
        
        delay_us(10);  // 10us控制周期
    }
    
    return 0;
}
```

## 性能指标 / Performance Metrics

- **稳态精度**：±1%
- **响应时间**：< 100us（电流模式）
- **纹波电压**：< 1%
- **效率**：> 90%（典型）

## 注意事项 / Notes

1. **斜坡补偿**：电流模式控制在占空比>50%时需要斜坡补偿防止次谐波振荡
2. **死区时间**：同步整流时需要设置死区时间防止直通
3. **软启动**：上电时应配合软启动算法避免浪涌电流
4. **过流保护**：应实现快速过流保护机制

## 参考文献 / References

1. Erickson, R. W., & Maksimovic, D. (2001). *Fundamentals of Power Electronics*
2. Kazimierczuk, M. K. (2008). *Pulse-width Modulated DC-DC Power Converters*

## 相关算法 / Related Algorithms

- [软启动算法](soft_start.md)
- [过流保护](overcurrent_protection.md)
- [Boost变换器控制](boost.md)
