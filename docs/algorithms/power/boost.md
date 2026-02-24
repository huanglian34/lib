# Boost变换器控制 / Boost Converter Control

## 概述 / Overview

Boost变换器（升压变换器）是一种开关模式电源，用于将输入电压升高到所需的输出电压。由于其非最小相位特性，控制设计比Buck变换器更具挑战性。

The Boost converter (step-up converter) is a switching power supply used to increase input voltage to the desired output voltage. Due to its non-minimum phase characteristics, control design is more challenging than Buck converters.

## 工作原理 / Operating Principle

### 基本拓扑 / Basic Topology

```
Vin ---[L]---+---[D]---+--- Vout
             |         |
            [S]       [C]--- Load
             |         |
            GND       GND
```

### 电压关系 / Voltage Relationship

$$V_{out} = \frac{V_{in}}{1 - D}$$

其中 $D$ 是占空比（0 < D < 1）。

**注意**：当 $D \to 1$ 时，输出电压理论上趋于无穷大，因此需要严格的占空比限制。

## 控制策略 / Control Strategies

### 1. 平均电流模式控制 / Average Current Mode Control

通过控制电感平均电流来间接控制输出电压，具有良好的稳定性。

**控制方程**：

外环（电压环）：
$$I_{ref}(k) = K_{pv} \cdot e_v(k) + K_{iv} \cdot \sum e_v(k)$$

内环（电流环）：
$$D(k) = K_{pi} \cdot (I_{ref}(k) - I_L(k)) + K_{ii} \cdot \sum(I_{ref}(k) - I_L(k))$$

### 2. 输出电压直接控制 / Direct Output Voltage Control

直接控制输出电压，但需要仔细设计补偿网络以应对右半平面零点。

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
    float duty_max;          // 最大占空比（通常<0.8）
    
    // 系统参数 / System Parameters
    float v_in;              // 输入电压 (V)
    float ts;                // 采样时间 (s)
} BoostController;
```

### 初始化函数 / Initialization Function

```c
void boost_controller_init(BoostController* ctrl,
                          float v_ref,
                          float v_in,
                          float kp_v, float ki_v,
                          float kp_i, float ki_i,
                          float ts) {
    ctrl->v_ref = v_ref;
    ctrl->v_in = v_in;
    ctrl->kp_voltage = kp_v;
    ctrl->ki_voltage = ki_v;
    ctrl->kp_current = kp_i;
    ctrl->ki_current = ki_i;
    ctrl->ts = ts;
    
    ctrl->v_error_sum = 0.0f;
    ctrl->i_error_sum = 0.0f;
    ctrl->duty_cycle = 0.0f;
    
    ctrl->duty_min = 0.0f;
    ctrl->duty_max = 0.75f;  // 限制在75%以下保证安全
    ctrl->i_limit = 5.0f;
}
```

### 平均电流模式控制 / Average Current Mode Control

```c
float boost_current_mode_control(BoostController* ctrl,
                                float v_out,
                                float i_inductor) {
    // 外环：电压控制
    float v_error = ctrl->v_ref - v_out;
    ctrl->v_error_sum += v_error * ctrl->ts;
    
    // 抗积分饱和
    float i_max = ctrl->i_limit;
    if (ctrl->v_error_sum > i_max) ctrl->v_error_sum = i_max;
    if (ctrl->v_error_sum < 0.0f) ctrl->v_error_sum = 0.0f;
    
    // 电压环输出作为电流参考
    float i_ref = ctrl->kp_voltage * v_error + 
                  ctrl->ki_voltage * ctrl->v_error_sum;
    
    // 电流限制
    if (i_ref > ctrl->i_limit) i_ref = ctrl->i_limit;
    if (i_ref < 0.0f) i_ref = 0.0f;
    
    // 内环：电流控制
    float i_error = i_ref - i_inductor;
    ctrl->i_error_sum += i_error * ctrl->ts;
    
    // 抗积分饱和
    if (ctrl->i_error_sum > 1.0f) ctrl->i_error_sum = 1.0f;
    if (ctrl->i_error_sum < -1.0f) ctrl->i_error_sum = -1.0f;
    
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

### 前馈补偿 / Feedforward Compensation

添加输入电压前馈可以改善负载响应：

```c
float boost_control_with_feedforward(BoostController* ctrl,
                                    float v_out,
                                    float i_inductor,
                                    float v_in) {
    // 基本电流模式控制
    float duty = boost_current_mode_control(ctrl, v_out, i_inductor);
    
    // 前馈补偿
    // D_ff = 1 - V_in / V_ref
    float duty_ff = 1.0f - v_in / ctrl->v_ref;
    
    // 限制前馈项
    if (duty_ff > ctrl->duty_max) duty_ff = ctrl->duty_max;
    if (duty_ff < 0.0f) duty_ff = 0.0f;
    
    // 混合控制（70%反馈 + 30%前馈）
    float duty_final = 0.7f * duty + 0.3f * duty_ff;
    
    // 最终限幅
    if (duty_final > ctrl->duty_max) duty_final = ctrl->duty_max;
    if (duty_final < ctrl->duty_min) duty_final = ctrl->duty_min;
    
    ctrl->duty_cycle = duty_final;
    return duty_final;
}
```

### 软启动集成 / Soft Start Integration

```c
float boost_control_with_soft_start(BoostController* ctrl,
                                   float v_out,
                                   float i_inductor,
                                   float* v_ref_ramp,
                                   float v_ref_final,
                                   float ramp_rate) {
    // 软启动：逐渐增加参考电压
    if (*v_ref_ramp < v_ref_final) {
        *v_ref_ramp += ramp_rate * ctrl->ts;
        if (*v_ref_ramp > v_ref_final) {
            *v_ref_ramp = v_ref_final;
        }
    }
    
    // 使用渐变的参考电压
    ctrl->v_ref = *v_ref_ramp;
    
    // 执行控制
    return boost_current_mode_control(ctrl, v_out, i_inductor);
}
```

## 参数整定 / Parameter Tuning

### 电流环设计 / Current Loop Design

电流环应设计为快速响应：

$$K_p = \frac{L \cdot f_{sw}}{V_{in}}$$

$$K_i = K_p \cdot 2\pi f_c$$

其中 $f_c$ 是电流环截止频率（通常为开关频率的1/10）。

### 电压环设计 / Voltage Loop Design

电压环应比电流环慢5-10倍：

$$K_p = \frac{C}{T_s} \cdot \frac{1}{f_{v}}$$

其中 $f_v$ 是电压环截止频率。

## 使用示例 / Usage Example

```c
#include "cal_boost.h"

int main(void) {
    BoostController boost;
    float v_ref_ramp = 0.0f;
    
    // 初始化：24V输出，12V输入
    boost_controller_init(&boost,
                         24.0f,      // 参考电压
                         12.0f,      // 输入电压
                         0.3f,       // Kp_voltage
                         30.0f,      // Ki_voltage
                         0.2f,       // Kp_current
                         20.0f,      // Ki_current
                         10e-6f);    // 10us采样周期
    
    // 设置电流限制
    boost.i_limit = 4.0f;  // 4A限流
    
    while (1) {
        // 读取传感器
        float v_out = read_output_voltage();
        float i_L = read_inductor_current();
        float v_in = read_input_voltage();
        
        // 带软启动和前馈的控制
        float duty = boost_control_with_soft_start(&boost,
                                                   v_out,
                                                   i_L,
                                                   &v_ref_ramp,
                                                   24.0f,
                                                   1000.0f);  // 1000V/s斜率
        
        // 更新PWM
        set_pwm_duty(duty);
        
        delay_us(10);
    }
    
    return 0;
}
```

## 性能指标 / Performance Metrics

- **稳态精度**：±2%
- **响应时间**：< 500us
- **纹波电压**：< 2%
- **效率**：> 85%（典型）

## 注意事项 / Notes

1. **右半平面零点**：Boost变换器存在右半平面零点，限制了控制带宽
2. **占空比限制**：必须严格限制最大占空比（建议<80%）防止失控
3. **启动冲击**：必须使用软启动避免启动时的电流冲击
4. **输入电流连续**：Boost变换器输入电流连续，适合电池供电应用

## 参考文献 / References

1. Erickson, R. W., & Maksimovic, D. (2001). *Fundamentals of Power Electronics*
2. Kazimierczuk, M. K. (2008). *Pulse-width Modulated DC-DC Power Converters*

## 相关算法 / Related Algorithms

- [Buck变换器控制](buck.md)
- [Buck-Boost变换器控制](buck_boost.md)
- [软启动算法](soft_start.md)
