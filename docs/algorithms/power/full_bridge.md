# 全桥变换器控制 / Full Bridge Converter Control

## 概述 / Overview

全桥变换器是一种高功率DC-DC变换器拓扑，使用四个开关管和高频变压器实现电气隔离和电压变换，适用于中高功率应用。

The full bridge converter is a high-power DC-DC converter topology using four switches and a high-frequency transformer for electrical isolation and voltage conversion, suitable for medium to high power applications.

## 工作原理 / Operating Principle

### 基本拓扑 / Basic Topology

```
        Q1      Q3
Vin ----||------||----+
        |       |     |
        +-------+   [变压器]
        |       |     |
        ||------||----+
        Q2      Q4
```

### 调制方式 / Modulation Methods

1. **移相控制 (Phase-Shift Control)**：通过调整桥臂间相位差控制功率
2. **PWM控制**：通过调整占空比控制功率

### 电压关系 / Voltage Relationship

$$V_{out} = n \cdot D \cdot V_{in}$$

其中 $n$ 是变压器匝比，$D$ 是有效占空比。

## 算法实现 / Algorithm Implementation

### 数据结构 / Data Structure

```c
typedef enum {
    FB_MODE_PHASE_SHIFT,     // 移相控制
    FB_MODE_PWM              // PWM控制
} FullBridgeMode;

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
    float phase_shift;       // 移相角度 (0-180度)
    
    // 系统参数 / System Parameters
    float turns_ratio;       // 变压器匝比
    float dead_time;         // 死区时间 (s)
    FullBridgeMode mode;     // 控制模式
    
    // 配置 / Configuration
    float ts;                // 采样时间 (s)
    float phase_min;         // 最小移相角
    float phase_max;         // 最大移相角
} FullBridgeController;
```

### 初始化函数 / Initialization Function

```c
void fullbridge_init(FullBridgeController* ctrl,
                    float v_ref,
                    float turns_ratio,
                    float kp_v, float ki_v,
                    float kp_i, float ki_i,
                    float ts) {
    ctrl->v_ref = v_ref;
    ctrl->turns_ratio = turns_ratio;
    ctrl->kp_voltage = kp_v;
    ctrl->ki_voltage = ki_v;
    ctrl->kp_current = kp_i;
    ctrl->ki_current = ki_i;
    ctrl->ts = ts;
    
    ctrl->v_error_sum = 0.0f;
    ctrl->i_error_sum = 0.0f;
    ctrl->phase_shift = 0.0f;
    
    ctrl->mode = FB_MODE_PHASE_SHIFT;
    ctrl->dead_time = 500e-9f;  // 500ns死区
    ctrl->phase_min = 0.0f;
    ctrl->phase_max = 180.0f;
    ctrl->i_limit = 10.0f;
}
```

### 移相控制 / Phase-Shift Control

```c
float fullbridge_phase_shift_control(FullBridgeController* ctrl,
                                    float v_out,
                                    float i_primary) {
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
    if (i_ref < 0.0f) i_ref = 0.0f;
    
    // 内环：电流控制
    float i_error = i_ref - i_primary;
    ctrl->i_error_sum += i_error * ctrl->ts;
    
    // 抗积分饱和
    if (ctrl->i_error_sum > 180.0f) ctrl->i_error_sum = 180.0f;
    if (ctrl->i_error_sum < -180.0f) ctrl->i_error_sum = -180.0f;
    
    // 计算移相角
    float phase = ctrl->kp_current * i_error + 
                  ctrl->ki_current * ctrl->i_error_sum;
    
    // 限幅
    if (phase > ctrl->phase_max) phase = ctrl->phase_max;
    if (phase < ctrl->phase_min) phase = ctrl->phase_min;
    
    ctrl->phase_shift = phase;
    return phase;
}
```

### PWM信号生成 / PWM Signal Generation

```c
typedef struct {
    float duty_q1;  // Q1占空比
    float duty_q2;  // Q2占空比
    float duty_q3;  // Q3占空比
    float duty_q4;  // Q4占空比
} FullBridgePWM;

FullBridgePWM fullbridge_generate_pwm(FullBridgeController* ctrl,
                                      float switching_period) {
    FullBridgePWM pwm;
    
    // 移相角转换为时间延迟
    float phase_delay = (ctrl->phase_shift / 180.0f) * switching_period * 0.5f;
    
    // 死区时间
    float dt = ctrl->dead_time;
    
    // 桥臂A (Q1, Q2)
    pwm.duty_q1 = 0.5f - dt / switching_period;
    pwm.duty_q2 = 0.5f - dt / switching_period;
    
    // 桥臂B (Q3, Q4) - 相对于桥臂A移相
    pwm.duty_q3 = 0.5f - dt / switching_period;
    pwm.duty_q4 = 0.5f - dt / switching_period;
    
    return pwm;
}
```

### 软开关优化 / Soft Switching Optimization

```c
typedef struct {
    float zvs_threshold;     // ZVS阈值电流
    float phase_adjust;      // 相位调整量
} ZVSOptimizer;

void zvs_optimizer_init(ZVSOptimizer* zvs, float threshold) {
    zvs->zvs_threshold = threshold;
    zvs->phase_adjust = 0.0f;
}

float fullbridge_zvs_optimize(FullBridgeController* ctrl,
                              ZVSOptimizer* zvs,
                              float i_primary,
                              float v_out) {
    // 基本移相控制
    float phase = fullbridge_phase_shift_control(ctrl, v_out, i_primary);
    
    // ZVS优化：确保足够的电流用于软开关
    if (fabsf(i_primary) < zvs->zvs_threshold) {
        // 电流不足，增加移相角以增加电流
        zvs->phase_adjust += 0.5f * ctrl->ts;  // 缓慢增加
        if (zvs->phase_adjust > 10.0f) {
            zvs->phase_adjust = 10.0f;
        }
    } else {
        // 电流充足，减少调整
        zvs->phase_adjust *= 0.99f;
    }
    
    phase += zvs->phase_adjust;
    
    // 限幅
    if (phase > ctrl->phase_max) phase = ctrl->phase_max;
    if (phase < ctrl->phase_min) phase = ctrl->phase_min;
    
    ctrl->phase_shift = phase;
    return phase;
}
```

## 使用示例 / Usage Example

```c
#include "cal_full_bridge.h"

int main(void) {
    FullBridgeController fb_ctrl;
    ZVSOptimizer zvs;
    
    // 初始化：48V输出，1:2变压器
    fullbridge_init(&fb_ctrl,
                   48.0f,      // 参考电压
                   0.5f,       // 匝比 (1:2)
                   0.3f,       // Kp_voltage
                   30.0f,      // Ki_voltage
                   0.2f,       // Kp_current
                   20.0f,      // Ki_current
                   10e-6f);    // 10us采样周期
    
    zvs_optimizer_init(&zvs, 0.5f);  // 0.5A ZVS阈值
    
    float switching_period = 10e-6f;  // 100kHz开关频率
    
    while (1) {
        // 读取传感器
        float v_out = read_output_voltage();
        float i_pri = read_primary_current();
        
        // ZVS优化控制
        float phase = fullbridge_zvs_optimize(&fb_ctrl, &zvs,
                                             i_pri, v_out);
        
        // 生成PWM信号
        FullBridgePWM pwm = fullbridge_generate_pwm(&fb_ctrl,
                                                    switching_period);
        
        // 更新PWM输出
        set_pwm_q1(pwm.duty_q1);
        set_pwm_q2(pwm.duty_q2);
        set_pwm_q3(pwm.duty_q3);
        set_pwm_q4(pwm.duty_q4);
        
        delay_us(10);
    }
    
    return 0;
}
```

## 性能指标 / Performance Metrics

- **效率**：> 95%（ZVS工作时）
- **功率范围**：500W - 10kW
- **开关频率**：50kHz - 200kHz
- **稳态精度**：±1%

## 注意事项 / Notes

1. **死区时间**：必须设置足够的死区时间防止直通
2. **ZVS条件**：确保足够的谐振电流实现零电压开关
3. **变压器设计**：漏感对移相控制性能有重要影响
4. **同步整流**：次级可使用同步整流提高效率

## 参考文献 / References

1. Sabate, J. A., et al. (1990). *Design Considerations for High-Voltage High-Power Full-Bridge ZVS PWM Converter*
2. Jovanovic, M. M., & Lee, F. C. (1992). *Resonant Switching Techniques*

## 相关算法 / Related Algorithms

- [半桥变换器控制](half_bridge.md)
- [LLC谐振变换器控制](llc_resonant.md)
- [软启动算法](soft_start.md)
