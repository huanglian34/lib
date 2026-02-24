# 半桥变换器控制 / Half Bridge Converter Control

## 概述 / Overview

半桥变换器是全桥变换器的简化版本，使用两个开关管和两个电容分压，适用于中等功率隔离DC-DC变换应用。相比全桥，成本更低但功率处理能力较小。

The half bridge converter is a simplified version of the full bridge converter, using two switches and two capacitors for voltage division, suitable for medium power isolated DC-DC conversion applications. Compared to full bridge, it has lower cost but smaller power handling capability.

## 工作原理 / Operating Principle

### 基本拓扑 / Basic Topology

```
        C1
Vin ----||----+
              |
        Q1    |
        ||----+----[变压器]---- 整流 ---- Vout
        ||    |
        Q2    |
              |
        C2    |
        ||----+
        
       GND
```

### 电压关系 / Voltage Relationship

$$V_{out} = n \cdot D \cdot \frac{V_{in}}{2}$$

其中 $n$ 是变压器匝比，$D$ 是占空比。

## 算法实现 / Algorithm Implementation

### 数据结构 / Data Structure

```c
#include <stdint.h>
#include <math.h>

typedef struct {
    // 控制参数
    float kp_voltage;
    float ki_voltage;
    float kp_current;
    float ki_current;
    
    // 参考值
    float v_ref;
    float i_limit;
    
    // 状态变量
    float v_error_sum;
    float i_error_sum;
    float duty_cycle;
    
    // 系统参数
    float turns_ratio;
    float dead_time;
    float ts;
    
    // 限制
    float duty_min;
    float duty_max;
} HalfBridgeController;
```

### 初始化函数 / Initialization

```c
void halfbridge_init(HalfBridgeController* ctrl,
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
    ctrl->duty_cycle = 0.0f;
    
    ctrl->dead_time = 500e-9f;  // 500ns
    ctrl->duty_min = 0.0f;
    ctrl->duty_max = 0.95f;
    ctrl->i_limit = 10.0f;
}
```

### 控制算法 / Control Algorithm

```c
float halfbridge_control(HalfBridgeController* ctrl,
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
    
    // 电压环输出
    float i_ref = ctrl->kp_voltage * v_error + 
                  ctrl->ki_voltage * ctrl->v_error_sum;
    
    if (i_ref > ctrl->i_limit) i_ref = ctrl->i_limit;
    if (i_ref < 0.0f) i_ref = 0.0f;
    
    // 内环：电流控制
    float i_error = i_ref - i_primary;
    ctrl->i_error_sum += i_error * ctrl->ts;
    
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

## 使用示例 / Usage Example

```c
#include "cal_half_bridge.h"

int main(void) {
    HalfBridgeController hb_ctrl;
    
    // 初始化：24V输出，1:1变压器
    halfbridge_init(&hb_ctrl,
                   24.0f,      // 参考电压
                   1.0f,       // 匝比
                   0.3f,       // Kp_voltage
                   30.0f,      // Ki_voltage
                   0.2f,       // Kp_current
                   20.0f,      // Ki_current
                   10e-6f);    // 10us采样周期
    
    while (1) {
        float v_out = read_output_voltage();
        float i_pri = read_primary_current();
        
        float duty = halfbridge_control(&hb_ctrl, v_out, i_pri);
        
        set_pwm_q1(duty);
        set_pwm_q2(duty);  // 互补PWM
        
        delay_us(10);
    }
    
    return 0;
}
```

## 性能指标 / Performance Metrics

- **效率**：> 90%
- **功率范围**：100W - 1kW
- **开关频率**：50kHz - 150kHz

## 注意事项 / Notes

1. **电容均压**：C1和C2需要均压控制
2. **死区时间**：防止直通
3. **变压器设计**：考虑直流偏磁

## 相关算法 / Related Algorithms

- [全桥变换器控制](full_bridge.md)
- [软启动算法](soft_start.md)
