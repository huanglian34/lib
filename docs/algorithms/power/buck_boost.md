# Buck-Boost变换器控制 / Buck-Boost Converter Control

## 概述 / Overview

Buck-Boost变换器可以实现升压或降压功能，输出电压可以高于或低于输入电压。输出电压极性与输入相反（反相Buck-Boost）或相同（非反相Buck-Boost）。

The Buck-Boost converter can perform both step-up and step-down functions, with output voltage higher or lower than input voltage. Output polarity can be inverted (inverting Buck-Boost) or non-inverted (non-inverting Buck-Boost).

## 工作原理 / Operating Principle

### 反相Buck-Boost拓扑 / Inverting Buck-Boost Topology

```
Vin ---[L]---+
             |
            [S]
             |
            GND
             
         +---[D]---+--- -Vout
         |         |
        GND       [C]--- Load
                   |
                  GND
```

### 电压关系 / Voltage Relationship

$$V_{out} = -\frac{D}{1-D} \cdot V_{in}$$

其中 $D$ 是占空比。

### 非反相Buck-Boost / Non-Inverting Buck-Boost

使用四开关拓扑可实现同极性输出：
- $D < 0.5$：Buck模式（降压）
- $D > 0.5$：Boost模式（升压）

## 控制策略 / Control Strategies

### 1. 统一控制策略 / Unified Control Strategy

使用单一控制器处理Buck和Boost两种模式。

### 2. 模式切换控制 / Mode Switching Control

根据输入输出电压关系切换Buck或Boost模式。

## 算法实现 / Algorithm Implementation

### 数据结构 / Data Structure

```c
typedef enum {
    BUCKBOOST_MODE_BUCK,     // Buck模式（降压）
    BUCKBOOST_MODE_BOOST,    // Boost模式（升压）
    BUCKBOOST_MODE_AUTO      // 自动模式切换
} BuckBoostMode;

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
    
    // 模式控制 / Mode Control
    BuckBoostMode mode;      // 工作模式
    float mode_threshold;    // 模式切换阈值
    
    // 限制 / Limits
    float duty_min;          // 最小占空比
    float duty_max;          // 最大占空比
    
    // 系统参数 / System Parameters
    float v_in;              // 输入电压 (V)
    float ts;                // 采样时间 (s)
} BuckBoostController;
```

### 初始化函数 / Initialization Function

```c
void buckboost_controller_init(BuckBoostController* ctrl,
                              float v_ref,
                              float v_in,
                              BuckBoostMode mode,
                              float kp_v, float ki_v,
                              float kp_i, float ki_i,
                              float ts) {
    ctrl->v_ref = v_ref;
    ctrl->v_in = v_in;
    ctrl->mode = mode;
    ctrl->kp_voltage = kp_v;
    ctrl->ki_voltage = ki_v;
    ctrl->kp_current = kp_i;
    ctrl->ki_current = ki_i;
    ctrl->ts = ts;
    
    ctrl->v_error_sum = 0.0f;
    ctrl->i_error_sum = 0.0f;
    ctrl->duty_cycle = 0.5f;  // 中间值启动
    
    ctrl->duty_min = 0.05f;
    ctrl->duty_max = 0.95f;
    ctrl->i_limit = 5.0f;
    ctrl->mode_threshold = 0.5f;  // 50%占空比切换
}
```

### 模式判断 / Mode Detection

```c
BuckBoostMode buckboost_detect_mode(BuckBoostController* ctrl,
                                   float v_in,
                                   float v_out) {
    if (ctrl->mode == BUCKBOOST_MODE_AUTO) {
        // 自动模式：根据输入输出电压关系判断
        if (v_out < v_in * 0.9f) {
            return BUCKBOOST_MODE_BUCK;
        } else if (v_out > v_in * 1.1f) {
            return BUCKBOOST_MODE_BOOST;
        } else {
            // 过渡区域：根据当前占空比判断
            return (ctrl->duty_cycle < ctrl->mode_threshold) ? 
                   BUCKBOOST_MODE_BUCK : BUCKBOOST_MODE_BOOST;
        }
    }
    return ctrl->mode;
}
```

### 统一控制算法 / Unified Control Algorithm

```c
float buckboost_unified_control(BuckBoostController* ctrl,
                               float v_out,
                               float i_inductor,
                               float v_in) {
    // 更新输入电压
    ctrl->v_in = v_in;
    
    // 检测工作模式
    BuckBoostMode current_mode = buckboost_detect_mode(ctrl, v_in, v_out);
    
    // 外环：电压控制
    float v_error = ctrl->v_ref - v_out;
    ctrl->v_error_sum += v_error * ctrl->ts;
    
    // 抗积分饱和
    float i_max = ctrl->i_limit;
    if (ctrl->v_error_sum > i_max) ctrl->v_error_sum = i_max;
    if (ctrl->v_error_sum < -i_max) ctrl->v_error_sum = -i_max;
    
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
    
    // 根据模式调整占空比范围
    if (current_mode == BUCKBOOST_MODE_BUCK) {
        // Buck模式：限制在0-50%
        if (duty > 0.5f) duty = 0.5f;
    } else if (current_mode == BUCKBOOST_MODE_BOOST) {
        // Boost模式：限制在50%-95%
        if (duty < 0.5f) duty = 0.5f;
        if (duty > 0.95f) duty = 0.95f;
    }
    
    // 最终限幅
    if (duty > ctrl->duty_max) duty = ctrl->duty_max;
    if (duty < ctrl->duty_min) duty = ctrl->duty_min;
    
    ctrl->duty_cycle = duty;
    return duty;
}
```

### 四开关控制 / Four-Switch Control

```c
typedef struct {
    float duty_s1;  // 开关S1占空比
    float duty_s2;  // 开关S2占空比
} FourSwitchDuty;

FourSwitchDuty buckboost_four_switch_control(BuckBoostController* ctrl,
                                            float v_out,
                                            float i_inductor,
                                            float v_in) {
    FourSwitchDuty result;
    
    // 获取统一占空比
    float duty = buckboost_unified_control(ctrl, v_out, i_inductor, v_in);
    
    if (duty < 0.5f) {
        // Buck模式：S1工作，S2常开
        result.duty_s1 = duty * 2.0f;  // 映射到0-100%
        result.duty_s2 = 1.0f;
    } else {
        // Boost模式：S1常开，S2工作
        result.duty_s1 = 1.0f;
        result.duty_s2 = (duty - 0.5f) * 2.0f;  // 映射到0-100%
    }
    
    return result;
}
```

### 平滑模式切换 / Smooth Mode Transition

```c
float buckboost_smooth_transition(BuckBoostController* ctrl,
                                  float v_out,
                                  float i_inductor,
                                  float v_in) {
    static BuckBoostMode last_mode = BUCKBOOST_MODE_BUCK;
    static float transition_counter = 0.0f;
    const float TRANSITION_TIME = 0.01f;  // 10ms过渡时间
    
    // 检测模式
    BuckBoostMode new_mode = buckboost_detect_mode(ctrl, v_in, v_out);
    
    // 模式切换检测
    if (new_mode != last_mode) {
        transition_counter += ctrl->ts;
        
        if (transition_counter >= TRANSITION_TIME) {
            // 完成过渡
            last_mode = new_mode;
            transition_counter = 0.0f;
        } else {
            // 过渡期间：保持在50%附近
            ctrl->duty_cycle = 0.5f;
            return 0.5f;
        }
    } else {
        transition_counter = 0.0f;
    }
    
    // 正常控制
    return buckboost_unified_control(ctrl, v_out, i_inductor, v_in);
}
```

## 使用示例 / Usage Example

```c
#include "cal_buck_boost.h"

int main(void) {
    BuckBoostController bb_ctrl;
    
    // 初始化：12V输出，自动模式
    buckboost_controller_init(&bb_ctrl,
                             12.0f,              // 参考电压
                             12.0f,              // 初始输入电压
                             BUCKBOOST_MODE_AUTO, // 自动模式
                             0.4f,               // Kp_voltage
                             40.0f,              // Ki_voltage
                             0.15f,              // Kp_current
                             15.0f,              // Ki_current
                             10e-6f);            // 10us采样周期
    
    bb_ctrl.i_limit = 3.0f;  // 3A限流
    
    while (1) {
        // 读取传感器
        float v_in = read_input_voltage();
        float v_out = read_output_voltage();
        float i_L = read_inductor_current();
        
        // 平滑模式切换控制
        float duty = buckboost_smooth_transition(&bb_ctrl,
                                                v_out,
                                                i_L,
                                                v_in);
        
        // 更新PWM
        set_pwm_duty(duty);
        
        delay_us(10);
    }
    
    return 0;
}
```

## 性能指标 / Performance Metrics

- **稳态精度**：±2%
- **响应时间**：< 1ms
- **纹波电压**：< 3%
- **效率**：> 80%（典型）

## 注意事项 / Notes

1. **模式切换**：在Buck和Boost模式切换时需要平滑过渡
2. **占空比限制**：避免极端占空比（接近0%或100%）
3. **死区时间**：四开关拓扑需要设置死区时间
4. **输入范围**：适合宽输入电压范围应用

## 参考文献 / References

1. Erickson, R. W., & Maksimovic, D. (2001). *Fundamentals of Power Electronics*
2. Kazimierczuk, M. K. (2008). *Pulse-width Modulated DC-DC Power Converters*

## 相关算法 / Related Algorithms

- [Buck变换器控制](buck.md)
- [Boost变换器控制](boost.md)
- [软启动算法](soft_start.md)
