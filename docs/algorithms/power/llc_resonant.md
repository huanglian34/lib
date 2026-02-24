# LLC谐振变换器控制 / LLC Resonant Converter Control

## 概述 / Overview

LLC谐振变换器通过调节开关频率实现软开关和高效率，广泛应用于服务器电源、通信电源等高效率场合。

LLC resonant converter achieves soft switching and high efficiency by regulating switching frequency, widely used in server power supplies, communication power supplies and other high-efficiency applications.

## 工作原理 / Operating Principle

### 基本拓扑 / Basic Topology

```
        Q1      Q3
Vin ----||------||----+
        |       |     |
        +-------+   [Lr]---[Lm]---[变压器]
        |       |     |            |
        ||------||----+          整流
        Q2      Q4               |
                                Vout
```

### 增益特性 / Gain Characteristics

$$M = \frac{V_{out}}{V_{in}} = f(f_s, Q, k)$$

其中：
- $f_s$ 是开关频率
- $Q$ 是品质因数
- $k$ 是电感比

## 算法实现 / Algorithm Implementation

### 数据结构 / Data Structure

```c
typedef struct {
    // 控制参数
    float kp;
    float ki;
    
    // 参考值
    float v_ref;
    
    // 状态变量
    float error_sum;
    float frequency;
    
    // 谐振参数
    float f_resonant;
    float f_min;
    float f_max;
    
    float ts;
} LLCController;
```

### 频率控制 / Frequency Control

```c
void llc_init(LLCController* ctrl,
             float v_ref,
             float f_resonant,
             float kp, float ki,
             float ts) {
    ctrl->v_ref = v_ref;
    ctrl->f_resonant = f_resonant;
    ctrl->kp = kp;
    ctrl->ki = ki;
    ctrl->ts = ts;
    
    ctrl->error_sum = 0.0f;
    ctrl->frequency = f_resonant;
    
    ctrl->f_min = f_resonant * 0.5f;
    ctrl->f_max = f_resonant * 1.5f;
}

float llc_control(LLCController* ctrl, float v_out) {
    // 电压误差
    float error = ctrl->v_ref - v_out;
    ctrl->error_sum += error * ctrl->ts;
    
    // PI控制器
    float freq_adjust = ctrl->kp * error + ctrl->ki * ctrl->error_sum;
    
    // 更新频率
    ctrl->frequency = ctrl->f_resonant - freq_adjust;
    
    // 限幅
    if (ctrl->frequency > ctrl->f_max) ctrl->frequency = ctrl->f_max;
    if (ctrl->frequency < ctrl->f_min) ctrl->frequency = ctrl->f_min;
    
    return ctrl->frequency;
}
```

## 使用示例 / Usage Example

```c
#include "cal_llc_resonant.h"

int main(void) {
    LLCController llc;
    
    llc_init(&llc,
            48.0f,      // 48V输出
            100000.0f,  // 100kHz谐振频率
            1000.0f,    // Kp
            50000.0f,   // Ki
            10e-6f);    // 10us采样
    
    while (1) {
        float v_out = read_output_voltage();
        float freq = llc_control(&llc, v_out);
        
        set_switching_frequency(freq);
        
        delay_us(10);
    }
    
    return 0;
}
```

## 性能指标 / Performance Metrics

- **效率**：> 96%
- **ZVS范围**：宽负载范围
- **EMI**：低

## 相关算法 / Related Algorithms

- [全桥变换器控制](full_bridge.md)
- [软启动算法](soft_start.md)
