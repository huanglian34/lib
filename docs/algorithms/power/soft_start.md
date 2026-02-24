# 软启动算法 / Soft Start Algorithm

## 概述 / Overview

软启动算法用于电源系统上电时逐渐增加输出电压或电流，避免启动瞬间的浪涌电流和电压过冲，保护电路和负载。

Soft start algorithm gradually increases output voltage or current during power-up to avoid inrush current and voltage overshoot, protecting circuits and loads.

## 工作原理 / Operating Principle

软启动通过以下方式实现：
1. **电压斜坡**：参考电压从0逐渐增加到目标值
2. **电流限制**：限制启动电流在安全范围内
3. **占空比限制**：逐渐增加PWM占空比

## 算法实现 / Algorithm Implementation

### 数据结构 / Data Structure

```c
typedef enum {
    SOFT_START_IDLE,         // 空闲状态
    SOFT_START_RAMPING,      // 斜坡上升中
    SOFT_START_COMPLETE      // 完成
} SoftStartState;

typedef struct {
    // 参数 / Parameters
    float v_target;          // 目标电压 (V)
    float ramp_rate;         // 斜坡速率 (V/s)
    float i_limit_startup;   // 启动电流限制 (A)
    float i_limit_normal;    // 正常电流限制 (A)
    
    // 状态 / State
    SoftStartState state;    // 当前状态
    float v_current;         // 当前参考电压 (V)
    float time_elapsed;      // 已用时间 (s)
    
    // 配置 / Configuration
    float ts;                // 采样时间 (s)
    float delay_time;        // 启动延时 (s)
} SoftStartController;
```

### 初始化函数 / Initialization Function

```c
void soft_start_init(SoftStartController* ctrl,
                    float v_target,
                    float ramp_rate,
                    float i_limit_startup,
                    float ts) {
    ctrl->v_target = v_target;
    ctrl->ramp_rate = ramp_rate;
    ctrl->i_limit_startup = i_limit_startup;
    ctrl->i_limit_normal = i_limit_startup * 1.5f;  // 正常运行时放宽限制
    ctrl->ts = ts;
    ctrl->delay_time = 0.001f;  // 1ms延时
    
    ctrl->state = SOFT_START_IDLE;
    ctrl->v_current = 0.0f;
    ctrl->time_elapsed = 0.0f;
}
```

### 启动函数 / Start Function

```c
void soft_start_begin(SoftStartController* ctrl) {
    ctrl->state = SOFT_START_RAMPING;
    ctrl->v_current = 0.0f;
    ctrl->time_elapsed = 0.0f;
}
```

### 更新函数 / Update Function

```c
float soft_start_update(SoftStartController* ctrl) {
    switch (ctrl->state) {
        case SOFT_START_IDLE:
            return 0.0f;
            
        case SOFT_START_RAMPING:
            // 延时阶段
            if (ctrl->time_elapsed < ctrl->delay_time) {
                ctrl->time_elapsed += ctrl->ts;
                return 0.0f;
            }
            
            // 斜坡上升
            ctrl->v_current += ctrl->ramp_rate * ctrl->ts;
            
            // 检查是否达到目标
            if (ctrl->v_current >= ctrl->v_target) {
                ctrl->v_current = ctrl->v_target;
                ctrl->state = SOFT_START_COMPLETE;
            }
            
            ctrl->time_elapsed += ctrl->ts;
            return ctrl->v_current;
            
        case SOFT_START_COMPLETE:
            return ctrl->v_target;
            
        default:
            return 0.0f;
    }
}
```

### 获取电流限制 / Get Current Limit

```c
float soft_start_get_current_limit(SoftStartController* ctrl) {
    if (ctrl->state == SOFT_START_COMPLETE) {
        return ctrl->i_limit_normal;
    } else {
        return ctrl->i_limit_startup;
    }
}
```

### 重置函数 / Reset Function

```c
void soft_start_reset(SoftStartController* ctrl) {
    ctrl->state = SOFT_START_IDLE;
    ctrl->v_current = 0.0f;
    ctrl->time_elapsed = 0.0f;
}
```

### 高级软启动：自适应斜率 / Advanced: Adaptive Ramp Rate

```c
typedef struct {
    SoftStartController base;
    float v_out_measured;    // 实测输出电压
    float error_threshold;   // 误差阈值
    float ramp_rate_min;     // 最小斜率
    float ramp_rate_max;     // 最大斜率
} AdaptiveSoftStart;

void adaptive_soft_start_init(AdaptiveSoftStart* ctrl,
                              float v_target,
                              float ramp_rate_init,
                              float i_limit,
                              float ts) {
    soft_start_init(&ctrl->base, v_target, ramp_rate_init, i_limit, ts);
    ctrl->v_out_measured = 0.0f;
    ctrl->error_threshold = 0.5f;  // 0.5V误差阈值
    ctrl->ramp_rate_min = ramp_rate_init * 0.5f;
    ctrl->ramp_rate_max = ramp_rate_init * 2.0f;
}

float adaptive_soft_start_update(AdaptiveSoftStart* ctrl,
                                 float v_out_measured) {
    ctrl->v_out_measured = v_out_measured;
    
    if (ctrl->base.state == SOFT_START_RAMPING) {
        // 计算跟踪误差
        float error = ctrl->base.v_current - v_out_measured;
        
        // 自适应调整斜率
        if (error > ctrl->error_threshold) {
            // 输出跟不上，减慢斜率
            ctrl->base.ramp_rate *= 0.95f;
            if (ctrl->base.ramp_rate < ctrl->ramp_rate_min) {
                ctrl->base.ramp_rate = ctrl->ramp_rate_min;
            }
        } else if (error < -ctrl->error_threshold) {
            // 输出超前，可以加快斜率
            ctrl->base.ramp_rate *= 1.05f;
            if (ctrl->base.ramp_rate > ctrl->ramp_rate_max) {
                ctrl->base.ramp_rate = ctrl->ramp_rate_max;
            }
        }
    }
    
    return soft_start_update(&ctrl->base);
}
```

## 使用示例 / Usage Example

### 基本使用 / Basic Usage

```c
#include "cal_soft_start.h"

int main(void) {
    SoftStartController soft_start;
    
    // 初始化：目标12V，斜率1000V/s，启动限流2A
    soft_start_init(&soft_start,
                   12.0f,      // 目标电压
                   1000.0f,    // 斜坡速率
                   2.0f,       // 启动电流限制
                   100e-6f);   // 100us采样周期
    
    // 开始软启动
    soft_start_begin(&soft_start);
    
    while (soft_start.state != SOFT_START_COMPLETE) {
        // 获取当前参考电压
        float v_ref = soft_start_update(&soft_start);
        
        // 获取当前电流限制
        float i_limit = soft_start_get_current_limit(&soft_start);
        
        // 应用到控制器
        set_voltage_reference(v_ref);
        set_current_limit(i_limit);
        
        delay_us(100);
    }
    
    printf("Soft start complete!\n");
    
    return 0;
}
```

### 与电源控制器集成 / Integration with Power Controller

```c
#include "cal_soft_start.h"
#include "cal_buck.h"

int main(void) {
    BuckController buck;
    SoftStartController soft_start;
    
    // 初始化Buck控制器
    buck_controller_init(&buck, 12.0f, 0.5f, 50.0f, 
                        0.1f, 10.0f, 10e-6f);
    
    // 初始化软启动
    soft_start_init(&soft_start, 12.0f, 800.0f, 2.0f, 10e-6f);
    soft_start_begin(&soft_start);
    
    while (1) {
        // 读取传感器
        float v_out = read_output_voltage();
        float i_L = read_inductor_current();
        
        // 软启动更新
        if (soft_start.state != SOFT_START_COMPLETE) {
            float v_ref = soft_start_update(&soft_start);
            buck.v_ref = v_ref;  // 更新参考电压
            buck.i_limit = soft_start_get_current_limit(&soft_start);
        }
        
        // Buck控制
        float duty = buck_current_mode_control(&buck, v_out, i_L);
        set_pwm_duty(duty);
        
        delay_us(10);
    }
    
    return 0;
}
```

### 自适应软启动 / Adaptive Soft Start

```c
#include "cal_soft_start.h"

int main(void) {
    AdaptiveSoftStart adaptive_ss;
    
    // 初始化自适应软启动
    adaptive_soft_start_init(&adaptive_ss,
                            24.0f,      // 目标电压
                            1200.0f,    // 初始斜率
                            3.0f,       // 启动限流
                            100e-6f);   // 采样周期
    
    soft_start_begin(&adaptive_ss.base);
    
    while (adaptive_ss.base.state != SOFT_START_COMPLETE) {
        float v_out = read_output_voltage();
        
        // 自适应更新
        float v_ref = adaptive_soft_start_update(&adaptive_ss, v_out);
        
        set_voltage_reference(v_ref);
        
        delay_us(100);
    }
    
    return 0;
}
```

## 参数选择指南 / Parameter Selection Guide

### 斜坡速率 / Ramp Rate

$$\text{Ramp Rate} = \frac{V_{target}}{T_{startup}}$$

典型启动时间：
- 快速启动：10-50ms
- 标准启动：50-200ms
- 慢速启动：200-1000ms

### 启动电流限制 / Startup Current Limit

$$I_{limit,startup} = \frac{P_{out,max}}{V_{out}} \times 0.5$$

通常设置为正常工作电流的50%-70%。

## 性能指标 / Performance Metrics

- **启动时间**：可配置（10ms-1s）
- **电流冲击**：< 正常电流的2倍
- **电压过冲**：< 5%

## 注意事项 / Notes

1. **负载突变**：软启动期间应避免大负载突变
2. **保护协调**：软启动应与过流保护协调工作
3. **重启动**：故障后重启应重新执行软启动
4. **温度影响**：低温时可能需要更慢的启动速率

## 参考文献 / References

1. Texas Instruments. (2018). *Soft-Start Circuit Design*
2. Analog Devices. (2019). *Power Supply Soft-Start Techniques*

## 相关算法 / Related Algorithms

- [Buck变换器控制](buck.md)
- [Boost变换器控制](boost.md)
- [过流保护](overcurrent_protection.md)
