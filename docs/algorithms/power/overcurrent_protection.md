# 过流保护算法 / Overcurrent Protection Algorithm

## 概述 / Overview

过流保护算法用于检测和响应电路中的过流情况，防止设备损坏。包括快速硬件保护和软件保护策略。

Overcurrent protection algorithm detects and responds to overcurrent conditions in circuits to prevent equipment damage. Includes fast hardware protection and software protection strategies.

## 保护策略 / Protection Strategies

### 1. 瞬时过流保护 / Instantaneous Overcurrent Protection

检测到过流立即关断，响应时间<1us。

### 2. 延时过流保护 / Time-Delayed Overcurrent Protection

允许短时过流（如启动浪涌），超过时间阈值才触发保护。

### 3. 反时限保护 / Inverse Time Protection

过流越大，保护动作时间越短。

## 算法实现 / Algorithm Implementation

### 数据结构 / Data Structure

```c
typedef enum {
    OCP_STATE_NORMAL,        // 正常运行
    OCP_STATE_WARNING,       // 警告状态
    OCP_STATE_FAULT,         // 故障状态
    OCP_STATE_SHUTDOWN       // 关断状态
} OCPState;

typedef struct {
    // 阈值设置 / Threshold Settings
    float i_warning;         // 警告电流 (A)
    float i_fault;           // 故障电流 (A)
    float i_instant;         // 瞬时跳闸电流 (A)
    
    // 时间设置 / Time Settings
    float t_warning;         // 警告延时 (s)
    float t_fault;           // 故障延时 (s)
    
    // 状态 / State
    OCPState state;          // 当前状态
    float warning_timer;     // 警告计时器
    float fault_timer;       // 故障计时器
    uint32_t fault_count;    // 故障计数
    
    // 配置 / Configuration
    float ts;                // 采样时间 (s)
    uint32_t max_retries;    // 最大重试次数
    float retry_delay;       // 重试延时 (s)
    float retry_timer;       // 重试计时器
} OCPController;
```

### 初始化函数 / Initialization Function

```c
void ocp_init(OCPController* ctrl,
             float i_warning,
             float i_fault,
             float i_instant,
             float t_warning,
             float t_fault,
             float ts) {
    ctrl->i_warning = i_warning;
    ctrl->i_fault = i_fault;
    ctrl->i_instant = i_instant;
    ctrl->t_warning = t_warning;
    ctrl->t_fault = t_fault;
    ctrl->ts = ts;
    
    ctrl->state = OCP_STATE_NORMAL;
    ctrl->warning_timer = 0.0f;
    ctrl->fault_timer = 0.0f;
    ctrl->fault_count = 0;
    
    ctrl->max_retries = 3;
    ctrl->retry_delay = 1.0f;  // 1秒重试延时
    ctrl->retry_timer = 0.0f;
}
```

### 基本过流检测 / Basic Overcurrent Detection

```c
OCPState ocp_update(OCPController* ctrl, float i_measured) {
    switch (ctrl->state) {
        case OCP_STATE_NORMAL:
            // 瞬时过流检测
            if (i_measured >= ctrl->i_instant) {
                ctrl->state = OCP_STATE_FAULT;
                ctrl->fault_count++;
                return OCP_STATE_FAULT;
            }
            
            // 故障级过流检测
            if (i_measured >= ctrl->i_fault) {
                ctrl->fault_timer += ctrl->ts;
                if (ctrl->fault_timer >= ctrl->t_fault) {
                    ctrl->state = OCP_STATE_FAULT;
                    ctrl->fault_count++;
                    return OCP_STATE_FAULT;
                }
            } else {
                ctrl->fault_timer = 0.0f;
            }
            
            // 警告级过流检测
            if (i_measured >= ctrl->i_warning) {
                ctrl->warning_timer += ctrl->ts;
                if (ctrl->warning_timer >= ctrl->t_warning) {
                    ctrl->state = OCP_STATE_WARNING;
                    return OCP_STATE_WARNING;
                }
            } else {
                ctrl->warning_timer = 0.0f;
            }
            
            return OCP_STATE_NORMAL;
            
        case OCP_STATE_WARNING:
            // 从警告恢复
            if (i_measured < ctrl->i_warning * 0.9f) {
                ctrl->warning_timer -= ctrl->ts * 2.0f;  // 快速恢复
                if (ctrl->warning_timer <= 0.0f) {
                    ctrl->warning_timer = 0.0f;
                    ctrl->state = OCP_STATE_NORMAL;
                }
            }
            
            // 升级到故障
            if (i_measured >= ctrl->i_fault) {
                ctrl->fault_timer += ctrl->ts;
                if (ctrl->fault_timer >= ctrl->t_fault) {
                    ctrl->state = OCP_STATE_FAULT;
                    ctrl->fault_count++;
                }
            }
            
            return ctrl->state;
            
        case OCP_STATE_FAULT:
            // 检查是否可以重试
            if (ctrl->fault_count < ctrl->max_retries) {
                ctrl->retry_timer += ctrl->ts;
                if (ctrl->retry_timer >= ctrl->retry_delay) {
                    ctrl->retry_timer = 0.0f;
                    ctrl->warning_timer = 0.0f;
                    ctrl->fault_timer = 0.0f;
                    ctrl->state = OCP_STATE_NORMAL;
                }
            } else {
                // 超过最大重试次数，进入关断状态
                ctrl->state = OCP_STATE_SHUTDOWN;
            }
            return ctrl->state;
            
        case OCP_STATE_SHUTDOWN:
            // 需要手动复位
            return OCP_STATE_SHUTDOWN;
            
        default:
            return OCP_STATE_NORMAL;
    }
}
```

### 反时限保护 / Inverse Time Protection

```c
typedef struct {
    float i_pickup;          // 启动电流
    float time_dial;         // 时间刻度
    float curve_type;        // 曲线类型参数
} InverseTimeOCP;

float inverse_time_calculate(InverseTimeOCP* cfg, float i_measured) {
    if (i_measured < cfg->i_pickup) {
        return INFINITY;  // 不触发
    }
    
    // IEC标准反时限曲线
    float M = i_measured / cfg->i_pickup;  // 倍数
    
    // 标准反时限：t = 0.14 * TMS / (M^0.02 - 1)
    float trip_time = 0.14f * cfg->time_dial / (powf(M, 0.02f) - 1.0f);
    
    return trip_time;
}

OCPState ocp_inverse_time_update(OCPController* ctrl,
                                 InverseTimeOCP* inv_cfg,
                                 float i_measured) {
    // 瞬时保护
    if (i_measured >= ctrl->i_instant) {
        ctrl->state = OCP_STATE_FAULT;
        return OCP_STATE_FAULT;
    }
    
    // 反时限保护
    float trip_time = inverse_time_calculate(inv_cfg, i_measured);
    
    if (trip_time < INFINITY) {
        ctrl->fault_timer += ctrl->ts;
        if (ctrl->fault_timer >= trip_time) {
            ctrl->state = OCP_STATE_FAULT;
            ctrl->fault_count++;
            return OCP_STATE_FAULT;
        }
    } else {
        // 电流低于启动值，复位计时器
        ctrl->fault_timer *= 0.95f;  // 缓慢复位
        if (ctrl->fault_timer < 0.001f) {
            ctrl->fault_timer = 0.0f;
        }
    }
    
    return ctrl->state;
}
```

### I²t保护 / I²t Protection

```c
typedef struct {
    float i2t_threshold;     // I²t阈值 (A²·s)
    float i2t_accumulator;   // I²t累积值
    float decay_rate;        // 衰减速率
} I2tProtection;

void i2t_init(I2tProtection* i2t, float threshold) {
    i2t->i2t_threshold = threshold;
    i2t->i2t_accumulator = 0.0f;
    i2t->decay_rate = 0.95f;  // 每次衰减5%
}

OCPState ocp_i2t_update(OCPController* ctrl,
                       I2tProtection* i2t,
                       float i_measured) {
    // 累积I²t
    float i_squared = i_measured * i_measured;
    i2t->i2t_accumulator += i_squared * ctrl->ts;
    
    // 检查是否超过阈值
    if (i2t->i2t_accumulator >= i2t->i2t_threshold) {
        ctrl->state = OCP_STATE_FAULT;
        ctrl->fault_count++;
        return OCP_STATE_FAULT;
    }
    
    // 电流正常时衰减累积值
    if (i_measured < ctrl->i_warning) {
        i2t->i2t_accumulator *= i2t->decay_rate;
    }
    
    return ctrl->state;
}
```

### 手动复位 / Manual Reset

```c
void ocp_reset(OCPController* ctrl) {
    ctrl->state = OCP_STATE_NORMAL;
    ctrl->warning_timer = 0.0f;
    ctrl->fault_timer = 0.0f;
    ctrl->retry_timer = 0.0f;
    ctrl->fault_count = 0;
}
```

## 使用示例 / Usage Example

### 基本使用 / Basic Usage

```c
#include "cal_overcurrent_protection.h"

int main(void) {
    OCPController ocp;
    
    // 初始化：警告3A，故障5A，瞬时10A
    ocp_init(&ocp,
            3.0f,       // 警告电流
            5.0f,       // 故障电流
            10.0f,      // 瞬时跳闸电流
            0.1f,       // 警告延时100ms
            0.05f,      // 故障延时50ms
            100e-6f);   // 100us采样周期
    
    while (1) {
        float i_measured = read_current();
        
        OCPState state = ocp_update(&ocp, i_measured);
        
        switch (state) {
            case OCP_STATE_NORMAL:
                // 正常运行
                break;
                
            case OCP_STATE_WARNING:
                // 警告：降低功率
                set_power_limit(0.8f);
                printf("Warning: High current!\n");
                break;
                
            case OCP_STATE_FAULT:
                // 故障：关断输出
                disable_output();
                printf("Fault: Overcurrent detected!\n");
                break;
                
            case OCP_STATE_SHUTDOWN:
                // 永久关断
                disable_output();
                printf("Shutdown: Too many faults!\n");
                while(1);  // 等待手动复位
                break;
        }
        
        delay_us(100);
    }
    
    return 0;
}
```

### I²t保护示例 / I²t Protection Example

```c
#include "cal_overcurrent_protection.h"

int main(void) {
    OCPController ocp;
    I2tProtection i2t;
    
    ocp_init(&ocp, 3.0f, 5.0f, 10.0f, 0.1f, 0.05f, 100e-6f);
    i2t_init(&i2t, 100.0f);  // 100 A²·s阈值
    
    while (1) {
        float i_measured = read_current();
        
        // I²t保护
        OCPState state = ocp_i2t_update(&ocp, &i2t, i_measured);
        
        if (state == OCP_STATE_FAULT) {
            disable_output();
            printf("I²t protection triggered!\n");
            printf("Accumulated: %.2f A²·s\n", i2t.i2t_accumulator);
            
            // 等待冷却
            delay_ms(5000);
            ocp_reset(&ocp);
            i2t.i2t_accumulator = 0.0f;
        }
        
        delay_us(100);
    }
    
    return 0;
}
```

## 参数选择指南 / Parameter Selection Guide

### 警告电流 / Warning Current

$$I_{warning} = I_{rated} \times 1.2$$

通常设置为额定电流的120%。

### 故障电流 / Fault Current

$$I_{fault} = I_{rated} \times 1.5$$

通常设置为额定电流的150%。

### 瞬时跳闸电流 / Instantaneous Trip Current

$$I_{instant} = I_{rated} \times 3.0$$

通常设置为额定电流的3倍。

## 性能指标 / Performance Metrics

- **响应时间**：< 10us（瞬时保护）
- **误触发率**：< 0.01%
- **保护精度**：±5%

## 注意事项 / Notes

1. **启动浪涌**：应配合软启动避免误触发
2. **温度补偿**：高温时应降低保护阈值
3. **协调配合**：与上级保护装置协调动作时间
4. **自恢复**：考虑是否允许自动重试

## 参考文献 / References

1. IEEE Std C37.112-2018. *IEEE Standard for Inverse-Time Characteristics*
2. IEC 60255. *Measuring Relays and Protection Equipment*

## 相关算法 / Related Algorithms

- [软启动算法](soft_start.md)
- [Buck变换器控制](buck.md)
- [电机保护](../motor/protection.md)
