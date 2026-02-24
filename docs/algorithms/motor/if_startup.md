# I/F启动 (I/F Startup)

## 概述 (Overview)

I/F启动是一种开环启动方法，通过给定电流幅值和频率斜坡来启动电机。I/F启动简单可靠，常用于无传感器控制的初始启动阶段。

## 数学原理 (Mathematical Principles)

### 频率斜坡

$$
f(t) = f_0 + \frac{f_{target} - f_0}{T_{ramp}} \cdot t
$$

### 电流给定

$$
i_q = I_{startup}
$$

$$
i_d = 0
$$

### 位置生成

$$
\theta(t) = \int_0^t 2\pi f(\tau) d\tau
$$

## 代码示例 (Code Example)

```c
#include <math.h>

typedef struct {
    float f_start;      // 起始频率 (Hz)
    float f_target;     // 目标频率 (Hz)
    float T_ramp;       // 斜坡时间 (s)
    float I_startup;    // 启动电流 (A)
    float dt;           // 采样周期 (s)
    float time;         // 当前时间 (s)
    float freq;         // 当前频率 (Hz)
    float theta;        // 当前位置 (rad)
    uint8_t is_complete;
} IFStartup_t;

/**
 * @brief I/F启动初始化
 */
void IFStartup_Init(IFStartup_t *ifs, float f_start, float f_target,
                    float T_ramp, float I_startup, float dt) {
    ifs->f_start = f_start;
    ifs->f_target = f_target;
    ifs->T_ramp = T_ramp;
    ifs->I_startup = I_startup;
    ifs->dt = dt;
    ifs->time = 0.0f;
    ifs->freq = f_start;
    ifs->theta = 0.0f;
    ifs->is_complete = 0;
}

/**
 * @brief I/F启动更新
 */
void IFStartup_Update(IFStartup_t *ifs, float *id_ref, float *iq_ref, float *theta) {
    if (ifs->is_complete) {
        *id_ref = 0.0f;
        *iq_ref = ifs->I_startup;
        *theta = ifs->theta;
        return;
    }
    
    // 更新时间
    ifs->time += ifs->dt;
    
    // 频率斜坡
    if (ifs->time < ifs->T_ramp) {
        ifs->freq = ifs->f_start + 
                    (ifs->f_target - ifs->f_start) * ifs->time / ifs->T_ramp;
    } else {
        ifs->freq = ifs->f_target;
        ifs->is_complete = 1;
    }
    
    // 位置积分
    ifs->theta += 2.0f * M_PI * ifs->freq * ifs->dt;
    
    // 归一化
    while (ifs->theta >= 2.0f * M_PI) ifs->theta -= 2.0f * M_PI;
    
    // 输出
    *id_ref = 0.0f;
    *iq_ref = ifs->I_startup;
    *theta = ifs->theta;
}

/**
 * @brief 检查启动是否完成
 */
uint8_t IFStartup_IsComplete(IFStartup_t *ifs) {
    return ifs->is_complete;
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    IFStartup_t ifs;
    
    // 初始化：起始5Hz，目标50Hz，斜坡2s，启动电流5A，采样100μs
    IFStartup_Init(&ifs, 5.0f, 50.0f, 2.0f, 5.0f, 100e-6f);
    
    float id_ref, iq_ref, theta;
    
    while (!IFStartup_IsComplete(&ifs)) {
        IFStartup_Update(&ifs, &id_ref, &iq_ref, &theta);
        // 使用id_ref, iq_ref, theta进行FOC控制
    }
}
```

## 参考文献 (References)

1. Holtz, J. (2002). Sensorless control of induction motor drives. Proceedings of the IEEE, 90(8), 1359-1394.

