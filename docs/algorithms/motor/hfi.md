# 高频注入法 (High Frequency Injection - HFI)

## 概述 (Overview)

高频注入法是一种零低速无传感器控制技术，通过注入高频信号并检测响应来估计转子位置。HFI利用电机的凸极效应，适用于内置式永磁同步电机（IPMSM）。

## 数学原理 (Mathematical Principles)

### 注入信号

旋转高频注入：

$$
u_h = U_h \cos(\omega_h t)
$$

脉振高频注入：

$$
u_{d,h} = U_h \cos(\omega_h t)
$$

### 响应信号

高频电流响应包含位置信息：

$$
i_h \propto \sin(2\theta_e)
$$

### 位置提取

通过解调和滤波提取位置误差，使用PLL跟踪。

## 代码示例 (Code Example)

```c
#include <math.h>

typedef struct {
    float Uh;           // 注入电压幅值
    float wh;           // 注入频率
    float dt;           // 采样周期
    float phase;        // 注入相位
    float theta_est;    // 估计位置
    float omega_est;    // 估计速度
} HFI_t;

/**
 * @brief HFI初始化
 */
void HFI_Init(HFI_t *hfi, float Uh, float fh, float dt) {
    hfi->Uh = Uh;
    hfi->wh = 2.0f * M_PI * fh;
    hfi->dt = dt;
    hfi->phase = 0.0f;
    hfi->theta_est = 0.0f;
    hfi->omega_est = 0.0f;
}

/**
 * @brief HFI更新
 */
void HFI_Update(HFI_t *hfi, float id_hf, float iq_hf) {
    // 更新注入相位
    hfi->phase += hfi->wh * hfi->dt;
    if (hfi->phase >= 2.0f * M_PI) hfi->phase -= 2.0f * M_PI;
    
    // 解调
    float cos_phase = cosf(hfi->phase);
    float sin_phase = sinf(hfi->phase);
    
    float signal = id_hf * cos_phase + iq_hf * sin_phase;
    
    // 提取位置误差（简化）
    float error = signal * sinf(2.0f * hfi->theta_est);
    
    // PLL跟踪
    float Kp = 100.0f;
    float Ki = 1000.0f;
    static float integral = 0.0f;
    
    hfi->omega_est = Kp * error + integral;
    integral += Ki * error * hfi->dt;
    
    hfi->theta_est += hfi->omega_est * hfi->dt;
    
    // 归一化
    while (hfi->theta_est >= 2.0f * M_PI) hfi->theta_est -= 2.0f * M_PI;
    while (hfi->theta_est < 0) hfi->theta_est += 2.0f * M_PI;
}

/**
 * @brief 生成注入信号
 */
void HFI_GenerateInjection(HFI_t *hfi, float *ud_inj, float *uq_inj) {
    *ud_inj = hfi->Uh * cosf(hfi->phase);
    *uq_inj = 0.0f;
}
```

## 参考文献 (References)

1. Holtz, J. (2006). Sensorless control of induction machines—with or without signal injection? IEEE Transactions on Industrial Electronics, 53(1), 7-30.

