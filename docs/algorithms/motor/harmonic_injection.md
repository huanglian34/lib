# 谐波注入 (Harmonic Injection)

## 概述 (Overview)

谐波注入技术通过在参考电压中注入特定次谐波（通常是三次谐波）来提高直流电压利用率或改善电流波形质量。

## 数学原理 (Mathematical Principles)

### 三次谐波注入

$$
v_a' = v_a + k \sin(3\omega t)
$$

$$
v_b' = v_b + k \sin(3\omega t)
$$

$$
v_c' = v_c + k \sin(3\omega t)
$$

由于三次谐波是零序分量，不会出现在线电压中。

### 最优注入幅值

$$
k = \frac{1}{6} V_m
$$

可使直流电压利用率提高约15%。

## 代码示例 (Code Example)

```c
#include <math.h>

typedef struct {
    float k_harmonic;   // 谐波注入系数
    float phase;        // 基波相位
    float dt;           // 采样周期
    float freq;         // 基波频率
} HarmonicInjection_t;

/**
 * @brief 谐波注入初始化
 */
void HarmonicInjection_Init(HarmonicInjection_t *hi, float freq, float dt) {
    hi->k_harmonic = 1.0f / 6.0f;
    hi->phase = 0.0f;
    hi->dt = dt;
    hi->freq = freq;
}

/**
 * @brief 三次谐波注入
 */
void HarmonicInjection_Apply(HarmonicInjection_t *hi, float *va, float *vb, float *vc) {
    // 更新相位
    hi->phase += 2.0f * M_PI * hi->freq * hi->dt;
    if (hi->phase >= 2.0f * M_PI) hi->phase -= 2.0f * M_PI;
    
    // 计算三次谐波
    float v3rd = hi->k_harmonic * sinf(3.0f * hi->phase);
    
    // 注入到三相
    *va += v3rd;
    *vb += v3rd;
    *vc += v3rd;
}

/**
 * @brief 自适应谐波注入
 */
void HarmonicInjection_Adaptive(float *va, float *vb, float *vc) {
    // 找出最大和最小值
    float vmax = *va;
    float vmin = *va;
    
    if (*vb > vmax) vmax = *vb;
    if (*vc > vmax) vmax = *vc;
    if (*vb < vmin) vmin = *vb;
    if (*vc < vmin) vmin = *vc;
    
    // 注入量使中点对齐
    float v_offset = -(vmax + vmin) / 2.0f;
    
    *va += v_offset;
    *vb += v_offset;
    *vc += v_offset;
}
```

## 参考文献 (References)

1. Holtz, J., Lotzkat, W., & Khambadkone, A. M. (1993). On continuous control of PWM inverters in the overmodulation range. IEEE Transactions on Power Electronics, 8(4), 546-553.

