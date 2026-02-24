# 死区补偿 (Deadtime Compensation)

## 概述 (Overview)

死区时间是为防止桥臂直通而在上下桥臂开关信号之间插入的延迟时间。死区会导致输出电压误差，产生电流畸变和转矩脉动。死区补偿算法用于修正这些误差。

## 数学原理 (Mathematical Principles)

### 死区效应

死区导致的电压误差：

$$
\Delta V = \frac{T_{dead}}{T_{PWM}} \cdot V_{dc} \cdot \text{sign}(i)
$$

其中：
- $T_{dead}$：死区时间
- $T_{PWM}$：PWM周期
- $\text{sign}(i)$：电流方向

### 补偿策略

补偿电压：

$$
V_{comp} = V_{ref} + \Delta V
$$

## 代码示例 (Code Example)

```c
#include <math.h>

#define SIGN(x) ((x) > 0 ? 1.0f : ((x) < 0 ? -1.0f : 0.0f))

typedef struct {
    float Tdead;        // 死区时间 (s)
    float Tpwm;         // PWM周期 (s)
    float Vdc;          // 直流母线电压 (V)
    float I_threshold;  // 电流阈值 (A)
} DeadtimeComp_t;

/**
 * @brief 初始化死区补偿
 */
void DeadtimeComp_Init(DeadtimeComp_t *comp, float Tdead, float Tpwm, 
                       float Vdc, float I_threshold) {
    comp->Tdead = Tdead;
    comp->Tpwm = Tpwm;
    comp->Vdc = Vdc;
    comp->I_threshold = I_threshold;
}

/**
 * @brief 死区补偿
 */
void DeadtimeComp_Apply(DeadtimeComp_t *comp, float *Valpha, float *Vbeta,
                        float Ialpha, float Ibeta) {
    // 计算补偿电压幅值
    float Vcomp = (comp->Tdead / comp->Tpwm) * comp->Vdc;
    
    // 电流幅值
    float I_mag = sqrtf(Ialpha * Ialpha + Ibeta * Ibeta);
    
    if (I_mag > comp->I_threshold) {
        // 补偿方向与电流方向相同
        float Ialpha_norm = Ialpha / I_mag;
        float Ibeta_norm = Ibeta / I_mag;
        
        *Valpha += Vcomp * Ialpha_norm;
        *Vbeta += Vcomp * Ibeta_norm;
    }
}

/**
 * @brief 三相死区补偿
 */
void DeadtimeComp_ThreePhase(DeadtimeComp_t *comp, float *Va, float *Vb, float *Vc,
                             float Ia, float Ib, float Ic) {
    float Vcomp = (comp->Tdead / comp->Tpwm) * comp->Vdc;
    
    *Va += Vcomp * SIGN(Ia);
    *Vb += Vcomp * SIGN(Ib);
    *Vc += Vcomp * SIGN(Ic);
}
```

## 参考文献 (References)

1. Choi, J. W., & Sul, S. K. (1996). Inverter output voltage synthesis using novel dead time compensation. IEEE Transactions on Power Electronics, 11(2), 221-227.

