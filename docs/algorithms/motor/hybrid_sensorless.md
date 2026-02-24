# 混合无感控制 (Hybrid Sensorless Control)

## 概述 (Overview)

混合无感控制结合了多种位置估计方法，在不同速度区间使用不同的算法，实现全速度范围的无传感器控制。典型方案是低速使用HFI，高速使用SMO或MRAS。

## 数学原理 (Mathematical Principles)

### 切换策略

$$
\theta_{est} = 
\begin{cases}
\theta_{HFI}, & |\omega| < \omega_{low} \\
w(\omega) \cdot \theta_{HFI} + (1-w(\omega)) \cdot \theta_{SMO}, & \omega_{low} \leq |\omega| \leq \omega_{high} \\
\theta_{SMO}, & |\omega| > \omega_{high}
\end{cases}
$$

权重函数：

$$
w(\omega) = \frac{\omega_{high} - |\omega|}{\omega_{high} - \omega_{low}}
$$

## 代码示例 (Code Example)

```c
#include <math.h>

typedef enum {
    HYBRID_MODE_HFI = 0,
    HYBRID_MODE_TRANSITION,
    HYBRID_MODE_SMO
} HybridMode_t;

typedef struct {
    float omega_low;
    float omega_high;
    float theta_hfi;
    float theta_smo;
    float omega_est;
    float theta_est;
    HybridMode_t mode;
} HybridSensorless_t;

/**
 * @brief 混合无感控制初始化
 */
void HybridSensorless_Init(HybridSensorless_t *hs, float omega_low, float omega_high) {
    hs->omega_low = omega_low;
    hs->omega_high = omega_high;
    hs->theta_hfi = 0.0f;
    hs->theta_smo = 0.0f;
    hs->omega_est = 0.0f;
    hs->theta_est = 0.0f;
    hs->mode = HYBRID_MODE_HFI;
}

/**
 * @brief 混合无感控制更新
 */
void HybridSensorless_Update(HybridSensorless_t *hs, float theta_hfi, 
                             float theta_smo, float omega_est) {
    hs->theta_hfi = theta_hfi;
    hs->theta_smo = theta_smo;
    hs->omega_est = omega_est;
    
    float omega_abs = fabsf(omega_est);
    
    if (omega_abs < hs->omega_low) {
        // 低速：使用HFI
        hs->mode = HYBRID_MODE_HFI;
        hs->theta_est = theta_hfi;
    } else if (omega_abs > hs->omega_high) {
        // 高速：使用SMO
        hs->mode = HYBRID_MODE_SMO;
        hs->theta_est = theta_smo;
    } else {
        // 过渡区：加权融合
        hs->mode = HYBRID_MODE_TRANSITION;
        float weight = (hs->omega_high - omega_abs) / 
                      (hs->omega_high - hs->omega_low);
        hs->theta_est = weight * theta_hfi + (1.0f - weight) * theta_smo;
    }
}

/**
 * @brief 获取估计位置
 */
float HybridSensorless_GetTheta(HybridSensorless_t *hs) {
    return hs->theta_est;
}

/**
 * @brief 获取当前模式
 */
HybridMode_t HybridSensorless_GetMode(HybridSensorless_t *hs) {
    return hs->mode;
}
```

## 参考文献 (References)

1. Kim, H., Harke, M. C., & Lorenz, R. D. (2011). Sensorless control of interior permanent-magnet machine drives with zero-phase lag position estimation. IEEE Transactions on Industry Applications, 39(6), 1726-1733.

