# PLL观测器 (Phase-Locked Loop Observer)

## 概述 (Overview)

锁相环（PLL）观测器是一种基于反馈控制的位置和速度估计方法。PLL通过跟踪反电动势的相位来估计转子位置，具有良好的动态性能和抗干扰能力。

## 数学原理 (Mathematical Principles)

### 基本原理

PLL通过最小化估计位置与实际位置之间的相位误差来工作：

$$
\varepsilon = e_\alpha \cos\hat{\theta} + e_\beta \sin\hat{\theta}
$$

其中：
- $e_\alpha, e_\beta$：反电动势（来自SMO或其他观测器）
- $\hat{\theta}$：估计位置

### PI控制器

$$
\hat{\omega} = K_p \varepsilon + K_i \int \varepsilon \, dt
$$

### 位置积分

$$
\hat{\theta} = \int \hat{\omega} \, dt
$$

### 参数整定

使用二阶系统设计：

$$
K_p = 2\zeta\omega_n
$$

$$
K_i = \omega_n^2
$$

其中：
- $\omega_n$：自然频率
- $\zeta$：阻尼比（通常取0.707）

## 算法步骤 (Algorithm Steps)

1. 获取反电动势 $e_\alpha, e_\beta$
2. 计算相位误差 $\varepsilon$
3. PI控制器计算速度 $\hat{\omega}$
4. 积分得到位置 $\hat{\theta}$
5. 输出估计位置和速度

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $K_p$ | 比例增益 | 100 ~ 500 |
| $K_i$ | 积分增益 | 1000 ~ 10000 |
| $\omega_n$ | 自然频率 | 50 ~ 200 Hz |
| $\zeta$ | 阻尼比 | 0.707 |

## 代码示例 (Code Example)

```c
#include <math.h>

typedef struct {
    float Kp;
    float Ki;
    float dt;
    float integral;
    float theta;
    float omega;
    float theta_offset;  // 位置偏移补偿
} PLL_t;

/**
 * @brief 初始化PLL
 */
void PLL_Init(PLL_t *pll, float bandwidth_hz, float damping, float dt) {
    float wn = 2.0f * M_PI * bandwidth_hz;
    pll->Kp = 2.0f * damping * wn;
    pll->Ki = wn * wn;
    pll->dt = dt;
    pll->integral = 0.0f;
    pll->theta = 0.0f;
    pll->omega = 0.0f;
    pll->theta_offset = 0.0f;
}

/**
 * @brief PLL更新
 */
void PLL_Update(PLL_t *pll, float e_alpha, float e_beta) {
    // 归一化反电动势
    float e_mag = sqrtf(e_alpha * e_alpha + e_beta * e_beta);
    if (e_mag < 0.001f) return;  // 避免除零
    
    float e_alpha_norm = e_alpha / e_mag;
    float e_beta_norm = e_beta / e_mag;
    
    // 计算相位误差
    float sin_theta = sinf(pll->theta);
    float cos_theta = cosf(pll->theta);
    float error = e_alpha_norm * cos_theta + e_beta_norm * sin_theta;
    
    // PI控制器
    pll->integral += pll->Ki * error * pll->dt;
    pll->omega = pll->Kp * error + pll->integral;
    
    // 积分得到位置
    pll->theta += pll->omega * pll->dt;
    
    // 归一化到[0, 2π)
    while (pll->theta >= 2.0f * M_PI) pll->theta -= 2.0f * M_PI;
    while (pll->theta < 0) pll->theta += 2.0f * M_PI;
}

/**
 * @brief 获取估计值
 */
void PLL_GetEstimate(PLL_t *pll, float *theta, float *omega) {
    *theta = pll->theta + pll->theta_offset;
    *omega = pll->omega;
}
```

## 参考文献 (References)

1. Harnefors, L., & Nee, H. P. (2000). A general algorithm for speed and position estimation of AC motors. IEEE Transactions on Industrial Electronics, 47(1), 77-83.

