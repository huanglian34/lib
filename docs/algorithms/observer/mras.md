# MRAS观测器 (Model Reference Adaptive System)

## 概述 (Overview)

模型参考自适应系统（MRAS）通过比较参考模型和可调模型的输出，使用自适应机制调整参数来估计转子位置和速度。MRAS结构简单，计算量小，适合实时应用。

## 数学原理 (Mathematical Principles)

### 参考模型

基于电压模型：

$$
\frac{d\psi_\alpha^r}{dt} = u_\alpha - R_s i_\alpha
$$

$$
\frac{d\psi_\beta^r}{dt} = u_\beta - R_s i_\beta
$$

### 可调模型

基于电流模型：

$$
\psi_\alpha^a = L_s i_\alpha + \psi_f \cos\hat{\theta}
$$

$$
\psi_\beta^a = L_s i_\beta + \psi_f \sin\hat{\theta}
$$

### 自适应律

$$
\hat{\omega} = K_p \varepsilon + K_i \int \varepsilon \, dt
$$

其中误差：

$$
\varepsilon = \psi_\alpha^r \psi_\beta^a - \psi_\beta^r \psi_\alpha^a
$$

## 代码示例 (Code Example)

```c
#include <math.h>

typedef struct {
    float Rs;
    float Ls;
    float psi_f;
    float dt;
    float psi_alpha_r;
    float psi_beta_r;
    float theta_est;
    float omega_est;
    float Kp;
    float Ki;
    float integral;
} MRAS_t;

/**
 * @brief MRAS初始化
 */
void MRAS_Init(MRAS_t *mras, float Rs, float Ls, float psi_f, float dt) {
    mras->Rs = Rs;
    mras->Ls = Ls;
    mras->psi_f = psi_f;
    mras->dt = dt;
    mras->psi_alpha_r = 0.0f;
    mras->psi_beta_r = 0.0f;
    mras->theta_est = 0.0f;
    mras->omega_est = 0.0f;
    mras->Kp = 100.0f;
    mras->Ki = 1000.0f;
    mras->integral = 0.0f;
}

/**
 * @brief MRAS更新
 */
void MRAS_Update(MRAS_t *mras, float i_alpha, float i_beta,
                 float u_alpha, float u_beta) {
    // 参考模型（电压模型）
    mras->psi_alpha_r += (u_alpha - mras->Rs * i_alpha) * mras->dt;
    mras->psi_beta_r += (u_beta - mras->Rs * i_beta) * mras->dt;
    
    // 可调模型（电流模型）
    float psi_alpha_a = mras->Ls * i_alpha + mras->psi_f * cosf(mras->theta_est);
    float psi_beta_a = mras->Ls * i_beta + mras->psi_f * sinf(mras->theta_est);
    
    // 误差
    float error = mras->psi_alpha_r * psi_beta_a - mras->psi_beta_r * psi_alpha_a;
    
    // 自适应律
    mras->integral += mras->Ki * error * mras->dt;
    mras->omega_est = mras->Kp * error + mras->integral;
    
    // 位置积分
    mras->theta_est += mras->omega_est * mras->dt;
    
    // 归一化
    while (mras->theta_est >= 2.0f * M_PI) mras->theta_est -= 2.0f * M_PI;
    while (mras->theta_est < 0) mras->theta_est += 2.0f * M_PI;
}
```

## 参考文献 (References)

1. Schauder, C. (1992). Adaptive speed identification for vector control of induction motors without rotational transducers. IEEE Transactions on Industry Applications, 28(5), 1054-1061.

