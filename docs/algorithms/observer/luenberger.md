# 龙伯格观测器 (Luenberger Observer)

## 概述 (Overview)

龙伯格观测器是一种经典的状态观测器，通过输出误差反馈来估计系统状态。在电机控制中，龙伯格观测器可用于估计转子位置、速度和负载转矩。

## 数学原理 (Mathematical Principles)

### 状态空间模型

$$
\dot{\mathbf{x}} = \mathbf{A}\mathbf{x} + \mathbf{B}\mathbf{u}
$$

$$
\mathbf{y} = \mathbf{C}\mathbf{x}
$$

### 观测器方程

$$
\dot{\hat{\mathbf{x}}} = \mathbf{A}\hat{\mathbf{x}} + \mathbf{B}\mathbf{u} + \mathbf{L}(\mathbf{y} - \mathbf{C}\hat{\mathbf{x}})
$$

其中 $\mathbf{L}$ 是观测器增益矩阵。

### 增益设计

通过极点配置设计 $\mathbf{L}$，使观测器极点位于期望位置。

## 代码示例 (Code Example)

```c
#include <math.h>

#define STATE_DIM 4

typedef struct {
    float x_hat[STATE_DIM];  // 状态估计
    float L[STATE_DIM][2];   // 观测器增益
    float Rs, Ld, Lq, psi_f;
    float dt;
} Luenberger_t;

/**
 * @brief 龙伯格观测器初始化
 */
void Luenberger_Init(Luenberger_t *luen, float Rs, float Ld, float Lq, 
                     float psi_f, float dt) {
    luen->Rs = Rs;
    luen->Ld = Ld;
    luen->Lq = Lq;
    luen->psi_f = psi_f;
    luen->dt = dt;
    
    for (int i = 0; i < STATE_DIM; i++) {
        luen->x_hat[i] = 0.0f;
    }
    
    // 设置观测器增益（需要根据系统调整）
    luen->L[0][0] = 100.0f;
    luen->L[1][1] = 100.0f;
}

/**
 * @brief 龙伯格观测器更新
 */
void Luenberger_Update(Luenberger_t *luen, float i_alpha, float i_beta,
                       float u_alpha, float u_beta) {
    // 输出误差
    float e_alpha = i_alpha - luen->x_hat[0];
    float e_beta = i_beta - luen->x_hat[1];
    
    // 状态方程（简化）
    float theta = luen->x_hat[2];
    float omega = luen->x_hat[3];
    
    float e_emf_alpha = -omega * luen->psi_f * sinf(theta);
    float e_emf_beta = omega * luen->psi_f * cosf(theta);
    
    // 观测器更新
    float dx0 = (-luen->Rs / luen->Ld * luen->x_hat[0] + u_alpha / luen->Ld - 
                 e_emf_alpha / luen->Ld + luen->L[0][0] * e_alpha) * luen->dt;
    float dx1 = (-luen->Rs / luen->Lq * luen->x_hat[1] + u_beta / luen->Lq - 
                 e_emf_beta / luen->Lq + luen->L[1][1] * e_beta) * luen->dt;
    float dx2 = omega * luen->dt;
    float dx3 = 0.0f;  // 假设恒速
    
    luen->x_hat[0] += dx0;
    luen->x_hat[1] += dx1;
    luen->x_hat[2] += dx2;
    luen->x_hat[3] += dx3;
    
    // 归一化角度
    while (luen->x_hat[2] >= 2.0f * M_PI) luen->x_hat[2] -= 2.0f * M_PI;
    while (luen->x_hat[2] < 0) luen->x_hat[2] += 2.0f * M_PI;
}
```

## 参考文献 (References)

1. Luenberger, D. (1966). Observers for multivariable systems. IEEE Transactions on Automatic Control, 11(2), 190-197.

