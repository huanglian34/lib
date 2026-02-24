# 扩展卡尔曼滤波器 (Extended Kalman Filter - EKF)

## 概述 (Overview)

扩展卡尔曼滤波器（EKF）是一种非线性状态估计器，通过线性化非线性系统来估计状态。EKF可以同时估计转子位置、速度和电机参数，具有良好的估计精度和鲁棒性。

## 数学原理 (Mathematical Principles)

### 状态方程

$$
\mathbf{x}_{k+1} = f(\mathbf{x}_k, \mathbf{u}_k) + \mathbf{w}_k
$$

$$
\mathbf{y}_k = h(\mathbf{x}_k) + \mathbf{v}_k
$$

其中：
- $\mathbf{x} = [i_\alpha, i_\beta, \theta, \omega]^T$：状态向量
- $\mathbf{u} = [u_\alpha, u_\beta]^T$：输入向量
- $\mathbf{w}_k$：过程噪声
- $\mathbf{v}_k$：测量噪声

### 预测步骤

$$
\hat{\mathbf{x}}_{k|k-1} = f(\hat{\mathbf{x}}_{k-1|k-1}, \mathbf{u}_k)
$$

$$
\mathbf{P}_{k|k-1} = \mathbf{F}_k \mathbf{P}_{k-1|k-1} \mathbf{F}_k^T + \mathbf{Q}
$$

### 更新步骤

$$
\mathbf{K}_k = \mathbf{P}_{k|k-1} \mathbf{H}_k^T (\mathbf{H}_k \mathbf{P}_{k|k-1} \mathbf{H}_k^T + \mathbf{R})^{-1}
$$

$$
\hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + \mathbf{K}_k (\mathbf{y}_k - h(\hat{\mathbf{x}}_{k|k-1}))
$$

$$
\mathbf{P}_{k|k} = (\mathbf{I} - \mathbf{K}_k \mathbf{H}_k) \mathbf{P}_{k|k-1}
$$

## 代码示例 (Code Example)

```c
#include <math.h>

#define STATE_DIM 4
#define MEAS_DIM 2

typedef struct {
    float x[STATE_DIM];     // 状态: [i_alpha, i_beta, theta, omega]
    float P[STATE_DIM][STATE_DIM];  // 协方差矩阵
    float Q[STATE_DIM][STATE_DIM];  // 过程噪声
    float R[MEAS_DIM][MEAS_DIM];    // 测量噪声
    float Rs;
    float L;
    float psi_f;
    float dt;
} EKF_t;

/**
 * @brief EKF初始化
 */
void EKF_Init(EKF_t *ekf, float Rs, float L, float psi_f, float dt) {
    ekf->Rs = Rs;
    ekf->L = L;
    ekf->psi_f = psi_f;
    ekf->dt = dt;
    
    // 初始化状态
    for (int i = 0; i < STATE_DIM; i++) {
        ekf->x[i] = 0.0f;
        for (int j = 0; j < STATE_DIM; j++) {
            ekf->P[i][j] = (i == j) ? 1.0f : 0.0f;
            ekf->Q[i][j] = (i == j) ? 0.01f : 0.0f;
        }
    }
    
    for (int i = 0; i < MEAS_DIM; i++) {
        for (int j = 0; j < MEAS_DIM; j++) {
            ekf->R[i][j] = (i == j) ? 0.1f : 0.0f;
        }
    }
}

/**
 * @brief EKF预测步骤
 */
void EKF_Predict(EKF_t *ekf, float u_alpha, float u_beta) {
    float i_alpha = ekf->x[0];
    float i_beta = ekf->x[1];
    float theta = ekf->x[2];
    float omega = ekf->x[3];
    
    // 状态方程
    float e_alpha = -omega * ekf->psi_f * sinf(theta);
    float e_beta = omega * ekf->psi_f * cosf(theta);
    
    float di_alpha = (-ekf->Rs / ekf->L * i_alpha + u_alpha / ekf->L - e_alpha / ekf->L) * ekf->dt;
    float di_beta = (-ekf->Rs / ekf->L * i_beta + u_beta / ekf->L - e_beta / ekf->L) * ekf->dt;
    float dtheta = omega * ekf->dt;
    float domega = 0.0f;  // 假设恒速
    
    // 更新状态
    ekf->x[0] += di_alpha;
    ekf->x[1] += di_beta;
    ekf->x[2] += dtheta;
    ekf->x[3] += domega;
    
    // 归一化角度
    while (ekf->x[2] >= 2.0f * M_PI) ekf->x[2] -= 2.0f * M_PI;
    while (ekf->x[2] < 0) ekf->x[2] += 2.0f * M_PI;
    
    // 计算雅可比矩阵F（简化）
    // P = F * P * F' + Q
    // 这里省略详细的矩阵运算
}

/**
 * @brief EKF更新步骤
 */
void EKF_Update(EKF_t *ekf, float i_alpha_meas, float i_beta_meas) {
    // 测量残差
    float y[MEAS_DIM];
    y[0] = i_alpha_meas - ekf->x[0];
    y[1] = i_beta_meas - ekf->x[1];
    
    // 卡尔曼增益计算（简化）
    float K[STATE_DIM][MEAS_DIM];
    // K = P * H' * inv(H * P * H' + R)
    
    // 状态更新
    for (int i = 0; i < STATE_DIM; i++) {
        for (int j = 0; j < MEAS_DIM; j++) {
            ekf->x[i] += K[i][j] * y[j];
        }
    }
    
    // 协方差更新
    // P = (I - K * H) * P
}

/**
 * @brief 获取估计值
 */
void EKF_GetEstimate(EKF_t *ekf, float *theta, float *omega) {
    *theta = ekf->x[2];
    *omega = ekf->x[3];
}
```

## 参考文献 (References)

1. Bolognani, S., Tubiana, L., & Zigliotto, M. (2003). Extended Kalman filter tuning in sensorless PMSM drives. IEEE Transactions on Industry Applications, 39(6), 1741-1747.

