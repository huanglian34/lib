# 卡尔曼滤波器 (Kalman Filter)

## 概述 (Overview)

卡尔曼滤波器是一种最优递归数据处理算法，能够从一系列不完全及包含噪声的测量中，估计动态系统的状态。广泛应用于导航、跟踪、控制等领域。

## 数学原理 (Mathematical Principles)

### 系统模型

**状态方程**：
$$x_k = Ax_{k-1} + Bu_{k-1} + w_{k-1}$$

**观测方程**：
$$z_k = Hx_k + v_k$$

其中：
- $x_k$ - 状态向量
- $z_k$ - 观测向量
- $w_k \sim N(0, Q)$ - 过程噪声
- $v_k \sim N(0, R)$ - 测量噪声

### 递推过程

**预测步骤**：
$$\hat{x}_{k|k-1} = A\hat{x}_{k-1|k-1} + Bu_{k-1}$$
$$P_{k|k-1} = AP_{k-1|k-1}A^T + Q$$

**更新步骤**：
$$K_k = P_{k|k-1}H^T(HP_{k|k-1}H^T + R)^{-1}$$
$$\hat{x}_{k|k} = \hat{x}_{k|k-1} + K_k(z_k - H\hat{x}_{k|k-1})$$
$$P_{k|k} = (I - K_kH)P_{k|k-1}$$

其中：
- $K_k$ - 卡尔曼增益
- $P_k$ - 估计误差协方差矩阵

## 算法步骤 (Algorithm Steps)

1. **初始化**：设置 $\hat{x}_0, P_0$
2. **预测**：根据系统模型预测状态和协方差
3. **计算增益**：计算卡尔曼增益
4. **更新**：根据测量值更新状态估计
5. **重复**：返回步骤2

## 参数说明 (Parameters)

| 参数 | 说明 | 调节方法 |
|------|------|----------|
| $Q$ | 过程噪声协方差 | 反映模型不确定性 |
| $R$ | 测量噪声协方差 | 反映传感器精度 |
| $P_0$ | 初始协方差 | 通常设为较大值 |
| $\hat{x}_0$ | 初始状态估计 | 根据先验知识 |

## 使用场景 (Use Cases)

- GPS/INS组合导航
- 目标跟踪
- 传感器融合
- 状态估计
- 机器人定位
- 信号去噪

## 优缺点 (Pros and Cons)

**优点**：
- 最优线性估计
- 递推计算，实时性好
- 理论完善
- 能融合多传感器

**缺点**：
- 需要系统模型
- 仅适用于线性系统
- 对噪声统计特性敏感
- 计算量较大

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

// 一维卡尔曼滤波器（最简单情况）
typedef struct {
    float x;        // 状态估计
    float P;        // 估计误差协方差
    float Q;        // 过程噪声协方差
    float R;        // 测量噪声协方差
    float K;        // 卡尔曼增益
} Kalman1D_t;

/**
 * @brief 初始化一维卡尔曼滤波器
 */
void Kalman1D_Init(Kalman1D_t *kf, float Q, float R, float P0, float x0) {
    kf->Q = Q;
    kf->R = R;
    kf->P = P0;
    kf->x = x0;
    kf->K = 0.0f;
}

/**
 * @brief 一维卡尔曼滤波更新
 */
float Kalman1D_Update(Kalman1D_t *kf, float measurement) {
    // 预测步骤
    // x_pred = x (假设A=1, B=0)
    float P_pred = kf->P + kf->Q;
    
    // 更新步骤
    kf->K = P_pred / (P_pred + kf->R);
    kf->x = kf->x + kf->K * (measurement - kf->x);
    kf->P = (1.0f - kf->K) * P_pred;
    
    return kf->x;
}

// 二维卡尔曼滤波器（位置-速度）
typedef struct {
    float x[2];         // 状态：[位置, 速度]
    float P[2][2];      // 协方差矩阵
    float Q[2][2];      // 过程噪声
    float R;            // 测量噪声
    float dt;           // 时间步长
} Kalman2D_t;

/**
 * @brief 初始化二维卡尔曼滤波器
 */
void Kalman2D_Init(Kalman2D_t *kf, float q_pos, float q_vel, float r, float dt) {
    kf->x[0] = 0.0f;
    kf->x[1] = 0.0f;
    
    kf->P[0][0] = 1.0f;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = 1.0f;
    
    kf->Q[0][0] = q_pos;
    kf->Q[0][1] = 0.0f;
    kf->Q[1][0] = 0.0f;
    kf->Q[1][1] = q_vel;
    
    kf->R = r;
    kf->dt = dt;
}

/**
 * @brief 二维卡尔曼滤波更新
 */
void Kalman2D_Update(Kalman2D_t *kf, float measurement) {
    float dt = kf->dt;
    
    // 预测步骤
    // x_pred = A * x, A = [1 dt; 0 1]
    float x_pred[2];
    x_pred[0] = kf->x[0] + dt * kf->x[1];
    x_pred[1] = kf->x[1];
    
    // P_pred = A * P * A' + Q
    float P_pred[2][2];
    P_pred[0][0] = kf->P[0][0] + dt * (kf->P[1][0] + kf->P[0][1]) + dt * dt * kf->P[1][1] + kf->Q[0][0];
    P_pred[0][1] = kf->P[0][1] + dt * kf->P[1][1];
    P_pred[1][0] = kf->P[1][0] + dt * kf->P[1][1];
    P_pred[1][1] = kf->P[1][1] + kf->Q[1][1];
    
    // 更新步骤
    // K = P_pred * H' * (H * P_pred * H' + R)^-1, H = [1 0]
    float S = P_pred[0][0] + kf->R;
    float K[2];
    K[0] = P_pred[0][0] / S;
    K[1] = P_pred[1][0] / S;
    
    // x = x_pred + K * (z - H * x_pred)
    float innovation = measurement - x_pred[0];
    kf->x[0] = x_pred[0] + K[0] * innovation;
    kf->x[1] = x_pred[1] + K[1] * innovation;
    
    // P = (I - K * H) * P_pred
    kf->P[0][0] = (1.0f - K[0]) * P_pred[0][0];
    kf->P[0][1] = (1.0f - K[0]) * P_pred[0][1];
    kf->P[1][0] = P_pred[1][0] - K[1] * P_pred[0][0];
    kf->P[1][1] = P_pred[1][1] - K[1] * P_pred[0][1];
}

/**
 * @brief 使用示例 - 一维滤波
 */
void example_1d(void) {
    Kalman1D_t kf;
    
    // 初始化：Q=0.01, R=1.0, P0=1.0, x0=0
    Kalman1D_Init(&kf, 0.01f, 1.0f, 1.0f, 0.0f);
    
    for (int i = 0; i < 1000; i++) {
        float true_value = 50.0f;
        float noisy_measurement = true_value + (rand() % 100 - 50) / 10.0f;
        
        float estimate = Kalman1D_Update(&kf, noisy_measurement);
        // printf("Measurement: %.2f, Estimate: %.2f\n", noisy_measurement, estimate);
    }
}

/**
 * @brief 使用示例 - 位置速度估计
 */
void example_2d(void) {
    Kalman2D_t kf;
    
    // 初始化：q_pos=0.01, q_vel=0.01, r=1.0, dt=0.1s
    Kalman2D_Init(&kf, 0.01f, 0.01f, 1.0f, 0.1f);
    
    for (int i = 0; i < 1000; i++) {
        float position_measurement = 10.0f * i * 0.1f;  // 匀速运动
        
        Kalman2D_Update(&kf, position_measurement);
        
        // printf("Position: %.2f, Velocity: %.2f\n", kf.x[0], kf.x[1]);
    }
}
```

## 参数调节指南 (Tuning Guide)

### Q矩阵（过程噪声）
- 增大Q：更信任测量，跟踪快
- 减小Q：更信任模型，平滑

### R矩阵（测量噪声）
- 增大R：更信任模型
- 减小R：更信任测量

### 经验法则
$$\frac{Q}{R} \approx \frac{\text{模型不确定性}}{\text{测量不确定性}}$$

## 参考文献 (References)

1. Kalman, R. E. (1960). A new approach to linear filtering and prediction problems. Journal of Basic Engineering, 82(1), 35-45.
2. Welch, G., & Bishop, G. (2006). An Introduction to the Kalman Filter. UNC-Chapel Hill, TR 95-041.
3. Simon, D. (2006). Optimal State Estimation: Kalman, H∞, and Nonlinear Approaches. Wiley.
4. Bar-Shalom, Y., Li, X. R., & Kirubarajan, T. (2001). Estimation with Applications to Tracking and Navigation. Wiley.
