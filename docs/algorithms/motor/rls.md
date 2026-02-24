# 递推最小二乘法 (Recursive Least Squares - RLS)

## 概述 (Overview)

递推最小二乘法（RLS）是一种在线参数辨识算法，可以实时估计电机参数（如电阻、电感、磁链等）。RLS具有快速收敛和良好的跟踪性能。

## 数学原理 (Mathematical Principles)

### 参数模型

$$
y(k) = \boldsymbol{\phi}^T(k) \boldsymbol{\theta} + e(k)
$$

其中：
- $y(k)$：输出测量值
- $\boldsymbol{\phi}(k)$：回归向量
- $\boldsymbol{\theta}$：参数向量
- $e(k)$：误差

### RLS算法

$$
\boldsymbol{K}(k) = \frac{\boldsymbol{P}(k-1) \boldsymbol{\phi}(k)}{\lambda + \boldsymbol{\phi}^T(k) \boldsymbol{P}(k-1) \boldsymbol{\phi}(k)}
$$

$$
\hat{\boldsymbol{\theta}}(k) = \hat{\boldsymbol{\theta}}(k-1) + \boldsymbol{K}(k) [y(k) - \boldsymbol{\phi}^T(k) \hat{\boldsymbol{\theta}}(k-1)]
$$

$$
\boldsymbol{P}(k) = \frac{1}{\lambda} [\boldsymbol{P}(k-1) - \boldsymbol{K}(k) \boldsymbol{\phi}^T(k) \boldsymbol{P}(k-1)]
$$

其中 $\lambda$ 是遗忘因子（0.95~0.99）。

## 代码示例 (Code Example)

```c
#include <math.h>

#define RLS_PARAM_DIM 3

typedef struct {
    float theta[RLS_PARAM_DIM];     // 参数估计
    float P[RLS_PARAM_DIM][RLS_PARAM_DIM];  // 协方差矩阵
    float lambda;                    // 遗忘因子
} RLS_t;

/**
 * @brief RLS初始化
 */
void RLS_Init(RLS_t *rls, float lambda, float P0) {
    rls->lambda = lambda;
    
    for (int i = 0; i < RLS_PARAM_DIM; i++) {
        rls->theta[i] = 0.0f;
        for (int j = 0; j < RLS_PARAM_DIM; j++) {
            rls->P[i][j] = (i == j) ? P0 : 0.0f;
        }
    }
}

/**
 * @brief RLS更新
 */
void RLS_Update(RLS_t *rls, float y, float phi[RLS_PARAM_DIM]) {
    // 计算增益K
    float K[RLS_PARAM_DIM];
    float denom = rls->lambda;
    
    for (int i = 0; i < RLS_PARAM_DIM; i++) {
        for (int j = 0; j < RLS_PARAM_DIM; j++) {
            denom += phi[i] * rls->P[i][j] * phi[j];
        }
    }
    
    for (int i = 0; i < RLS_PARAM_DIM; i++) {
        K[i] = 0.0f;
        for (int j = 0; j < RLS_PARAM_DIM; j++) {
            K[i] += rls->P[i][j] * phi[j];
        }
        K[i] /= denom;
    }
    
    // 预测误差
    float y_pred = 0.0f;
    for (int i = 0; i < RLS_PARAM_DIM; i++) {
        y_pred += phi[i] * rls->theta[i];
    }
    float error = y - y_pred;
    
    // 更新参数
    for (int i = 0; i < RLS_PARAM_DIM; i++) {
        rls->theta[i] += K[i] * error;
    }
    
    // 更新协方差矩阵
    float P_new[RLS_PARAM_DIM][RLS_PARAM_DIM];
    for (int i = 0; i < RLS_PARAM_DIM; i++) {
        for (int j = 0; j < RLS_PARAM_DIM; j++) {
            P_new[i][j] = rls->P[i][j];
            for (int k = 0; k < RLS_PARAM_DIM; k++) {
                P_new[i][j] -= K[i] * phi[k] * rls->P[k][j];
            }
            P_new[i][j] /= rls->lambda;
        }
    }
    
    // 复制回P
    for (int i = 0; i < RLS_PARAM_DIM; i++) {
        for (int j = 0; j < RLS_PARAM_DIM; j++) {
            rls->P[i][j] = P_new[i][j];
        }
    }
}

/**
 * @brief 电机参数辨识示例
 */
void Motor_ParameterID_RLS(void) {
    RLS_t rls;
    RLS_Init(&rls, 0.98f, 1000.0f);
    
    // 参数向量：[Rs, Ld, psi_f]
    // 回归向量：phi = [id, did/dt, omega]
    
    float phi[RLS_PARAM_DIM];
    float y;  // 测量的ud
    
    // 在控制循环中
    phi[0] = 5.0f;   // id
    phi[1] = 100.0f; // did/dt
    phi[2] = 50.0f;  // omega
    y = 10.0f;       // ud测量值
    
    RLS_Update(&rls, y, phi);
    
    // 获取估计参数
    float Rs_est = rls.theta[0];
    float Ld_est = rls.theta[1];
    float psi_f_est = rls.theta[2];
}
```

## 参考文献 (References)

1. Ljung, L. (1999). System Identification: Theory for the User. Prentice Hall.

