# 无迹卡尔曼滤波器 (Unscented Kalman Filter - UKF)

## 概述 (Overview)

无迹卡尔曼滤波器（UKF）是一种改进的非线性滤波器，通过无迹变换（UT）来处理非线性系统，避免了EKF的线性化误差。UKF在强非线性系统中具有更好的估计精度。

## 数学原理 (Mathematical Principles)

### 无迹变换

选择sigma点：

$$
\chi_0 = \hat{\mathbf{x}}
$$

$$
\chi_i = \hat{\mathbf{x}} + (\sqrt{(n+\lambda)\mathbf{P}})_i, \quad i=1,\ldots,n
$$

$$
\chi_i = \hat{\mathbf{x}} - (\sqrt{(n+\lambda)\mathbf{P}})_{i-n}, \quad i=n+1,\ldots,2n
$$

### 权重

$$
W_0^m = \frac{\lambda}{n+\lambda}
$$

$$
W_i^m = \frac{1}{2(n+\lambda)}, \quad i=1,\ldots,2n
$$

## 代码示例 (Code Example)

```c
#include <math.h>

#define STATE_DIM 4
#define SIGMA_POINTS (2 * STATE_DIM + 1)

typedef struct {
    float x[STATE_DIM];
    float P[STATE_DIM][STATE_DIM];
    float Q[STATE_DIM][STATE_DIM];
    float R[2][2];
    float alpha, beta, kappa;
    float lambda;
} UKF_t;

/**
 * @brief UKF初始化
 */
void UKF_Init(UKF_t *ukf) {
    ukf->alpha = 0.001f;
    ukf->beta = 2.0f;
    ukf->kappa = 0.0f;
    ukf->lambda = ukf->alpha * ukf->alpha * (STATE_DIM + ukf->kappa) - STATE_DIM;
    
    // 初始化状态和协方差
    for (int i = 0; i < STATE_DIM; i++) {
        ukf->x[i] = 0.0f;
        for (int j = 0; j < STATE_DIM; j++) {
            ukf->P[i][j] = (i == j) ? 1.0f : 0.0f;
            ukf->Q[i][j] = (i == j) ? 0.01f : 0.0f;
        }
    }
}

/**
 * @brief UKF预测和更新（简化版本）
 */
void UKF_Update(UKF_t *ukf, float i_alpha_meas, float i_beta_meas) {
    // 1. 生成sigma点
    // 2. 预测步骤
    // 3. 更新步骤
    // 详细实现较复杂，这里省略
}
```

## 参考文献 (References)

1. Julier, S. J., & Uhlmann, J. K. (2004). Unscented filtering and nonlinear estimation. Proceedings of the IEEE, 92(3), 401-422.

