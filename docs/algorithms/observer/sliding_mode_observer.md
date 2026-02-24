# 滑模观测器 (Sliding Mode Observer - SMO)

## 概述 (Overview)

滑模观测器（SMO）是一种鲁棒的状态观测器，通过滑模控制理论估计电机的转子位置和速度。SMO对参数变化和扰动具有很强的鲁棒性，广泛应用于无传感器电机控制。

## 数学原理 (Mathematical Principles)

### 电机模型

在静止坐标系下，PMSM的电流模型为：

$$
\frac{di_\alpha}{dt} = -\frac{R_s}{L}i_\alpha + \frac{1}{L}u_\alpha - \frac{1}{L}e_\alpha
$$

$$
\frac{di_\beta}{dt} = -\frac{R_s}{L}i_\beta + \frac{1}{L}u_\beta - \frac{1}{L}e_\beta
$$

其中反电动势：

$$
e_\alpha = -\omega_e \psi_f \sin\theta_e
$$

$$
e_\beta = \omega_e \psi_f \cos\theta_e
$$

### 滑模观测器

观测器方程：

$$
\frac{d\hat{i}_\alpha}{dt} = -\frac{R_s}{L}\hat{i}_\alpha + \frac{1}{L}u_\alpha - \frac{1}{L}k \cdot \text{sign}(\hat{i}_\alpha - i_\alpha)
$$

$$
\frac{d\hat{i}_\beta}{dt} = -\frac{R_s}{L}\hat{i}_\beta + \frac{1}{L}u_\beta - \frac{1}{L}k \cdot \text{sign}(\hat{i}_\beta - i_\beta)
$$

### 反电动势估计

滑模控制项包含反电动势信息：

$$
\hat{e}_\alpha = k \cdot \text{sign}(\hat{i}_\alpha - i_\alpha)
$$

$$
\hat{e}_\beta = k \cdot \text{sign}(\hat{i}_\beta - i_\beta)
$$

### 位置和速度提取

通过低通滤波器滤除高频抖振后：

$$
\hat{\theta}_e = \arctan\left(\frac{-\hat{e}_\alpha}{\hat{e}_\beta}\right)
$$

$$
\hat{\omega}_e = \frac{d\hat{\theta}_e}{dt}
$$

或使用PLL锁相环提取。

## 算法步骤 (Algorithm Steps)

1. 采样电流 $i_\alpha, i_\beta$ 和电压 $u_\alpha, u_\beta$
2. 更新滑模观测器，估计 $\hat{i}_\alpha, \hat{i}_\beta$
3. 计算滑模控制项 $\hat{e}_\alpha, \hat{e}_\beta$
4. 低通滤波去除抖振
5. 计算位置角 $\hat{\theta}_e$
6. 微分或PLL得到速度 $\hat{\omega}_e$

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $k$ | 滑模增益 | 50 ~ 200 |
| $\omega_c$ | 低通滤波器截止频率 | 100 ~ 500 Hz |
| $R_s$ | 定子电阻 | 电机参数 |
| $L$ | 电感 | 电机参数 |
| $\psi_f$ | 永磁体磁链 | 电机参数 |

## 使用场景 (Use Cases)

- 无传感器FOC控制
- 中高速运行
- 参数不确定系统
- 需要鲁棒性的场合
- 低成本电机驱动

## 优缺点 (Pros and Cons)

**优点**：
- 鲁棒性强
- 对参数变化不敏感
- 实现相对简单
- 计算量适中

**缺点**：
- 低速性能差
- 存在抖振现象
- 需要低通滤波（引入相位延迟）
- 零速无法观测

## 代码示例 (Code Example)

```c
#include <math.h>
#include <stdint.h>

#define SIGN(x) ((x) > 0 ? 1.0f : ((x) < 0 ? -1.0f : 0.0f))

typedef struct {
    float Rs;           // 定子电阻
    float L;            // 电感
    float psi_f;        // 永磁体磁链
    float k_smo;        // 滑模增益
    float dt;           // 采样周期
    
    // 状态变量
    float i_alpha_hat;  // 估计电流α
    float i_beta_hat;   // 估计电流β
    float e_alpha;      // 反电动势α
    float e_beta;       // 反电动势β
    float e_alpha_filt; // 滤波后反电动势α
    float e_beta_filt;  // 滤波后反电动势β
    
    // 低通滤波器
    float lpf_wc;       // 截止频率
    float lpf_alpha;    // 滤波系数
    
    // 输出
    float theta_est;    // 估计位置
    float omega_est;    // 估计速度
    float theta_prev;   // 上次位置
} SMO_t;

/**
 * @brief 初始化滑模观测器
 */
void SMO_Init(SMO_t *smo, float Rs, float L, float psi_f, 
              float k_smo, float lpf_wc, float dt) {
    smo->Rs = Rs;
    smo->L = L;
    smo->psi_f = psi_f;
    smo->k_smo = k_smo;
    smo->dt = dt;
    smo->lpf_wc = lpf_wc;
    
    // 计算低通滤波器系数
    smo->lpf_alpha = (2.0f * M_PI * lpf_wc * dt) / 
                     (1.0f + 2.0f * M_PI * lpf_wc * dt);
    
    // 初始化状态
    smo->i_alpha_hat = 0.0f;
    smo->i_beta_hat = 0.0f;
    smo->e_alpha = 0.0f;
    smo->e_beta = 0.0f;
    smo->e_alpha_filt = 0.0f;
    smo->e_beta_filt = 0.0f;
    smo->theta_est = 0.0f;
    smo->omega_est = 0.0f;
    smo->theta_prev = 0.0f;
}

/**
 * @brief 滑模观测器更新
 */
void SMO_Update(SMO_t *smo, float i_alpha, float i_beta, 
                float u_alpha, float u_beta) {
    // 电流误差
    float i_alpha_err = smo->i_alpha_hat - i_alpha;
    float i_beta_err = smo->i_beta_hat - i_beta;
    
    // 滑模控制项（反电动势估计）
    smo->e_alpha = smo->k_smo * SIGN(i_alpha_err);
    smo->e_beta = smo->k_smo * SIGN(i_beta_err);
    
    // 低通滤波
    smo->e_alpha_filt += smo->lpf_alpha * (smo->e_alpha - smo->e_alpha_filt);
    smo->e_beta_filt += smo->lpf_alpha * (smo->e_beta - smo->e_beta_filt);
    
    // 观测器状态更新（欧拉法）
    float di_alpha = (-smo->Rs / smo->L * smo->i_alpha_hat + 
                      u_alpha / smo->L - smo->e_alpha / smo->L) * smo->dt;
    float di_beta = (-smo->Rs / smo->L * smo->i_beta_hat + 
                     u_beta / smo->L - smo->e_beta / smo->L) * smo->dt;
    
    smo->i_alpha_hat += di_alpha;
    smo->i_beta_hat += di_beta;
    
    // 位置估计
    smo->theta_est = atan2f(-smo->e_alpha_filt, smo->e_beta_filt);
    
    // 速度估计（数值微分）
    float dtheta = smo->theta_est - smo->theta_prev;
    
    // 处理角度跳变
    if (dtheta > M_PI) dtheta -= 2.0f * M_PI;
    if (dtheta < -M_PI) dtheta += 2.0f * M_PI;
    
    smo->omega_est = dtheta / smo->dt;
    smo->theta_prev = smo->theta_est;
}

/**
 * @brief 获取估计位置和速度
 */
void SMO_GetEstimate(SMO_t *smo, float *theta, float *omega) {
    *theta = smo->theta_est;
    *omega = smo->omega_est;
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    SMO_t smo;
    
    // 初始化：Rs=0.5Ω, L=1mH, psi_f=0.01Wb
    // k_smo=100, lpf_wc=300Hz, dt=100μs
    SMO_Init(&smo, 0.5f, 0.001f, 0.01f, 100.0f, 300.0f, 100e-6f);
    
    // 控制循环
    float i_alpha = 5.0f;
    float i_beta = 3.0f;
    float u_alpha = 50.0f;
    float u_beta = 30.0f;
    
    SMO_Update(&smo, i_alpha, i_beta, u_alpha, u_beta);
    
    float theta_est, omega_est;
    SMO_GetEstimate(&smo, &theta_est, &omega_est);
}
```

## 改进型滑模观测器 (Improved SMO)

### 1. 饱和函数替代符号函数

```c
/**
 * @brief 饱和函数（减少抖振）
 */
float saturation(float x, float delta) {
    if (x > delta) return 1.0f;
    if (x < -delta) return -1.0f;
    return x / delta;
}

void SMO_Update_Saturation(SMO_t *smo, float i_alpha, float i_beta,
                           float u_alpha, float u_beta) {
    float delta = 0.1f;  // 边界层厚度
    
    float i_alpha_err = smo->i_alpha_hat - i_alpha;
    float i_beta_err = smo->i_beta_hat - i_beta;
    
    smo->e_alpha = smo->k_smo * saturation(i_alpha_err, delta);
    smo->e_beta = smo->k_smo * saturation(i_beta_err, delta);
    
    // 其余同标准SMO
}
```

### 2. 自适应滑模增益

```c
/**
 * @brief 自适应滑模增益
 */
void SMO_AdaptiveGain(SMO_t *smo, float omega_est) {
    // 根据速度调整增益
    float omega_abs = fabsf(omega_est);
    
    if (omega_abs < 100.0f) {
        smo->k_smo = 50.0f;   // 低速小增益
    } else if (omega_abs < 500.0f) {
        smo->k_smo = 100.0f;  // 中速
    } else {
        smo->k_smo = 150.0f;  // 高速大增益
    }
}
```

### 3. PLL锁相环提取位置

```c
typedef struct {
    float Kp;
    float Ki;
    float dt;
    float integral;
    float theta;
    float omega;
} PLL_t;

void PLL_Init(PLL_t *pll, float Kp, float Ki, float dt) {
    pll->Kp = Kp;
    pll->Ki = Ki;
    pll->dt = dt;
    pll->integral = 0.0f;
    pll->theta = 0.0f;
    pll->omega = 0.0f;
}

void PLL_Update(PLL_t *pll, float e_alpha, float e_beta) {
    // 计算误差
    float sin_theta = sinf(pll->theta);
    float cos_theta = cosf(pll->theta);
    
    float error = e_alpha * cos_theta + e_beta * sin_theta;
    
    // PI控制器
    pll->omega = pll->Kp * error + pll->integral;
    pll->integral += pll->Ki * error * pll->dt;
    
    // 积分得到位置
    pll->theta += pll->omega * pll->dt;
    
    // 归一化到[0, 2π)
    while (pll->theta >= 2.0f * M_PI) pll->theta -= 2.0f * M_PI;
    while (pll->theta < 0) pll->theta += 2.0f * M_PI;
}

/**
 * @brief SMO + PLL组合
 */
void SMO_PLL_Update(SMO_t *smo, PLL_t *pll, float i_alpha, float i_beta,
                    float u_alpha, float u_beta) {
    // 1. SMO估计反电动势
    SMO_Update(smo, i_alpha, i_beta, u_alpha, u_beta);
    
    // 2. PLL提取位置和速度
    PLL_Update(pll, smo->e_alpha_filt, smo->e_beta_filt);
    
    // 3. 更新输出
    smo->theta_est = pll->theta;
    smo->omega_est = pll->omega;
}
```

## 参考文献 (References)

1. Utkin, V., Guldner, J., & Shi, J. (2009). Sliding Mode Control in Electro-Mechanical Systems. CRC Press.
2. Chen, Z., Tomita, M., Doki, S., & Okuma, S. (2003). An extended electromotive force model for sensorless control of interior permanent-magnet synchronous motors. IEEE Transactions on Industrial Electronics, 50(2), 288-295.
3. 李华德, 李擎. (2016). 现代永磁同步电机控制原理及MATLAB仿真. 北京航空航天大学出版社.

