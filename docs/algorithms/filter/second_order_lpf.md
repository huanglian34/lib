# 二阶低通滤波器 (Second-Order Low-Pass Filter)

## 概述 (Overview)

二阶低通滤波器相比一阶滤波器具有更陡峭的截止特性（-40dB/decade），能够更有效地抑制高频噪声。通过调节阻尼比可以控制频率响应特性。

## 数学原理 (Mathematical Principles)

### 连续时间传递函数

$$H(s) = \frac{\omega_n^2}{s^2 + 2\zeta\omega_n s + \omega_n^2}$$

其中：
- $\omega_n$ - 自然频率（rad/s）
- $\zeta$ - 阻尼比

### 离散化（双线性变换）

$$s = \frac{2}{T_s} \frac{1-z^{-1}}{1+z^{-1}}$$

得到差分方程：
$$y(k) = b_0 x(k) + b_1 x(k-1) + b_2 x(k-2) - a_1 y(k-1) - a_2 y(k-2)$$

系数计算：
$$\omega_d = \omega_n T_s$$
$$K = \omega_d^2$$
$$A = 4 + 4\zeta\omega_d + K$$

$$b_0 = b_2 = K/A$$
$$b_1 = 2K/A$$
$$a_1 = (2K - 8)/A$$
$$a_2 = (4 - 4\zeta\omega_d + K)/A$$

## 算法步骤 (Algorithm Steps)

1. 读取当前输入 $x(k)$
2. 计算输出：
   $$y(k) = b_0 x(k) + b_1 x(k-1) + b_2 x(k-2) - a_1 y(k-1) - a_2 y(k-2)$$
3. 更新历史数据：
   - $x(k-2) = x(k-1)$, $x(k-1) = x(k)$
   - $y(k-2) = y(k-1)$, $y(k-1) = y(k)$
4. 返回滤波值

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 | 影响 |
|------|------|--------|------|
| $\omega_n$ | 自然频率 | $2\pi \times (1\sim100)$ rad/s | 截止频率 |
| $\zeta$ | 阻尼比 | 0.5 ~ 1.0 | 频率响应形状 |
| $f_c$ | 截止频率 | 1 ~ 100 Hz | $f_c \approx f_n$ |
| $T_s$ | 采样周期 | 1 ~ 100 ms | 离散化精度 |

### 阻尼比选择

- $\zeta < 0.707$：欠阻尼，有峰值
- $\zeta = 0.707$：Butterworth响应，平坦通带
- $\zeta > 0.707$：过阻尼，无峰值

## 使用场景 (Use Cases)

- 需要更强噪声抑制的场合
- IMU传感器数据滤波
- 音频信号处理
- 振动信号分析
- 电机电流滤波
- 高精度测量系统

## 优缺点 (Pros and Cons)

**优点**：
- 滤波效果强（-40dB/decade）
- 截止特性陡峭
- 可调节频率响应
- 相位特性可控

**缺点**：
- 计算量较大
- 需要更多存储空间
- 可能产生振铃效应
- 参数设计较复杂

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

typedef struct {
    // 滤波器系数
    float b0, b1, b2;      // 前向系数
    float a1, a2;          // 反馈系数
    
    // 历史数据
    float x[3];            // x[0]=x(k), x[1]=x(k-1), x[2]=x(k-2)
    float y[3];            // y[0]=y(k), y[1]=y(k-1), y[2]=y(k-2)
    
    bool initialized;      // 初始化标志
} SecondOrderLPF_t;

/**
 * @brief 初始化二阶低通滤波器
 * @param lpf 滤波器结构体
 * @param natural_freq 自然频率（Hz）
 * @param damping_ratio 阻尼比
 * @param sample_time 采样周期（s）
 */
void SecondOrderLPF_Init(SecondOrderLPF_t *lpf, float natural_freq, 
                         float damping_ratio, float sample_time) {
    // 计算离散化系数
    float omega_n = 2.0f * M_PI * natural_freq;
    float omega_d = omega_n * sample_time;
    float K = omega_d * omega_d;
    float A = 4.0f + 4.0f * damping_ratio * omega_d + K;
    
    // 前向系数
    lpf->b0 = K / A;
    lpf->b1 = 2.0f * K / A;
    lpf->b2 = K / A;
    
    // 反馈系数
    lpf->a1 = (2.0f * K - 8.0f) / A;
    lpf->a2 = (4.0f - 4.0f * damping_ratio * omega_d + K) / A;
    
    // 初始化历史数据
    lpf->x[0] = lpf->x[1] = lpf->x[2] = 0.0f;
    lpf->y[0] = lpf->y[1] = lpf->y[2] = 0.0f;
    lpf->initialized = false;
}

/**
 * @brief 二阶低通滤波更新
 */
float SecondOrderLPF_Update(SecondOrderLPF_t *lpf, float input) {
    // 首次调用时初始化
    if (!lpf->initialized) {
        lpf->x[0] = lpf->x[1] = lpf->x[2] = input;
        lpf->y[0] = lpf->y[1] = lpf->y[2] = input;
        lpf->initialized = true;
        return input;
    }
    
    // 更新输入历史
    lpf->x[2] = lpf->x[1];
    lpf->x[1] = lpf->x[0];
    lpf->x[0] = input;
    
    // 计算输出
    float output = lpf->b0 * lpf->x[0] 
                 + lpf->b1 * lpf->x[1] 
                 + lpf->b2 * lpf->x[2]
                 - lpf->a1 * lpf->y[1]
                 - lpf->a2 * lpf->y[2];
    
    // 更新输出历史
    lpf->y[2] = lpf->y[1];
    lpf->y[1] = lpf->y[0];
    lpf->y[0] = output;
    
    return output;
}

/**
 * @brief 重置滤波器
 */
void SecondOrderLPF_Reset(SecondOrderLPF_t *lpf) {
    lpf->x[0] = lpf->x[1] = lpf->x[2] = 0.0f;
    lpf->y[0] = lpf->y[1] = lpf->y[2] = 0.0f;
    lpf->initialized = false;
}

/**
 * @brief 重置到指定值
 */
void SecondOrderLPF_ResetTo(SecondOrderLPF_t *lpf, float value) {
    lpf->x[0] = lpf->x[1] = lpf->x[2] = value;
    lpf->y[0] = lpf->y[1] = lpf->y[2] = value;
    lpf->initialized = true;
}

/**
 * @brief 使用示例 - Butterworth响应
 */
void example_butterworth(void) {
    SecondOrderLPF_t lpf;
    
    // Butterworth响应：zeta=0.707, fn=10Hz, Ts=10ms
    SecondOrderLPF_Init(&lpf, 10.0f, 0.707f, 0.01f);
    
    for (int i = 0; i < 1000; i++) {
        float noisy_signal = 50.0f + (rand() % 100 - 50) / 10.0f;
        float filtered = SecondOrderLPF_Update(&lpf, noisy_signal);
    }
}

/**
 * @brief 使用示例 - IMU加速度滤波
 */
void example_imu_filtering(void) {
    SecondOrderLPF_t accel_x, accel_y, accel_z;
    
    // 初始化3轴加速度滤波器：20Hz截止，采样100Hz
    float cutoff = 20.0f;
    float damping = 0.707f;
    float sample_time = 0.01f;
    
    SecondOrderLPF_Init(&accel_x, cutoff, damping, sample_time);
    SecondOrderLPF_Init(&accel_y, cutoff, damping, sample_time);
    SecondOrderLPF_Init(&accel_z, cutoff, damping, sample_time);
    
    while (1) {
        float ax_raw, ay_raw, az_raw;
        // read_imu(&ax_raw, &ay_raw, &az_raw);
        
        float ax_filtered = SecondOrderLPF_Update(&accel_x, ax_raw);
        float ay_filtered = SecondOrderLPF_Update(&accel_y, ay_raw);
        float az_filtered = SecondOrderLPF_Update(&accel_z, az_raw);
        
        // 使用滤波后的加速度
    }
}
```

## 频率响应特性 (Frequency Response)

### 幅频响应

$$|H(j\omega)| = \frac{\omega_n^2}{\sqrt{(\omega_n^2-\omega^2)^2 + (2\zeta\omega_n\omega)^2}}$$

### 不同阻尼比的影响

- $\zeta = 0.5$：峰值约+3dB
- $\zeta = 0.707$：平坦通带（Butterworth）
- $\zeta = 1.0$：无峰值，滚降平缓

## 参考文献 (References)

1. Oppenheim, A. V., & Schafer, R. W. (2010). Discrete-Time Signal Processing (3rd ed.). Pearson.
2. Lyons, R. G. (2011). Understanding Digital Signal Processing (3rd ed.). Prentice Hall.
3. Smith, S. W. (1997). The Scientist and Engineer's Guide to Digital Signal Processing.
