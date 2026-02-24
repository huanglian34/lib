# 重复控制 (Repetitive Control)

## 概述 (Overview)

重复控制是一种基于内模原理的控制方法，专门用于抑制周期性扰动和跟踪周期性参考信号。在电机控制中，重复控制可以有效抑制转矩脉动和电流谐波。

## 数学原理 (Mathematical Principles)

### 内模原理

对于周期为 $T$ 的信号，内模为：

$$
G_{IM}(s) = \frac{1}{1 - e^{-sT}}
$$

### 离散重复控制器

$$
u(k) = u(k-N) + Q(z) \cdot e(k)
$$

其中：
- $N = T/T_s$：周期采样点数
- $Q(z)$：低通滤波器
- $e(k)$：误差信号

### 稳定性条件

$$
|Q(e^{j\omega})| < 1, \quad \forall \omega
$$

## 代码示例 (Code Example)

```c
#include <math.h>

#define RC_BUFFER_SIZE 1000

typedef struct {
    float buffer[RC_BUFFER_SIZE];
    int buffer_index;
    int N;              // 周期采样点数
    float Q;            // 滤波器系数
    float Kr;           // 重复控制增益
} RepetitiveControl_t;

/**
 * @brief 重复控制初始化
 */
void RC_Init(RepetitiveControl_t *rc, float period, float Ts, float Q, float Kr) {
    rc->N = (int)(period / Ts);
    if (rc->N > RC_BUFFER_SIZE) rc->N = RC_BUFFER_SIZE;
    
    rc->Q = Q;
    rc->Kr = Kr;
    rc->buffer_index = 0;
    
    for (int i = 0; i < RC_BUFFER_SIZE; i++) {
        rc->buffer[i] = 0.0f;
    }
}

/**
 * @brief 重复控制更新
 */
float RC_Update(RepetitiveControl_t *rc, float error) {
    // 读取N个周期前的控制量
    int prev_index = (rc->buffer_index - rc->N + RC_BUFFER_SIZE) % RC_BUFFER_SIZE;
    float u_prev = rc->buffer[prev_index];
    
    // 计算新的控制量
    float u_new = rc->Q * u_prev + rc->Kr * error;
    
    // 存储到缓冲区
    rc->buffer[rc->buffer_index] = u_new;
    
    // 更新索引
    rc->buffer_index = (rc->buffer_index + 1) % RC_BUFFER_SIZE;
    
    return u_new;
}

/**
 * @brief 重复控制复位
 */
void RC_Reset(RepetitiveControl_t *rc) {
    for (int i = 0; i < RC_BUFFER_SIZE; i++) {
        rc->buffer[i] = 0.0f;
    }
    rc->buffer_index = 0;
}

/**
 * @brief 电流谐波抑制示例
 */
void example_current_harmonic_suppression(void) {
    RepetitiveControl_t rc;
    
    // 初始化：周期20ms（50Hz），采样100μs，Q=0.95，Kr=0.5
    RC_Init(&rc, 0.02f, 100e-6f, 0.95f, 0.5f);
    
    float i_ref = 10.0f;
    float i_fb = 9.5f;
    float error = i_ref - i_fb;
    
    // 重复控制输出
    float u_rc = RC_Update(&rc, error);
    
    // 与PI控制器结合
    float u_pi = 0.0f;  // PI控制器输出
    float u_total = u_pi + u_rc;
}
```

## 参考文献 (References)

1. Hara, S., Yamamoto, Y., Omata, T., & Nakano, M. (1988). Repetitive control system: A new type servo system for periodic exogenous signals. IEEE Transactions on Automatic Control, 33(7), 659-668.

