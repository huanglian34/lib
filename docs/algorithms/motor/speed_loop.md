# 速度环控制 (Speed Loop Control)

## 概述 (Overview)

速度环是FOC控制的外环，负责跟踪速度指令并输出转矩（q轴电流）指令。速度环通常采用PI控制器，响应速度比电流环慢，但需要良好的稳态精度。

## 数学原理 (Mathematical Principles)

### 电机运动方程

$$
J\frac{d\omega}{dt} = T_e - T_L - B\omega
$$

其中：
- $J$：转动惯量
- $\omega$：机械角速度
- $T_e$：电磁转矩
- $T_L$：负载转矩
- $B$：阻尼系数

### PI控制器

$$
i_q^* = K_p e_\omega + K_i \int e_\omega \, dt
$$

其中 $e_\omega = \omega^* - \omega$

### 参数整定

$$
K_p = \frac{J \omega_n}{K_t}
$$

$$
K_i = \frac{J \omega_n^2}{K_t}
$$

其中：
- $\omega_n$：期望带宽
- $K_t$：转矩常数

## 代码示例 (Code Example)

```c
#include <math.h>

typedef struct {
    float Kp;
    float Ki;
    float dt;
    float integral;
    float output_min;
    float output_max;
} SpeedPI_t;

/**
 * @brief 初始化速度环PI
 */
void SpeedPI_Init(SpeedPI_t *pi, float Kp, float Ki, float dt,
                  float out_min, float out_max) {
    pi->Kp = Kp;
    pi->Ki = Ki;
    pi->dt = dt;
    pi->integral = 0.0f;
    pi->output_min = out_min;
    pi->output_max = out_max;
}

/**
 * @brief 速度环更新
 */
float SpeedPI_Update(SpeedPI_t *pi, float speed_ref, float speed_fb) {
    float error = speed_ref - speed_fb;
    
    // PI计算
    float p_term = pi->Kp * error;
    pi->integral += pi->Ki * error * pi->dt;
    
    float output = p_term + pi->integral;
    
    // 抗饱和
    if (output > pi->output_max) {
        pi->integral = pi->output_max - p_term;
        output = pi->output_max;
    } else if (output < pi->output_min) {
        pi->integral = pi->output_min - p_term;
        output = pi->output_min;
    }
    
    return output;
}
```

## 参考文献 (References)

1. Åström, K. J., & Hägglund, T. (2006). Advanced PID Control. ISA-The Instrumentation, Systems, and Automation Society.

