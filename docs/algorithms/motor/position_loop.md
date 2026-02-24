# 位置环控制 (Position Loop Control)

## 概述 (Overview)

位置环是伺服系统的最外环，负责跟踪位置指令。位置环通常采用PID控制器，要求高精度和良好的动态响应。

## 数学原理 (Mathematical Principles)

### PID控制器

$$
\omega^* = K_p e_\theta + K_i \int e_\theta \, dt + K_d \frac{de_\theta}{dt}
$$

其中 $e_\theta = \theta^* - \theta$

### 前馈控制

$$
\omega^* = \omega_{ff} + \omega_{fb}
$$

其中：
- $\omega_{ff} = \frac{d\theta^*}{dt}$：速度前馈
- $\omega_{fb}$：反馈控制量

## 代码示例 (Code Example)

```c
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float dt;
    float integral;
    float error_prev;
    float output_min;
    float output_max;
} PositionPID_t;

/**
 * @brief 位置环PID更新
 */
float PositionPID_Update(PositionPID_t *pid, float pos_ref, float pos_fb) {
    float error = pos_ref - pos_fb;
    
    // P项
    float p_term = pid->Kp * error;
    
    // I项
    pid->integral += pid->Ki * error * pid->dt;
    
    // D项
    float d_term = pid->Kd * (error - pid->error_prev) / pid->dt;
    pid->error_prev = error;
    
    float output = p_term + pid->integral + d_term;
    
    // 限幅
    if (output > pid->output_max) output = pid->output_max;
    if (output < pid->output_min) output = pid->output_min;
    
    return output;
}
```

## 参考文献 (References)

1. Ellis, G. (2012). Control System Design Guide. Butterworth-Heinemann.

