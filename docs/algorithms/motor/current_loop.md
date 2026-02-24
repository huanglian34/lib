# 电流环控制 (Current Loop Control)

## 概述 (Overview)

电流环是FOC控制的内环，负责快速准确地跟踪电流指令。电流环通常采用PI控制器，在dq坐标系下分别控制d轴和q轴电流，实现磁通和转矩的解耦控制。

## 数学原理 (Mathematical Principles)

### 电机电压方程

在dq坐标系下，PMSM的电压方程为：

$$
u_d = R_s i_d + L_d \frac{di_d}{dt} - \omega_e L_q i_q
$$

$$
u_q = R_s i_q + L_q \frac{di_q}{dt} + \omega_e (L_d i_d + \psi_f)
$$

其中：
- $R_s$：定子电阻
- $L_d, L_q$：d轴和q轴电感
- $\omega_e$：电角速度
- $\psi_f$：永磁体磁链

### 解耦控制

为了实现d轴和q轴的独立控制，需要进行前馈解耦：

$$
u_d^* = u_d^{PI} - \omega_e L_q i_q
$$

$$
u_q^* = u_q^{PI} + \omega_e (L_d i_d + \psi_f)
$$

其中 $u_d^{PI}, u_q^{PI}$ 是PI控制器输出。

### PI控制器

$$
u^{PI}(k) = K_p e(k) + K_i \sum_{j=0}^{k} e(j) \Delta t
$$

其中：
- $e(k) = i_{ref}(k) - i_{fb}(k)$：电流误差
- $K_p$：比例增益
- $K_i$：积分增益

### 参数整定

使用对称最优法：

$$
K_p = \frac{L}{2T_s}
$$

$$
K_i = \frac{R_s}{2T_s}
$$

其中 $T_s$ 是采样周期。

## 算法步骤 (Algorithm Steps)

1. 采样三相电流 $i_a, i_b, i_c$
2. Clarke变换得到 $i_\alpha, i_\beta$
3. Park变换得到 $i_d, i_q$
4. 计算电流误差：$e_d = i_d^* - i_d$, $e_q = i_q^* - i_q$
5. PI控制器计算：$u_d^{PI}, u_q^{PI}$
6. 前馈解耦补偿：$u_d^*, u_q^*$
7. Park逆变换得到 $u_\alpha, u_\beta$
8. SVPWM调制输出

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $K_p$ | 比例增益 | 0.1 ~ 10 |
| $K_i$ | 积分增益 | 10 ~ 1000 |
| $T_s$ | 采样周期 | 50 ~ 100 μs |
| $i_{max}$ | 电流限幅 | 额定电流的1.5倍 |
| 带宽 | 电流环带宽 | 500 ~ 2000 Hz |

## 使用场景 (Use Cases)

- FOC矢量控制
- 转矩控制
- 电流限制保护
- 动态响应优化
- 高性能伺服系统

## 优缺点 (Pros and Cons)

**优点**：
- 响应速度快
- 控制精度高
- 实现转矩直接控制
- 过流保护方便

**缺点**：
- 需要准确的电机参数
- 对电流采样精度要求高
- 参数整定需要经验
- 解耦效果受参数影响

## 代码示例 (Code Example)

```c
#include <math.h>
#include <stdint.h>

typedef struct {
    float Kp;
    float Ki;
    float dt;
    float integral;
    float output_min;
    float output_max;
    float error_prev;
} PI_Controller_t;

typedef struct {
    PI_Controller_t pi_d;
    PI_Controller_t pi_q;
    float Rs;          // 定子电阻
    float Ld;          // d轴电感
    float Lq;          // q轴电感
    float psi_f;       // 永磁体磁链
    float we;          // 电角速度
    float id_ref;      // d轴电流指令
    float iq_ref;      // q轴电流指令
    float id_fb;       // d轴电流反馈
    float iq_fb;       // q轴电流反馈
    float ud;          // d轴电压输出
    float uq;          // q轴电压输出
} CurrentLoop_t;

/**
 * @brief 初始化PI控制器
 */
void PI_Init(PI_Controller_t *pi, float Kp, float Ki, float dt,
             float out_min, float out_max) {
    pi->Kp = Kp;
    pi->Ki = Ki;
    pi->dt = dt;
    pi->integral = 0.0f;
    pi->output_min = out_min;
    pi->output_max = out_max;
    pi->error_prev = 0.0f;
}

/**
 * @brief PI控制器更新
 */
float PI_Update(PI_Controller_t *pi, float error) {
    // 比例项
    float p_term = pi->Kp * error;
    
    // 积分项
    pi->integral += pi->Ki * error * pi->dt;
    
    // 积分限幅（抗饱和）
    float output = p_term + pi->integral;
    
    if (output > pi->output_max) {
        pi->integral = pi->output_max - p_term;
        output = pi->output_max;
    } else if (output < pi->output_min) {
        pi->integral = pi->output_min - p_term;
        output = pi->output_min;
    }
    
    return output;
}

/**
 * @brief 复位PI控制器
 */
void PI_Reset(PI_Controller_t *pi) {
    pi->integral = 0.0f;
    pi->error_prev = 0.0f;
}

/**
 * @brief 初始化电流环
 */
void CurrentLoop_Init(CurrentLoop_t *loop, float Rs, float Ld, float Lq,
                      float psi_f, float dt, float Vdc) {
    loop->Rs = Rs;
    loop->Ld = Ld;
    loop->Lq = Lq;
    loop->psi_f = psi_f;
    loop->we = 0.0f;
    
    // 使用对称最优法计算PI参数
    float Kp_d = Ld / (2.0f * dt);
    float Ki_d = Rs / (2.0f * dt);
    float Kp_q = Lq / (2.0f * dt);
    float Ki_q = Rs / (2.0f * dt);
    
    // 电压限幅（考虑直流母线电压）
    float V_max = Vdc / sqrtf(3.0f);
    
    PI_Init(&loop->pi_d, Kp_d, Ki_d, dt, -V_max, V_max);
    PI_Init(&loop->pi_q, Kp_q, Ki_q, dt, -V_max, V_max);
    
    loop->id_ref = 0.0f;
    loop->iq_ref = 0.0f;
    loop->id_fb = 0.0f;
    loop->iq_fb = 0.0f;
    loop->ud = 0.0f;
    loop->uq = 0.0f;
}

/**
 * @brief 电流环更新
 */
void CurrentLoop_Update(CurrentLoop_t *loop, float id_ref, float iq_ref,
                        float id_fb, float iq_fb, float we) {
    loop->id_ref = id_ref;
    loop->iq_ref = iq_ref;
    loop->id_fb = id_fb;
    loop->iq_fb = iq_fb;
    loop->we = we;
    
    // 计算电流误差
    float error_d = id_ref - id_fb;
    float error_q = iq_ref - iq_fb;
    
    // PI控制器
    float ud_pi = PI_Update(&loop->pi_d, error_d);
    float uq_pi = PI_Update(&loop->pi_q, error_q);
    
    // 前馈解耦
    float decoupling_d = -we * loop->Lq * iq_fb;
    float decoupling_q = we * (loop->Ld * id_fb + loop->psi_f);
    
    // 最终输出电压
    loop->ud = ud_pi + decoupling_d;
    loop->uq = uq_pi + decoupling_q;
}

/**
 * @brief 获取电压输出
 */
void CurrentLoop_GetOutput(CurrentLoop_t *loop, float *ud, float *uq) {
    *ud = loop->ud;
    *uq = loop->uq;
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    CurrentLoop_t current_loop;
    
    // 电机参数：Rs=0.5Ω, Ld=Lq=1mH, psi_f=0.01Wb
    // 控制周期：100μs, 直流母线：300V
    CurrentLoop_Init(&current_loop, 0.5f, 0.001f, 0.001f, 0.01f, 100e-6f, 300.0f);
    
    // 控制循环
    float id_ref = 0.0f;      // d轴电流指令（通常为0）
    float iq_ref = 10.0f;     // q轴电流指令（转矩电流）
    float id_fb = 0.0f;       // d轴电流反馈
    float iq_fb = 9.5f;       // q轴电流反馈
    float we = 100.0f;        // 电角速度 (rad/s)
    
    CurrentLoop_Update(&current_loop, id_ref, iq_ref, id_fb, iq_fb, we);
    
    float ud, uq;
    CurrentLoop_GetOutput(&current_loop, &ud, &uq);
    
    // ud, uq 送入Park逆变换和SVPWM
}
```

## 抗饱和积分 (Anti-Windup)

```c
/**
 * @brief 带抗饱和的PI控制器
 */
float PI_Update_AntiWindup(PI_Controller_t *pi, float error) {
    // 比例项
    float p_term = pi->Kp * error;
    
    // 积分项（暂不限幅）
    float i_term = pi->integral + pi->Ki * error * pi->dt;
    
    // 总输出
    float output = p_term + i_term;
    
    // 输出限幅
    if (output > pi->output_max) {
        output = pi->output_max;
    } else if (output < pi->output_min) {
        output = pi->output_min;
    } else {
        // 仅在未饱和时更新积分
        pi->integral = i_term;
    }
    
    return output;
}

/**
 * @brief 条件积分（Conditional Integration）
 */
float PI_Update_ConditionalIntegration(PI_Controller_t *pi, float error) {
    float p_term = pi->Kp * error;
    float output_temp = p_term + pi->integral;
    
    // 仅在未饱和时积分
    if ((output_temp < pi->output_max && output_temp > pi->output_min) ||
        (output_temp >= pi->output_max && error < 0) ||
        (output_temp <= pi->output_min && error > 0)) {
        pi->integral += pi->Ki * error * pi->dt;
    }
    
    float output = p_term + pi->integral;
    
    // 限幅
    if (output > pi->output_max) output = pi->output_max;
    if (output < pi->output_min) output = pi->output_min;
    
    return output;
}
```

## 电流限幅 (Current Limiting)

```c
/**
 * @brief 电流矢量限幅
 */
void CurrentLoop_Limit(float *id_ref, float *iq_ref, float I_max) {
    float i_mag = sqrtf((*id_ref) * (*id_ref) + (*iq_ref) * (*iq_ref));
    
    if (i_mag > I_max) {
        float scale = I_max / i_mag;
        *id_ref *= scale;
        *iq_ref *= scale;
    }
}

/**
 * @brief 优先保证q轴电流的限幅策略
 */
void CurrentLoop_Limit_PriorityQ(float *id_ref, float *iq_ref, float I_max) {
    // 先限制iq
    if (fabsf(*iq_ref) > I_max) {
        *iq_ref = (*iq_ref > 0) ? I_max : -I_max;
        *id_ref = 0.0f;
        return;
    }
    
    // 计算id的最大允许值
    float id_max = sqrtf(I_max * I_max - (*iq_ref) * (*iq_ref));
    
    if (fabsf(*id_ref) > id_max) {
        *id_ref = (*id_ref > 0) ? id_max : -id_max;
    }
}
```

## 电压限幅 (Voltage Limiting)

```c
/**
 * @brief 电压矢量限幅
 */
void CurrentLoop_VoltageLimit(float *ud, float *uq, float V_max) {
    float v_mag = sqrtf((*ud) * (*ud) + (*uq) * (*uq));
    
    if (v_mag > V_max) {
        float scale = V_max / v_mag;
        *ud *= scale;
        *uq *= scale;
    }
}
```

## 参数自整定 (Auto-Tuning)

```c
/**
 * @brief 基于电机参数的自动整定
 */
void CurrentLoop_AutoTune(CurrentLoop_t *loop, float bandwidth_hz) {
    // 期望带宽（rad/s）
    float wc = 2.0f * M_PI * bandwidth_hz;
    
    // d轴参数
    loop->pi_d.Kp = loop->Ld * wc;
    loop->pi_d.Ki = loop->Rs * wc;
    
    // q轴参数
    loop->pi_q.Kp = loop->Lq * wc;
    loop->pi_q.Ki = loop->Rs * wc;
}
```

## 性能指标 (Performance Metrics)

| 指标 | 说明 | 典型值 |
|------|------|--------|
| 上升时间 | 10%~90% | < 1ms |
| 超调量 | 最大超调 | < 5% |
| 稳态误差 | 跟踪误差 | < 1% |
| 带宽 | -3dB带宽 | 500~2000Hz |

## 参考文献 (References)

1. Harnefors, L., & Nee, H. P. (1998). Model-based current control of AC machines using the internal model control method. IEEE Transactions on Industry Applications, 34(1), 133-141.
2. Briz, F., Degner, M. W., & Lorenz, R. D. (2000). Analysis and design of current regulators using complex vectors. IEEE Transactions on Industry Applications, 36(3), 817-825.
3. 李华德, 李擎. (2016). 现代永磁同步电机控制原理及MATLAB仿真. 北京航空航天大学出版社.
4. Texas Instruments. (2015). Field Oriented Control of Permanent Magnet Synchronous Motors. Application Report SPRABQ2.

