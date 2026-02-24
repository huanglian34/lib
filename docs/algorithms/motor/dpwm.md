# 不连续PWM (Discontinuous PWM - DPWM)

## 概述 (Overview)

不连续PWM（DPWM）是一种优化的PWM调制技术，通过在每个PWM周期内钳位一相到直流母线的正极或负极，减少开关次数，从而降低开关损耗。DPWM特别适用于高速运行和高功率应用。

## 数学原理 (Mathematical Principles)

### 基本原理

DPWM在每个PWM周期内选择一相进行钳位（不开关），使该相保持在高电平或低电平，从而减少1/3的开关次数。

### DPWM类型

**DPWM1**：钳位最大相
$$
V_{clamp} = \max(V_a, V_b, V_c)
$$

**DPWM2**：钳位最小相
$$
V_{clamp} = \min(V_a, V_b, V_c)
$$

**DPWM3**：交替钳位最大和最小相
$$
V_{clamp} = 
\begin{cases}
\max(V_a, V_b, V_c), & 0° \leq \theta < 60° \\
\min(V_a, V_b, V_c), & 60° \leq \theta < 120° \\
\vdots
\end{cases}
$$

### 钳位注入

通过注入共模电压实现钳位：

$$
V_{offset} = -V_{clamp}
$$

$$
V_a' = V_a + V_{offset}
$$
$$
V_b' = V_b + V_{offset}
$$
$$
V_c' = V_c + V_{offset}
$$

### 开关损耗降低

相比SVPWM，DPWM可降低开关损耗约 **33%**（理论值）。

## 算法步骤 (Algorithm Steps)

1. 计算三相参考电压 $V_a, V_b, V_c$
2. 根据DPWM类型确定钳位相
3. 计算钳位偏移量 $V_{offset}$
4. 应用偏移量得到修正后的电压
5. 转换为PWM占空比
6. 输出PWM信号

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| DPWM类型 | DPWM1/2/3 | DPWM3（常用） |
| $V_{dc}$ | 直流母线电压 | 300V |
| $f_{PWM}$ | PWM频率 | 10~20kHz |
| 钳位时间 | 每相钳位时间 | 60° |

## 使用场景 (Use Cases)

- 高速电机运行
- 高功率应用
- 降低开关损耗
- 提高效率
- 电动汽车驱动

## 优缺点 (Pros and Cons)

**优点**：
- 开关损耗降低33%
- 效率提高
- 温升降低
- 适合高速运行

**缺点**：
- 电流谐波略高于SVPWM
- 转矩脉动略大
- 低速性能不如SVPWM
- 实现稍复杂

## 代码示例 (Code Example)

```c
#include <math.h>
#include <stdint.h>

typedef enum {
    DPWM_TYPE1 = 1,  // 钳位最大相
    DPWM_TYPE2 = 2,  // 钳位最小相
    DPWM_TYPE3 = 3   // 交替钳位
} DPWM_Type_t;

typedef struct {
    DPWM_Type_t type;
    float Vdc;
    uint16_t pwm_period;
    float sector_angle;  // 当前扇区角度
} DPWM_t;

/**
 * @brief 查找最大值
 */
static inline float max3(float a, float b, float c) {
    float max_val = a;
    if (b > max_val) max_val = b;
    if (c > max_val) max_val = c;
    return max_val;
}

/**
 * @brief 查找最小值
 */
static inline float min3(float a, float b, float c) {
    float min_val = a;
    if (b < min_val) min_val = b;
    if (c < min_val) min_val = c;
    return min_val;
}

/**
 * @brief DPWM1 - 钳位最大相
 */
void DPWM1_Modulate(float Va, float Vb, float Vc, float Vdc,
                    float *Va_out, float *Vb_out, float *Vc_out) {
    float Vmax = max3(Va, Vb, Vc);
    float Voffset = Vdc / 2.0f - Vmax;
    
    *Va_out = Va + Voffset;
    *Vb_out = Vb + Voffset;
    *Vc_out = Vc + Voffset;
}

/**
 * @brief DPWM2 - 钳位最小相
 */
void DPWM2_Modulate(float Va, float Vb, float Vc, float Vdc,
                    float *Va_out, float *Vb_out, float *Vc_out) {
    float Vmin = min3(Va, Vb, Vc);
    float Voffset = -Vdc / 2.0f - Vmin;
    
    *Va_out = Va + Voffset;
    *Vb_out = Vb + Voffset;
    *Vc_out = Vc + Voffset;
}

/**
 * @brief DPWM3 - 交替钳位
 */
void DPWM3_Modulate(float Va, float Vb, float Vc, float Vdc, float theta,
                    float *Va_out, float *Vb_out, float *Vc_out) {
    // 归一化角度到[0, 2π)
    while (theta < 0) theta += 2.0f * M_PI;
    while (theta >= 2.0f * M_PI) theta -= 2.0f * M_PI;
    
    // 转换为度
    float theta_deg = theta * 180.0f / M_PI;
    
    float Voffset;
    int sector = (int)(theta_deg / 60.0f);
    
    // 根据扇区选择钳位策略
    if (sector % 2 == 0) {
        // 偶数扇区：钳位最大相
        float Vmax = max3(Va, Vb, Vc);
        Voffset = Vdc / 2.0f - Vmax;
    } else {
        // 奇数扇区：钳位最小相
        float Vmin = min3(Va, Vb, Vc);
        Voffset = -Vdc / 2.0f - Vmin;
    }
    
    *Va_out = Va + Voffset;
    *Vb_out = Vb + Voffset;
    *Vc_out = Vc + Voffset;
}

/**
 * @brief DPWM通用接口
 */
void DPWM_Update(DPWM_t *dpwm, float Va, float Vb, float Vc, float theta,
                 uint16_t *ccr_a, uint16_t *ccr_b, uint16_t *ccr_c) {
    float Va_mod, Vb_mod, Vc_mod;
    
    switch (dpwm->type) {
        case DPWM_TYPE1:
            DPWM1_Modulate(Va, Vb, Vc, dpwm->Vdc, &Va_mod, &Vb_mod, &Vc_mod);
            break;
            
        case DPWM_TYPE2:
            DPWM2_Modulate(Va, Vb, Vc, dpwm->Vdc, &Va_mod, &Vb_mod, &Vc_mod);
            break;
            
        case DPWM_TYPE3:
            DPWM3_Modulate(Va, Vb, Vc, dpwm->Vdc, theta, &Va_mod, &Vb_mod, &Vc_mod);
            break;
            
        default:
            Va_mod = Va;
            Vb_mod = Vb;
            Vc_mod = Vc;
            break;
    }
    
    // 转换为占空比 [0, 1]
    float duty_a = Va_mod / dpwm->Vdc;
    float duty_b = Vb_mod / dpwm->Vdc;
    float duty_c = Vc_mod / dpwm->Vdc;
    
    // 限幅
    if (duty_a > 1.0f) duty_a = 1.0f;
    if (duty_a < 0.0f) duty_a = 0.0f;
    if (duty_b > 1.0f) duty_b = 1.0f;
    if (duty_b < 0.0f) duty_b = 0.0f;
    if (duty_c > 1.0f) duty_c = 1.0f;
    if (duty_c < 0.0f) duty_c = 0.0f;
    
    // 转换为PWM比较值
    *ccr_a = (uint16_t)(duty_a * dpwm->pwm_period);
    *ccr_b = (uint16_t)(duty_b * dpwm->pwm_period);
    *ccr_c = (uint16_t)(duty_c * dpwm->pwm_period);
}

/**
 * @brief 初始化DPWM
 */
void DPWM_Init(DPWM_t *dpwm, DPWM_Type_t type, float Vdc, uint16_t pwm_period) {
    dpwm->type = type;
    dpwm->Vdc = Vdc;
    dpwm->pwm_period = pwm_period;
    dpwm->sector_angle = 0.0f;
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    DPWM_t dpwm;
    DPWM_Init(&dpwm, DPWM_TYPE3, 300.0f, 1000);
    
    // 三相参考电压（来自Park逆变换）
    float Va = 100.0f;
    float Vb = -50.0f;
    float Vc = -50.0f;
    float theta = 0.5f;  // 电角度
    
    uint16_t ccr_a, ccr_b, ccr_c;
    DPWM_Update(&dpwm, Va, Vb, Vc, theta, &ccr_a, &ccr_b, &ccr_c);
    
    // 更新PWM寄存器
    // TIM1->CCR1 = ccr_a;
    // TIM1->CCR2 = ccr_b;
    // TIM1->CCR3 = ccr_c;
}
```

## 与SVPWM结合 (Combined with SVPWM)

可以将DPWM应用于SVPWM的输出：

```c
/**
 * @brief SVPWM + DPWM混合调制
 */
void SVPWM_DPWM_Hybrid(float Valpha, float Vbeta, float Vdc, float theta,
                       DPWM_Type_t dpwm_type,
                       uint16_t pwm_period,
                       uint16_t *ccr_a, uint16_t *ccr_b, uint16_t *ccr_c) {
    // 1. Park逆变换得到三相电压
    float cos_theta = cosf(theta);
    float sin_theta = sinf(theta);
    
    // 假设Vd, Vq已知，这里简化处理
    // 实际应用中从控制器输出获取
    
    // 2. 归一化到[-Vdc/2, Vdc/2]
    float Va = Valpha;
    float Vb = -0.5f * Valpha + 0.866f * Vbeta;
    float Vc = -0.5f * Valpha - 0.866f * Vbeta;
    
    // 3. 应用DPWM调制
    float Va_mod, Vb_mod, Vc_mod;
    
    if (dpwm_type == DPWM_TYPE3) {
        DPWM3_Modulate(Va, Vb, Vc, Vdc, theta, &Va_mod, &Vb_mod, &Vc_mod);
    } else if (dpwm_type == DPWM_TYPE1) {
        DPWM1_Modulate(Va, Vb, Vc, Vdc, &Va_mod, &Vb_mod, &Vc_mod);
    } else {
        DPWM2_Modulate(Va, Vb, Vc, Vdc, &Va_mod, &Vb_mod, &Vc_mod);
    }
    
    // 4. 转换为PWM占空比
    float duty_a = Va_mod / Vdc;
    float duty_b = Vb_mod / Vdc;
    float duty_c = Vc_mod / Vdc;
    
    // 限幅
    if (duty_a > 1.0f) duty_a = 1.0f;
    if (duty_a < 0.0f) duty_a = 0.0f;
    if (duty_b > 1.0f) duty_b = 1.0f;
    if (duty_b < 0.0f) duty_b = 0.0f;
    if (duty_c > 1.0f) duty_c = 1.0f;
    if (duty_c < 0.0f) duty_c = 0.0f;
    
    *ccr_a = (uint16_t)(duty_a * pwm_period);
    *ccr_b = (uint16_t)(duty_b * pwm_period);
    *ccr_c = (uint16_t)(duty_c * pwm_period);
}
```

## 自适应DPWM (Adaptive DPWM)

根据运行条件自动选择DPWM类型：

```c
/**
 * @brief 自适应DPWM选择
 */
DPWM_Type_t DPWM_AdaptiveSelect(float speed, float torque) {
    // 低速：使用SVPWM（更好的性能）
    if (fabsf(speed) < 1000.0f) {
        return DPWM_TYPE3;  // 或返回标志使用SVPWM
    }
    
    // 中速：DPWM3
    if (fabsf(speed) < 3000.0f) {
        return DPWM_TYPE3;
    }
    
    // 高速：根据转矩选择
    if (torque > 0) {
        return DPWM_TYPE1;  // 正转矩
    } else {
        return DPWM_TYPE2;  // 负转矩
    }
}
```

## 开关损耗分析 (Switching Loss Analysis)

```c
/**
 * @brief 估算开关损耗
 */
typedef struct {
    float Eon;   // 开通损耗能量 (J)
    float Eoff;  // 关断损耗能量 (J)
    float fsw;   // 开关频率 (Hz)
} SwitchingLoss_t;

float Calculate_SwitchingLoss_SVPWM(SwitchingLoss_t *loss) {
    // SVPWM：每个周期6次开关（3相×2）
    return 6.0f * (loss->Eon + loss->Eoff) * loss->fsw;
}

float Calculate_SwitchingLoss_DPWM(SwitchingLoss_t *loss) {
    // DPWM：每个周期4次开关（2相×2）
    return 4.0f * (loss->Eon + loss->Eoff) * loss->fsw;
}

float Calculate_Loss_Reduction(SwitchingLoss_t *loss) {
    float loss_svpwm = Calculate_SwitchingLoss_SVPWM(loss);
    float loss_dpwm = Calculate_SwitchingLoss_DPWM(loss);
    return (loss_svpwm - loss_dpwm) / loss_svpwm * 100.0f;  // 百分比
}
```

## 性能对比 (Performance Comparison)

| 特性 | SVPWM | DPWM1 | DPWM2 | DPWM3 |
|------|-------|-------|-------|-------|
| 开关次数 | 6/周期 | 4/周期 | 4/周期 | 4/周期 |
| 开关损耗 | 100% | 67% | 67% | 67% |
| 电流THD | 低 | 中 | 中 | 中 |
| 转矩脉动 | 小 | 中 | 中 | 中 |
| 低速性能 | 优 | 良 | 良 | 良 |
| 高速性能 | 良 | 优 | 优 | 优 |

## 参考文献 (References)

1. Hava, A. M., Kerkman, R. J., & Lipo, T. A. (1999). Simple analytical and graphical methods for carrier-based PWM-VSI drives. IEEE Transactions on Power Electronics, 14(1), 49-61.
2. Depenbrock, M. (1988). Pulse width control of a 3-phase inverter with nonsinusoidal phase voltages. Proceedings of IEEE ISPC, 399-403.
3. Holtz, J., Lotzkat, W., & Khambadkone, A. M. (1993). On continuous control of PWM inverters in the overmodulation range. IEEE Transactions on Power Electronics, 8(4), 546-553.
4. 李华德, 李擎. (2016). 现代永磁同步电机控制原理及MATLAB仿真. 北京航空航天大学出版社.

