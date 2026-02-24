# 空间矢量PWM (Space Vector PWM - SVPWM)

## 概述 (Overview)

空间矢量PWM（SVPWM）是一种先进的PWM调制技术，通过合成空间电压矢量来控制三相逆变器。相比SPWM，SVPWM具有更高的直流电压利用率（提高15.5%）和更低的谐波含量。

## 数学原理 (Mathematical Principles)

### 基本电压矢量

三相逆变器有8个基本电压矢量（包括2个零矢量）：

$$
V_k = \frac{2}{3}V_{dc}e^{j(k-1)\pi/3}, \quad k = 1,2,3,4,5,6
$$

$$
V_0 = V_7 = 0
$$

其中：
- $V_1$ ~ $V_6$：有效矢量（对应6个扇区）
- $V_0, V_7$：零矢量

### 矢量合成

目标电压矢量 $V_{ref}$ 由相邻两个有效矢量和零矢量合成：

$$
V_{ref} \cdot T_s = V_x \cdot T_x + V_y \cdot T_y + V_0 \cdot T_0
$$

其中：
- $T_s$：PWM周期
- $T_x, T_y$：相邻有效矢量作用时间
- $T_0 = T_s - T_x - T_y$：零矢量作用时间

### 扇区判断

根据 $V_\alpha, V_\beta$ 判断所在扇区（1~6）：

$$
\text{Sector} = 
\begin{cases}
1, & V_\beta > 0, V_\alpha > \frac{V_\beta}{\sqrt{3}} \\
2, & V_\beta > 0, V_\alpha < -\frac{V_\beta}{\sqrt{3}} \\
3, & V_\beta > 0, V_\alpha < \frac{V_\beta}{\sqrt{3}}, V_\alpha > -\frac{V_\beta}{\sqrt{3}} \\
\vdots
\end{cases}
$$

### 作用时间计算

以扇区1为例（$V_x = V_1, V_y = V_2$）：

$$
T_1 = T_s \cdot m \cdot \sin(60° - \theta)
$$

$$
T_2 = T_s \cdot m \cdot \sin(\theta)
$$

$$
T_0 = T_s - T_1 - T_2
$$

其中：
- $m = \frac{|V_{ref}|}{V_{dc}/\sqrt{3}}$：调制度
- $\theta$：矢量在扇区内的角度

### 直流电压利用率

SVPWM的最大线电压幅值：

$$
V_{line,max} = \frac{V_{dc}}{\sqrt{3}} \approx 0.577 V_{dc}
$$

相比SPWM的 $0.5 V_{dc}$，提高了 **15.5%**。

## 算法步骤 (Algorithm Steps)

1. **坐标变换**：将 $V_d, V_q$ 通过Park逆变换得到 $V_\alpha, V_\beta$
2. **扇区判断**：确定 $V_{ref}$ 所在扇区（1~6）
3. **时间计算**：计算 $T_x, T_y, T_0$
4. **七段式排列**：按 $T_0/4 - T_x/2 - T_y/2 - T_0/2 - T_y/2 - T_x/2 - T_0/4$ 排列
5. **比较值计算**：计算三相PWM比较值
6. **输出PWM**：更新定时器比较寄存器

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $V_{dc}$ | 直流母线电压 | 300V |
| $T_s$ | PWM周期 | 50μs (20kHz) |
| $V_\alpha, V_\beta$ | 参考电压 | 计算得出 |
| 调制度 $m$ | 0 ~ 1 | < 0.907 |
| 死区时间 | 防止桥臂直通 | 1~2μs |

## 使用场景 (Use Cases)

- 永磁同步电机FOC控制
- 异步电机矢量控制
- 有源电力滤波器
- UPS不间断电源
- 电动汽车驱动系统

## 优缺点 (Pros and Cons)

**优点**：
- 直流电压利用率高（提高15.5%）
- 谐波含量低
- 转矩脉动小
- 开关损耗可优化

**缺点**：
- 算法复杂度高
- 计算量大
- 需要较快的MCU
- 实现难度较大

## 代码示例 (Code Example)

```c
#include <math.h>
#include <stdint.h>

#define SQRT3 1.732050807568877f
#define SQRT3_INV 0.577350269189626f
#define ONE_BY_SQRT3 SQRT3_INV

typedef struct {
    float Valpha;
    float Vbeta;
    float Vdc;
    float Ts;
    uint8_t sector;
    float T1, T2, T0;
    float Ta, Tb, Tc;  // 三相占空比时间
} SVPWM_t;

/**
 * @brief 扇区判断
 * @param Valpha α轴电压
 * @param Vbeta β轴电压
 * @return 扇区号（1~6）
 */
uint8_t SVPWM_GetSector(float Valpha, float Vbeta) {
    uint8_t sector = 0;
    
    // 使用三个判断变量
    float A = Vbeta;
    float B = -0.5f * Vbeta + SQRT3_INV * 1.5f * Valpha;
    float C = -0.5f * Vbeta - SQRT3_INV * 1.5f * Valpha;
    
    if (A > 0) sector |= 0x01;
    if (B > 0) sector |= 0x02;
    if (C > 0) sector |= 0x04;
    
    // 查找表法
    const uint8_t sector_table[8] = {0, 2, 6, 1, 4, 3, 5, 0};
    return sector_table[sector];
}

/**
 * @brief 计算矢量作用时间
 * @param svpwm SVPWM结构体
 */
void SVPWM_CalcTime(SVPWM_t *svpwm) {
    float Valpha = svpwm->Valpha;
    float Vbeta = svpwm->Vbeta;
    float Vdc = svpwm->Vdc;
    float Ts = svpwm->Ts;
    
    // 归一化电压
    float Vref = sqrtf(Valpha * Valpha + Vbeta * Vbeta);
    float angle = atan2f(Vbeta, Valpha);
    
    // 确保角度在[0, 2π)
    if (angle < 0) angle += 2.0f * M_PI;
    
    // 获取扇区
    svpwm->sector = SVPWM_GetSector(Valpha, Vbeta);
    
    // 计算扇区内角度
    float theta = angle - (svpwm->sector - 1) * M_PI / 3.0f;
    
    // 调制度
    float m = Vref / (Vdc * ONE_BY_SQRT3);
    
    // 过调制保护
    if (m > 0.907f) m = 0.907f;
    
    // 计算作用时间
    svpwm->T1 = Ts * m * sinf(M_PI / 3.0f - theta);
    svpwm->T2 = Ts * m * sinf(theta);
    svpwm->T0 = Ts - svpwm->T1 - svpwm->T2;
    
    // 防止负值
    if (svpwm->T0 < 0) svpwm->T0 = 0;
}

/**
 * @brief 七段式PWM排列
 * @param svpwm SVPWM结构体
 */
void SVPWM_CalcDutyCycle(SVPWM_t *svpwm) {
    float T0_4 = svpwm->T0 / 4.0f;
    float T1_2 = svpwm->T1 / 2.0f;
    float T2_2 = svpwm->T2 / 2.0f;
    
    switch (svpwm->sector) {
        case 1:  // V1-V2
            svpwm->Ta = T0_4 + T1_2 + T2_2;
            svpwm->Tb = T0_4 + T2_2;
            svpwm->Tc = T0_4;
            break;
            
        case 2:  // V2-V3
            svpwm->Ta = T0_4 + T1_2;
            svpwm->Tb = T0_4 + T1_2 + T2_2;
            svpwm->Tc = T0_4;
            break;
            
        case 3:  // V3-V4
            svpwm->Ta = T0_4;
            svpwm->Tb = T0_4 + T1_2 + T2_2;
            svpwm->Tc = T0_4 + T2_2;
            break;
            
        case 4:  // V4-V5
            svpwm->Ta = T0_4;
            svpwm->Tb = T0_4 + T1_2;
            svpwm->Tc = T0_4 + T1_2 + T2_2;
            break;
            
        case 5:  // V5-V6
            svpwm->Ta = T0_4 + T2_2;
            svpwm->Tb = T0_4;
            svpwm->Tc = T0_4 + T1_2 + T2_2;
            break;
            
        case 6:  // V6-V1
            svpwm->Ta = T0_4 + T1_2 + T2_2;
            svpwm->Tb = T0_4;
            svpwm->Tc = T0_4 + T1_2;
            break;
            
        default:
            svpwm->Ta = svpwm->Tb = svpwm->Tc = svpwm->Ts / 2.0f;
            break;
    }
}

/**
 * @brief SVPWM主函数
 * @param Valpha α轴电压
 * @param Vbeta β轴电压
 * @param Vdc 直流母线电压
 * @param Ts PWM周期
 * @param Ta A相占空比时间（输出）
 * @param Tb B相占空比时间（输出）
 * @param Tc C相占空比时间（输出）
 */
void SVPWM_Update(float Valpha, float Vbeta, float Vdc, float Ts,
                  float *Ta, float *Tb, float *Tc) {
    SVPWM_t svpwm;
    svpwm.Valpha = Valpha;
    svpwm.Vbeta = Vbeta;
    svpwm.Vdc = Vdc;
    svpwm.Ts = Ts;
    
    SVPWM_CalcTime(&svpwm);
    SVPWM_CalcDutyCycle(&svpwm);
    
    *Ta = svpwm.Ta;
    *Tb = svpwm.Tb;
    *Tc = svpwm.Tc;
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    float Vdc = 300.0f;      // 直流母线电压
    float Ts = 50e-6f;       // PWM周期 50μs
    float Valpha = 100.0f;   // α轴电压
    float Vbeta = 50.0f;     // β轴电压
    
    float Ta, Tb, Tc;
    SVPWM_Update(Valpha, Vbeta, Vdc, Ts, &Ta, &Tb, &Tc);
    
    // 转换为PWM比较值（假设定时器计数到1000）
    uint16_t PWM_PERIOD = 1000;
    uint16_t ccr_a = (uint16_t)(Ta / Ts * PWM_PERIOD);
    uint16_t ccr_b = (uint16_t)(Tb / Ts * PWM_PERIOD);
    uint16_t ccr_c = (uint16_t)(Tc / Ts * PWM_PERIOD);
    
    // 更新PWM寄存器
    // TIM1->CCR1 = ccr_a;
    // TIM1->CCR2 = ccr_b;
    // TIM1->CCR3 = ccr_c;
}
```

## 优化实现 (Optimized Implementation)

```c
/**
 * @brief 快速扇区判断（无浮点运算）
 */
uint8_t SVPWM_GetSector_Fast(int32_t Valpha, int32_t Vbeta) {
    uint8_t sector = 0;
    
    // 使用定点数运算
    int32_t A = Vbeta;
    int32_t B = (-Vbeta + SQRT3 * Valpha) / 2;  // 预计算SQRT3
    int32_t C = (-Vbeta - SQRT3 * Valpha) / 2;
    
    if (A > 0) sector |= 0x01;
    if (B > 0) sector |= 0x02;
    if (C > 0) sector |= 0x04;
    
    const uint8_t sector_table[8] = {0, 2, 6, 1, 4, 3, 5, 0};
    return sector_table[sector];
}

/**
 * @brief 简化的SVPWM（避免三角函数）
 */
void SVPWM_Fast(float Valpha, float Vbeta, float Vdc, float Ts,
                float *Ta, float *Tb, float *Tc) {
    // 获取扇区
    uint8_t sector = SVPWM_GetSector(Valpha, Vbeta);
    
    // 归一化
    float X = Vbeta / Vdc;
    float Y = (SQRT3 * Valpha + Vbeta) / (2.0f * Vdc);
    float Z = (-SQRT3 * Valpha + Vbeta) / (2.0f * Vdc);
    
    float T1, T2, T0;
    
    switch (sector) {
        case 1:
            T1 = -Z * Ts;
            T2 = X * Ts;
            break;
        case 2:
            T1 = Y * Ts;
            T2 = -X * Ts;
            break;
        case 3:
            T1 = Z * Ts;
            T2 = -Y * Ts;
            break;
        case 4:
            T1 = -X * Ts;
            T2 = Z * Ts;
            break;
        case 5:
            T1 = X * Ts;
            T2 = -Z * Ts;
            break;
        case 6:
            T1 = -Y * Ts;
            T2 = Y * Ts;
            break;
        default:
            T1 = T2 = 0;
            break;
    }
    
    T0 = Ts - T1 - T2;
    if (T0 < 0) T0 = 0;
    
    // 七段式排列
    float T0_4 = T0 / 4.0f;
    float T1_2 = T1 / 2.0f;
    float T2_2 = T2 / 2.0f;
    
    switch (sector) {
        case 1:
            *Ta = T0_4 + T1_2 + T2_2;
            *Tb = T0_4 + T2_2;
            *Tc = T0_4;
            break;
        case 2:
            *Ta = T0_4 + T1_2;
            *Tb = T0_4 + T1_2 + T2_2;
            *Tc = T0_4;
            break;
        case 3:
            *Ta = T0_4;
            *Tb = T0_4 + T1_2 + T2_2;
            *Tc = T0_4 + T2_2;
            break;
        case 4:
            *Ta = T0_4;
            *Tb = T0_4 + T1_2;
            *Tc = T0_4 + T1_2 + T2_2;
            break;
        case 5:
            *Ta = T0_4 + T2_2;
            *Tb = T0_4;
            *Tc = T0_4 + T1_2 + T2_2;
            break;
        case 6:
            *Ta = T0_4 + T1_2 + T2_2;
            *Tb = T0_4;
            *Tc = T0_4 + T1_2;
            break;
    }
}
```

## 过调制处理 (Overmodulation)

当调制度 $m > 0.907$ 时，进入过调制区：

```c
void SVPWM_Overmodulation(SVPWM_t *svpwm) {
    float m = sqrtf(svpwm->Valpha * svpwm->Valpha + 
                    svpwm->Vbeta * svpwm->Vbeta) / 
              (svpwm->Vdc * ONE_BY_SQRT3);
    
    if (m > 0.907f) {
        // 限幅到六边形边界
        float scale = 0.907f / m;
        svpwm->Valpha *= scale;
        svpwm->Vbeta *= scale;
    }
}
```

## 参考文献 (References)

1. Van Der Broeck, H. W., Skudelny, H. C., & Stanke, G. V. (1988). Analysis and realization of a pulsewidth modulator based on voltage space vectors. IEEE Transactions on Industry Applications, 24(1), 142-150.
2. Holtz, J. (1992). Pulsewidth modulation-a survey. IEEE Transactions on Industrial Electronics, 39(5), 410-420.
3. 李华德, 李擎. (2016). 现代永磁同步电机控制原理及MATLAB仿真. 北京航空航天大学出版社.
4. Texas Instruments. (2013). Field Orientated Control of 3-Phase AC-Motors. Literature Number: BPRA073.

