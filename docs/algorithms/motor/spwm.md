# 正弦PWM (Sinusoidal PWM - SPWM)

## 概述 (Overview)

正弦PWM（SPWM）是最基本的PWM调制技术，通过将正弦调制波与三角载波比较产生PWM信号。SPWM实现简单，易于理解，广泛应用于电机驱动和逆变器控制。

## 数学原理 (Mathematical Principles)

### 调制原理

SPWM通过比较正弦调制波 $v_m(t)$ 与三角载波 $v_c(t)$ 产生PWM信号：

$$
v_m(t) = M \sin(\omega t)
$$

$$
v_c(t) = \text{triangular wave with frequency } f_c
$$

当 $v_m(t) > v_c(t)$ 时，输出高电平；否则输出低电平。

### 调制度

调制度定义为：

$$
M = \frac{V_m}{V_c}
$$

其中：
- $V_m$：调制波幅值
- $V_c$：载波幅值
- $0 \leq M \leq 1$：线性调制区

### 输出电压

基波幅值：

$$
V_1 = M \cdot \frac{V_{dc}}{2}
$$

线电压有效值：

$$
V_{line,rms} = \frac{M \cdot V_{dc}}{2\sqrt{2}}
$$

### 载波比

载波比定义为：

$$
N = \frac{f_c}{f_m}
$$

其中：
- $f_c$：载波频率（PWM频率）
- $f_m$：调制波频率（基波频率）

通常 $N \geq 21$ 且为奇数。

## 算法步骤 (Algorithm Steps)

1. 生成三相正弦调制波：$v_a, v_b, v_c$
2. 归一化到 $[-1, 1]$
3. 与三角载波比较
4. 生成PWM信号
5. 输出到逆变器桥臂

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $M$ | 调制度 | 0 ~ 1 |
| $f_c$ | 载波频率 | 10 ~ 20 kHz |
| $f_m$ | 调制波频率 | 50 ~ 500 Hz |
| $N$ | 载波比 | 21 ~ 99 |
| $V_{dc}$ | 直流母线电压 | 300 V |

## 使用场景 (Use Cases)

- 简单的电机驱动
- V/F控制
- 教学和原型开发
- 低成本应用
- 不需要高性能的场合

## 优缺点 (Pros and Cons)

**优点**：
- 实现简单
- 易于理解和调试
- 计算量小
- 硬件资源需求低

**缺点**：
- 直流电压利用率低（仅50%）
- 谐波含量较高
- 不如SVPWM高效
- 转矩脉动较大

## 代码示例 (Code Example)

```c
#include <math.h>
#include <stdint.h>

#define TWO_PI 6.283185307179586f

typedef struct {
    float frequency;      // 调制波频率 (Hz)
    float amplitude;      // 调制度 (0~1)
    float phase;          // 当前相位 (rad)
    float dt;             // 采样周期 (s)
    uint16_t pwm_period;  // PWM周期计数值
} SPWM_t;

/**
 * @brief 初始化SPWM
 * @param spwm SPWM结构体
 * @param freq 调制波频率
 * @param amp 调制度
 * @param pwm_freq PWM频率
 * @param pwm_period PWM定时器周期
 */
void SPWM_Init(SPWM_t *spwm, float freq, float amp, 
               float pwm_freq, uint16_t pwm_period) {
    spwm->frequency = freq;
    spwm->amplitude = amp;
    spwm->phase = 0.0f;
    spwm->dt = 1.0f / pwm_freq;
    spwm->pwm_period = pwm_period;
}

/**
 * @brief 更新SPWM输出
 * @param spwm SPWM结构体
 * @param ccr_a A相比较值（输出）
 * @param ccr_b B相比较值（输出）
 * @param ccr_c C相比较值（输出）
 */
void SPWM_Update(SPWM_t *spwm, uint16_t *ccr_a, 
                 uint16_t *ccr_b, uint16_t *ccr_c) {
    // 更新相位
    spwm->phase += TWO_PI * spwm->frequency * spwm->dt;
    if (spwm->phase >= TWO_PI) {
        spwm->phase -= TWO_PI;
    }
    
    // 计算三相正弦调制波
    float sin_a = spwm->amplitude * sinf(spwm->phase);
    float sin_b = spwm->amplitude * sinf(spwm->phase - TWO_PI / 3.0f);
    float sin_c = spwm->amplitude * sinf(spwm->phase + TWO_PI / 3.0f);
    
    // 转换为占空比 (0~1)
    float duty_a = 0.5f + 0.5f * sin_a;
    float duty_b = 0.5f + 0.5f * sin_b;
    float duty_c = 0.5f + 0.5f * sin_c;
    
    // 转换为比较值
    *ccr_a = (uint16_t)(duty_a * spwm->pwm_period);
    *ccr_b = (uint16_t)(duty_b * spwm->pwm_period);
    *ccr_c = (uint16_t)(duty_c * spwm->pwm_period);
}

/**
 * @brief 设置调制度
 */
void SPWM_SetAmplitude(SPWM_t *spwm, float amp) {
    if (amp > 1.0f) amp = 1.0f;
    if (amp < 0.0f) amp = 0.0f;
    spwm->amplitude = amp;
}

/**
 * @brief 设置频率
 */
void SPWM_SetFrequency(SPWM_t *spwm, float freq) {
    spwm->frequency = freq;
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    SPWM_t spwm;
    
    // 初始化：50Hz, 调制度0.8, PWM频率10kHz, 定时器周期1000
    SPWM_Init(&spwm, 50.0f, 0.8f, 10000.0f, 1000);
    
    uint16_t ccr_a, ccr_b, ccr_c;
    
    // 在PWM中断中调用
    while (1) {
        SPWM_Update(&spwm, &ccr_a, &ccr_b, &ccr_c);
        
        // 更新PWM寄存器
        // TIM1->CCR1 = ccr_a;
        // TIM1->CCR2 = ccr_b;
        // TIM1->CCR3 = ccr_c;
        
        // 延时等待下一个PWM周期
    }
}
```

## 三次谐波注入SPWM (Third Harmonic Injection)

通过注入三次谐波可以提高直流电压利用率约15%：

```c
/**
 * @brief 三次谐波注入SPWM
 */
void SPWM_ThirdHarmonic(SPWM_t *spwm, uint16_t *ccr_a, 
                        uint16_t *ccr_b, uint16_t *ccr_c) {
    // 更新相位
    spwm->phase += TWO_PI * spwm->frequency * spwm->dt;
    if (spwm->phase >= TWO_PI) {
        spwm->phase -= TWO_PI;
    }
    
    // 基波
    float sin_a = sinf(spwm->phase);
    float sin_b = sinf(spwm->phase - TWO_PI / 3.0f);
    float sin_c = sinf(spwm->phase + TWO_PI / 3.0f);
    
    // 三次谐波（幅值为基波的1/6）
    float sin_3rd = sinf(3.0f * spwm->phase) / 6.0f;
    
    // 注入三次谐波
    float mod_a = spwm->amplitude * (sin_a + sin_3rd);
    float mod_b = spwm->amplitude * (sin_b + sin_3rd);
    float mod_c = spwm->amplitude * (sin_c + sin_3rd);
    
    // 转换为占空比
    float duty_a = 0.5f + 0.5f * mod_a;
    float duty_b = 0.5f + 0.5f * mod_b;
    float duty_c = 0.5f + 0.5f * mod_c;
    
    // 限幅
    if (duty_a > 1.0f) duty_a = 1.0f;
    if (duty_a < 0.0f) duty_a = 0.0f;
    if (duty_b > 1.0f) duty_b = 1.0f;
    if (duty_b < 0.0f) duty_b = 0.0f;
    if (duty_c > 1.0f) duty_c = 1.0f;
    if (duty_c < 0.0f) duty_c = 0.0f;
    
    // 转换为比较值
    *ccr_a = (uint16_t)(duty_a * spwm->pwm_period);
    *ccr_b = (uint16_t)(duty_b * spwm->pwm_period);
    *ccr_c = (uint16_t)(duty_c * spwm->pwm_period);
}
```

## 查找表实现 (Lookup Table Implementation)

使用查找表可以避免实时计算三角函数：

```c
#define SIN_TABLE_SIZE 360

static float sin_table[SIN_TABLE_SIZE];

/**
 * @brief 初始化正弦查找表
 */
void SPWM_InitSinTable(void) {
    for (int i = 0; i < SIN_TABLE_SIZE; i++) {
        sin_table[i] = sinf(TWO_PI * i / SIN_TABLE_SIZE);
    }
}

/**
 * @brief 使用查找表的SPWM
 */
void SPWM_Update_LUT(SPWM_t *spwm, uint16_t *ccr_a, 
                     uint16_t *ccr_b, uint16_t *ccr_c) {
    // 更新相位（以度为单位）
    static float phase_deg = 0.0f;
    phase_deg += 360.0f * spwm->frequency * spwm->dt;
    if (phase_deg >= 360.0f) {
        phase_deg -= 360.0f;
    }
    
    // 计算索引
    int idx_a = (int)phase_deg;
    int idx_b = (idx_a + 120) % SIN_TABLE_SIZE;
    int idx_c = (idx_a + 240) % SIN_TABLE_SIZE;
    
    // 查表
    float sin_a = sin_table[idx_a];
    float sin_b = sin_table[idx_b];
    float sin_c = sin_table[idx_c];
    
    // 转换为占空比
    float duty_a = 0.5f + 0.5f * spwm->amplitude * sin_a;
    float duty_b = 0.5f + 0.5f * spwm->amplitude * sin_b;
    float duty_c = 0.5f + 0.5f * spwm->amplitude * sin_c;
    
    // 转换为比较值
    *ccr_a = (uint16_t)(duty_a * spwm->pwm_period);
    *ccr_b = (uint16_t)(duty_b * spwm->pwm_period);
    *ccr_c = (uint16_t)(duty_c * spwm->pwm_period);
}
```

## 定点实现 (Fixed-Point Implementation)

```c
#include <stdint.h>

#define Q15_MAX 32767

// Q15格式正弦表
static int16_t sin_table_q15[360];

/**
 * @brief 初始化Q15正弦表
 */
void SPWM_InitSinTable_Q15(void) {
    for (int i = 0; i < 360; i++) {
        sin_table_q15[i] = (int16_t)(sinf(TWO_PI * i / 360.0f) * Q15_MAX);
    }
}

/**
 * @brief Q15定点SPWM
 */
void SPWM_Update_Q15(uint16_t phase_deg, int16_t amplitude_q15,
                     uint16_t pwm_period,
                     uint16_t *ccr_a, uint16_t *ccr_b, uint16_t *ccr_c) {
    // 获取三相索引
    uint16_t idx_a = phase_deg % 360;
    uint16_t idx_b = (phase_deg + 120) % 360;
    uint16_t idx_c = (phase_deg + 240) % 360;
    
    // 查表并乘以调制度
    int32_t sin_a = ((int32_t)sin_table_q15[idx_a] * amplitude_q15) >> 15;
    int32_t sin_b = ((int32_t)sin_table_q15[idx_b] * amplitude_q15) >> 15;
    int32_t sin_c = ((int32_t)sin_table_q15[idx_c] * amplitude_q15) >> 15;
    
    // 转换为占空比 (0 ~ pwm_period)
    *ccr_a = (uint16_t)((sin_a + Q15_MAX) * pwm_period / (2 * Q15_MAX));
    *ccr_b = (uint16_t)((sin_b + Q15_MAX) * pwm_period / (2 * Q15_MAX));
    *ccr_c = (uint16_t)((sin_c + Q15_MAX) * pwm_period / (2 * Q15_MAX));
}
```

## 过调制 (Overmodulation)

当 $M > 1$ 时进入过调制区：

```c
/**
 * @brief 过调制SPWM
 */
void SPWM_Overmodulation(SPWM_t *spwm, uint16_t *ccr_a, 
                         uint16_t *ccr_b, uint16_t *ccr_c) {
    // 允许调制度大于1
    float amp = spwm->amplitude;
    if (amp > 1.27f) amp = 1.27f;  // 方波极限
    
    // 计算调制波
    float sin_a = amp * sinf(spwm->phase);
    float sin_b = amp * sinf(spwm->phase - TWO_PI / 3.0f);
    float sin_c = amp * sinf(spwm->phase + TWO_PI / 3.0f);
    
    // 限幅到[-1, 1]
    if (sin_a > 1.0f) sin_a = 1.0f;
    if (sin_a < -1.0f) sin_a = -1.0f;
    if (sin_b > 1.0f) sin_b = 1.0f;
    if (sin_b < -1.0f) sin_b = -1.0f;
    if (sin_c > 1.0f) sin_c = 1.0f;
    if (sin_c < -1.0f) sin_c = -1.0f;
    
    // 转换为占空比
    float duty_a = 0.5f + 0.5f * sin_a;
    float duty_b = 0.5f + 0.5f * sin_b;
    float duty_c = 0.5f + 0.5f * sin_c;
    
    *ccr_a = (uint16_t)(duty_a * spwm->pwm_period);
    *ccr_b = (uint16_t)(duty_b * spwm->pwm_period);
    *ccr_c = (uint16_t)(duty_c * spwm->pwm_period);
    
    spwm->phase += TWO_PI * spwm->frequency * spwm->dt;
    if (spwm->phase >= TWO_PI) spwm->phase -= TWO_PI;
}
```

## 性能对比 (Performance Comparison)

| 特性 | SPWM | 三次谐波SPWM | SVPWM |
|------|------|--------------|-------|
| 电压利用率 | 50% | 57.7% | 57.7% |
| 实现复杂度 | 低 | 中 | 高 |
| 计算量 | 小 | 中 | 大 |
| 谐波含量 | 高 | 中 | 低 |

## 参考文献 (References)

1. Mohan, N., Undeland, T. M., & Robbins, W. P. (2003). Power Electronics: Converters, Applications, and Design. John Wiley & Sons.
2. Holmes, D. G., & Lipo, T. A. (2003). Pulse Width Modulation for Power Converters. IEEE Press.
3. 王兆安, 刘进军. (2015). 电力电子技术(第5版). 机械工业出版社.
4. Texas Instruments. (2016). Sinusoidal Control of PMSM Motors. Application Report SPRABQ8.

