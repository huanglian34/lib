# Park变换 (Park Transform)

## 概述 (Overview)

Park变换（也称为dq变换）是将两相静止坐标系（αβ）转换为两相旋转坐标系（dq）的变换。它是FOC控制的核心，将交流量转换为直流量，极大简化了控制器设计。

## 数学原理 (Mathematical Principles)

### 正变换 (Forward Transform)

将静止坐标系下的 $i_\alpha, i_\beta$ 转换为旋转坐标系下的 $i_d, i_q$：

$$
\begin{bmatrix}
i_d \\
i_q
\end{bmatrix}
=
\begin{bmatrix}
\cos\theta & \sin\theta \\
-\sin\theta & \cos\theta
\end{bmatrix}
\begin{bmatrix}
i_\alpha \\
i_\beta
\end{bmatrix}
$$

展开形式：

$$
i_d = i_\alpha \cos\theta + i_\beta \sin\theta
$$

$$
i_q = -i_\alpha \sin\theta + i_\beta \cos\theta
$$

其中 $\theta$ 是转子电角度或磁场角度。

### 逆变换 (Inverse Transform)

将旋转坐标系下的 $u_d, u_q$ 转换回静止坐标系：

$$
\begin{bmatrix}
u_\alpha \\
u_\beta
\end{bmatrix}
=
\begin{bmatrix}
\cos\theta & -\sin\theta \\
\sin\theta & \cos\theta
\end{bmatrix}
\begin{bmatrix}
u_d \\
u_q
\end{bmatrix}
$$

展开形式：

$$
u_\alpha = u_d \cos\theta - u_q \sin\theta
$$

$$
u_\beta = u_d \sin\theta + u_q \cos\theta
$$

### 物理意义

- **d轴**：与转子磁场同向，控制磁通
- **q轴**：与转子磁场正交，控制转矩
- **解耦控制**：在dq坐标系下，d轴和q轴电流可以独立控制

## 算法步骤 (Algorithm Steps)

1. 获取转子位置角 $\theta$（来自编码器或观测器）
2. 计算 $\cos\theta$ 和 $\sin\theta$
3. 应用Park变换矩阵
4. 输出dq坐标系下的分量

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $\theta$ | 转子电角度 | 0 ~ 2π |
| $i_\alpha, i_\beta$ | 静止坐标系电流 | 来自Clarke变换 |
| $i_d, i_q$ | 旋转坐标系电流 | 控制目标 |
| $\omega$ | 电角速度 | $d\theta/dt$ |

## 使用场景 (Use Cases)

- FOC矢量控制
- 永磁同步电机控制
- 异步电机磁场定向控制
- 有功/无功功率解耦控制
- 电网同步控制

## 优缺点 (Pros and Cons)

**优点**：
- 将交流量转换为直流量
- 实现d轴和q轴解耦控制
- 简化PI控制器设计
- 提高控制性能和动态响应

**缺点**：
- 需要准确的转子位置信息
- 角度误差会影响解耦效果
- 计算三角函数有一定开销

## 代码示例 (Code Example)

```c
#include <math.h>

typedef struct {
    float d;
    float q;
} DQ_t;

typedef struct {
    float alpha;
    float beta;
} AlphaBeta_t;

/**
 * @brief Park变换
 * @param ab 静止坐标系输入
 * @param theta 转子电角度（弧度）
 * @param dq 旋转坐标系输出
 */
void Park_Transform(const AlphaBeta_t *ab, float theta, DQ_t *dq) {
    float cos_theta = cosf(theta);
    float sin_theta = sinf(theta);
    
    dq->d = ab->alpha * cos_theta + ab->beta * sin_theta;
    dq->q = -ab->alpha * sin_theta + ab->beta * cos_theta;
}

/**
 * @brief Park逆变换
 * @param dq 旋转坐标系输入
 * @param theta 转子电角度（弧度）
 * @param ab 静止坐标系输出
 */
void Park_Inverse(const DQ_t *dq, float theta, AlphaBeta_t *ab) {
    float cos_theta = cosf(theta);
    float sin_theta = sinf(theta);
    
    ab->alpha = dq->d * cos_theta - dq->q * sin_theta;
    ab->beta = dq->d * sin_theta + dq->q * cos_theta;
}

/**
 * @brief 优化的Park变换（预计算sin/cos）
 * @param ab 静止坐标系输入
 * @param cos_theta 预计算的cos(theta)
 * @param sin_theta 预计算的sin(theta)
 * @param dq 旋转坐标系输出
 */
void Park_Transform_Fast(const AlphaBeta_t *ab, float cos_theta, float sin_theta, DQ_t *dq) {
    dq->d = ab->alpha * cos_theta + ab->beta * sin_theta;
    dq->q = -ab->alpha * sin_theta + ab->beta * cos_theta;
}

/**
 * @brief 优化的Park逆变换（预计算sin/cos）
 */
void Park_Inverse_Fast(const DQ_t *dq, float cos_theta, float sin_theta, AlphaBeta_t *ab) {
    ab->alpha = dq->d * cos_theta - dq->q * sin_theta;
    ab->beta = dq->d * sin_theta + dq->q * cos_theta;
}

/**
 * @brief 使用查找表的Park变换
 */
#define SIN_TABLE_SIZE 1024
static float sin_table[SIN_TABLE_SIZE];
static float cos_table[SIN_TABLE_SIZE];

void Park_InitLUT(void) {
    for (int i = 0; i < SIN_TABLE_SIZE; i++) {
        float angle = 2.0f * M_PI * i / SIN_TABLE_SIZE;
        sin_table[i] = sinf(angle);
        cos_table[i] = cosf(angle);
    }
}

void Park_Transform_LUT(const AlphaBeta_t *ab, float theta, DQ_t *dq) {
    // 将角度归一化到[0, 2π)
    while (theta < 0) theta += 2.0f * M_PI;
    while (theta >= 2.0f * M_PI) theta -= 2.0f * M_PI;
    
    // 查找表索引
    int index = (int)(theta * SIN_TABLE_SIZE / (2.0f * M_PI));
    if (index >= SIN_TABLE_SIZE) index = SIN_TABLE_SIZE - 1;
    
    float cos_theta = cos_table[index];
    float sin_theta = sin_table[index];
    
    dq->d = ab->alpha * cos_theta + ab->beta * sin_theta;
    dq->q = -ab->alpha * sin_theta + ab->beta * cos_theta;
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    AlphaBeta_t i_ab = {10.0f, 5.0f};
    DQ_t i_dq;
    float theta = 0.785f;  // 45度
    
    // 方法1：直接计算
    Park_Transform(&i_ab, theta, &i_dq);
    
    // 方法2：预计算sin/cos（推荐）
    float cos_theta = cosf(theta);
    float sin_theta = sinf(theta);
    Park_Transform_Fast(&i_ab, cos_theta, sin_theta, &i_dq);
    
    // 方法3：查找表（最快）
    Park_InitLUT();
    Park_Transform_LUT(&i_ab, theta, &i_dq);
    
    // 逆变换
    AlphaBeta_t u_ab;
    DQ_t u_dq = {100.0f, 50.0f};
    Park_Inverse(&u_dq, theta, &u_ab);
}
```

## 定点实现示例 (Fixed-Point Implementation)

```c
#include <stdint.h>

// Q15格式定点数
#define Q15(x) ((int16_t)((x) * 32768.0f))

/**
 * @brief Park变换（Q15定点实现）
 * @param alpha Q15格式
 * @param beta Q15格式
 * @param cos_theta Q15格式
 * @param sin_theta Q15格式
 * @param d 输出Q15格式
 * @param q 输出Q15格式
 */
void Park_Q15(int16_t alpha, int16_t beta, 
              int16_t cos_theta, int16_t sin_theta,
              int16_t *d, int16_t *q) {
    int32_t temp_d = (int32_t)alpha * cos_theta + (int32_t)beta * sin_theta;
    int32_t temp_q = -(int32_t)alpha * sin_theta + (int32_t)beta * cos_theta;
    
    *d = (int16_t)(temp_d >> 15);
    *q = (int16_t)(temp_q >> 15);
}

/**
 * @brief Park逆变换（Q15定点实现）
 */
void Park_Inverse_Q15(int16_t d, int16_t q,
                      int16_t cos_theta, int16_t sin_theta,
                      int16_t *alpha, int16_t *beta) {
    int32_t temp_alpha = (int32_t)d * cos_theta - (int32_t)q * sin_theta;
    int32_t temp_beta = (int32_t)d * sin_theta + (int32_t)q * cos_theta;
    
    *alpha = (int16_t)(temp_alpha >> 15);
    *beta = (int16_t)(temp_beta >> 15);
}
```

## 优化技巧 (Optimization Techniques)

### 1. 预计算三角函数

```c
typedef struct {
    float cos_theta;
    float sin_theta;
} SinCos_t;

// 在位置更新时计算一次
void Update_SinCos(float theta, SinCos_t *sc) {
    sc->cos_theta = cosf(theta);
    sc->sin_theta = sinf(theta);
}

// 多次使用
void FOC_Control(SinCos_t *sc) {
    Park_Transform_Fast(&i_ab, sc->cos_theta, sc->sin_theta, &i_dq);
    // ... PI控制 ...
    Park_Inverse_Fast(&u_dq, sc->cos_theta, sc->sin_theta, &u_ab);
}
```

### 2. CORDIC算法

```c
// 使用CORDIC算法同时计算sin和cos
void CORDIC_SinCos(float theta, float *sin_val, float *cos_val) {
    // CORDIC实现（硬件加速）
    // 许多MCU提供硬件CORDIC单元
}
```

### 3. 内联函数

```c
static inline void Park_Inline(float alpha, float beta, 
                               float cos_t, float sin_t,
                               float *d, float *q) {
    *d = alpha * cos_t + beta * sin_t;
    *q = -alpha * sin_t + beta * cos_t;
}
```

## 角度误差影响 (Angle Error Impact)

角度误差 $\Delta\theta$ 会导致：

$$
\begin{bmatrix}
i_d' \\
i_q'
\end{bmatrix}
=
\begin{bmatrix}
\cos\Delta\theta & \sin\Delta\theta \\
-\sin\Delta\theta & \cos\Delta\theta
\end{bmatrix}
\begin{bmatrix}
i_d \\
i_q
\end{bmatrix}
$$

小角度近似：
- $i_d' \approx i_d + i_q \Delta\theta$
- $i_q' \approx i_q - i_d \Delta\theta$

**影响**：
- 破坏d-q解耦
- 产生转矩脉动
- 降低控制性能

## 参考文献 (References)

1. Park, R. H. (1929). Two-reaction theory of synchronous machines generalized method of analysis. AIEE Transactions, 48(3), 716-727.
2. Vas, P. (1998). Sensorless Vector and Direct Torque Control. Oxford University Press.
3. 李华德, 李擎. (2016). 现代永磁同步电机控制原理及MATLAB仿真. 北京航空航天大学出版社.
4. Texas Instruments. (2013). Clarke & Park Transforms on the TMS320C2xx. Application Report BPRA048.

