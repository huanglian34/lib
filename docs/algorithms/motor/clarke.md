# Clarke变换 (Clarke Transform)

## 概述 (Overview)

Clarke变换（也称为αβ变换）是将三相静止坐标系（ABC）转换为两相静止坐标系（αβ）的线性变换。它是电机矢量控制中的基础变换，用于简化三相系统的数学模型。

## 数学原理 (Mathematical Principles)

### 正变换 (Forward Transform)

将三相电流 $i_a, i_b, i_c$ 转换为两相电流 $i_\alpha, i_\beta$：

**等幅值变换**：
$$
\begin{bmatrix}
i_\alpha \\
i_\beta
\end{bmatrix}
=
\frac{2}{3}
\begin{bmatrix}
1 & -\frac{1}{2} & -\frac{1}{2} \\
0 & \frac{\sqrt{3}}{2} & -\frac{\sqrt{3}}{2}
\end{bmatrix}
\begin{bmatrix}
i_a \\
i_b \\
i_c
\end{bmatrix}
$$

**等功率变换**：
$$
\begin{bmatrix}
i_\alpha \\
i_\beta
\end{bmatrix}
=
\sqrt{\frac{2}{3}}
\begin{bmatrix}
1 & -\frac{1}{2} & -\frac{1}{2} \\
0 & \frac{\sqrt{3}}{2} & -\frac{\sqrt{3}}{2}
\end{bmatrix}
\begin{bmatrix}
i_a \\
i_b \\
i_c
\end{bmatrix}
$$

### 简化形式

当满足 $i_a + i_b + i_c = 0$ 时（三相平衡系统）：

$$
i_\alpha = i_a
$$

$$
i_\beta = \frac{1}{\sqrt{3}}(i_a + 2i_b)
$$

或者：

$$
i_\alpha = i_a
$$

$$
i_\beta = \frac{i_b - i_c}{\sqrt{3}}
$$

### 逆变换 (Inverse Transform)

将两相电流 $i_\alpha, i_\beta$ 转换回三相电流：

$$
\begin{bmatrix}
i_a \\
i_b \\
i_c
\end{bmatrix}
=
\begin{bmatrix}
1 & 0 \\
-\frac{1}{2} & \frac{\sqrt{3}}{2} \\
-\frac{1}{2} & -\frac{\sqrt{3}}{2}
\end{bmatrix}
\begin{bmatrix}
i_\alpha \\
i_\beta
\end{bmatrix}
$$

## 算法步骤 (Algorithm Steps)

1. 采样三相电流 $i_a, i_b, i_c$
2. 应用Clarke变换矩阵计算 $i_\alpha, i_\beta$
3. 输出两相静止坐标系下的电流分量

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $i_a, i_b, i_c$ | 三相电流 | 根据电机额定电流 |
| $i_\alpha, i_\beta$ | 两相静止坐标系电流 | 计算得出 |
| 变换类型 | 等幅值/等功率 | 等幅值（常用） |

## 使用场景 (Use Cases)

- FOC（磁场定向控制）的第一步变换
- 三相电流/电压的坐标变换
- 电机状态观测器的输入预处理
- 功率计算和分析

## 优缺点 (Pros and Cons)

**优点**：
- 降低系统维度（3→2）
- 计算简单，实时性好
- 保持物理量的幅值或功率不变
- 为Park变换做准备

**缺点**：
- 仍在静止坐标系，不便于控制
- 需要与Park变换配合使用
- 对三相不平衡敏感

## 代码示例 (Code Example)

```c
#include <math.h>

#define SQRT3 1.732050807568877f
#define SQRT3_INV 0.577350269189626f
#define ONE_BY_SQRT3 SQRT3_INV
#define TWO_BY_3 0.666666666666667f

typedef struct {
    float alpha;
    float beta;
} AlphaBeta_t;

typedef struct {
    float a;
    float b;
    float c;
} ABC_t;

/**
 * @brief Clarke变换（等幅值，使用三相输入）
 * @param abc 三相输入
 * @param ab 两相输出
 */
void Clarke_Transform(const ABC_t *abc, AlphaBeta_t *ab) {
    // 等幅值变换
    ab->alpha = TWO_BY_3 * (abc->a - 0.5f * abc->b - 0.5f * abc->c);
    ab->beta = TWO_BY_3 * (SQRT3_INV * 1.5f) * (abc->b - abc->c);
}

/**
 * @brief Clarke变换（简化版，假设ia + ib + ic = 0）
 * @param ia A相电流
 * @param ib B相电流
 * @param ab 两相输出
 */
void Clarke_Transform_Simple(float ia, float ib, AlphaBeta_t *ab) {
    ab->alpha = ia;
    ab->beta = ONE_BY_SQRT3 * (ia + 2.0f * ib);
}

/**
 * @brief Clarke变换（使用两相输入，第三相由平衡条件计算）
 * @param ia A相电流
 * @param ib B相电流
 * @param ab 两相输出
 */
void Clarke_Transform_TwoPhase(float ia, float ib, AlphaBeta_t *ab) {
    ab->alpha = ia;
    ab->beta = (ia + 2.0f * ib) * ONE_BY_SQRT3;
}

/**
 * @brief Clarke逆变换
 * @param ab 两相输入
 * @param abc 三相输出
 */
void Clarke_Inverse(const AlphaBeta_t *ab, ABC_t *abc) {
    abc->a = ab->alpha;
    abc->b = -0.5f * ab->alpha + SQRT3_INV * 1.5f * ab->beta;
    abc->c = -0.5f * ab->alpha - SQRT3_INV * 1.5f * ab->beta;
}

/**
 * @brief 等功率Clarke变换
 * @param abc 三相输入
 * @param ab 两相输出
 */
void Clarke_Transform_PowerInvariant(const ABC_t *abc, AlphaBeta_t *ab) {
    const float K = sqrtf(2.0f / 3.0f);
    ab->alpha = K * (abc->a - 0.5f * abc->b - 0.5f * abc->c);
    ab->beta = K * (SQRT3_INV * 1.5f) * (abc->b - abc->c);
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    // 三相电流采样值
    ABC_t i_abc = {10.0f, -5.0f, -5.0f};  // 平衡三相
    AlphaBeta_t i_ab;
    
    // 方法1：完整Clarke变换
    Clarke_Transform(&i_abc, &i_ab);
    
    // 方法2：简化Clarke变换（仅需两相）
    Clarke_Transform_TwoPhase(i_abc.a, i_abc.b, &i_ab);
    
    // 逆变换验证
    ABC_t i_abc_reconstructed;
    Clarke_Inverse(&i_ab, &i_abc_reconstructed);
}

/**
 * @brief 优化的Clarke变换（内联版本）
 */
static inline void Clarke_Fast(float ia, float ib, float *alpha, float *beta) {
    *alpha = ia;
    *beta = ONE_BY_SQRT3 * (ia + 2.0f * ib);
}
```

## 实现要点 (Implementation Notes)

1. **常数预计算**：将 $\sqrt{3}$、$\frac{2}{3}$ 等常数预先计算
2. **简化形式**：利用三相平衡条件，只需采样两相电流
3. **定点实现**：使用Q格式定点数提高运算速度
4. **内联函数**：将变换函数声明为inline减少函数调用开销

## 定点实现示例 (Fixed-Point Implementation)

```c
#include <stdint.h>

// Q15格式定点数
#define Q15(x) ((int16_t)((x) * 32768.0f))

// 预定义常数（Q15格式）
#define SQRT3_Q15 Q15(1.732050807568877f)
#define ONE_BY_SQRT3_Q15 Q15(0.577350269189626f)

/**
 * @brief Clarke变换（Q15定点实现）
 */
void Clarke_Q15(int16_t ia, int16_t ib, int16_t *alpha, int16_t *beta) {
    *alpha = ia;
    
    // beta = (ia + 2*ib) / sqrt(3)
    int32_t temp = (int32_t)ia + 2 * (int32_t)ib;
    *beta = (int16_t)((temp * ONE_BY_SQRT3_Q15) >> 15);
}
```

## 性能对比 (Performance Comparison)

| 实现方式 | 乘法次数 | 加法次数 | 适用场景 |
|----------|----------|----------|----------|
| 完整变换 | 6 | 4 | 三相不平衡 |
| 简化变换 | 2 | 1 | 三相平衡（常用） |
| 定点变换 | 2 | 1 | 低成本MCU |

## 参考文献 (References)

1. Clarke, E. (1943). Circuit Analysis of A-C Power Systems. John Wiley & Sons.
2. Krause, P. C., Wasynczuk, O., & Sudhoff, S. D. (2002). Analysis of Electric Machinery and Drive Systems. IEEE Press.
3. 李华德, 李擎. (2016). 现代永磁同步电机控制原理及MATLAB仿真. 北京航空航天大学出版社.
4. Texas Instruments. (2013). Clarke & Park Transforms on the TMS320C2xx. Application Report BPRA048.

