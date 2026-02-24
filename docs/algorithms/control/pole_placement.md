# 极点配置 (Pole Placement)

## 概述 (Overview)

极点配置是一种状态反馈控制设计方法，通过选择合适的反馈增益矩阵，将闭环系统的极点配置到期望位置，从而获得期望的动态性能。

## 数学原理 (Mathematical Principles)

### 系统模型

线性时不变系统：
$$\dot{x}(t) = Ax(t) + Bu(t)$$
$$y(t) = Cx(t)$$

或离散系统：
$$x(k+1) = Ax(k) + Bu(k)$$

### 状态反馈

控制律：
$$u(t) = -Kx(t) + r(t)$$

闭环系统：
$$\dot{x}(t) = (A - BK)x(t) + Br(t)$$

### 极点配置

闭环特征方程：
$$\det(sI - A + BK) = 0$$

期望特征方程：
$$\det(sI - A + BK) = (s - p_1)(s - p_2)\cdots(s - p_n) = 0$$

其中 $p_1, p_2, \ldots, p_n$ 是期望极点。

### 可控性条件

系统必须完全可控，即可控性矩阵满秩：
$$\text{rank}[B \quad AB \quad A^2B \quad \cdots \quad A^{n-1}B] = n$$

## 算法步骤 (Algorithm Steps)

### 设计步骤

1. 检查系统可控性
2. 根据性能要求选择期望极点
3. 使用Ackermann公式或Bass-Gura公式计算增益K
4. 验证闭环系统性能

### Ackermann公式（单输入系统）

$$K = [0 \quad 0 \quad \cdots \quad 0 \quad 1] \mathcal{C}^{-1} \phi_d(A)$$

其中：
- $\mathcal{C} = [B \quad AB \quad \cdots \quad A^{n-1}B]$ 是可控性矩阵
- $\phi_d(s) = (s-p_1)(s-p_2)\cdots(s-p_n)$ 是期望特征多项式
- $\phi_d(A)$ 是将A代入特征多项式

## 参数说明 (Parameters)

| 参数 | 说明 | 选择方法 |
|------|------|----------|
| 期望极点 $p_i$ | 闭环极点位置 | 根据性能指标选择 |
| 阻尼比 $\zeta$ | 二阶系统阻尼 | 0.6 ~ 0.8（典型） |
| 自然频率 $\omega_n$ | 二阶系统频率 | 根据响应速度 |
| 主导极点 | 最慢的极点 | 决定系统响应 |

### 极点选择原则

**连续系统**：
- 实部为负（稳定）
- 主导极点：$s = -\zeta\omega_n \pm j\omega_n\sqrt{1-\zeta^2}$
- 非主导极点：实部更负（3-5倍）

**离散系统**：
- 模小于1（稳定）
- 主导极点：$z = e^{(-\zeta\omega_n \pm j\omega_n\sqrt{1-\zeta^2})T}$

## 使用场景 (Use Cases)

- 线性系统状态反馈设计
- 需要特定动态性能的场合
- 多变量系统
- 状态可测或可估计
- 伺服系统
- 机器人控制

## 优缺点 (Pros and Cons)

**优点**：
- 设计直观，物理意义明确
- 可精确指定动态性能
- 适用于多变量系统
- 计算相对简单
- 理论完善

**缺点**：
- 需要所有状态可测或可估计
- 极点选择需要经验
- 对模型误差敏感
- 可能导致大的控制量
- 不考虑控制代价

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>

#define MAX_STATES 4
#define MAX_INPUTS 2

typedef struct {
    uint8_t n_states;      // 状态数
    uint8_t n_inputs;      // 输入数
    
    // 反馈增益矩阵
    float K[MAX_INPUTS][MAX_STATES];
    
    // 控制约束
    float u_min[MAX_INPUTS];
    float u_max[MAX_INPUTS];
} PolePlacement_t;

/**
 * @brief 限幅函数
 */
static float clamp(float value, float min, float max) {
    if (value > max) return max;
    if (value < min) return min;
    return value;
}

/**
 * @brief 初始化极点配置控制器（预计算的增益）
 * 注意：K矩阵应通过Ackermann公式或其他方法离线计算
 */
void PolePlacement_Init(PolePlacement_t *pp, uint8_t n_states, uint8_t n_inputs,
                        float K[][MAX_STATES], float u_min[], float u_max[]) {
    pp->n_states = n_states;
    pp->n_inputs = n_inputs;
    
    // 复制增益矩阵
    for (int i = 0; i < n_inputs; i++) {
        for (int j = 0; j < n_states; j++) {
            pp->K[i][j] = K[i][j];
        }
        pp->u_min[i] = u_min[i];
        pp->u_max[i] = u_max[i];
    }
}

/**
 * @brief 极点配置控制计算
 */
void PolePlacement_Update(PolePlacement_t *pp, float x[], float u[]) {
    // 计算控制量：u = -K*x
    for (int i = 0; i < pp->n_inputs; i++) {
        u[i] = 0.0f;
        for (int j = 0; j < pp->n_states; j++) {
            u[i] -= pp->K[i][j] * x[j];
        }
        
        // 应用约束
        u[i] = clamp(u[i], pp->u_min[i], pp->u_max[i]);
    }
}

/**
 * @brief 带参考输入的极点配置控制
 */
void PolePlacement_UpdateWithRef(PolePlacement_t *pp, float x[], float ref, float u[]) {
    // 计算误差状态（假设第一个状态是输出）
    float x_error[MAX_STATES];
    x_error[0] = ref - x[0];
    for (int i = 1; i < pp->n_states; i++) {
        x_error[i] = -x[i];  // 其他状态期望为0
    }
    
    // 计算控制量：u = K*x_error
    for (int i = 0; i < pp->n_inputs; i++) {
        u[i] = 0.0f;
        for (int j = 0; j < pp->n_states; j++) {
            u[i] += pp->K[i][j] * x_error[j];
        }
        
        u[i] = clamp(u[i], pp->u_min[i], pp->u_max[i]);
    }
}

/**
 * @brief 2阶系统极点配置（简化版）
 */
typedef struct {
    float k1, k2;          // 反馈增益
    float u_min, u_max;    // 控制约束
} PP_2nd_t;

/**
 * @brief 初始化2阶系统极点配置
 * 根据期望极点计算增益
 */
void PP_2nd_Init(PP_2nd_t *pp, float p1, float p2, float a, float b,
                 float u_min, float u_max) {
    // 对于系统 x_dot = [0 1; 0 a]*x + [0; b]*u
    // 期望特征多项式：s^2 - (p1+p2)*s + p1*p2 = 0
    // 闭环特征多项式：s^2 - (a-b*k2)*s - b*k1 = 0
    // 匹配系数得到：
    pp->k1 = -(p1 * p2) / b;
    pp->k2 = (a - (p1 + p2)) / b;
    
    pp->u_min = u_min;
    pp->u_max = u_max;
}

/**
 * @brief 2阶系统极点配置控制
 */
float PP_2nd_Update(PP_2nd_t *pp, float x1, float x2) {
    // u = -k1*x1 - k2*x2
    float u = -pp->k1 * x1 - pp->k2 * x2;
    
    u = clamp(u, pp->u_min, pp->u_max);
    
    return u;
}

/**
 * @brief 根据性能指标计算期望极点（2阶系统）
 */
void calculate_desired_poles_2nd(float zeta, float omega_n, float *p1, float *p2) {
    // 连续系统极点：p = -zeta*omega_n ± j*omega_n*sqrt(1-zeta^2)
    float real_part = -zeta * omega_n;
    float imag_part = omega_n * sqrtf(1.0f - zeta * zeta);
    
    // 对于实现，通常只需要实部（如果zeta>=1）或共轭对
    if (zeta >= 1.0f) {
        // 过阻尼：两个实极点
        *p1 = -zeta * omega_n + omega_n * sqrtf(zeta * zeta - 1.0f);
        *p2 = -zeta * omega_n - omega_n * sqrtf(zeta * zeta - 1.0f);
    } else {
        // 欠阻尼：共轭复极点
        *p1 = real_part;  // 实部
        *p2 = imag_part;  // 虚部（用于计算）
    }
}

/**
 * @brief 使用示例 - 2阶系统
 */
void example_2nd_order(void) {
    PP_2nd_t pp;
    
    // 系统参数：x_dot = [0 1; 0 -0.5]*x + [0; 1]*u
    float a = -0.5f;
    float b = 1.0f;
    
    // 期望性能：zeta=0.7, omega_n=2.0
    float zeta = 0.7f;
    float omega_n = 2.0f;
    float p1, p2;
    calculate_desired_poles_2nd(zeta, omega_n, &p1, &p2);
    
    // 初始化控制器
    PP_2nd_Init(&pp, p1, p2, a, b, -100.0f, 100.0f);
    
    printf("Feedback gains: k1=%.3f, k2=%.3f\n", pp.k1, pp.k2);
    
    float x1 = 10.0f;  // 初始位置
    float x2 = 0.0f;   // 初始速度
    
    for (int i = 0; i < 1000; i++) {
        float u = PP_2nd_Update(&pp, x1, x2);
        
        // 应用控制量
        // printf("x1=%.2f, x2=%.2f, u=%.2f\n", x1, x2, u);
    }
}

/**
 * @brief 使用示例 - 带参考跟踪
 */
void example_tracking(void) {
    PP_2nd_t pp;
    
    float a = -0.5f;
    float b = 1.0f;
    float p1 = -2.0f;
    float p2 = -3.0f;
    
    PP_2nd_Init(&pp, p1, p2, a, b, -100.0f, 100.0f);
    
    float x1 = 0.0f;
    float x2 = 0.0f;
    float ref = 50.0f;  // 参考输入
    
    for (int i = 0; i < 1000; i++) {
        // 误差状态
        float e1 = ref - x1;
        float e2 = 0.0f - x2;
        
        // 控制量
        float u = pp.k1 * e1 + pp.k2 * e2;
        u = clamp(u, pp.u_min, pp.u_max);
        
        // 应用控制
    }
}
```

## 极点选择指南 (Pole Selection Guide)

### 性能指标与极点关系

**超调量**：
$$M_p = e^{-\pi\zeta/\sqrt{1-\zeta^2}} \times 100\%$$

**调节时间**（2%误差带）：
$$t_s = \frac{4}{\zeta\omega_n}$$

**上升时间**：
$$t_r \approx \frac{1.8}{\omega_n}$$

### 典型极点配置

1. **快速响应**：$\zeta=0.7, \omega_n=5$
2. **平稳响应**：$\zeta=0.8, \omega_n=2$
3. **无超调**：$\zeta=1.0$（临界阻尼）

### 非主导极点

- 放置在主导极点实部的3-5倍处
- 确保不影响主导动态

## 离线计算工具 (Offline Calculation)

### MATLAB示例

```matlab
% 系统矩阵
A = [0 1; 0 -0.5];
B = [0; 1];

% 期望极点
poles = [-2+2j, -2-2j];

% 计算增益
K = place(A, B, poles);

% 或使用Ackermann公式
K = acker(A, B, poles);
```

### Python示例

```python
import control
import numpy as np

A = np.array([[0, 1], [0, -0.5]])
B = np.array([[0], [1]])
poles = [-2+2j, -2-2j]

K = control.place(A, B, poles)
```

## 参考文献 (References)

1. Ogata, K. (2010). Modern Control Engineering (5th ed.). Prentice Hall.
2. Franklin, G. F., Powell, J. D., & Emami-Naeini, A. (2015). Feedback Control of Dynamic Systems (7th ed.). Pearson.
3. Ackermann, J. (1972). Der Entwurf linearer Regelungssysteme im Zustandsraum. Regelungstechnik und Prozess-Datenverarbeitung, 7, 297-300.
4. 胡寿松. (2013). 自动控制原理(第六版). 科学出版社.
