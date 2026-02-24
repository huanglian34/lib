# LQR控制器 (Linear Quadratic Regulator)

## 概述 (Overview)

线性二次型调节器(LQR)是现代控制理论中的最优控制方法，通过最小化二次型性能指标，设计状态反馈控制律。LQR具有良好的鲁棒性和系统性能。

## 数学原理 (Mathematical Principles)

### 系统模型

线性时不变系统：
$$\dot{x}(t) = Ax(t) + Bu(t)$$

或离散系统：
$$x(k+1) = Ax(k) + Bu(k)$$

### 性能指标

连续时间：
$$J = \int_0^\infty [x^T(t)Qx(t) + u^T(t)Ru(t)] dt$$

离散时间：
$$J = \sum_{k=0}^\infty [x^T(k)Qx(k) + u^T(k)Ru(k)]$$

其中：
- $Q \geq 0$ - 状态权重矩阵（半正定）
- $R > 0$ - 控制权重矩阵（正定）

### 最优控制律

状态反馈：
$$u(t) = -Kx(t)$$

其中增益矩阵：
$$K = R^{-1}B^TP$$

$P$ 是代数Riccati方程的解：

**连续时间**：
$$A^TP + PA - PBR^{-1}B^TP + Q = 0$$

**离散时间**：
$$P = Q + A^TPA - A^TPB(R + B^TPB)^{-1}B^TPA$$

## 算法步骤 (Algorithm Steps)

### 离线设计

1. 确定系统矩阵 $A, B$
2. 选择权重矩阵 $Q, R$
3. 求解Riccati方程得到 $P$
4. 计算反馈增益 $K = R^{-1}B^TP$

### 在线控制

1. 测量或估计状态 $x(k)$
2. 计算控制量：$u(k) = -Kx(k)$
3. 应用控制量到系统

## 参数说明 (Parameters)

| 参数 | 说明 | 调节方法 |
|------|------|----------|
| $Q$ | 状态权重矩阵 | 对角元素对应各状态重要性 |
| $R$ | 控制权重矩阵 | 增大R减小控制幅度 |
| $K$ | 反馈增益矩阵 | 由Riccati方程求解 |

### 权重矩阵选择

**Q矩阵**：
- 对角矩阵：$Q = \text{diag}(q_1, q_2, \ldots, q_n)$
- $q_i$ 越大，对应状态收敛越快
- 通常从单位矩阵开始调节

**R矩阵**：
- 对角矩阵：$R = \text{diag}(r_1, r_2, \ldots, r_m)$
- $r_i$ 越大，控制量越小
- 权衡控制代价和性能

## 使用场景 (Use Cases)

- 线性系统调节问题
- 多变量系统
- 状态可测或可估计的系统
- 需要最优性能的场合
- 倒立摆、四旋翼等
- 航天器姿态控制

## 优缺点 (Pros and Cons)

**优点**：
- 理论完善，最优性保证
- 鲁棒性好（增益裕度≥6dB，相位裕度≥60°）
- 多变量系统易于设计
- 闭环极点位置良好
- 系统化设计方法

**缺点**：
- 需要所有状态可测或可估计
- 权重矩阵选择需要经验
- 仅适用于线性系统
- 不能直接处理约束
- 需要精确模型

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
    
    // 系统矩阵
    float A[MAX_STATES][MAX_STATES];
    float B[MAX_STATES][MAX_INPUTS];
    
    // 权重矩阵
    float Q[MAX_STATES][MAX_STATES];
    float R[MAX_INPUTS][MAX_INPUTS];
    
    // LQR增益矩阵
    float K[MAX_INPUTS][MAX_STATES];
    
    // 控制约束
    float u_min[MAX_INPUTS];
    float u_max[MAX_INPUTS];
} LQR_t;

/**
 * @brief 限幅函数
 */
static float clamp(float value, float min, float max) {
    if (value > max) return max;
    if (value < min) return min;
    return value;
}

/**
 * @brief 初始化LQR控制器（预计算的增益）
 * 注意：实际应用中K矩阵应通过求解Riccati方程离线计算
 */
void LQR_Init(LQR_t *lqr, uint8_t n_states, uint8_t n_inputs,
              float K[][MAX_STATES], float u_min[], float u_max[]) {
    lqr->n_states = n_states;
    lqr->n_inputs = n_inputs;
    
    // 复制增益矩阵
    for (int i = 0; i < n_inputs; i++) {
        for (int j = 0; j < n_states; j++) {
            lqr->K[i][j] = K[i][j];
        }
        lqr->u_min[i] = u_min[i];
        lqr->u_max[i] = u_max[i];
    }
}

/**
 * @brief LQR控制计算
 * @param lqr LQR控制器结构体
 * @param x 状态向量
 * @param u 输出控制向量
 */
void LQR_Update(LQR_t *lqr, float x[], float u[]) {
    // 计算控制量：u = -K*x
    for (int i = 0; i < lqr->n_inputs; i++) {
        u[i] = 0.0f;
        for (int j = 0; j < lqr->n_states; j++) {
            u[i] -= lqr->K[i][j] * x[j];
        }
        
        // 应用约束
        u[i] = clamp(u[i], lqr->u_min[i], lqr->u_max[i]);
    }
}

/**
 * @brief 简化的2阶系统LQR示例
 */
typedef struct {
    float k1, k2;          // 反馈增益
    float u_min, u_max;    // 控制约束
} LQR_2nd_t;

/**
 * @brief 初始化2阶系统LQR
 */
void LQR_2nd_Init(LQR_2nd_t *lqr, float k1, float k2, float u_min, float u_max) {
    lqr->k1 = k1;
    lqr->k2 = k2;
    lqr->u_min = u_min;
    lqr->u_max = u_max;
}

/**
 * @brief 2阶系统LQR控制
 * @param lqr LQR控制器
 * @param x1 状态1（位置）
 * @param x2 状态2（速度）
 * @return 控制量
 */
float LQR_2nd_Update(LQR_2nd_t *lqr, float x1, float x2) {
    // u = -k1*x1 - k2*x2
    float u = -lqr->k1 * x1 - lqr->k2 * x2;
    
    // 约束
    u = clamp(u, lqr->u_min, lqr->u_max);
    
    return u;
}

/**
 * @brief 使用示例 - 2阶系统
 */
void example_2nd_order(void) {
    LQR_2nd_t lqr;
    
    // 初始化：k1=1.0, k2=1.5, 控制约束[-100, 100]
    // 这些增益应该通过求解Riccati方程得到
    LQR_2nd_Init(&lqr, 1.0f, 1.5f, -100.0f, 100.0f);
    
    float x1 = 10.0f;  // 初始位置偏差
    float x2 = 0.0f;   // 初始速度
    
    for (int i = 0; i < 1000; i++) {
        float u = LQR_2nd_Update(&lqr, x1, x2);
        
        // 应用控制量到系统
        // 系统动态更新（需要根据实际系统）
        // x1_dot = x2;
        // x2_dot = a*x2 + b*u;
        
        // printf("x1=%.2f, x2=%.2f, u=%.2f\n", x1, x2, u);
    }
}

/**
 * @brief 使用示例 - 倒立摆系统（4状态）
 */
void example_inverted_pendulum(void) {
    LQR_t lqr;
    
    // 倒立摆状态：[位置, 速度, 角度, 角速度]
    // 预计算的LQR增益矩阵（示例值）
    float K[MAX_INPUTS][MAX_STATES] = {
        {-1.0f, -2.0f, 18.0f, 3.5f}  // 单输入系统
    };
    
    float u_min[] = {-50.0f};
    float u_max[] = {50.0f};
    
    LQR_Init(&lqr, 4, 1, K, u_min, u_max);
    
    // 状态向量
    float x[4] = {0.0f, 0.0f, 0.1f, 0.0f};  // 初始角度偏差0.1 rad
    float u[1];
    
    for (int i = 0; i < 1000; i++) {
        LQR_Update(&lqr, x, u);
        
        // 应用控制量
        // printf("Angle: %.3f, Control: %.2f\n", x[2], u[0]);
    }
}

/**
 * @brief 带参考跟踪的LQR
 */
float LQR_2nd_Tracking(LQR_2nd_t *lqr, float x1, float x2, float ref) {
    // 误差状态
    float e1 = ref - x1;
    float e2 = 0.0f - x2;  // 假设参考速度为0
    
    // u = k1*e1 + k2*e2
    float u = lqr->k1 * e1 + lqr->k2 * e2;
    
    u = clamp(u, lqr->u_min, lqr->u_max);
    
    return u;
}
```

## Riccati方程求解 (Solving Riccati Equation)

### 离线求解方法

1. **MATLAB/Python**：
```matlab
% MATLAB示例
A = [0 1; -1 -0.5];
B = [0; 1];
Q = diag([10, 1]);
R = 0.1;
[K, P, E] = lqr(A, B, Q, R);
```

2. **迭代法**：
   - 离散代数Riccati方程迭代
   - 收敛后得到P和K

3. **特征值法**：
   - 构造Hamiltonian矩阵
   - 求解特征值问题

### 嵌入式实现

- 离线计算K矩阵
- 存储在ROM中
- 在线仅需矩阵乘法

## 权重矩阵调节指南 (Tuning Guide)

### Bryson规则

$$Q = \text{diag}\left(\frac{1}{x_{1,max}^2}, \frac{1}{x_{2,max}^2}, \ldots\right)$$

$$R = \text{diag}\left(\frac{1}{u_{1,max}^2}, \frac{1}{u_{2,max}^2}, \ldots\right)$$

### 试凑法

1. 从 $Q=I, R=I$ 开始
2. 增大 $Q$ 的某个元素 → 对应状态收敛更快
3. 增大 $R$ → 控制量减小，响应变慢
4. 反复调节直到满意

## 参考文献 (References)

1. Anderson, B. D., & Moore, J. B. (2007). Optimal Control: Linear Quadratic Methods. Dover Publications.
2. Lewis, F. L., Vrabie, D., & Syrmos, V. L. (2012). Optimal Control (3rd ed.). Wiley.
3. Åström, K. J., & Murray, R. M. (2008). Feedback Systems: An Introduction for Scientists and Engineers. Princeton University Press.
4. Franklin, G. F., Powell, J. D., & Emami-Naeini, A. (2015). Feedback Control of Dynamic Systems (7th ed.). Pearson.
