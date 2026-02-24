# 模型预测控制 (Model Predictive Control, MPC)

## 概述 (Overview)

模型预测控制是一种基于模型的优化控制策略，通过在线求解有限时域开环优化问题，获得当前时刻的最优控制作用。MPC能够处理约束、多变量系统，在工业过程控制中应用广泛。

## 数学原理 (Mathematical Principles)

### 预测模型

离散状态空间模型：
$$x(k+1) = Ax(k) + Bu(k)$$
$$y(k) = Cx(k)$$

### 优化问题

在每个采样时刻求解：

$$\min_{u(k|k), \ldots, u(k+N_c-1|k)} J$$

目标函数：
$$J = \sum_{i=1}^{N_p} \|y(k+i|k) - r(k+i)\|_Q^2 + \sum_{i=0}^{N_c-1} \|\Delta u(k+i|k)\|_R^2$$

约束条件：
$$u_{min} \leq u(k+i|k) \leq u_{max}$$
$$\Delta u_{min} \leq \Delta u(k+i|k) \leq \Delta u_{max}$$
$$y_{min} \leq y(k+i|k) \leq y_{max}$$

其中：
- $N_p$ - 预测时域
- $N_c$ - 控制时域
- $Q, R$ - 权重矩阵
- $\Delta u = u(k) - u(k-1)$ - 控制增量

### 滚动优化

采用滚动时域策略：
1. 在时刻 $k$ 求解优化问题
2. 仅实施第一个控制量 $u(k|k)$
3. 在时刻 $k+1$ 重新求解

## 算法步骤 (Algorithm Steps)

1. 获取当前状态 $x(k)$ 和参考轨迹 $r(k+i)$
2. 根据模型预测未来输出 $y(k+i|k)$
3. 构造优化问题（目标函数和约束）
4. 求解二次规划问题
5. 获得最优控制序列
6. 实施第一个控制量 $u(k)$
7. 更新状态，进入下一时刻

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 | 调节方法 |
|------|------|--------|----------|
| $N_p$ | 预测时域 | 10 ~ 50 | 覆盖系统主要动态 |
| $N_c$ | 控制时域 | 2 ~ 10 | $N_c \leq N_p$ |
| $Q$ | 输出权重 | 1 ~ 100 | 跟踪性能权重 |
| $R$ | 控制权重 | 0.01 ~ 1 | 控制代价权重 |
| $u_{min}, u_{max}$ | 控制约束 | 执行器限制 | 根据物理限制 |

## 使用场景 (Use Cases)

- 化工过程控制
- 多变量系统
- 有约束的控制问题
- 需要预测的场合
- 慢动态系统
- 优化控制问题

## 优缺点 (Pros and Cons)

**优点**：
- 能处理多变量系统
- 显式处理约束
- 可优化性能指标
- 能处理时滞
- 前馈能力强

**缺点**：
- 计算量大
- 需要精确模型
- 实时性要求高
- 参数调节复杂
- 对模型误差敏感

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>

#define MAX_PREDICTION_HORIZON 20
#define MAX_CONTROL_HORIZON 10
#define MAX_STATES 4
#define MAX_INPUTS 2
#define MAX_OUTPUTS 2

typedef struct {
    // 系统维度
    uint8_t n_states;      // 状态数
    uint8_t n_inputs;      // 输入数
    uint8_t n_outputs;     // 输出数
    
    // 时域参数
    uint8_t Np;            // 预测时域
    uint8_t Nc;            // 控制时域
    
    // 系统矩阵
    float A[MAX_STATES][MAX_STATES];
    float B[MAX_STATES][MAX_INPUTS];
    float C[MAX_OUTPUTS][MAX_STATES];
    
    // 权重矩阵
    float Q[MAX_OUTPUTS][MAX_OUTPUTS];  // 输出权重
    float R[MAX_INPUTS][MAX_INPUTS];    // 控制权重
    
    // 约束
    float u_min[MAX_INPUTS];
    float u_max[MAX_INPUTS];
    float du_min[MAX_INPUTS];
    float du_max[MAX_INPUTS];
    
    // 状态变量
    float x[MAX_STATES];              // 当前状态
    float u_prev[MAX_INPUTS];         // 上次控制量
    
    // 预测结果
    float u_opt[MAX_CONTROL_HORIZON][MAX_INPUTS];  // 最优控制序列
} MPC_t;

/**
 * @brief 矩阵乘法：C = A * B
 */
static void matrix_multiply(float *A, float *B, float *C, int m, int n, int p) {
    for (int i = 0; i < m; i++) {
        for (int j = 0; j < p; j++) {
            C[i * p + j] = 0.0f;
            for (int k = 0; k < n; k++) {
                C[i * p + j] += A[i * n + k] * B[k * p + j];
            }
        }
    }
}

/**
 * @brief 限幅函数
 */
static float clamp(float value, float min, float max) {
    if (value > max) return max;
    if (value < min) return min;
    return value;
}

/**
 * @brief 初始化MPC控制器（简化的一维系统）
 */
void MPC_Init_Simple(MPC_t *mpc, float a, float b, float c, uint8_t Np, uint8_t Nc,
                     float Q, float R, float u_min, float u_max) {
    mpc->n_states = 1;
    mpc->n_inputs = 1;
    mpc->n_outputs = 1;
    mpc->Np = Np;
    mpc->Nc = Nc;
    
    // 系统矩阵
    mpc->A[0][0] = a;
    mpc->B[0][0] = b;
    mpc->C[0][0] = c;
    
    // 权重
    mpc->Q[0][0] = Q;
    mpc->R[0][0] = R;
    
    // 约束
    mpc->u_min[0] = u_min;
    mpc->u_max[0] = u_max;
    mpc->du_min[0] = -10.0f;  // 默认增量约束
    mpc->du_max[0] = 10.0f;
    
    // 初始化状态
    mpc->x[0] = 0.0f;
    mpc->u_prev[0] = 0.0f;
}

/**
 * @brief 状态预测
 */
static float predict_output(MPC_t *mpc, float x0, float u[], int steps) {
    float x = x0;
    
    // 状态更新
    for (int i = 0; i < steps; i++) {
        x = mpc->A[0][0] * x + mpc->B[0][0] * u[i];
    }
    
    // 输出
    return mpc->C[0][0] * x;
}

/**
 * @brief 简化的MPC优化（解析解，仅适用于无约束情况）
 * 实际应用中应使用QP求解器
 */
static float solve_mpc_unconstrained(MPC_t *mpc, float x0, float ref) {
    // 这是一个极简化的实现，仅用于演示
    // 实际MPC需要使用二次规划求解器
    
    float error = ref - mpc->C[0][0] * x0;
    float Kp = mpc->Q[0][0] / (mpc->Q[0][0] + mpc->R[0][0]);
    
    float u = mpc->u_prev[0] + Kp * error;
    
    // 应用约束
    u = clamp(u, mpc->u_min[0], mpc->u_max[0]);
    
    // 增量约束
    float du = u - mpc->u_prev[0];
    du = clamp(du, mpc->du_min[0], mpc->du_max[0]);
    u = mpc->u_prev[0] + du;
    
    return u;
}

/**
 * @brief MPC控制计算（简化版）
 */
float MPC_Update(MPC_t *mpc, float reference, float measurement) {
    // 状态估计（简化，假设状态可测）
    mpc->x[0] = measurement / mpc->C[0][0];
    
    // 求解优化问题（简化版）
    float u = solve_mpc_unconstrained(mpc, mpc->x[0], reference);
    
    // 保存控制量
    mpc->u_prev[0] = u;
    
    return u;
}

/**
 * @brief 重置MPC控制器
 */
void MPC_Reset(MPC_t *mpc) {
    for (int i = 0; i < MAX_STATES; i++) {
        mpc->x[i] = 0.0f;
    }
    for (int i = 0; i < MAX_INPUTS; i++) {
        mpc->u_prev[i] = 0.0f;
    }
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    MPC_t mpc;
    
    // 初始化：系统参数a=0.9, b=0.1, c=1.0
    // Np=10, Nc=3, Q=10, R=0.1, 控制约束[-100, 100]
    MPC_Init_Simple(&mpc, 0.9f, 0.1f, 1.0f, 10, 3, 10.0f, 0.1f, -100.0f, 100.0f);
    
    float reference = 50.0f;
    float measurement = 0.0f;
    
    for (int i = 0; i < 1000; i++) {
        float control = MPC_Update(&mpc, reference, measurement);
        
        // 应用控制量到系统
        // measurement = system_update(control);
        
        // printf("Control: %.2f, Measurement: %.2f\n", control, measurement);
    }
}

/**
 * @brief 设置参考轨迹（用于跟踪时变参考）
 */
void MPC_SetReferenceTrajectory(MPC_t *mpc, float ref_trajectory[], uint8_t length) {
    // 在实际实现中，这里会保存参考轨迹用于预测
    // 简化版本省略
}

/**
 * @brief 获取预测输出（用于调试和可视化）
 */
void MPC_GetPrediction(MPC_t *mpc, float prediction[], uint8_t length) {
    // 返回预测的输出序列
    // 简化版本省略
}
```

## 实现注意事项 (Implementation Notes)

### 完整实现需要：

1. **QP求解器**：
   - 使用现成库（如qpOASES, CVXGEN）
   - 或实现简单的有效集法
   - 嵌入式系统可用快速梯度法

2. **状态估计**：
   - 卡尔曼滤波器
   - 观测器设计

3. **模型辨识**：
   - 离线辨识系统参数
   - 在线自适应

4. **计算优化**：
   - 预计算预测矩阵
   - 使用定点运算
   - 并行计算

## 参考文献 (References)

1. Camacho, E. F., & Alba, C. B. (2013). Model Predictive Control (2nd ed.). Springer.
2. Rawlings, J. B., Mayne, D. Q., & Diehl, M. (2017). Model Predictive Control: Theory, Computation, and Design (2nd ed.). Nob Hill Publishing.
3. Wang, L. (2009). Model Predictive Control System Design and Implementation Using MATLAB. Springer.
4. Maciejowski, J. M. (2002). Predictive Control with Constraints. Prentice Hall.
