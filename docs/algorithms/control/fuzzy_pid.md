# 模糊PID控制 (Fuzzy PID Control)

## 概述 (Overview)

模糊PID控制结合了模糊控制和PID控制的优点，通过模糊推理在线调整PID参数，使控制器能够适应系统特性的变化，提高控制性能。

## 数学原理 (Mathematical Principles)

### 基本结构

模糊PID控制器根据误差 $e$ 和误差变化率 $\dot{e}$ 在线调整PID参数：

$$K_p = K_p^0 + \Delta K_p(e, \dot{e})$$
$$K_i = K_i^0 + \Delta K_i(e, \dot{e})$$
$$K_d = K_d^0 + \Delta K_d(e, \dot{e})$$

其中 $K_p^0, K_i^0, K_d^0$ 是初始参数，$\Delta K_p, \Delta K_i, \Delta K_d$ 由模糊推理得出。

### 模糊化

将误差和误差变化率转换为模糊语言变量：
- 输入：$e$ (误差), $\dot{e}$ (误差变化率)
- 输出：$\Delta K_p$, $\Delta K_i$, $\Delta K_d$
- 模糊集：{NB, NM, NS, ZO, PS, PM, PB} (负大、负中、负小、零、正小、正中、正大)

### 模糊规则

典型规则示例：
- IF $e$ is PB AND $\dot{e}$ is PB THEN $\Delta K_p$ is PB, $\Delta K_i$ is NB, $\Delta K_d$ is PS
- IF $e$ is ZO AND $\dot{e}$ is ZO THEN $\Delta K_p$ is ZO, $\Delta K_i$ is PM, $\Delta K_d$ is ZO

## 算法步骤 (Algorithm Steps)

1. 计算误差：$e(k) = setpoint - feedback$
2. 计算误差变化率：$\dot{e}(k) = [e(k) - e(k-1)] / \Delta t$
3. 模糊化：将 $e$ 和 $\dot{e}$ 转换为模糊值
4. 模糊推理：根据规则库计算 $\Delta K_p, \Delta K_i, \Delta K_d$
5. 去模糊化：将模糊输出转换为精确值
6. 更新PID参数：$K_p = K_p^0 + \Delta K_p$, 等
7. 执行PID计算：$u(k) = K_p e(k) + K_i \sum e + K_d \dot{e}(k)$

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $K_p^0, K_i^0, K_d^0$ | 初始PID参数 | 根据系统特性 |
| $e_{max}$ | 误差量化范围 | 量程的50% |
| $\dot{e}_{max}$ | 误差变化率范围 | 根据系统动态 |
| 隶属度函数 | 三角形/梯形/高斯 | 三角形（简单） |
| 规则数 | 通常49条（7×7） | 可简化 |

## 使用场景 (Use Cases)

- 非线性系统
- 时变系统
- 参数不确定系统
- 大滞后系统
- 需要自适应能力的场合

## 优缺点 (Pros and Cons)

**优点**：
- 自适应能力强
- 鲁棒性好
- 不需要精确数学模型
- 能处理非线性和不确定性

**缺点**：
- 规则库设计需要经验
- 计算量较大
- 参数较多，调试复杂
- 实时性要求高

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

// 模糊集定义
typedef enum {
    NB = 0,  // 负大
    NM,      // 负中
    NS,      // 负小
    ZO,      // 零
    PS,      // 正小
    PM,      // 正中
    PB       // 正大
} FuzzySet_t;

#define NUM_FUZZY_SETS 7

typedef struct {
    // 基础PID参数
    float kp0, ki0, kd0;     // 初始参数
    float kp, ki, kd;        // 当前参数
    float dt;                // 采样周期
    float integral;          // 积分累积
    float prev_error;        // 上次误差
    float output_min;        // 输出下限
    float output_max;        // 输出上限
    
    // 模糊化参数
    float e_max;             // 误差量化范围
    float de_max;            // 误差变化率范围
    float delta_kp_max;      // Kp调整范围
    float delta_ki_max;      // Ki调整范围
    float delta_kd_max;      // Kd调整范围
} FuzzyPID_t;

/**
 * @brief 三角隶属度函数
 */
static float triangular_membership(float x, float a, float b, float c) {
    if (x <= a || x >= c) return 0.0f;
    if (x == b) return 1.0f;
    if (x < b) return (x - a) / (b - a);
    return (c - x) / (c - b);
}

/**
 * @brief 模糊化
 */
static void fuzzification(float value, float max_val, float membership[NUM_FUZZY_SETS]) {
    // 归一化到[-3, 3]
    float norm_val = (value / max_val) * 3.0f;
    if (norm_val > 3.0f) norm_val = 3.0f;
    if (norm_val < -3.0f) norm_val = -3.0f;
    
    // 计算各模糊集的隶属度
    membership[NB] = triangular_membership(norm_val, -4.0f, -3.0f, -2.0f);
    membership[NM] = triangular_membership(norm_val, -3.0f, -2.0f, -1.0f);
    membership[NS] = triangular_membership(norm_val, -2.0f, -1.0f, 0.0f);
    membership[ZO] = triangular_membership(norm_val, -1.0f, 0.0f, 1.0f);
    membership[PS] = triangular_membership(norm_val, 0.0f, 1.0f, 2.0f);
    membership[PM] = triangular_membership(norm_val, 1.0f, 2.0f, 3.0f);
    membership[PB] = triangular_membership(norm_val, 2.0f, 3.0f, 4.0f);
}

/**
 * @brief 模糊规则库（简化版）
 * 返回值：-3(NB) ~ +3(PB)
 */
static float fuzzy_rule(FuzzySet_t e_set, FuzzySet_t de_set, int param_type) {
    // 简化的规则表（实际应用中应该更详细）
    // param_type: 0=Kp, 1=Ki, 2=Kd
    
    static const float kp_rules[7][7] = {
        {3, 3, 2, 2, 1, 1, 0},  // e=NB
        {3, 3, 2, 2, 1, 0, 0},  // e=NM
        {2, 2, 2, 1, 0, 0, -1}, // e=NS
        {2, 2, 1, 0, -1, -2, -2}, // e=ZO
        {1, 0, 0, -1, -2, -2, -2}, // e=PS
        {0, 0, -1, -2, -2, -3, -3}, // e=PM
        {0, -1, -1, -2, -2, -3, -3}  // e=PB
    };
    
    static const float ki_rules[7][7] = {
        {-3, -3, -3, -2, -1, 0, 0},
        {-3, -3, -2, -2, -1, 0, 0},
        {-3, -2, -1, -1, 0, 1, 1},
        {-2, -1, -1, 0, 1, 1, 2},
        {-1, 0, 0, 1, 1, 2, 3},
        {0, 0, 1, 2, 2, 3, 3},
        {0, 0, 1, 2, 3, 3, 3}
    };
    
    static const float kd_rules[7][7] = {
        {0, -1, -2, -2, -3, -3, -3},
        {1, 0, -1, -2, -2, -3, -3},
        {2, 1, 0, -1, -2, -2, -3},
        {2, 2, 1, 0, -1, -2, -2},
        {3, 2, 2, 1, 0, -1, -2},
        {3, 3, 2, 2, 1, 0, -1},
        {3, 3, 3, 2, 2, 1, 0}
    };
    
    if (param_type == 0) return kp_rules[e_set][de_set];
    if (param_type == 1) return ki_rules[e_set][de_set];
    return kd_rules[e_set][de_set];
}

/**
 * @brief 模糊推理和去模糊化
 */
static float fuzzy_inference(float e_membership[NUM_FUZZY_SETS],
                            float de_membership[NUM_FUZZY_SETS],
                            int param_type) {
    float numerator = 0.0f;
    float denominator = 0.0f;
    
    // 使用重心法去模糊化
    for (int i = 0; i < NUM_FUZZY_SETS; i++) {
        for (int j = 0; j < NUM_FUZZY_SETS; j++) {
            float weight = fminf(e_membership[i], de_membership[j]);
            float output = fuzzy_rule(i, j, param_type);
            numerator += weight * output;
            denominator += weight;
        }
    }
    
    if (denominator < 0.001f) return 0.0f;
    return numerator / denominator;
}

/**
 * @brief 初始化模糊PID控制器
 */
void FuzzyPID_Init(FuzzyPID_t *pid, float kp0, float ki0, float kd0, float dt,
                   float e_max, float de_max, float out_min, float out_max) {
    pid->kp0 = kp0;
    pid->ki0 = ki0;
    pid->kd0 = kd0;
    pid->kp = kp0;
    pid->ki = ki0;
    pid->kd = kd0;
    pid->dt = dt;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output_min = out_min;
    pid->output_max = out_max;
    
    pid->e_max = e_max;
    pid->de_max = de_max;
    pid->delta_kp_max = kp0;
    pid->delta_ki_max = ki0;
    pid->delta_kd_max = kd0;
}

/**
 * @brief 模糊PID计算
 */
float FuzzyPID_Update(FuzzyPID_t *pid, float setpoint, float feedback) {
    // 计算误差和误差变化率
    float error = setpoint - feedback;
    float d_error = (error - pid->prev_error) / pid->dt;
    
    // 模糊化
    float e_membership[NUM_FUZZY_SETS];
    float de_membership[NUM_FUZZY_SETS];
    fuzzification(error, pid->e_max, e_membership);
    fuzzification(d_error, pid->de_max, de_membership);
    
    // 模糊推理得到参数调整量
    float delta_kp_norm = fuzzy_inference(e_membership, de_membership, 0);
    float delta_ki_norm = fuzzy_inference(e_membership, de_membership, 1);
    float delta_kd_norm = fuzzy_inference(e_membership, de_membership, 2);
    
    // 去归一化
    float delta_kp = (delta_kp_norm / 3.0f) * pid->delta_kp_max;
    float delta_ki = (delta_ki_norm / 3.0f) * pid->delta_ki_max;
    float delta_kd = (delta_kd_norm / 3.0f) * pid->delta_kd_max;
    
    // 更新PID参数
    pid->kp = pid->kp0 + delta_kp;
    pid->ki = pid->ki0 + delta_ki;
    pid->kd = pid->kd0 + delta_kd;
    
    // 参数限制
    if (pid->kp < 0) pid->kp = 0;
    if (pid->ki < 0) pid->ki = 0;
    if (pid->kd < 0) pid->kd = 0;
    
    // PID计算
    float p_term = pid->kp * error;
    pid->integral += pid->ki * error * pid->dt;
    float d_term = pid->kd * d_error;
    
    float output = p_term + pid->integral + d_term;
    
    // 输出限幅
    if (output > pid->output_max) output = pid->output_max;
    if (output < pid->output_min) output = pid->output_min;
    
    pid->prev_error = error;
    
    return output;
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    FuzzyPID_t pid;
    
    // 初始化：Kp0=1.0, Ki0=0.1, Kd0=0.01
    // e_max=50, de_max=10, 输出范围[-100, 100]
    FuzzyPID_Init(&pid, 1.0f, 0.1f, 0.01f, 0.01f, 50.0f, 10.0f, -100.0f, 100.0f);
    
    float setpoint = 50.0f;
    float feedback = 0.0f;
    
    for (int i = 0; i < 1000; i++) {
        float output = FuzzyPID_Update(&pid, setpoint, feedback);
        // 可以监控参数变化
        // printf("Kp=%.3f, Ki=%.3f, Kd=%.3f\n", pid.kp, pid.ki, pid.kd);
    }
}
```

## 规则设计原则 (Rule Design Principles)

1. **误差大时**：增大Kp加快响应，减小Ki防止超调，适当增大Kd
2. **误差中等时**：适中的Kp，减小Ki，Kd要适当
3. **误差小时**：增大Kp和Ki消除稳态误差，减小Kd避免振荡

## 参考文献 (References)

1. Zadeh, L. A. (1965). Fuzzy sets. Information and Control, 8(3), 338-353.
2. 李士勇. (2009). 模糊控制·神经控制和智能控制论. 哈尔滨工业大学出版社.
3. Precup, R. E., & Hellendoorn, H. (2011). A survey on industrial applications of fuzzy control. Computers in Industry, 62(3), 213-226.
4. 刘金琨. (2011). 先进PID控制MATLAB仿真(第3版). 电子工业出版社.
