# 神经网络PID控制 (Neural Network PID Control)

## 概述 (Overview)

神经网络PID控制利用神经网络的自学习能力在线调整PID参数，实现自适应控制。通过BP算法根据系统性能指标优化PID参数，适用于复杂非线性系统。

## 数学原理 (Mathematical Principles)

### 神经网络结构

采用三层BP神经网络：
- 输入层：误差 $e(k)$，误差变化 $\Delta e(k)$
- 隐层：若干神经元（通常3-5个）
- 输出层：$K_p$, $K_i$, $K_d$

### 前向传播

输入层到隐层：
$$h_j = f\left(\sum_{i=1}^2 w_{ij}^{(1)} x_i + b_j^{(1)}\right)$$

隐层到输出层：
$$K_m = g\left(\sum_{j=1}^{N_h} w_{jm}^{(2)} h_j + b_m^{(2)}\right)$$

其中 $m \in \{p, i, d\}$，$f(\cdot)$ 和 $g(\cdot)$ 为激活函数。

### 反向传播

性能指标：
$$J = \frac{1}{2}e^2(k)$$

权值更新：
$$w_{jm}^{(2)}(k+1) = w_{jm}^{(2)}(k) - \eta \frac{\partial J}{\partial w_{jm}^{(2)}}$$

$$w_{ij}^{(1)}(k+1) = w_{ij}^{(1)}(k) - \eta \frac{\partial J}{\partial w_{ij}^{(1)}}$$

## 算法步骤 (Algorithm Steps)

1. 计算误差：$e(k) = r(k) - y(k)$
2. 计算误差变化：$\Delta e(k) = e(k) - e(k-1)$
3. 神经网络前向计算：得到 $K_p, K_i, K_d$
4. PID控制计算：$u(k) = K_p e(k) + K_i \sum e + K_d \Delta e(k)$
5. 计算性能指标：$J = \frac{1}{2}e^2(k)$
6. 反向传播更新权值
7. 输出控制量

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $\eta$ | 学习率 | 0.01 ~ 0.5 |
| $N_h$ | 隐层神经元数 | 3 ~ 5 |
| $\alpha$ | 动量因子 | 0.05 ~ 0.2 |
| 初始权值 | 随机初始化 | [-1, 1] |
| 激活函数 | Sigmoid/Tanh | Sigmoid常用 |

## 使用场景 (Use Cases)

- 复杂非线性系统
- 时变系统
- 难以建立精确模型的系统
- 需要在线学习的场合
- 多变量耦合系统

## 优缺点 (Pros and Cons)

**优点**：
- 自学习、自适应能力强
- 不依赖精确数学模型
- 能处理复杂非线性
- 鲁棒性好

**缺点**：
- 计算量大
- 需要训练时间
- 可能陷入局部最优
- 参数初始化影响性能
- 实时性要求高

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <stdlib.h>

#define INPUT_NODES 2      // 输入层节点数
#define HIDDEN_NODES 4     // 隐层节点数
#define OUTPUT_NODES 3     // 输出层节点数（Kp, Ki, Kd）

typedef struct {
    // 网络权值
    float w1[INPUT_NODES][HIDDEN_NODES];   // 输入层到隐层权值
    float w2[HIDDEN_NODES][OUTPUT_NODES];  // 隐层到输出层权值
    float b1[HIDDEN_NODES];                // 隐层偏置
    float b2[OUTPUT_NODES];                // 输出层偏置
    
    // 网络输出
    float hidden[HIDDEN_NODES];            // 隐层输出
    float output[OUTPUT_NODES];            // 输出层输出（Kp, Ki, Kd）
    
    // 学习参数
    float learning_rate;                   // 学习率
    float momentum;                        // 动量因子
    
    // PID相关
    float dt;                              // 采样周期
    float integral;                        // 积分累积
    float prev_error;                      // 上次误差
    float prev_prev_error;                 // 上上次误差
    float output_min;                      // 输出下限
    float output_max;                      // 输出上限
    
    // 参数范围
    float kp_min, kp_max;
    float ki_min, ki_max;
    float kd_min, kd_max;
} NeuralPID_t;

/**
 * @brief Sigmoid激活函数
 */
static float sigmoid(float x) {
    return 1.0f / (1.0f + expf(-x));
}

/**
 * @brief Sigmoid导数
 */
static float sigmoid_derivative(float y) {
    return y * (1.0f - y);
}

/**
 * @brief 随机初始化权值
 */
static float random_weight(void) {
    return ((float)rand() / RAND_MAX) * 2.0f - 1.0f;  // [-1, 1]
}

/**
 * @brief 初始化神经网络PID
 */
void NeuralPID_Init(NeuralPID_t *pid, float learning_rate, float momentum, float dt,
                    float out_min, float out_max) {
    // 初始化权值
    for (int i = 0; i < INPUT_NODES; i++) {
        for (int j = 0; j < HIDDEN_NODES; j++) {
            pid->w1[i][j] = random_weight() * 0.5f;
        }
    }
    
    for (int i = 0; i < HIDDEN_NODES; i++) {
        for (int j = 0; j < OUTPUT_NODES; j++) {
            pid->w2[i][j] = random_weight() * 0.5f;
        }
        pid->b1[i] = random_weight() * 0.1f;
    }
    
    for (int i = 0; i < OUTPUT_NODES; i++) {
        pid->b2[i] = random_weight() * 0.1f;
    }
    
    pid->learning_rate = learning_rate;
    pid->momentum = momentum;
    pid->dt = dt;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_prev_error = 0.0f;
    pid->output_min = out_min;
    pid->output_max = out_max;
    
    // 设置PID参数范围
    pid->kp_min = 0.0f;
    pid->kp_max = 10.0f;
    pid->ki_min = 0.0f;
    pid->ki_max = 1.0f;
    pid->kd_min = 0.0f;
    pid->kd_max = 1.0f;
}

/**
 * @brief 神经网络前向传播
 */
static void forward_propagation(NeuralPID_t *pid, float error, float d_error) {
    float input[INPUT_NODES] = {error, d_error};
    
    // 输入层到隐层
    for (int j = 0; j < HIDDEN_NODES; j++) {
        float sum = pid->b1[j];
        for (int i = 0; i < INPUT_NODES; i++) {
            sum += input[i] * pid->w1[i][j];
        }
        pid->hidden[j] = sigmoid(sum);
    }
    
    // 隐层到输出层
    for (int k = 0; k < OUTPUT_NODES; k++) {
        float sum = pid->b2[k];
        for (int j = 0; j < HIDDEN_NODES; j++) {
            sum += pid->hidden[j] * pid->w2[j][k];
        }
        pid->output[k] = sigmoid(sum);
    }
    
    // 映射到PID参数范围
    // output[0] -> Kp, output[1] -> Ki, output[2] -> Kd
    pid->output[0] = pid->kp_min + pid->output[0] * (pid->kp_max - pid->kp_min);
    pid->output[1] = pid->ki_min + pid->output[1] * (pid->ki_max - pid->ki_min);
    pid->output[2] = pid->kd_min + pid->output[2] * (pid->kd_max - pid->kd_min);
}

/**
 * @brief 神经网络反向传播
 */
static void backward_propagation(NeuralPID_t *pid, float error, float d_error, float control_output) {
    float input[INPUT_NODES] = {error, d_error};
    
    // 简化的梯度计算（实际应用中需要系统雅可比矩阵）
    // 这里使用符号函数近似
    float sign_error = (error > 0) ? 1.0f : -1.0f;
    
    // 输出层误差
    float output_delta[OUTPUT_NODES];
    for (int k = 0; k < OUTPUT_NODES; k++) {
        // 简化的误差信号
        output_delta[k] = sign_error * error * sigmoid_derivative(pid->output[k]);
    }
    
    // 隐层误差
    float hidden_delta[HIDDEN_NODES];
    for (int j = 0; j < HIDDEN_NODES; j++) {
        float sum = 0.0f;
        for (int k = 0; k < OUTPUT_NODES; k++) {
            sum += output_delta[k] * pid->w2[j][k];
        }
        hidden_delta[j] = sum * sigmoid_derivative(pid->hidden[j]);
    }
    
    // 更新权值：隐层到输出层
    for (int j = 0; j < HIDDEN_NODES; j++) {
        for (int k = 0; k < OUTPUT_NODES; k++) {
            float delta_w = pid->learning_rate * output_delta[k] * pid->hidden[j];
            pid->w2[j][k] -= delta_w;
        }
    }
    
    // 更新权值：输入层到隐层
    for (int i = 0; i < INPUT_NODES; i++) {
        for (int j = 0; j < HIDDEN_NODES; j++) {
            float delta_w = pid->learning_rate * hidden_delta[j] * input[i];
            pid->w1[i][j] -= delta_w;
        }
    }
    
    // 更新偏置
    for (int j = 0; j < HIDDEN_NODES; j++) {
        pid->b1[j] -= pid->learning_rate * hidden_delta[j];
    }
    for (int k = 0; k < OUTPUT_NODES; k++) {
        pid->b2[k] -= pid->learning_rate * output_delta[k];
    }
}

/**
 * @brief 神经网络PID控制计算
 */
float NeuralPID_Update(NeuralPID_t *pid, float setpoint, float feedback) {
    // 计算误差
    float error = setpoint - feedback;
    float d_error = (error - pid->prev_error) / pid->dt;
    
    // 神经网络前向传播，得到PID参数
    forward_propagation(pid, error, d_error);
    
    float kp = pid->output[0];
    float ki = pid->output[1];
    float kd = pid->output[2];
    
    // PID计算
    float p_term = kp * error;
    pid->integral += ki * error * pid->dt;
    float d_term = kd * d_error;
    
    float control_output = p_term + pid->integral + d_term;
    
    // 输出限幅
    if (control_output > pid->output_max) {
        control_output = pid->output_max;
    } else if (control_output < pid->output_min) {
        control_output = pid->output_min;
    }
    
    // 反向传播更新权值
    backward_propagation(pid, error, d_error, control_output);
    
    // 更新历史数据
    pid->prev_prev_error = pid->prev_error;
    pid->prev_error = error;
    
    return control_output;
}

/**
 * @brief 获取当前PID参数
 */
void NeuralPID_GetParameters(NeuralPID_t *pid, float *kp, float *ki, float *kd) {
    *kp = pid->output[0];
    *ki = pid->output[1];
    *kd = pid->output[2];
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    NeuralPID_t pid;
    
    // 初始化：学习率=0.1, 动量=0.05, dt=0.01s, 输出范围[-100, 100]
    NeuralPID_Init(&pid, 0.1f, 0.05f, 0.01f, -100.0f, 100.0f);
    
    float setpoint = 50.0f;
    float feedback = 0.0f;
    
    for (int i = 0; i < 1000; i++) {
        float output = NeuralPID_Update(&pid, setpoint, feedback);
        
        // 监控PID参数变化
        float kp, ki, kd;
        NeuralPID_GetParameters(&pid, &kp, &ki, &kd);
        // printf("Kp=%.3f, Ki=%.3f, Kd=%.3f, Output=%.2f\n", kp, ki, kd, output);
    }
}
```

## 训练策略 (Training Strategy)

1. **离线训练**：使用历史数据预训练网络
2. **在线学习**：实时调整权值
3. **混合模式**：离线训练+在线微调

## 参考文献 (References)

1. Rumelhart, D. E., Hinton, G. E., & Williams, R. J. (1986). Learning representations by back-propagating errors. Nature, 323(6088), 533-536.
2. 刘金琨. (2011). 先进PID控制MATLAB仿真(第3版). 电子工业出版社.
3. Hunt, K. J., Sbarbaro, D., Żbikowski, R., & Gawthrop, P. J. (1992). Neural networks for control systems—A survey. Automatica, 28(6), 1083-1112.
4. 李士勇. (2009). 模糊控制·神经控制和智能控制论. 哈尔滨工业大学出版社.
