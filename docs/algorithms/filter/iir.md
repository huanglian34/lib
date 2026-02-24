# IIR滤波器 (Infinite Impulse Response Filter)

## 概述 (Overview)

IIR滤波器是一种递归数字滤波器，其输出不仅依赖于当前和过去的输入，还依赖于过去的输出。相比FIR滤波器，IIR滤波器可以用较低的阶数实现相同的滤波效果。

## 数学原理 (Mathematical Principles)

### 差分方程

$$y(n) = \sum_{i=0}^{M} b_i x(n-i) - \sum_{j=1}^{N} a_j y(n-j)$$

### 传递函数

$$H(z) = \frac{Y(z)}{X(z)} = \frac{\sum_{i=0}^{M} b_i z^{-i}}{1 + \sum_{j=1}^{N} a_j z^{-j}}$$

### 直接I型结构

$$y(n) = b_0 x(n) + b_1 x(n-1) + \cdots + b_M x(n-M) - a_1 y(n-1) - \cdots - a_N y(n-N)$$

## 算法步骤 (Algorithm Steps)

1. 读取当前输入 $x(n)$
2. 计算前向部分：$\sum b_i x(n-i)$
3. 计算反馈部分：$\sum a_j y(n-j)$
4. 计算输出：$y(n) = \text{前向} - \text{反馈}$
5. 更新历史数据

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $M$ | 前向阶数 | 2 ~ 8 |
| $N$ | 反馈阶数 | 2 ~ 8 |
| $b_i$ | 前向系数 | 设计确定 |
| $a_j$ | 反馈系数 | 设计确定 |

## 使用场景 (Use Cases)

- 音频均衡器
- 通信系统滤波
- 控制系统
- 实时信号处理
- 资源受限系统

## 优缺点 (Pros and Cons)

**优点**：
- 阶数低，计算效率高
- 存储需求小
- 可实现任意频率响应
- 模拟滤波器易于转换

**缺点**：
- 可能不稳定
- 相位非线性
- 对系数量化敏感
- 设计较复杂

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define MAX_ORDER 8

typedef struct {
    uint8_t order_b;           // 前向阶数
    uint8_t order_a;           // 反馈阶数
    float b[MAX_ORDER + 1];    // 前向系数
    float a[MAX_ORDER + 1];    // 反馈系数
    float x[MAX_ORDER + 1];    // 输入历史
    float y[MAX_ORDER + 1];    // 输出历史
    bool initialized;
} IIR_Filter_t;

/**
 * @brief 初始化IIR滤波器
 */
void IIR_Init(IIR_Filter_t *iir, float *b_coeff, uint8_t order_b,
              float *a_coeff, uint8_t order_a) {
    iir->order_b = order_b;
    iir->order_a = order_a;
    
    // 复制系数
    for (uint8_t i = 0; i <= order_b; i++) {
        iir->b[i] = b_coeff[i];
    }
    for (uint8_t i = 0; i <= order_a; i++) {
        iir->a[i] = a_coeff[i];
    }
    
    // 初始化历史数据
    memset(iir->x, 0, sizeof(iir->x));
    memset(iir->y, 0, sizeof(iir->y));
    iir->initialized = false;
}

/**
 * @brief IIR滤波更新
 */
float IIR_Update(IIR_Filter_t *iir, float input) {
    // 更新输入历史
    for (uint8_t i = iir->order_b; i > 0; i--) {
        iir->x[i] = iir->x[i - 1];
    }
    iir->x[0] = input;
    
    // 计算输出
    float output = 0.0f;
    
    // 前向部分
    for (uint8_t i = 0; i <= iir->order_b; i++) {
        output += iir->b[i] * iir->x[i];
    }
    
    // 反馈部分
    for (uint8_t i = 1; i <= iir->order_a; i++) {
        output -= iir->a[i] * iir->y[i];
    }
    
    // 更新输出历史
    for (uint8_t i = iir->order_a; i > 0; i--) {
        iir->y[i] = iir->y[i - 1];
    }
    iir->y[0] = output;
    
    return output;
}

/**
 * @brief 重置滤波器
 */
void IIR_Reset(IIR_Filter_t *iir) {
    memset(iir->x, 0, sizeof(iir->x));
    memset(iir->y, 0, sizeof(iir->y));
    iir->initialized = false;
}

/**
 * @brief 使用示例 - 2阶低通滤波器
 */
void example_2nd_order_lpf(void) {
    IIR_Filter_t iir;
    
    // 2阶Butterworth低通滤波器系数（示例）
    float b[] = {0.0201f, 0.0402f, 0.0201f};  // 3个系数
    float a[] = {1.0f, -1.5610f, 0.6414f};    // 3个系数（a[0]=1）
    
    IIR_Init(&iir, b, 2, a, 2);
    
    for (int i = 0; i < 1000; i++) {
        float input = 50.0f + (rand() % 100 - 50) / 10.0f;
        float output = IIR_Update(&iir, input);
    }
}
```

## 稳定性检查 (Stability Check)

IIR滤波器稳定的充要条件：所有极点在单位圆内。

检查方法：
1. 求解特征方程 $1 + \sum a_j z^{-j} = 0$
2. 确保所有根的模 $|z_i| < 1$

## 参考文献 (References)

1. Oppenheim, A. V., & Schafer, R. W. (2010). Discrete-Time Signal Processing (3rd ed.). Pearson.
2. Proakis, J. G., & Manolakis, D. G. (2007). Digital Signal Processing (4th ed.). Pearson.
3. Parks, T. W., & Burrus, C. S. (1987). Digital Filter Design. Wiley.
