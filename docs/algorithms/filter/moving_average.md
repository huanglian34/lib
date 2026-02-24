# 移动平均滤波器 (Moving Average Filter)

## 概述 (Overview)

移动平均滤波器是最简单的FIR滤波器，通过对最近N个采样值求平均来平滑信号。计算简单，易于实现，广泛应用于嵌入式系统。

## 数学原理 (Mathematical Principles)

### 基本公式

$$y(k) = \frac{1}{N} \sum_{i=0}^{N-1} x(k-i)$$

### 递推形式

$$y(k) = y(k-1) + \frac{x(k) - x(k-N)}{N}$$

### 频率响应

$$H(e^{j\omega}) = \frac{1}{N} \frac{\sin(N\omega/2)}{\sin(\omega/2)} e^{-j\omega(N-1)/2}$$

第一个零点在 $f = f_s/N$

## 算法步骤 (Algorithm Steps)

1. 将新采样值存入缓冲区
2. 计算缓冲区所有值的平均
3. 移除最旧的值
4. 返回平均值

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 | 影响 |
|------|------|--------|------|
| $N$ | 窗口长度 | 4 ~ 64 | 越大滤波越强 |
| $f_s$ | 采样频率 | 系统相关 | 决定频率特性 |

## 使用场景 (Use Cases)

- ADC采样平滑
- 传感器数据预处理
- 趋势分析
- 简单噪声抑制
- 资源受限的嵌入式系统

## 优缺点 (Pros and Cons)

**优点**：
- 实现极其简单
- 计算量小
- 线性相位
- 无稳定性问题

**缺点**：
- 需要较大缓冲区
- 频率响应不理想
- 对脉冲噪声敏感
- 延迟较大

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define MAX_WINDOW_SIZE 64

typedef struct {
    float buffer[MAX_WINDOW_SIZE];  // 数据缓冲区
    uint16_t window_size;           // 窗口大小
    uint16_t index;                 // 当前索引
    float sum;                      // 累加和
    bool filled;                    // 缓冲区是否填满
} MovingAverage_t;

/**
 * @brief 初始化移动平均滤波器
 */
void MovingAverage_Init(MovingAverage_t *ma, uint16_t window_size) {
    if (window_size > MAX_WINDOW_SIZE) {
        window_size = MAX_WINDOW_SIZE;
    }
    
    ma->window_size = window_size;
    ma->index = 0;
    ma->sum = 0.0f;
    ma->filled = false;
    
    memset(ma->buffer, 0, sizeof(ma->buffer));
}

/**
 * @brief 移动平均滤波更新
 */
float MovingAverage_Update(MovingAverage_t *ma, float input) {
    // 减去将被替换的旧值
    ma->sum -= ma->buffer[ma->index];
    
    // 存入新值
    ma->buffer[ma->index] = input;
    ma->sum += input;
    
    // 更新索引
    ma->index++;
    if (ma->index >= ma->window_size) {
        ma->index = 0;
        ma->filled = true;
    }
    
    // 计算平均值
    if (ma->filled) {
        return ma->sum / ma->window_size;
    } else {
        return ma->sum / (ma->index == 0 ? ma->window_size : ma->index);
    }
}

/**
 * @brief 重置滤波器
 */
void MovingAverage_Reset(MovingAverage_t *ma) {
    ma->index = 0;
    ma->sum = 0.0f;
    ma->filled = false;
    memset(ma->buffer, 0, sizeof(ma->buffer));
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    MovingAverage_t ma;
    
    // 初始化：窗口大小16
    MovingAverage_Init(&ma, 16);
    
    for (int i = 0; i < 1000; i++) {
        float noisy_signal = 50.0f + (rand() % 100 - 50) / 10.0f;
        float filtered = MovingAverage_Update(&ma, noisy_signal);
    }
}
```

## 参考文献 (References)

1. Smith, S. W. (1997). The Scientist and Engineer's Guide to Digital Signal Processing.
2. Oppenheim, A. V., & Schafer, R. W. (2010). Discrete-Time Signal Processing (3rd ed.). Pearson.
