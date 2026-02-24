# 巴特沃斯滤波器 (Butterworth Filter)

## 概述 (Overview)

巴特沃斯滤波器是一种具有最大平坦幅频响应的滤波器，通带内没有纹波，过渡带平滑。是最常用的IIR滤波器之一。

## 数学原理 (Mathematical Principles)

### 幅频响应

$$|H(j\omega)|^2 = \frac{1}{1 + (\omega/\omega_c)^{2n}}$$

其中：
- $n$ - 滤波器阶数
- $\omega_c$ - 截止频率（-3dB点）

### 传递函数

n阶Butterworth低通滤波器：
$$H(s) = \frac{\omega_c^n}{\prod_{k=1}^n (s - s_k)}$$

极点位置：
$$s_k = \omega_c e^{j\pi(2k+n-1)/(2n)}, \quad k = 1,2,\ldots,n$$

## 算法步骤 (Algorithm Steps)

1. 确定滤波器阶数和截止频率
2. 计算模拟滤波器系数
3. 双线性变换到数字域
4. 实现差分方程滤波

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $n$ | 阶数 | 2 ~ 8 |
| $f_c$ | 截止频率 | 根据应用 |
| $f_s$ | 采样频率 | $> 2f_c$ |

## 使用场景 (Use Cases)

- 音频信号处理
- 抗混叠滤波
- 数据采集系统
- 通信系统

## 优缺点 (Pros and Cons)

**优点**：
- 通带最大平坦
- 相位响应平滑
- 设计方法成熟

**缺点**：
- 过渡带较宽
- 阶数高时计算量大
- 相位非线性

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <math.h>

// 2阶Butterworth低通滤波器（最常用）
typedef struct {
    float b0, b1, b2;
    float a1, a2;
    float x[3], y[3];
    bool initialized;
} Butterworth2nd_t;

void Butterworth2nd_Init(Butterworth2nd_t *filter, float cutoff_freq, float sample_freq) {
    float omega_c = 2.0f * M_PI * cutoff_freq;
    float omega_s = 2.0f * M_PI * sample_freq;
    float K = tanf(omega_c / omega_s / 2.0f);
    float K2 = K * K;
    float sqrt2 = sqrtf(2.0f);
    float norm = 1.0f / (1.0f + sqrt2 * K + K2);
    
    filter->b0 = K2 * norm;
    filter->b1 = 2.0f * filter->b0;
    filter->b2 = filter->b0;
    filter->a1 = 2.0f * (K2 - 1.0f) * norm;
    filter->a2 = (1.0f - sqrt2 * K + K2) * norm;
    
    filter->x[0] = filter->x[1] = filter->x[2] = 0.0f;
    filter->y[0] = filter->y[1] = filter->y[2] = 0.0f;
    filter->initialized = false;
}

float Butterworth2nd_Update(Butterworth2nd_t *filter, float input) {
    if (!filter->initialized) {
        filter->x[0] = filter->x[1] = filter->x[2] = input;
        filter->y[0] = filter->y[1] = filter->y[2] = input;
        filter->initialized = true;
        return input;
    }
    
    filter->x[2] = filter->x[1];
    filter->x[1] = filter->x[0];
    filter->x[0] = input;
    
    float output = filter->b0 * filter->x[0]
                 + filter->b1 * filter->x[1]
                 + filter->b2 * filter->x[2]
                 - filter->a1 * filter->y[1]
                 - filter->a2 * filter->y[2];
    
    filter->y[2] = filter->y[1];
    filter->y[1] = filter->y[0];
    filter->y[0] = output;
    
    return output;
}
```

## 参考文献 (References)

1. Butterworth, S. (1930). On the theory of filter amplifiers. Wireless Engineer, 7, 536-541.
2. Oppenheim, A. V., & Schafer, R. W. (2010). Discrete-Time Signal Processing (3rd ed.). Pearson.
3. Parks, T. W., & Burrus, C. S. (1987). Digital Filter Design. Wiley.
