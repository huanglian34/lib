# FIR滤波器 (Finite Impulse Response Filter)

## 概述 (Overview)

FIR滤波器是一种非递归数字滤波器，其输出仅依赖于当前和过去的输入。FIR滤波器具有线性相位特性，始终稳定，广泛应用于需要精确相位控制的场合。

## 数学原理 (Mathematical Principles)

### 差分方程

$$y(n) = \sum_{k=0}^{N-1} h(k) x(n-k)$$

其中：
- $h(k)$ - 滤波器系数（脉冲响应）
- $N$ - 滤波器阶数

### 传递函数

$$H(z) = \sum_{k=0}^{N-1} h(k) z^{-k}$$

### 频率响应

$$H(e^{j\omega}) = \sum_{k=0}^{N-1} h(k) e^{-j\omega k}$$

## 算法步骤 (Algorithm Steps)

1. 读取当前输入 $x(n)$
2. 将输入存入缓冲区
3. 计算卷积和：$y(n) = \sum h(k) x(n-k)$
4. 移动缓冲区指针
5. 输出滤波结果

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $N$ | 滤波器阶数 | 8 ~ 128 |
| $h(k)$ | 滤波器系数 | 设计确定 |
| 窗函数 | 设计方法 | 汉明/汉宁/凯泽 |

## 使用场景 (Use Cases)

- 音频信号处理
- 图像处理
- 通信系统
- 需要线性相位的场合
- 数据采集系统
- 抗混叠滤波

## 优缺点 (Pros and Cons)

**优点**：
- 始终稳定
- 线性相位（对称系数）
- 易于设计和实现
- 对系数量化不敏感
- 无反馈，不会振荡

**缺点**：
- 阶数高，计算量大
- 存储需求大
- 延迟较大
- 实现相同性能需要更多资源

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define MAX_FIR_ORDER 128

typedef struct {
    uint16_t order;                    // 滤波器阶数
    float coeffs[MAX_FIR_ORDER];       // 滤波器系数
    float buffer[MAX_FIR_ORDER];       // 输入缓冲区
    uint16_t index;                    // 当前索引
} FIR_Filter_t;

/**
 * @brief 初始化FIR滤波器
 */
void FIR_Init(FIR_Filter_t *fir, float *coeffs, uint16_t order) {
    if (order > MAX_FIR_ORDER) {
        order = MAX_FIR_ORDER;
    }
    
    fir->order = order;
    fir->index = 0;
    
    // 复制系数
    memcpy(fir->coeffs, coeffs, order * sizeof(float));
    
    // 清空缓冲区
    memset(fir->buffer, 0, sizeof(fir->buffer));
}

/**
 * @brief FIR滤波更新（直接形式）
 */
float FIR_Update(FIR_Filter_t *fir, float input) {
    // 存入新输入
    fir->buffer[fir->index] = input;
    
    // 计算卷积和
    float output = 0.0f;
    uint16_t buf_idx = fir->index;
    
    for (uint16_t i = 0; i < fir->order; i++) {
        output += fir->coeffs[i] * fir->buffer[buf_idx];
        
        // 循环缓冲区索引
        if (buf_idx == 0) {
            buf_idx = fir->order - 1;
        } else {
            buf_idx--;
        }
    }
    
    // 更新索引
    fir->index++;
    if (fir->index >= fir->order) {
        fir->index = 0;
    }
    
    return output;
}

/**
 * @brief 重置滤波器
 */
void FIR_Reset(FIR_Filter_t *fir) {
    fir->index = 0;
    memset(fir->buffer, 0, sizeof(fir->buffer));
}

/**
 * @brief 使用示例 - 低通滤波器
 */
void example_lowpass(void) {
    FIR_Filter_t fir;
    
    // 9阶低通滤波器系数（汉明窗设计，fc=0.2）
    float coeffs[] = {
        -0.0119f, -0.0148f, 0.0000f, 0.0590f, 0.1258f,
         0.1590f, 0.1258f, 0.0590f, 0.0000f, -0.0148f, -0.0119f
    };
    
    FIR_Init(&fir, coeffs, 11);
    
    for (int i = 0; i < 1000; i++) {
        float input = 50.0f + (rand() % 100 - 50) / 10.0f;
        float output = FIR_Update(&fir, input);
    }
}

/**
 * @brief 使用示例 - 带通滤波器
 */
void example_bandpass(void) {
    FIR_Filter_t fir;
    
    // 带通滤波器系数（示例）
    float coeffs[21];  // 需要通过设计工具生成
    
    FIR_Init(&fir, coeffs, 21);
    
    for (int i = 0; i < 1000; i++) {
        float input = /* 读取信号 */;
        float output = FIR_Update(&fir, input);
    }
}
```

## 设计方法 (Design Methods)

### 1. 窗函数法

**步骤**：
1. 确定理想频率响应 $H_d(e^{j\omega})$
2. 计算理想脉冲响应 $h_d(n)$
3. 选择窗函数 $w(n)$
4. 得到实际系数：$h(n) = h_d(n) \cdot w(n)$

**常用窗函数**：
- 矩形窗：过渡带窄，阻带衰减小
- 汉明窗：折中选择
- 汉宁窗：阻带衰减好
- 凯泽窗：可调参数，灵活

### 2. 频率采样法

在频域均匀采样，然后IDFT得到时域系数。

### 3. 最优设计法

使用Parks-McClellan算法（等波纹设计）。

## 线性相位条件 (Linear Phase Condition)

FIR滤波器具有线性相位的条件：系数对称或反对称

**对称**：$h(n) = h(N-1-n)$
- 适用于低通、高通、带通

**反对称**：$h(n) = -h(N-1-n)$
- 适用于微分器、希尔伯特变换

## 计算优化 (Computational Optimization)

### 对称系数优化

对于对称系数，可减少一半乘法：
```c
float FIR_Update_Symmetric(FIR_Filter_t *fir, float input) {
    fir->buffer[fir->index] = input;
    
    float output = 0.0f;
    uint16_t half = fir->order / 2;
    
    // 利用对称性
    for (uint16_t i = 0; i < half; i++) {
        uint16_t idx1 = (fir->index + i) % fir->order;
        uint16_t idx2 = (fir->index + fir->order - 1 - i) % fir->order;
        output += fir->coeffs[i] * (fir->buffer[idx1] + fir->buffer[idx2]);
    }
    
    // 中间项（奇数阶）
    if (fir->order % 2 == 1) {
        uint16_t mid_idx = (fir->index + half) % fir->order;
        output += fir->coeffs[half] * fir->buffer[mid_idx];
    }
    
    fir->index = (fir->index + 1) % fir->order;
    return output;
}
```

## 参考文献 (References)

1. Oppenheim, A. V., & Schafer, R. W. (2010). Discrete-Time Signal Processing (3rd ed.). Pearson.
2. Parks, T. W., & Burrus, C. S. (1987). Digital Filter Design. Wiley.
3. McClellan, J. H., Parks, T. W., & Rabiner, L. R. (1973). A computer program for designing optimum FIR linear phase digital filters. IEEE Transactions on Audio and Electroacoustics, 21(6), 506-526.
4. Lyons, R. G. (2011). Understanding Digital Signal Processing (3rd ed.). Prentice Hall.
