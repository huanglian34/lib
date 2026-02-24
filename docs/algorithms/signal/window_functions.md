# 窗函数 / Window Functions

## 概述 / Overview

窗函数用于信号处理中减少频谱泄漏，通过对信号进行加权来改善频谱分析的质量。不同的窗函数在主瓣宽度和旁瓣抑制之间有不同的权衡。

Window functions are used in signal processing to reduce spectral leakage by weighting signals to improve spectrum analysis quality. Different window functions offer different trade-offs between main lobe width and sidelobe suppression.

## 常用窗函数 / Common Window Functions

### 1. 矩形窗 / Rectangular Window

最简单的窗函数，无加权。

$$w[n] = 1, \quad 0 \leq n < N$$

### 2. 汉宁窗 / Hanning Window

$$w[n] = 0.5 \left(1 - \cos\left(\frac{2\pi n}{N-1}\right)\right)$$

### 3. 汉明窗 / Hamming Window

$$w[n] = 0.54 - 0.46 \cos\left(\frac{2\pi n}{N-1}\right)$$

### 4. 布莱克曼窗 / Blackman Window

$$w[n] = 0.42 - 0.5 \cos\left(\frac{2\pi n}{N-1}\right) + 0.08 \cos\left(\frac{4\pi n}{N-1}\right)$$

### 5. 凯泽窗 / Kaiser Window

$$w[n] = \frac{I_0\left(\beta\sqrt{1-\left(\frac{2n}{N-1}-1\right)^2}\right)}{I_0(\beta)}$$

其中 $I_0$ 是零阶修正贝塞尔函数。

## 算法实现 / Algorithm Implementation

### 数据结构 / Data Structure

```c
#include <math.h>
#include <stdint.h>

typedef enum {
    WINDOW_RECTANGULAR,
    WINDOW_HANNING,
    WINDOW_HAMMING,
    WINDOW_BLACKMAN,
    WINDOW_KAISER,
    WINDOW_BARTLETT,
    WINDOW_FLAT_TOP
} WindowType;

typedef struct {
    WindowType type;
    float* coefficients;
    uint32_t size;
    float beta;              // Kaiser窗参数
} WindowFunction;
```

### 初始化函数 / Initialization Function

```c
#define PI 3.14159265358979323846f

WindowFunction* window_create(WindowType type, uint32_t size, float beta) {
    WindowFunction* win = (WindowFunction*)malloc(sizeof(WindowFunction));
    win->type = type;
    win->size = size;
    win->beta = beta;
    win->coefficients = (float*)malloc(size * sizeof(float));
    
    // 生成窗函数系数
    switch (type) {
        case WINDOW_RECTANGULAR:
            window_rectangular(win->coefficients, size);
            break;
        case WINDOW_HANNING:
            window_hanning(win->coefficients, size);
            break;
        case WINDOW_HAMMING:
            window_hamming(win->coefficients, size);
            break;
        case WINDOW_BLACKMAN:
            window_blackman(win->coefficients, size);
            break;
        case WINDOW_KAISER:
            window_kaiser(win->coefficients, size, beta);
            break;
        case WINDOW_BARTLETT:
            window_bartlett(win->coefficients, size);
            break;
        case WINDOW_FLAT_TOP:
            window_flat_top(win->coefficients, size);
            break;
    }
    
    return win;
}

void window_free(WindowFunction* win) {
    if (win) {
        free(win->coefficients);
        free(win);
    }
}
```

### 矩形窗 / Rectangular Window

```c
void window_rectangular(float* window, uint32_t size) {
    for (uint32_t n = 0; n < size; n++) {
        window[n] = 1.0f;
    }
}
```

### 汉宁窗 / Hanning Window

```c
void window_hanning(float* window, uint32_t size) {
    for (uint32_t n = 0; n < size; n++) {
        window[n] = 0.5f * (1.0f - cosf(2.0f * PI * n / (size - 1)));
    }
}
```

### 汉明窗 / Hamming Window

```c
void window_hamming(float* window, uint32_t size) {
    for (uint32_t n = 0; n < size; n++) {
        window[n] = 0.54f - 0.46f * cosf(2.0f * PI * n / (size - 1));
    }
}
```

### 布莱克曼窗 / Blackman Window

```c
void window_blackman(float* window, uint32_t size) {
    for (uint32_t n = 0; n < size; n++) {
        float x = 2.0f * PI * n / (size - 1);
        window[n] = 0.42f - 0.5f * cosf(x) + 0.08f * cosf(2.0f * x);
    }
}
```

### 凯泽窗 / Kaiser Window

```c
// 零阶修正贝塞尔函数
float bessel_i0(float x) {
    float sum = 1.0f;
    float term = 1.0f;
    float x_half_squared = (x * x) / 4.0f;
    
    for (int k = 1; k < 50; k++) {
        term *= x_half_squared / (k * k);
        sum += term;
        if (term < 1e-8f * sum) break;
    }
    
    return sum;
}

void window_kaiser(float* window, uint32_t size, float beta) {
    float i0_beta = bessel_i0(beta);
    
    for (uint32_t n = 0; n < size; n++) {
        float x = 2.0f * n / (size - 1) - 1.0f;
        float arg = beta * sqrtf(1.0f - x * x);
        window[n] = bessel_i0(arg) / i0_beta;
    }
}
```

### 巴特利特窗 / Bartlett Window

```c
void window_bartlett(float* window, uint32_t size) {
    for (uint32_t n = 0; n < size; n++) {
        if (n < size / 2) {
            window[n] = 2.0f * n / (size - 1);
        } else {
            window[n] = 2.0f - 2.0f * n / (size - 1);
        }
    }
}
```

### 平顶窗 / Flat Top Window

```c
void window_flat_top(float* window, uint32_t size) {
    const float a0 = 0.21557895f;
    const float a1 = 0.41663158f;
    const float a2 = 0.277263158f;
    const float a3 = 0.083578947f;
    const float a4 = 0.006947368f;
    
    for (uint32_t n = 0; n < size; n++) {
        float x = 2.0f * PI * n / (size - 1);
        window[n] = a0 - a1 * cosf(x) + a2 * cosf(2.0f * x) -
                    a3 * cosf(3.0f * x) + a4 * cosf(4.0f * x);
    }
}
```

### 应用窗函数 / Apply Window Function

```c
void window_apply(WindowFunction* win, float* signal, float* output) {
    for (uint32_t n = 0; n < win->size; n++) {
        output[n] = signal[n] * win->coefficients[n];
    }
}

// 原地应用
void window_apply_inplace(WindowFunction* win, float* signal) {
    for (uint32_t n = 0; n < win->size; n++) {
        signal[n] *= win->coefficients[n];
    }
}
```

### 窗函数特性计算 / Window Characteristics

```c
typedef struct {
    float coherent_gain;     // 相干增益
    float enbw;              // 等效噪声带宽
    float scallop_loss;      // 扇贝损失 (dB)
    float worst_case_loss;   // 最坏情况损失 (dB)
} WindowCharacteristics;

void window_calculate_characteristics(WindowFunction* win,
                                     WindowCharacteristics* chars) {
    float sum = 0.0f;
    float sum_sq = 0.0f;
    
    for (uint32_t n = 0; n < win->size; n++) {
        sum += win->coefficients[n];
        sum_sq += win->coefficients[n] * win->coefficients[n];
    }
    
    // 相干增益
    chars->coherent_gain = sum / win->size;
    
    // 等效噪声带宽
    chars->enbw = win->size * sum_sq / (sum * sum);
    
    // 扇贝损失（近似）
    switch (win->type) {
        case WINDOW_RECTANGULAR:
            chars->scallop_loss = -3.92f;
            break;
        case WINDOW_HANNING:
            chars->scallop_loss = -1.42f;
            break;
        case WINDOW_HAMMING:
            chars->scallop_loss = -1.78f;
            break;
        case WINDOW_BLACKMAN:
            chars->scallop_loss = -1.13f;
            break;
        default:
            chars->scallop_loss = -2.0f;
            break;
    }
}
```

## 使用示例 / Usage Example

### 基本使用 / Basic Usage

```c
#include "cal_window_functions.h"
#include "cal_fft.h"

int main(void) {
    const uint32_t SIZE = 1024;
    
    // 创建汉宁窗
    WindowFunction* hanning = window_create(WINDOW_HANNING, SIZE, 0.0f);
    
    // 准备信号
    float signal[SIZE];
    for (uint32_t i = 0; i < SIZE; i++) {
        signal[i] = sinf(2.0f * PI * 50.0f * i / 1000.0f);
    }
    
    // 应用窗函数
    float windowed_signal[SIZE];
    window_apply(hanning, signal, windowed_signal);
    
    // 进行FFT分析
    FFTContext* fft = fft_init(SIZE);
    float magnitude[SIZE / 2 + 1];
    fft_real(fft, windowed_signal, magnitude, NULL);
    
    // 清理
    window_free(hanning);
    fft_free(fft);
    
    return 0;
}
```

### 窗函数比较 / Window Comparison

```c
#include "cal_window_functions.h"

void compare_windows(void) {
    const uint32_t SIZE = 512;
    WindowType types[] = {
        WINDOW_RECTANGULAR,
        WINDOW_HANNING,
        WINDOW_HAMMING,
        WINDOW_BLACKMAN
    };
    const char* names[] = {
        "Rectangular",
        "Hanning",
        "Hamming",
        "Blackman"
    };
    
    printf("Window Function Comparison:\n");
    printf("%-15s %12s %12s %12s\n",
           "Window", "Coh. Gain", "ENBW", "Scallop Loss");
    printf("---------------------------------------------------\n");
    
    for (int i = 0; i < 4; i++) {
        WindowFunction* win = window_create(types[i], SIZE, 0.0f);
        WindowCharacteristics chars;
        window_calculate_characteristics(win, &chars);
        
        printf("%-15s %12.4f %12.4f %12.2f dB\n",
               names[i],
               chars.coherent_gain,
               chars.enbw,
               chars.scallop_loss);
        
        window_free(win);
    }
}
```

### 凯泽窗参数选择 / Kaiser Window Parameter Selection

```c
#include "cal_window_functions.h"

// 根据所需旁瓣抑制计算beta参数
float kaiser_beta_from_attenuation(float attenuation_db) {
    if (attenuation_db > 50.0f) {
        return 0.1102f * (attenuation_db - 8.7f);
    } else if (attenuation_db >= 21.0f) {
        return 0.5842f * powf(attenuation_db - 21.0f, 0.4f) +
               0.07886f * (attenuation_db - 21.0f);
    } else {
        return 0.0f;
    }
}

int main(void) {
    const uint32_t SIZE = 1024;
    
    // 需要60dB旁瓣抑制
    float beta = kaiser_beta_from_attenuation(60.0f);
    printf("Kaiser beta for 60dB attenuation: %.4f\n", beta);
    
    // 创建凯泽窗
    WindowFunction* kaiser = window_create(WINDOW_KAISER, SIZE, beta);
    
    // 使用窗函数...
    
    window_free(kaiser);
    return 0;
}
```

## 窗函数选择指南 / Window Selection Guide

| 窗函数 | 主瓣宽度 | 旁瓣抑制 | 应用场景 |
|--------|----------|----------|----------|
| 矩形窗 | 最窄 | -13 dB | 瞬态信号 |
| 汉宁窗 | 中等 | -31 dB | 通用频谱分析 |
| 汉明窗 | 中等 | -43 dB | 窄带信号 |
| 布莱克曼窗 | 较宽 | -58 dB | 高动态范围 |
| 凯泽窗 | 可调 | 可调 | 自定义需求 |
| 平顶窗 | 最宽 | -70 dB | 幅度测量 |

## 性能指标 / Performance Metrics

- **计算复杂度**：O(N)
- **内存需求**：O(N)
- **精度**：取决于浮点精度

## 注意事项 / Notes

1. **能量归一化**：某些应用需要对窗函数进行能量归一化
2. **重叠处理**：STFT中使用50%-75%重叠
3. **幅度校正**：需要根据相干增益校正幅度测量
4. **频率分辨率**：窗函数会降低频率分辨率

## 参考文献 / References

1. Harris, F. J. (1978). *On the Use of Windows for Harmonic Analysis with the Discrete Fourier Transform*
2. Oppenheim, A. V., & Schafer, R. W. (2009). *Discrete-Time Signal Processing*

## 相关算法 / Related Algorithms

- [快速傅里叶变换](fft.md)
- [短时傅里叶变换](stft.md)
- [小波变换](wavelet.md)
