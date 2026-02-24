# 逆快速傅里叶变换 / Inverse Fast Fourier Transform (IFFT)

## 概述 / Overview

逆快速傅里叶变换(IFFT)是FFT的逆运算，将频域信号转换回时域信号。广泛应用于信号合成、滤波器设计和通信系统。

Inverse Fast Fourier Transform (IFFT) is the inverse operation of FFT, converting frequency domain signals back to time domain. Widely used in signal synthesis, filter design, and communication systems.

## 数学原理 / Mathematical Principle

### 逆离散傅里叶变换 / Inverse DFT

$$x[n] = \frac{1}{N}\sum_{k=0}^{N-1} X[k] \cdot e^{j2\pi kn/N}$$

### IFFT与FFT的关系 / Relationship

IFFT可以通过FFT实现：

$$\text{IFFT}(X) = \frac{1}{N} \cdot \text{conj}(\text{FFT}(\text{conj}(X)))$$

## 算法实现 / Algorithm Implementation

```c
#include "cal_fft.h"

void ifft_compute(FFTContext* ctx, Complex* input, Complex* output) {
    uint32_t N = ctx->size;
    
    // 共轭输入
    for (uint32_t i = 0; i < N; i++) {
        ctx->data[i].real = input[i].real;
        ctx->data[i].imag = -input[i].imag;
    }
    
    // 执行FFT
    fft_compute(ctx, ctx->data, output);
    
    // 共轭输出并归一化
    for (uint32_t i = 0; i < N; i++) {
        output[i].real = output[i].real / N;
        output[i].imag = -output[i].imag / N;
    }
}
```

## 使用示例 / Usage Example

```c
#include "cal_fft.h"
#include "cal_ifft.h"

int main(void) {
    const uint32_t SIZE = 512;
    
    FFTContext* fft = fft_init(SIZE);
    
    // 原始信号
    float signal[SIZE];
    for (uint32_t i = 0; i < SIZE; i++) {
        signal[i] = sinf(2.0f * PI * 50.0f * i / 1000.0f);
    }
    
    // FFT
    Complex spectrum[SIZE];
    fft_compute(fft, signal, spectrum);
    
    // 频域处理（例如滤波）
    for (uint32_t i = 100; i < SIZE; i++) {
        spectrum[i].real = 0.0f;
        spectrum[i].imag = 0.0f;
    }
    
    // IFFT恢复时域信号
    Complex reconstructed[SIZE];
    ifft_compute(fft, spectrum, reconstructed);
    
    // 提取实部
    for (uint32_t i = 0; i < SIZE; i++) {
        signal[i] = reconstructed[i].real;
    }
    
    fft_free(fft);
    return 0;
}
```

## 应用场景 / Applications

1. **频域滤波**：FFT → 滤波 → IFFT
2. **信号合成**：从频谱合成时域信号
3. **OFDM调制**：多载波通信

## 相关算法 / Related Algorithms

- [快速傅里叶变换](fft.md)
- [窗函数](window_functions.md)
