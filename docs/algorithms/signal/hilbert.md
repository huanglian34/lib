# 希尔伯特变换 / Hilbert Transform

## 概述 / Overview

希尔伯特变换用于计算信号的解析表示，提取瞬时幅度和瞬时相位。广泛应用于信号包络检测、调制解调和故障诊断。

Hilbert transform is used to compute the analytic representation of signals, extracting instantaneous amplitude and phase. Widely used in envelope detection, modulation/demodulation, and fault diagnosis.

## 数学原理 / Mathematical Principle

### 希尔伯特变换定义 / Definition

$$\hat{x}(t) = \frac{1}{\pi} \int_{-\infty}^{\infty} \frac{x(\tau)}{t-\tau} d\tau$$

### 解析信号 / Analytic Signal

$$z(t) = x(t) + j\hat{x}(t)$$

瞬时幅度：$A(t) = |z(t)| = \sqrt{x^2(t) + \hat{x}^2(t)}$

瞬时相位：$\phi(t) = \arctan\left(\frac{\hat{x}(t)}{x(t)}\right)$

## 算法实现 / Algorithm Implementation

```c
#include "cal_fft.h"

typedef struct {
    float amplitude;
    float phase;
} InstantaneousParams;

void hilbert_transform(FFTContext* ctx,
                      float* signal,
                      Complex* analytic_signal) {
    uint32_t N = ctx->size;
    
    // FFT
    Complex spectrum[N];
    fft_compute(ctx, signal, spectrum);
    
    // 希尔伯特变换：频域乘以-j*sign(f)
    for (uint32_t k = 0; k < N; k++) {
        if (k == 0 || k == N/2) {
            // DC和Nyquist分量保持不变
            continue;
        } else if (k < N/2) {
            // 正频率：乘以-j (实部和虚部交换，实部取反)
            float temp = spectrum[k].real;
            spectrum[k].real = spectrum[k].imag;
            spectrum[k].imag = -temp;
        } else {
            // 负频率：乘以j
            float temp = spectrum[k].real;
            spectrum[k].real = -spectrum[k].imag;
            spectrum[k].imag = temp;
        }
    }
    
    // IFFT得到解析信号
    ifft_compute(ctx, spectrum, analytic_signal);
}

InstantaneousParams hilbert_instantaneous(Complex analytic) {
    InstantaneousParams params;
    
    params.amplitude = complex_magnitude(analytic);
    params.phase = complex_phase(analytic);
    
    return params;
}
```

## 使用示例 / Usage Example

```c
#include "cal_hilbert.h"

int main(void) {
    const uint32_t SIZE = 1024;
    const float SAMPLE_RATE = 10000.0f;
    
    FFTContext* fft = fft_init(SIZE);
    
    // 调幅信号
    float signal[SIZE];
    for (uint32_t i = 0; i < SIZE; i++) {
        float t = i / SAMPLE_RATE;
        float carrier = sinf(2.0f * PI * 1000.0f * t);
        float envelope = 1.0f + 0.5f * sinf(2.0f * PI * 50.0f * t);
        signal[i] = envelope * carrier;
    }
    
    // 希尔伯特变换
    Complex analytic[SIZE];
    hilbert_transform(fft, signal, analytic);
    
    // 提取包络
    float envelope[SIZE];
    for (uint32_t i = 0; i < SIZE; i++) {
        InstantaneousParams params = hilbert_instantaneous(analytic[i]);
        envelope[i] = params.amplitude;
    }
    
    fft_free(fft);
    return 0;
}
```

## 应用场景 / Applications

1. **包络检测**：AM信号解调
2. **瞬时频率**：FM信号分析
3. **故障诊断**：轴承故障检测

## 相关算法 / Related Algorithms

- [FFT](fft.md)
- [IFFT](ifft.md)
