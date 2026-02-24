# 小波变换 / Wavelet Transform

## 概述 / Overview

小波变换是一种时频分析方法，能够同时提供信号的时域和频域信息。相比傅里叶变换，小波变换具有更好的时频局部化特性，适用于非平稳信号分析。

Wavelet transform is a time-frequency analysis method that provides both time and frequency domain information simultaneously. Compared to Fourier transform, wavelet transform has better time-frequency localization, suitable for non-stationary signal analysis.

## 数学原理 / Mathematical Principle

### 连续小波变换 / Continuous Wavelet Transform

$$W(a,b) = \frac{1}{\sqrt{|a|}} \int_{-\infty}^{\infty} x(t) \psi^*\left(\frac{t-b}{a}\right) dt$$

其中：
- $a$ 是尺度参数
- $b$ 是平移参数
- $\psi(t)$ 是母小波

### 离散小波变换 / Discrete Wavelet Transform

使用Mallat算法进行快速计算。

## 常用小波 / Common Wavelets

1. **Haar小波**：最简单的小波
2. **Daubechies小波**：紧支撑正交小波
3. **Morlet小波**：复小波，适合频率分析

## 算法实现 / Algorithm Implementation

### Haar小波变换 / Haar Wavelet Transform

```c
#include <stdint.h>
#include <math.h>

void haar_dwt(float* signal, float* approx, float* detail, uint32_t size) {
    uint32_t half = size / 2;
    
    for (uint32_t i = 0; i < half; i++) {
        // 近似系数（低频）
        approx[i] = (signal[2*i] + signal[2*i+1]) / sqrtf(2.0f);
        
        // 细节系数（高频）
        detail[i] = (signal[2*i] - signal[2*i+1]) / sqrtf(2.0f);
    }
}

void haar_idwt(float* approx, float* detail, float* signal, uint32_t size) {
    for (uint32_t i = 0; i < size; i++) {
        signal[2*i] = (approx[i] + detail[i]) / sqrtf(2.0f);
        signal[2*i+1] = (approx[i] - detail[i]) / sqrtf(2.0f);
    }
}
```

### 多层小波分解 / Multi-Level Decomposition

```c
typedef struct {
    float** approx_coeffs;   // 各层近似系数
    float** detail_coeffs;   // 各层细节系数
    uint32_t* sizes;         // 各层大小
    uint32_t levels;         // 分解层数
} WaveletDecomp;

WaveletDecomp* wavelet_decompose(float* signal, uint32_t size, uint32_t levels) {
    WaveletDecomp* decomp = (WaveletDecomp*)malloc(sizeof(WaveletDecomp));
    decomp->levels = levels;
    decomp->approx_coeffs = (float**)malloc(levels * sizeof(float*));
    decomp->detail_coeffs = (float**)malloc(levels * sizeof(float*));
    decomp->sizes = (uint32_t*)malloc(levels * sizeof(uint32_t));
    
    float* current = signal;
    uint32_t current_size = size;
    
    for (uint32_t level = 0; level < levels; level++) {
        uint32_t half = current_size / 2;
        decomp->sizes[level] = half;
        
        decomp->approx_coeffs[level] = (float*)malloc(half * sizeof(float));
        decomp->detail_coeffs[level] = (float*)malloc(half * sizeof(float));
        
        haar_dwt(current, 
                decomp->approx_coeffs[level],
                decomp->detail_coeffs[level],
                current_size);
        
        current = decomp->approx_coeffs[level];
        current_size = half;
    }
    
    return decomp;
}
```

## 使用示例 / Usage Example

### 信号去噪 / Signal Denoising

```c
#include "cal_wavelet.h"

// 软阈值去噪
float soft_threshold(float x, float threshold) {
    if (fabsf(x) <= threshold) {
        return 0.0f;
    } else if (x > threshold) {
        return x - threshold;
    } else {
        return x + threshold;
    }
}

void wavelet_denoise(float* signal, uint32_t size, float threshold) {
    // 3层小波分解
    WaveletDecomp* decomp = wavelet_decompose(signal, size, 3);
    
    // 对细节系数进行阈值处理
    for (uint32_t level = 0; level < decomp->levels; level++) {
        for (uint32_t i = 0; i < decomp->sizes[level]; i++) {
            decomp->detail_coeffs[level][i] = 
                soft_threshold(decomp->detail_coeffs[level][i], threshold);
        }
    }
    
    // 重构信号
    wavelet_reconstruct(decomp, signal);
    
    wavelet_free(decomp);
}

int main(void) {
    const uint32_t SIZE = 1024;
    
    // 含噪信号
    float signal[SIZE];
    for (uint32_t i = 0; i < SIZE; i++) {
        float t = i / 1000.0f;
        signal[i] = sinf(2.0f * PI * 50.0f * t) + 
                   0.5f * ((float)rand() / RAND_MAX - 0.5f);
    }
    
    // 小波去噪
    wavelet_denoise(signal, SIZE, 0.3f);
    
    return 0;
}
```

### 特征提取 / Feature Extraction

```c
typedef struct {
    float energy;
    float entropy;
    float mean;
    float std_dev;
} WaveletFeatures;

WaveletFeatures extract_wavelet_features(float* coeffs, uint32_t size) {
    WaveletFeatures features;
    
    // 能量
    features.energy = 0.0f;
    for (uint32_t i = 0; i < size; i++) {
        features.energy += coeffs[i] * coeffs[i];
    }
    
    // 均值
    features.mean = 0.0f;
    for (uint32_t i = 0; i < size; i++) {
        features.mean += coeffs[i];
    }
    features.mean /= size;
    
    // 标准差
    features.std_dev = 0.0f;
    for (uint32_t i = 0; i < size; i++) {
        float diff = coeffs[i] - features.mean;
        features.std_dev += diff * diff;
    }
    features.std_dev = sqrtf(features.std_dev / size);
    
    // 熵
    features.entropy = 0.0f;
    for (uint32_t i = 0; i < size; i++) {
        float p = fabsf(coeffs[i]) / features.energy;
        if (p > 0.0f) {
            features.entropy -= p * log2f(p);
        }
    }
    
    return features;
}
```

## 应用场景 / Applications

1. **信号去噪**：小波阈值去噪
2. **特征提取**：故障诊断、模式识别
3. **图像压缩**：JPEG2000
4. **边缘检测**：图像处理

## 性能指标 / Performance Metrics

- **计算复杂度**：O(N)（快速小波变换）
- **时频分辨率**：可调
- **正交性**：取决于小波类型

## 注意事项 / Notes

1. **边界处理**：需要处理信号边界效应
2. **小波选择**：根据应用选择合适的小波
3. **分解层数**：根据信号特性确定
4. **阈值选择**：影响去噪效果

## 参考文献 / References

1. Mallat, S. (1989). *A Theory for Multiresolution Signal Decomposition*
2. Daubechies, I. (1992). *Ten Lectures on Wavelets*

## 相关算法 / Related Algorithms

- [FFT](fft.md)
- [窗函数](window_functions.md)
- [希尔伯特变换](hilbert.md)
