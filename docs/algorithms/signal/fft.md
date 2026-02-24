# 快速傅里叶变换 / Fast Fourier Transform (FFT)

## 概述 / Overview

快速傅里叶变换(FFT)是一种高效计算离散傅里叶变换(DFT)的算法，将计算复杂度从O(N²)降低到O(N log N)，广泛应用于频谱分析、滤波和信号处理。

Fast Fourier Transform (FFT) is an efficient algorithm for computing the Discrete Fourier Transform (DFT), reducing computational complexity from O(N²) to O(N log N), widely used in spectrum analysis, filtering, and signal processing.

## 数学原理 / Mathematical Principle

### 离散傅里叶变换 / Discrete Fourier Transform

$$X[k] = \sum_{n=0}^{N-1} x[n] \cdot e^{-j2\pi kn/N}, \quad k = 0, 1, ..., N-1$$

### Cooley-Tukey算法 / Cooley-Tukey Algorithm

将N点DFT分解为两个N/2点DFT：

$$X[k] = E[k] + W_N^k \cdot O[k]$$

其中：
- $E[k]$ 是偶数索引的DFT
- $O[k]$ 是奇数索引的DFT
- $W_N^k = e^{-j2\pi k/N}$ 是旋转因子

## 算法实现 / Algorithm Implementation

### 数据结构 / Data Structure

```c
#include <math.h>
#include <stdint.h>

typedef struct {
    float real;
    float imag;
} Complex;

typedef struct {
    Complex* data;           // FFT数据缓冲区
    Complex* twiddle;        // 旋转因子表
    uint32_t size;           // FFT大小（必须是2的幂）
    uint32_t* bit_reverse;   // 位反转索引表
} FFTContext;
```

### 初始化函数 / Initialization Function

```c
#define PI 3.14159265358979323846f

FFTContext* fft_init(uint32_t size) {
    // 检查size是否为2的幂
    if ((size & (size - 1)) != 0) {
        return NULL;  // 无效大小
    }
    
    FFTContext* ctx = (FFTContext*)malloc(sizeof(FFTContext));
    ctx->size = size;
    ctx->data = (Complex*)malloc(size * sizeof(Complex));
    ctx->twiddle = (Complex*)malloc(size * sizeof(Complex));
    ctx->bit_reverse = (uint32_t*)malloc(size * sizeof(uint32_t));
    
    // 预计算旋转因子
    for (uint32_t i = 0; i < size; i++) {
        float angle = -2.0f * PI * i / size;
        ctx->twiddle[i].real = cosf(angle);
        ctx->twiddle[i].imag = sinf(angle);
    }
    
    // 预计算位反转索引
    uint32_t bits = 0;
    uint32_t temp = size;
    while (temp > 1) {
        bits++;
        temp >>= 1;
    }
    
    for (uint32_t i = 0; i < size; i++) {
        uint32_t reversed = 0;
        uint32_t temp_i = i;
        for (uint32_t j = 0; j < bits; j++) {
            reversed = (reversed << 1) | (temp_i & 1);
            temp_i >>= 1;
        }
        ctx->bit_reverse[i] = reversed;
    }
    
    return ctx;
}

void fft_free(FFTContext* ctx) {
    if (ctx) {
        free(ctx->data);
        free(ctx->twiddle);
        free(ctx->bit_reverse);
        free(ctx);
    }
}
```

### 复数运算 / Complex Operations

```c
Complex complex_add(Complex a, Complex b) {
    Complex result;
    result.real = a.real + b.real;
    result.imag = a.imag + b.imag;
    return result;
}

Complex complex_sub(Complex a, Complex b) {
    Complex result;
    result.real = a.real - b.real;
    result.imag = a.imag - b.imag;
    return result;
}

Complex complex_mul(Complex a, Complex b) {
    Complex result;
    result.real = a.real * b.real - a.imag * b.imag;
    result.imag = a.real * b.imag + a.imag * b.real;
    return result;
}

float complex_magnitude(Complex c) {
    return sqrtf(c.real * c.real + c.imag * c.imag);
}

float complex_phase(Complex c) {
    return atan2f(c.imag, c.real);
}
```

### FFT核心算法 / FFT Core Algorithm

```c
void fft_compute(FFTContext* ctx, float* input, Complex* output) {
    uint32_t N = ctx->size;
    
    // 位反转重排
    for (uint32_t i = 0; i < N; i++) {
        uint32_t j = ctx->bit_reverse[i];
        ctx->data[j].real = input[i];
        ctx->data[j].imag = 0.0f;
    }
    
    // Cooley-Tukey FFT算法
    for (uint32_t stage = 1; stage <= log2f(N); stage++) {
        uint32_t m = 1 << stage;  // 2^stage
        uint32_t m2 = m >> 1;     // m/2
        
        for (uint32_t k = 0; k < N; k += m) {
            for (uint32_t j = 0; j < m2; j++) {
                uint32_t idx1 = k + j;
                uint32_t idx2 = k + j + m2;
                
                // 旋转因子索引
                uint32_t w_idx = (j * N) / m;
                
                // 蝶形运算
                Complex t = complex_mul(ctx->twiddle[w_idx], ctx->data[idx2]);
                Complex u = ctx->data[idx1];
                
                ctx->data[idx1] = complex_add(u, t);
                ctx->data[idx2] = complex_sub(u, t);
            }
        }
    }
    
    // 复制结果
    for (uint32_t i = 0; i < N; i++) {
        output[i] = ctx->data[i];
    }
}
```

### 实数FFT优化 / Real FFT Optimization

```c
void fft_real(FFTContext* ctx, float* input, float* magnitude, float* phase) {
    Complex* output = (Complex*)malloc(ctx->size * sizeof(Complex));
    
    // 执行FFT
    fft_compute(ctx, input, output);
    
    // 计算幅度和相位（只需要前N/2+1个点）
    for (uint32_t i = 0; i <= ctx->size / 2; i++) {
        if (magnitude) {
            magnitude[i] = complex_magnitude(output[i]);
        }
        if (phase) {
            phase[i] = complex_phase(output[i]);
        }
    }
    
    free(output);
}
```

### 功率谱密度 / Power Spectral Density

```c
void fft_power_spectrum(FFTContext* ctx, float* input, float* psd) {
    Complex* output = (Complex*)malloc(ctx->size * sizeof(Complex));
    
    fft_compute(ctx, input, output);
    
    // 计算功率谱密度
    for (uint32_t i = 0; i <= ctx->size / 2; i++) {
        float mag = complex_magnitude(output[i]);
        psd[i] = (mag * mag) / ctx->size;
        
        // 除DC和Nyquist外，其他频率乘以2（单边谱）
        if (i > 0 && i < ctx->size / 2) {
            psd[i] *= 2.0f;
        }
    }
    
    free(output);
}
```

### 频率分析 / Frequency Analysis

```c
typedef struct {
    float frequency;         // 频率 (Hz)
    float magnitude;         // 幅度
    float phase;            // 相位 (rad)
} FrequencyPeak;

void fft_find_peaks(FFTContext* ctx,
                   float* magnitude,
                   float sample_rate,
                   FrequencyPeak* peaks,
                   uint32_t max_peaks,
                   uint32_t* num_peaks) {
    *num_peaks = 0;
    float freq_resolution = sample_rate / ctx->size;
    
    // 查找局部最大值
    for (uint32_t i = 1; i < ctx->size / 2 - 1 && *num_peaks < max_peaks; i++) {
        if (magnitude[i] > magnitude[i-1] && magnitude[i] > magnitude[i+1]) {
            // 找到峰值
            peaks[*num_peaks].frequency = i * freq_resolution;
            peaks[*num_peaks].magnitude = magnitude[i];
            (*num_peaks)++;
        }
    }
}
```

## 使用示例 / Usage Example

### 基本频谱分析 / Basic Spectrum Analysis

```c
#include "cal_fft.h"

int main(void) {
    const uint32_t FFT_SIZE = 1024;
    const float SAMPLE_RATE = 10000.0f;  // 10kHz采样率
    
    // 初始化FFT
    FFTContext* fft = fft_init(FFT_SIZE);
    
    // 准备输入信号：50Hz + 120Hz正弦波
    float input[FFT_SIZE];
    for (uint32_t i = 0; i < FFT_SIZE; i++) {
        float t = i / SAMPLE_RATE;
        input[i] = sinf(2.0f * PI * 50.0f * t) +
                   0.5f * sinf(2.0f * PI * 120.0f * t);
    }
    
    // 计算FFT
    float magnitude[FFT_SIZE / 2 + 1];
    float phase[FFT_SIZE / 2 + 1];
    fft_real(fft, input, magnitude, phase);
    
    // 查找峰值
    FrequencyPeak peaks[10];
    uint32_t num_peaks;
    fft_find_peaks(fft, magnitude, SAMPLE_RATE, peaks, 10, &num_peaks);
    
    // 打印结果
    printf("Found %u peaks:\n", num_peaks);
    for (uint32_t i = 0; i < num_peaks; i++) {
        printf("  %.2f Hz: magnitude = %.3f\n",
               peaks[i].frequency, peaks[i].magnitude);
    }
    
    fft_free(fft);
    return 0;
}
```

### 功率谱分析 / Power Spectrum Analysis

```c
#include "cal_fft.h"

int main(void) {
    const uint32_t FFT_SIZE = 512;
    const float SAMPLE_RATE = 5000.0f;
    
    FFTContext* fft = fft_init(FFT_SIZE);
    
    // 读取信号
    float input[FFT_SIZE];
    read_adc_samples(input, FFT_SIZE);
    
    // 计算功率谱
    float psd[FFT_SIZE / 2 + 1];
    fft_power_spectrum(fft, input, psd);
    
    // 计算总功率
    float total_power = 0.0f;
    for (uint32_t i = 0; i <= FFT_SIZE / 2; i++) {
        total_power += psd[i];
    }
    
    printf("Total signal power: %.3f\n", total_power);
    
    // 找到主频率
    uint32_t max_idx = 0;
    float max_power = 0.0f;
    for (uint32_t i = 1; i <= FFT_SIZE / 2; i++) {
        if (psd[i] > max_power) {
            max_power = psd[i];
            max_idx = i;
        }
    }
    
    float dominant_freq = max_idx * SAMPLE_RATE / FFT_SIZE;
    printf("Dominant frequency: %.2f Hz\n", dominant_freq);
    
    fft_free(fft);
    return 0;
}
```

## 性能优化 / Performance Optimization

### 定点FFT / Fixed-Point FFT

对于嵌入式系统，可以使用定点运算：

```c
typedef struct {
    int16_t real;
    int16_t imag;
} ComplexInt16;

// Q15格式：-1.0 到 0.9999...
#define Q15_SCALE 32768.0f

void fft_fixed_point(int16_t* input, ComplexInt16* output, uint32_t size) {
    // 实现定点FFT...
}
```

## 性能指标 / Performance Metrics

- **计算复杂度**：O(N log N)
- **内存需求**：O(N)
- **精度**：取决于浮点/定点精度

## 注意事项 / Notes

1. **FFT大小**：必须是2的幂（256, 512, 1024等）
2. **频率分辨率**：Δf = fs / N
3. **频谱泄漏**：使用窗函数减少泄漏
4. **混叠**：采样率必须满足Nyquist定理

## 参考文献 / References

1. Cooley, J. W., & Tukey, J. W. (1965). *An Algorithm for the Machine Calculation of Complex Fourier Series*
2. Oppenheim, A. V., & Schafer, R. W. (2009). *Discrete-Time Signal Processing*

## 相关算法 / Related Algorithms

- [逆快速傅里叶变换](ifft.md)
- [窗函数](window_functions.md)
- [希尔伯特变换](hilbert.md)
