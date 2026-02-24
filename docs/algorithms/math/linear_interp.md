# 线性插值 / Linear Interpolation

## 概述 / Overview

线性插值是最简单的插值方法，通过两点之间的直线估算中间值。计算简单、速度快，广泛应用于数据平滑、信号重采样和查表优化。

Linear interpolation is the simplest interpolation method, estimating intermediate values through a straight line between two points. Simple calculation, fast speed, widely used in data smoothing, signal resampling, and lookup table optimization.

## 数学原理 / Mathematical Principle

### 一维线性插值 / 1D Linear Interpolation

给定两点 $(x_0, y_0)$ 和 $(x_1, y_1)$，在 $x$ 处的插值：

$$y = y_0 + \frac{y_1 - y_0}{x_1 - x_0}(x - x_0)$$

或等价形式：

$$y = y_0(1 - t) + y_1 \cdot t$$

其中 $t = \frac{x - x_0}{x_1 - x_0}$

## 算法实现 / Algorithm Implementation

### 一维线性插值 / 1D Interpolation

```c
#include <stdint.h>

float linear_interp_1d(float x0, float y0, float x1, float y1, float x) {
    // 边界检查
    if (x <= x0) return y0;
    if (x >= x1) return y1;
    
    // 线性插值
    float t = (x - x0) / (x1 - x0);
    return y0 + t * (y1 - y0);
}

// 归一化参数形式
float linear_interp_normalized(float y0, float y1, float t) {
    return y0 * (1.0f - t) + y1 * t;
}
```

### 数组插值 / Array Interpolation

```c
typedef struct {
    float* x_data;
    float* y_data;
    uint32_t size;
} InterpData;

float linear_interp_array(InterpData* data, float x) {
    // 边界处理
    if (x <= data->x_data[0]) {
        return data->y_data[0];
    }
    if (x >= data->x_data[data->size - 1]) {
        return data->y_data[data->size - 1];
    }
    
    // 二分查找区间
    uint32_t left = 0;
    uint32_t right = data->size - 1;
    
    while (right - left > 1) {
        uint32_t mid = (left + right) / 2;
        if (x < data->x_data[mid]) {
            right = mid;
        } else {
            left = mid;
        }
    }
    
    // 线性插值
    return linear_interp_1d(data->x_data[left], data->y_data[left],
                           data->x_data[right], data->y_data[right],
                           x);
}
```

### 二维双线性插值 / 2D Bilinear Interpolation

```c
float bilinear_interp(float x, float y,
                     float x0, float x1,
                     float y0, float y1,
                     float q00, float q01,
                     float q10, float q11) {
    // 归一化坐标
    float tx = (x - x0) / (x1 - x0);
    float ty = (y - y0) / (y1 - y0);
    
    // 先在x方向插值
    float r0 = q00 * (1.0f - tx) + q01 * tx;
    float r1 = q10 * (1.0f - tx) + q11 * tx;
    
    // 再在y方向插值
    return r0 * (1.0f - ty) + r1 * ty;
}
```

### 等间距快速插值 / Uniform Grid Fast Interpolation

```c
typedef struct {
    float* data;
    uint32_t size;
    float x_min;
    float x_step;
} UniformGrid;

float uniform_grid_interp(UniformGrid* grid, float x) {
    // 计算索引
    float index_f = (x - grid->x_min) / grid->x_step;
    
    // 边界检查
    if (index_f < 0.0f) return grid->data[0];
    if (index_f >= grid->size - 1) return grid->data[grid->size - 1];
    
    uint32_t i0 = (uint32_t)index_f;
    float frac = index_f - i0;
    
    // 线性插值
    return grid->data[i0] * (1.0f - frac) + grid->data[i0 + 1] * frac;
}
```

### 向量插值 / Vector Interpolation

```c
typedef struct {
    float x, y, z;
} Vector3;

Vector3 vector_lerp(Vector3 v0, Vector3 v1, float t) {
    Vector3 result;
    result.x = v0.x * (1.0f - t) + v1.x * t;
    result.y = v0.y * (1.0f - t) + v1.y * t;
    result.z = v0.z * (1.0f - t) + v1.z * t;
    return result;
}
```

## 使用示例 / Usage Example

### 传感器数据平滑 / Sensor Data Smoothing

```c
#include "cal_linear_interp.h"

int main(void) {
    // 稀疏采样数据
    float x_samples[] = {0.0f, 1.0f, 2.0f, 3.0f, 4.0f};
    float y_samples[] = {0.0f, 1.5f, 2.8f, 4.2f, 5.0f};
    
    InterpData data;
    data.x_data = x_samples;
    data.y_data = y_samples;
    data.size = 5;
    
    // 密集插值
    printf("插值结果:\n");
    for (float x = 0.0f; x <= 4.0f; x += 0.5f) {
        float y = linear_interp_array(&data, x);
        printf("x=%.1f, y=%.3f\n", x, y);
    }
    
    return 0;
}
```

### PWM占空比插值 / PWM Duty Cycle Interpolation

```c
#include "cal_linear_interp.h"

// 根据目标速度插值PWM占空比
float speed_to_pwm(float target_speed) {
    // 标定数据点
    float speed_points[] = {0.0f, 25.0f, 50.0f, 75.0f, 100.0f};
    float pwm_points[] = {0.0f, 0.3f, 0.6f, 0.85f, 1.0f};
    
    InterpData calibration;
    calibration.x_data = speed_points;
    calibration.y_data = pwm_points;
    calibration.size = 5;
    
    return linear_interp_array(&calibration, target_speed);
}

int main(void) {
    float target = 60.0f;  // 目标速度60%
    float duty = speed_to_pwm(target);
    
    printf("目标速度: %.1f%%, PWM占空比: %.3f\n", target, duty);
    set_pwm_duty(duty);
    
    return 0;
}
```

### 信号重采样 / Signal Resampling

```c
#include "cal_linear_interp.h"

void resample_signal(float* input, uint32_t input_size,
                    float* output, uint32_t output_size) {
    float input_rate = (float)(input_size - 1);
    float output_rate = (float)(output_size - 1);
    
    for (uint32_t i = 0; i < output_size; i++) {
        // 计算对应的输入位置
        float pos = i * input_rate / output_rate;
        uint32_t i0 = (uint32_t)pos;
        
        if (i0 >= input_size - 1) {
            output[i] = input[input_size - 1];
        } else {
            float frac = pos - i0;
            output[i] = input[i0] * (1.0f - frac) + input[i0 + 1] * frac;
        }
    }
}

int main(void) {
    // 原始信号：100个采样点
    float input[100];
    for (uint32_t i = 0; i < 100; i++) {
        input[i] = sinf(2.0f * PI * i / 100.0f);
    }
    
    // 重采样到200个点
    float output[200];
    resample_signal(input, 100, output, 200);
    
    return 0;
}
```

### 颜色插值 / Color Interpolation

```c
typedef struct {
    uint8_t r, g, b;
} RGB;

RGB color_lerp(RGB c0, RGB c1, float t) {
    RGB result;
    result.r = (uint8_t)(c0.r * (1.0f - t) + c1.r * t);
    result.g = (uint8_t)(c0.g * (1.0f - t) + c1.g * t);
    result.b = (uint8_t)(c0.b * (1.0f - t) + c1.b * t);
    return result;
}

// LED渐变效果
void led_fade(RGB start, RGB end, uint32_t steps, uint32_t delay_ms) {
    for (uint32_t i = 0; i <= steps; i++) {
        float t = (float)i / steps;
        RGB color = color_lerp(start, end, t);
        set_led_color(color.r, color.g, color.b);
        delay_ms(delay_ms);
    }
}
```

## 性能指标 / Performance Metrics

- **计算复杂度**：O(1)（单次插值）
- **精度**：一阶精度
- **适用性**：数据变化平缓时效果好

## 优缺点 / Pros and Cons

### 优点 / Advantages
- 计算简单快速
- 内存占用小
- 易于实现

### 缺点 / Disadvantages
- 不光滑（一阶导数不连续）
- 精度有限
- 不适合高曲率数据

## 注意事项 / Notes

1. **单调性**：保持原数据的单调性
2. **边界处理**：超出范围时的处理策略
3. **数值稳定性**：避免除零
4. **精度要求**：高精度需求考虑高阶插值

## 参考文献 / References

1. Press, W. H., et al. (2007). *Numerical Recipes*
2. Burden, R. L., & Faires, J. D. (2010). *Numerical Analysis*

## 相关算法 / Related Algorithms

- [三次样条插值](cubic_spline.md)
- [查表法](lookup_table.md)
- [最小二乘法](least_squares.md)
