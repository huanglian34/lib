# 查表法 / Lookup Table Method

## 概述 / Overview

查表法通过预先计算并存储函数值，在运行时直接查询，避免复杂的实时计算。是嵌入式系统中常用的优化技术，特别适合计算资源受限的场合。

Lookup table method pre-computes and stores function values for direct query at runtime, avoiding complex real-time calculations. A common optimization technique in embedded systems, especially suitable for resource-constrained scenarios.

## 应用场景 / Applications

1. **三角函数**：sin, cos, tan
2. **指数函数**：exp, log
3. **非线性映射**：传感器标定曲线
4. **PWM波形**：SVPWM查表

## 算法实现 / Algorithm Implementation

### 基本查表结构 / Basic Lookup Table

```c
#include <stdint.h>
#include <math.h>

typedef struct {
    float* table;            // 查表数据
    uint32_t size;           // 表大小
    float x_min;             // 输入最小值
    float x_max;             // 输入最大值
    float step;              // 步长
} LookupTable;
```

### 创建查表 / Create Lookup Table

```c
typedef float (*MathFunction)(float);

LookupTable* lut_create(MathFunction func,
                       float x_min,
                       float x_max,
                       uint32_t size) {
    LookupTable* lut = (LookupTable*)malloc(sizeof(LookupTable));
    lut->size = size;
    lut->x_min = x_min;
    lut->x_max = x_max;
    lut->step = (x_max - x_min) / (size - 1);
    lut->table = (float*)malloc(size * sizeof(float));
    
    // 预计算函数值
    for (uint32_t i = 0; i < size; i++) {
        float x = x_min + i * lut->step;
        lut->table[i] = func(x);
    }
    
    return lut;
}

void lut_free(LookupTable* lut) {
    if (lut) {
        free(lut->table);
        free(lut);
    }
}
```

### 直接查表 / Direct Lookup

```c
float lut_lookup_direct(LookupTable* lut, float x) {
    // 边界检查
    if (x <= lut->x_min) return lut->table[0];
    if (x >= lut->x_max) return lut->table[lut->size - 1];
    
    // 计算索引
    uint32_t index = (uint32_t)((x - lut->x_min) / lut->step);
    
    // 防止越界
    if (index >= lut->size - 1) index = lut->size - 2;
    
    return lut->table[index];
}
```

### 线性插值查表 / Linear Interpolation Lookup

```c
float lut_lookup_linear(LookupTable* lut, float x) {
    // 边界检查
    if (x <= lut->x_min) return lut->table[0];
    if (x >= lut->x_max) return lut->table[lut->size - 1];
    
    // 计算索引和插值系数
    float index_f = (x - lut->x_min) / lut->step;
    uint32_t index = (uint32_t)index_f;
    float frac = index_f - index;
    
    // 防止越界
    if (index >= lut->size - 1) {
        return lut->table[lut->size - 1];
    }
    
    // 线性插值
    return lut->table[index] * (1.0f - frac) + 
           lut->table[index + 1] * frac;
}
```

### 二维查表 / 2D Lookup Table

```c
typedef struct {
    float* table;            // 数据（行优先）
    uint32_t rows;
    uint32_t cols;
    float x_min, x_max;
    float y_min, y_max;
    float x_step, y_step;
} LookupTable2D;

LookupTable2D* lut2d_create(float (*func)(float, float),
                           float x_min, float x_max, uint32_t x_size,
                           float y_min, float y_max, uint32_t y_size) {
    LookupTable2D* lut = (LookupTable2D*)malloc(sizeof(LookupTable2D));
    lut->rows = y_size;
    lut->cols = x_size;
    lut->x_min = x_min;
    lut->x_max = x_max;
    lut->y_min = y_min;
    lut->y_max = y_max;
    lut->x_step = (x_max - x_min) / (x_size - 1);
    lut->y_step = (y_max - y_min) / (y_size - 1);
    lut->table = (float*)malloc(x_size * y_size * sizeof(float));
    
    // 预计算
    for (uint32_t i = 0; i < y_size; i++) {
        for (uint32_t j = 0; j < x_size; j++) {
            float x = x_min + j * lut->x_step;
            float y = y_min + i * lut->y_step;
            lut->table[i * x_size + j] = func(x, y);
        }
    }
    
    return lut;
}

float lut2d_lookup(LookupTable2D* lut, float x, float y) {
    // 边界检查
    if (x < lut->x_min) x = lut->x_min;
    if (x > lut->x_max) x = lut->x_max;
    if (y < lut->y_min) y = lut->y_min;
    if (y > lut->y_max) y = lut->y_max;
    
    // 计算索引
    float x_idx = (x - lut->x_min) / lut->x_step;
    float y_idx = (y - lut->y_min) / lut->y_step;
    
    uint32_t i0 = (uint32_t)y_idx;
    uint32_t j0 = (uint32_t)x_idx;
    
    if (i0 >= lut->rows - 1) i0 = lut->rows - 2;
    if (j0 >= lut->cols - 1) j0 = lut->cols - 2;
    
    uint32_t i1 = i0 + 1;
    uint32_t j1 = j0 + 1;
    
    float fx = x_idx - j0;
    float fy = y_idx - i0;
    
    // 双线性插值
    float v00 = lut->table[i0 * lut->cols + j0];
    float v01 = lut->table[i0 * lut->cols + j1];
    float v10 = lut->table[i1 * lut->cols + j0];
    float v11 = lut->table[i1 * lut->cols + j1];
    
    float v0 = v00 * (1.0f - fx) + v01 * fx;
    float v1 = v10 * (1.0f - fx) + v11 * fx;
    
    return v0 * (1.0f - fy) + v1 * fy;
}
```

## 使用示例 / Usage Example

### 三角函数查表 / Trigonometric Lookup

```c
#include "cal_lookup_table.h"

int main(void) {
    // 创建sin查表（0到2π，1024个点）
    LookupTable* sin_lut = lut_create(sinf, 0.0f, 2.0f * PI, 1024);
    
    // 查表计算
    float angle = PI / 6.0f;  // 30度
    float sin_val = lut_lookup_linear(sin_lut, angle);
    
    printf("sin(30°) = %.6f (查表)\n", sin_val);
    printf("sin(30°) = %.6f (标准库)\n", sinf(angle));
    
    // 性能测试
    uint32_t iterations = 1000000;
    
    clock_t start = clock();
    for (uint32_t i = 0; i < iterations; i++) {
        float x = (float)i / iterations * 2.0f * PI;
        volatile float y = lut_lookup_linear(sin_lut, x);
    }
    clock_t end = clock();
    printf("查表时间: %.3f ms\n", 
           (double)(end - start) / CLOCKS_PER_SEC * 1000);
    
    start = clock();
    for (uint32_t i = 0; i < iterations; i++) {
        float x = (float)i / iterations * 2.0f * PI;
        volatile float y = sinf(x);
    }
    end = clock();
    printf("标准库时间: %.3f ms\n",
           (double)(end - start) / CLOCKS_PER_SEC * 1000);
    
    lut_free(sin_lut);
    return 0;
}
```

### 传感器标定 / Sensor Calibration

```c
#include "cal_lookup_table.h"

// 非线性传感器标定曲线
float sensor_calibration_curve(float adc_value) {
    // 实际标定数据
    return 0.001f * adc_value * adc_value + 0.5f * adc_value;
}

int main(void) {
    // 创建标定查表（ADC范围0-4095）
    LookupTable* cal_lut = lut_create(sensor_calibration_curve,
                                     0.0f, 4095.0f, 256);
    
    while (1) {
        uint16_t adc_raw = read_adc();
        float calibrated = lut_lookup_linear(cal_lut, (float)adc_raw);
        
        printf("ADC: %u, 标定值: %.2f\n", adc_raw, calibrated);
        
        delay_ms(100);
    }
    
    lut_free(cal_lut);
    return 0;
}
```

### SVPWM查表 / SVPWM Lookup

```c
typedef struct {
    float t1, t2, t0;
    uint8_t sector;
} SVPWMTiming;

SVPWMTiming svpwm_calculate(float alpha, float beta) {
    // SVPWM计算...
    SVPWMTiming timing;
    // ... 复杂计算
    return timing;
}

// 预计算SVPWM查表
void create_svpwm_lut(void) {
    const uint32_t ANGLE_STEPS = 360;
    const uint32_t MAGNITUDE_STEPS = 100;
    
    LookupTable2D* svpwm_lut = lut2d_create(
        svpwm_timing_function,
        0.0f, 2.0f * PI,      // 角度范围
        ANGLE_STEPS,
        0.0f, 1.0f,           // 幅度范围
        MAGNITUDE_STEPS
    );
}
```

## 性能对比 / Performance Comparison

| 方法 | 计算时间 | 精度 | 内存占用 |
|------|----------|------|----------|
| 直接计算 | 慢 | 高 | 低 |
| 直接查表 | 快 | 低 | 中 |
| 线性插值 | 较快 | 中 | 中 |
| CORDIC | 中 | 高 | 低 |

## 优化技巧 / Optimization Tips

1. **表大小选择**：权衡精度和内存
2. **对称性利用**：sin/cos只需存储1/4周期
3. **定点查表**：使用整数索引加速
4. **缓存优化**：保持表在缓存中

## 注意事项 / Notes

1. **内存限制**：大查表占用较多RAM/ROM
2. **精度权衡**：表越大精度越高但内存越大
3. **边界处理**：注意输入超出范围的情况
4. **初始化时间**：预计算需要时间

## 相关算法 / Related Algorithms

- [CORDIC算法](cordic.md)
- [线性插值](linear_interp.md)
- [三次样条插值](cubic_spline.md)
