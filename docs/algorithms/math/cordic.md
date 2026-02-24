# CORDIC算法 / CORDIC Algorithm

## 概述 / Overview

CORDIC (COordinate Rotation DIgital Computer) 是一种迭代算法，用于计算三角函数、双曲函数、平方根等数学函数，只需要加法、减法和移位操作，非常适合硬件实现和嵌入式系统。

CORDIC (COordinate Rotation DIgital Computer) is an iterative algorithm for computing trigonometric functions, hyperbolic functions, square roots, etc., using only addition, subtraction, and shift operations, making it ideal for hardware implementation and embedded systems.

## 数学原理 / Mathematical Principle

### 旋转模式 / Rotation Mode

通过一系列微小旋转将向量旋转指定角度：

$$\begin{bmatrix} x_{i+1} \\ y_{i+1} \end{bmatrix} = \begin{bmatrix} \cos\theta_i & -\sin\theta_i \\ \sin\theta_i & \cos\theta_i \end{bmatrix} \begin{bmatrix} x_i \\ y_i \end{bmatrix}$$

简化为：
$$x_{i+1} = x_i - d_i \cdot y_i \cdot 2^{-i}$$
$$y_{i+1} = y_i + d_i \cdot x_i \cdot 2^{-i}$$
$$z_{i+1} = z_i - d_i \cdot \arctan(2^{-i})$$

其中 $d_i = \pm 1$ 是旋转方向。

### 向量模式 / Vectoring Mode

将向量旋转到x轴：

$$d_i = -\text{sign}(y_i)$$

## 算法实现 / Algorithm Implementation

### 数据结构 / Data Structure

```c
#include <stdint.h>
#include <math.h>

#define CORDIC_ITERATIONS 16
#define CORDIC_SCALE_FACTOR 0.6072529350088812561694f  // 1/K

typedef enum {
    CORDIC_MODE_ROTATION,    // 旋转模式
    CORDIC_MODE_VECTORING    // 向量模式
} CordicMode;

typedef struct {
    float x;
    float y;
    float z;
} CordicVector;

typedef struct {
    float atan_table[CORDIC_ITERATIONS];  // 预计算的arctan表
    float scale_factor;                    // 缩放因子
    uint32_t iterations;                   // 迭代次数
} CordicContext;
```

### 初始化函数 / Initialization Function

```c
#define PI 3.14159265358979323846f

void cordic_init(CordicContext* ctx, uint32_t iterations) {
    ctx->iterations = (iterations > CORDIC_ITERATIONS) ? 
                      CORDIC_ITERATIONS : iterations;
    ctx->scale_factor = CORDIC_SCALE_FACTOR;
    
    // 预计算arctan表
    for (uint32_t i = 0; i < ctx->iterations; i++) {
        ctx->atan_table[i] = atanf(powf(2.0f, -(float)i));
    }
}
```

### CORDIC核心算法 / CORDIC Core Algorithm

```c
CordicVector cordic_compute(CordicContext* ctx,
                           CordicVector input,
                           CordicMode mode) {
    CordicVector v = input;
    
    for (uint32_t i = 0; i < ctx->iterations; i++) {
        float x_new, y_new, z_new;
        int8_t d;
        
        // 确定旋转方向
        if (mode == CORDIC_MODE_ROTATION) {
            d = (v.z >= 0) ? 1 : -1;
        } else {  // VECTORING
            d = (v.y < 0) ? 1 : -1;
        }
        
        // CORDIC迭代
        float shift_x = v.x * powf(2.0f, -(float)i);
        float shift_y = v.y * powf(2.0f, -(float)i);
        
        x_new = v.x - d * shift_y;
        y_new = v.y + d * shift_x;
        z_new = v.z - d * ctx->atan_table[i];
        
        v.x = x_new;
        v.y = y_new;
        v.z = z_new;
    }
    
    return v;
}
```

### 定点CORDIC / Fixed-Point CORDIC

```c
#define CORDIC_FRAC_BITS 14
#define CORDIC_ONE (1 << CORDIC_FRAC_BITS)

typedef struct {
    int32_t x;
    int32_t y;
    int32_t z;
} CordicVectorFixed;

typedef struct {
    int32_t atan_table[CORDIC_ITERATIONS];
    int32_t scale_factor;
    uint32_t iterations;
} CordicContextFixed;

void cordic_init_fixed(CordicContextFixed* ctx, uint32_t iterations) {
    ctx->iterations = iterations;
    ctx->scale_factor = (int32_t)(CORDIC_SCALE_FACTOR * CORDIC_ONE);
    
    // 预计算arctan表（定点）
    for (uint32_t i = 0; i < iterations; i++) {
        float atan_val = atanf(powf(2.0f, -(float)i));
        ctx->atan_table[i] = (int32_t)(atan_val * CORDIC_ONE);
    }
}

CordicVectorFixed cordic_compute_fixed(CordicContextFixed* ctx,
                                      CordicVectorFixed input,
                                      CordicMode mode) {
    CordicVectorFixed v = input;
    
    for (uint32_t i = 0; i < ctx->iterations; i++) {
        int32_t x_new, y_new, z_new;
        int8_t d;
        
        if (mode == CORDIC_MODE_ROTATION) {
            d = (v.z >= 0) ? 1 : -1;
        } else {
            d = (v.y < 0) ? 1 : -1;
        }
        
        // 定点移位运算
        x_new = v.x - d * (v.y >> i);
        y_new = v.y + d * (v.x >> i);
        z_new = v.z - d * ctx->atan_table[i];
        
        v.x = x_new;
        v.y = y_new;
        v.z = z_new;
    }
    
    return v;
}
```

### 三角函数计算 / Trigonometric Functions

```c
// 计算sin和cos
void cordic_sincos(CordicContext* ctx, float angle,
                  float* sin_val, float* cos_val) {
    // 角度归一化到[-π, π]
    while (angle > PI) angle -= 2.0f * PI;
    while (angle < -PI) angle += 2.0f * PI;
    
    // 初始向量
    CordicVector v;
    v.x = ctx->scale_factor;
    v.y = 0.0f;
    v.z = angle;
    
    // 旋转模式
    v = cordic_compute(ctx, v, CORDIC_MODE_ROTATION);
    
    *cos_val = v.x;
    *sin_val = v.y;
}

float cordic_sin(CordicContext* ctx, float angle) {
    float sin_val, cos_val;
    cordic_sincos(ctx, angle, &sin_val, &cos_val);
    return sin_val;
}

float cordic_cos(CordicContext* ctx, float angle) {
    float sin_val, cos_val;
    cordic_sincos(ctx, angle, &sin_val, &cos_val);
    return cos_val;
}
```

### 反三角函数 / Inverse Trigonometric Functions

```c
// 计算arctan(y/x)
float cordic_atan2(CordicContext* ctx, float y, float x) {
    // 初始向量
    CordicVector v;
    v.x = x;
    v.y = y;
    v.z = 0.0f;
    
    // 向量模式
    v = cordic_compute(ctx, v, CORDIC_MODE_VECTORING);
    
    return v.z;
}

float cordic_atan(CordicContext* ctx, float x) {
    return cordic_atan2(ctx, x, 1.0f);
}
```

### 向量幅度和相位 / Vector Magnitude and Phase

```c
typedef struct {
    float magnitude;
    float phase;
} PolarCoordinates;

PolarCoordinates cordic_cartesian_to_polar(CordicContext* ctx,
                                          float x, float y) {
    PolarCoordinates result;
    
    // 初始向量
    CordicVector v;
    v.x = x;
    v.y = y;
    v.z = 0.0f;
    
    // 向量模式
    v = cordic_compute(ctx, v, CORDIC_MODE_VECTORING);
    
    result.magnitude = v.x / ctx->scale_factor;
    result.phase = v.z;
    
    return result;
}
```

### 平方根计算 / Square Root Calculation

```c
float cordic_sqrt(CordicContext* ctx, float x) {
    if (x < 0.0f) return 0.0f;
    if (x == 0.0f) return 0.0f;
    
    // 使用双曲CORDIC模式
    // sqrt(x) = x / sqrt(x) 的向量模式
    CordicVector v;
    v.x = x + 0.25f;
    v.y = x - 0.25f;
    v.z = 0.0f;
    
    v = cordic_compute(ctx, v, CORDIC_MODE_VECTORING);
    
    return v.x / ctx->scale_factor;
}
```

## 使用示例 / Usage Example

### 基本三角函数 / Basic Trigonometric Functions

```c
#include "cal_cordic.h"

int main(void) {
    CordicContext cordic;
    cordic_init(&cordic, 16);
    
    // 计算sin和cos
    float angle = PI / 4.0f;  // 45度
    float sin_val, cos_val;
    
    cordic_sincos(&cordic, angle, &sin_val, &cos_val);
    
    printf("sin(45°) = %.6f\n", sin_val);
    printf("cos(45°) = %.6f\n", cos_val);
    
    // 计算arctan
    float atan_val = cordic_atan(&cordic, 1.0f);
    printf("atan(1) = %.6f (%.2f°)\n", atan_val, atan_val * 180.0f / PI);
    
    return 0;
}
```

### 定点CORDIC / Fixed-Point CORDIC

```c
#include "cal_cordic.h"

int main(void) {
    CordicContextFixed cordic;
    cordic_init_fixed(&cordic, 16);
    
    // 计算sin(30°)
    float angle_deg = 30.0f;
    float angle_rad = angle_deg * PI / 180.0f;
    
    CordicVectorFixed v;
    v.x = cordic.scale_factor;
    v.y = 0;
    v.z = (int32_t)(angle_rad * CORDIC_ONE);
    
    v = cordic_compute_fixed(&cordic, v, CORDIC_MODE_ROTATION);
    
    float sin_val = (float)v.y / CORDIC_ONE;
    float cos_val = (float)v.x / CORDIC_ONE;
    
    printf("sin(30°) = %.6f\n", sin_val);
    printf("cos(30°) = %.6f\n", cos_val);
    
    return 0;
}
```

### 极坐标转换 / Polar Coordinate Conversion

```c
#include "cal_cordic.h"

int main(void) {
    CordicContext cordic;
    cordic_init(&cordic, 16);
    
    // 笛卡尔坐标
    float x = 3.0f;
    float y = 4.0f;
    
    // 转换为极坐标
    PolarCoordinates polar = cordic_cartesian_to_polar(&cordic, x, y);
    
    printf("Cartesian: (%.2f, %.2f)\n", x, y);
    printf("Polar: r=%.2f, θ=%.2f° (%.4f rad)\n",
           polar.magnitude,
           polar.phase * 180.0f / PI,
           polar.phase);
    
    return 0;
}
```

### 电机控制中的应用 / Motor Control Application

```c
#include "cal_cordic.h"

typedef struct {
    float alpha;
    float beta;
} AlphaBeta;

typedef struct {
    float d;
    float q;
} DQ;

// Park变换
DQ park_transform(CordicContext* cordic, AlphaBeta ab, float theta) {
    DQ dq;
    float sin_theta, cos_theta;
    
    cordic_sincos(cordic, theta, &sin_theta, &cos_theta);
    
    dq.d = ab.alpha * cos_theta + ab.beta * sin_theta;
    dq.q = -ab.alpha * sin_theta + ab.beta * cos_theta;
    
    return dq;
}

// 逆Park变换
AlphaBeta inverse_park_transform(CordicContext* cordic, DQ dq, float theta) {
    AlphaBeta ab;
    float sin_theta, cos_theta;
    
    cordic_sincos(cordic, theta, &sin_theta, &cos_theta);
    
    ab.alpha = dq.d * cos_theta - dq.q * sin_theta;
    ab.beta = dq.d * sin_theta + dq.q * cos_theta;
    
    return ab;
}
```

## 性能指标 / Performance Metrics

- **精度**：16次迭代约14位精度
- **速度**：比查表法慢，比泰勒级数快
- **资源**：只需加法、减法、移位
- **适用性**：非常适合FPGA和无FPU的MCU

## 注意事项 / Notes

1. **角度范围**：输入角度应归一化到[-π, π]
2. **收敛性**：某些极端输入可能收敛较慢
3. **精度权衡**：迭代次数与精度成正比
4. **定点溢出**：定点实现需注意溢出

## 参考文献 / References

1. Volder, J. E. (1959). *The CORDIC Trigonometric Computing Technique*
2. Andraka, R. (1998). *A Survey of CORDIC Algorithms for FPGA Based Computers*

## 相关算法 / Related Algorithms

- [查表法](lookup_table.md)
- [Park变换](../motor/park_transform.md)
- [Clarke变换](../motor/clarke_transform.md)
