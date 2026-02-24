# 三次样条插值 / Cubic Spline Interpolation

## 概述 / Overview

三次样条插值是一种光滑的分段插值方法，通过三次多项式连接数据点，保证在连接点处一阶和二阶导数连续。相比线性插值，样条插值提供更平滑的曲线，广泛应用于轨迹规划、数据拟合和图形绘制。

Cubic spline interpolation is a smooth piecewise interpolation method that connects data points using cubic polynomials, ensuring continuity of first and second derivatives at connection points. Compared to linear interpolation, spline interpolation provides smoother curves and is widely used in trajectory planning, data fitting, and graphics rendering.

## 数学原理 / Mathematical Principles

### 三次样条定义 / Cubic Spline Definition

给定 $n+1$ 个数据点 $(x_0, y_0), (x_1, y_1), \ldots, (x_n, y_n)$，其中 $x_0 < x_1 < \cdots < x_n$。

在每个区间 $[x_i, x_{i+1}]$ 上，样条函数 $S_i(x)$ 是三次多项式：

$$S_i(x) = a_i + b_i(x - x_i) + c_i(x - x_i)^2 + d_i(x - x_i)^3$$

### 连续性条件 / Continuity Conditions

1. **插值条件**：
   $$S_i(x_i) = y_i, \quad S_i(x_{i+1}) = y_{i+1}$$

2. **一阶导数连续**：
   $$S'_i(x_{i+1}) = S'_{i+1}(x_{i+1})$$

3. **二阶导数连续**：
   $$S''_i(x_{i+1}) = S''_{i+1}(x_{i+1})$$

### 边界条件 / Boundary Conditions

**自然样条（Natural Spline）**：
$$S''_0(x_0) = 0, \quad S''_{n-1}(x_n) = 0$$

**固定样条（Clamped Spline）**：
$$S'_0(x_0) = f'_0, \quad S'_{n-1}(x_n) = f'_n$$

**周期样条（Periodic Spline）**：
$$S'_0(x_0) = S'_{n-1}(x_n), \quad S''_0(x_0) = S''_{n-1}(x_n)$$

### 求解方法 / Solution Method

设 $M_i = S''_i(x_i)$ 为节点处的二阶导数，$h_i = x_{i+1} - x_i$。

通过连续性条件，可得三对角线性方程组：

$$h_{i-1}M_{i-1} + 2(h_{i-1} + h_i)M_i + h_i M_{i+1} = 6\left(\frac{y_{i+1} - y_i}{h_i} - \frac{y_i - y_{i-1}}{h_{i-1}}\right)$$

求解得到 $M_i$ 后，样条系数为：

$$a_i = y_i$$
$$b_i = \frac{y_{i+1} - y_i}{h_i} - \frac{h_i}{6}(M_{i+1} + 2M_i)$$
$$c_i = \frac{M_i}{2}$$
$$d_i = \frac{M_{i+1} - M_i}{6h_i}$$

## 算法步骤 / Algorithm Steps

1. **计算步长** / Calculate Step Sizes
   $$h_i = x_{i+1} - x_i, \quad i = 0, 1, \ldots, n-1$$

2. **构建三对角矩阵** / Build Tridiagonal Matrix
   - 主对角线：$2(h_{i-1} + h_i)$
   - 上对角线：$h_i$
   - 下对角线：$h_{i-1}$
   - 右端项：$6\left(\frac{\Delta y_i}{h_i} - \frac{\Delta y_{i-1}}{h_{i-1}}\right)$

3. **应用边界条件** / Apply Boundary Conditions
   - 自然样条：$M_0 = M_n = 0$
   - 固定样条：修改第一行和最后一行

4. **求解线性方程组** / Solve Linear System
   - 使用追赶法（Thomas算法）求解三对角方程组
   - 得到 $M_0, M_1, \ldots, M_n$

5. **计算样条系数** / Calculate Spline Coefficients
   - 根据 $M_i$ 计算 $a_i, b_i, c_i, d_i$

6. **插值计算** / Interpolation
   - 找到 $x$ 所在区间 $[x_i, x_{i+1}]$
   - 计算 $S_i(x)$

## 参数说明 / Parameters

| 参数 | 说明 | 典型值 |
|------|------|--------|
| `n` | 数据点数量 | 3-1000 |
| `x[]` | 自变量数组（递增） | 问题相关 |
| `y[]` | 因变量数组 | 问题相关 |
| `boundary_type` | 边界条件类型 | NATURAL/CLAMPED |
| `dy0` | 左端点导数（固定样条） | 问题相关 |
| `dyn` | 右端点导数（固定样条） | 问题相关 |

## 使用场景 / Use Cases

1. **轨迹规划** / Trajectory Planning
   - 机器人路径规划
   - 电机位置曲线生成
   - 速度和加速度平滑

2. **数据拟合** / Data Fitting
   - 传感器数据平滑
   - 曲线重建
   - 信号插值

3. **图形绘制** / Graphics Rendering
   - 曲线绘制
   - 字体渲染
   - CAD/CAM系统

4. **控制系统** / Control Systems
   - 参考轨迹生成
   - 前馈控制
   - 轨迹跟踪

## 优缺点 / Pros and Cons

### 优点 / Advantages
- **光滑性好**：二阶导数连续，曲线平滑
- **局部性**：修改一个数据点只影响相邻区间
- **稳定性**：不会出现龙格现象
- **精度高**：对光滑函数有很好的逼近效果
- **物理意义**：最小化曲率能量

### 缺点 / Disadvantages
- **计算复杂**：需要求解线性方程组
- **存储需求**：需要存储所有系数
- **边界敏感**：边界条件选择影响结果
- **非局部影响**：虽然局部性好，但仍有全局影响

## 代码示例 / Code Example

```c
#include "cal_cubic_spline.h"
#include <stdio.h>
#include <math.h>

int main(void) {
    // 示例1：简单数据插值
    printf("=== 示例1：简单数据插值 ===\n");
    
    // 数据点
    float x_data[] = {0.0f, 1.0f, 2.0f, 3.0f, 4.0f};
    float y_data[] = {0.0f, 1.0f, 0.0f, -1.0f, 0.0f};
    uint32_t n_points = 5;
    
    // 初始化样条
    cal_cubic_spline_t spline;
    cal_error_t err = cal_cubic_spline_init(&spline, x_data, y_data, n_points,
                                             CAL_SPLINE_NATURAL);
    
    if (err != CAL_OK) {
        printf("初始化失败\n");
        return -1;
    }
    
    // 插值计算
    printf("x\t插值结果\t一阶导数\t二阶导数\n");
    for (float x = 0.0f; x <= 4.0f; x += 0.5f) {
        float y, dy, ddy;
        err = cal_cubic_spline_eval(&spline, x, &y, &dy, &ddy);
        if (err == CAL_OK) {
            printf("%.1f\t%.4f\t\t%.4f\t\t%.4f\n", x, y, dy, ddy);
        }
    }
    
    // 示例2：轨迹规划
    printf("\n=== 示例2：电机位置轨迹规划 ===\n");
    
    // 关键位置点（角度，单位：度）
    float time_points[] = {0.0f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f};
    float position_points[] = {0.0f, 30.0f, 60.0f, 90.0f, 60.0f, 0.0f};
    uint32_t n_waypoints = 6;
    
    // 使用固定边界条件（起始和结束速度为0）
    cal_cubic_spline_t trajectory;
    err = cal_cubic_spline_init_clamped(&trajectory, 
                                         time_points, 
                                         position_points, 
                                         n_waypoints,
                                         0.0f,  // 起始速度
                                         0.0f); // 结束速度
    
    if (err != CAL_OK) {
        printf("轨迹初始化失败\n");
        return -1;
    }
    
    // 生成轨迹（100Hz采样）
    float dt = 0.01f;
    printf("时间(s)\t位置(°)\t速度(°/s)\t加速度(°/s²)\n");
    
    for (float t = 0.0f; t <= 5.0f; t += 0.5f) {
        float pos, vel, acc;
        err = cal_cubic_spline_eval(&trajectory, t, &pos, &vel, &acc);
        if (err == CAL_OK) {
            printf("%.2f\t%.2f\t%.2f\t\t%.2f\n", t, pos, vel, acc);
        }
    }
    
    // 检查最大速度和加速度
    float max_vel = 0.0f, max_acc = 0.0f;
    for (float t = 0.0f; t <= 5.0f; t += dt) {
        float pos, vel, acc;
        cal_cubic_spline_eval(&trajectory, t, &pos, &vel, &acc);
        if (fabsf(vel) > max_vel) max_vel = fabsf(vel);
        if (fabsf(acc) > max_acc) max_acc = fabsf(acc);
    }
    
    printf("\n轨迹统计:\n");
    printf("最大速度: %.2f °/s\n", max_vel);
    printf("最大加速度: %.2f °/s²\n", max_acc);
    
    // 示例3：传感器数据平滑
    printf("\n=== 示例3：传感器数据平滑 ===\n");
    
    // 模拟带噪声的传感器数据
    float sensor_time[] = {0.0f, 0.1f, 0.2f, 0.3f, 0.4f, 0.5f};
    float sensor_data[] = {1.02f, 1.98f, 3.05f, 3.97f, 5.01f, 5.98f};
    uint32_t n_samples = 6;
    
    cal_cubic_spline_t smooth_curve;
    err = cal_cubic_spline_init(&smooth_curve, sensor_time, sensor_data, 
                                 n_samples, CAL_SPLINE_NATURAL);
    
    // 高密度采样获得平滑曲线
    printf("原始数据点:\n");
    for (uint32_t i = 0; i < n_samples; i++) {
        printf("t=%.1f: %.2f\n", sensor_time[i], sensor_data[i]);
    }
    
    printf("\n平滑后数据（10倍采样）:\n");
    for (float t = 0.0f; t <= 0.5f; t += 0.05f) {
        float smoothed;
        cal_cubic_spline_eval(&smooth_curve, t, &smoothed, NULL, NULL);
        printf("t=%.2f: %.4f\n", t, smoothed);
    }
    
    // 清理
    cal_cubic_spline_free(&spline);
    cal_cubic_spline_free(&trajectory);
    cal_cubic_spline_free(&smooth_curve);
    
    return 0;
}
```

## 与其他插值方法比较 / Comparison with Other Methods

| 方法 | 连续性 | 计算复杂度 | 光滑度 | 局部性 |
|------|--------|-----------|--------|--------|
| 线性插值 | $C^0$ | $O(1)$ | 差 | 完全局部 |
| 三次样条 | $C^2$ | $O(n)$ | 好 | 较好 |
| 多项式插值 | $C^\infty$ | $O(n^2)$ | 可能振荡 | 全局 |
| Hermite插值 | $C^1$ | $O(1)$ | 较好 | 完全局部 |

## 变体和扩展 / Variants and Extensions

### 1. B样条 / B-Spline
更灵活的样条表示，支持局部控制

### 2. NURBS
非均匀有理B样条，广泛用于CAD系统

### 3. 张力样条 / Tension Spline
添加张力参数控制曲线形状

### 4. 保形样条 / Shape-Preserving Spline
保持数据的单调性或凸性

## 参考文献 / References

1. de Boor, C. (2001). A Practical Guide to Splines (Revised Edition). Springer.
2. Burden, R. L., & Faires, J. D. (2010). Numerical Analysis (9th ed.). Brooks/Cole.
3. Press, W. H., et al. (2007). Numerical Recipes: The Art of Scientific Computing (3rd ed.). Cambridge University Press.

## 相关算法 / Related Algorithms

- [线性插值](linear_interp.md) - 更简单的插值方法
- [最小二乘拟合](least_squares.md) - 数据拟合方法
- [查表法](lookup_table.md) - 快速插值方法
