# 控制算法库文档 (Control Algorithms Library Documentation)

## 概述 (Overview)

本文档系统提供了控制算法库中所有算法的详细说明，包括数学原理、实现步骤、参数配置和使用示例。

## 算法分类 (Algorithm Categories)

### 1. 控制算法 (Control Algorithms)
位于 `control/` 目录，包含各种控制器实现：

- [位置式PID控制器](control/pid_position.md) - 经典PID控制的位置式实现
- [增量式PID控制器](control/pid_incremental.md) - 增量式PID实现
- [积分分离PID](control/pid_integral_separation.md) - 带积分分离的PID控制
- [抗积分饱和PID](control/pid_anti_windup.md) - 防止积分饱和的PID控制
- [模糊PID控制](control/fuzzy_pid.md) - 基于模糊逻辑的PID控制
- [神经网络PID](control/neural_pid.md) - 基于神经网络的自适应PID
- [滑模控制](control/sliding_mode.md) - 滑模变结构控制
- [模型预测控制](control/mpc.md) - MPC控制器
- [LQR控制器](control/lqr.md) - 线性二次型调节器
- [极点配置](control/pole_placement.md) - 状态反馈极点配置

### 2. 滤波算法 (Filter Algorithms)
位于 `filter/` 目录，包含各种滤波器实现：

- [一阶低通滤波器](filter/first_order_lpf.md) - 简单的一阶低通滤波
- [二阶低通滤波器](filter/second_order_lpf.md) - 二阶低通滤波
- [巴特沃斯滤波器](filter/butterworth.md) - 巴特沃斯滤波器设计
- [移动平均滤波器](filter/moving_average.md) - 移动平均滤波
- [中值滤波器](filter/median_filter.md) - 中值滤波
- [卡尔曼滤波器](filter/kalman.md) - 卡尔曼滤波
- [IIR滤波器](filter/iir.md) - 无限脉冲响应滤波器
- [FIR滤波器](filter/fir.md) - 有限脉冲响应滤波器

### 3. 电机控制 (Motor Control)
位于 `motor/` 目录，包含FOC和电机控制算法：

- [Clarke变换](motor/clarke.md) - 三相到两相变换
- [Park变换](motor/park.md) - 静止坐标系到旋转坐标系变换
- [SVPWM](motor/svpwm.md) - 空间矢量脉宽调制
- [SPWM](motor/spwm.md) - 正弦脉宽调制
- [DPWM](motor/dpwm.md) - 不连续PWM
- [电流环控制](motor/current_loop.md) - dq轴电流环PI控制
- [速度环控制](motor/speed_loop.md) - 速度环PI控制
- [位置环控制](motor/position_loop.md) - 位置环PID控制
- [弱磁控制](motor/field_weakening.md) - 电压限幅弱磁控制
- [MTPA控制](motor/mtpa.md) - 最大转矩电流比控制
- [I/F启动](motor/if_startup.md) - 无感启动算法
- [高频注入法](motor/hfi.md) - 高频注入无感控制
- [混合无感控制](motor/hybrid_sensorless.md) - 混合无感控制策略
- [电阻辨识](motor/resistance_id.md) - 定子电阻辨识
- [电感辨识](motor/inductance_id.md) - 定子电感辨识
- [递推最小二乘](motor/rls.md) - RLS参数辨识
- [死区补偿](motor/deadtime_compensation.md) - 死区补偿算法
- [谐波注入](motor/harmonic_injection.md) - 谐波电流注入
- [重复控制](motor/repetitive_control.md) - 转矩脉动抑制

### 4. 观测器 (Observer)
位于 `observer/` 目录，包含状态观测和估计算法：

- [滑模观测器](observer/sliding_mode_observer.md) - SMO无感观测器
- [扩展卡尔曼滤波器](observer/ekf.md) - EKF状态估计
- [无迹卡尔曼滤波器](observer/ukf.md) - UKF状态估计
- [龙伯格观测器](observer/luenberger.md) - 龙伯格状态观测器
- [MRAS观测器](observer/mras.md) - 模型参考自适应观测器
- [PLL观测器](observer/pll.md) - 锁相环观测器

### 5. 电源控制 (Power Control)
位于 `power/` 目录，包含各种电源变换器控制算法：

- [Buck变换器控制](power/buck.md) - 降压变换器控制算法
- [Boost变换器控制](power/boost.md) - 升压变换器控制算法
- [Buck-Boost变换器控制](power/buck_boost.md) - 升降压变换器控制
- [全桥变换器控制](power/full_bridge.md) - 全桥变换器移相控制
- [半桥变换器控制](power/half_bridge.md) - 半桥变换器控制
- [LLC谐振变换器控制](power/llc_resonant.md) - LLC谐振变换器控制
- [软启动算法](power/soft_start.md) - 电源软启动控制
- [过流保护](power/overcurrent_protection.md) - 过流保护算法

### 6. 信号处理 (Signal Processing)
位于 `signal/` 目录，包含信号分析和处理算法：

- [快速傅里叶变换](signal/fft.md) - FFT频谱分析算法
- [逆快速傅里叶变换](signal/ifft.md) - IFFT算法
- [窗函数](signal/window_functions.md) - 各种窗函数实现
- [希尔伯特变换](signal/hilbert.md) - 希尔伯特变换
- [小波变换](signal/wavelet.md) - 小波变换算法

### 7. 数学算法 (Mathematical Algorithms)
位于 `math/` 目录，包含基础数学运算算法：

- [CORDIC算法](math/cordic.md) - 三角函数快速计算
- [查表法](math/lookup_table.md) - 查表法实现
- [矩阵运算](math/matrix.md) - 矩阵基本运算
- [线性插值](math/linear_interp.md) - 线性插值算法
- [三次样条插值](math/cubic_spline.md) - 三次样条插值
- [最小二乘法](math/least_squares.md) - 最小二乘拟合

### 8. 优化算法 (Optimization Algorithms)
位于 `optimization/` 目录，包含参数优化算法：

- [梯度下降](optimization/gradient_descent.md) - 梯度下降优化算法
- [牛顿法](optimization/newton_method.md) - 牛顿优化方法
- [粒子群优化](optimization/particle_swarm.md) - PSO算法
- [遗传算法](optimization/genetic_algorithm.md) - 遗传算法优化

## 文档使用指南 (Documentation Guide)

每个算法文档包含以下部分：

1. **概述** - 算法的基本介绍和应用场景
2. **数学原理** - 详细的数学公式和理论推导
3. **算法步骤** - 具体的实现步骤
4. **参数说明** - 参数含义和典型取值范围
5. **使用场景** - 适用的应用场合
6. **优缺点** - 算法的优势和局限性
7. **代码示例** - C语言实现示例
8. **参考文献** - 相关学术文献和资料

## 快速导航 (Quick Navigation)

### 按应用场景选择算法

#### 温度控制
- 简单系统：[位置式PID](control/pid_position.md)
- 需要防止积分饱和：[抗积分饱和PID](control/pid_anti_windup.md)
- 大惯性系统：[积分分离PID](control/pid_integral_separation.md)

#### 电机控制
- 速度控制：[增量式PID](control/pid_incremental.md)
- 位置控制：[位置式PID](control/pid_position.md)
- 高性能控制：[滑模控制](control/sliding_mode.md)

#### 电源控制
- 降压应用：[Buck变换器](power/buck.md)
- 升压应用：[Boost变换器](power/boost.md)
- 宽输入范围：[Buck-Boost变换器](power/buck_boost.md)
- 隔离电源：[全桥变换器](power/full_bridge.md)

#### 信号处理
- 频谱分析：[FFT](signal/fft.md) + [窗函数](signal/window_functions.md)
- 噪声滤除：[卡尔曼滤波](filter/kalman.md)
- 平滑处理：[移动平均](filter/moving_average.md)

#### 参数优化
- 快速优化：[梯度下降](optimization/gradient_descent.md)
- 高精度优化：[牛顿法](optimization/newton_method.md)
- 全局优化：[粒子群优化](optimization/particle_swarm.md)、[遗传算法](optimization/genetic_algorithm.md)
- PID参数整定：[粒子群优化](optimization/particle_swarm.md)、[遗传算法](optimization/genetic_algorithm.md)
- 多目标优化：[遗传算法](optimization/genetic_algorithm.md)

### 算法性能对比

#### 控制算法对比

| 算法 | 复杂度 | 响应速度 | 鲁棒性 | 适用场景 |
|------|--------|----------|--------|----------|
| 位置式PID | 低 | 中 | 中 | 通用控制 |
| 增量式PID | 低 | 快 | 中 | 增量输出 |
| 模糊PID | 中 | 中 | 高 | 非线性系统 |
| 滑模控制 | 中 | 快 | 高 | 不确定系统 |
| MPC | 高 | 中 | 高 | 多约束系统 |

#### 滤波算法对比

| 算法 | 计算量 | 延迟 | 噪声抑制 | 适用场景 |
|------|--------|------|----------|----------|
| 移动平均 | 低 | 高 | 中 | 简单平滑 |
| 一阶低通 | 低 | 低 | 中 | 实时滤波 |
| 卡尔曼滤波 | 中 | 低 | 高 | 状态估计 |
| 中值滤波 | 中 | 中 | 高 | 脉冲噪声 |

## 快速开始 (Quick Start)

1. 根据应用需求选择合适的算法类别
2. 阅读具体算法文档了解原理和参数
3. 参考代码示例进行实现
4. 根据实际情况调整参数

### 典型开发流程

```
1. 需求分析 → 2. 算法选择 → 3. 参数设计 → 4. 代码实现 → 5. 测试验证 → 6. 参数优化
```

## 贡献指南 (Contributing)

欢迎贡献新的算法文档或改进现有文档。请遵循统一的文档格式和命名规范。

## 版本信息 (Version)

- 文档版本：v2.0
- 最后更新：2024
- 包含算法数量：40+

## 文档索引 (Document Index)

### 控制算法 (10个)
位置式PID | 增量式PID | 积分分离PID | 抗积分饱和PID | 模糊PID | 神经网络PID | 滑模控制 | MPC | LQR | 极点配置

### 滤波算法 (8个)
一阶低通 | 二阶低通 | 巴特沃斯 | 移动平均 | 中值滤波 | 卡尔曼滤波 | IIR | FIR

### 电源控制 (8个)
Buck | Boost | Buck-Boost | 全桥 | 半桥 | LLC谐振 | 软启动 | 过流保护

### 信号处理 (5个)
FFT | IFFT | 窗函数 | 希尔伯特变换 | 小波变换

### 数学算法 (6个)
CORDIC | 查表法 | 矩阵运算 | 线性插值 | 三次样条 | 最小二乘

### 优化算法 (4个)
梯度下降 | 牛顿法 | 粒子群优化 | 遗传算法

---

**总计：41个算法文档**
