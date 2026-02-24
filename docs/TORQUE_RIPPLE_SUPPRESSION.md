# 转矩脉动抑制算法实现文档
# Torque Ripple Suppression Algorithms Implementation

## 概述 Overview

本文档描述了转矩脉动抑制算法的实现，包括谐波电流注入法和重复控制算法。这些算法用于抑制电机运行中的周期性转矩脉动，提高电机运行的平稳性。

This document describes the implementation of torque ripple suppression algorithms, including harmonic current injection and repetitive control. These algorithms are used to suppress periodic torque ripple in motor operation and improve motor smoothness.

## 实现的算法 Implemented Algorithms

### 1. 谐波电流注入法 (Harmonic Current Injection)

**文件 Files:**
- `include/cal_harmonic_injection.h`
- `src/motor/cal_harmonic_injection.c`

**功能 Features:**
- 支持多个谐波分量的叠加 (Supports multiple harmonic components)
- 可配置谐波次数、幅值和相位 (Configurable harmonic order, amplitude, and phase)
- 自动限幅保护 (Automatic amplitude limiting)
- 实时计算dq轴补偿电流 (Real-time dq-axis compensation current calculation)

**典型应用 Typical Applications:**
- 抑制5次、7次谐波引起的转矩脉动 (Suppress 5th and 7th harmonic torque ripple)
- 补偿反电动势谐波 (Compensate back-EMF harmonics)
- 补偿磁链谐波 (Compensate flux harmonics)

**使用示例 Usage Example:**
```c
// 配置谐波分量
cal_harmonic_component_t harmonics[2] = {
    {.order = 5, .amplitude = 0.5f, .phase = 0.0f},
    {.order = 7, .amplitude = 0.3f, .phase = 0.0f}
};

cal_harmonic_injection_config_t config = {
    .num_harmonics = 2,
    .harmonics = harmonics,
    .max_injection_current = 2.0f
};

// 初始化
cal_harmonic_injection_t hi;
cal_harmonic_injection_init(&hi, &config);

// 执行
cal_real_t id_comp, iq_comp;
cal_harmonic_injection_execute(&hi, theta_elec, &id_comp, &iq_comp);

// 将补偿电流加到电流参考值
id_ref += id_comp;
iq_ref += iq_comp;
```

**算法原理 Algorithm Principle:**

谐波注入法通过在电流参考值中注入特定次数的谐波分量来补偿转矩脉动：

The harmonic injection method compensates torque ripple by injecting specific harmonic components into current references:

```
id_comp = Σ A_n * cos(n*θ + φ_n)
iq_comp = Σ A_n * sin(n*θ + φ_n)
```

其中 where:
- `n`: 谐波次数 (harmonic order)
- `A_n`: 谐波幅值 (harmonic amplitude)
- `φ_n`: 谐波相位 (harmonic phase)
- `θ`: 电角度 (electrical angle)

### 2. 重复控制算法 (Repetitive Control)

**文件 Files:**
- `include/cal_repetitive_control.h`
- `src/motor/cal_repetitive_control.c`

**功能 Features:**
- 基于内模原理的周期性扰动抑制 (Periodic disturbance suppression based on internal model principle)
- 自适应学习周期性误差 (Adaptive learning of periodic errors)
- 可调学习增益和补偿增益 (Adjustable learning and compensation gains)
- Q滤波器提高鲁棒性 (Q-filter for improved robustness)
- 输出限幅保护 (Output amplitude limiting)

**典型应用 Typical Applications:**
- 抑制未知谐波引起的转矩脉动 (Suppress torque ripple from unknown harmonics)
- 处理时变周期性扰动 (Handle time-varying periodic disturbances)
- 与谐波注入法组合使用 (Combined use with harmonic injection)

**使用示例 Usage Example:**
```c
// 计算周期采样点数（一个电周期）
uint32_t period_samples = (uint32_t)(sample_freq / electrical_freq);

// 分配延迟缓冲区
cal_real_t* buffer = malloc(period_samples * sizeof(cal_real_t));

// 配置重复控制器
cal_repetitive_control_config_t config = {
    .period_samples = period_samples,
    .learning_gain = 0.95f,
    .q_filter = 0.9f,
    .compensation_gain = 0.5f,
    .output_limit = 5.0f
};

// 初始化
cal_repetitive_control_t rc;
cal_repetitive_control_init(&rc, &config, buffer);

// 执行（每个采样周期）
cal_real_t torque_error = torque_ref - torque_feedback;
cal_real_t compensation;
cal_repetitive_control_execute(&rc, torque_error, &compensation);

// 应用补偿
iq_ref += compensation;
```

**算法原理 Algorithm Principle:**

重复控制器基于内模原理，通过学习和存储一个周期的误差信息来实现周期性扰动的抑制：

The repetitive controller is based on the internal model principle, suppressing periodic disturbances by learning and storing error information over one period:

```
u(k) = Q(z) * [kr * u(k-N) + kc * e(k)]
```

其中 where:
- `u(k)`: 当前输出 (current output)
- `u(k-N)`: N个采样周期前的输出 (output N samples ago)
- `e(k)`: 当前误差 (current error)
- `kr`: 学习增益 (learning gain, typically 0.9-0.99)
- `kc`: 补偿增益 (compensation gain)
- `Q(z)`: 低通滤波器 (low-pass filter for robustness)
- `N`: 周期采样点数 (period in samples)

Q滤波器实现为一阶低通滤波器：
Q-filter is implemented as a first-order low-pass filter:

```
u_filtered(k) = q * u_raw(k) + (1-q) * u_filtered(k-1)
```

## 组合使用策略 Combined Usage Strategy

在实际应用中，建议组合使用两种方法以获得最佳效果：

In practical applications, it is recommended to combine both methods for optimal results:

1. **谐波注入法** 用于处理已知的主要谐波（如5次、7次）
   - 优点：响应快速，针对性强
   - 缺点：需要预先知道谐波特性

2. **重复控制法** 用于处理剩余的未知谐波和时变扰动
   - 优点：自适应学习，无需预知谐波
   - 缺点：需要学习周期，收敛较慢

**组合实现示例 Combined Implementation Example:**
```c
// 1. 谐波注入补偿已知谐波
cal_real_t id_harmonic, iq_harmonic;
cal_harmonic_injection_execute(&hi, theta_elec, &id_harmonic, &iq_harmonic);

// 2. 重复控制补偿剩余误差
cal_real_t torque_error = torque_ref - torque_feedback;
cal_real_t iq_repetitive;
cal_repetitive_control_execute(&rc, torque_error, &iq_repetitive);

// 3. 应用总补偿
id_ref += id_harmonic;
iq_ref += iq_harmonic + iq_repetitive;
```

## 参数调整指南 Parameter Tuning Guide

### 谐波注入参数 Harmonic Injection Parameters

1. **谐波次数 (Harmonic Order)**
   - 常用：5次、7次、11次、13次
   - 根据电机特性和FFT分析确定

2. **谐波幅值 (Harmonic Amplitude)**
   - 初始值：0.1-0.5A
   - 通过实验调整以最小化转矩脉动
   - 注意不要超过最大注入电流限制

3. **谐波相位 (Harmonic Phase)**
   - 初始值：0
   - 通过实验微调以获得最佳抑制效果
   - 相位误差会显著影响抑制效果

### 重复控制参数 Repetitive Control Parameters

1. **学习增益 (Learning Gain, kr)**
   - 范围：0.9-0.99
   - 较大值：收敛快，但可能不稳定
   - 较小值：收敛慢，但更稳定

2. **Q滤波器系数 (Q-filter, q)**
   - 范围：0.9-0.95
   - 较大值：学习效果好，但鲁棒性差
   - 较小值：鲁棒性好，但学习效果差

3. **补偿增益 (Compensation Gain, kc)**
   - 范围：0.3-0.7
   - 根据系统响应速度调整
   - 过大可能导致振荡

4. **周期采样点数 (Period Samples, N)**
   - 计算：N = fs / fe
   - fs: 采样频率
   - fe: 电频率（转速 * 极对数 / 60）

## 测试结果 Test Results

所有单元测试通过：
All unit tests passed:

```
=== Unity Test Run: test_torque_ripple_suppression.c ===
PASS: test_harmonic_injection_init
PASS: test_harmonic_injection_null_pointer
PASS: test_harmonic_injection_single_harmonic
PASS: test_harmonic_injection_multiple_harmonics
PASS: test_harmonic_injection_limiting
PASS: test_harmonic_injection_set_harmonic
PASS: test_repetitive_control_init
PASS: test_repetitive_control_null_pointer
PASS: test_repetitive_control_invalid_params
PASS: test_repetitive_control_execute_basic
PASS: test_repetitive_control_periodic_learning
PASS: test_repetitive_control_output_limiting
PASS: test_repetitive_control_reset
PASS: test_repetitive_control_set_learning_gain

14 Tests 0 Failures 0 Ignored
```

## 性能考虑 Performance Considerations

### 谐波注入 Harmonic Injection
- 计算复杂度：O(n)，n为谐波分量数量
- 内存占用：固定，取决于谐波分量数量
- 实时性：优秀，每次调用仅需几个三角函数计算

### 重复控制 Repetitive Control
- 计算复杂度：O(1)
- 内存占用：O(N)，N为周期采样点数（通常100-1000）
- 实时性：优秀，每次调用仅需简单的加法和乘法

## 相关文件 Related Files

- 测试文件：`tests/unit/test_torque_ripple_suppression.c`
- 示例文件：`examples/example_torque_ripple_suppression.c`
- 需求文档：`.kiro/specs/control-algorithms-library/requirements.md` (需求9.5)
- 设计文档：`.kiro/specs/control-algorithms-library/design.md`

## 参考文献 References

1. Harnefors, L., & Nee, H. P. (1998). "A general algorithm for speed and position estimation of AC motors." IEEE Transactions on Industrial Electronics.

2. Zhou, K., & Wang, D. (2001). "Digital repetitive controlled three-phase PWM rectifier." IEEE Transactions on Power Electronics.

3. Holtz, J. (1996). "Methods for speed sensorless control of AC drives." IEEE Annual Conference of Industrial Electronics Society.

## 版本历史 Version History

- v1.0.0 (2024): 初始实现 Initial implementation
  - 谐波电流注入法
  - 重复控制算法
  - 完整的单元测试
  - 使用示例

## 作者 Author

Control Algorithms Library Team

## 许可证 License

See project LICENSE file.
