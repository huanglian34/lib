# LLC谐振变换器控制算法实现文档

## 概述

本文档描述LLC谐振变换器控制算法的实现，包括频率调制控制、电压模式控制、谐振频率跟踪和软开关优化。

## 实现文件

- **头文件**: `include/cal_llc_resonant.h`
- **实现文件**: `src/power/cal_llc_resonant.c`
- **示例文件**: `examples/example_llc_resonant.c`
- **测试文件**: `test_llc_simple.c`

## LLC谐振变换器原理

### 基本结构

LLC谐振变换器由以下部分组成：
- **Lr**: 谐振电感
- **Cr**: 谐振电容
- **Lm**: 励磁电感（变压器励磁电感）
- **变压器**: 实现电气隔离和电压变换

### 工作原理

LLC谐振变换器通过调节开关频率来控制输出电压：

1. **开关频率 > 谐振频率 (fs > fr)**
   - 工作在感性区域
   - 电压增益 < 1（降压）
   - 可实现零电压开关（ZVS）
   - 这是最常用的工作区域

2. **开关频率 = 谐振频率 (fs = fr)**
   - 工作在谐振点
   - 电压增益 ≈ k/(k-1)，其中k = Lm/Lr
   - 效率最高
   - 理想的工作点

3. **开关频率 < 谐振频率 (fs < fr)**
   - 工作在容性区域
   - 电压增益 > 1（升压）
   - 可实现零电流开关（ZCS）
   - 通常避免在此区域工作

### 关键参数

1. **谐振频率 (fr)**
   ```
   fr = 1 / (2π√(Lr·Cr))
   ```

2. **电感比 (k)**
   ```
   k = Lm / Lr
   ```
   - 典型值：3-10
   - 影响电压增益曲线

3. **品质因数 (Q)**
   ```
   Q = √(Lr/Cr) / R_ac
   ```
   - 影响增益曲线的陡峭程度
   - 典型值：0.3-0.7

## 实现特性

### 1. 谐振参数计算

提供以下计算函数：

```c
// 计算谐振频率
cal_error_t cal_llc_calculate_resonant_freq(
    cal_real_t Lr,
    cal_real_t Cr,
    cal_real_t* fr
);

// 计算品质因数
cal_error_t cal_llc_calculate_quality_factor(
    cal_real_t Lr,
    cal_real_t Cr,
    cal_real_t R_ac,
    cal_real_t* Q
);

// 计算电感比
cal_error_t cal_llc_calculate_inductance_ratio(
    cal_real_t Lm,
    cal_real_t Lr,
    cal_real_t* k
);

// 计算电压增益（简化模型）
cal_error_t cal_llc_calculate_voltage_gain(
    const cal_llc_resonant_params_t* params,
    cal_real_t fs,
    cal_real_t* gain
);
```

### 2. 电压模式控制

实现基于PID的频率调制控制：

```c
// 初始化控制器
cal_error_t cal_llc_resonant_voltage_mode_init(
    cal_llc_resonant_voltage_mode_t* controller,
    const cal_llc_resonant_voltage_mode_config_t* config
);

// 执行控制
cal_error_t cal_llc_resonant_voltage_mode_execute(
    cal_llc_resonant_voltage_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t v_in,
    cal_llc_resonant_pwm_t* pwm
);
```

**控制算法流程**：
1. 计算电压误差：e = v_ref - v_out
2. PID控制器计算开关频率
3. 频率限幅（freq_min ~ freq_max）
4. 可选：谐振频率跟踪优化
5. 可选：ZVS优化（确保工作在感性区域）
6. 生成PWM信号（固定50%占空比）

### 3. 谐振频率跟踪

当启用频率跟踪时，控制器会：
- 根据输入输出电压比计算期望增益
- 如果增益接近1，将频率拉向谐振频率
- 提高效率，优化软开关性能

```c
if (controller->enable_freq_tracking) {
    cal_real_t desired_gain = (v_ref * controller->params.n) / v_in;
    if (desired_gain > 0.8 && desired_gain < 1.2) {
        cal_real_t freq_error = switching_freq - controller->params.fr;
        switching_freq = switching_freq - 0.1 * freq_error;
    }
}
```

### 4. 零电压开关（ZVS）优化

当启用ZVS优化时：
- 确保开关频率略高于谐振频率（约105%）
- 保证工作在感性区域
- 实现软开关，降低开关损耗

```c
if (controller->enable_zvs) {
    cal_real_t zvs_min_freq = controller->params.fr * 1.05;
    if (switching_freq < zvs_min_freq) {
        switching_freq = cal_saturate(zvs_min_freq, 
                                     controller->freq_min, 
                                     controller->freq_max);
    }
}
```

### 5. PWM生成

LLC谐振变换器使用固定50%占空比：

```c
cal_error_t cal_llc_resonant_generate_pwm(
    cal_real_t switching_freq,
    cal_real_t dead_time,
    cal_llc_resonant_pwm_t* pwm
);
```

输出结构：
```c
typedef struct {
    cal_real_t switching_freq;  // 开关频率 (Hz)
    cal_real_t duty_cycle;      // 占空比（固定0.5）
    cal_real_t dead_time;       // 死区时间 (秒)
} cal_llc_resonant_pwm_t;
```

## 使用示例

### 基本配置

```c
// 1. 定义谐振网络参数
cal_llc_resonant_params_t resonant_params = {
    .Lr = 100e-6,      // 谐振电感：100 μH
    .Cr = 100e-9,      // 谐振电容：100 nF
    .Lm = 500e-6,      // 励磁电感：500 μH
    .n = 2.0,          // 变压器匝比：2:1
    .fr = 0.0,         // 谐振频率（自动计算）
    .Q = 0.5,          // 品质因数
    .k = 0.0           // 电感比（自动计算）
};

// 2. 配置PID参数
cal_pid_config_t pid_config = {
    .kp = 5000.0,           // 比例系数
    .ki = 1000.0,           // 积分系数
    .kd = 100.0,            // 微分系数
    .integral_max = 200000.0,
    .integral_min = 50000.0,
    .output_max = 200000.0,
    .output_min = 50000.0
};

// 3. 配置LLC控制器
cal_llc_resonant_voltage_mode_config_t llc_config = {
    .voltage_pid_config = pid_config,
    .params = resonant_params,
    .freq_min = 50000.0,       // 最小开关频率：50 kHz
    .freq_max = 200000.0,      // 最大开关频率：200 kHz
    .dead_time = 200e-9,       // 死区时间：200 ns
    .enable_zvs = 1,           // 启用ZVS优化
    .enable_freq_tracking = 1  // 启用频率跟踪
};

// 4. 初始化控制器
cal_llc_resonant_voltage_mode_t controller;
cal_llc_resonant_voltage_mode_init(&controller, &llc_config);
```

### 闭环控制

```c
// 控制循环
cal_real_t v_ref = 24.0;  // 目标输出电压：24V
cal_real_t v_in = 48.0;   // 输入电压：48V
cal_real_t v_out;         // 输出电压反馈

while (running) {
    // 读取输出电压反馈
    v_out = read_output_voltage();
    
    // 执行控制算法
    cal_llc_resonant_pwm_t pwm;
    cal_llc_resonant_voltage_mode_execute(
        &controller,
        v_ref,
        v_out,
        v_in,
        &pwm
    );
    
    // 应用PWM信号
    set_switching_frequency(pwm.switching_freq);
    set_duty_cycle(pwm.duty_cycle);
    set_dead_time(pwm.dead_time);
    
    // 控制周期延迟
    delay_us(100);
}
```

## 参数调优指南

### PID参数调优

1. **比例系数 (Kp)**
   - 影响频率调整的灵敏度
   - 典型值：1000-10000
   - 过大会导致振荡，过小响应慢

2. **积分系数 (Ki)**
   - 消除稳态误差
   - 典型值：100-2000
   - 过大会导致超调

3. **微分系数 (Kd)**
   - 改善动态响应
   - 典型值：10-500
   - 对噪声敏感

### 频率范围设置

1. **最小频率 (freq_min)**
   - 建议设置为谐振频率的70-90%
   - 避免工作在容性区域
   - 典型值：0.7 * fr ~ 0.9 * fr

2. **最大频率 (freq_max)**
   - 建议设置为谐振频率的2-4倍
   - 考虑开关损耗和EMI
   - 典型值：2 * fr ~ 4 * fr

### 死区时间设置

- 根据开关管特性选择
- 典型值：100-500 ns
- 过小可能导致直通，过大降低效率

## 测试结果

### 测试配置

- 谐振电感 Lr = 100 μH
- 谐振电容 Cr = 100 nF
- 励磁电感 Lm = 500 μH
- 变压器匝比 n = 2:1
- 谐振频率 fr = 50.3 kHz
- 电感比 k = 5.0

### 测试结果

1. **谐振频率计算**: ✓ 通过
   - 计算结果：50.3 kHz
   - 与理论值一致

2. **电感比计算**: ✓ 通过
   - 计算结果：k = 5.00
   - 正确

3. **控制器初始化**: ✓ 通过
   - 初始开关频率：50.3 kHz（谐振频率）

4. **控制执行**: ✓ 通过
   - 输入：v_ref=24V, v_out=20V, v_in=48V
   - 输出：开关频率=185.0 kHz
   - 占空比：50.0%
   - 死区时间：200 ns

5. **电压增益计算**: ✓ 通过
   - 在谐振频率时增益：1.247
   - 符合理论预期

6. **参数设置**: ✓ 通过
   - 电压参考值设置成功
   - 频率范围设置成功

7. **控制器重置**: ✓ 通过
   - 重置后开关频率恢复到谐振频率

## 性能特点

### 优点

1. **高效率**
   - 可实现零电压开关（ZVS）
   - 可实现零电流开关（ZCS）
   - 软开关降低开关损耗

2. **宽输入电压范围**
   - 通过频率调制适应输入变化
   - 无需额外的前级稳压

3. **良好的动态响应**
   - 频率调制响应快
   - PID控制保证稳定性

4. **低EMI**
   - 软开关减少dv/dt和di/dt
   - 降低电磁干扰

### 限制

1. **复杂度**
   - 需要精确的谐振参数设计
   - 控制算法相对复杂

2. **频率范围**
   - 工作频率范围受限于谐振网络
   - 需要权衡效率和调节范围

3. **负载范围**
   - 轻载时可能难以维持ZVS
   - 需要考虑最小负载要求

## 应用场景

LLC谐振变换器适用于：

1. **服务器电源**
   - 高效率要求
   - 宽输入电压范围

2. **通信电源**
   - 高功率密度
   - 低EMI要求

3. **电动汽车充电器**
   - 高效率
   - 宽输出电压范围

4. **工业电源**
   - 可靠性要求高
   - 效率要求高

## 参考资料

1. "Design and Application Guide of LLC Resonant Converter" - Texas Instruments
2. "LLC Resonant Converter Design" - Infineon
3. "Practical Design Methodology for LLC Resonant Converter" - IEEE Transactions

## 版本历史

- **v1.0.0** (2024): 初始实现
  - 电压模式控制
  - 频率调制
  - 谐振频率跟踪
  - ZVS优化
