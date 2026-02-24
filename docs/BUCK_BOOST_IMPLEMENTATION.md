# Buck-Boost变换器控制算法实现

## 概述

本文档描述Buck-Boost变换器控制算法的实现，包括电压模式控制和电流模式控制。

## Buck-Boost变换器特性

Buck-Boost变换器是一种可升压或降压的DC-DC变换器：

- **输出电压范围**：可以高于或低于输入电压
- **输出极性**：与输入电压相反（反相）
- **电压关系**：Vout = -Vin * D / (1 - D)
- **占空比范围**：0 < D < 1

### 工作模式

- D < 0.5: 降压模式（|Vout| < Vin）
- D = 0.5: |Vout| = Vin
- D > 0.5: 升压模式（|Vout| > Vin）

## 实现文件

- **头文件**: `include/cal_buck_boost.h`
- **实现文件**: `src/power/cal_buck_boost.c`
- **示例程序**: `examples/example_buck_boost.c`

## 控制模式

### 1. 电压模式控制

直接使用输出电压反馈，通过PID控制器计算占空比。

**特点**：
- 实现简单
- 动态响应好
- 可选前馈补偿

**前馈公式**：D_ff = |Vref| / (|Vref| + Vin)

### 2. 电流模式控制

采用双环控制结构：
- 外环：电压环（稳态精度）
- 内环：电流环（快速响应）

**特点**：
- 动态响应快
- 自动限流保护
- 补偿简单


## API接口

### 电压模式控制

```c
// 初始化
cal_error_t cal_buck_boost_voltage_mode_init(
    cal_buck_boost_voltage_mode_t* controller,
    const cal_buck_boost_voltage_mode_config_t* config
);

// 执行控制
cal_error_t cal_buck_boost_voltage_mode_execute(
    cal_buck_boost_voltage_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t v_in,
    cal_real_t* duty_cycle
);

// 重置
cal_error_t cal_buck_boost_voltage_mode_reset(
    cal_buck_boost_voltage_mode_t* controller
);

// 设置参考电压
cal_error_t cal_buck_boost_voltage_mode_set_vref(
    cal_buck_boost_voltage_mode_t* controller,
    cal_real_t v_ref
);
```

### 电流模式控制

```c
// 初始化
cal_error_t cal_buck_boost_current_mode_init(
    cal_buck_boost_current_mode_t* controller,
    const cal_buck_boost_current_mode_config_t* config
);

// 执行控制
cal_error_t cal_buck_boost_current_mode_execute(
    cal_buck_boost_current_mode_t* controller,
    cal_real_t v_ref,
    cal_real_t v_out,
    cal_real_t i_L,
    cal_real_t v_in,
    cal_real_t* duty_cycle
);


// 重置
cal_error_t cal_buck_boost_current_mode_reset(
    cal_buck_boost_current_mode_t* controller
);

// 设置参考电压
cal_error_t cal_buck_boost_current_mode_set_vref(
    cal_buck_boost_current_mode_t* controller,
    cal_real_t v_ref
);

// 设置电流限制
cal_error_t cal_buck_boost_current_mode_set_current_limit(
    cal_buck_boost_current_mode_t* controller,
    cal_real_t i_limit
);
```

## 测试结果

所有测试通过：

1. ✓ 电压模式控制器初始化成功
2. ✓ 电压模式控制执行成功
3. ✓ 电流模式控制器初始化成功
4. ✓ 电流模式控制执行成功
5. ✓ 重置功能正常
6. ✓ 参数设置功能正常
7. ✓ 错误处理正常（空指针检测、无效参数检测）

## 应用场景

1. 电池供电系统（电池电压变化范围大）
2. 需要输出电压可高可低的场合
3. 输入电压不稳定的系统
4. 需要输出电压极性反转的应用

## 实现要点

1. **前馈补偿**：使用绝对值计算，避免极性问题
2. **除零保护**：分母检查，避免数值不稳定
3. **占空比限制**：通常限制在0.9以下，保证稳定性
4. **电流限制**：电流模式控制提供自动限流保护
5. **参数验证**：完整的输入参数检查和错误处理

## 需求验证

本实现满足需求8.5：
- ✓ 提供Buck-Boost变换器控制算法
- ✓ 支持电压模式控制
- ✓ 支持电流模式控制
- ✓ 可处理升压和降压两种工作模式
