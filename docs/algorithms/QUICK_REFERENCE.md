# 算法快速参考 / Algorithm Quick Reference

## 控制算法速查 / Control Algorithms Quick Reference

| 算法 | 适用场景 | 优点 | 缺点 | 文档链接 |
|------|----------|------|------|----------|
| 位置式PID | 通用控制 | 简单易用 | 积分饱和 | [详情](control/pid_position.md) |
| 增量式PID | 增量输出 | 防饱和 | 需积分 | [详情](control/pid_incremental.md) |
| 模糊PID | 非线性系统 | 鲁棒性强 | 计算量大 | [详情](control/fuzzy_pid.md) |
| 滑模控制 | 不确定系统 | 快速响应 | 抖振 | [详情](control/sliding_mode.md) |
| MPC | 多约束系统 | 预测能力 | 计算复杂 | [详情](control/mpc.md) |

## 滤波算法速查 / Filter Algorithms Quick Reference

| 算法 | 延迟 | 噪声抑制 | 计算量 | 文档链接 |
|------|------|----------|--------|----------|
| 移动平均 | 高 | 中 | 低 | [详情](filter/moving_average.md) |
| 一阶低通 | 低 | 中 | 低 | [详情](filter/first_order_lpf.md) |
| 卡尔曼滤波 | 低 | 高 | 中 | [详情](filter/kalman.md) |
| 中值滤波 | 中 | 高(脉冲) | 中 | [详情](filter/median_filter.md) |

## 电源控制速查 / Power Control Quick Reference

| 拓扑 | 输入输出关系 | 功率范围 | 效率 | 文档链接 |
|------|--------------|----------|------|----------|
| Buck | Vout < Vin | 低-中 | >90% | [详情](power/buck.md) |
| Boost | Vout > Vin | 低-中 | >85% | [详情](power/boost.md) |
| Buck-Boost | 任意 | 低-中 | >80% | [详情](power/buck_boost.md) |
| 全桥 | 隔离 | 中-高 | >95% | [详情](power/full_bridge.md) |
| LLC | 隔离 | 中-高 | >96% | [详情](power/llc_resonant.md) |

## 信号处理速查 / Signal Processing Quick Reference

| 算法 | 应用 | 复杂度 | 文档链接 |
|------|------|--------|----------|
| FFT | 频谱分析 | O(N log N) | [详情](signal/fft.md) |
| 窗函数 | 减少泄漏 | O(N) | [详情](signal/window_functions.md) |
| 希尔伯特变换 | 包络检测 | O(N log N) | [详情](signal/hilbert.md) |
| 小波变换 | 时频分析 | O(N) | [详情](signal/wavelet.md) |

## 数学算法速查 / Math Algorithms Quick Reference

| 算法 | 用途 | 速度 | 精度 | 文档链接 |
|------|------|------|------|----------|
| CORDIC | 三角函数 | 中 | 高 | [详情](math/cordic.md) |
| 查表法 | 快速计算 | 快 | 中 | [详情](math/lookup_table.md) |
| 矩阵运算 | 线性代数 | 慢 | 高 | [详情](math/matrix.md) |
| 线性插值 | 数据平滑 | 快 | 低 | [详情](math/linear_interp.md) |

## 优化算法速查 / Optimization Algorithms Quick Reference

| 算法 | 类型 | 收敛速度 | 全局最优 | 文档链接 |
|------|------|----------|----------|----------|
| 梯度下降 | 梯度法 | 快 | 否 | [详情](optimization/gradient_descent.md) |
| 牛顿法 | 二阶法 | 很快 | 否 | [详情](optimization/newton_method.md) |
| 粒子群 | 群智能 | 中 | 是 | [详情](optimization/particle_swarm.md) |
| 遗传算法 | 进化算法 | 慢 | 是 | [详情](optimization/genetic_algorithm.md) |

## 常用参数范围 / Common Parameter Ranges

### PID参数
- **Kp**: 0.1 ~ 10.0（根据系统增益）
- **Ki**: 0.01 ~ 1.0（积分时间常数的倒数）
- **Kd**: 0.001 ~ 0.1（微分时间常数）

### 滤波器参数
- **截止频率**: 信号频率的1/10 ~ 1/2
- **采样频率**: 信号频率的10倍以上
- **窗口大小**: 5 ~ 50（移动平均）

### 电源控制参数
- **开关频率**: 20kHz ~ 200kHz
- **死区时间**: 100ns ~ 1us
- **电流限制**: 额定电流的1.5 ~ 2倍

## 选择决策树 / Selection Decision Tree

### 控制器选择
```
需要控制什么？
├─ 温度/压力 → PID控制器
├─ 电机速度 → 增量式PID
├─ 电机位置 → 位置式PID
├─ 非线性系统 → 模糊PID/滑模控制
└─ 多约束优化 → MPC
```

### 滤波器选择
```
噪声类型？
├─ 高斯白噪声 → 卡尔曼滤波
├─ 脉冲噪声 → 中值滤波
├─ 简单平滑 → 移动平均
└─ 实时性要求高 → 一阶低通
```

### 电源拓扑选择
```
输入输出关系？
├─ 降压 → Buck
├─ 升压 → Boost
├─ 升降压 → Buck-Boost
└─ 需要隔离？
    ├─ 中功率 → 半桥/全桥
    └─ 高效率 → LLC谐振
```

## 性能对比图表 / Performance Comparison Charts

### 控制算法性能雷达图
```
        响应速度
            |
    鲁棒性  +  计算复杂度
            |
        实现难度
```

- **PID**: 中等均衡
- **模糊PID**: 鲁棒性强，复杂度高
- **滑模**: 响应快，实现难
- **MPC**: 全面但复杂

### 滤波器特性对比
```
延迟 vs 噪声抑制

高抑制 |     卡尔曼
       |   
       |  中值
       | 
低抑制 | 移动平均  一阶低通
       +------------------
       低延迟        高延迟
```

## 实用公式 / Practical Formulas

### 采样定理
$$f_s \geq 2f_{max}$$

### PID输出限幅
$$u_{min} \leq u(t) \leq u_{max}$$

### 一阶低通滤波器
$$y_k = \alpha \cdot x_k + (1-\alpha) \cdot y_{k-1}$$
$$\alpha = \frac{T_s}{T_s + \tau}$$

### Buck变换器占空比
$$D = \frac{V_{out}}{V_{in}}$$

### FFT频率分辨率
$$\Delta f = \frac{f_s}{N}$$

## 调试技巧 / Debugging Tips

### PID调试
1. 先设Ki=0, Kd=0，调Kp到临界振荡
2. 加入Ki消除稳态误差
3. 加入Kd抑制超调

### 滤波器调试
1. 观察原始信号频谱
2. 选择合适的截止频率
3. 检查相位延迟是否可接受

### 电源调试
1. 先开环测试PWM
2. 加入电流环
3. 最后加入电压环
4. 逐步提高带宽

## 常见错误 / Common Mistakes

❌ **PID积分饱和** → 使用抗积分饱和
❌ **采样频率不足** → 提高采样率
❌ **滤波器延迟过大** → 降低滤波强度
❌ **电源死区时间不足** → 增加死区
❌ **FFT频谱泄漏** → 使用窗函数

## 资源链接 / Resource Links

- [完整文档索引](README.md)
- [控制算法目录](control/)
- [滤波算法目录](filter/)
- [电源控制目录](power/)
- [信号处理目录](signal/)
- [数学算法目录](math/)
- [优化算法目录](optimization/)

---

**提示**: 点击表格中的"详情"链接查看完整算法文档
