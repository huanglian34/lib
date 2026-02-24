# 设计文档 - 控制算法仓库

## 概述

控制算法仓库是一个模块化的C语言算法库，旨在为嵌入式控制系统提供高性能、可复用的算法实现。该仓库涵盖电源控制、电机控制（FOC）、数字滤波、状态估计、数学运算等多个领域，共计150+种算法。

### 设计目标

1. **模块化**：每个算法独立封装，可单独调用
2. **高性能**：关键算法提供汇编优化版本
3. **可移植性**：支持多种处理器架构和编译器
4. **易用性**：统一的API接口和清晰的文档
5. **可测试性**：完善的测试框架和基准测试工具

### 技术栈

- **编程语言**：C语言（C99标准）
- **汇编优化**：ARM汇编、DSP汇编、RISC-V汇编
- **构建系统**：CMake
- **测试框架**：Unity（C单元测试框架）
- **文档工具**：Doxygen

## 架构设计

### 整体架构

算法仓库采用分层模块化架构：

```
control-algorithms-library/
├── include/              # 公共头文件
│   ├── cal_types.h      # 数据类型定义
│   ├── cal_math.h       # 数学函数接口
│   ├── cal_error.h      # 错误码定义
│   └── cal_config.h     # 配置选项
├── src/                 # 算法实现
│   ├── control/         # 控制算法
│   ├── motor/           # 电机控制算法
│   ├── power/           # 电源控制算法
│   ├── filter/          # 滤波算法
│   ├── observer/        # 观测器算法
│   ├── math/            # 数学运算库
│   └── signal/          # 信号处理算法
├── asm/                 # 汇编优化实现
│   ├── arm_cortex_m/    # ARM Cortex-M优化
│   ├── arm_cortex_a/    # ARM Cortex-A优化
│   ├── dsp/             # DSP优化
│   └── riscv/           # RISC-V优化
├── tests/               # 单元测试
├── benchmarks/          # 性能基准测试
├── examples/            # 使用示例
└── docs/                # 文档


### 模块划分

#### 1. 控制算法模块 (control/)

包含各类控制算法实现：

- **pid/**：PID控制器族
  - `pid_position.c/h`：位置式PID
  - `pid_incremental.c/h`：增量式PID
  - `pid_integral_separation.c/h`：积分分离PID
  - `pid_anti_windup.c/h`：抗积分饱和PID
  - `pid_derivative_ahead.c/h`：微分先行PID
  - `pid_incomplete_derivative.c/h`：不完全微分PID

- **advanced/**：先进控制算法
  - `fuzzy_pid.c/h`：模糊PID
  - `adaptive_pid.c/h`：自适应PID
  - `smith_predictor.c/h`：Smith预估器
  - `imc.c/h`：内模控制
  - `feedforward.c/h`：前馈控制
  - `cascade.c/h`：串级控制

- **nonlinear/**：非线性控制算法
  - `sliding_mode.c/h`：滑模控制
  - `backstepping.c/h`：反步控制
  - `feedback_linearization.c/h`：反馈线性化

- **predictive/**：预测控制算法
  - `mpc.c/h`：模型预测控制
  - `gpc.c/h`：广义预测控制

- **state_space/**：状态空间控制
  - `pole_placement.c/h`：极点配置
  - `lqr.c/h`：线性二次调节器
  - `state_feedback.c/h`：状态反馈

- **intelligent/**：智能控制算法
  - `neural_pid.c/h`：神经网络PID
  - `genetic_algorithm.c/h`：遗传算法
  - `particle_swarm.c/h`：粒子群优化


#### 2. 电机控制模块 (motor/)

包含FOC和电机控制相关算法：

- **foc/**：FOC核心算法
  - `clarke.c/h`：Clarke变换
  - `park.c/h`：Park变换
  - `current_loop.c/h`：电流环控制
  - `speed_loop.c/h`：速度环控制
  - `position_loop.c/h`：位置环控制

- **modulation/**：PWM调制算法
  - `svpwm.c/h`：空间矢量PWM
  - `spwm.c/h`：正弦PWM
  - `dpwm.c/h`：不连续PWM
  - `thipwm.c/h`：三次谐波注入PWM
  - `deadtime_compensation.c/h`：死区补偿

- **weakening/**：弱磁控制
  - `voltage_limit_weakening.c/h`：电压限幅弱磁
  - `current_limit_weakening.c/h`：电流限幅弱磁
  - `mtpa.c/h`：最大转矩电流比
  - `mtpv.c/h`：最大转矩电压比

- **sensorless/**：无感控制
  - `if_startup.c/h`：I/F启动
  - `hfi.c/h`：高频注入法
  - `bemf_observer.c/h`：反电动势观测
  - `flux_observer.c/h`：磁链观测
  - `hybrid_sensorless.c/h`：混合无感控制

- **identification/**：参数辨识
  - `resistance_id.c/h`：电阻辨识
  - `inductance_id.c/h`：电感辨识
  - `flux_id.c/h`：磁链辨识
  - `inertia_id.c/h`：转动惯量辨识
  - `rls.c/h`：递推最小二乘法

- **torque_ripple/**：转矩脉动抑制
  - `harmonic_injection.c/h`：谐波电流注入
  - `repetitive_control.c/h`：重复控制
  - `resonant_controller.c/h`：谐振控制器


#### 3. 电源控制模块 (power/)

包含DC-DC变换器控制算法：

- `buck_voltage_mode.c/h`：Buck电压模式控制
- `buck_current_mode.c/h`：Buck电流模式控制
- `boost_voltage_mode.c/h`：Boost电压模式控制
- `boost_current_mode.c/h`：Boost电流模式控制
- `buck_boost.c/h`：Buck-Boost控制
- `cuk.c/h`：Cuk变换器控制
- `sepic.c/h`：SEPIC控制
- `full_bridge.c/h`：全桥控制
- `half_bridge.c/h`：半桥控制
- `llc_resonant.c/h`：LLC谐振控制
- `soft_start.c/h`：软启动算法
- `overcurrent_protection.c/h`：过流保护

#### 4. 滤波算法模块 (filter/)

包含各类数字滤波器：

- **lowpass/**：低通滤波器
  - `first_order_lpf.c/h`：一阶低通
  - `second_order_lpf.c/h`：二阶低通
  - `butterworth.c/h`：巴特沃斯滤波器
  - `chebyshev.c/h`：切比雪夫滤波器

- **average/**：平均滤波器
  - `moving_average.c/h`：移动平均
  - `weighted_average.c/h`：加权移动平均
  - `median_filter.c/h`：中值滤波

- **advanced/**：高级滤波器
  - `kalman.c/h`：卡尔曼滤波器
  - `complementary.c/h`：互补滤波器
  - `iir.c/h`：IIR滤波器通用实现
  - `fir.c/h`：FIR滤波器通用实现

- **utility/**：辅助滤波
  - `limiter.c/h`：限幅滤波器
  - `sliding_window.c/h`：滑动窗口滤波器


#### 5. 观测器模块 (observer/)

包含状态观测和估计算法：

- `sliding_mode_observer.c/h`：滑模观测器
- `extended_kalman_filter.c/h`：扩展卡尔曼滤波器
- `unscented_kalman_filter.c/h`：无迹卡尔曼滤波器
- `luenberger_observer.c/h`：龙伯格观测器
- `full_order_observer.c/h`：全阶观测器
- `reduced_order_observer.c/h`：降阶观测器
- `mras_observer.c/h`：MRAS观测器
- `pll_observer.c/h`：锁相环观测器

#### 6. 数学运算模块 (math/)

包含优化的数学函数库：

- **basic/**：基本数学函数
  - `trigonometric.c/h`：三角函数（sin, cos, tan, asin, acos, atan, atan2）
  - `sqrt.c/h`：平方根和倒数平方根
  - `exponential.c/h`：指数和对数函数
  - `cordic.c/h`：CORDIC算法
  - `lookup_table.c/h`：查表法实现

- **fixed_point/**：定点数运算
  - `fixed_point_types.h`：定点数类型定义
  - `fixed_point_ops.c/h`：定点数运算

- **utility/**：辅助函数
  - `saturation.c/h`：饱和运算
  - `limit.c/h`：限幅函数
  - `sign_abs.c/h`：符号和绝对值函数

- **matrix/**：矩阵运算
  - `matrix_add_sub.c/h`：矩阵加减
  - `matrix_multiply.c/h`：矩阵乘法
  - `matrix_transpose.c/h`：矩阵转置
  - `matrix_inverse.c/h`：矩阵求逆
  - `matrix_decomposition.c/h`：矩阵分解（LU, QR, Cholesky）
  - `eigenvalue.c/h`：特征值计算

- **optimization/**：优化算法
  - `gradient_descent.c/h`：梯度下降
  - `newton_method.c/h`：牛顿法
  - `bfgs.c/h`：拟牛顿法
  - `conjugate_gradient.c/h`：共轭梯度法
  - `simplex.c/h`：单纯形法
  - `golden_section.c/h`：黄金分割搜索


#### 7. 信号处理模块 (signal/)

包含信号分析和处理算法：

- **transform/**：变换算法
  - `fft.c/h`：快速傅里叶变换
  - `ifft.c/h`：逆快速傅里叶变换
  - `dft.c/h`：离散傅里叶变换
  - `hilbert.c/h`：希尔伯特变换
  - `wavelet.c/h`：小波变换

- **analysis/**：信号分析
  - `power_spectrum.c/h`：功率谱密度
  - `correlation.c/h`：自相关和互相关
  - `window_functions.c/h`：窗函数

- **interpolation/**：插值和拟合
  - `linear_interp.c/h`：线性插值
  - `bilinear_interp.c/h`：双线性插值
  - `cubic_spline.c/h`：三次样条插值
  - `lagrange_interp.c/h`：拉格朗日插值
  - `least_squares.c/h`：最小二乘拟合
  - `polynomial_fit.c/h`：多项式拟合

## 组件和接口

### 核心数据类型

所有算法使用统一的数据类型定义（`cal_types.h`）：

```c
// 浮点数类型配置
#ifdef CAL_USE_DOUBLE_PRECISION
    typedef double cal_real_t;
#else
    typedef float cal_real_t;
#endif

// 三相量结构
typedef struct {
    cal_real_t a;
    cal_real_t b;
    cal_real_t c;
} cal_abc_t;

// 两相静止坐标系（αβ）
typedef struct {
    cal_real_t alpha;
    cal_real_t beta;
} cal_alphabeta_t;

// 两相旋转坐标系（dq）
typedef struct {
    cal_real_t d;
    cal_real_t q;
} cal_dq_t;

// PID参数结构
typedef struct {
    cal_real_t kp;          // 比例系数
    cal_real_t ki;          // 积分系数
    cal_real_t kd;          // 微分系数
    cal_real_t integral;    // 积分累积值
    cal_real_t prev_error;  // 上次误差
    cal_real_t integral_max; // 积分限幅
    cal_real_t integral_min;
    cal_real_t output_max;   // 输出限幅
    cal_real_t output_min;
} cal_pid_t;

// 矩阵结构
typedef struct {
    cal_real_t* data;
    uint32_t rows;
    uint32_t cols;
} cal_matrix_t;

// 滤波器状态结构
typedef struct {
    cal_real_t* buffer;
    uint32_t size;
    uint32_t index;
    cal_real_t output;
} cal_filter_state_t;
```


### 错误码定义

统一的错误处理机制（`cal_error.h`）：

```c
typedef enum {
    CAL_OK = 0,                    // 成功
    CAL_ERROR_NULL_POINTER,        // 空指针错误
    CAL_ERROR_INVALID_PARAM,       // 无效参数
    CAL_ERROR_OUT_OF_RANGE,        // 参数超出范围
    CAL_ERROR_DIVISION_BY_ZERO,    // 除零错误
    CAL_ERROR_MATRIX_DIMENSION,    // 矩阵维度不匹配
    CAL_ERROR_SINGULAR_MATRIX,     // 奇异矩阵
    CAL_ERROR_NOT_CONVERGED,       // 未收敛
    CAL_ERROR_OVERFLOW,            // 溢出
    CAL_ERROR_UNDERFLOW,           // 下溢
    CAL_ERROR_NOT_IMPLEMENTED      // 未实现
} cal_error_t;
```

### 统一API接口规范

所有算法模块遵循统一的接口设计模式：

#### 1. 初始化接口

```c
cal_error_t <module>_init(<module>_t* instance, const <module>_config_t* config);
```

示例：
```c
cal_error_t pid_init(cal_pid_t* pid, const cal_pid_config_t* config);
cal_error_t clarke_init(void);  // 无状态算法可省略
```

#### 2. 执行接口

```c
cal_error_t <module>_execute(<module>_t* instance, const <input>_t* input, <output>_t* output);
```

示例：
```c
cal_error_t pid_execute(cal_pid_t* pid, cal_real_t setpoint, cal_real_t feedback, cal_real_t* output);
cal_error_t clarke_transform(const cal_abc_t* abc, cal_alphabeta_t* alphabeta);
```

#### 3. 重置接口

```c
cal_error_t <module>_reset(<module>_t* instance);
```

示例：
```c
cal_error_t pid_reset(cal_pid_t* pid);
```

#### 4. 参数设置接口

```c
cal_error_t <module>_set_param(<module>_t* instance, <param_type> value);
```

示例：
```c
cal_error_t pid_set_kp(cal_pid_t* pid, cal_real_t kp);
cal_error_t pid_set_limits(cal_pid_t* pid, cal_real_t min, cal_real_t max);
```


### 汇编优化接口

关键算法提供C和汇编两种实现，通过宏定义选择：

```c
// cal_config.h
#define CAL_USE_ASM_OPTIMIZATION  // 启用汇编优化

#ifdef CAL_USE_ASM_OPTIMIZATION
    #if defined(__ARM_ARCH_7M__) || defined(__ARM_ARCH_7EM__)
        #define CAL_ASM_CORTEX_M
    #elif defined(__ARM_ARCH_7A__)
        #define CAL_ASM_CORTEX_A
    #elif defined(__riscv)
        #define CAL_ASM_RISCV
    #endif
#endif

// clarke.h
#ifdef CAL_ASM_CORTEX_M
    cal_error_t clarke_transform_asm(const cal_abc_t* abc, cal_alphabeta_t* alphabeta);
    #define clarke_transform clarke_transform_asm
#else
    cal_error_t clarke_transform_c(const cal_abc_t* abc, cal_alphabeta_t* alphabeta);
    #define clarke_transform clarke_transform_c
#endif
```

### 配置系统

全局配置选项（`cal_config.h`）：

```c
// 浮点精度选择
// #define CAL_USE_DOUBLE_PRECISION  // 使用双精度，否则使用单精度

// 汇编优化
// #define CAL_USE_ASM_OPTIMIZATION  // 启用汇编优化

// 数学常数
#define CAL_PI          3.14159265358979323846
#define CAL_2PI         6.28318530717958647692
#define CAL_PI_2        1.57079632679489661923
#define CAL_SQRT3       1.73205080756887729352
#define CAL_SQRT3_2     0.86602540378443864676
#define CAL_1_SQRT3     0.57735026918962576450
#define CAL_2_SQRT3     1.15470053837925152901

// 查表法配置
#define CAL_SIN_TABLE_SIZE  1024  // 正弦查表大小

// 矩阵运算配置
#define CAL_MAX_MATRIX_SIZE  16   // 最大矩阵维度

// 滤波器配置
#define CAL_MAX_FILTER_ORDER  8   // 最大滤波器阶数
```

## 数据模型

### Clarke变换数据流

```
输入: cal_abc_t (Ia, Ib, Ic)
  ↓
Clarke变换算法
  ↓
输出: cal_alphabeta_t (Iα, Iβ)
```

数学公式：
```
Iα = Ia
Iβ = (Ia + 2*Ib) / √3
```

### Park变换数据流

```
输入: cal_alphabeta_t (Iα, Iβ) + 角度θ
  ↓
Park变换算法
  ↓
输出: cal_dq_t (Id, Iq)
```

数学公式：
```
Id = Iα * cos(θ) + Iβ * sin(θ)
Iq = -Iα * sin(θ) + Iβ * cos(θ)
```


### PID控制器数据流

```
输入: setpoint (设定值), feedback (反馈值)
  ↓
计算误差: error = setpoint - feedback
  ↓
比例项: P = kp * error
积分项: I = ki * Σerror (带限幅)
微分项: D = kd * (error - prev_error)
  ↓
输出: output = P + I + D (带限幅)
```

### SVPWM数据流

```
输入: cal_alphabeta_t (Vα, Vβ) + Vdc (直流母线电压)
  ↓
计算扇区: sector = f(Vα, Vβ)
  ↓
计算作用时间: T1, T2, T0
  ↓
计算占空比: Ta, Tb, Tc
  ↓
输出: cal_abc_t (占空比)
```

### 卡尔曼滤波器数据流

```
状态: x (状态向量), P (协方差矩阵)
输入: z (测量值), u (控制输入)
  ↓
预测步骤:
  x_pred = A*x + B*u
  P_pred = A*P*A' + Q
  ↓
更新步骤:
  K = P_pred*H' / (H*P_pred*H' + R)
  x = x_pred + K*(z - H*x_pred)
  P = (I - K*H)*P_pred
  ↓
输出: x (估计状态)
```

### 矩阵数据模型

矩阵采用行主序存储：

```c
// 3x3矩阵示例
// [a11 a12 a13]
// [a21 a22 a23]
// [a31 a32 a33]
//
// 存储为: data[] = {a11, a12, a13, a21, a22, a23, a31, a32, a33}
// 访问元素: data[i*cols + j]

typedef struct {
    cal_real_t* data;  // 指向数据数组
    uint32_t rows;     // 行数
    uint32_t cols;     // 列数
} cal_matrix_t;
```

### 滤波器状态模型

```c
// 移动平均滤波器状态
typedef struct {
    cal_real_t* buffer;  // 循环缓冲区
    uint32_t size;       // 窗口大小
    uint32_t index;      // 当前索引
    cal_real_t sum;      // 累加和
} cal_ma_filter_t;

// IIR滤波器状态
typedef struct {
    cal_real_t* a_coeff;  // 反馈系数
    cal_real_t* b_coeff;  // 前馈系数
    cal_real_t* x_buffer; // 输入历史
    cal_real_t* y_buffer; // 输出历史
    uint32_t order;       // 滤波器阶数
} cal_iir_filter_t;
```


## 正确性属性

*属性是一个特征或行为，应该在系统的所有有效执行中保持为真——本质上是关于系统应该做什么的形式化陈述。属性是人类可读规范和机器可验证正确性保证之间的桥梁。*

### 属性反思

在分析验收标准后，我识别出以下可测试属性。经过反思，我将相似的属性合并，消除冗余：

- Clarke和Park变换的往返属性可以独立测试，因为它们测试不同的变换
- FFT/IFFT往返属性与Clarke/Park往返属性类似，但应用于不同领域
- 矩阵求逆往返属性是独立的数学属性
- 各类滤波器的收敛属性可以合并为一个通用属性
- 数学函数精度和汇编优化等价性是两个独立的属性
- 错误处理属性应该是通用的，适用于所有算法

### 核心正确性属性

#### 属性 1：Clarke变换往返一致性

*对于任意*有效的三相电流值（Ia, Ib, Ic），执行Clarke变换得到（Iα, Iβ），再执行逆Clarke变换，应当得到与原始值等价的三相电流（在浮点精度误差范围内）。

**验证需求：2.5**

#### 属性 2：Park变换往返一致性

*对于任意*有效的两相静止坐标系值（Iα, Iβ）和角度θ，执行Park变换得到（Id, Iq），再使用相同角度执行逆Park变换，应当得到与原始值等价的（Iα, Iβ）（在浮点精度误差范围内）。

**验证需求：2.6**

#### 属性 3：SVPWM占空比范围约束

*对于任意*有效的电压矢量输入（Vα, Vβ）和直流母线电压Vdc，SVPWM算法生成的三相占空比（Ta, Tb, Tc）应当都在[0, 1]范围内。

**验证需求：3.4**

#### 属性 4：SVPWM扇区判断正确性

*对于任意*电压矢量（Vα, Vβ），计算得到的扇区编号应当与电压矢量的角度一致：扇区1对应[0°, 60°)，扇区2对应[60°, 120°)，扇区3对应[120°, 180°)，扇区4对应[180°, 240°)，扇区5对应[240°, 300°)，扇区6对应[300°, 360°)。

**验证需求：3.2**

#### 属性 5：PID控制器零误差稳定性

*对于任意*PID控制器配置和初始状态，当连续输入零误差时，经过足够的迭代后，控制器输出应当保持稳定（连续输出的变化小于阈值ε）。

**验证需求：1.9**


#### 属性 6：低通滤波器常数输入收敛性

*对于任意*低通滤波器配置和常数输入值C，连续输入该常数足够多次（如100次）后，滤波器输出应当收敛到该常数值（误差小于阈值ε）。

**验证需求：4.16**

#### 属性 7：矩阵求逆往返一致性

*对于任意*可逆矩阵A，计算其逆矩阵inv(A)，然后计算A * inv(A)，结果应当为单位矩阵（每个元素与单位矩阵对应元素的误差小于阈值ε）。

**验证需求：10.2.10**

#### 属性 8：FFT往返一致性

*对于任意*长度为2^n的实数或复数信号序列，执行FFT得到频域表示，再执行IFFT，应当得到与原始信号等价的序列（每个元素误差小于阈值ε）。

**验证需求：10.3.9**

#### 属性 9：插值算法数据点保持性

*对于任意*一组数据点{(x₁, y₁), (x₂, y₂), ..., (xₙ, yₙ)}和插值算法，在任意已知数据点xᵢ处进行插值，结果应当等于对应的yᵢ（误差小于阈值ε）。

**验证需求：10.4.8**

#### 属性 10：数学函数计算精度

*对于任意*有效输入值x和数学函数f（如sin, cos, sqrt等），我们的实现f_impl(x)与标准库函数f_std(x)的结果之间的相对误差应当小于可接受阈值（如0.1%）。

**验证需求：10.1.11**

#### 属性 11：汇编优化等价性

*对于任意*有汇编优化实现的算法和有效输入，汇编版本的计算结果应当与C语言版本的计算结果等价（误差小于浮点精度阈值ε）。

**验证需求：15.11**

#### 属性 12：错误处理完整性

*对于任意*算法函数，当输入无效参数（如空指针、超出范围的值、奇异矩阵等）时，函数应当返回相应的错误码（不是CAL_OK），而不是崩溃或产生未定义行为。

**验证需求：12.1**

#### 属性 13：弱磁控制电流调整

*对于任意*电机状态，当电压或速度超过弱磁阈值时，弱磁控制算法应当将d轴电流参考值调整为负值（Id_ref < 0），以实现弱磁控制。

**验证需求：9.2.5**

#### 属性 14：无感控制算法切换连续性

*对于任意*电机运行状态，当速度跨越切换阈值导致无感算法切换时，切换前后的位置估计值变化应当小于连续性阈值（如Δθ < 10°），保证平滑过渡。

**验证需求：9.3.7**

#### 属性 15：参数辨识精度

*对于任意*已知参数的电机模型，使用该模型生成仿真数据，运行参数辨识算法，辨识结果与真实参数的相对误差应当小于可接受阈值（如5%）。

**验证需求：9.4.8**


## 错误处理

### 错误处理策略

所有算法函数采用统一的错误处理机制：

1. **返回值检查**：所有可能失败的函数返回`cal_error_t`类型
2. **参数验证**：在函数入口处验证所有输入参数
3. **防御性编程**：检查除零、溢出、奇异矩阵等异常情况
4. **错误传播**：底层函数的错误码向上传播

### 参数验证规则

```c
cal_error_t algorithm_function(const input_t* input, output_t* output) {
    // 1. 空指针检查
    if (input == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // 2. 参数范围检查
    if (input->value < MIN_VALUE || input->value > MAX_VALUE) {
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    // 3. 特殊值检查
    if (input->divisor == 0.0) {
        return CAL_ERROR_DIVISION_BY_ZERO;
    }
    
    // 4. 执行算法
    // ...
    
    return CAL_OK;
}
```

### 数值稳定性处理

1. **除零保护**：在除法运算前检查除数是否接近零
2. **溢出检查**：对可能溢出的运算进行范围检查
3. **饱和运算**：使用饱和运算代替可能溢出的运算
4. **数值阈值**：使用合适的数值阈值判断浮点数相等

```c
// 除零保护示例
cal_real_t safe_divide(cal_real_t numerator, cal_real_t denominator) {
    const cal_real_t epsilon = 1e-10;
    if (fabs(denominator) < epsilon) {
        return (denominator >= 0) ? CAL_REAL_MAX : -CAL_REAL_MAX;
    }
    return numerator / denominator;
}

// 饱和运算示例
cal_real_t saturate(cal_real_t value, cal_real_t min, cal_real_t max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}
```

### 错误恢复机制

对于有状态的算法（如PID控制器、滤波器），提供重置功能：

```c
// 重置PID控制器状态
cal_error_t pid_reset(cal_pid_t* pid) {
    if (pid == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    pid->integral = 0.0;
    pid->prev_error = 0.0;
    
    return CAL_OK;
}
```


## 测试策略

### 双重测试方法

本项目采用单元测试和基于属性的测试相结合的方法：

#### 单元测试

单元测试用于验证：
- 具体的示例和已知输入输出对
- 边界条件（如零输入、最大值、最小值）
- 错误处理（无效输入应返回错误码）
- 特殊情况（如奇异矩阵、除零）

示例：
```c
// 测试Clarke变换的已知输入输出
void test_clarke_transform_known_values(void) {
    cal_abc_t abc = {1.0, -0.5, -0.5};
    cal_alphabeta_t alphabeta;
    
    cal_error_t result = clarke_transform(&abc, &alphabeta);
    
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, alphabeta.alpha);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, alphabeta.beta);
}

// 测试空指针错误处理
void test_clarke_transform_null_pointer(void) {
    cal_abc_t abc = {1.0, 0.0, 0.0};
    
    cal_error_t result = clarke_transform(&abc, NULL);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}
```

#### 基于属性的测试

基于属性的测试用于验证：
- 通用的数学属性（如往返一致性、不变量）
- 跨大量随机输入的正确性
- 算法的鲁棒性

配置：
- 使用C语言的属性测试库（如theft或自实现）
- 每个属性测试至少运行100次迭代
- 使用伪随机数生成器生成测试数据

示例：
```c
// 属性测试：Clarke变换往返一致性
// Feature: control-algorithms-library, Property 1: Clarke变换往返一致性
void property_clarke_roundtrip(void) {
    const int iterations = 100;
    const cal_real_t epsilon = 1e-5;
    
    for (int i = 0; i < iterations; i++) {
        // 生成随机三相电流
        cal_abc_t abc_original = {
            .a = random_float(-100.0, 100.0),
            .b = random_float(-100.0, 100.0),
            .c = random_float(-100.0, 100.0)
        };
        
        // 执行Clarke变换
        cal_alphabeta_t alphabeta;
        clarke_transform(&abc_original, &alphabeta);
        
        // 执行逆Clarke变换
        cal_abc_t abc_result;
        inverse_clarke_transform(&alphabeta, &abc_result);
        
        // 验证往返一致性
        TEST_ASSERT_FLOAT_WITHIN(epsilon, abc_original.a, abc_result.a);
        TEST_ASSERT_FLOAT_WITHIN(epsilon, abc_original.b, abc_result.b);
        TEST_ASSERT_FLOAT_WITHIN(epsilon, abc_original.c, abc_result.c);
    }
}
```

### 测试覆盖率目标

- 代码行覆盖率：>90%
- 分支覆盖率：>85%
- 函数覆盖率：100%

### 测试框架

- **单元测试框架**：Unity
- **属性测试**：自实现或使用theft库
- **性能测试**：自实现基准测试框架
- **覆盖率工具**：gcov/lcov

### 测试组织

```
tests/
├── unit/                    # 单元测试
│   ├── test_clarke.c
│   ├── test_park.c
│   ├── test_pid.c
│   └── ...
├── property/                # 属性测试
│   ├── property_transforms.c
│   ├── property_filters.c
│   └── ...
├── integration/             # 集成测试
│   ├── test_foc_chain.c
│   └── ...
└── test_utils.c/h          # 测试辅助函数
```

### 持续集成

- 每次提交自动运行所有测试
- 测试失败阻止合并
- 生成测试报告和覆盖率报告
- 性能回归检测

### 汇编优化验证

对于每个有汇编优化的算法：
1. 单元测试同时测试C版本和汇编版本
2. 属性测试验证两个版本的等价性（属性11）
3. 基准测试对比性能差异

```c
// 测试C版本和汇编版本的等价性
void test_clarke_c_vs_asm_equivalence(void) {
    const int iterations = 100;
    const cal_real_t epsilon = 1e-6;
    
    for (int i = 0; i < iterations; i++) {
        cal_abc_t abc = generate_random_abc();
        cal_alphabeta_t result_c, result_asm;
        
        clarke_transform_c(&abc, &result_c);
        clarke_transform_asm(&abc, &result_asm);
        
        TEST_ASSERT_FLOAT_WITHIN(epsilon, result_c.alpha, result_asm.alpha);
        TEST_ASSERT_FLOAT_WITHIN(epsilon, result_c.beta, result_asm.beta);
    }
}
```

### 性能基准测试

为关键算法提供性能基准测试：

```c
// 基准测试示例
void benchmark_clarke_transform(void) {
    const int iterations = 10000;
    cal_abc_t abc = {1.0, -0.5, -0.5};
    cal_alphabeta_t alphabeta;
    
    uint64_t start_time = get_cycle_count();
    
    for (int i = 0; i < iterations; i++) {
        clarke_transform(&abc, &alphabeta);
    }
    
    uint64_t end_time = get_cycle_count();
    uint64_t cycles_per_call = (end_time - start_time) / iterations;
    
    printf("Clarke transform: %llu cycles per call\n", cycles_per_call);
}
```

### 测试数据生成

提供测试数据生成工具：

```c
// 生成随机三相电流（满足Ia + Ib + Ic = 0）
cal_abc_t generate_balanced_abc(void) {
    cal_real_t ia = random_float(-100.0, 100.0);
    cal_real_t ib = random_float(-100.0, 100.0);
    cal_real_t ic = -(ia + ib);  // 保证三相平衡
    return (cal_abc_t){ia, ib, ic};
}

// 生成随机可逆矩阵
cal_matrix_t generate_invertible_matrix(uint32_t size) {
    cal_matrix_t mat = allocate_matrix(size, size);
    // 生成对角占优矩阵（保证可逆）
    for (uint32_t i = 0; i < size; i++) {
        cal_real_t row_sum = 0.0;
        for (uint32_t j = 0; j < size; j++) {
            if (i != j) {
                mat.data[i * size + j] = random_float(-1.0, 1.0);
                row_sum += fabs(mat.data[i * size + j]);
            }
        }
        mat.data[i * size + i] = row_sum + random_float(1.0, 10.0);
    }
    return mat;
}
```
