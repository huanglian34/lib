# 一阶低通滤波器 (First-Order Low-Pass Filter)

## 概述 (Overview)

一阶低通滤波器是最简单的数字滤波器，能够有效抑制高频噪声，平滑信号。具有计算量小、易于实现的特点，广泛应用于嵌入式系统中的信号预处理。

## 数学原理 (Mathematical Principles)

### 连续时间形式

传递函数：
$$H(s) = \frac{1}{1 + \tau s} = \frac{\omega_c}{s + \omega_c}$$

其中：
- $\tau$ - 时间常数
- $\omega_c = 1/\tau$ - 截止频率（rad/s）

### 离散时间形式

差分方程：
$$y(k) = \alpha x(k) + (1-\alpha) y(k-1)$$

其中滤波系数：
$$\alpha = \frac{T_s}{T_s + \tau} = \frac{\omega_c T_s}{1 + \omega_c T_s}$$

- $T_s$ - 采样周期
- $0 < \alpha < 1$

### 频率响应

幅频特性：
$$|H(j\omega)| = \frac{1}{\sqrt{1 + (\omega/\omega_c)^2}}$$

在截止频率处，增益为 $-3dB$（约0.707）。

## 算法步骤 (Algorithm Steps)

1. 读取当前输入 $x(k)$
2. 计算滤波输出：$y(k) = \alpha x(k) + (1-\alpha) y(k-1)$
3. 保存当前输出：$y(k-1) = y(k)$
4. 返回滤波后的值

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 | 调节方法 |
|------|------|--------|----------|
| $\alpha$ | 滤波系数 | 0.01 ~ 0.5 | 越小滤波越强 |
| $\tau$ | 时间常数 | 0.01 ~ 1 s | 根据信号特性 |
| $f_c$ | 截止频率 | 1 ~ 100 Hz | $f_c = 1/(2\pi\tau)$ |
| $T_s$ | 采样周期 | 1 ~ 100 ms | 系统采样率 |

### 参数选择

**根据截止频率**：
$$\alpha = \frac{2\pi f_c T_s}{1 + 2\pi f_c T_s}$$

**根据时间常数**：
$$\alpha = \frac{T_s}{T_s + \tau}$$

## 使用场景 (Use Cases)

- 传感器信号滤波
- ADC采样噪声抑制
- 温度测量平滑
- 电压/电流信号滤波
- 速度/加速度信号处理
- 实时信号预处理

## 优缺点 (Pros and Cons)

**优点**：
- 计算量极小，仅需一次乘加
- 内存占用少，只需保存一个历史值
- 实现简单，易于理解
- 实时性好
- 无相位失真（线性相位）

**缺点**：
- 滤波效果有限（-20dB/decade）
- 对高频噪声抑制能力弱
- 存在相位延迟
- 不适合快速变化的信号
- 截止频率不够陡峭

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

typedef struct {
    float alpha;           // 滤波系数
    float prev_output;     // 上次输出
    bool initialized;      // 初始化标志
} FirstOrderLPF_t;

/**
 * @brief 初始化一阶低通滤波器（使用滤波系数）
 */
void FirstOrderLPF_Init(FirstOrderLPF_t *lpf, float alpha) {
    lpf->alpha = alpha;
    lpf->prev_output = 0.0f;
    lpf->initialized = false;
}

/**
 * @brief 初始化一阶低通滤波器（使用截止频率）
 */
void FirstOrderLPF_InitWithCutoff(FirstOrderLPF_t *lpf, float cutoff_freq, float sample_time) {
    // alpha = (2*pi*fc*Ts) / (1 + 2*pi*fc*Ts)
    float omega_c = 2.0f * M_PI * cutoff_freq;
    lpf->alpha = (omega_c * sample_time) / (1.0f + omega_c * sample_time);
    lpf->prev_output = 0.0f;
    lpf->initialized = false;
}

/**
 * @brief 初始化一阶低通滤波器（使用时间常数）
 */
void FirstOrderLPF_InitWithTimeConstant(FirstOrderLPF_t *lpf, float time_constant, float sample_time) {
    // alpha = Ts / (Ts + tau)
    lpf->alpha = sample_time / (sample_time + time_constant);
    lpf->prev_output = 0.0f;
    lpf->initialized = false;
}

/**
 * @brief 一阶低通滤波更新
 */
float FirstOrderLPF_Update(FirstOrderLPF_t *lpf, float input) {
    // 首次调用时，直接使用输入值初始化
    if (!lpf->initialized) {
        lpf->prev_output = input;
        lpf->initialized = true;
        return input;
    }
    
    // y(k) = alpha * x(k) + (1 - alpha) * y(k-1)
    float output = lpf->alpha * input + (1.0f - lpf->alpha) * lpf->prev_output;
    
    lpf->prev_output = output;
    
    return output;
}

/**
 * @brief 重置滤波器
 */
void FirstOrderLPF_Reset(FirstOrderLPF_t *lpf) {
    lpf->prev_output = 0.0f;
    lpf->initialized = false;
}

/**
 * @brief 重置滤波器到指定值
 */
void FirstOrderLPF_ResetTo(FirstOrderLPF_t *lpf, float value) {
    lpf->prev_output = value;
    lpf->initialized = true;
}

/**
 * @brief 获取当前输出值
 */
float FirstOrderLPF_GetOutput(FirstOrderLPF_t *lpf) {
    return lpf->prev_output;
}

/**
 * @brief 设置滤波系数
 */
void FirstOrderLPF_SetAlpha(FirstOrderLPF_t *lpf, float alpha) {
    if (alpha > 0.0f && alpha < 1.0f) {
        lpf->alpha = alpha;
    }
}

/**
 * @brief 使用示例 - 基本用法
 */
void example_basic(void) {
    FirstOrderLPF_t lpf;
    
    // 初始化：alpha = 0.1
    FirstOrderLPF_Init(&lpf, 0.1f);
    
    // 模拟带噪声的信号
    for (int i = 0; i < 1000; i++) {
        float noisy_signal = 50.0f + (rand() % 100 - 50) / 10.0f;  // 50 ± 5
        float filtered = FirstOrderLPF_Update(&lpf, noisy_signal);
        
        // printf("Input: %.2f, Filtered: %.2f\n", noisy_signal, filtered);
    }
}

/**
 * @brief 使用示例 - 使用截止频率初始化
 */
void example_cutoff_frequency(void) {
    FirstOrderLPF_t lpf;
    
    // 初始化：截止频率10Hz，采样周期10ms
    float cutoff_freq = 10.0f;  // Hz
    float sample_time = 0.01f;  // 10ms
    FirstOrderLPF_InitWithCutoff(&lpf, cutoff_freq, sample_time);
    
    printf("Alpha = %.4f\n", lpf.alpha);
    
    for (int i = 0; i < 1000; i++) {
        float input = 100.0f;  // 阶跃输入
        float output = FirstOrderLPF_Update(&lpf, input);
    }
}

/**
 * @brief 使用示例 - 传感器信号滤波
 */
void example_sensor_filtering(void) {
    FirstOrderLPF_t temp_filter;
    
    // 温度传感器滤波：时间常数0.5s，采样周期100ms
    FirstOrderLPF_InitWithTimeConstant(&temp_filter, 0.5f, 0.1f);
    
    while (1) {
        // 读取温度传感器
        float raw_temp = read_temperature_sensor();
        
        // 滤波
        float filtered_temp = FirstOrderLPF_Update(&temp_filter, raw_temp);
        
        // 使用滤波后的温度
        // use_temperature(filtered_temp);
        
        // 延时100ms
        // delay_ms(100);
    }
}

/**
 * @brief 使用示例 - 多通道滤波
 */
void example_multi_channel(void) {
    FirstOrderLPF_t filters[3];  // 3个通道
    
    // 初始化3个滤波器
    for (int i = 0; i < 3; i++) {
        FirstOrderLPF_Init(&filters[i], 0.2f);
    }
    
    while (1) {
        float inputs[3];
        float outputs[3];
        
        // 读取3个通道的数据
        // read_multi_channel(inputs);
        
        // 分别滤波
        for (int i = 0; i < 3; i++) {
            outputs[i] = FirstOrderLPF_Update(&filters[i], inputs[i]);
        }
        
        // 使用滤波后的数据
    }
}
```

## 性能分析 (Performance Analysis)

### 阶跃响应

对于单位阶跃输入，输出为：
$$y(t) = 1 - e^{-t/\tau}$$

- 达到63.2%需要时间 $\tau$
- 达到95%需要时间 $3\tau$
- 达到99%需要时间 $5\tau$

### 噪声抑制

对于高频噪声（$\omega \gg \omega_c$）：
$$\text{衰减} \approx 20\log_{10}(\omega_c/\omega) \text{ dB}$$

### 相位延迟

相位滞后：
$$\phi(\omega) = -\arctan(\omega/\omega_c)$$

在截止频率处，相位滞后约45°。

## 参数调节指南 (Tuning Guide)

### 根据应用选择

1. **快速响应**（$\alpha = 0.3 \sim 0.5$）：
   - 信号变化快
   - 噪声较小
   - 实时性要求高

2. **强滤波**（$\alpha = 0.05 \sim 0.1$）：
   - 噪声大
   - 信号变化慢
   - 平滑性要求高

3. **平衡**（$\alpha = 0.1 \sim 0.3$）：
   - 一般应用
   - 折中选择

### 经验公式

采样频率 $f_s$，信号频率 $f_{signal}$，噪声频率 $f_{noise}$：

$$f_c = \sqrt{f_{signal} \times f_{noise}}$$

## 参考文献 (References)

1. Oppenheim, A. V., & Schafer, R. W. (2010). Discrete-Time Signal Processing (3rd ed.). Pearson.
2. Smith, S. W. (1997). The Scientist and Engineer's Guide to Digital Signal Processing. California Technical Publishing.
3. Lyons, R. G. (2011). Understanding Digital Signal Processing (3rd ed.). Prentice Hall.
4. Proakis, J. G., & Manolakis, D. G. (2007). Digital Signal Processing (4th ed.). Pearson.
