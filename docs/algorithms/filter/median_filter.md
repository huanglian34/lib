# 中值滤波器 (Median Filter)

## 概述 (Overview)

中值滤波器是一种非线性滤波器，通过取窗口内数据的中值来抑制噪声。对脉冲噪声（椒盐噪声）特别有效，同时能较好地保持边缘信息。

## 数学原理 (Mathematical Principles)

### 基本定义

$$y(k) = \text{median}\{x(k-N/2), \ldots, x(k), \ldots, x(k+N/2)\}$$

对于窗口大小N，中值是排序后的中间值：
- N为奇数：取中间位置的值
- N为偶数：取中间两个值的平均

## 算法步骤 (Algorithm Steps)

1. 读取窗口内的N个数据
2. 对数据进行排序
3. 取排序后的中间值
4. 输出中值作为滤波结果

## 参数说明 (Parameters)

| 参数 | 说明 | 典型值 |
|------|------|--------|
| $N$ | 窗口大小 | 3, 5, 7（奇数） |
| 排序算法 | 快速排序/冒泡排序 | 根据N选择 |

## 使用场景 (Use Cases)

- 脉冲噪声抑制
- 图像处理
- 传感器异常值过滤
- 边缘保持滤波
- 工业测量

## 优缺点 (Pros and Cons)

**优点**：
- 对脉冲噪声效果极好
- 保持边缘信息
- 不产生新的值
- 鲁棒性强

**缺点**：
- 计算量较大（排序）
- 对高斯噪声效果一般
- 非线性，难以分析
- 延迟较大

## 代码示例 (Code Example)

```c
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define MAX_WINDOW_SIZE 15

typedef struct {
    float buffer[MAX_WINDOW_SIZE];
    float sorted[MAX_WINDOW_SIZE];
    uint8_t window_size;
    uint8_t index;
    bool filled;
} MedianFilter_t;

/**
 * @brief 冒泡排序（适用于小窗口）
 */
static void bubble_sort(float *arr, uint8_t n) {
    for (uint8_t i = 0; i < n - 1; i++) {
        for (uint8_t j = 0; j < n - i - 1; j++) {
            if (arr[j] > arr[j + 1]) {
                float temp = arr[j];
                arr[j] = arr[j + 1];
                arr[j + 1] = temp;
            }
        }
    }
}

/**
 * @brief 初始化中值滤波器
 */
void MedianFilter_Init(MedianFilter_t *mf, uint8_t window_size) {
    if (window_size > MAX_WINDOW_SIZE) {
        window_size = MAX_WINDOW_SIZE;
    }
    if (window_size % 2 == 0) {
        window_size++;  // 确保为奇数
    }
    
    mf->window_size = window_size;
    mf->index = 0;
    mf->filled = false;
    
    memset(mf->buffer, 0, sizeof(mf->buffer));
}

/**
 * @brief 中值滤波更新
 */
float MedianFilter_Update(MedianFilter_t *mf, float input) {
    // 存入新值
    mf->buffer[mf->index] = input;
    
    // 更新索引
    mf->index++;
    if (mf->index >= mf->window_size) {
        mf->index = 0;
        mf->filled = true;
    }
    
    // 确定有效数据长度
    uint8_t valid_len = mf->filled ? mf->window_size : mf->index;
    
    // 复制到排序数组
    memcpy(mf->sorted, mf->buffer, valid_len * sizeof(float));
    
    // 排序
    bubble_sort(mf->sorted, valid_len);
    
    // 返回中值
    return mf->sorted[valid_len / 2];
}

/**
 * @brief 重置滤波器
 */
void MedianFilter_Reset(MedianFilter_t *mf) {
    mf->index = 0;
    mf->filled = false;
    memset(mf->buffer, 0, sizeof(mf->buffer));
}

/**
 * @brief 使用示例
 */
void example_usage(void) {
    MedianFilter_t mf;
    
    // 初始化：窗口大小5
    MedianFilter_Init(&mf, 5);
    
    // 模拟带脉冲噪声的信号
    for (int i = 0; i < 1000; i++) {
        float signal = 50.0f;
        
        // 10%概率出现脉冲噪声
        if (rand() % 10 == 0) {
            signal += (rand() % 2 ? 100.0f : -100.0f);
        }
        
        float filtered = MedianFilter_Update(&mf, signal);
    }
}
```

## 参考文献 (References)

1. Huang, T. S., Yang, G. J., & Tang, G. Y. (1979). A fast two-dimensional median filtering algorithm. IEEE Transactions on Acoustics, Speech, and Signal Processing, 27(1), 13-18.
2. Nodes, T. A., & Gallagher, N. C. (1982). Median filters: Some modifications and their properties. IEEE Transactions on Acoustics, Speech, and Signal Processing, 30(5), 739-746.
