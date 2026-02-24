# 电阻辨识 (Resistance Identification)

## 概述 (Overview)

电阻辨识用于在线或离线测量电机定子电阻。准确的电阻值对于电流控制、温度补偿和效率优化至关重要。

## 数学原理 (Mathematical Principles)

### 直流注入法

注入直流电流 $I_{dc}$，测量稳态电压 $V_{dc}$：

$$
R_s = \frac{V_{dc}}{I_{dc}}
$$

### 交流注入法

注入交流电压，测量电流响应：

$$
R_s = \frac{|V_{ac}|}{|I_{ac}|} \cos\phi
$$

## 代码示例 (Code Example)

```c
typedef struct {
    float I_test;       // 测试电流
    float V_measured;   // 测量电压
    float Rs_est;       // 估计电阻
} ResistanceID_t;

/**
 * @brief 电阻辨识（直流法）
 */
float ResistanceID_DC(float I_test, float V_measured) {
    if (fabsf(I_test) < 0.1f) return 0.0f;
    return V_measured / I_test;
}

/**
 * @brief 在线电阻辨识
 */
void ResistanceID_Online(ResistanceID_t *rid, float id, float iq, 
                         float ud, float uq, float we) {
    // 使用d轴进行辨识（忽略反电动势）
    if (fabsf(id) > 0.5f) {
        rid->Rs_est = ud / id;
    }
}
```

## 参考文献 (References)

1. Underwood, S. J., & Husain, I. (2010). Online parameter estimation and adaptive control of permanent-magnet synchronous machines. IEEE Transactions on Industrial Electronics, 57(7), 2435-2443.

