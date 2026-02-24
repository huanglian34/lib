# 电感辨识 (Inductance Identification)

## 概述 (Overview)

电感辨识用于测量电机的d轴和q轴电感。准确的电感值对于高性能控制、弱磁控制和MTPA控制至关重要。

## 数学原理 (Mathematical Principles)

### 电压方程法

$$
L_d = \frac{u_d - R_s i_d}{\frac{di_d}{dt} - \omega_e i_q}
$$

$$
L_q = \frac{u_q - R_s i_q}{\frac{di_q}{dt} + \omega_e i_d}
$$

### 高频注入法

注入高频信号，测量阻抗：

$$
L = \frac{|Z|}{\omega_h}
$$

## 代码示例 (Code Example)

```c
typedef struct {
    float Ld_est;
    float Lq_est;
    float Rs;
} InductanceID_t;

/**
 * @brief 电感辨识
 */
void InductanceID_Update(InductanceID_t *lid, float id, float iq,
                         float ud, float uq, float we,
                         float did_dt, float diq_dt) {
    // d轴电感
    float denom_d = did_dt - we * iq;
    if (fabsf(denom_d) > 0.1f) {
        lid->Ld_est = (ud - lid->Rs * id) / denom_d;
    }
    
    // q轴电感
    float denom_q = diq_dt + we * id;
    if (fabsf(denom_q) > 0.1f) {
        lid->Lq_est = (uq - lid->Rs * iq) / denom_q;
    }
}
```

## 参考文献 (References)

1. Liu, K., & Zhu, Z. Q. (2014). Online estimation of the rotor flux linkage and voltage-source inverter nonlinearity in permanent magnet synchronous machine drives. IEEE Transactions on Power Electronics, 29(1), 418-427.

