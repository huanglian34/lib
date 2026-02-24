# 弱磁控制 (Field Weakening Control)

## 概述 (Overview)

弱磁控制通过注入负d轴电流来削弱气隙磁场，使电机能够在基速以上运行。弱磁控制可以扩展电机的调速范围，提高高速性能。

## 数学原理 (Mathematical Principles)

### 电压约束

$$
\sqrt{u_d^2 + u_q^2} \leq U_{max}
$$

其中 $U_{max} = \frac{V_{dc}}{\sqrt{3}}$

### 弱磁电流

$$
i_d = -\frac{\omega_e \psi_f - u_q}{\omega_e L_d}
$$

### 最大转矩电流比（MTPA）到弱磁的切换

基速：

$$
\omega_{base} = \frac{U_{max}}{\psi_f}
$$

## 代码示例 (Code Example)

```c
typedef struct {
    float Ld;
    float Lq;
    float psi_f;
    float Vdc;
    float Imax;
} FieldWeakening_t;

/**
 * @brief 弱磁控制
 */
void FieldWeakening_Calculate(FieldWeakening_t *fw, float omega_e, float iq_ref,
                              float *id_ref) {
    float Umax = fw->Vdc / sqrtf(3.0f);
    float omega_base = Umax / fw->psi_f;
    
    if (omega_e <= omega_base) {
        // 基速以下，id=0（MTPA）
        *id_ref = 0.0f;
    } else {
        // 弱磁区
        float uq = omega_e * fw->Lq * iq_ref;
        *id_ref = -(omega_e * fw->psi_f - sqrtf(Umax * Umax - uq * uq)) / 
                   (omega_e * fw->Ld);
        
        // 电流限幅
        float i_mag = sqrtf((*id_ref) * (*id_ref) + iq_ref * iq_ref);
        if (i_mag > fw->Imax) {
            float scale = fw->Imax / i_mag;
            *id_ref *= scale;
        }
    }
}
```

## 参考文献 (References)

1. Morimoto, S., Sanada, M., & Takeda, Y. (1994). Wide-speed operation of interior permanent magnet synchronous motors with high-performance current regulator. IEEE Transactions on Industry Applications, 30(4), 920-926.

