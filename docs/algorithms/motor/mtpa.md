# 最大转矩电流比控制 (Maximum Torque Per Ampere - MTPA)

## 概述 (Overview)

MTPA控制是一种优化策略，通过合理分配d轴和q轴电流，在给定电流幅值下产生最大转矩，从而提高电机效率。

## 数学原理 (Mathematical Principles)

### 转矩方程

$$
T_e = \frac{3}{2}p[\psi_f i_q + (L_d - L_q)i_d i_q]
$$

### MTPA条件

对于表贴式PMSM（$L_d = L_q$）：

$$
i_d^* = 0
$$

对于内置式PMSM（$L_d < L_q$）：

$$
i_d^* = \frac{\psi_f - \sqrt{\psi_f^2 + 8(L_q - L_d)^2 i_q^2}}{4(L_q - L_d)}
$$

## 代码示例 (Code Example)

```c
typedef struct {
    float Ld;
    float Lq;
    float psi_f;
    uint8_t motor_type;  // 0: SPM, 1: IPM
} MTPA_t;

/**
 * @brief MTPA计算
 */
void MTPA_Calculate(MTPA_t *mtpa, float iq_ref, float *id_ref) {
    if (mtpa->motor_type == 0) {
        // 表贴式：id=0
        *id_ref = 0.0f;
    } else {
        // 内置式
        float Ldq = mtpa->Lq - mtpa->Ld;
        float psi_f2 = mtpa->psi_f * mtpa->psi_f;
        float iq2 = iq_ref * iq_ref;
        
        *id_ref = (mtpa->psi_f - sqrtf(psi_f2 + 8.0f * Ldq * Ldq * iq2)) / 
                  (4.0f * Ldq);
    }
}
```

## 参考文献 (References)

1. Jahns, T. M., Kliman, G. B., & Neumann, T. W. (1986). Interior permanent-magnet synchronous motors for adjustable-speed drives. IEEE Transactions on Industry Applications, IA-22(4), 738-747.

