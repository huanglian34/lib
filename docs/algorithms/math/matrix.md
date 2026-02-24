# 矩阵运算 / Matrix Operations

## 概述 / Overview

矩阵运算是控制系统、状态估计和信号处理的基础。本文档实现了常用的矩阵运算，包括加法、乘法、转置、求逆等，针对嵌入式系统进行了优化。

Matrix operations are fundamental to control systems, state estimation, and signal processing. This document implements common matrix operations including addition, multiplication, transpose, and inversion, optimized for embedded systems.

## 数据结构 / Data Structure

```c
#include <stdint.h>
#include <string.h>
#include <math.h>

typedef struct {
    float* data;             // 数据存储（行优先）
    uint32_t rows;           // 行数
    uint32_t cols;           // 列数
} Matrix;
```

## 基本操作 / Basic Operations

### 创建和销毁 / Create and Destroy

```c
Matrix* matrix_create(uint32_t rows, uint32_t cols) {
    Matrix* mat = (Matrix*)malloc(sizeof(Matrix));
    if (!mat) return NULL;
    
    mat->rows = rows;
    mat->cols = cols;
    mat->data = (float*)calloc(rows * cols, sizeof(float));
    
    if (!mat->data) {
        free(mat);
        return NULL;
    }
    
    return mat;
}

void matrix_free(Matrix* mat) {
    if (mat) {
        if (mat->data) free(mat->data);
        free(mat);
    }
}

// 创建单位矩阵
Matrix* matrix_identity(uint32_t size) {
    Matrix* mat = matrix_create(size, size);
    if (!mat) return NULL;
    
    for (uint32_t i = 0; i < size; i++) {
        mat->data[i * size + i] = 1.0f;
    }
    
    return mat;
}
```

### 访问元素 / Element Access

```c
// 获取元素
float matrix_get(Matrix* mat, uint32_t row, uint32_t col) {
    return mat->data[row * mat->cols + col];
}

// 设置元素
void matrix_set(Matrix* mat, uint32_t row, uint32_t col, float value) {
    mat->data[row * mat->cols + col] = value;
}

// 填充矩阵
void matrix_fill(Matrix* mat, float value) {
    for (uint32_t i = 0; i < mat->rows * mat->cols; i++) {
        mat->data[i] = value;
    }
}

// 复制矩阵
Matrix* matrix_copy(Matrix* src) {
    Matrix* dst = matrix_create(src->rows, src->cols);
    if (!dst) return NULL;
    
    memcpy(dst->data, src->data, src->rows * src->cols * sizeof(float));
    return dst;
}
```

## 矩阵运算 / Matrix Operations

### 加法和减法 / Addition and Subtraction

```c
// C = A + B
int matrix_add(Matrix* A, Matrix* B, Matrix* C) {
    if (A->rows != B->rows || A->cols != B->cols ||
        A->rows != C->rows || A->cols != C->cols) {
        return -1;  // 维度不匹配
    }
    
    uint32_t size = A->rows * A->cols;
    for (uint32_t i = 0; i < size; i++) {
        C->data[i] = A->data[i] + B->data[i];
    }
    
    return 0;
}

// C = A - B
int matrix_sub(Matrix* A, Matrix* B, Matrix* C) {
    if (A->rows != B->rows || A->cols != B->cols ||
        A->rows != C->rows || A->cols != C->cols) {
        return -1;
    }
    
    uint32_t size = A->rows * A->cols;
    for (uint32_t i = 0; i < size; i++) {
        C->data[i] = A->data[i] - B->data[i];
    }
    
    return 0;
}
```

### 标量乘法 / Scalar Multiplication

```c
// B = k * A
void matrix_scale(Matrix* A, float k, Matrix* B) {
    uint32_t size = A->rows * A->cols;
    for (uint32_t i = 0; i < size; i++) {
        B->data[i] = k * A->data[i];
    }
}
```

### 矩阵乘法 / Matrix Multiplication

```c
// C = A * B
int matrix_multiply(Matrix* A, Matrix* B, Matrix* C) {
    if (A->cols != B->rows || C->rows != A->rows || C->cols != B->cols) {
        return -1;  // 维度不匹配
    }
    
    // 初始化C为0
    matrix_fill(C, 0.0f);
    
    // 标准矩阵乘法
    for (uint32_t i = 0; i < A->rows; i++) {
        for (uint32_t j = 0; j < B->cols; j++) {
            float sum = 0.0f;
            for (uint32_t k = 0; k < A->cols; k++) {
                sum += matrix_get(A, i, k) * matrix_get(B, k, j);
            }
            matrix_set(C, i, j, sum);
        }
    }
    
    return 0;
}

// 优化的矩阵乘法（缓存友好）
int matrix_multiply_optimized(Matrix* A, Matrix* B, Matrix* C) {
    if (A->cols != B->rows || C->rows != A->rows || C->cols != B->cols) {
        return -1;
    }
    
    matrix_fill(C, 0.0f);
    
    // 分块矩阵乘法
    const uint32_t BLOCK_SIZE = 32;
    
    for (uint32_t i0 = 0; i0 < A->rows; i0 += BLOCK_SIZE) {
        for (uint32_t j0 = 0; j0 < B->cols; j0 += BLOCK_SIZE) {
            for (uint32_t k0 = 0; k0 < A->cols; k0 += BLOCK_SIZE) {
                // 块内计算
                uint32_t i_max = (i0 + BLOCK_SIZE < A->rows) ? 
                                 i0 + BLOCK_SIZE : A->rows;
                uint32_t j_max = (j0 + BLOCK_SIZE < B->cols) ? 
                                 j0 + BLOCK_SIZE : B->cols;
                uint32_t k_max = (k0 + BLOCK_SIZE < A->cols) ? 
                                 k0 + BLOCK_SIZE : A->cols;
                
                for (uint32_t i = i0; i < i_max; i++) {
                    for (uint32_t j = j0; j < j_max; j++) {
                        float sum = matrix_get(C, i, j);
                        for (uint32_t k = k0; k < k_max; k++) {
                            sum += matrix_get(A, i, k) * matrix_get(B, k, j);
                        }
                        matrix_set(C, i, j, sum);
                    }
                }
            }
        }
    }
    
    return 0;
}
```

### 转置 / Transpose

```c
// B = A^T
Matrix* matrix_transpose(Matrix* A) {
    Matrix* B = matrix_create(A->cols, A->rows);
    if (!B) return NULL;
    
    for (uint32_t i = 0; i < A->rows; i++) {
        for (uint32_t j = 0; j < A->cols; j++) {
            matrix_set(B, j, i, matrix_get(A, i, j));
        }
    }
    
    return B;
}
```

### 求逆 / Matrix Inversion

```c
// 使用高斯-约旦消元法求逆
Matrix* matrix_inverse(Matrix* A) {
    if (A->rows != A->cols) return NULL;  // 必须是方阵
    
    uint32_t n = A->rows;
    
    // 创建增广矩阵 [A | I]
    Matrix* aug = matrix_create(n, 2 * n);
    if (!aug) return NULL;
    
    // 复制A到增广矩阵左半部分
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j < n; j++) {
            matrix_set(aug, i, j, matrix_get(A, i, j));
        }
        // 右半部分设为单位矩阵
        matrix_set(aug, i, n + i, 1.0f);
    }
    
    // 高斯-约旦消元
    for (uint32_t i = 0; i < n; i++) {
        // 寻找主元
        float pivot = matrix_get(aug, i, i);
        if (fabsf(pivot) < 1e-10f) {
            matrix_free(aug);
            return NULL;  // 矩阵奇异
        }
        
        // 归一化当前行
        for (uint32_t j = 0; j < 2 * n; j++) {
            float val = matrix_get(aug, i, j) / pivot;
            matrix_set(aug, i, j, val);
        }
        
        // 消元
        for (uint32_t k = 0; k < n; k++) {
            if (k != i) {
                float factor = matrix_get(aug, k, i);
                for (uint32_t j = 0; j < 2 * n; j++) {
                    float val = matrix_get(aug, k, j) - 
                               factor * matrix_get(aug, i, j);
                    matrix_set(aug, k, j, val);
                }
            }
        }
    }
    
    // 提取逆矩阵（右半部分）
    Matrix* inv = matrix_create(n, n);
    if (!inv) {
        matrix_free(aug);
        return NULL;
    }
    
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j < n; j++) {
            matrix_set(inv, i, j, matrix_get(aug, i, n + j));
        }
    }
    
    matrix_free(aug);
    return inv;
}
```

### 行列式 / Determinant

```c
// 计算行列式（递归方法）
float matrix_determinant(Matrix* A) {
    if (A->rows != A->cols) return 0.0f;
    
    uint32_t n = A->rows;
    
    if (n == 1) {
        return matrix_get(A, 0, 0);
    }
    
    if (n == 2) {
        return matrix_get(A, 0, 0) * matrix_get(A, 1, 1) -
               matrix_get(A, 0, 1) * matrix_get(A, 1, 0);
    }
    
    float det = 0.0f;
    
    for (uint32_t j = 0; j < n; j++) {
        // 创建子矩阵
        Matrix* sub = matrix_create(n - 1, n - 1);
        
        for (uint32_t i = 1; i < n; i++) {
            uint32_t col_idx = 0;
            for (uint32_t k = 0; k < n; k++) {
                if (k != j) {
                    matrix_set(sub, i - 1, col_idx, matrix_get(A, i, k));
                    col_idx++;
                }
            }
        }
        
        float sign = (j % 2 == 0) ? 1.0f : -1.0f;
        det += sign * matrix_get(A, 0, j) * matrix_determinant(sub);
        
        matrix_free(sub);
    }
    
    return det;
}
```

### 迹 / Trace

```c
float matrix_trace(Matrix* A) {
    if (A->rows != A->cols) return 0.0f;
    
    float trace = 0.0f;
    for (uint32_t i = 0; i < A->rows; i++) {
        trace += matrix_get(A, i, i);
    }
    
    return trace;
}
```

## 使用示例 / Usage Example

### 基本矩阵运算 / Basic Matrix Operations

```c
#include "cal_matrix.h"

int main(void) {
    // 创建矩阵
    Matrix* A = matrix_create(3, 3);
    Matrix* B = matrix_create(3, 3);
    Matrix* C = matrix_create(3, 3);
    
    // 初始化A
    float a_data[] = {1, 2, 3,
                      4, 5, 6,
                      7, 8, 9};
    memcpy(A->data, a_data, 9 * sizeof(float));
    
    // 初始化B
    float b_data[] = {9, 8, 7,
                      6, 5, 4,
                      3, 2, 1};
    memcpy(B->data, b_data, 9 * sizeof(float));
    
    // 矩阵加法
    matrix_add(A, B, C);
    printf("A + B:\n");
    matrix_print(C);
    
    // 矩阵乘法
    matrix_multiply(A, B, C);
    printf("A * B:\n");
    matrix_print(C);
    
    // 转置
    Matrix* AT = matrix_transpose(A);
    printf("A^T:\n");
    matrix_print(AT);
    
    // 清理
    matrix_free(A);
    matrix_free(B);
    matrix_free(C);
    matrix_free(AT);
    
    return 0;
}
```

### 求逆示例 / Matrix Inversion Example

```c
#include "cal_matrix.h"

int main(void) {
    // 创建可逆矩阵
    Matrix* A = matrix_create(3, 3);
    float data[] = {4, 7, 2,
                    3, 6, 1,
                    2, 5, 3};
    memcpy(A->data, data, 9 * sizeof(float));
    
    printf("Original matrix A:\n");
    matrix_print(A);
    
    // 计算行列式
    float det = matrix_determinant(A);
    printf("det(A) = %.4f\n", det);
    
    if (fabsf(det) > 1e-10f) {
        // 求逆
        Matrix* A_inv = matrix_inverse(A);
        printf("A^(-1):\n");
        matrix_print(A_inv);
        
        // 验证：A * A^(-1) = I
        Matrix* I = matrix_create(3, 3);
        matrix_multiply(A, A_inv, I);
        printf("A * A^(-1):\n");
        matrix_print(I);
        
        matrix_free(A_inv);
        matrix_free(I);
    } else {
        printf("Matrix is singular!\n");
    }
    
    matrix_free(A);
    return 0;
}
```

### 卡尔曼滤波应用 / Kalman Filter Application

```c
#include "cal_matrix.h"

typedef struct {
    Matrix* x;      // 状态向量
    Matrix* P;      // 协方差矩阵
    Matrix* F;      // 状态转移矩阵
    Matrix* H;      // 观测矩阵
    Matrix* Q;      // 过程噪声
    Matrix* R;      // 测量噪声
} KalmanFilter;

void kalman_predict(KalmanFilter* kf) {
    // x = F * x
    Matrix* x_pred = matrix_create(kf->x->rows, 1);
    matrix_multiply(kf->F, kf->x, x_pred);
    matrix_free(kf->x);
    kf->x = x_pred;
    
    // P = F * P * F^T + Q
    Matrix* FP = matrix_create(kf->F->rows, kf->P->cols);
    matrix_multiply(kf->F, kf->P, FP);
    
    Matrix* FT = matrix_transpose(kf->F);
    Matrix* FPFT = matrix_create(FP->rows, FT->cols);
    matrix_multiply(FP, FT, FPFT);
    
    matrix_add(FPFT, kf->Q, kf->P);
    
    matrix_free(FP);
    matrix_free(FT);
    matrix_free(FPFT);
}
```

## 性能指标 / Performance Metrics

- **矩阵乘法**：O(n³)
- **求逆**：O(n³)
- **转置**：O(n²)
- **行列式**：O(n!)（递归），O(n³)（LU分解）

## 注意事项 / Notes

1. **内存管理**：及时释放不再使用的矩阵
2. **数值稳定性**：注意浮点运算的精度问题
3. **维度检查**：运算前检查矩阵维度是否匹配
4. **性能优化**：大矩阵考虑使用BLAS库

## 参考文献 / References

1. Golub, G. H., & Van Loan, C. F. (2013). *Matrix Computations*
2. Press, W. H., et al. (2007). *Numerical Recipes*

## 相关算法 / Related Algorithms

- [卡尔曼滤波](../estimation/kalman_filter.md)
- [最小二乘法](least_squares.md)
- [LU分解](lu_decomposition.md)
