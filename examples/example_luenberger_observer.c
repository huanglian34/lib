/**
 * @file example_luenberger_observer.c
 * @brief 龙伯格观测器使用示例
 * 
 * 本示例演示如何使用龙伯格观测器进行状态估计
 * 
 * 系统模型：
 * 一个简单的二阶系统（例如：质量-弹簧-阻尼系统）
 * 
 * 状态方程（离散时间）：
 * x(k+1) = A*x(k) + B*u(k)
 * y(k) = C*x(k)
 * 
 * 其中：
 * x = [position; velocity]  (状态向量)
 * u = [force]               (输入)
 * y = [position]            (测量输出)
 */

#include "cal_luenberger_observer.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

// 系统参数
#define STATE_DIM   2    // 状态维度 (位置和速度)
#define OUTPUT_DIM  1    // 输出维度 (只测量位置)
#define INPUT_DIM   1    // 输入维度 (力)
#define SAMPLE_TIME 0.01 // 采样时间 10ms

/**
 * @brief 打印矩阵
 */
void print_matrix(const char* name, const cal_matrix_t* mat) {
    printf("%s (%dx%d):\n", name, mat->rows, mat->cols);
    for (uint32_t i = 0; i < mat->rows; i++) {
        printf("  ");
        for (uint32_t j = 0; j < mat->cols; j++) {
            printf("%8.4f ", mat->data[i * mat->cols + j]);
        }
        printf("\n");
    }
}

/**
 * @brief 主函数
 */
int main(void) {
    printf("=== 龙伯格观测器示例 ===\n\n");
    
    // 系统参数
    cal_real_t m = 1.0;    // 质量 (kg)
    cal_real_t k = 10.0;   // 弹簧刚度 (N/m)
    cal_real_t c = 2.0;    // 阻尼系数 (N·s/m)
    cal_real_t Ts = SAMPLE_TIME;
    
    // 连续时间系统矩阵
    // dx/dt = [0, 1; -k/m, -c/m] * x + [0; 1/m] * u
    // y = [1, 0] * x
    
    // 离散化（使用欧拉法简化）
    // x(k+1) = (I + Ts*Ac) * x(k) + Ts*Bc * u(k)
    
    // 分配系统矩阵
    cal_real_t A_data[STATE_DIM * STATE_DIM] = {
        1.0,              Ts,
        -k/m * Ts,        1.0 - c/m * Ts
    };
    
    cal_real_t B_data[STATE_DIM * INPUT_DIM] = {
        0.0,
        Ts / m
    };
    
    cal_real_t C_data[OUTPUT_DIM * STATE_DIM] = {
        1.0, 0.0
    };
    
    // 设计观测器增益（极点配置）
    // 期望观测器极点比系统极点快5倍
    // 这里使用简单的增益值
    cal_real_t L_data[STATE_DIM * OUTPUT_DIM] = {
        5.0,   // L1: 位置误差对位置估计的增益
        50.0   // L2: 位置误差对速度估计的增益
    };
    
    // 创建矩阵结构
    cal_matrix_t A = {STATE_DIM, STATE_DIM, A_data};
    cal_matrix_t B = {STATE_DIM, INPUT_DIM, B_data};
    cal_matrix_t C = {OUTPUT_DIM, STATE_DIM, C_data};
    cal_matrix_t L = {STATE_DIM, OUTPUT_DIM, L_data};
    
    // 配置观测器
    cal_luenberger_config_t config = {
        .state_dim = STATE_DIM,
        .output_dim = OUTPUT_DIM,
        .input_dim = INPUT_DIM,
        .sample_time = SAMPLE_TIME,
        .A = A,
        .B = B,
        .C = C,
        .L = L
    };
    
    // 初始化观测器
    cal_luenberger_t observer;
    cal_error_t err = cal_luenberger_init(&observer, &config);
    if (err != CAL_OK) {
        printf("错误: 观测器初始化失败 (错误码: %d)\n", err);
        return 1;
    }
    
    printf("观测器初始化成功\n\n");
    
    // 打印系统矩阵
    print_matrix("状态转移矩阵 A", &A);
    print_matrix("输入矩阵 B", &B);
    print_matrix("输出矩阵 C", &C);
    print_matrix("观测器增益 L", &L);
    printf("\n");
    
    // 仿真参数
    const int num_steps = 100;
    
    // 真实状态（用于仿真）
    cal_real_t x_true[STATE_DIM] = {1.0, 0.0};  // 初始位置1m，速度0
    
    // 设置观测器初始状态（与真实状态不同，测试收敛性）
    cal_real_t x0_data[STATE_DIM] = {0.0, 0.0};
    cal_matrix_t x0 = {STATE_DIM, 1, x0_data};
    cal_luenberger_set_initial_state(&observer, &x0);
    
    // 输入和输出向量
    cal_real_t u_data[INPUT_DIM];
    cal_real_t y_data[OUTPUT_DIM];
    cal_matrix_t u = {INPUT_DIM, 1, u_data};
    cal_matrix_t y = {OUTPUT_DIM, 1, y_data};
    
    // 估计状态向量
    cal_real_t x_est_data[STATE_DIM];
    cal_matrix_t x_est = {STATE_DIM, 1, x_est_data};
    
    printf("开始仿真 (%d 步)...\n", num_steps);
    printf("时间(s)  真实位置  真实速度  估计位置  估计速度  位置误差  速度误差\n");
    printf("-----------------------------------------------------------------------\n");
    
    // 仿真循环
    for (int k = 0; k < num_steps; k++) {
        cal_real_t t = k * Ts;
        
        // 输入力（正弦波）
        u_data[0] = 0.5 * sin(2.0 * CAL_PI * 0.5 * t);
        
        // 测量输出（位置 + 噪声）
        cal_real_t noise = 0.01 * ((cal_real_t)rand() / RAND_MAX - 0.5);
        y_data[0] = x_true[0] + noise;
        
        // 执行观测器
        err = cal_luenberger_execute(&observer, &u, &y);
        if (err != CAL_OK) {
            printf("错误: 观测器执行失败 (错误码: %d)\n", err);
            break;
        }
        
        // 获取估计状态
        cal_luenberger_get_state(&observer, &x_est);
        
        // 每10步打印一次
        if (k % 10 == 0) {
            printf("%6.2f  %9.4f  %9.4f  %9.4f  %9.4f  %9.4f  %9.4f\n",
                   t,
                   x_true[0], x_true[1],
                   x_est_data[0], x_est_data[1],
                   x_true[0] - x_est_data[0],
                   x_true[1] - x_est_data[1]);
        }
        
        // 更新真实状态（使用系统模型）
        cal_real_t x_new[STATE_DIM];
        x_new[0] = A_data[0] * x_true[0] + A_data[1] * x_true[1] + B_data[0] * u_data[0];
        x_new[1] = A_data[2] * x_true[0] + A_data[3] * x_true[1] + B_data[1] * u_data[0];
        x_true[0] = x_new[0];
        x_true[1] = x_new[1];
    }
    
    printf("\n仿真完成\n");
    
    // 清理资源
    cal_luenberger_free(&observer);
    
    printf("\n观测器资源已释放\n");
    
    return 0;
}
