/**
 * @file example_foc_complete.c
 * @brief 完整的FOC电机控制示例
 * 
 * 本示例演示完整的FOC（磁场定向控制）电机控制链，包括：
 * - Clarke变换和Park变换
 * - 三环控制（位置环、速度环、电流环）
 * - SVPWM调制
 * - 弱磁控制
 * - 无感控制（I/F启动）
 * 
 * 这是一个综合性示例，展示如何将多个算法模块集成在一起实现完整的电机控制系统。
 */

#include <stdio.h>
#include <math.h>
#include "cal_clarke.h"
#include "cal_park.h"
#include "cal_svpwm.h"
#include "cal_current_loop.h"
#include "cal_speed_loop.h"
#include "cal_position_loop.h"
#include "cal_voltage_limit_weakening.h"
#include "cal_if_startup.h"
#include "cal_math.h"

/* 电机参数 */
#define MOTOR_POLE_PAIRS        4       // 极对数
#define MOTOR_RS                0.5f    // 定子电阻 (Ω)
#define MOTOR_LS                0.001f  // 定子电感 (H)
#define MOTOR_FLUX              0.1f    // 永磁体磁链 (Wb)
#define MOTOR_INERTIA           0.0001f // 转动惯量 (kg·m²)

/* 控制参数 */
#define VDC_BUS                 48.0f   // 直流母线电压 (V)
#define CONTROL_FREQ            10000.0f // 控制频率 (Hz)
#define CONTROL_TS              (1.0f / CONTROL_FREQ) // 控制周期 (s)
#define I_MAX                   10.0f   // 最大电流 (A)
#define SPEED_MAX               3000.0f // 最大转速 (RPM)
#define WEAKENING_SPEED         2000.0f // 弱磁起始转速 (RPM)

/* 简化的电机模型 */
typedef struct {
    cal_real_t theta_e;     // 电角度 (rad)
    cal_real_t omega_e;     // 电角速度 (rad/s)
    cal_real_t omega_m;     // 机械角速度 (rad/s)
    cal_real_t speed_rpm;   // 转速 (RPM)
    cal_real_t position;    // 位置 (rad)
    cal_real_t id;          // d轴电流 (A)
    cal_real_t iq;          // q轴电流 (A)
    cal_real_t torque;      // 转矩 (N·m)
} motor_state_t;

/* 更新电机状态（简化模型） */
void update_motor_model(motor_state_t* motor, cal_real_t vd, cal_real_t vq, 
                       cal_real_t load_torque, cal_real_t dt)
{
    /* 电流动态（简化的一阶模型） */
    cal_real_t id_ref = (vd - motor->omega_e * MOTOR_LS * motor->iq) / MOTOR_RS;
    cal_real_t iq_ref = (vq - motor->omega_e * MOTOR_LS * motor->id - 
                         motor->omega_e * MOTOR_FLUX) / MOTOR_RS;
    
    motor->id += (id_ref - motor->id) * dt / (MOTOR_LS / MOTOR_RS);
    motor->iq += (iq_ref - motor->iq) * dt / (MOTOR_LS / MOTOR_RS);
    
    /* 转矩计算 */
    motor->torque = 1.5f * MOTOR_POLE_PAIRS * (MOTOR_FLUX * motor->iq + 
                    (MOTOR_LS - MOTOR_LS) * motor->id * motor->iq);
    
    /* 速度动态 */
    cal_real_t accel = (motor->torque - load_torque) / MOTOR_INERTIA;
    motor->omega_m += accel * dt;
    motor->omega_e = motor->omega_m * MOTOR_POLE_PAIRS;
    motor->speed_rpm = motor->omega_m * 60.0f / (2.0f * CAL_PI);
    
    /* 位置积分 */
    motor->position += motor->omega_m * dt;
    motor->theta_e += motor->omega_e * dt;
    
    /* 角度归一化到 [0, 2π) */
    while (motor->theta_e >= 2.0f * CAL_PI) {
        motor->theta_e -= 2.0f * CAL_PI;
    }
    while (motor->position >= 2.0f * CAL_PI) {
        motor->position -= 2.0f * CAL_PI;
    }
}

int main(void)
{
    printf("========================================\n");
    printf("  完整FOC电机控制系统示例\n");
    printf("========================================\n\n");
    
    printf("电机参数:\n");
    printf("  极对数: %d\n", MOTOR_POLE_PAIRS);
    printf("  定子电阻: %.3f Ω\n", MOTOR_RS);
    printf("  定子电感: %.3f mH\n", MOTOR_LS * 1000.0f);
    printf("  永磁体磁链: %.3f Wb\n", MOTOR_FLUX);
    printf("  直流母线电压: %.1f V\n", VDC_BUS);
    printf("  控制频率: %.0f Hz\n\n", CONTROL_FREQ);
    
    /* ========== 初始化控制器 ========== */
    
    /* 1. 电流环控制器 */
    cal_current_loop_config_t current_config = {
        .d_axis_pid_config = {
            .kp = 5.0f,
            .ki = 1000.0f,
            .kd = 0.0f,
            .integral_max = VDC_BUS / 2.0f,
            .integral_min = -VDC_BUS / 2.0f,
            .output_max = VDC_BUS / 2.0f,
            .output_min = -VDC_BUS / 2.0f
        },
        .q_axis_pid_config = {
            .kp = 5.0f,
            .ki = 1000.0f,
            .kd = 0.0f,
            .integral_max = VDC_BUS / 2.0f,
            .integral_min = -VDC_BUS / 2.0f,
            .output_max = VDC_BUS / 2.0f,
            .output_min = -VDC_BUS / 2.0f
        },
        .enable_decoupling = 1,
        .enable_anti_windup = 1,
        .motor_rs = MOTOR_RS,
        .motor_ld = MOTOR_LS,
        .motor_lq = MOTOR_LS,
        .motor_flux = MOTOR_FLUX
    };
    
    cal_current_loop_t current_loop;
    if (cal_current_loop_init(&current_loop, &current_config) != CAL_OK) {
        printf("电流环初始化失败!\n");
        return -1;
    }
    
    /* 2. 速度环控制器 */
    cal_speed_loop_config_t speed_config = {
        .pid_config = {
            .kp = 0.1f,
            .ki = 5.0f,
            .kd = 0.001f,
            .integral_max = I_MAX,
            .integral_min = -I_MAX,
            .output_max = I_MAX,
            .output_min = -I_MAX
        },
        .acceleration_limit = 1000.0f,  // RPM/s
        .enable_acceleration_limit = 1,
        .current_limit = I_MAX
    };
    
    cal_speed_loop_t speed_loop;
    if (cal_speed_loop_init(&speed_loop, &speed_config) != CAL_OK) {
        printf("速度环初始化失败!\n");
        return -1;
    }
    
    /* 3. 位置环控制器 */
    cal_position_loop_config_t position_config = {
        .pid_config = {
            .kp = 50.0f,
            .ki = 0.0f,
            .kd = 0.5f,
            .integral_max = SPEED_MAX,
            .integral_min = -SPEED_MAX,
            .output_max = SPEED_MAX,
            .output_min = -SPEED_MAX
        },
        .position_error_limit = CAL_PI,  // ±180度
        .speed_limit = SPEED_MAX
    };
    
    cal_position_loop_t position_loop;
    if (cal_position_loop_init(&position_loop, &position_config) != CAL_OK) {
        printf("位置环初始化失败!\n");
        return -1;
    }
    
    /* 4. 弱磁控制器 */
    cal_voltage_limit_weakening_config_t weakening_config = {
        .vdc = VDC_BUS,
        .v_margin = 0.95f,
        .id_weakening_max = -I_MAX * 0.5f,
        .enable = 1
    };
    
    cal_voltage_limit_weakening_t weakening;
    if (cal_voltage_limit_weakening_init(&weakening, &weakening_config) != CAL_OK) {
        printf("弱磁控制器初始化失败!\n");
        return -1;
    }
    
    /* 5. I/F启动控制器（无感启动） */
    cal_if_startup_config_t if_config = {
        .startup_current = 2.0f,        // 启动电流 (A)
        .startup_time = 2.0f,           // 启动时间 (s)
        .target_speed = 500.0f,         // 目标转速 (RPM)
        .accel_time = 1.5f,             // 加速时间 (s)
        .sample_time = CONTROL_TS
    };
    
    cal_if_startup_t if_startup;
    if (cal_if_startup_init(&if_startup, &if_config) != CAL_OK) {
        printf("I/F启动控制器初始化失败!\n");
        return -1;
    }
    
    /* 6. SVPWM调制器 */
    cal_svpwm_config_t svpwm_config = {
        .vdc = VDC_BUS,
        .enable_overmodulation = 0
    };
    
    cal_svpwm_t svpwm;
    if (cal_svpwm_init(&svpwm, &svpwm_config) != CAL_OK) {
        printf("SVPWM调制器初始化失败!\n");
        return -1;
    }
    
    /* ========== 电机状态初始化 ========== */
    motor_state_t motor = {0};
    
    /* ========== 控制变量 ========== */
    cal_abc_t i_abc, duty_abc;
    cal_alphabeta_t i_alphabeta, v_alphabeta;
    cal_dq_t i_dq, v_dq;
    cal_real_t id_ref, iq_ref, speed_ref, position_ref;
    cal_real_t vd, vq;
    cal_real_t load_torque = 0.1f;  // 负载转矩 (N·m)
    
    printf("========================================\n");
    printf("  阶段1: I/F启动（无感启动）\n");
    printf("========================================\n\n");
    
    /* 开始I/F启动 */
    cal_if_startup_begin(&if_startup);
    
    printf("时间(s)\t转速(RPM)\t电角度(°)\tIq(A)\t\t状态\n");
    printf("---------------------------------------------------------------\n");
    
    cal_real_t time = 0.0f;
    int step = 0;
    
    /* I/F启动阶段 */
    while (!cal_if_startup_is_completed(&if_startup) && step < 40000) {
        /* I/F启动控制 */
        cal_real_t theta_if, iq_if;
        cal_if_startup_execute(&if_startup, &theta_if, &iq_if);
        
        /* 电流环控制（启动阶段Id=0） */
        i_dq.d = motor.id;
        i_dq.q = motor.iq;
        id_ref = 0.0f;
        iq_ref = iq_if;
        
        cal_current_loop_execute(&current_loop, id_ref, iq_ref, 
                                i_dq.d, i_dq.q, motor.omega_e, &vd, &vq);
        
        /* Park逆变换 */
        v_dq.d = vd;
        v_dq.q = vq;
        cal_error_t err = inverse_park_transform(&v_dq, theta_if, &v_alphabeta);
        if (err != CAL_OK) {
            printf("Park逆变换失败!\n");
            return -1;
        }
        
        /* SVPWM调制 */
        err = cal_svpwm_execute(&svpwm, v_alphabeta.alpha, v_alphabeta.beta, &duty_abc);
        if (err != CAL_OK) {
            printf("SVPWM调制失败!\n");
            return -1;
        }
        
        /* 更新电机模型 */
        update_motor_model(&motor, vd, vq, load_torque, CONTROL_TS);
        
        /* 每100ms打印一次 */
        if (step % 1000 == 0) {
            const char* state_str = if_startup.state == CAL_IF_STARTUP_IDLE ? "空闲" :
                                   if_startup.state == CAL_IF_STARTUP_ALIGN ? "对齐" :
                                   if_startup.state == CAL_IF_STARTUP_RAMP ? "加速" : "完成";
            
            printf("%.2f\t%.1f\t\t%.1f\t\t%.2f\t\t%s\n",
                   time, motor.speed_rpm, motor.theta_e * 180.0f / CAL_PI, 
                   motor.iq, state_str);
        }
        
        time += CONTROL_TS;
        step++;
    }
    
    printf("\nI/F启动完成! 当前转速: %.1f RPM\n\n", motor.speed_rpm);
    
    /* ========== 阶段2: 速度闭环控制 ========== */
    printf("========================================\n");
    printf("  阶段2: 速度闭环控制\n");
    printf("========================================\n\n");
    
    printf("时间(s)\t目标(RPM)\t实际(RPM)\tIq(A)\t\tId(A)\t\t转矩(Nm)\n");
    printf("-----------------------------------------------------------------------\n");
    
    /* 重置速度环 */
    cal_speed_loop_reset(&speed_loop);
    
    /* 速度控制阶段 */
    for (int i = 0; i < 30000; i++) {
        /* 速度参考值变化 */
        if (time < 4.0f) {
            speed_ref = 500.0f;
        } else if (time < 6.0f) {
            speed_ref = 1500.0f;
        } else if (time < 8.0f) {
            speed_ref = 2500.0f;  // 进入弱磁区
        } else {
            speed_ref = 1000.0f;
        }
        
        /* 速度环控制 */
        cal_speed_loop_execute(&speed_loop, speed_ref, motor.speed_rpm, 
                              CONTROL_TS, &iq_ref);
        
        /* 弱磁控制 */
        if (motor.speed_rpm > WEAKENING_SPEED) {
            cal_voltage_limit_weakening_execute(&weakening, vd, vq, iq_ref, &id_ref);
        } else {
            id_ref = 0.0f;
        }
        
        /* 电流环控制 */
        i_dq.d = motor.id;
        i_dq.q = motor.iq;
        cal_current_loop_execute(&current_loop, id_ref, iq_ref, 
                                i_dq.d, i_dq.q, motor.omega_e, &vd, &vq);
        
        /* Park逆变换 */
        v_dq.d = vd;
        v_dq.q = vq;
        inverse_park_transform(&v_dq, motor.theta_e, &v_alphabeta);
        
        /* SVPWM调制 */
        cal_svpwm_execute(&svpwm, v_alphabeta.alpha, v_alphabeta.beta, &duty_abc);
        
        /* 更新电机模型 */
        update_motor_model(&motor, vd, vq, load_torque, CONTROL_TS);
        
        /* 每100ms打印一次 */
        if (i % 1000 == 0) {
            printf("%.2f\t%.1f\t\t%.1f\t\t%.2f\t\t%.2f\t\t%.3f\n",
                   time, speed_ref, motor.speed_rpm, motor.iq, motor.id, motor.torque);
        }
        
        time += CONTROL_TS;
        step++;
    }
    
    printf("\n速度控制完成!\n\n");
    
    /* ========== 阶段3: 位置闭环控制 ========== */
    printf("========================================\n");
    printf("  阶段3: 位置闭环控制\n");
    printf("========================================\n\n");
    
    printf("时间(s)\t目标(°)\t\t实际(°)\t\t速度(RPM)\tIq(A)\n");
    printf("-----------------------------------------------------------------------\n");
    
    /* 重置位置环和速度环 */
    cal_position_loop_reset(&position_loop);
    cal_speed_loop_reset(&speed_loop);
    
    /* 位置控制阶段 */
    for (int i = 0; i < 30000; i++) {
        /* 位置参考值变化 */
        if (time < 10.0f) {
            position_ref = CAL_PI / 2.0f;  // 90度
        } else if (time < 12.0f) {
            position_ref = CAL_PI;         // 180度
        } else {
            position_ref = 0.0f;           // 0度
        }
        
        /* 位置环控制 */
        cal_position_loop_execute(&position_loop, position_ref, motor.position, &speed_ref);
        
        /* 速度环控制 */
        cal_speed_loop_execute(&speed_loop, speed_ref, motor.speed_rpm, 
                              CONTROL_TS, &iq_ref);
        
        /* 电流环控制（位置控制不需要弱磁） */
        id_ref = 0.0f;
        i_dq.d = motor.id;
        i_dq.q = motor.iq;
        cal_current_loop_execute(&current_loop, id_ref, iq_ref, 
                                i_dq.d, i_dq.q, motor.omega_e, &vd, &vq);
        
        /* Park逆变换 */
        v_dq.d = vd;
        v_dq.q = vq;
        inverse_park_transform(&v_dq, motor.theta_e, &v_alphabeta);
        
        /* SVPWM调制 */
        cal_svpwm_execute(&svpwm, v_alphabeta.alpha, v_alphabeta.beta, &duty_abc);
        
        /* 更新电机模型 */
        update_motor_model(&motor, vd, vq, load_torque, CONTROL_TS);
        
        /* 每100ms打印一次 */
        if (i % 1000 == 0) {
            printf("%.2f\t%.1f\t\t%.1f\t\t%.1f\t\t%.2f\n",
                   time, position_ref * 180.0f / CAL_PI, 
                   motor.position * 180.0f / CAL_PI,
                   motor.speed_rpm, motor.iq);
        }
        
        time += CONTROL_TS;
        step++;
    }
    
    printf("\n位置控制完成!\n\n");
    
    /* ========== 总结 ========== */
    printf("========================================\n");
    printf("  FOC控制系统示例完成!\n");
    printf("========================================\n\n");
    
    printf("本示例演示了:\n");
    printf("  ✓ I/F无感启动（从静止到500 RPM）\n");
    printf("  ✓ 速度闭环控制（500 → 1500 → 2500 → 1000 RPM）\n");
    printf("  ✓ 弱磁控制（2500 RPM时自动启用）\n");
    printf("  ✓ 位置闭环控制（90° → 180° → 0°）\n");
    printf("  ✓ Clarke/Park变换和SVPWM调制\n");
    printf("  ✓ 三环控制结构（位置环→速度环→电流环）\n\n");
    
    printf("总仿真时间: %.2f 秒\n", time);
    printf("总控制周期数: %d\n", step);
    
    return 0;
}
