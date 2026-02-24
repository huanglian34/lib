#include <stdio.h>
#include "cal_pid.h"
#include "cal_error.h"

int main() {
    cal_pid_t pid;
    cal_pid_config_t config = {
        .kp = 1.0f,
        .ki = 0.5f,
        .kd = 0.1f,
        .integral_max = 100.0f,
        .integral_min = -100.0f,
        .output_max = 50.0f,
        .output_min = -50.0f
    };
    
    cal_real_t separation_threshold = 10.0f;
    cal_error_t err = cal_pid_integral_separation_init(&pid, &config, separation_threshold);
    printf("Init result: %d\n", err);
    printf("PID kp: %f, ki: %f, kd: %f\n", pid.kp, pid.ki, pid.kd);
    printf("PID separation_threshold: %f\n", pid.separation_threshold);
    
    cal_real_t setpoint = 20.0f;
    cal_real_t feedback = 0.0f;
    cal_real_t output = 999.0f;  // Initialize to non-zero to see if it changes
    
    err = cal_pid_integral_separation_execute(&pid, setpoint, feedback, &output);
    printf("Execute result: %d\n", err);
    printf("Output: %f\n", output);
    printf("Integral: %f\n", pid.integral);
    printf("Prev error: %f\n", pid.prev_error);
    
    return 0;
}
