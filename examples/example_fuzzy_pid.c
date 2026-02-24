/**
 * @file example_fuzzy_pid.c
 * @brief Example usage of fuzzy PID controller
 */

#include <stdio.h>
#include "cal_fuzzy_pid.h"

int main(void) {
    /* Configure fuzzy PID controller */
    cal_fuzzy_pid_config_t config = {
        .kp_base = 1.0f,
        .ki_base = 0.1f,
        .kd_base = 0.05f,
        .error_max = 100.0f,
        .error_rate_max = 10.0f,
        .output_max = 100.0f,
        .output_min = -100.0f
    };
    
    /* Initialize fuzzy PID controller */
    cal_fuzzy_pid_t fuzzy_pid;
    cal_error_t result = cal_fuzzy_pid_init(&fuzzy_pid, &config);
    
    if (result != CAL_OK) {
        printf("Failed to initialize fuzzy PID controller\n");
        return -1;
    }
    
    printf("Fuzzy PID Controller Example\n");
    printf("============================\n\n");
    
    /* Simulate control loop */
    cal_real_t setpoint = 50.0f;
    cal_real_t feedback = 0.0f;
    cal_real_t output;
    
    printf("Setpoint: %.2f\n\n", setpoint);
    printf("Step | Feedback | Error | Kp    | Ki    | Kd    | Output\n");
    printf("-----|----------|-------|-------|-------|-------|--------\n");
    
    for (int i = 0; i < 20; i++) {
        /* Execute fuzzy PID control */
        result = cal_fuzzy_pid_execute(&fuzzy_pid, setpoint, feedback, &output);
        
        if (result != CAL_OK) {
            printf("Failed to execute fuzzy PID controller\n");
            return -1;
        }
        
        cal_real_t error = setpoint - feedback;
        
        printf("%4d | %8.2f | %5.2f | %.3f | %.3f | %.3f | %6.2f\n",
               i, feedback, error, fuzzy_pid.kp, fuzzy_pid.ki, fuzzy_pid.kd, output);
        
        /* Simple plant model: first-order system */
        feedback += output * 0.1f;
        
        /* Clamp feedback */
        if (feedback > 100.0f) feedback = 100.0f;
        if (feedback < -100.0f) feedback = -100.0f;
    }
    
    printf("\nFuzzy PID controller example completed successfully!\n");
    
    return 0;
}
