/**
 * @file test_neural_pid_simple.c
 * @brief Simple standalone test for Neural Network PID controller
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>

/* Include neural PID header */
#include "include/cal_neural_pid.h"

/* Simple first-order plant model */
static float simulate_plant(float current_output, float control_input) {
    return 0.8f * current_output + 0.2f * control_input;
}

int main(void) {
    printf("Neural Network PID Controller - Simple Test\n");
    printf("============================================\n\n");
    
    /* Configure neural network PID */
    cal_neural_pid_config_t config = {
        .kp_base = 1.0f,
        .ki_base = 0.1f,
        .kd_base = 0.05f,
        .learning_rate = 0.01f,
        .hidden_neurons = 5,
        .error_max = 10.0f,
        .error_rate_max = 5.0f,
        .output_max = 100.0f,
        .output_min = -100.0f
    };
    
    /* Initialize controller */
    cal_neural_pid_t neural_pid;
    cal_error_t result = cal_neural_pid_init(&neural_pid, &config);
    
    if (result != CAL_OK) {
        printf("ERROR: Failed to initialize neural network PID (code: %d)\n", result);
        return -1;
    }
    
    printf("Neural Network PID initialized successfully!\n");
    printf("Configuration:\n");
    printf("  Base Kp=%.3f, Ki=%.3f, Kd=%.3f\n", config.kp_base, config.ki_base, config.kd_base);
    printf("  Learning rate: %.4f\n", config.learning_rate);
    printf("  Hidden neurons: %u\n\n", config.hidden_neurons);
    
    /* Run simulation */
    const float setpoint = 10.0f;
    float plant_output = 0.0f;
    const int steps = 100;
    
    printf("Running control simulation...\n");
    printf("Step | Setpoint | Output | Error  | Control | Kp    | Ki    | Kd    |\n");
    printf("-----|----------|--------|--------|---------|-------|-------|-------|\n");
    
    for (int step = 0; step < steps; step++) {
        float control_output;
        result = cal_neural_pid_execute(&neural_pid, setpoint, plant_output, &control_output);
        
        if (result != CAL_OK) {
            printf("ERROR: Execution failed at step %d (code: %d)\n", step, result);
            return -1;
        }
        
        float error = setpoint - plant_output;
        
        /* Print every 10 steps */
        if (step % 10 == 0) {
            printf("%4d | %8.2f | %6.2f | %6.3f | %7.2f | %.3f | %.3f | %.3f |\n",
                   step, setpoint, plant_output, error, control_output,
                   neural_pid.kp, neural_pid.ki, neural_pid.kd);
        }
        
        /* Simulate plant */
        plant_output = simulate_plant(plant_output, control_output);
    }
    
    printf("\nSimulation completed!\n");
    printf("Final output: %.3f (target: %.3f)\n", plant_output, setpoint);
    printf("Final error: %.3f\n", setpoint - plant_output);
    printf("Adapted parameters: Kp=%.3f, Ki=%.3f, Kd=%.3f\n", 
           neural_pid.kp, neural_pid.ki, neural_pid.kd);
    
    /* Test reset */
    printf("\nTesting reset...\n");
    result = cal_neural_pid_reset(&neural_pid);
    if (result == CAL_OK) {
        printf("Reset successful!\n");
    }
    
    printf("\nTest PASSED!\n");
    return 0;
}
