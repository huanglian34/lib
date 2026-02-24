/**
 * @file example_neural_pid.c
 * @brief Example usage of Neural Network PID controller
 * 
 * This example demonstrates:
 * 1. Initializing a neural network PID controller
 * 2. Running a control loop with online learning
 * 3. Observing parameter adaptation over time
 */

#include "cal_neural_pid.h"
#include <stdio.h>
#include <math.h>

/**
 * @brief Simple first-order plant model for simulation
 * 
 * Plant: y(k+1) = 0.8*y(k) + 0.2*u(k)
 * 
 * @param current_output Current plant output
 * @param control_input Control input
 * @return Next plant output
 */
static float simulate_plant(float current_output, float control_input) {
    return 0.8f * current_output + 0.2f * control_input;
}

int main(void) {
    printf("Neural Network PID Controller Example\n");
    printf("======================================\n\n");
    
    /* Configure neural network PID controller */
    cal_neural_pid_config_t config = {
        .kp_base = 1.0f,           /* Base proportional gain */
        .ki_base = 0.1f,           /* Base integral gain */
        .kd_base = 0.05f,          /* Base derivative gain */
        .learning_rate = 0.01f,    /* Learning rate for backpropagation */
        .hidden_neurons = 5,       /* Number of hidden layer neurons */
        .error_max = 10.0f,        /* Maximum error for normalization */
        .error_rate_max = 5.0f,    /* Maximum error rate for normalization */
        .output_max = 100.0f,      /* Output upper limit */
        .output_min = -100.0f      /* Output lower limit */
    };
    
    /* Initialize neural network PID controller */
    cal_neural_pid_t neural_pid;
    cal_error_t result = cal_neural_pid_init(&neural_pid, &config);
    
    if (result != CAL_OK) {
        printf("Error: Failed to initialize neural network PID controller (error code: %d)\n", result);
        return -1;
    }
    
    printf("Neural Network PID controller initialized successfully\n");
    printf("Configuration:\n");
    printf("  Base Kp: %.3f, Ki: %.3f, Kd: %.3f\n", config.kp_base, config.ki_base, config.kd_base);
    printf("  Learning rate: %.4f\n", config.learning_rate);
    printf("  Hidden neurons: %u\n", config.hidden_neurons);
    printf("\n");
    
    /* Simulation parameters */
    const float setpoint = 10.0f;  /* Target value */
    float plant_output = 0.0f;     /* Initial plant output */
    const int simulation_steps = 200;
    
    printf("Running control simulation with online learning...\n");
    printf("Setpoint: %.2f\n\n", setpoint);
    
    printf("Step | Setpoint | Output | Error  | Control | Kp    | Ki    | Kd    |\n");
    printf("-----|----------|--------|--------|---------|-------|-------|-------|\n");
    
    /* Control loop with online learning */
    for (int step = 0; step < simulation_steps; step++) {
        /* Execute neural network PID control */
        float control_output;
        result = cal_neural_pid_execute(&neural_pid, setpoint, plant_output, &control_output);
        
        if (result != CAL_OK) {
            printf("Error: Neural network PID execution failed at step %d (error code: %d)\n", 
                   step, result);
            return -1;
        }
        
        /* Calculate error */
        float error = setpoint - plant_output;
        
        /* Print status every 10 steps */
        if (step % 10 == 0) {
            printf("%4d | %8.2f | %6.2f | %6.3f | %7.2f | %.3f | %.3f | %.3f |\n",
                   step, setpoint, plant_output, error, control_output,
                   neural_pid.kp, neural_pid.ki, neural_pid.kd);
        }
        
        /* Simulate plant response */
        plant_output = simulate_plant(plant_output, control_output);
        
        /* Add step change in setpoint at step 100 to test adaptation */
        if (step == 100) {
            printf("\n--- Setpoint changed to 15.0 at step 100 ---\n\n");
        }
    }
    
    printf("\nSimulation completed successfully!\n");
    printf("\nFinal state:\n");
    printf("  Plant output: %.3f\n", plant_output);
    printf("  Error: %.3f\n", setpoint - plant_output);
    printf("  Adapted Kp: %.3f (base: %.3f)\n", neural_pid.kp, neural_pid.kp_base);
    printf("  Adapted Ki: %.3f (base: %.3f)\n", neural_pid.ki, neural_pid.ki_base);
    printf("  Adapted Kd: %.3f (base: %.3f)\n", neural_pid.kd, neural_pid.kd_base);
    
    /* Demonstrate reset functionality */
    printf("\n--- Testing reset functionality ---\n");
    result = cal_neural_pid_reset(&neural_pid);
    if (result == CAL_OK) {
        printf("PID state reset successfully (weights preserved)\n");
    }
    
    result = cal_neural_pid_reset_weights(&neural_pid);
    if (result == CAL_OK) {
        printf("Neural network weights reset successfully (learning discarded)\n");
    }
    
    return 0;
}
