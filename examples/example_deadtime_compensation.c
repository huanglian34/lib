/**
 * @file example_deadtime_compensation.c
 * @brief Example usage of dead-time compensation algorithm
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This example demonstrates how to use the dead-time compensation algorithm
 * to correct PWM duty cycles for voltage distortion caused by dead-time.
 */

#include <stdio.h>
#include "cal_deadtime_compensation.h"
#include "cal_types.h"
#include "cal_error.h"

int main(void)
{
    printf("Dead-time Compensation Example\n");
    printf("================================\n\n");

    // Configuration parameters
    cal_deadtime_comp_config_t config = {
        .dead_time = 2e-6f,        // 2 microseconds dead-time
        .switching_freq = 10000.0f, // 10 kHz PWM frequency
        .vdc = 300.0f              // 300V DC bus voltage
    };

    // Original duty cycles from PWM modulator (e.g., SVPWM output)
    cal_abc_t duty_original = {
        .a = 0.55f,  // 55% duty cycle for phase A
        .b = 0.45f,  // 45% duty cycle for phase B
        .c = 0.50f   // 50% duty cycle for phase C
    };

    // Three-phase currents (used to determine compensation direction)
    cal_abc_t current = {
        .a = 10.0f,   // 10A flowing in phase A
        .b = -5.0f,   // -5A flowing in phase B
        .c = -5.0f    // -5A flowing in phase C
    };

    // Output structure
    cal_deadtime_comp_output_t output;

    // Apply dead-time compensation
    cal_error_t result = cal_deadtime_compensate(&duty_original, &current, 
                                                   &config, &output);

    if (result != CAL_OK) {
        printf("Error: Dead-time compensation failed with error code %d\n", result);
        return 1;
    }

    // Display results
    printf("Configuration:\n");
    printf("  Dead-time: %.2f us\n", config.dead_time * 1e6f);
    printf("  Switching frequency: %.1f kHz\n", config.switching_freq / 1000.0f);
    printf("  DC bus voltage: %.1f V\n\n", config.vdc);

    printf("Original Duty Cycles:\n");
    printf("  Phase A: %.4f (%.2f%%)\n", duty_original.a, duty_original.a * 100.0f);
    printf("  Phase B: %.4f (%.2f%%)\n", duty_original.b, duty_original.b * 100.0f);
    printf("  Phase C: %.4f (%.2f%%)\n\n", duty_original.c, duty_original.c * 100.0f);

    printf("Three-phase Currents:\n");
    printf("  Phase A: %.2f A\n", current.a);
    printf("  Phase B: %.2f A\n", current.b);
    printf("  Phase C: %.2f A\n\n", current.c);

    printf("Voltage Error due to Dead-time:\n");
    printf("  Phase A: %.2f V\n", output.voltage_error.a);
    printf("  Phase B: %.2f V\n", output.voltage_error.b);
    printf("  Phase C: %.2f V\n\n", output.voltage_error.c);

    printf("Compensated Duty Cycles:\n");
    printf("  Phase A: %.4f (%.2f%%) [change: %+.4f]\n", 
           output.duty_compensated.a, output.duty_compensated.a * 100.0f,
           output.duty_compensated.a - duty_original.a);
    printf("  Phase B: %.4f (%.2f%%) [change: %+.4f]\n", 
           output.duty_compensated.b, output.duty_compensated.b * 100.0f,
           output.duty_compensated.b - duty_original.b);
    printf("  Phase C: %.4f (%.2f%%) [change: %+.4f]\n\n", 
           output.duty_compensated.c, output.duty_compensated.c * 100.0f,
           output.duty_compensated.c - duty_original.c);

    // Example 2: Using dq frame currents
    printf("\n--- Example 2: Using dq frame currents ---\n\n");

    cal_dq_t current_dq = {
        .d = 8.0f,   // 8A d-axis current
        .q = 6.0f    // 6A q-axis current
    };

    cal_real_t theta = 0.785398f;  // 45 degrees in radians (π/4)

    result = cal_deadtime_compensate_dq(&duty_original, &current_dq, theta, 
                                         &config, &output);

    if (result != CAL_OK) {
        printf("Error: Dead-time compensation (dq) failed with error code %d\n", result);
        return 1;
    }

    printf("dq Frame Currents:\n");
    printf("  Id: %.2f A\n", current_dq.d);
    printf("  Iq: %.2f A\n", current_dq.q);
    printf("  Rotor angle: %.2f degrees\n\n", theta * 180.0f / 3.14159265f);

    printf("Compensated Duty Cycles (from dq):\n");
    printf("  Phase A: %.4f (%.2f%%)\n", 
           output.duty_compensated.a, output.duty_compensated.a * 100.0f);
    printf("  Phase B: %.4f (%.2f%%)\n", 
           output.duty_compensated.b, output.duty_compensated.b * 100.0f);
    printf("  Phase C: %.4f (%.2f%%)\n\n", 
           output.duty_compensated.c, output.duty_compensated.c * 100.0f);

    printf("Dead-time compensation completed successfully!\n");

    return 0;
}
