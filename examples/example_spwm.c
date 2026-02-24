/**
 * @file example_spwm.c
 * @brief Example usage of SPWM (Sinusoidal PWM) modulation algorithm
 * @author Control Algorithms Library
 * @date 2024
 */

#include <stdio.h>
#include <math.h>
#include "cal_spwm.h"
#include "cal_config.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(void)
{
    printf("=== SPWM Modulation Example ===\n\n");

    // Configuration
    cal_spwm_config_t config = {
        .vdc = 300.0f,              // 300V DC bus
        .modulation_index = 0.8f    // 80% modulation
    };

    printf("Configuration:\n");
    printf("  DC Bus Voltage: %.1f V\n", config.vdc);
    printf("  Modulation Index: %.2f\n\n", config.modulation_index);

    // Example 1: Three-phase balanced sinusoidal references
    printf("Example 1: Three-phase balanced references\n");
    printf("-------------------------------------------\n");
    
    cal_real_t theta = 0.0f;  // Electrical angle
    cal_real_t amplitude = 100.0f;  // Reference voltage amplitude
    
    // Generate three-phase sinusoidal references
    cal_abc_t v_ref;
    v_ref.a = amplitude * sinf(theta);
    v_ref.b = amplitude * sinf(theta - 2.0f * M_PI / 3.0f);
    v_ref.c = amplitude * sinf(theta + 2.0f * M_PI / 3.0f);
    
    printf("Reference voltages at θ=0°:\n");
    printf("  Va = %.2f V\n", v_ref.a);
    printf("  Vb = %.2f V\n", v_ref.b);
    printf("  Vc = %.2f V\n\n", v_ref.c);
    
    cal_spwm_output_t output;
    cal_error_t err = cal_spwm_modulate(&v_ref, &config, &output);
    
    if (err == CAL_OK) {
        printf("SPWM Output:\n");
        printf("  Duty A = %.4f (%.2f%%)\n", output.duty.a, output.duty.a * 100.0f);
        printf("  Duty B = %.4f (%.2f%%)\n", output.duty.b, output.duty.b * 100.0f);
        printf("  Duty C = %.4f (%.2f%%)\n", output.duty.c, output.duty.c * 100.0f);
        printf("  Actual ma = %.4f\n\n", output.ma);
    } else {
        printf("Error: %d\n\n", err);
    }

    // Example 2: Using αβ frame input
    printf("Example 2: αβ frame input\n");
    printf("-------------------------------------------\n");
    
    cal_alphabeta_t alphabeta = {
        .alpha = 100.0f,
        .beta = 0.0f
    };
    
    printf("αβ frame voltages:\n");
    printf("  Vα = %.2f V\n", alphabeta.alpha);
    printf("  Vβ = %.2f V\n\n", alphabeta.beta);
    
    err = cal_spwm_modulate_alphabeta(&alphabeta, &config, &output);
    
    if (err == CAL_OK) {
        printf("SPWM Output:\n");
        printf("  Duty A = %.4f (%.2f%%)\n", output.duty.a, output.duty.a * 100.0f);
        printf("  Duty B = %.4f (%.2f%%)\n", output.duty.b, output.duty.b * 100.0f);
        printf("  Duty C = %.4f (%.2f%%)\n", output.duty.c, output.duty.c * 100.0f);
        printf("  Actual ma = %.4f\n\n", output.ma);
    } else {
        printf("Error: %d\n\n", err);
    }

    // Example 3: Sweep through electrical angle
    printf("Example 3: Electrical angle sweep\n");
    printf("-------------------------------------------\n");
    printf("Angle(°)  Duty_A   Duty_B   Duty_C\n");
    
    for (int angle_deg = 0; angle_deg <= 360; angle_deg += 60) {
        theta = angle_deg * M_PI / 180.0f;
        
        v_ref.a = amplitude * sinf(theta);
        v_ref.b = amplitude * sinf(theta - 2.0f * M_PI / 3.0f);
        v_ref.c = amplitude * sinf(theta + 2.0f * M_PI / 3.0f);
        
        err = cal_spwm_modulate(&v_ref, &config, &output);
        
        if (err == CAL_OK) {
            printf("%6d    %.4f   %.4f   %.4f\n", 
                   angle_deg, output.duty.a, output.duty.b, output.duty.c);
        }
    }

    printf("\n=== SPWM Example Complete ===\n");
    return 0;
}
