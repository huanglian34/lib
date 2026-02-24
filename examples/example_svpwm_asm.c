/**
 * @file example_svpwm_asm.c
 * @brief Example usage of assembly-optimized SVPWM functions
 * @author Control Algorithms Library
 * @date 2024
 */

#include <stdio.h>
#include "cal_svpwm.h"

#ifdef CAL_USE_ASM_OPTIMIZATION
#include "cal_svpwm_asm.h"
#endif

/**
 * @brief Example 1: Basic sector determination
 */
void example_sector_determination(void) {
    printf("\n=== Example 1: Sector Determination ===\n");
    
    // Test voltage vectors in different sectors
    cal_alphabeta_t test_vectors[] = {
        {100.0f, 0.0f},      // Sector 1 (0°)
        {50.0f, 86.6f},      // Sector 2 (60°)
        {-50.0f, 86.6f},     // Sector 3 (120°)
        {-100.0f, 0.0f},     // Sector 4 (180°)
        {-50.0f, -86.6f},    // Sector 5 (240°)
        {50.0f, -86.6f}      // Sector 6 (300°)
    };
    
    for (int i = 0; i < 6; i++) {
        uint8_t sector;
        cal_error_t err;
        
#ifdef CAL_USE_ASM_OPTIMIZATION
        err = cal_svpwm_get_sector_asm(&test_vectors[i], &sector);
        printf("ASM: ");
#else
        err = cal_svpwm_get_sector(&test_vectors[i], &sector);
        printf("C:   ");
#endif
        
        if (err == CAL_OK) {
            printf("Vector (%.1f, %.1f) -> Sector %d\n",
                   test_vectors[i].alpha, test_vectors[i].beta, sector);
        } else {
            printf("Error determining sector: %d\n", err);
        }
    }
}

/**
 * @brief Example 2: Duty cycle calculation
 */
void example_duty_calculation(void) {
    printf("\n=== Example 2: Duty Cycle Calculation ===\n");
    
    // Test parameters
    float t1 = 0.0003f;  // 300 µs
    float t2 = 0.0002f;  // 200 µs
    float t0 = 0.0001f;  // 100 µs
    
    printf("Action times: t1=%.1f µs, t2=%.1f µs, t0=%.1f µs\n",
           t1 * 1e6f, t2 * 1e6f, t0 * 1e6f);
    printf("\n");
    
    // Calculate duty cycles for each sector
    for (uint8_t sector = 1; sector <= 6; sector++) {
        cal_abc_t duty;
        cal_error_t err;
        
#ifdef CAL_USE_ASM_OPTIMIZATION
        err = cal_svpwm_calc_duty_asm(sector, t1, t2, t0, &duty);
        printf("ASM: ");
#else
        err = cal_svpwm_calc_duty(sector, t1, t2, t0, &duty);
        printf("C:   ");
#endif
        
        if (err == CAL_OK) {
            printf("Sector %d -> Duty: A=%.3f, B=%.3f, C=%.3f\n",
                   sector, duty.a, duty.b, duty.c);
        } else {
            printf("Error calculating duty for sector %d: %d\n", sector, err);
        }
    }
}

/**
 * @brief Example 3: Complete SVPWM modulation
 */
void example_complete_modulation(void) {
    printf("\n=== Example 3: Complete SVPWM Modulation ===\n");
    
    // Configuration
    cal_svpwm_config_t config = {
        .vdc = 300.0f,              // 300V DC bus
        .ts = 0.0001f,              // 100 µs PWM period (10 kHz)
        .overmodulation = 1.0f      // Enable saturation on overmodulation
    };
    
    // Test voltage vector
    cal_alphabeta_t voltage = {
        .alpha = 150.0f,
        .beta = 50.0f
    };
    
    cal_svpwm_output_t output;
    cal_error_t err;
    
    // Perform complete modulation (uses C implementation)
    err = cal_svpwm_modulate(&voltage, &config, &output);
    
    if (err == CAL_OK) {
        printf("Input voltage: Vα=%.1f V, Vβ=%.1f V\n",
               voltage.alpha, voltage.beta);
        printf("DC bus voltage: %.1f V\n", config.vdc);
        printf("PWM period: %.1f µs\n", config.ts * 1e6f);
        printf("\n");
        printf("Results:\n");
        printf("  Sector: %d\n", output.sector);
        printf("  Action times: t1=%.1f µs, t2=%.1f µs, t0=%.1f µs\n",
               output.t1 * 1e6f, output.t2 * 1e6f, output.t0 * 1e6f);
        printf("  Duty cycles: A=%.3f, B=%.3f, C=%.3f\n",
               output.duty.a, output.duty.b, output.duty.c);
    } else {
        printf("Error in SVPWM modulation: %d\n", err);
    }
}

/**
 * @brief Example 4: Performance comparison (if both C and ASM available)
 */
void example_performance_comparison(void) {
#ifdef CAL_USE_ASM_OPTIMIZATION
    printf("\n=== Example 4: Performance Comparison ===\n");
    printf("Note: Actual performance measurement requires cycle counter\n");
    printf("Expected improvement: ~50%% faster with assembly optimization\n");
    
    cal_alphabeta_t voltage = {100.0f, 50.0f};
    uint8_t sector;
    
    // This is a placeholder - actual benchmarking would use DWT cycle counter
    printf("\nSector determination:\n");
    printf("  C implementation:   ~30-40 cycles (estimated)\n");
    printf("  ASM implementation: ~15-20 cycles (estimated)\n");
    
    printf("\nDuty cycle calculation:\n");
    printf("  C implementation:   ~25-35 cycles (estimated)\n");
    printf("  ASM implementation: ~12-18 cycles (estimated)\n");
#endif
}

/**
 * @brief Example 5: Error handling
 */
void example_error_handling(void) {
    printf("\n=== Example 5: Error Handling ===\n");
    
    cal_error_t err;
    uint8_t sector;
    cal_abc_t duty;
    
    // Test NULL pointer error
    printf("Testing NULL pointer handling:\n");
#ifdef CAL_USE_ASM_OPTIMIZATION
    err = cal_svpwm_get_sector_asm(NULL, &sector);
#else
    err = cal_svpwm_get_sector(NULL, &sector);
#endif
    printf("  NULL input pointer: error code = %d (expected: 1)\n", err);
    
    // Test invalid sector
    printf("\nTesting invalid sector:\n");
#ifdef CAL_USE_ASM_OPTIMIZATION
    err = cal_svpwm_calc_duty_asm(0, 0.1f, 0.1f, 0.1f, &duty);
#else
    err = cal_svpwm_calc_duty(0, 0.1f, 0.1f, 0.1f, &duty);
#endif
    printf("  Sector 0: error code = %d (expected: 2)\n", err);
    
#ifdef CAL_USE_ASM_OPTIMIZATION
    err = cal_svpwm_calc_duty_asm(7, 0.1f, 0.1f, 0.1f, &duty);
#else
    err = cal_svpwm_calc_duty(7, 0.1f, 0.1f, 0.1f, &duty);
#endif
    printf("  Sector 7: error code = %d (expected: 2)\n", err);
    
    // Test division by zero
    printf("\nTesting division by zero:\n");
#ifdef CAL_USE_ASM_OPTIMIZATION
    err = cal_svpwm_calc_duty_asm(1, 0.0f, 0.0f, 0.0f, &duty);
#else
    err = cal_svpwm_calc_duty(1, 0.0f, 0.0f, 0.0f, &duty);
#endif
    printf("  Zero action times: error code = %d (expected: 3)\n", err);
}

/**
 * @brief Main function
 */
int main(void) {
    printf("========================================\n");
    printf("SVPWM Assembly Optimization Examples\n");
    printf("========================================\n");
    
#ifdef CAL_USE_ASM_OPTIMIZATION
    printf("Using ASSEMBLY-OPTIMIZED implementation\n");
#else
    printf("Using C implementation\n");
#endif
    
    // Run examples
    example_sector_determination();
    example_duty_calculation();
    example_complete_modulation();
    example_performance_comparison();
    example_error_handling();
    
    printf("\n========================================\n");
    printf("Examples completed successfully!\n");
    printf("========================================\n");
    
    return 0;
}
