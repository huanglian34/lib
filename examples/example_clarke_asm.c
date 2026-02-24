/**
 * @file example_clarke_asm.c
 * @brief Example demonstrating Clarke transform with assembly optimization
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This example shows how to use Clarke transform with both C and assembly
 * implementations, and demonstrates the performance difference.
 */

#include <stdio.h>
#include "cal_clarke.h"
#include "cal_config.h"

/* Simple cycle counter for performance measurement (platform-specific) */
#ifdef __ARM_ARCH_7M__
    #include <stdint.h>
    
    /* Enable DWT cycle counter on ARM Cortex-M */
    static inline void enable_cycle_counter(void) {
        /* Enable DWT */
        *(volatile uint32_t*)0xE000EDFC |= 0x01000000;
        /* Reset cycle counter */
        *(volatile uint32_t*)0xE0001004 = 0;
        /* Enable cycle counter */
        *(volatile uint32_t*)0xE0001000 |= 1;
    }
    
    static inline uint32_t get_cycle_count(void) {
        return *(volatile uint32_t*)0xE0001004;
    }
#else
    /* Dummy implementation for non-ARM platforms */
    static inline void enable_cycle_counter(void) {}
    static inline uint32_t get_cycle_count(void) { return 0; }
#endif

int main(void)
{
    printf("Clarke Transform Example\n");
    printf("========================\n\n");
    
    /* Example three-phase currents (balanced system) */
    cal_abc_t i_abc = {
        .a = 10.0f,
        .b = -5.0f,
        .c = -5.0f
    };
    
    cal_alphabeta_t i_alphabeta;
    cal_abc_t i_abc_result;
    cal_error_t err;
    
    printf("Input three-phase currents:\n");
    printf("  Ia = %.3f A\n", i_abc.a);
    printf("  Ib = %.3f A\n", i_abc.b);
    printf("  Ic = %.3f A\n", i_abc.c);
    printf("  Sum = %.3f A (should be ~0 for balanced system)\n\n", 
           i_abc.a + i_abc.b + i_abc.c);
    
    /* Forward Clarke transform */
    err = clarke_transform(&i_abc, &i_alphabeta);
    if (err != CAL_OK) {
        printf("Error: Clarke transform failed with code %d\n", err);
        return -1;
    }
    
    printf("After Clarke transform (abc -> αβ):\n");
    printf("  Iα = %.3f A\n", i_alphabeta.alpha);
    printf("  Iβ = %.3f A\n\n", i_alphabeta.beta);
    
    /* Inverse Clarke transform */
    err = inverse_clarke_transform(&i_alphabeta, &i_abc_result);
    if (err != CAL_OK) {
        printf("Error: Inverse Clarke transform failed with code %d\n", err);
        return -1;
    }
    
    printf("After inverse Clarke transform (αβ -> abc):\n");
    printf("  Ia = %.3f A\n", i_abc_result.a);
    printf("  Ib = %.3f A\n", i_abc_result.b);
    printf("  Ic = %.3f A\n\n", i_abc_result.c);
    
    /* Verify roundtrip accuracy */
    float error_a = i_abc.a - i_abc_result.a;
    float error_b = i_abc.b - i_abc_result.b;
    float error_c = i_abc.c - i_abc_result.c;
    
    printf("Roundtrip error:\n");
    printf("  ΔIa = %.6f A\n", error_a);
    printf("  ΔIb = %.6f A\n", error_b);
    printf("  ΔIc = %.6f A\n\n", error_c);
    
    /* Performance benchmark */
#ifdef CAL_USE_ASM_OPTIMIZATION
    printf("Implementation: Assembly-optimized (ARM Cortex-M)\n");
#else
    printf("Implementation: C language\n");
#endif
    
    enable_cycle_counter();
    
    const int iterations = 1000;
    uint32_t start_cycles, end_cycles;
    
    /* Benchmark forward Clarke transform */
    start_cycles = get_cycle_count();
    for (int i = 0; i < iterations; i++) {
        clarke_transform(&i_abc, &i_alphabeta);
    }
    end_cycles = get_cycle_count();
    
    uint32_t cycles_per_clarke = (end_cycles - start_cycles) / iterations;
    printf("\nPerformance (average over %d iterations):\n", iterations);
    printf("  Clarke transform: %lu cycles\n", (unsigned long)cycles_per_clarke);
    
    /* Benchmark inverse Clarke transform */
    start_cycles = get_cycle_count();
    for (int i = 0; i < iterations; i++) {
        inverse_clarke_transform(&i_alphabeta, &i_abc_result);
    }
    end_cycles = get_cycle_count();
    
    uint32_t cycles_per_inv_clarke = (end_cycles - start_cycles) / iterations;
    printf("  Inverse Clarke transform: %lu cycles\n", (unsigned long)cycles_per_inv_clarke);
    
    /* Test with C implementation for comparison */
#ifdef CAL_USE_ASM_OPTIMIZATION
    printf("\nComparing with C implementation:\n");
    
    start_cycles = get_cycle_count();
    for (int i = 0; i < iterations; i++) {
        clarke_transform_c(&i_abc, &i_alphabeta);
    }
    end_cycles = get_cycle_count();
    
    uint32_t cycles_per_clarke_c = (end_cycles - start_cycles) / iterations;
    printf("  Clarke transform (C): %lu cycles\n", (unsigned long)cycles_per_clarke_c);
    printf("  Speedup: %.2fx\n", (float)cycles_per_clarke_c / cycles_per_clarke);
    
    start_cycles = get_cycle_count();
    for (int i = 0; i < iterations; i++) {
        inverse_clarke_transform_c(&i_alphabeta, &i_abc_result);
    }
    end_cycles = get_cycle_count();
    
    uint32_t cycles_per_inv_clarke_c = (end_cycles - start_cycles) / iterations;
    printf("  Inverse Clarke transform (C): %lu cycles\n", (unsigned long)cycles_per_inv_clarke_c);
    printf("  Speedup: %.2fx\n", (float)cycles_per_inv_clarke_c / cycles_per_inv_clarke);
#endif
    
    printf("\nExample completed successfully!\n");
    
    return 0;
}
