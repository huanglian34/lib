/**
 * @file example_iir_fir.c
 * @brief Example usage of generic IIR and FIR filters
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This example demonstrates how to use the generic IIR and FIR filter
 * implementations with custom coefficients.
 */

#include <stdio.h>
#include "cal_iir.h"
#include "cal_fir.h"
#include "cal_config.h"
#include <math.h>

/**
 * @brief Example 1: Simple FIR moving average filter (5-tap)
 */
void example_fir_moving_average(void) {
    printf("=== FIR Moving Average Filter Example ===\n");
    
    // 5-tap moving average: h = [0.2, 0.2, 0.2, 0.2, 0.2]
    cal_real_t fir_coeffs[5] = {0.2f, 0.2f, 0.2f, 0.2f, 0.2f};
    
    cal_fir_config_t fir_config = {
        .coeffs = fir_coeffs,
        .num_taps = 5
    };
    
    cal_fir_t fir_filter;
    cal_error_t result = cal_fir_init(&fir_filter, &fir_config);
    
    if (result != CAL_OK) {
        printf("FIR filter initialization failed: %d\n", result);
        return;
    }
    
    // Test with step input
    printf("Input -> Output\n");
    for (int i = 0; i < 10; i++) {
        cal_real_t input = (i >= 5) ? 1.0f : 0.0f;  // Step at n=5
        cal_real_t output;
        
        cal_fir_execute(&fir_filter, input, &output);
        printf("%.1f -> %.3f\n", input, output);
    }
    printf("\n");
}

/**
 * @brief Example 2: Simple IIR first-order low-pass filter
 * 
 * Transfer function: H(z) = b0 / (1 - a1*z^-1)
 * Equivalent to: y[n] = b0*x[n] + a1*y[n-1]
 * 
 * For alpha = 0.5: y[n] = 0.5*x[n] + 0.5*y[n-1]
 */
void example_iir_lowpass(void) {
    printf("=== IIR First-Order Low-Pass Filter Example ===\n");
    
    // First-order IIR: y[n] = 0.5*x[n] + 0.5*y[n-1]
    cal_real_t b_coeffs[1] = {0.5f};  // Feedforward
    cal_real_t a_coeffs[1] = {0.5f};  // Feedback (note: positive because we subtract in implementation)
    
    cal_iir_config_t iir_config = {
        .b_coeffs = b_coeffs,
        .a_coeffs = a_coeffs,
        .num_b = 1,
        .num_a = 1
    };
    
    cal_iir_t iir_filter;
    cal_error_t result = cal_iir_init(&iir_filter, &iir_config);
    
    if (result != CAL_OK) {
        printf("IIR filter initialization failed: %d\n", result);
        return;
    }
    
    // Test with step input
    printf("Input -> Output\n");
    for (int i = 0; i < 10; i++) {
        cal_real_t input = (i >= 5) ? 1.0f : 0.0f;  // Step at n=5
        cal_real_t output;
        
        cal_iir_execute(&iir_filter, input, &output);
        printf("%.1f -> %.3f\n", input, output);
    }
    printf("\n");
}

/**
 * @brief Example 3: FIR differentiator
 * 
 * Simple 2-tap differentiator: h = [1, -1]
 * Computes: y[n] = x[n] - x[n-1]
 */
void example_fir_differentiator(void) {
    printf("=== FIR Differentiator Example ===\n");
    
    cal_real_t fir_coeffs[2] = {1.0f, -1.0f};
    
    cal_fir_config_t fir_config = {
        .coeffs = fir_coeffs,
        .num_taps = 2
    };
    
    cal_fir_t fir_filter;
    cal_error_t result = cal_fir_init(&fir_filter, &fir_config);
    
    if (result != CAL_OK) {
        printf("FIR filter initialization failed: %d\n", result);
        return;
    }
    
    // Test with ramp input
    printf("Input -> Output (derivative)\n");
    for (int i = 0; i < 10; i++) {
        cal_real_t input = (cal_real_t)i;  // Ramp: 0, 1, 2, 3, ...
        cal_real_t output;
        
        cal_fir_execute(&fir_filter, input, &output);
        printf("%.1f -> %.3f\n", input, output);
    }
    printf("\n");
}

/**
 * @brief Example 4: IIR second-order filter (biquad)
 * 
 * Transfer function: H(z) = (b0 + b1*z^-1 + b2*z^-2) / (1 - a1*z^-1 - a2*z^-2)
 */
void example_iir_biquad(void) {
    printf("=== IIR Second-Order (Biquad) Filter Example ===\n");
    
    // Simple resonator at normalized frequency 0.1
    // (These are example coefficients, not optimized)
    cal_real_t b_coeffs[3] = {0.1f, 0.0f, -0.1f};  // Band-pass characteristic
    cal_real_t a_coeffs[2] = {1.8f, -0.9f};        // Poles near unit circle
    
    cal_iir_config_t iir_config = {
        .b_coeffs = b_coeffs,
        .a_coeffs = a_coeffs,
        .num_b = 3,
        .num_a = 2
    };
    
    cal_iir_t iir_filter;
    cal_error_t result = cal_iir_init(&iir_filter, &iir_config);
    
    if (result != CAL_OK) {
        printf("IIR filter initialization failed: %d\n", result);
        return;
    }
    
    // Test with impulse input
    printf("Input -> Output (impulse response)\n");
    for (int i = 0; i < 20; i++) {
        cal_real_t input = (i == 0) ? 1.0f : 0.0f;  // Impulse at n=0
        cal_real_t output;
        
        cal_iir_execute(&iir_filter, input, &output);
        printf("%.1f -> %.6f\n", input, output);
    }
    printf("\n");
}

int main(void) {
    printf("Generic IIR and FIR Filter Examples\n");
    printf("====================================\n\n");
    
    example_fir_moving_average();
    example_iir_lowpass();
    example_fir_differentiator();
    example_iir_biquad();
    
    printf("All examples completed successfully!\n");
    
    return 0;
}
