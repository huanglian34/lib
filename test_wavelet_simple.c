/**
 * @file test_wavelet_simple.c
 * @brief Simple test for single-level wavelet transform
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "cal_wavelet.h"

#define TEST_SIZE 8

int main(void) {
    printf("=== Single-Level Wavelet Transform Test ===\n\n");
    
    // Create a simple signal
    cal_real_t signal[TEST_SIZE] = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0};
    cal_real_t approx[TEST_SIZE/2];
    cal_real_t detail[TEST_SIZE/2];
    cal_real_t reconstructed[TEST_SIZE];
    cal_real_t work[TEST_SIZE];
    
    printf("Original signal:\n");
    for (int i = 0; i < TEST_SIZE; i++) {
        printf("  signal[%d] = %.4f\n", i, signal[i]);
    }
    
    // Initialize wavelet transform
    cal_wavelet_config_t config = {
        .type = CAL_WAVELET_HAAR,
        .size = TEST_SIZE,
        .levels = 1,
        .work_buffer = work
    };
    
    cal_wavelet_t wavelet;
    cal_error_t err = cal_wavelet_init(&wavelet, &config);
    if (err != CAL_OK) {
        printf("ERROR: Failed to initialize wavelet (error: %d)\n", err);
        return 1;
    }
    
    // Decompose
    err = cal_wavelet_decompose_level(&wavelet, signal, TEST_SIZE, approx, detail);
    if (err != CAL_OK) {
        printf("ERROR: Failed to decompose (error: %d)\n", err);
        return 1;
    }
    
    printf("\nApproximation coefficients:\n");
    for (int i = 0; i < TEST_SIZE/2; i++) {
        printf("  approx[%d] = %.4f\n", i, approx[i]);
    }
    
    printf("\nDetail coefficients:\n");
    for (int i = 0; i < TEST_SIZE/2; i++) {
        printf("  detail[%d] = %.4f\n", i, detail[i]);
    }
    
    // Reconstruct
    err = cal_wavelet_reconstruct_level(&wavelet, approx, detail, TEST_SIZE, reconstructed);
    if (err != CAL_OK) {
        printf("ERROR: Failed to reconstruct (error: %d)\n", err);
        return 1;
    }
    
    printf("\nReconstructed signal:\n");
    for (int i = 0; i < TEST_SIZE; i++) {
        printf("  reconstructed[%d] = %.4f (error = %.6f)\n", 
               i, reconstructed[i], fabs(signal[i] - reconstructed[i]));
    }
    
    // Check error
    cal_real_t max_error = 0.0;
    for (int i = 0; i < TEST_SIZE; i++) {
        cal_real_t error = fabs(signal[i] - reconstructed[i]);
        if (error > max_error) {
            max_error = error;
        }
    }
    
    printf("\nMaximum reconstruction error: %.6e\n", max_error);
    
    if (max_error < 1e-5) {
        printf("✓ Test PASSED\n");
        return 0;
    } else {
        printf("✗ Test FAILED\n");
        return 1;
    }
}
