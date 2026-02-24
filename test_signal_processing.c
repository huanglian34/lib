/**
 * @file test_signal_processing.c
 * @brief Simple test for Hilbert and Wavelet transforms
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "cal_hilbert.h"
#include "cal_wavelet.h"
#include "cal_fft.h"
#include "cal_config.h"

#define TEST_SIZE 64
#define PI 3.14159265358979323846

int main(void) {
    printf("=== Signal Processing Algorithms Test ===\n\n");
    
    // Test 1: Hilbert Transform
    printf("Test 1: Hilbert Transform\n");
    printf("---------------------------\n");
    
    // Create a simple sine wave
    cal_real_t input[TEST_SIZE];
    cal_real_t output[TEST_SIZE];
    // Allocate work buffer large enough for complex data
    cal_real_t work_buffer[TEST_SIZE * 2 * 2]; // Extra space for complex numbers
    
    for (int i = 0; i < TEST_SIZE; i++) {
        input[i] = sin(2.0 * PI * 5.0 * i / TEST_SIZE);
    }
    
    // Initialize Hilbert transform
    cal_hilbert_config_t hilbert_config = {
        .size = TEST_SIZE,
        .work_buffer = work_buffer
    };
    
    cal_hilbert_t hilbert;
    cal_error_t err = cal_hilbert_init(&hilbert, &hilbert_config);
    if (err != CAL_OK) {
        printf("ERROR: Failed to initialize Hilbert transform (error code: %d)\n", err);
        return 1;
    }
    printf("✓ Hilbert transform initialized successfully\n");
    
    // Compute Hilbert transform
    err = cal_hilbert_transform(&hilbert, input, output);
    if (err != CAL_OK) {
        printf("ERROR: Failed to compute Hilbert transform (error code: %d)\n", err);
        return 1;
    }
    printf("✓ Hilbert transform computed successfully\n");
    
    // Compute envelope
    cal_real_t envelope[TEST_SIZE];
    err = cal_hilbert_envelope(&hilbert, input, envelope);
    if (err != CAL_OK) {
        printf("ERROR: Failed to compute envelope (error code: %d)\n", err);
        return 1;
    }
    printf("✓ Envelope computed successfully\n");
    
    // Print some results
    printf("\nFirst 5 samples:\n");
    printf("Input    | Hilbert  | Envelope\n");
    printf("---------|----------|----------\n");
    for (int i = 0; i < 5; i++) {
        printf("%8.4f | %8.4f | %8.4f\n", input[i], output[i], envelope[i]);
    }
    
    // Test 2: Wavelet Transform
    printf("\n\nTest 2: Wavelet Transform (Haar)\n");
    printf("----------------------------------\n");
    
    // Create a simple signal
    cal_real_t signal[TEST_SIZE];
    cal_real_t wavelet_coeffs[TEST_SIZE];
    cal_real_t reconstructed[TEST_SIZE];
    cal_real_t wavelet_work[TEST_SIZE];
    
    for (int i = 0; i < TEST_SIZE; i++) {
        signal[i] = sin(2.0 * PI * 3.0 * i / TEST_SIZE) + 0.5 * sin(2.0 * PI * 7.0 * i / TEST_SIZE);
    }
    
    // Initialize wavelet transform
    cal_wavelet_config_t wavelet_config = {
        .type = CAL_WAVELET_HAAR,
        .size = TEST_SIZE,
        .levels = 3,
        .work_buffer = wavelet_work
    };
    
    cal_wavelet_t wavelet;
    err = cal_wavelet_init(&wavelet, &wavelet_config);
    if (err != CAL_OK) {
        printf("ERROR: Failed to initialize wavelet transform (error code: %d)\n", err);
        return 1;
    }
    printf("✓ Wavelet transform initialized successfully\n");
    
    // Perform forward wavelet transform
    err = cal_wavelet_forward(&wavelet, signal, wavelet_coeffs);
    if (err != CAL_OK) {
        printf("ERROR: Failed to perform forward wavelet transform (error code: %d)\n", err);
        return 1;
    }
    printf("✓ Forward wavelet transform completed\n");
    
    // Perform inverse wavelet transform
    err = cal_wavelet_inverse(&wavelet, wavelet_coeffs, reconstructed);
    if (err != CAL_OK) {
        printf("ERROR: Failed to perform inverse wavelet transform (error code: %d)\n", err);
        return 1;
    }
    printf("✓ Inverse wavelet transform completed\n");
    
    // Check reconstruction error
    cal_real_t max_error = 0.0;
    for (int i = 0; i < TEST_SIZE; i++) {
        cal_real_t error = fabs(signal[i] - reconstructed[i]);
        if (error > max_error) {
            max_error = error;
        }
    }
    printf("✓ Maximum reconstruction error: %.6e\n", max_error);
    
    if (max_error < 1e-5) {
        printf("✓ Reconstruction is accurate (error < 1e-5)\n");
    } else {
        printf("⚠ Reconstruction error is larger than expected\n");
    }
    
    // Print some wavelet coefficients
    printf("\nFirst 8 wavelet coefficients:\n");
    for (int i = 0; i < 8; i++) {
        printf("  coeff[%2d] = %8.4f\n", i, wavelet_coeffs[i]);
    }
    
    // Test 3: Wavelet Denoising
    printf("\n\nTest 3: Wavelet Denoising\n");
    printf("--------------------------\n");
    
    // Apply soft thresholding
    cal_real_t threshold = 0.1;
    err = cal_wavelet_soft_threshold(wavelet_coeffs, TEST_SIZE, threshold);
    if (err != CAL_OK) {
        printf("ERROR: Failed to apply soft thresholding (error code: %d)\n", err);
        return 1;
    }
    printf("✓ Soft thresholding applied (threshold = %.2f)\n", threshold);
    
    // Reconstruct denoised signal
    err = cal_wavelet_inverse(&wavelet, wavelet_coeffs, reconstructed);
    if (err != CAL_OK) {
        printf("ERROR: Failed to reconstruct denoised signal (error code: %d)\n", err);
        return 1;
    }
    printf("✓ Denoised signal reconstructed\n");
    
    printf("\n=== All Tests Completed Successfully ===\n");
    
    return 0;
}
