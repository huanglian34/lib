/**
 * @file property_fft.c
 * @brief Property-based tests for FFT/IFFT
 * @author Control Algorithms Library
 * @date 2024
 * 
 * **Validates: Requirements 10.3.9**
 */

#include "unity.h"
#include "test_utils.h"
#include "cal_fft.h"
#include <math.h>
#include <stdlib.h>

#define PROPERTY_ITERATIONS 20
#define FFT_EPSILON 1e-4f

void setUp(void) {
    test_random_init(67890);
}

void tearDown(void) {
}

/**
 * Property 8: FFT Roundtrip Consistency
 * 
 * For any signal sequence of length 2^n, performing FFT to get frequency domain
 * representation, then performing IFFT should return the original signal
 * (each element error < threshold ε).
 * 
 * **Validates: Requirements 10.3.9**
 */
void test_property_fft_roundtrip_consistency(void) {
    uint32_t sizes[] = {16, 32, 64, 128};
    uint32_t num_sizes = sizeof(sizes) / sizeof(sizes[0]);
    
    for (uint32_t s = 0; s < num_sizes; s++) {
        uint32_t size = sizes[s];
        
        for (int iter = 0; iter < PROPERTY_ITERATIONS; iter++) {
            cal_complex_t* signal_original = (cal_complex_t*)malloc(size * sizeof(cal_complex_t));
            cal_complex_t* signal_work = (cal_complex_t*)malloc(size * sizeof(cal_complex_t));
            
            // Generate random signal
            for (uint32_t i = 0; i < size; i++) {
                signal_original[i].real = test_random_float(-100.0f, 100.0f);
                signal_original[i].imag = test_random_float(-100.0f, 100.0f);
                signal_work[i] = signal_original[i];
            }
            
            // Initialize FFT config
            cal_fft_config_t config;
            cal_error_t err = cal_fft_init(&config, size);
            TEST_ASSERT_EQUAL(CAL_OK, err);
            
            // Forward FFT
            err = cal_fft_forward(&config, signal_work);
            TEST_ASSERT_EQUAL(CAL_OK, err);
            
            // Inverse FFT
            err = cal_fft_inverse(&config, signal_work);
            TEST_ASSERT_EQUAL(CAL_OK, err);
            
            // Verify roundtrip
            for (uint32_t i = 0; i < size; i++) {
                TEST_ASSERT_FLOAT_WITHIN(FFT_EPSILON, signal_original[i].real, signal_work[i].real);
                TEST_ASSERT_FLOAT_WITHIN(FFT_EPSILON, signal_original[i].imag, signal_work[i].imag);
            }
            
            cal_fft_deinit(&config);
            free(signal_original);
            free(signal_work);
        }
    }
}

int main(void) {
    UnityBegin(__FILE__);
    RUN_TEST(test_property_fft_roundtrip_consistency);
    return UnityEnd();
}
