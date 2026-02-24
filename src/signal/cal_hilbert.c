/**
 * @file cal_hilbert.c
 * @brief Hilbert Transform Implementation
 */

#include "cal_hilbert.h"
#include "cal_fft.h"
#include "cal_math.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>

/**
 * @brief Initialize Hilbert transform
 */
cal_error_t cal_hilbert_init(cal_hilbert_t* hilbert, const cal_hilbert_config_t* config) {
    // Parameter validation
    if (hilbert == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->size == 0 || config->work_buffer == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Check if size is power of 2
    if ((config->size & (config->size - 1)) != 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    hilbert->size = config->size;
    hilbert->work_buffer = config->work_buffer;
    
    return CAL_OK;
}

/**
 * @brief Compute Hilbert transform of a real signal
 */
cal_error_t cal_hilbert_transform(cal_hilbert_t* hilbert, 
                                   const cal_real_t* input, 
                                   cal_real_t* output) {
    if (hilbert == NULL || input == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    uint32_t n = hilbert->size;
    
    // Initialize FFT configuration
    cal_fft_config_t fft_config;
    cal_error_t err = cal_fft_init(&fft_config, n);
    if (err != CAL_OK) {
        return err;
    }
    
    // Allocate complex buffer
    cal_complex_t* complex_data = (cal_complex_t*)hilbert->work_buffer;
    
    // Copy input to complex buffer
    for (uint32_t i = 0; i < n; i++) {
        complex_data[i].real = input[i];
        complex_data[i].imag = 0.0;
    }
    
    // Compute FFT
    err = cal_fft_forward(&fft_config, complex_data);
    if (err != CAL_OK) {
        cal_fft_deinit(&fft_config);
        return err;
    }
    
    // Apply Hilbert transform in frequency domain
    // H(f) = -j*sgn(f) * X(f)
    // For positive frequencies: multiply by -j (rotate -90 degrees)
    // For negative frequencies: multiply by +j (rotate +90 degrees)
    // DC and Nyquist: set to zero
    
    // DC component (index 0): set to zero
    complex_data[0].real = 0.0;
    complex_data[0].imag = 0.0;
    
    // Positive frequencies (indices 1 to n/2-1): multiply by -j
    // -j * (a + jb) = b - ja
    for (uint32_t i = 1; i < n/2; i++) {
        cal_real_t real = complex_data[i].real;
        cal_real_t imag = complex_data[i].imag;
        complex_data[i].real = imag;
        complex_data[i].imag = -real;
    }
    
    // Nyquist frequency (index n/2): set to zero
    if (n > 1) {
        complex_data[n/2].real = 0.0;
        complex_data[n/2].imag = 0.0;
    }
    
    // Negative frequencies (indices n/2+1 to n-1): multiply by +j
    // +j * (a + jb) = -b + ja
    for (uint32_t i = n/2 + 1; i < n; i++) {
        cal_real_t real = complex_data[i].real;
        cal_real_t imag = complex_data[i].imag;
        complex_data[i].real = -imag;
        complex_data[i].imag = real;
    }
    
    // Compute IFFT
    err = cal_fft_inverse(&fft_config, complex_data);
    if (err != CAL_OK) {
        cal_fft_deinit(&fft_config);
        return err;
    }
    
    // Extract real part as output
    for (uint32_t i = 0; i < n; i++) {
        output[i] = complex_data[i].real;
    }
    
    // Clean up
    cal_fft_deinit(&fft_config);
    
    return CAL_OK;
}

/**
 * @brief Compute analytic signal from real signal
 */
cal_error_t cal_hilbert_analytic_signal(cal_hilbert_t* hilbert,
                                         const cal_real_t* input,
                                         cal_real_t* real_output,
                                         cal_real_t* imag_output) {
    if (hilbert == NULL || input == NULL || real_output == NULL || imag_output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Real part is the original signal
    uint32_t n = hilbert->size;
    for (uint32_t i = 0; i < n; i++) {
        real_output[i] = input[i];
    }
    
    // Imaginary part is the Hilbert transform
    return cal_hilbert_transform(hilbert, input, imag_output);
}

/**
 * @brief Compute envelope of a signal using Hilbert transform
 */
cal_error_t cal_hilbert_envelope(cal_hilbert_t* hilbert,
                                  const cal_real_t* input,
                                  cal_real_t* envelope) {
    if (hilbert == NULL || input == NULL || envelope == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    uint32_t n = hilbert->size;
    cal_real_t* work = hilbert->work_buffer;
    
    // Compute Hilbert transform (stored in first half of work buffer)
    cal_error_t err = cal_hilbert_transform(hilbert, input, work);
    if (err != CAL_OK) {
        return err;
    }
    
    // Compute envelope: |z(t)| = sqrt(x(t)^2 + H{x(t)}^2)
    for (uint32_t i = 0; i < n; i++) {
        cal_real_t x = input[i];
        cal_real_t h = work[i];
        envelope[i] = cal_sqrt(x*x + h*h);
    }
    
    return CAL_OK;
}

/**
 * @brief Compute instantaneous phase of a signal
 */
cal_error_t cal_hilbert_instantaneous_phase(cal_hilbert_t* hilbert,
                                             const cal_real_t* input,
                                             cal_real_t* phase) {
    if (hilbert == NULL || input == NULL || phase == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    uint32_t n = hilbert->size;
    cal_real_t* work = hilbert->work_buffer;
    
    // Compute Hilbert transform
    cal_error_t err = cal_hilbert_transform(hilbert, input, work);
    if (err != CAL_OK) {
        return err;
    }
    
    // Compute instantaneous phase: phi(t) = atan2(H{x(t)}, x(t))
    for (uint32_t i = 0; i < n; i++) {
        phase[i] = cal_atan2(work[i], input[i]);
    }
    
    return CAL_OK;
}
