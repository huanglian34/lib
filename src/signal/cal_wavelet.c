/**
 * @file cal_wavelet.c
 * @brief Wavelet Transform Implementation
 */

#include "cal_wavelet.h"
#include "cal_math.h"
#include <string.h>
#include <math.h>

// Haar wavelet filter coefficients
// For perfect reconstruction: h_recon[n] = h_decomp[L-1-n] and g_recon[n] = (-1)^n * h_decomp[n]
static const cal_real_t haar_lowpass_decomp[] = {0.7071067811865476, 0.7071067811865476};
static const cal_real_t haar_highpass_decomp[] = {0.7071067811865476, -0.7071067811865476};
static const cal_real_t haar_lowpass_recon[] = {0.7071067811865476, 0.7071067811865476};
static const cal_real_t haar_highpass_recon[] = {-0.7071067811865476, 0.7071067811865476};

// Daubechies 4 wavelet filter coefficients
static const cal_real_t db4_lowpass_decomp[] = {
    0.6830127, 1.1830127, 0.3169873, -0.1830127
};
static const cal_real_t db4_highpass_decomp[] = {
    -0.1830127, -0.3169873, 1.1830127, -0.6830127
};
static const cal_real_t db4_lowpass_recon[] = {
    -0.1830127, 0.3169873, 1.1830127, 0.6830127
};
static const cal_real_t db4_highpass_recon[] = {
    0.6830127, -1.1830127, 0.3169873, 0.1830127
};

// Daubechies 6 wavelet filter coefficients
static const cal_real_t db6_lowpass_decomp[] = {
    0.47046721, 1.14111692, 0.650365, -0.19093442, -0.12083221, 0.0498175
};
static const cal_real_t db6_highpass_decomp[] = {
    0.0498175, 0.12083221, -0.19093442, -0.650365, 1.14111692, -0.47046721
};
static const cal_real_t db6_lowpass_recon[] = {
    0.0498175, -0.12083221, -0.19093442, 0.650365, 1.14111692, 0.47046721
};
static const cal_real_t db6_highpass_recon[] = {
    0.47046721, -1.14111692, 0.650365, 0.19093442, -0.12083221, -0.0498175
};

/**
 * @brief Initialize wavelet transform
 */
cal_error_t cal_wavelet_init(cal_wavelet_t* wavelet, const cal_wavelet_config_t* config) {
    // Parameter validation
    if (wavelet == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->size == 0 || config->work_buffer == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Check if size is power of 2
    if ((config->size & (config->size - 1)) != 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Check if levels is valid
    uint32_t max_levels = 0;
    uint32_t temp = config->size;
    while (temp > 1) {
        max_levels++;
        temp >>= 1;
    }
    
    if (config->levels == 0 || config->levels > max_levels) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    wavelet->type = config->type;
    wavelet->size = config->size;
    wavelet->levels = config->levels;
    wavelet->work_buffer = config->work_buffer;
    
    // Set filter coefficients based on wavelet type
    switch (config->type) {
        case CAL_WAVELET_HAAR:
            wavelet->lowpass_decomp = haar_lowpass_decomp;
            wavelet->highpass_decomp = haar_highpass_decomp;
            wavelet->lowpass_recon = haar_lowpass_recon;
            wavelet->highpass_recon = haar_highpass_recon;
            wavelet->filter_length = 2;
            break;
            
        case CAL_WAVELET_DB4:
            wavelet->lowpass_decomp = db4_lowpass_decomp;
            wavelet->highpass_decomp = db4_highpass_decomp;
            wavelet->lowpass_recon = db4_lowpass_recon;
            wavelet->highpass_recon = db4_highpass_recon;
            wavelet->filter_length = 4;
            break;
            
        case CAL_WAVELET_DB6:
            wavelet->lowpass_decomp = db6_lowpass_decomp;
            wavelet->highpass_decomp = db6_highpass_decomp;
            wavelet->lowpass_recon = db6_lowpass_recon;
            wavelet->highpass_recon = db6_highpass_recon;
            wavelet->filter_length = 6;
            break;
            
        default:
            return CAL_ERROR_INVALID_PARAM;
    }
    
    return CAL_OK;
}

/**
 * @brief Perform single-level wavelet decomposition
 */
cal_error_t cal_wavelet_decompose_level(cal_wavelet_t* wavelet,
                                         const cal_real_t* input,
                                         uint32_t length,
                                         cal_real_t* approx,
                                         cal_real_t* detail) {
    if (wavelet == NULL || input == NULL || approx == NULL || detail == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (length < 2 || (length & 1) != 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    uint32_t half_length = length / 2;
    uint32_t filter_len = wavelet->filter_length;
    
    // Convolve with filters and downsample by 2
    for (uint32_t i = 0; i < half_length; i++) {
        cal_real_t sum_low = 0.0;
        cal_real_t sum_high = 0.0;
        
        for (uint32_t j = 0; j < filter_len; j++) {
            // Index for downsampling by 2: start at 2*i and apply filter
            int idx = (int)(2*i + j);
            
            // Periodic boundary conditions
            while (idx < 0) idx += length;
            while (idx >= (int)length) idx -= length;
            
            sum_low += input[idx] * wavelet->lowpass_decomp[j];
            sum_high += input[idx] * wavelet->highpass_decomp[j];
        }
        
        approx[i] = sum_low;
        detail[i] = sum_high;
    }
    
    return CAL_OK;
}

/**
 * @brief Perform single-level wavelet reconstruction
 */
cal_error_t cal_wavelet_reconstruct_level(cal_wavelet_t* wavelet,
                                           const cal_real_t* approx,
                                           const cal_real_t* detail,
                                           uint32_t length,
                                           cal_real_t* output) {
    if (wavelet == NULL || approx == NULL || detail == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (length < 2 || (length & 1) != 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    uint32_t half_length = length / 2;
    uint32_t filter_len = wavelet->filter_length;
    
    // Initialize output to zero
    for (uint32_t i = 0; i < length; i++) {
        output[i] = 0.0;
    }
    
    // Upsample and convolve with reconstruction filters
    // Upsampling by 2: insert zeros between samples
    for (uint32_t i = 0; i < half_length; i++) {
        for (uint32_t j = 0; j < filter_len; j++) {
            // Output index: 2*i is where upsampled coefficient goes
            // Filter is applied backwards from this position
            int idx = (int)(2*i) + (int)j;
            
            // Periodic boundary conditions
            while (idx < 0) idx += length;
            while (idx >= (int)length) idx -= length;
            
            output[idx] += approx[i] * wavelet->lowpass_recon[j];
            output[idx] += detail[i] * wavelet->highpass_recon[j];
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Perform forward wavelet transform (decomposition)
 */
cal_error_t cal_wavelet_forward(cal_wavelet_t* wavelet,
                                 const cal_real_t* input,
                                 cal_real_t* output) {
    if (wavelet == NULL || input == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    uint32_t n = wavelet->size;
    cal_real_t* work = wavelet->work_buffer;
    
    // Copy input to output
    for (uint32_t i = 0; i < n; i++) {
        output[i] = input[i];
    }
    
    // Perform multi-level decomposition
    uint32_t current_length = n;
    uint32_t detail_start = n / 2; // Where to store detail coefficients
    
    for (uint32_t level = 0; level < wavelet->levels; level++) {
        uint32_t half_length = current_length / 2;
        
        // Decompose current approximation (stored at beginning of output)
        cal_error_t err = cal_wavelet_decompose_level(wavelet, output, current_length,
                                                       work, work + half_length);
        if (err != CAL_OK) {
            return err;
        }
        
        // Copy approximation to beginning
        for (uint32_t i = 0; i < half_length; i++) {
            output[i] = work[i];
        }
        
        // Copy detail to appropriate position
        for (uint32_t i = 0; i < half_length; i++) {
            output[detail_start + i] = work[half_length + i];
        }
        
        // Update for next level
        current_length = half_length;
        detail_start = half_length;
    }
    
    return CAL_OK;
}

/**
 * @brief Perform inverse wavelet transform (reconstruction)
 */
cal_error_t cal_wavelet_inverse(cal_wavelet_t* wavelet,
                                 const cal_real_t* input,
                                 cal_real_t* output) {
    if (wavelet == NULL || input == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    uint32_t n = wavelet->size;
    cal_real_t* work = wavelet->work_buffer;
    
    // Copy input to work buffer
    for (uint32_t i = 0; i < n; i++) {
        work[i] = input[i];
    }
    
    // Perform multi-level reconstruction (reverse order)
    uint32_t current_length = n >> wavelet->levels;
    
    for (int level = wavelet->levels - 1; level >= 0; level--) {
        uint32_t half_length = current_length;
        current_length = half_length * 2;
        
        // Reconstruct from approximation (at start) and detail (at half_length)
        cal_error_t err = cal_wavelet_reconstruct_level(wavelet,
                                                         work,
                                                         work + half_length,
                                                         current_length,
                                                         output);
        if (err != CAL_OK) {
            return err;
        }
        
        // Copy result back to work buffer for next level
        for (uint32_t i = 0; i < current_length; i++) {
            work[i] = output[i];
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Apply soft thresholding to wavelet coefficients
 */
cal_error_t cal_wavelet_soft_threshold(cal_real_t* coeffs,
                                        uint32_t length,
                                        cal_real_t threshold) {
    if (coeffs == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (threshold < 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    for (uint32_t i = 0; i < length; i++) {
        cal_real_t val = coeffs[i];
        cal_real_t abs_val = cal_abs(val);
        
        if (abs_val <= threshold) {
            coeffs[i] = 0.0;
        } else {
            coeffs[i] = (val > 0.0) ? (val - threshold) : (val + threshold);
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Apply hard thresholding to wavelet coefficients
 */
cal_error_t cal_wavelet_hard_threshold(cal_real_t* coeffs,
                                        uint32_t length,
                                        cal_real_t threshold) {
    if (coeffs == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (threshold < 0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    for (uint32_t i = 0; i < length; i++) {
        if (cal_abs(coeffs[i]) <= threshold) {
            coeffs[i] = 0.0;
        }
    }
    
    return CAL_OK;
}
