/**
 * @file cal_fft.c
 * @brief Fast Fourier Transform (FFT) algorithm implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_fft.h"
#include "cal_config.h"
#include "cal_math.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

/**
 * @brief Check if a number is a power of 2
 */
bool cal_is_power_of_2(uint32_t n) {
    return (n > 0) && ((n & (n - 1)) == 0);
}

/**
 * @brief Compute log base 2 of a power of 2
 */
uint32_t cal_log2(uint32_t n) {
    uint32_t log = 0;
    while (n > 1) {
        n >>= 1;
        log++;
    }
    return log;
}

/**
 * @brief Compute bit-reversed index
 * 
 * @param[in] index Original index
 * @param[in] bits Number of bits
 * @return Bit-reversed index
 */
static uint32_t bit_reverse_index(uint32_t index, uint32_t bits) {
    uint32_t reversed = 0;
    for (uint32_t i = 0; i < bits; i++) {
        reversed = (reversed << 1) | (index & 1);
        index >>= 1;
    }
    return reversed;
}

/**
 * @brief Initialize FFT configuration
 */
cal_error_t cal_fft_init(cal_fft_config_t* config, uint32_t size) {
    /* Parameter validation */
    if (config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (size == 0 || !cal_is_power_of_2(size)) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Initialize configuration */
    config->size = size;
    
    /* Allocate twiddle factors */
    config->twiddle = (cal_complex_t*)malloc(size * sizeof(cal_complex_t));
    if (config->twiddle == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Allocate bit-reversal indices */
    config->bit_reverse = (uint32_t*)malloc(size * sizeof(uint32_t));
    if (config->bit_reverse == NULL) {
        free(config->twiddle);
        config->twiddle = NULL;
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Pre-compute twiddle factors: W_N^k = e^(-2πik/N) = cos(2πk/N) - i*sin(2πk/N) */
    for (uint32_t k = 0; k < size; k++) {
        #ifdef CAL_USE_DOUBLE_PRECISION
            cal_real_t angle = -CAL_2PI * k / size;
            config->twiddle[k].real = cos(angle);
            config->twiddle[k].imag = sin(angle);
        #else
            cal_real_t angle = (cal_real_t)(-CAL_2PI * k / size);
            config->twiddle[k].real = cosf(angle);
            config->twiddle[k].imag = sinf(angle);
        #endif
    }
    
    /* Pre-compute bit-reversal indices */
    uint32_t bits = cal_log2(size);
    for (uint32_t i = 0; i < size; i++) {
        config->bit_reverse[i] = bit_reverse_index(i, bits);
    }
    
    return CAL_OK;
}

/**
 * @brief Deinitialize FFT configuration
 */
cal_error_t cal_fft_deinit(cal_fft_config_t* config) {
    if (config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->twiddle != NULL) {
        free(config->twiddle);
        config->twiddle = NULL;
    }
    
    if (config->bit_reverse != NULL) {
        free(config->bit_reverse);
        config->bit_reverse = NULL;
    }
    
    config->size = 0;
    
    return CAL_OK;
}

/**
 * @brief Perform bit-reversal permutation
 */
cal_error_t cal_fft_bit_reverse(const cal_fft_config_t* config, cal_complex_t* data) {
    /* Parameter validation */
    if (config == NULL || data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->bit_reverse == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Perform bit-reversal permutation */
    for (uint32_t i = 0; i < config->size; i++) {
        uint32_t j = config->bit_reverse[i];
        if (i < j) {
            /* Swap data[i] and data[j] */
            cal_complex_t temp = data[i];
            data[i] = data[j];
            data[j] = temp;
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Complex multiplication: result = a * b
 */
static inline void complex_multiply(const cal_complex_t* a, const cal_complex_t* b, cal_complex_t* result) {
    cal_real_t real = a->real * b->real - a->imag * b->imag;
    cal_real_t imag = a->real * b->imag + a->imag * b->real;
    result->real = real;
    result->imag = imag;
}

/**
 * @brief Perform forward FFT (time domain to frequency domain)
 */
cal_error_t cal_fft_forward(const cal_fft_config_t* config, cal_complex_t* data) {
    /* Parameter validation */
    if (config == NULL || data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->twiddle == NULL || config->bit_reverse == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    uint32_t N = config->size;
    
    /* Step 1: Bit-reversal permutation */
    cal_error_t err = cal_fft_bit_reverse(config, data);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 2: Cooley-Tukey FFT algorithm (decimation-in-time) */
    /* Iterate over stages */
    for (uint32_t stage = 1; stage <= cal_log2(N); stage++) {
        uint32_t m = 1 << stage;  /* 2^stage: size of DFT at this stage */
        uint32_t m_half = m >> 1;  /* m/2 */
        
        /* Iterate over groups */
        for (uint32_t k = 0; k < N; k += m) {
            /* Iterate over butterflies in this group */
            for (uint32_t j = 0; j < m_half; j++) {
                /* Twiddle factor index */
                uint32_t twiddle_idx = (j * N) / m;
                
                /* Butterfly computation */
                uint32_t idx_even = k + j;
                uint32_t idx_odd = k + j + m_half;
                
                /* t = W * data[odd] */
                cal_complex_t t;
                complex_multiply(&config->twiddle[twiddle_idx], &data[idx_odd], &t);
                
                /* u = data[even] */
                cal_complex_t u = data[idx_even];
                
                /* data[even] = u + t */
                data[idx_even].real = u.real + t.real;
                data[idx_even].imag = u.imag + t.imag;
                
                /* data[odd] = u - t */
                data[idx_odd].real = u.real - t.real;
                data[idx_odd].imag = u.imag - t.imag;
            }
        }
    }
    
    return CAL_OK;
}

/**
 * @brief Perform inverse FFT (frequency domain to time domain)
 */
cal_error_t cal_fft_inverse(const cal_fft_config_t* config, cal_complex_t* data) {
    /* Parameter validation */
    if (config == NULL || data == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->twiddle == NULL || config->bit_reverse == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    uint32_t N = config->size;
    
    /* Step 1: Conjugate the input */
    for (uint32_t i = 0; i < N; i++) {
        data[i].imag = -data[i].imag;
    }
    
    /* Step 2: Perform forward FFT */
    cal_error_t err = cal_fft_forward(config, data);
    if (err != CAL_OK) {
        return err;
    }
    
    /* Step 3: Conjugate the output and scale by 1/N */
    cal_real_t scale = (cal_real_t)1.0 / N;
    for (uint32_t i = 0; i < N; i++) {
        data[i].real *= scale;
        data[i].imag = -data[i].imag * scale;
    }
    
    return CAL_OK;
}
