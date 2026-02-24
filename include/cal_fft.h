/**
 * @file cal_fft.h
 * @brief Fast Fourier Transform (FFT) algorithm implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements the Cooley-Tukey FFT algorithm for efficient
 * frequency domain analysis of signals. The implementation supports
 * power-of-2 length transforms.
 */

#ifndef CAL_FFT_H
#define CAL_FFT_H

#include "cal_types.h"
#include "cal_error.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Complex number structure
 */
typedef struct {
    cal_real_t real;  /**< Real part */
    cal_real_t imag;  /**< Imaginary part */
} cal_complex_t;

/**
 * @brief FFT configuration structure
 */
typedef struct {
    uint32_t size;           /**< FFT size (must be power of 2) */
    cal_complex_t* twiddle;  /**< Twiddle factors (pre-computed) */
    uint32_t* bit_reverse;   /**< Bit-reversal indices (pre-computed) */
} cal_fft_config_t;

/**
 * @brief Initialize FFT configuration
 * 
 * Allocates memory and pre-computes twiddle factors and bit-reversal indices
 * for the specified FFT size.
 * 
 * @param[out] config Pointer to FFT configuration structure
 * @param[in] size FFT size (must be power of 2)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note The caller must call cal_fft_deinit() to free allocated memory
 * @note Size must be a power of 2 (e.g., 64, 128, 256, 512, 1024, etc.)
 */
cal_error_t cal_fft_init(cal_fft_config_t* config, uint32_t size);

/**
 * @brief Deinitialize FFT configuration
 * 
 * Frees memory allocated by cal_fft_init().
 * 
 * @param[in,out] config Pointer to FFT configuration structure
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_fft_deinit(cal_fft_config_t* config);

/**
 * @brief Perform forward FFT (time domain to frequency domain)
 * 
 * Computes the FFT of the input signal using the Cooley-Tukey algorithm.
 * The input array is modified in-place.
 * 
 * @param[in] config Pointer to initialized FFT configuration
 * @param[in,out] data Input/output array of complex samples (size = config->size)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note The input array is modified in-place
 * @note The array must have length equal to config->size
 */
cal_error_t cal_fft_forward(const cal_fft_config_t* config, cal_complex_t* data);

/**
 * @brief Perform inverse FFT (frequency domain to time domain)
 * 
 * Computes the inverse FFT of the input spectrum using the Cooley-Tukey algorithm.
 * The input array is modified in-place and scaled by 1/N.
 * 
 * @param[in] config Pointer to initialized FFT configuration
 * @param[in,out] data Input/output array of complex samples (size = config->size)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note The input array is modified in-place
 * @note The array must have length equal to config->size
 * @note The output is scaled by 1/N to maintain proper normalization
 */
cal_error_t cal_fft_inverse(const cal_fft_config_t* config, cal_complex_t* data);

/**
 * @brief Perform bit-reversal permutation
 * 
 * Reorders the array elements according to bit-reversed indices.
 * This is a required step in the Cooley-Tukey FFT algorithm.
 * 
 * @param[in] config Pointer to initialized FFT configuration
 * @param[in,out] data Array to be reordered (size = config->size)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note This function is called internally by cal_fft_forward() and cal_fft_inverse()
 * @note Can be called separately if needed for custom FFT implementations
 */
cal_error_t cal_fft_bit_reverse(const cal_fft_config_t* config, cal_complex_t* data);

/**
 * @brief Check if a number is a power of 2
 * 
 * @param[in] n Number to check
 * @return true if n is a power of 2, false otherwise
 */
bool cal_is_power_of_2(uint32_t n);

/**
 * @brief Compute log base 2 of a power of 2
 * 
 * @param[in] n Number (must be power of 2)
 * @return log2(n)
 */
uint32_t cal_log2(uint32_t n);

#ifdef __cplusplus
}
#endif

#endif /* CAL_FFT_H */
