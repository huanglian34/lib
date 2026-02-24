/**
 * @file cal_wavelet.h
 * @brief Wavelet Transform Algorithm
 * 
 * This module implements the Discrete Wavelet Transform (DWT) for signal processing.
 * The wavelet transform provides time-frequency analysis, which is useful for
 * signal compression, denoising, feature extraction, and transient detection.
 * 
 * This implementation uses the Haar wavelet (simplest wavelet) and provides
 * both forward and inverse transforms using the fast wavelet transform algorithm.
 */

#ifndef CAL_WAVELET_H
#define CAL_WAVELET_H

#include "cal_types.h"
#include "cal_error.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Wavelet type enumeration
 */
typedef enum {
    CAL_WAVELET_HAAR,        /**< Haar wavelet (simplest) */
    CAL_WAVELET_DB4,         /**< Daubechies 4 wavelet */
    CAL_WAVELET_DB6,         /**< Daubechies 6 wavelet */
} cal_wavelet_type_t;

/**
 * @brief Wavelet transform configuration structure
 */
typedef struct {
    cal_wavelet_type_t type; /**< Wavelet type */
    uint32_t size;           /**< Signal size (must be power of 2) */
    uint32_t levels;         /**< Number of decomposition levels */
    cal_real_t* work_buffer; /**< Work buffer (size elements) */
} cal_wavelet_config_t;

/**
 * @brief Wavelet transform instance structure
 */
typedef struct {
    cal_wavelet_type_t type; /**< Wavelet type */
    uint32_t size;           /**< Signal size */
    uint32_t levels;         /**< Number of decomposition levels */
    cal_real_t* work_buffer; /**< Work buffer */
    
    // Wavelet filter coefficients
    const cal_real_t* lowpass_decomp;  /**< Low-pass decomposition filter */
    const cal_real_t* highpass_decomp; /**< High-pass decomposition filter */
    const cal_real_t* lowpass_recon;   /**< Low-pass reconstruction filter */
    const cal_real_t* highpass_recon;  /**< High-pass reconstruction filter */
    uint32_t filter_length;            /**< Filter length */
} cal_wavelet_t;

/**
 * @brief Initialize wavelet transform
 * 
 * @param wavelet Pointer to wavelet transform instance
 * @param config Pointer to configuration structure
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_wavelet_init(cal_wavelet_t* wavelet, const cal_wavelet_config_t* config);

/**
 * @brief Perform forward wavelet transform (decomposition)
 * 
 * Decomposes the input signal into approximation and detail coefficients.
 * The output is organized as: [approx_N, detail_N, detail_N-1, ..., detail_1]
 * where N is the number of levels.
 * 
 * @param wavelet Pointer to wavelet transform instance
 * @param input Input signal
 * @param output Output wavelet coefficients (same size as input)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_wavelet_forward(cal_wavelet_t* wavelet,
                                 const cal_real_t* input,
                                 cal_real_t* output);

/**
 * @brief Perform inverse wavelet transform (reconstruction)
 * 
 * Reconstructs the signal from wavelet coefficients.
 * 
 * @param wavelet Pointer to wavelet transform instance
 * @param input Input wavelet coefficients
 * @param output Output reconstructed signal
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_wavelet_inverse(cal_wavelet_t* wavelet,
                                 const cal_real_t* input,
                                 cal_real_t* output);

/**
 * @brief Perform single-level wavelet decomposition
 * 
 * @param wavelet Pointer to wavelet transform instance
 * @param input Input signal
 * @param length Signal length
 * @param approx Output approximation coefficients (length/2)
 * @param detail Output detail coefficients (length/2)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_wavelet_decompose_level(cal_wavelet_t* wavelet,
                                         const cal_real_t* input,
                                         uint32_t length,
                                         cal_real_t* approx,
                                         cal_real_t* detail);

/**
 * @brief Perform single-level wavelet reconstruction
 * 
 * @param wavelet Pointer to wavelet transform instance
 * @param approx Input approximation coefficients (length/2)
 * @param detail Input detail coefficients (length/2)
 * @param length Output signal length
 * @param output Output reconstructed signal
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_wavelet_reconstruct_level(cal_wavelet_t* wavelet,
                                           const cal_real_t* approx,
                                           const cal_real_t* detail,
                                           uint32_t length,
                                           cal_real_t* output);

/**
 * @brief Apply soft thresholding to wavelet coefficients (for denoising)
 * 
 * @param coeffs Wavelet coefficients (modified in-place)
 * @param length Number of coefficients
 * @param threshold Threshold value
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_wavelet_soft_threshold(cal_real_t* coeffs,
                                        uint32_t length,
                                        cal_real_t threshold);

/**
 * @brief Apply hard thresholding to wavelet coefficients (for denoising)
 * 
 * @param coeffs Wavelet coefficients (modified in-place)
 * @param length Number of coefficients
 * @param threshold Threshold value
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_wavelet_hard_threshold(cal_real_t* coeffs,
                                        uint32_t length,
                                        cal_real_t threshold);

#ifdef __cplusplus
}
#endif

#endif // CAL_WAVELET_H
