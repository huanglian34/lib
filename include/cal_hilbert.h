/**
 * @file cal_hilbert.h
 * @brief Hilbert Transform Algorithm
 * 
 * This module implements the Hilbert transform for signal processing.
 * The Hilbert transform is used to obtain the analytic signal representation,
 * which is useful for envelope detection, instantaneous frequency calculation,
 * and single-sideband modulation.
 * 
 * The implementation uses FFT-based method:
 * 1. Compute FFT of input signal
 * 2. Zero out negative frequencies and double positive frequencies
 * 3. Compute IFFT to get the Hilbert transform
 */

#ifndef CAL_HILBERT_H
#define CAL_HILBERT_H

#include "cal_types.h"
#include "cal_error.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Hilbert transform configuration structure
 */
typedef struct {
    uint32_t size;           /**< Signal size (must be power of 2) */
    cal_real_t* work_buffer; /**< Work buffer (size * 2 * sizeof(cal_real_t) for complex data) */
} cal_hilbert_config_t;

/**
 * @brief Hilbert transform instance structure
 */
typedef struct {
    uint32_t size;           /**< Signal size */
    cal_real_t* work_buffer; /**< Work buffer for FFT operations */
} cal_hilbert_t;

/**
 * @brief Initialize Hilbert transform
 * 
 * @param hilbert Pointer to Hilbert transform instance
 * @param config Pointer to configuration structure
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_hilbert_init(cal_hilbert_t* hilbert, const cal_hilbert_config_t* config);

/**
 * @brief Compute Hilbert transform of a real signal
 * 
 * The Hilbert transform shifts all frequency components by -90 degrees.
 * For a real signal x(t), the Hilbert transform H{x(t)} is the imaginary
 * part of the analytic signal z(t) = x(t) + j*H{x(t)}.
 * 
 * @param hilbert Pointer to Hilbert transform instance
 * @param input Input signal (real values)
 * @param output Output Hilbert transform (real values)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_hilbert_transform(cal_hilbert_t* hilbert, 
                                   const cal_real_t* input, 
                                   cal_real_t* output);

/**
 * @brief Compute analytic signal from real signal
 * 
 * The analytic signal is a complex signal z(t) = x(t) + j*H{x(t)},
 * where H{x(t)} is the Hilbert transform of x(t).
 * 
 * @param hilbert Pointer to Hilbert transform instance
 * @param input Input signal (real values)
 * @param real_output Output real part (same as input)
 * @param imag_output Output imaginary part (Hilbert transform)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_hilbert_analytic_signal(cal_hilbert_t* hilbert,
                                         const cal_real_t* input,
                                         cal_real_t* real_output,
                                         cal_real_t* imag_output);

/**
 * @brief Compute envelope of a signal using Hilbert transform
 * 
 * The envelope is computed as |z(t)| = sqrt(x(t)^2 + H{x(t)}^2)
 * 
 * @param hilbert Pointer to Hilbert transform instance
 * @param input Input signal (real values)
 * @param envelope Output envelope
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_hilbert_envelope(cal_hilbert_t* hilbert,
                                  const cal_real_t* input,
                                  cal_real_t* envelope);

/**
 * @brief Compute instantaneous phase of a signal
 * 
 * The instantaneous phase is computed as phi(t) = atan2(H{x(t)}, x(t))
 * 
 * @param hilbert Pointer to Hilbert transform instance
 * @param input Input signal (real values)
 * @param phase Output instantaneous phase (radians)
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_hilbert_instantaneous_phase(cal_hilbert_t* hilbert,
                                             const cal_real_t* input,
                                             cal_real_t* phase);

#ifdef __cplusplus
}
#endif

#endif // CAL_HILBERT_H
