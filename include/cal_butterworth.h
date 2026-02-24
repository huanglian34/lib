/**
 * @file cal_butterworth.h
 * @brief Butterworth filter implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements a Butterworth low-pass filter, which provides
 * maximally flat frequency response in the passband. The Butterworth filter
 * is characterized by having no ripple in the passband and a smooth roll-off.
 * 
 * The filter is implemented using cascaded second-order sections (biquads)
 * for numerical stability. Higher-order filters are decomposed into multiple
 * second-order stages.
 * 
 * Supported orders: 1, 2, 3, 4, 5, 6, 7, 8
 * 
 * Transfer function (continuous, nth-order):
 *   H(s) = ωc^n / (s^n + b_{n-1}·s^{n-1} + ... + b_1·s + ωc^n)
 * 
 * where ωc = 2π·fc is the cutoff angular frequency (-3dB point).
 * 
 * Discrete-time implementation using bilinear transform (Tustin method).
 */

#ifndef CAL_BUTTERWORTH_H
#define CAL_BUTTERWORTH_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Maximum supported filter order */
#define CAL_BUTTERWORTH_MAX_ORDER 8

/** Maximum number of biquad sections (order/2, rounded up) */
#define CAL_BUTTERWORTH_MAX_SECTIONS 4

/**
 * @brief Biquad section structure
 * 
 * Represents a single second-order section (biquad) in the filter cascade.
 */
typedef struct {
    cal_real_t b0;  /**< Feedforward coefficient 0 */
    cal_real_t b1;  /**< Feedforward coefficient 1 */
    cal_real_t b2;  /**< Feedforward coefficient 2 */
    cal_real_t a1;  /**< Feedback coefficient 1 */
    cal_real_t a2;  /**< Feedback coefficient 2 */
    
    cal_real_t x1;  /**< Input history x[k-1] */
    cal_real_t x2;  /**< Input history x[k-2] */
    cal_real_t y1;  /**< Output history y[k-1] */
    cal_real_t y2;  /**< Output history y[k-2] */
} cal_butterworth_biquad_t;

/**
 * @brief Butterworth filter configuration
 */
typedef struct {
    uint32_t order;           /**< Filter order (1-8) */
    cal_real_t cutoff_freq;   /**< Cutoff frequency in Hz (-3dB point) */
    cal_real_t sample_freq;   /**< Sampling frequency in Hz */
} cal_butterworth_config_t;

/**
 * @brief Butterworth filter state
 */
typedef struct {
    uint32_t order;                                           /**< Filter order */
    uint32_t num_sections;                                    /**< Number of biquad sections */
    cal_butterworth_biquad_t sections[CAL_BUTTERWORTH_MAX_SECTIONS]; /**< Biquad sections */
    bool initialized;                                         /**< Initialization flag */
} cal_butterworth_t;

/**
 * @brief Initialize Butterworth filter
 * 
 * Calculates the biquad coefficients for each section using the bilinear
 * transform. The filter is decomposed into cascaded second-order sections
 * for numerical stability.
 * 
 * @param filter Pointer to filter instance
 * @param config Pointer to filter configuration
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_butterworth_init(cal_butterworth_t* filter, 
                                  const cal_butterworth_config_t* config);

/**
 * @brief Execute Butterworth filter
 * 
 * Applies the filter by cascading the input through all biquad sections.
 * 
 * @param filter Pointer to filter instance
 * @param input Input signal value
 * @param output Pointer to store filtered output
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_butterworth_execute(cal_butterworth_t* filter, 
                                     cal_real_t input, 
                                     cal_real_t* output);

/**
 * @brief Reset Butterworth filter state
 * 
 * Clears the filter history in all biquad sections.
 * 
 * @param filter Pointer to filter instance
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_butterworth_reset(cal_butterworth_t* filter);

/**
 * @brief Set cutoff frequency of the filter
 * 
 * Recalculates all biquad coefficients with the new cutoff frequency.
 * 
 * @param filter Pointer to filter instance
 * @param cutoff_freq New cutoff frequency in Hz
 * @param sample_freq Sampling frequency in Hz
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_butterworth_set_cutoff(cal_butterworth_t* filter,
                                        cal_real_t cutoff_freq,
                                        cal_real_t sample_freq);

#ifdef __cplusplus
}
#endif

#endif /* CAL_BUTTERWORTH_H */
