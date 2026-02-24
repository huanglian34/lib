/**
 * @file cal_median_filter.h
 * @brief Median filter implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements a median filter for signal processing.
 * The filter computes the median value of the last N samples:
 * 
 *   y[k] = median(x[k], x[k-1], ..., x[k-N+1])
 * 
 * The median filter is effective at removing impulse noise (salt-and-pepper noise)
 * while preserving edges in the signal. It is a non-linear filter that replaces
 * each sample with the median of neighboring samples.
 * 
 * Implementation uses a circular buffer to store samples and a sorting algorithm
 * to find the median value.
 */

#ifndef CAL_MEDIAN_FILTER_H
#define CAL_MEDIAN_FILTER_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Median filter configuration
 */
typedef struct {
    uint32_t window_size;  /**< Number of samples in the window (must be odd) */
} cal_median_filter_config_t;

/**
 * @brief Median filter state
 */
typedef struct {
    cal_real_t* buffer;    /**< Circular buffer for storing samples */
    cal_real_t* sorted;    /**< Temporary buffer for sorting */
    uint32_t window_size;  /**< Window size (number of samples) */
    uint32_t index;        /**< Current write index in circular buffer */
    uint32_t count;        /**< Number of samples accumulated (0 to window_size) */
    bool initialized;      /**< Initialization flag */
} cal_median_filter_t;

/**
 * @brief Initialize median filter
 * 
 * Allocates memory for the circular buffer and sorting buffer.
 * 
 * @param mf Pointer to filter instance
 * @param config Pointer to filter configuration
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_median_filter_init(cal_median_filter_t* mf, 
                                    const cal_median_filter_config_t* config);

/**
 * @brief Execute median filter
 * 
 * Adds a new sample to the circular buffer and computes the median.
 * During the initial fill phase (count < window_size), the median is
 * computed over the available samples.
 * 
 * @param mf Pointer to filter instance
 * @param input Input signal value
 * @param output Pointer to store filtered output
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_median_filter_execute(cal_median_filter_t* mf, 
                                       cal_real_t input, 
                                       cal_real_t* output);

/**
 * @brief Reset median filter state
 * 
 * Clears the circular buffer.
 * 
 * @param mf Pointer to filter instance
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_median_filter_reset(cal_median_filter_t* mf);

/**
 * @brief Destroy median filter and free resources
 * 
 * Frees the memory allocated for the buffers.
 * 
 * @param mf Pointer to filter instance
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_median_filter_destroy(cal_median_filter_t* mf);

#ifdef __cplusplus
}
#endif

#endif /* CAL_MEDIAN_FILTER_H */
