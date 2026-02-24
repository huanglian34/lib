/**
 * @file cal_moving_average.h
 * @brief Moving average filter implementation
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module implements a moving average filter using a circular buffer.
 * The filter computes the average of the last N samples:
 * 
 *   y[k] = (1/N) * Σ(x[k-i]) for i = 0 to N-1
 * 
 * The implementation uses a circular buffer to efficiently store samples
 * and maintains a running sum for O(1) computation complexity.
 */

#ifndef CAL_MOVING_AVERAGE_H
#define CAL_MOVING_AVERAGE_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Moving average filter configuration
 */
typedef struct {
    uint32_t window_size;  /**< Number of samples to average (N) */
} cal_moving_average_config_t;

/**
 * @brief Moving average filter state
 */
typedef struct {
    cal_real_t* buffer;    /**< Circular buffer for storing samples */
    uint32_t window_size;  /**< Window size (number of samples) */
    uint32_t index;        /**< Current write index in circular buffer */
    uint32_t count;        /**< Number of samples accumulated (0 to window_size) */
    cal_real_t sum;        /**< Running sum of samples in buffer */
    bool initialized;      /**< Initialization flag */
} cal_moving_average_t;

/**
 * @brief Initialize moving average filter
 * 
 * Allocates memory for the circular buffer and initializes the filter state.
 * 
 * @param ma Pointer to filter instance
 * @param config Pointer to filter configuration
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_moving_average_init(cal_moving_average_t* ma, 
                                     const cal_moving_average_config_t* config);

/**
 * @brief Execute moving average filter
 * 
 * Adds a new sample to the circular buffer and computes the average.
 * During the initial fill phase (count < window_size), the average is
 * computed over the available samples.
 * 
 * @param ma Pointer to filter instance
 * @param input Input signal value
 * @param output Pointer to store filtered output
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_moving_average_execute(cal_moving_average_t* ma, 
                                        cal_real_t input, 
                                        cal_real_t* output);

/**
 * @brief Reset moving average filter state
 * 
 * Clears the circular buffer and resets the running sum.
 * 
 * @param ma Pointer to filter instance
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_moving_average_reset(cal_moving_average_t* ma);

/**
 * @brief Destroy moving average filter and free resources
 * 
 * Frees the memory allocated for the circular buffer.
 * 
 * @param ma Pointer to filter instance
 * @return CAL_OK on success, error code otherwise
 */
cal_error_t cal_moving_average_destroy(cal_moving_average_t* ma);

#ifdef __cplusplus
}
#endif

#endif /* CAL_MOVING_AVERAGE_H */
