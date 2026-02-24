/**
 * @file cal_median_filter.c
 * @brief Median filter implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_median_filter.h"
#include "cal_config.h"
#include <stdlib.h>
#include <string.h>

/**
 * @brief Helper function to sort an array using insertion sort
 * 
 * Insertion sort is efficient for small arrays (typical median filter windows).
 * Time complexity: O(n^2), but very fast for n < 20.
 * 
 * @param arr Array to sort
 * @param n Number of elements
 */
static void insertion_sort(cal_real_t* arr, uint32_t n) {
    for (uint32_t i = 1; i < n; i++) {
        cal_real_t key = arr[i];
        int32_t j = (int32_t)i - 1;
        
        // Move elements greater than key one position ahead
        while (j >= 0 && arr[j] > key) {
            arr[j + 1] = arr[j];
            j--;
        }
        arr[j + 1] = key;
    }
}

cal_error_t cal_median_filter_init(cal_median_filter_t* mf, 
                                    const cal_median_filter_config_t* config) {
    // Parameter validation
    if (mf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Validate window size (must be at least 1)
    if (config->window_size == 0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Allocate circular buffer
    mf->buffer = (cal_real_t*)malloc(config->window_size * sizeof(cal_real_t));
    if (mf->buffer == NULL) {
        return CAL_ERROR_INVALID_PARAM;  // Memory allocation failed
    }
    
    // Allocate sorting buffer
    mf->sorted = (cal_real_t*)malloc(config->window_size * sizeof(cal_real_t));
    if (mf->sorted == NULL) {
        free(mf->buffer);
        mf->buffer = NULL;
        return CAL_ERROR_INVALID_PARAM;  // Memory allocation failed
    }
    
    // Initialize buffers to zero
    memset(mf->buffer, 0, config->window_size * sizeof(cal_real_t));
    memset(mf->sorted, 0, config->window_size * sizeof(cal_real_t));
    
    // Initialize state
    mf->window_size = config->window_size;
    mf->index = 0;
    mf->count = 0;
    mf->initialized = true;
    
    return CAL_OK;
}

cal_error_t cal_median_filter_execute(cal_median_filter_t* mf, 
                                       cal_real_t input, 
                                       cal_real_t* output) {
    // Parameter validation
    if (mf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (!mf->initialized || mf->buffer == NULL || mf->sorted == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Add the new sample to the buffer
    mf->buffer[mf->index] = input;
    
    // Update count (saturate at window_size)
    if (mf->count < mf->window_size) {
        mf->count++;
    }
    
    // Advance circular buffer index
    mf->index++;
    if (mf->index >= mf->window_size) {
        mf->index = 0;
    }
    
    // Copy current samples to sorting buffer
    memcpy(mf->sorted, mf->buffer, mf->count * sizeof(cal_real_t));
    
    // Sort the samples
    insertion_sort(mf->sorted, mf->count);
    
    // Find median
    if (mf->count % 2 == 1) {
        // Odd number of samples: return middle element
        *output = mf->sorted[mf->count / 2];
    } else {
        // Even number of samples: return average of two middle elements
        uint32_t mid = mf->count / 2;
        *output = (mf->sorted[mid - 1] + mf->sorted[mid]) / (cal_real_t)2.0;
    }
    
    return CAL_OK;
}

cal_error_t cal_median_filter_reset(cal_median_filter_t* mf) {
    // Parameter validation
    if (mf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (!mf->initialized || mf->buffer == NULL || mf->sorted == NULL) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    // Clear buffers
    memset(mf->buffer, 0, mf->window_size * sizeof(cal_real_t));
    memset(mf->sorted, 0, mf->window_size * sizeof(cal_real_t));
    
    // Reset state
    mf->index = 0;
    mf->count = 0;
    
    return CAL_OK;
}

cal_error_t cal_median_filter_destroy(cal_median_filter_t* mf) {
    // Parameter validation
    if (mf == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    // Free buffers if allocated
    if (mf->buffer != NULL) {
        free(mf->buffer);
        mf->buffer = NULL;
    }
    
    if (mf->sorted != NULL) {
        free(mf->sorted);
        mf->sorted = NULL;
    }
    
    // Reset state
    mf->window_size = 0;
    mf->index = 0;
    mf->count = 0;
    mf->initialized = false;
    
    return CAL_OK;
}
