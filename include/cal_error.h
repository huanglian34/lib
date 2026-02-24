/**
 * @file cal_error.h
 * @brief Error code definitions for Control Algorithms Library
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef CAL_ERROR_H
#define CAL_ERROR_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Error code enumeration
 */
typedef enum {
    CAL_OK = 0,                     /**< Success */
    CAL_ERROR_NULL_POINTER,         /**< Null pointer error */
    CAL_ERROR_INVALID_PARAM,        /**< Invalid parameter */
    CAL_ERROR_OUT_OF_RANGE,         /**< Parameter out of range */
    CAL_ERROR_DIVISION_BY_ZERO,     /**< Division by zero */
    CAL_ERROR_MATRIX_DIMENSION,     /**< Matrix dimension mismatch */
    CAL_ERROR_SINGULAR_MATRIX,      /**< Singular matrix (not invertible) */
    CAL_ERROR_NOT_CONVERGED,        /**< Algorithm did not converge */
    CAL_ERROR_OVERFLOW,             /**< Numerical overflow */
    CAL_ERROR_UNDERFLOW,            /**< Numerical underflow */
    CAL_ERROR_NOT_IMPLEMENTED       /**< Feature not implemented */
} cal_error_t;

/**
 * @brief Get error message string
 * @param error Error code
 * @return Pointer to error message string
 */
const char* cal_error_string(cal_error_t error);

#ifdef __cplusplus
}
#endif

#endif /* CAL_ERROR_H */
