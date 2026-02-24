/**
 * @file cal_error.c
 * @brief Error handling implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_error.h"

const char* cal_error_string(cal_error_t error) {
    switch (error) {
        case CAL_OK:
            return "Success";
        case CAL_ERROR_NULL_POINTER:
            return "Null pointer error";
        case CAL_ERROR_INVALID_PARAM:
            return "Invalid parameter";
        case CAL_ERROR_OUT_OF_RANGE:
            return "Parameter out of range";
        case CAL_ERROR_DIVISION_BY_ZERO:
            return "Division by zero";
        case CAL_ERROR_MATRIX_DIMENSION:
            return "Matrix dimension mismatch";
        case CAL_ERROR_SINGULAR_MATRIX:
            return "Singular matrix";
        case CAL_ERROR_NOT_CONVERGED:
            return "Algorithm did not converge";
        case CAL_ERROR_OVERFLOW:
            return "Numerical overflow";
        case CAL_ERROR_UNDERFLOW:
            return "Numerical underflow";
        case CAL_ERROR_NOT_IMPLEMENTED:
            return "Feature not implemented";
        default:
            return "Unknown error";
    }
}
