/**
 * @file cal_cubic_spline.h
 * @brief Cubic spline interpolation for Control Algorithms Library
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This module provides cubic spline interpolation functionality:
 * - Natural cubic spline (zero second derivatives at endpoints)
 * - Tridiagonal matrix solver (Thomas algorithm)
 * - Spline coefficient calculation
 * - Spline evaluation at arbitrary points
 * 
 * Cubic spline interpolation creates a smooth curve through a set of data points
 * by constructing piecewise cubic polynomials with continuous first and second derivatives.
 */

#ifndef CAL_CUBIC_SPLINE_H
#define CAL_CUBIC_SPLINE_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Cubic spline coefficients structure
 * 
 * For each interval [x_i, x_{i+1}], the spline is defined as:
 * S_i(x) = a_i + b_i*(x - x_i) + c_i*(x - x_i)^2 + d_i*(x - x_i)^3
 * 
 * where:
 * - a_i = y_i (function value at x_i)
 * - b_i, c_i, d_i are computed coefficients
 */
typedef struct {
    cal_real_t* a;  /**< Coefficient a (n points) */
    cal_real_t* b;  /**< Coefficient b (n-1 intervals) */
    cal_real_t* c;  /**< Coefficient c (n points) */
    cal_real_t* d;  /**< Coefficient d (n-1 intervals) */
    cal_real_t* x;  /**< X coordinates (n points) */
    uint32_t n;     /**< Number of data points */
} cal_cubic_spline_t;

/**
 * @brief Solve tridiagonal matrix system using Thomas algorithm
 * 
 * Solves the system A*x = d where A is a tridiagonal matrix:
 * 
 * [b0 c0  0  0 ...  0 ] [x0]   [d0]
 * [a1 b1 c1  0 ...  0 ] [x1]   [d1]
 * [ 0 a2 b2 c2 ...  0 ] [x2] = [d2]
 * [... ... ... ... ...] [..]   [..]
 * [ 0  0  0 ... an bn ] [xn]   [dn]
 * 
 * The Thomas algorithm is an efficient O(n) method for solving tridiagonal systems.
 * 
 * Algorithm:
 * 1. Forward elimination: modify coefficients to create upper triangular form
 * 2. Back substitution: solve for x from bottom to top
 * 
 * @param[in] a Lower diagonal (size n-1, a[0] is not used)
 * @param[in] b Main diagonal (size n)
 * @param[in] c Upper diagonal (size n-1, c[n-1] is not used)
 * @param[in] d Right-hand side vector (size n)
 * @param[out] x Solution vector (size n, must be pre-allocated)
 * @param[in] n System size
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 10.4.3
 * @note The input arrays a, b, c, d are not modified
 * @note Time complexity: O(n)
 * @note Space complexity: O(n) for temporary storage
 */
cal_error_t cal_tridiagonal_solve(const cal_real_t* a, const cal_real_t* b, const cal_real_t* c,
                                   const cal_real_t* d, cal_real_t* x, uint32_t n);

/**
 * @brief Initialize cubic spline coefficients from data points
 * 
 * Computes the coefficients for natural cubic spline interpolation.
 * Natural spline has zero second derivatives at the endpoints.
 * 
 * The algorithm:
 * 1. Set up tridiagonal system for second derivatives (c coefficients)
 * 2. Solve tridiagonal system using Thomas algorithm
 * 3. Compute b and d coefficients from c coefficients
 * 
 * @param[in,out] spline Spline structure (must have allocated arrays)
 * @param[in] x X coordinates (size n, must be strictly increasing)
 * @param[in] y Y coordinates (size n)
 * @param[in] n Number of data points (must be >= 2)
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 10.4.3
 * @note The spline structure must have pre-allocated arrays of correct sizes:
 *       - a, c, x: size n
 *       - b, d: size n-1
 * @note X coordinates must be strictly increasing: x[i] < x[i+1]
 * @note Time complexity: O(n)
 */
cal_error_t cal_cubic_spline_init(cal_cubic_spline_t* spline, const cal_real_t* x,
                                   const cal_real_t* y, uint32_t n);

/**
 * @brief Evaluate cubic spline at a given point
 * 
 * Evaluates the spline S(x) at the given x coordinate.
 * 
 * Algorithm:
 * 1. Find the interval [x_i, x_{i+1}] containing x using binary search
 * 2. Evaluate the cubic polynomial for that interval:
 *    S_i(x) = a_i + b_i*h + c_i*h^2 + d_i*h^3
 *    where h = x - x_i
 * 
 * @param[in] spline Initialized spline structure
 * @param[in] x X coordinate to evaluate at
 * @param[out] y Interpolated value at x
 * @return CAL_OK on success, error code otherwise
 * 
 * @note Requirements: 10.4.3, 10.4.7
 * @note If x is outside the data range, the function extrapolates using
 *       the first or last spline segment
 * @note Time complexity: O(log n) for binary search + O(1) for evaluation
 */
cal_error_t cal_cubic_spline_eval(const cal_cubic_spline_t* spline, cal_real_t x, cal_real_t* y);

/**
 * @brief Free memory allocated for cubic spline
 * 
 * Frees the internal arrays of the spline structure.
 * After calling this function, the spline structure should not be used
 * unless re-initialized.
 * 
 * @param[in,out] spline Spline structure to free
 * @return CAL_OK on success, error code otherwise
 * 
 * @note This function sets all pointers to NULL after freeing
 */
cal_error_t cal_cubic_spline_free(cal_cubic_spline_t* spline);

#ifdef __cplusplus
}
#endif

#endif /* CAL_CUBIC_SPLINE_H */
