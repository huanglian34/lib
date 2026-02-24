/**
 * @file cal_cubic_spline.c
 * @brief Cubic spline interpolation implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "cal_cubic_spline.h"
#include "cal_config.h"
#include "cal_math.h"
#include <stddef.h>
#include <stdlib.h>
#include <math.h>

/**
 * @brief Solve tridiagonal matrix system using Thomas algorithm
 * 
 * Solves A*x = d where A is tridiagonal.
 * Uses forward elimination followed by back substitution.
 */
cal_error_t cal_tridiagonal_solve(const cal_real_t* a, const cal_real_t* b, const cal_real_t* c,
                                   const cal_real_t* d, cal_real_t* x, uint32_t n) {
    /* Parameter validation */
    if (a == NULL || b == NULL || c == NULL || d == NULL || x == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (n < 2) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    const cal_real_t epsilon = (cal_real_t)1e-10;
    
    /* Allocate temporary arrays for modified coefficients */
    cal_real_t* c_prime = (cal_real_t*)malloc(n * sizeof(cal_real_t));
    cal_real_t* d_prime = (cal_real_t*)malloc(n * sizeof(cal_real_t));
    
    if (c_prime == NULL || d_prime == NULL) {
        free(c_prime);
        free(d_prime);
        return CAL_ERROR_OUT_OF_RANGE;  /* Memory allocation failed */
    }
    
    /* Forward elimination */
    /* First row: c'[0] = c[0] / b[0], d'[0] = d[0] / b[0] */
    if (CAL_ABS(b[0]) < epsilon) {
        free(c_prime);
        free(d_prime);
        return CAL_ERROR_DIVISION_BY_ZERO;
    }
    
    c_prime[0] = c[0] / b[0];
    d_prime[0] = d[0] / b[0];
    
    /* Rows 1 to n-1 */
    for (uint32_t i = 1; i < n; i++) {
        cal_real_t denominator = b[i] - a[i] * c_prime[i - 1];
        
        if (CAL_ABS(denominator) < epsilon) {
            free(c_prime);
            free(d_prime);
            return CAL_ERROR_DIVISION_BY_ZERO;
        }
        
        if (i < n - 1) {
            c_prime[i] = c[i] / denominator;
        }
        
        d_prime[i] = (d[i] - a[i] * d_prime[i - 1]) / denominator;
    }
    
    /* Back substitution */
    /* Last element */
    x[n - 1] = d_prime[n - 1];
    
    /* Elements n-2 down to 0 */
    for (int32_t i = (int32_t)n - 2; i >= 0; i--) {
        x[i] = d_prime[i] - c_prime[i] * x[i + 1];
    }
    
    /* Free temporary arrays */
    free(c_prime);
    free(d_prime);
    
    return CAL_OK;
}

/**
 * @brief Initialize cubic spline coefficients from data points
 * 
 * Computes natural cubic spline coefficients.
 * Natural spline: S''(x_0) = S''(x_{n-1}) = 0
 */
cal_error_t cal_cubic_spline_init(cal_cubic_spline_t* spline, const cal_real_t* x,
                                   const cal_real_t* y, uint32_t n) {
    /* Parameter validation */
    if (spline == NULL || x == NULL || y == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (spline->a == NULL || spline->b == NULL || spline->c == NULL || 
        spline->d == NULL || spline->x == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (n < 2) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Verify x coordinates are strictly increasing */
    for (uint32_t i = 0; i < n - 1; i++) {
        if (x[i] >= x[i + 1]) {
            return CAL_ERROR_INVALID_PARAM;
        }
    }
    
    spline->n = n;
    
    /* Copy x and y values */
    for (uint32_t i = 0; i < n; i++) {
        spline->x[i] = x[i];
        spline->a[i] = y[i];  /* a_i = y_i */
    }
    
    /* Special case: only 2 points (linear interpolation) */
    if (n == 2) {
        cal_real_t h = x[1] - x[0];
        spline->b[0] = (y[1] - y[0]) / h;
        spline->c[0] = (cal_real_t)0.0;
        spline->c[1] = (cal_real_t)0.0;
        spline->d[0] = (cal_real_t)0.0;
        return CAL_OK;
    }
    
    /* Allocate temporary arrays for tridiagonal system */
    cal_real_t* h = (cal_real_t*)malloc((n - 1) * sizeof(cal_real_t));
    cal_real_t* alpha = (cal_real_t*)malloc(n * sizeof(cal_real_t));
    cal_real_t* l = (cal_real_t*)malloc(n * sizeof(cal_real_t));
    cal_real_t* mu = (cal_real_t*)malloc(n * sizeof(cal_real_t));
    cal_real_t* z = (cal_real_t*)malloc(n * sizeof(cal_real_t));
    
    if (h == NULL || alpha == NULL || l == NULL || mu == NULL || z == NULL) {
        free(h);
        free(alpha);
        free(l);
        free(mu);
        free(z);
        return CAL_ERROR_OUT_OF_RANGE;
    }
    
    /* Compute h[i] = x[i+1] - x[i] */
    for (uint32_t i = 0; i < n - 1; i++) {
        h[i] = x[i + 1] - x[i];
    }
    
    /* Compute alpha[i] for the tridiagonal system */
    /* alpha[i] = (3/h[i])*(a[i+1] - a[i]) - (3/h[i-1])*(a[i] - a[i-1]) */
    alpha[0] = (cal_real_t)0.0;  /* Natural spline boundary condition */
    for (uint32_t i = 1; i < n - 1; i++) {
        alpha[i] = ((cal_real_t)3.0 / h[i]) * (spline->a[i + 1] - spline->a[i]) -
                   ((cal_real_t)3.0 / h[i - 1]) * (spline->a[i] - spline->a[i - 1]);
    }
    alpha[n - 1] = (cal_real_t)0.0;  /* Natural spline boundary condition */
    
    /* Solve tridiagonal system for c coefficients */
    /* The system is:
     * [1    0    0   ...  0  ] [c[0]  ]   [0      ]
     * [h[0] 2(h[0]+h[1]) h[1] ...  0  ] [c[1]  ]   [alpha[1]]
     * [0    h[1] 2(h[1]+h[2]) ...  0  ] [c[2]  ] = [alpha[2]]
     * [...  ...  ...    ...  ...     ] [...   ]   [...    ]
     * [0    0    0     ... 1         ] [c[n-1]]   [0      ]
     */
    
    /* Forward elimination (modified Thomas algorithm for natural spline) */
    l[0] = (cal_real_t)1.0;
    mu[0] = (cal_real_t)0.0;
    z[0] = (cal_real_t)0.0;
    
    for (uint32_t i = 1; i < n - 1; i++) {
        l[i] = (cal_real_t)2.0 * (h[i - 1] + h[i]) - h[i - 1] * mu[i - 1];
        mu[i] = h[i] / l[i];
        z[i] = (alpha[i] - h[i - 1] * z[i - 1]) / l[i];
    }
    
    l[n - 1] = (cal_real_t)1.0;
    z[n - 1] = (cal_real_t)0.0;
    spline->c[n - 1] = (cal_real_t)0.0;
    
    /* Back substitution */
    for (int32_t j = (int32_t)n - 2; j >= 0; j--) {
        spline->c[j] = z[j] - mu[j] * spline->c[j + 1];
    }
    
    /* Compute b and d coefficients */
    for (uint32_t i = 0; i < n - 1; i++) {
        /* b[i] = (a[i+1] - a[i])/h[i] - h[i]*(c[i+1] + 2*c[i])/3 */
        spline->b[i] = (spline->a[i + 1] - spline->a[i]) / h[i] -
                       h[i] * (spline->c[i + 1] + (cal_real_t)2.0 * spline->c[i]) / (cal_real_t)3.0;
        
        /* d[i] = (c[i+1] - c[i]) / (3*h[i]) */
        spline->d[i] = (spline->c[i + 1] - spline->c[i]) / ((cal_real_t)3.0 * h[i]);
    }
    
    /* Free temporary arrays */
    free(h);
    free(alpha);
    free(l);
    free(mu);
    free(z);
    
    return CAL_OK;
}

/**
 * @brief Find interval containing x using binary search
 * 
 * Finds index i such that x[i] <= x_val < x[i+1]
 * 
 * @param[in] x Array of x coordinates (sorted)
 * @param[in] n Number of points
 * @param[in] x_val Value to search for
 * @return Index i of the interval, or n-2 if x_val >= x[n-1]
 */
static uint32_t find_interval(const cal_real_t* x, uint32_t n, cal_real_t x_val) {
    /* Handle boundary cases */
    if (x_val <= x[0]) {
        return 0;
    }
    if (x_val >= x[n - 1]) {
        return n - 2;
    }
    
    /* Binary search */
    uint32_t left = 0;
    uint32_t right = n - 1;
    
    while (right - left > 1) {
        uint32_t mid = (left + right) / 2;
        if (x_val < x[mid]) {
            right = mid;
        } else {
            left = mid;
        }
    }
    
    return left;
}

/**
 * @brief Evaluate cubic spline at a given point
 * 
 * Evaluates S(x) using the cubic polynomial for the appropriate interval.
 */
cal_error_t cal_cubic_spline_eval(const cal_cubic_spline_t* spline, cal_real_t x, cal_real_t* y) {
    /* Parameter validation */
    if (spline == NULL || y == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (spline->a == NULL || spline->b == NULL || spline->c == NULL || 
        spline->d == NULL || spline->x == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (spline->n < 2) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Find the interval containing x */
    uint32_t i = find_interval(spline->x, spline->n, x);
    
    /* Compute h = x - x[i] */
    cal_real_t h = x - spline->x[i];
    
    /* Evaluate cubic polynomial: S_i(x) = a_i + b_i*h + c_i*h^2 + d_i*h^3 */
    cal_real_t h2 = h * h;
    cal_real_t h3 = h2 * h;
    
    *y = spline->a[i] + spline->b[i] * h + spline->c[i] * h2 + spline->d[i] * h3;
    
    return CAL_OK;
}

/**
 * @brief Free memory allocated for cubic spline
 */
cal_error_t cal_cubic_spline_free(cal_cubic_spline_t* spline) {
    if (spline == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Free all allocated arrays */
    if (spline->a != NULL) {
        free(spline->a);
        spline->a = NULL;
    }
    
    if (spline->b != NULL) {
        free(spline->b);
        spline->b = NULL;
    }
    
    if (spline->c != NULL) {
        free(spline->c);
        spline->c = NULL;
    }
    
    if (spline->d != NULL) {
        free(spline->d);
        spline->d = NULL;
    }
    
    if (spline->x != NULL) {
        free(spline->x);
        spline->x = NULL;
    }
    
    spline->n = 0;
    
    return CAL_OK;
}
