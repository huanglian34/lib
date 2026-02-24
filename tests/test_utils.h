/**
 * @file test_utils.h
 * @brief Test utility functions
 * @author Control Algorithms Library
 * @date 2024
 */

#ifndef TEST_UTILS_H
#define TEST_UTILS_H

#include "cal_types.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize random number generator with seed
 * @param seed Random seed
 */
void test_random_init(uint32_t seed);

/**
 * @brief Generate random float in range [min, max]
 * @param min Minimum value
 * @param max Maximum value
 * @return Random float value
 */
float test_random_float(float min, float max);

/**
 * @brief Generate random double in range [min, max]
 * @param min Minimum value
 * @param max Maximum value
 * @return Random double value
 */
double test_random_double(double min, double max);

/**
 * @brief Generate random balanced three-phase values (a + b + c = 0)
 * @return Random balanced abc values
 */
cal_abc_t test_generate_balanced_abc(void);

#ifdef __cplusplus
}
#endif

#endif /* TEST_UTILS_H */
