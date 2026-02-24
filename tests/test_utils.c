/**
 * @file test_utils.c
 * @brief Test utility functions implementation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "test_utils.h"
#include <stdlib.h>
#include <time.h>

void test_random_init(uint32_t seed) {
    srand(seed);
}

float test_random_float(float min, float max) {
    float scale = (float)rand() / (float)RAND_MAX;
    return min + scale * (max - min);
}

double test_random_double(double min, double max) {
    double scale = (double)rand() / (double)RAND_MAX;
    return min + scale * (max - min);
}

cal_abc_t test_generate_balanced_abc(void) {
    cal_abc_t result;
    result.a = test_random_float(-100.0f, 100.0f);
    result.b = test_random_float(-100.0f, 100.0f);
    result.c = -(result.a + result.b);  /* Ensure a + b + c = 0 */
    return result;
}
