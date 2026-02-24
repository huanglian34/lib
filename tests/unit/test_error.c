/**
 * @file test_error.c
 * @brief Unit tests for error handling
 * @author Control Algorithms Library
 * @date 2024
 */

#include "unity.h"
#include "cal_error.h"
#include <string.h>

void setUp(void) {
    /* Setup before each test */
}

void tearDown(void) {
    /* Cleanup after each test */
}

void test_error_string_ok(void) {
    const char* msg = cal_error_string(CAL_OK);
    TEST_ASSERT_NOT_NULL(msg);
    TEST_ASSERT_TRUE(strlen(msg) > 0);
}

void test_error_string_null_pointer(void) {
    const char* msg = cal_error_string(CAL_ERROR_NULL_POINTER);
    TEST_ASSERT_NOT_NULL(msg);
    TEST_ASSERT_TRUE(strstr(msg, "pointer") != NULL || strstr(msg, "Null") != NULL);
}

void test_error_string_invalid_param(void) {
    const char* msg = cal_error_string(CAL_ERROR_INVALID_PARAM);
    TEST_ASSERT_NOT_NULL(msg);
    TEST_ASSERT_TRUE(strlen(msg) > 0);
}

void test_error_string_division_by_zero(void) {
    const char* msg = cal_error_string(CAL_ERROR_DIVISION_BY_ZERO);
    TEST_ASSERT_NOT_NULL(msg);
    TEST_ASSERT_TRUE(strstr(msg, "zero") != NULL || strstr(msg, "Division") != NULL);
}

void test_error_string_all_codes(void) {
    /* Test that all error codes return non-NULL strings */
    for (int i = CAL_OK; i <= CAL_ERROR_NOT_IMPLEMENTED; i++) {
        const char* msg = cal_error_string((cal_error_t)i);
        TEST_ASSERT_NOT_NULL(msg);
        TEST_ASSERT_TRUE(strlen(msg) > 0);
    }
}

int main(void) {
    UnityBegin("test_error.c");
    
    RUN_TEST(test_error_string_ok);
    RUN_TEST(test_error_string_null_pointer);
    RUN_TEST(test_error_string_invalid_param);
    RUN_TEST(test_error_string_division_by_zero);
    RUN_TEST(test_error_string_all_codes);
    
    return UnityEnd();
}
