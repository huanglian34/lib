/* Unity Test Framework - Minimal Implementation
 * This is a minimal version for the project setup.
 */

#include "unity.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

UnityTestResults Unity = {0, 0, 0};
jmp_buf Unity_jmp_buf;

static const char* current_test_name = NULL;
static int test_failed = 0;

void UnityBegin(const char* filename) {
    Unity.tests_run = 0;
    Unity.tests_failed = 0;
    Unity.tests_ignored = 0;
    printf("\n=== Unity Test Run: %s ===\n", filename);
}

int UnityEnd(void) {
    printf("\n-----------------------\n");
    printf("%d Tests %d Failures %d Ignored\n",
           Unity.tests_run, Unity.tests_failed, Unity.tests_ignored);
    
    if (Unity.tests_failed == 0) {
        printf("OK\n");
        return 0;
    } else {
        printf("FAIL\n");
        return 1;
    }
}

void UnityFail(int line, const char* message) {
    printf("FAIL: %s:%d: %s\n", current_test_name, line, message);
    test_failed = 1;
    longjmp(Unity_jmp_buf, 1);
}

void UnityRunTest(void (*test_func)(void), const char* test_name, int line_num) {
    current_test_name = test_name;
    test_failed = 0;
    Unity.tests_run++;
    
    if (setjmp(Unity_jmp_buf) == 0) {
        test_func();
        if (!test_failed) {
            printf("PASS: %s\n", test_name);
        }
    }
    
    if (test_failed) {
        Unity.tests_failed++;
    }
}

void UnityAssertEqualNumber(int32_t expected, int32_t actual, int line) {
    if (expected != actual) {
        char msg[256];
        snprintf(msg, sizeof(msg), "Expected %d, got %d", expected, actual);
        UnityFail(line, msg);
    }
}

void UnityAssertFloatsWithin(float delta, float expected, float actual, int line) {
    float diff = fabsf(expected - actual);
    if (diff > delta) {
        char msg[256];
        snprintf(msg, sizeof(msg), "Expected %f +/- %f, got %f (diff: %f)",
                 expected, delta, actual, diff);
        UnityFail(line, msg);
    }
}

void UnityAssertDoublesWithin(double delta, double expected, double actual, int line) {
    double diff = fabs(expected - actual);
    if (diff > delta) {
        char msg[256];
        snprintf(msg, sizeof(msg), "Expected %lf +/- %lf, got %lf (diff: %lf)",
                 expected, delta, actual, diff);
        UnityFail(line, msg);
    }
}

void UnityAssertNull(void* pointer, int line) {
    if (pointer != NULL) {
        UnityFail(line, "Expected NULL pointer");
    }
}

void UnityAssertNotNull(void* pointer, int line) {
    if (pointer == NULL) {
        UnityFail(line, "Expected non-NULL pointer");
    }
}
