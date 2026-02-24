/* Unity Test Framework - Minimal Header
 * This is a minimal version for the project setup.
 * Full Unity framework should be downloaded from:
 * https://github.com/ThrowTheSwitch/Unity
 */

#ifndef UNITY_FRAMEWORK_H
#define UNITY_FRAMEWORK_H

#include <stdint.h>
#include <setjmp.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Unity Configuration */
#define UNITY_FLOAT_PRECISION 0.00001f
#define UNITY_DOUBLE_PRECISION 0.0000001

/* Test Result Structure */
typedef struct {
    uint32_t tests_run;
    uint32_t tests_failed;
    uint32_t tests_ignored;
} UnityTestResults;

/* Unity State */
extern UnityTestResults Unity;
extern jmp_buf Unity_jmp_buf;

/* Test Macros */
#define TEST_ASSERT(condition) \
    if (!(condition)) { UnityFail(__LINE__, "Assertion failed"); }

#define TEST_ASSERT_EQUAL(expected, actual) \
    UnityAssertEqualNumber((int32_t)(expected), (int32_t)(actual), __LINE__)

#define TEST_ASSERT_EQUAL_INT(expected, actual) \
    UnityAssertEqualNumber((int32_t)(expected), (int32_t)(actual), __LINE__)

#define TEST_ASSERT_EQUAL_UINT(expected, actual) \
    UnityAssertEqualNumber((int32_t)(expected), (int32_t)(actual), __LINE__)

#define TEST_ASSERT_FLOAT_WITHIN(delta, expected, actual) \
    UnityAssertFloatsWithin((float)(delta), (float)(expected), (float)(actual), __LINE__)

#define TEST_ASSERT_DOUBLE_WITHIN(delta, expected, actual) \
    UnityAssertDoublesWithin((double)(delta), (double)(expected), (double)(actual), __LINE__)

#define TEST_ASSERT_NULL(pointer) \
    UnityAssertNull((void*)(pointer), __LINE__)

#define TEST_ASSERT_NOT_NULL(pointer) \
    UnityAssertNotNull((void*)(pointer), __LINE__)

#define TEST_ASSERT_TRUE(condition) \
    TEST_ASSERT(condition)

#define TEST_ASSERT_FALSE(condition) \
    TEST_ASSERT(!(condition))

#define TEST_FAIL_MESSAGE(message) \
    UnityFail(__LINE__, message)

/* Test Runner Macros */
#define RUN_TEST(func) \
    UnityRunTest(func, #func, __LINE__)

/* Unity Functions */
void UnityBegin(const char* filename);
int UnityEnd(void);
void UnityFail(int line, const char* message);
void UnityRunTest(void (*test_func)(void), const char* test_name, int line_num);

void UnityAssertEqualNumber(int32_t expected, int32_t actual, int line);
void UnityAssertFloatsWithin(float delta, float expected, float actual, int line);
void UnityAssertDoublesWithin(double delta, double expected, double actual, int line);
void UnityAssertNull(void* pointer, int line);
void UnityAssertNotNull(void* pointer, int line);

#ifdef __cplusplus
}
#endif

#endif /* UNITY_FRAMEWORK_H */
