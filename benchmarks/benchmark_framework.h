/**
 * @file benchmark_framework.h
 * @brief Performance benchmarking framework for Control Algorithms Library
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This framework provides tools for measuring execution time and CPU cycles
 * of algorithms, and generating performance reports.
 */

#ifndef BENCHMARK_FRAMEWORK_H
#define BENCHMARK_FRAMEWORK_H

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========== Configuration ========== */

/**
 * @brief Default number of iterations for benchmarks
 */
#define BENCHMARK_DEFAULT_ITERATIONS 10000

/**
 * @brief Maximum name length for benchmark tests
 */
#define BENCHMARK_MAX_NAME_LENGTH 64

/* ========== Data Structures ========== */

/**
 * @brief Timing result structure
 */
typedef struct {
    uint64_t total_cycles;      /**< Total CPU cycles */
    uint64_t total_time_us;     /**< Total time in microseconds */
    uint32_t iterations;        /**< Number of iterations */
    double avg_cycles;          /**< Average cycles per iteration */
    double avg_time_us;         /**< Average time per iteration (microseconds) */
    uint64_t min_cycles;        /**< Minimum cycles in a single iteration */
    uint64_t max_cycles;        /**< Maximum cycles in a single iteration */
    double std_dev_cycles;      /**< Standard deviation of cycles */
} benchmark_result_t;

/**
 * @brief Benchmark test structure
 */
typedef struct {
    char name[BENCHMARK_MAX_NAME_LENGTH];  /**< Test name */
    benchmark_result_t result;              /**< Test result */
    bool completed;                         /**< Whether test completed successfully */
} benchmark_test_t;

/**
 * @brief Benchmark report structure
 */
typedef struct {
    benchmark_test_t* tests;    /**< Array of benchmark tests */
    uint32_t num_tests;         /**< Number of tests */
    uint32_t capacity;          /**< Capacity of tests array */
} benchmark_report_t;

/* ========== Timing Functions ========== */

/**
 * @brief Get current timestamp in microseconds
 * @return Current timestamp in microseconds
 */
uint64_t benchmark_get_time_us(void);

/**
 * @brief Get current CPU cycle count (platform-specific)
 * @return Current CPU cycle count, or 0 if not available
 */
uint64_t benchmark_get_cycles(void);

/**
 * @brief Check if CPU cycle counting is available
 * @return true if cycle counting is available, false otherwise
 */
bool benchmark_cycles_available(void);

/* ========== Benchmark Execution ========== */

/**
 * @brief Initialize a benchmark result structure
 * @param result Pointer to result structure
 */
void benchmark_init_result(benchmark_result_t* result);

/**
 * @brief Start timing for a benchmark
 * @param start_time Pointer to store start time
 * @param start_cycles Pointer to store start cycles
 */
void benchmark_start(uint64_t* start_time, uint64_t* start_cycles);

/**
 * @brief Stop timing and update result
 * @param result Pointer to result structure
 * @param start_time Start time from benchmark_start
 * @param start_cycles Start cycles from benchmark_start
 */
void benchmark_stop(benchmark_result_t* result, uint64_t start_time, uint64_t start_cycles);

/**
 * @brief Calculate statistics for benchmark result
 * @param result Pointer to result structure
 * @param cycle_samples Array of cycle measurements
 * @param num_samples Number of samples
 */
void benchmark_calculate_stats(benchmark_result_t* result, const uint64_t* cycle_samples, uint32_t num_samples);

/* ========== Report Generation ========== */

/**
 * @brief Create a new benchmark report
 * @param initial_capacity Initial capacity for tests
 * @return Pointer to new report, or NULL on failure
 */
benchmark_report_t* benchmark_create_report(uint32_t initial_capacity);

/**
 * @brief Add a test result to the report
 * @param report Pointer to report
 * @param name Test name
 * @param result Test result
 * @return true on success, false on failure
 */
bool benchmark_add_test(benchmark_report_t* report, const char* name, const benchmark_result_t* result);

/**
 * @brief Print report to console
 * @param report Pointer to report
 */
void benchmark_print_report(const benchmark_report_t* report);

/**
 * @brief Save report to file
 * @param report Pointer to report
 * @param filename Output filename
 * @return true on success, false on failure
 */
bool benchmark_save_report(const benchmark_report_t* report, const char* filename);

/**
 * @brief Free report memory
 * @param report Pointer to report
 */
void benchmark_free_report(benchmark_report_t* report);

/* ========== Convenience Macros ========== */

/**
 * @brief Benchmark a code block with default iterations
 * 
 * Usage:
 * @code
 * benchmark_result_t result;
 * BENCHMARK_RUN(result, "My Test", BENCHMARK_DEFAULT_ITERATIONS, {
 *     // Code to benchmark
 *     my_function();
 * });
 * @endcode
 */
#define BENCHMARK_RUN(result, name, iterations, code_block) \
    do { \
        benchmark_init_result(&(result)); \
        (result).iterations = (iterations); \
        uint64_t* _cycle_samples = (uint64_t*)malloc((iterations) * sizeof(uint64_t)); \
        if (_cycle_samples) { \
            for (uint32_t _i = 0; _i < (iterations); _i++) { \
                uint64_t _start_time, _start_cycles; \
                benchmark_start(&_start_time, &_start_cycles); \
                code_block \
                uint64_t _end_time = benchmark_get_time_us(); \
                uint64_t _end_cycles = benchmark_get_cycles(); \
                (result).total_time_us += (_end_time - _start_time); \
                uint64_t _iter_cycles = (_end_cycles - _start_cycles); \
                (result).total_cycles += _iter_cycles; \
                _cycle_samples[_i] = _iter_cycles; \
            } \
            benchmark_calculate_stats(&(result), _cycle_samples, (iterations)); \
            free(_cycle_samples); \
        } \
    } while(0)

/**
 * @brief Simple benchmark macro without statistics
 * 
 * Usage:
 * @code
 * benchmark_result_t result;
 * BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
 *     my_function();
 * });
 * @endcode
 */
#define BENCHMARK_SIMPLE(result, iterations, code_block) \
    do { \
        benchmark_init_result(&(result)); \
        (result).iterations = (iterations); \
        uint64_t _start_time, _start_cycles; \
        benchmark_start(&_start_time, &_start_cycles); \
        for (uint32_t _i = 0; _i < (iterations); _i++) { \
            code_block \
        } \
        benchmark_stop(&(result), _start_time, _start_cycles); \
    } while(0)

#ifdef __cplusplus
}
#endif

#endif /* BENCHMARK_FRAMEWORK_H */
