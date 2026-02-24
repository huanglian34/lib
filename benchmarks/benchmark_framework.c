/**
 * @file benchmark_framework.c
 * @brief Implementation of performance benchmarking framework
 * @author Control Algorithms Library
 * @date 2024
 */

#include "benchmark_framework.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>

/* Platform-specific includes */
#ifdef _WIN32
    #include <windows.h>
#endif

/* Platform-specific includes for cycle counting */
#if defined(__ARM_ARCH_7M__) || defined(__ARM_ARCH_7EM__)
    /* ARM Cortex-M: Use DWT cycle counter */
    #define ARM_CORTEX_M
    #include <stdint.h>
    
    /* DWT (Data Watchpoint and Trace) registers */
    #define DWT_CONTROL             (*(volatile uint32_t*)0xE0001000)
    #define DWT_CYCCNT              (*(volatile uint32_t*)0xE0001004)
    #define DWT_CONTROL_CYCCNTENA   (1 << 0)
    
    static bool dwt_initialized = false;
    
    static void dwt_init(void) {
        if (!dwt_initialized) {
            DWT_CONTROL |= DWT_CONTROL_CYCCNTENA;
            dwt_initialized = true;
        }
    }
#elif defined(__x86_64__) || defined(__i386__)
    /* x86/x64: Use RDTSC instruction */
    #define X86_RDTSC
    #include <x86intrin.h>
#elif defined(__aarch64__)
    /* ARM64: Use PMCCNTR_EL0 */
    #define ARM64_PMU
    #include <stdint.h>
#endif

/* ========== Timing Functions ========== */

uint64_t benchmark_get_time_us(void) {
#ifdef _WIN32
    /* Windows: Use QueryPerformanceCounter */
    LARGE_INTEGER frequency, counter;
    QueryPerformanceFrequency(&frequency);
    QueryPerformanceCounter(&counter);
    return (uint64_t)((counter.QuadPart * 1000000) / frequency.QuadPart);
#else
    /* POSIX: Use clock_gettime */
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)(ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000ULL);
#endif
}

uint64_t benchmark_get_cycles(void) {
#ifdef ARM_CORTEX_M
    dwt_init();
    return (uint64_t)DWT_CYCCNT;
#elif defined(X86_RDTSC)
    return __rdtsc();
#elif defined(ARM64_PMU)
    uint64_t val;
    asm volatile("mrs %0, pmccntr_el0" : "=r"(val));
    return val;
#else
    /* Cycle counting not available, return 0 */
    return 0;
#endif
}

bool benchmark_cycles_available(void) {
#if defined(ARM_CORTEX_M) || defined(X86_RDTSC) || defined(ARM64_PMU)
    return true;
#else
    return false;
#endif
}

/* ========== Benchmark Execution ========== */

void benchmark_init_result(benchmark_result_t* result) {
    if (result == NULL) {
        return;
    }
    
    memset(result, 0, sizeof(benchmark_result_t));
    result->min_cycles = UINT64_MAX;
    result->max_cycles = 0;
}

void benchmark_start(uint64_t* start_time, uint64_t* start_cycles) {
    if (start_time) {
        *start_time = benchmark_get_time_us();
    }
    if (start_cycles) {
        *start_cycles = benchmark_get_cycles();
    }
}

void benchmark_stop(benchmark_result_t* result, uint64_t start_time, uint64_t start_cycles) {
    if (result == NULL) {
        return;
    }
    
    uint64_t end_time = benchmark_get_time_us();
    uint64_t end_cycles = benchmark_get_cycles();
    
    result->total_time_us = end_time - start_time;
    result->total_cycles = end_cycles - start_cycles;
    
    if (result->iterations > 0) {
        result->avg_time_us = (double)result->total_time_us / result->iterations;
        result->avg_cycles = (double)result->total_cycles / result->iterations;
    }
}

void benchmark_calculate_stats(benchmark_result_t* result, const uint64_t* cycle_samples, uint32_t num_samples) {
    if (result == NULL || cycle_samples == NULL || num_samples == 0) {
        return;
    }
    
    /* Calculate min, max, and average */
    uint64_t min_val = UINT64_MAX;
    uint64_t max_val = 0;
    uint64_t sum = 0;
    
    for (uint32_t i = 0; i < num_samples; i++) {
        uint64_t val = cycle_samples[i];
        if (val < min_val) min_val = val;
        if (val > max_val) max_val = val;
        sum += val;
    }
    
    result->min_cycles = min_val;
    result->max_cycles = max_val;
    result->avg_cycles = (double)sum / num_samples;
    result->avg_time_us = (double)result->total_time_us / num_samples;
    
    /* Calculate standard deviation */
    double variance = 0.0;
    for (uint32_t i = 0; i < num_samples; i++) {
        double diff = (double)cycle_samples[i] - result->avg_cycles;
        variance += diff * diff;
    }
    variance /= num_samples;
    result->std_dev_cycles = sqrt(variance);
}

/* ========== Report Generation ========== */

benchmark_report_t* benchmark_create_report(uint32_t initial_capacity) {
    if (initial_capacity == 0) {
        initial_capacity = 10;
    }
    
    benchmark_report_t* report = (benchmark_report_t*)malloc(sizeof(benchmark_report_t));
    if (report == NULL) {
        return NULL;
    }
    
    report->tests = (benchmark_test_t*)malloc(initial_capacity * sizeof(benchmark_test_t));
    if (report->tests == NULL) {
        free(report);
        return NULL;
    }
    
    report->num_tests = 0;
    report->capacity = initial_capacity;
    
    return report;
}

bool benchmark_add_test(benchmark_report_t* report, const char* name, const benchmark_result_t* result) {
    if (report == NULL || name == NULL || result == NULL) {
        return false;
    }
    
    /* Expand capacity if needed */
    if (report->num_tests >= report->capacity) {
        uint32_t new_capacity = report->capacity * 2;
        benchmark_test_t* new_tests = (benchmark_test_t*)realloc(
            report->tests, 
            new_capacity * sizeof(benchmark_test_t)
        );
        if (new_tests == NULL) {
            return false;
        }
        report->tests = new_tests;
        report->capacity = new_capacity;
    }
    
    /* Add test */
    benchmark_test_t* test = &report->tests[report->num_tests];
    strncpy(test->name, name, BENCHMARK_MAX_NAME_LENGTH - 1);
    test->name[BENCHMARK_MAX_NAME_LENGTH - 1] = '\0';
    test->result = *result;
    test->completed = true;
    
    report->num_tests++;
    return true;
}

void benchmark_print_report(const benchmark_report_t* report) {
    if (report == NULL) {
        return;
    }
    
    printf("\n");
    printf("================================================================================\n");
    printf("                        BENCHMARK PERFORMANCE REPORT                           \n");
    printf("================================================================================\n");
    printf("\n");
    
    bool cycles_available = benchmark_cycles_available();
    
    if (cycles_available) {
        printf("%-40s %12s %12s %12s %12s\n", 
               "Test Name", "Avg Cycles", "Min Cycles", "Max Cycles", "Std Dev");
        printf("--------------------------------------------------------------------------------\n");
    } else {
        printf("%-40s %15s %15s\n", 
               "Test Name", "Avg Time (us)", "Total Time (us)");
        printf("--------------------------------------------------------------------------------\n");
    }
    
    for (uint32_t i = 0; i < report->num_tests; i++) {
        const benchmark_test_t* test = &report->tests[i];
        if (!test->completed) {
            continue;
        }
        
        if (cycles_available) {
            printf("%-40s %12.2f %12llu %12llu %12.2f\n",
                   test->name,
                   test->result.avg_cycles,
                   (unsigned long long)test->result.min_cycles,
                   (unsigned long long)test->result.max_cycles,
                   test->result.std_dev_cycles);
        } else {
            printf("%-40s %15.3f %15llu\n",
                   test->name,
                   test->result.avg_time_us,
                   (unsigned long long)test->result.total_time_us);
        }
    }
    
    printf("================================================================================\n");
    printf("Total tests: %u\n", report->num_tests);
    printf("================================================================================\n");
    printf("\n");
}

bool benchmark_save_report(const benchmark_report_t* report, const char* filename) {
    if (report == NULL || filename == NULL) {
        return false;
    }
    
    FILE* file = fopen(filename, "w");
    if (file == NULL) {
        return false;
    }
    
    fprintf(file, "# Benchmark Performance Report\n\n");
    
    bool cycles_available = benchmark_cycles_available();
    
    if (cycles_available) {
        fprintf(file, "| Test Name | Iterations | Avg Cycles | Min Cycles | Max Cycles | Std Dev | Avg Time (us) |\n");
        fprintf(file, "|-----------|------------|------------|------------|------------|---------|---------------|\n");
    } else {
        fprintf(file, "| Test Name | Iterations | Avg Time (us) | Total Time (us) |\n");
        fprintf(file, "|-----------|------------|---------------|------------------|\n");
    }
    
    for (uint32_t i = 0; i < report->num_tests; i++) {
        const benchmark_test_t* test = &report->tests[i];
        if (!test->completed) {
            continue;
        }
        
        if (cycles_available) {
            fprintf(file, "| %s | %u | %.2f | %llu | %llu | %.2f | %.3f |\n",
                    test->name,
                    test->result.iterations,
                    test->result.avg_cycles,
                    (unsigned long long)test->result.min_cycles,
                    (unsigned long long)test->result.max_cycles,
                    test->result.std_dev_cycles,
                    test->result.avg_time_us);
        } else {
            fprintf(file, "| %s | %u | %.3f | %llu |\n",
                    test->name,
                    test->result.iterations,
                    test->result.avg_time_us,
                    (unsigned long long)test->result.total_time_us);
        }
    }
    
    fprintf(file, "\n---\n");
    fprintf(file, "Total tests: %u\n", report->num_tests);
    
    fclose(file);
    return true;
}

void benchmark_free_report(benchmark_report_t* report) {
    if (report == NULL) {
        return;
    }
    
    if (report->tests != NULL) {
        free(report->tests);
    }
    
    free(report);
}
