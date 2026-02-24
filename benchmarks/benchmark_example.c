/**
 * @file benchmark_example.c
 * @brief Example benchmark demonstrating the framework usage
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This example demonstrates how to use the benchmark framework
 * with a simple mathematical operation.
 */

#include "benchmark_framework.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

/**
 * @brief Simple function to benchmark - calculates square root
 */
static inline float simple_sqrt(float x) {
    return sqrtf(x);
}

/**
 * @brief Benchmark square root calculation
 */
void benchmark_sqrt_operation(benchmark_report_t* report) {
    benchmark_result_t result1;
    benchmark_result_t result2;
    float input;
    float output;
    uint64_t start_time, start_cycles;
    uint32_t i;
    
    input = 123.456f;
    
    /* Method 1: Simple benchmark */
    benchmark_init_result(&result1);
    result1.iterations = BENCHMARK_DEFAULT_ITERATIONS;
    benchmark_start(&start_time, &start_cycles);
    for (i = 0; i < BENCHMARK_DEFAULT_ITERATIONS; i++) {
        output = simple_sqrt(input);
    }
    benchmark_stop(&result1, start_time, start_cycles);
    benchmark_add_test(report, "Square Root (Simple)", &result1);
    
    /* Method 2: Manual timing with statistics */
    benchmark_init_result(&result2);
    result2.iterations = 1000;
    {
        uint64_t* cycle_samples = (uint64_t*)malloc(1000 * sizeof(uint64_t));
        if (cycle_samples) {
            for (i = 0; i < 1000; i++) {
                uint64_t s_time, s_cycles, e_time, e_cycles;
                benchmark_start(&s_time, &s_cycles);
                output = simple_sqrt(input);
                e_time = benchmark_get_time_us();
                e_cycles = benchmark_get_cycles();
                result2.total_time_us += (e_time - s_time);
                cycle_samples[i] = (e_cycles - s_cycles);
                result2.total_cycles += cycle_samples[i];
            }
            benchmark_calculate_stats(&result2, cycle_samples, 1000);
            free(cycle_samples);
        }
    }
    benchmark_add_test(report, "Square Root (Detailed)", &result2);
    
    /* Prevent compiler from optimizing away the calculation */
    (void)output;
}

/**
 * @brief Benchmark with varying input complexity
 */
void benchmark_varying_complexity(benchmark_report_t* report) {
    const uint32_t sizes[] = {10, 100, 1000, 10000};
    const uint32_t num_sizes = sizeof(sizes) / sizeof(sizes[0]);
    uint32_t i, j, k, size, iterations;
    benchmark_result_t result;
    float* data;
    char test_name[BENCHMARK_MAX_NAME_LENGTH];
    uint64_t start_time, start_cycles;
    
    for (i = 0; i < num_sizes; i++) {
        size = sizes[i];
        
        /* Allocate array */
        data = (float*)malloc(size * sizeof(float));
        if (data == NULL) continue;
        
        /* Initialize data */
        for (j = 0; j < size; j++) {
            data[j] = (float)j + 1.0f;
        }
        
        /* Adjust iterations based on size */
        iterations = BENCHMARK_DEFAULT_ITERATIONS / (size / 10 + 1);
        if (iterations < 100) iterations = 100;
        
        /* Benchmark array processing */
        benchmark_init_result(&result);
        result.iterations = iterations;
        benchmark_start(&start_time, &start_cycles);
        for (j = 0; j < iterations; j++) {
            float sum = 0.0f;
            for (k = 0; k < size; k++) {
                sum += simple_sqrt(data[k]);
            }
            /* Prevent optimization */
            if (sum < 0.0f) printf("Unexpected\n");
        }
        benchmark_stop(&result, start_time, start_cycles);
        
        /* Create descriptive name */
        snprintf(test_name, sizeof(test_name), "Array Processing (size=%u)", size);
        benchmark_add_test(report, test_name, &result);
        
        free(data);
    }
}

/**
 * @brief Demonstrate manual timing
 */
void benchmark_manual_timing(benchmark_report_t* report) {
    benchmark_result_t result;
    const uint32_t iterations = 1000;
    uint64_t* cycle_samples;
    float input;
    float output;
    uint32_t i;
    uint64_t start_time, start_cycles, end_time, end_cycles, iter_cycles;
    
    benchmark_init_result(&result);
    result.iterations = iterations;
    
    cycle_samples = (uint64_t*)malloc(iterations * sizeof(uint64_t));
    if (cycle_samples == NULL) {
        fprintf(stderr, "Failed to allocate memory for cycle samples\n");
        return;
    }
    
    input = 42.0f;
    
    for (i = 0; i < iterations; i++) {
        benchmark_start(&start_time, &start_cycles);
        
        /* Operation to benchmark */
        output = simple_sqrt(input);
        
        end_time = benchmark_get_time_us();
        end_cycles = benchmark_get_cycles();
        
        result.total_time_us += (end_time - start_time);
        iter_cycles = (end_cycles - start_cycles);
        result.total_cycles += iter_cycles;
        cycle_samples[i] = iter_cycles;
    }
    
    benchmark_calculate_stats(&result, cycle_samples, iterations);
    free(cycle_samples);
    
    benchmark_add_test(report, "Manual Timing Example", &result);
    
    /* Prevent optimization */
    (void)output;
}

/**
 * @brief Main function
 */
int main(int argc, char* argv[]) {
    benchmark_report_t* report;
    const char* output_file;
    
    printf("Control Algorithms Library - Benchmark Example\n");
    printf("===============================================\n\n");
    
    /* Check cycle counting availability */
    if (benchmark_cycles_available()) {
        printf("CPU cycle counting: Available\n");
    } else {
        printf("CPU cycle counting: Not available (using time-based measurements)\n");
    }
    printf("\n");
    
    /* Create benchmark report */
    report = benchmark_create_report(10);
    if (report == NULL) {
        fprintf(stderr, "Error: Failed to create benchmark report\n");
        return 1;
    }
    
    /* Run benchmarks */
    printf("Running benchmarks...\n\n");
    
    benchmark_sqrt_operation(report);
    benchmark_varying_complexity(report);
    benchmark_manual_timing(report);
    
    /* Print report to console */
    benchmark_print_report(report);
    
    /* Save report to file */
    output_file = "benchmark_example_results.md";
    if (argc > 1) {
        output_file = argv[1];
    }
    
    if (benchmark_save_report(report, output_file)) {
        printf("Report saved to: %s\n", output_file);
    } else {
        fprintf(stderr, "Warning: Failed to save report to file\n");
    }
    
    /* Cleanup */
    benchmark_free_report(report);
    
    printf("\nBenchmark completed successfully!\n");
    return 0;
}
