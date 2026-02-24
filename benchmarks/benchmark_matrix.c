/**
 * @file benchmark_matrix.c
 * @brief Benchmark tests for matrix operations
 * @author Control Algorithms Library
 * @date 2024
 */

#include "benchmark_framework.h"
#include "cal_matrix.h"
#include "cal_types.h"
#include <stdio.h>
#include <stdlib.h>

void benchmark_matrix_add(benchmark_report_t* report) {
    const uint32_t sizes[] = {3, 4, 8};
    const uint32_t num_sizes = sizeof(sizes) / sizeof(sizes[0]);
    uint32_t s, i, size, iterations;
    
    for (s = 0; s < num_sizes; s++) {
        benchmark_result_t result;
        cal_matrix_t a, b, c;
        char test_name[BENCHMARK_MAX_NAME_LENGTH];
        
        size = sizes[s];
        
        matrix_allocate(&a, size, size);
        matrix_allocate(&b, size, size);
        matrix_allocate(&c, size, size);
        
        for (i = 0; i < size * size; i++) {
            a.data[i] = 1.0f;
            b.data[i] = 2.0f;
        }
        
        iterations = BENCHMARK_DEFAULT_ITERATIONS / (size * size / 10 + 1);
        if (iterations < 1000) iterations = 1000;
        
        BENCHMARK_SIMPLE(result, iterations, {
            matrix_add(&a, &b, &c);
        });
        
        snprintf(test_name, sizeof(test_name), "Matrix Add (%ux%u)", size, size);
        benchmark_add_test(report, test_name, &result);
        
        matrix_free(&a);
        matrix_free(&b);
        matrix_free(&c);
    }
}

void benchmark_matrix_multiply(benchmark_report_t* report) {
    const uint32_t sizes[] = {3, 4, 8};
    const uint32_t num_sizes = sizeof(sizes) / sizeof(sizes[0]);
    uint32_t s, i, size, iterations;
    
    for (s = 0; s < num_sizes; s++) {
        benchmark_result_t result;
        cal_matrix_t a, b, c;
        char test_name[BENCHMARK_MAX_NAME_LENGTH];
        
        size = sizes[s];
        
        matrix_allocate(&a, size, size);
        matrix_allocate(&b, size, size);
        matrix_allocate(&c, size, size);
        
        for (i = 0; i < size * size; i++) {
            a.data[i] = 1.0f;
            b.data[i] = 2.0f;
        }
        
        iterations = BENCHMARK_DEFAULT_ITERATIONS / (size * size * size / 100 + 1);
        if (iterations < 100) iterations = 100;
        
        BENCHMARK_SIMPLE(result, iterations, {
            matrix_multiply(&a, &b, &c);
        });
        
        snprintf(test_name, sizeof(test_name), "Matrix Multiply (%ux%u)", size, size);
        benchmark_add_test(report, test_name, &result);
        
        matrix_free(&a);
        matrix_free(&b);
        matrix_free(&c);
    }
}

int main(int argc, char* argv[]) {
    benchmark_report_t* report;
    const char* output_file;
    
    printf("Control Algorithms Library - Matrix Operations Benchmarks\n");
    printf("==========================================================\n\n");
    
    if (benchmark_cycles_available()) {
        printf("CPU cycle counting: Available\n");
    } else {
        printf("CPU cycle counting: Not available\n");
    }
    printf("\n");
    
    report = benchmark_create_report(30);
    if (report == NULL) {
        fprintf(stderr, "Error: Failed to create benchmark report\n");
        return 1;
    }
    
    printf("Running benchmarks...\n\n");
    
    benchmark_matrix_add(report);
    benchmark_matrix_multiply(report);
    
    benchmark_print_report(report);
    
    output_file = "benchmark_matrix_results.md";
    if (argc > 1) {
        output_file = argv[1];
    }
    
    if (benchmark_save_report(report, output_file)) {
        printf("Report saved to: %s\n", output_file);
    }
    
    benchmark_free_report(report);
    return 0;
}
