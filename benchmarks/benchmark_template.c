/**
 * @file benchmark_template.c
 * @brief Template for creating new benchmark tests
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This file serves as a template for creating new benchmark tests.
 * Copy this file and modify it to benchmark your algorithm.
 * 
 * Steps to create a new benchmark:
 * 1. Copy this file to benchmark_<algorithm_name>.c
 * 2. Include the header file for the algorithm you want to benchmark
 * 3. Implement the benchmark_<algorithm_name> function
 * 4. Update the main function to call your benchmark
 * 5. Add the new benchmark to CMakeLists.txt using add_benchmark()
 */

#include "benchmark_framework.h"
#include <stdio.h>
#include <stdlib.h>

/* Include algorithm headers here */
/* Example: #include "cal_clarke.h" */

/**
 * @brief Benchmark example algorithm
 * 
 * This is a template function showing how to benchmark an algorithm.
 * Replace this with your actual algorithm benchmark.
 * 
 * @param report Benchmark report to add results to
 */
void benchmark_example_algorithm(benchmark_report_t* report) {
    benchmark_result_t result;
    
    /* Setup test data */
    /* Example: Initialize input structures, allocate memory, etc. */
    
    /* Method 1: Using BENCHMARK_SIMPLE macro (no detailed statistics) */
    BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
        /* Call your algorithm here */
        /* Example: clarke_transform(&input, &output); */
    });
    
    /* Add result to report */
    benchmark_add_test(report, "Example Algorithm (Simple)", &result);
    
    /* Method 2: Using BENCHMARK_RUN macro (with statistics) */
    BENCHMARK_RUN(result, "Example Algorithm (Detailed)", BENCHMARK_DEFAULT_ITERATIONS, {
        /* Call your algorithm here */
        /* Example: clarke_transform(&input, &output); */
    });
    
    /* Add result to report */
    benchmark_add_test(report, "Example Algorithm (Detailed)", &result);
    
    /* Method 3: Manual timing (for more control) */
    benchmark_init_result(&result);
    result.iterations = BENCHMARK_DEFAULT_ITERATIONS;
    
    uint64_t* cycle_samples = (uint64_t*)malloc(BENCHMARK_DEFAULT_ITERATIONS * sizeof(uint64_t));
    if (cycle_samples) {
        for (uint32_t i = 0; i < BENCHMARK_DEFAULT_ITERATIONS; i++) {
            uint64_t start_time, start_cycles;
            benchmark_start(&start_time, &start_cycles);
            
            /* Call your algorithm here */
            /* Example: clarke_transform(&input, &output); */
            
            uint64_t end_time = benchmark_get_time_us();
            uint64_t end_cycles = benchmark_get_cycles();
            
            result.total_time_us += (end_time - start_time);
            uint64_t iter_cycles = (end_cycles - start_cycles);
            result.total_cycles += iter_cycles;
            cycle_samples[i] = iter_cycles;
        }
        
        benchmark_calculate_stats(&result, cycle_samples, BENCHMARK_DEFAULT_ITERATIONS);
        free(cycle_samples);
        
        /* Add result to report */
        benchmark_add_test(report, "Example Algorithm (Manual)", &result);
    }
    
    /* Cleanup test data */
    /* Example: Free allocated memory, etc. */
}

/**
 * @brief Benchmark with different input sizes
 * 
 * Example showing how to benchmark with varying input sizes
 * 
 * @param report Benchmark report to add results to
 */
void benchmark_varying_sizes(benchmark_report_t* report) {
    const uint32_t sizes[] = {10, 100, 1000, 10000};
    const uint32_t num_sizes = sizeof(sizes) / sizeof(sizes[0]);
    
    for (uint32_t i = 0; i < num_sizes; i++) {
        uint32_t size = sizes[i];
        benchmark_result_t result;
        
        /* Adjust iterations based on size (larger inputs need fewer iterations) */
        uint32_t iterations = BENCHMARK_DEFAULT_ITERATIONS / (size / 10 + 1);
        if (iterations < 100) iterations = 100;
        
        BENCHMARK_SIMPLE(result, iterations, {
            /* Call algorithm with specific size */
            /* Example: process_array(data, size); */
        });
        
        /* Create descriptive name with size */
        char test_name[BENCHMARK_MAX_NAME_LENGTH];
        snprintf(test_name, sizeof(test_name), "Algorithm (size=%u)", size);
        benchmark_add_test(report, test_name, &result);
    }
}

/**
 * @brief Compare C vs Assembly implementations
 * 
 * Example showing how to compare different implementations
 * 
 * @param report Benchmark report to add results to
 */
void benchmark_compare_implementations(benchmark_report_t* report) {
    benchmark_result_t result_c, result_asm;
    
    /* Benchmark C implementation */
    BENCHMARK_SIMPLE(result_c, BENCHMARK_DEFAULT_ITERATIONS, {
        /* Call C version */
        /* Example: algorithm_c(&input, &output); */
    });
    benchmark_add_test(report, "Algorithm (C version)", &result_c);
    
    /* Benchmark Assembly implementation */
    BENCHMARK_SIMPLE(result_asm, BENCHMARK_DEFAULT_ITERATIONS, {
        /* Call Assembly version */
        /* Example: algorithm_asm(&input, &output); */
    });
    benchmark_add_test(report, "Algorithm (ASM version)", &result_asm);
    
    /* Calculate speedup */
    if (result_c.avg_cycles > 0 && result_asm.avg_cycles > 0) {
        double speedup = result_c.avg_cycles / result_asm.avg_cycles;
        printf("Assembly speedup: %.2fx\n", speedup);
    }
}

/**
 * @brief Main benchmark program
 */
int main(int argc, char* argv[]) {
    printf("Control Algorithms Library - Benchmark Template\n");
    printf("================================================\n\n");
    
    /* Check if cycle counting is available */
    if (benchmark_cycles_available()) {
        printf("CPU cycle counting: Available\n");
    } else {
        printf("CPU cycle counting: Not available (using time-based measurements)\n");
    }
    printf("\n");
    
    /* Create benchmark report */
    benchmark_report_t* report = benchmark_create_report(10);
    if (report == NULL) {
        fprintf(stderr, "Error: Failed to create benchmark report\n");
        return 1;
    }
    
    /* Run benchmarks */
    printf("Running benchmarks...\n\n");
    
    /* Add your benchmark functions here */
    benchmark_example_algorithm(report);
    benchmark_varying_sizes(report);
    benchmark_compare_implementations(report);
    
    /* Print report to console */
    benchmark_print_report(report);
    
    /* Save report to file (optional) */
    const char* output_file = "benchmark_results.md";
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
    
    return 0;
}
