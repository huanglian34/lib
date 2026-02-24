/**
 * @file benchmark_fft.c
 * @brief Benchmark tests for FFT algorithm
 * @author Control Algorithms Library
 * @date 2024
 */

#include "benchmark_framework.h"
#include "cal_fft.h"
#include "cal_types.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

void benchmark_fft_varying_sizes(benchmark_report_t* report) {
    const uint32_t sizes[] = {64, 128, 256, 512, 1024};
    const uint32_t num_sizes = sizeof(sizes) / sizeof(sizes[0]);
    uint32_t s, i, size, iterations;
    
    for (s = 0; s < num_sizes; s++) {
        benchmark_result_t result;
        cal_fft_t fft;
        cal_fft_config_t config;
        cal_complex_t* input;
        cal_complex_t* output;
        char test_name[BENCHMARK_MAX_NAME_LENGTH];
        cal_real_t t;
        
        size = sizes[s];
        config.size = size;
        
        if (fft_init(&fft, &config) != CAL_OK) {
            fprintf(stderr, "Error: Failed to initialize FFT (size=%u)\n", size);
            continue;
        }
        
        input = (cal_complex_t*)malloc(size * sizeof(cal_complex_t));
        output = (cal_complex_t*)malloc(size * sizeof(cal_complex_t));
        
        if (input == NULL || output == NULL) {
            fprintf(stderr, "Error: Failed to allocate FFT buffers (size=%u)\n", size);
            fft_free(&fft);
            free(input);
            free(output);
            continue;
        }
        
        for (i = 0; i < size; i++) {
            t = (cal_real_t)i / size;
            input[i].real = sinf(2.0f * CAL_PI * 5.0f * t);
            input[i].imag = 0.0f;
        }
        
        iterations = BENCHMARK_DEFAULT_ITERATIONS / (size / 64 + 1);
        if (iterations < 100) iterations = 100;
        
        BENCHMARK_SIMPLE(result, iterations, {
            fft_execute(&fft, input, output);
        });
        
        snprintf(test_name, sizeof(test_name), "FFT (N=%u)", size);
        benchmark_add_test(report, test_name, &result);
        
        fft_free(&fft);
        free(input);
        free(output);
    }
}

void benchmark_ifft_varying_sizes(benchmark_report_t* report) {
    const uint32_t sizes[] = {64, 128, 256, 512, 1024};
    const uint32_t num_sizes = sizeof(sizes) / sizeof(sizes[0]);
    uint32_t s, i, size, iterations;
    
    for (s = 0; s < num_sizes; s++) {
        benchmark_result_t result;
        cal_fft_t fft;
        cal_fft_config_t config;
        cal_complex_t* input;
        cal_complex_t* output;
        char test_name[BENCHMARK_MAX_NAME_LENGTH];
        
        size = sizes[s];
        config.size = size;
        
        if (fft_init(&fft, &config) != CAL_OK) {
            fprintf(stderr, "Error: Failed to initialize FFT (size=%u)\n", size);
            continue;
        }
        
        input = (cal_complex_t*)malloc(size * sizeof(cal_complex_t));
        output = (cal_complex_t*)malloc(size * sizeof(cal_complex_t));
        
        if (input == NULL || output == NULL) {
            fprintf(stderr, "Error: Failed to allocate FFT buffers (size=%u)\n", size);
            fft_free(&fft);
            free(input);
            free(output);
            continue;
        }
        
        for (i = 0; i < size; i++) {
            input[i].real = (i == 5) ? 1.0f : 0.0f;
            input[i].imag = 0.0f;
        }
        
        iterations = BENCHMARK_DEFAULT_ITERATIONS / (size / 64 + 1);
        if (iterations < 100) iterations = 100;
        
        BENCHMARK_SIMPLE(result, iterations, {
            ifft_execute(&fft, input, output);
        });
        
        snprintf(test_name, sizeof(test_name), "IFFT (N=%u)", size);
        benchmark_add_test(report, test_name, &result);
        
        fft_free(&fft);
        free(input);
        free(output);
    }
}

int main(int argc, char* argv[]) {
    benchmark_report_t* report;
    const char* output_file;
    
    printf("Control Algorithms Library - FFT Benchmarks\n");
    printf("============================================\n\n");
    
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
    
    benchmark_fft_varying_sizes(report);
    benchmark_ifft_varying_sizes(report);
    
    benchmark_print_report(report);
    
    output_file = "benchmark_fft_results.md";
    if (argc > 1) {
        output_file = argv[1];
    }
    
    if (benchmark_save_report(report, output_file)) {
        printf("Report saved to: %s\n", output_file);
    }
    
    benchmark_free_report(report);
    return 0;
}
