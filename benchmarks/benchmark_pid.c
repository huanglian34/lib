/**
 * @file benchmark_pid.c
 * @brief Benchmark tests for PID controllers
 * @author Control Algorithms Library
 * @date 2024
 */

#include "benchmark_framework.h"
#include "cal_pid.h"
#include "cal_types.h"
#include <stdio.h>
#include <stdlib.h>

void benchmark_position_pid(benchmark_report_t* report) {
    benchmark_result_t result;
    cal_pid_t pid;
    cal_pid_config_t config;
    cal_real_t setpoint, feedback, output;
    
    config.kp = 1.0f;
    config.ki = 0.1f;
    config.kd = 0.01f;
    config.integral_max = 100.0f;
    config.integral_min = -100.0f;
    config.output_max = 100.0f;
    config.output_min = -100.0f;
    config.sample_time = 0.001f;
    
    pid_init(&pid, &config);
    setpoint = 100.0f;
    feedback = 90.0f;
    
    BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
        pid_position_execute(&pid, setpoint, feedback, &output);
    });
    
    benchmark_add_test(report, "Position PID Controller", &result);
}

void benchmark_incremental_pid(benchmark_report_t* report) {
    benchmark_result_t result;
    cal_pid_t pid;
    cal_pid_config_t config;
    cal_real_t setpoint, feedback, output;
    
    config.kp = 1.0f;
    config.ki = 0.1f;
    config.kd = 0.01f;
    config.integral_max = 100.0f;
    config.integral_min = -100.0f;
    config.output_max = 100.0f;
    config.output_min = -100.0f;
    config.sample_time = 0.001f;
    
    pid_init(&pid, &config);
    setpoint = 100.0f;
    feedback = 90.0f;
    
    BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
        pid_incremental_execute(&pid, setpoint, feedback, &output);
    });
    
    benchmark_add_test(report, "Incremental PID Controller", &result);
}

int main(int argc, char* argv[]) {
    benchmark_report_t* report;
    const char* output_file;
    
    printf("Control Algorithms Library - PID Controller Benchmarks\n");
    printf("=======================================================\n\n");
    
    if (benchmark_cycles_available()) {
        printf("CPU cycle counting: Available\n");
    } else {
        printf("CPU cycle counting: Not available\n");
    }
    printf("\n");
    
    report = benchmark_create_report(20);
    if (report == NULL) {
        fprintf(stderr, "Error: Failed to create benchmark report\n");
        return 1;
    }
    
    printf("Running benchmarks...\n\n");
    
    benchmark_position_pid(report);
    benchmark_incremental_pid(report);
    
    benchmark_print_report(report);
    
    output_file = "benchmark_pid_results.md";
    if (argc > 1) {
        output_file = argv[1];
    }
    
    if (benchmark_save_report(report, output_file)) {
        printf("Report saved to: %s\n", output_file);
    }
    
    benchmark_free_report(report);
    return 0;
}
