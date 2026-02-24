/**
 * @file benchmark_clarke_park.c
 * @brief Benchmark tests for Clarke and Park transforms
 * @author Control Algorithms Library
 * @date 2024
 */

#include "benchmark_framework.h"
#include "cal_clarke.h"
#include "cal_park.h"
#include "cal_types.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

/**
 * @brief Benchmark Clarke transform
 */
void benchmark_clarke_transform(benchmark_report_t* report) {
    benchmark_result_t result;
    cal_abc_t abc;
    cal_alphabeta_t alphabeta;
    
    /* Setup test data */
    abc.a = 1.0f;
    abc.b = -0.5f;
    abc.c = -0.5f;
    
    /* Benchmark Clarke transform */
    BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
        clarke_transform(&abc, &alphabeta);
    });
    
    benchmark_add_test(report, "Clarke Transform", &result);
}

/**
 * @brief Benchmark inverse Clarke transform
 */
void benchmark_inverse_clarke_transform(benchmark_report_t* report) {
    benchmark_result_t result;
    cal_alphabeta_t alphabeta;
    cal_abc_t abc;
    
    /* Setup test data */
    alphabeta.alpha = 1.0f;
    alphabeta.beta = 0.0f;
    
    /* Benchmark inverse Clarke transform */
    BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
        inverse_clarke_transform(&alphabeta, &abc);
    });
    
    benchmark_add_test(report, "Inverse Clarke Transform", &result);
}

/**
 * @brief Benchmark Park transform
 */
void benchmark_park_transform(benchmark_report_t* report) {
    benchmark_result_t result;
    cal_alphabeta_t alphabeta;
    cal_dq_t dq;
    cal_real_t theta;
    
    /* Setup test data */
    theta = 0.5f;
    alphabeta.alpha = 1.0f;
    alphabeta.beta = 0.0f;
    
    /* Benchmark Park transform */
    BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
        park_transform(&alphabeta, theta, &dq);
    });
    
    benchmark_add_test(report, "Park Transform", &result);
}

/**
 * @brief Benchmark inverse Park transform
 */
void benchmark_inverse_park_transform(benchmark_report_t* report) {
    benchmark_result_t result;
    cal_dq_t dq;
    cal_alphabeta_t alphabeta;
    cal_real_t theta;
    
    /* Setup test data */
    theta = 0.5f;
    dq.d = 1.0f;
    dq.q = 0.0f;
    
    /* Benchmark inverse Park transform */
    BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
        inverse_park_transform(&dq, theta, &alphabeta);
    });
    
    benchmark_add_test(report, "Inverse Park Transform", &result);
}

/**
 * @brief Benchmark complete FOC transform chain
 */
void benchmark_foc_transform_chain(benchmark_report_t* report) {
    benchmark_result_t result;
    cal_abc_t abc;
    cal_alphabeta_t alphabeta;
    cal_dq_t dq;
    cal_real_t theta;
    
    /* Setup test data */
    theta = 0.5f;
    abc.a = 1.0f;
    abc.b = -0.5f;
    abc.c = -0.5f;
    
    /* Benchmark complete transform chain: abc -> alphabeta -> dq */
    BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
        clarke_transform(&abc, &alphabeta);
        park_transform(&alphabeta, theta, &dq);
    });
    
    benchmark_add_test(report, "FOC Transform Chain (abc->dq)", &result);
}

/**
 * @brief Benchmark complete FOC inverse transform chain
 */
void benchmark_foc_inverse_transform_chain(benchmark_report_t* report) {
    benchmark_result_t result;
    cal_dq_t dq;
    cal_alphabeta_t alphabeta;
    cal_abc_t abc;
    cal_real_t theta;
    
    /* Setup test data */
    theta = 0.5f;
    dq.d = 1.0f;
    dq.q = 0.0f;
    
    /* Benchmark complete inverse transform chain: dq -> alphabeta -> abc */
    BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
        inverse_park_transform(&dq, theta, &alphabeta);
        inverse_clarke_transform(&alphabeta, &abc);
    });
    
    benchmark_add_test(report, "FOC Inverse Transform Chain (dq->abc)", &result);
}

/**
 * @brief Main benchmark program
 */
int main(int argc, char* argv[]) {
    printf("Control Algorithms Library - Clarke/Park Transform Benchmarks\n");
    printf("==============================================================\n\n");
    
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
    
    benchmark_clarke_transform(report);
    benchmark_inverse_clarke_transform(report);
    benchmark_park_transform(report);
    benchmark_inverse_park_transform(report);
    benchmark_foc_transform_chain(report);
    benchmark_foc_inverse_transform_chain(report);
    
    /* Print report to console */
    benchmark_print_report(report);
    
    /* Save report to file */
    const char* output_file = "benchmark_clarke_park_results.md";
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
