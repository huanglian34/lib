/**
 * @file benchmark_svpwm.c
 * @brief Benchmark tests for SVPWM modulation
 * @author Control Algorithms Library
 * @date 2024
 */

#include "benchmark_framework.h"
#include "cal_svpwm.h"
#include "cal_types.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

/**
 * @brief Benchmark SVPWM modulation
 */
void benchmark_svpwm_modulation(benchmark_report_t* report) {
    benchmark_result_t result;
    cal_svpwm_t svpwm;
    cal_svpwm_config_t config;
    cal_alphabeta_t v_alphabeta;
    cal_abc_t duty_cycles;
    
    /* Setup test data */
    config.vdc = 300.0f;
    config.ts = 0.0001f;
    
    svpwm_init(&svpwm, &config);
    
    v_alphabeta.alpha = 150.0f;
    v_alphabeta.beta = 50.0f;
    
    /* Benchmark SVPWM modulation */
    BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
        svpwm_modulate(&svpwm, &v_alphabeta, &duty_cycles);
    });
    
    benchmark_add_test(report, "SVPWM Modulation", &result);
}

/**
 * @brief Benchmark SVPWM sector calculation
 */
void benchmark_svpwm_sector_calculation(benchmark_report_t* report) {
    benchmark_result_t result;
    cal_svpwm_t svpwm;
    cal_svpwm_config_t config;
    cal_alphabeta_t v_alphabeta;
    
    /* Setup test data */
    config.vdc = 300.0f;
    config.ts = 0.0001f;
    
    svpwm_init(&svpwm, &config);
    
    v_alphabeta.alpha = 150.0f;
    v_alphabeta.beta = 50.0f;
    
    /* Benchmark sector calculation */
    BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
        uint8_t sector = svpwm_calculate_sector(&v_alphabeta);
        (void)sector; /* Prevent optimization */
    });
    
    benchmark_add_test(report, "SVPWM Sector Calculation", &result);
}

/**
 * @brief Benchmark SVPWM with varying voltage magnitudes
 */
void benchmark_svpwm_varying_magnitudes(benchmark_report_t* report) {
    const cal_real_t magnitudes[] = {50.0f, 100.0f, 150.0f, 200.0f};
    const uint32_t num_magnitudes = sizeof(magnitudes) / sizeof(magnitudes[0]);
    
    cal_svpwm_t svpwm;
    cal_svpwm_config_t config;
    uint32_t i;
    
    config.vdc = 300.0f;
    config.ts = 0.0001f;
    
    svpwm_init(&svpwm, &config);
    
    for (i = 0; i < num_magnitudes; i++) {
        benchmark_result_t result;
        cal_real_t magnitude = magnitudes[i];
        cal_alphabeta_t v_alphabeta;
        cal_abc_t duty_cycles;
        
        v_alphabeta.alpha = magnitude;
        v_alphabeta.beta = 0.0f;
        
        BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
            svpwm_modulate(&svpwm, &v_alphabeta, &duty_cycles);
        });
        
        char test_name[BENCHMARK_MAX_NAME_LENGTH];
        snprintf(test_name, sizeof(test_name), "SVPWM (Vmag=%.0fV)", magnitude);
        benchmark_add_test(report, test_name, &result);
    }
}

/**
 * @brief Benchmark SVPWM across all sectors
 */
void benchmark_svpwm_all_sectors(benchmark_report_t* report) {
    cal_svpwm_t svpwm;
    cal_svpwm_config_t config;
    uint8_t sector;
    
    config.vdc = 300.0f;
    config.ts = 0.0001f;
    
    svpwm_init(&svpwm, &config);
    
    /* Test each sector */
    for (sector = 1; sector <= 6; sector++) {
        benchmark_result_t result;
        cal_real_t angle;
        cal_real_t magnitude = 150.0f;
        cal_alphabeta_t v_alphabeta;
        cal_abc_t duty_cycles;
        
        /* Calculate angle for middle of sector */
        angle = (sector - 1) * (CAL_PI / 3.0f) + (CAL_PI / 6.0f);
        
        v_alphabeta.alpha = magnitude * cosf(angle);
        v_alphabeta.beta = magnitude * sinf(angle);
        
        BENCHMARK_SIMPLE(result, BENCHMARK_DEFAULT_ITERATIONS, {
            svpwm_modulate(&svpwm, &v_alphabeta, &duty_cycles);
        });
        
        char test_name[BENCHMARK_MAX_NAME_LENGTH];
        snprintf(test_name, sizeof(test_name), "SVPWM (Sector %u)", sector);
        benchmark_add_test(report, test_name, &result);
    }
}

/**
 * @brief Main benchmark program
 */
int main(int argc, char* argv[]) {
    printf("Control Algorithms Library - SVPWM Benchmarks\n");
    printf("==============================================\n\n");
    
    if (benchmark_cycles_available()) {
        printf("CPU cycle counting: Available\n");
    } else {
        printf("CPU cycle counting: Not available (using time-based measurements)\n");
    }
    printf("\n");
    
    /* Create benchmark report */
    benchmark_report_t* report = benchmark_create_report(20);
    if (report == NULL) {
        fprintf(stderr, "Error: Failed to create benchmark report\n");
        return 1;
    }
    
    /* Run benchmarks */
    printf("Running benchmarks...\n\n");
    
    benchmark_svpwm_modulation(report);
    benchmark_svpwm_sector_calculation(report);
    benchmark_svpwm_varying_magnitudes(report);
    benchmark_svpwm_all_sectors(report);
    
    /* Print report to console */
    benchmark_print_report(report);
    
    /* Save report to file */
    const char* output_file = "benchmark_svpwm_results.md";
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
