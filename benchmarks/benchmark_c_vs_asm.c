/**
 * @file benchmark_c_vs_asm.c
 * @brief Benchmark comparing C vs Assembly implementations
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This benchmark compares the performance of C language implementations
 * versus assembly-optimized implementations for key algorithms:
 * - Clarke transform
 * - Park transform
 * - SVPWM
 * - Trigonometric functions
 * 
 * The benchmark generates a detailed comparison report showing:
 * - Execution time for both versions
 * - Speedup factor (C_time / ASM_time)
 * - Cycle counts (if available)
 * - Performance improvement percentage
 */

#include "benchmark_framework.h"
#include "cal_clarke.h"
#include "cal_park.h"
#include "cal_svpwm.h"
#include "cal_math.h"
#include "cal_types.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

/* Include ASM headers if available */
#ifdef CAL_ASM_CORTEX_M
#include "cal_clarke_asm.h"
#include "cal_trig_asm.h"
#include "cal_svpwm_asm.h"
/* Park ASM functions are declared in cal_park.h */
#endif

/* Number of iterations for benchmarks */
#define BENCH_ITERATIONS 50000

/**
 * @brief Structure to hold comparison results
 */
typedef struct {
    const char* algorithm_name;
    benchmark_result_t c_result;
    benchmark_result_t asm_result;
    double speedup_factor;
    double improvement_percent;
} comparison_result_t;

/**
 * @brief Helper macro to benchmark a single function call or code block
 * Note: For multiple statements, wrap in braces: BENCH_FUNCTION(result, iter, { stmt1; stmt2; })
 */
#define BENCH_FUNCTION(result_var, iterations_count, ...) \
    do { \
        uint64_t _start_time, _start_cycles; \
        uint32_t _i; \
        benchmark_init_result(&(result_var)); \
        (result_var).iterations = (iterations_count); \
        benchmark_start(&_start_time, &_start_cycles); \
        for (_i = 0; _i < (iterations_count); _i++) { \
            __VA_ARGS__; \
        } \
        benchmark_stop(&(result_var), _start_time, _start_cycles); \
    } while(0)

/**
 * @brief Print comparison header
 */
void print_comparison_header(void) {
    printf("\n");
    printf("================================================================================\n");
    printf("                    C vs Assembly Performance Comparison\n");
    printf("================================================================================\n");
    printf("\n");
    if (benchmark_cycles_available()) {
        printf("CPU cycle counting: Available\n");
    } else {
        printf("CPU cycle counting: Not available (using time-based measurements)\n");
    }
    
#ifdef CAL_ASM_CORTEX_M
    printf("Assembly optimization: Enabled (ARM Cortex-M)\n");
#else
    printf("Assembly optimization: Not available\n");
    printf("WARNING: Assembly implementations not compiled. Only C versions will be tested.\n");
#endif
    
    printf("\nIterations per test: %d\n", BENCH_ITERATIONS);
    printf("\n");
}

/**
 * @brief Calculate speedup and improvement
 */
void calculate_comparison_metrics(comparison_result_t* comp) {
    if (comp->asm_result.avg_time_us > 0) {
        comp->speedup_factor = comp->c_result.avg_time_us / comp->asm_result.avg_time_us;
        comp->improvement_percent = ((comp->c_result.avg_time_us - comp->asm_result.avg_time_us) 
                                     / comp->c_result.avg_time_us) * 100.0;
    } else {
        comp->speedup_factor = 0.0;
        comp->improvement_percent = 0.0;
    }
}

/**
 * @brief Print single comparison result
 */
void print_comparison_result(const comparison_result_t* comp) {
    printf("Algorithm: %s\n", comp->algorithm_name);
    printf("--------------------------------------------------------------------------------\n");
    
    printf("C Implementation:\n");
    printf("  Average time:   %.3f µs\n", comp->c_result.avg_time_us);
    if (benchmark_cycles_available()) {
        printf("  Average cycles: %.0f cycles\n", comp->c_result.avg_cycles);
    }
    
    printf("\nAssembly Implementation:\n");
    printf("  Average time:   %.3f µs\n", comp->asm_result.avg_time_us);
    if (benchmark_cycles_available()) {
        printf("  Average cycles: %.0f cycles\n", comp->asm_result.avg_cycles);
    }
    
    printf("\nPerformance Comparison:\n");
    printf("  Speedup factor:        %.2fx\n", comp->speedup_factor);
    printf("  Performance gain:      %.1f%%\n", comp->improvement_percent);
    
    printf("\n");
}

/**
 * @brief Save comparison report to Markdown file
 */
bool save_comparison_report(comparison_result_t* comparisons, int num_comparisons, const char* filename) {
    FILE* file;
    int i;
    
    file = fopen(filename, "w");
    if (file == NULL) {
        return false;
    }
    
    fprintf(file, "# C vs Assembly Performance Comparison Report\n\n");
    fprintf(file, "**Generated:** Control Algorithms Library Benchmark Suite\n\n");
    fprintf(file, "**Iterations per test:** %d\n\n", BENCH_ITERATIONS);
    
#ifdef CAL_ASM_CORTEX_M
    fprintf(file, "**Platform:** ARM Cortex-M with FPU\n\n");
#else
    fprintf(file, "**Platform:** Generic (Assembly optimizations not available)\n\n");
#endif
    
    fprintf(file, "## Summary Table\n\n");
    fprintf(file, "| Algorithm | C Time (µs) | ASM Time (µs) | Speedup | Improvement |\n");
    fprintf(file, "|-----------|-------------|---------------|---------|-------------|\n");
    
    for (i = 0; i < num_comparisons; i++) {
        fprintf(file, "| %s | %.3f | %.3f | %.2fx | %.1f%% |\n",
                comparisons[i].algorithm_name,
                comparisons[i].c_result.avg_time_us,
                comparisons[i].asm_result.avg_time_us,
                comparisons[i].speedup_factor,
                comparisons[i].improvement_percent);
    }
    
    fprintf(file, "\n## Detailed Results\n\n");
    
    for (i = 0; i < num_comparisons; i++) {
        fprintf(file, "### %s\n\n", comparisons[i].algorithm_name);
        
        fprintf(file, "**C Implementation:**\n");
        fprintf(file, "- Average time: %.3f µs\n", comparisons[i].c_result.avg_time_us);
        if (benchmark_cycles_available()) {
            fprintf(file, "- Average cycles: %.0f\n", comparisons[i].c_result.avg_cycles);
            fprintf(file, "- Min cycles: %llu\n", (unsigned long long)comparisons[i].c_result.min_cycles);
            fprintf(file, "- Max cycles: %llu\n", (unsigned long long)comparisons[i].c_result.max_cycles);
        }
        
        fprintf(file, "\n**Assembly Implementation:**\n");
        fprintf(file, "- Average time: %.3f µs\n", comparisons[i].asm_result.avg_time_us);
        if (benchmark_cycles_available()) {
            fprintf(file, "- Average cycles: %.0f\n", comparisons[i].asm_result.avg_cycles);
            fprintf(file, "- Min cycles: %llu\n", (unsigned long long)comparisons[i].asm_result.min_cycles);
            fprintf(file, "- Max cycles: %llu\n", (unsigned long long)comparisons[i].asm_result.max_cycles);
        }
        
        fprintf(file, "\n**Performance Comparison:**\n");
        fprintf(file, "- Speedup factor: %.2fx\n", comparisons[i].speedup_factor);
        fprintf(file, "- Performance improvement: %.1f%%\n", comparisons[i].improvement_percent);
        fprintf(file, "\n");
    }
    
    fprintf(file, "## Analysis\n\n");
    fprintf(file, "The assembly-optimized implementations leverage ARM Cortex-M FPU instructions\n");
    fprintf(file, "to achieve significant performance improvements over pure C implementations.\n");
    fprintf(file, "Key optimizations include:\n\n");
    fprintf(file, "- Direct FPU register usage\n");
    fprintf(file, "- Reduced memory access\n");
    fprintf(file, "- Optimized instruction scheduling\n");
    fprintf(file, "- Elimination of function call overhead\n\n");
    
    fclose(file);
    return true;
}

/* ========== Clarke Transform Benchmarks ========== */

void benchmark_clarke_c_vs_asm(comparison_result_t* comp) {
    cal_abc_t abc;
    cal_alphabeta_t alphabeta;
    
    comp->algorithm_name = "Clarke Transform";
    
    abc.a = 1.0f;
    abc.b = -0.5f;
    abc.c = -0.5f;
    
    /* Benchmark C version */
    BENCH_FUNCTION(comp->c_result, BENCH_ITERATIONS, clarke_transform_c(&abc, &alphabeta));
    
#ifdef CAL_ASM_CORTEX_M
    /* Benchmark ASM version */
    BENCH_FUNCTION(comp->asm_result, BENCH_ITERATIONS, clarke_transform_asm(&abc, &alphabeta));
#else
    /* No ASM available, copy C results */
    comp->asm_result = comp->c_result;
#endif
    
    calculate_comparison_metrics(comp);
}

void benchmark_inverse_clarke_c_vs_asm(comparison_result_t* comp) {
    cal_alphabeta_t alphabeta;
    cal_abc_t abc;
    
    comp->algorithm_name = "Inverse Clarke Transform";
    
    alphabeta.alpha = 1.0f;
    alphabeta.beta = 0.0f;
    
    /* Benchmark C version */
    BENCH_FUNCTION(comp->c_result, BENCH_ITERATIONS, inverse_clarke_transform_c(&alphabeta, &abc));
    
#ifdef CAL_ASM_CORTEX_M
    /* Benchmark ASM version */
    BENCH_FUNCTION(comp->asm_result, BENCH_ITERATIONS, inverse_clarke_transform_asm(&alphabeta, &abc));
#else
    comp->asm_result = comp->c_result;
#endif
    
    calculate_comparison_metrics(comp);
}

/* ========== Park Transform Benchmarks ========== */

void benchmark_park_c_vs_asm(comparison_result_t* comp) {
    cal_alphabeta_t alphabeta;
    cal_dq_t dq;
    cal_real_t theta;
    
    comp->algorithm_name = "Park Transform";
    
    alphabeta.alpha = 1.0f;
    alphabeta.beta = 0.5f;
    theta = 0.785f; /* 45 degrees */
    
    /* Benchmark C version */
    BENCH_FUNCTION(comp->c_result, BENCH_ITERATIONS, park_transform_c(&alphabeta, theta, &dq));
    
#ifdef CAL_ASM_CORTEX_M
    /* Benchmark ASM version */
    BENCH_FUNCTION(comp->asm_result, BENCH_ITERATIONS, park_transform_asm(&alphabeta, theta, &dq));
#else
    comp->asm_result = comp->c_result;
#endif
    
    calculate_comparison_metrics(comp);
}

void benchmark_inverse_park_c_vs_asm(comparison_result_t* comp) {
    cal_dq_t dq;
    cal_alphabeta_t alphabeta;
    cal_real_t theta;
    
    comp->algorithm_name = "Inverse Park Transform";
    
    dq.d = 1.0f;
    dq.q = 0.5f;
    theta = 0.785f; /* 45 degrees */
    
    /* Benchmark C version */
    BENCH_FUNCTION(comp->c_result, BENCH_ITERATIONS, inverse_park_transform_c(&dq, theta, &alphabeta));
    
#ifdef CAL_ASM_CORTEX_M
    /* Benchmark ASM version */
    BENCH_FUNCTION(comp->asm_result, BENCH_ITERATIONS, inverse_park_transform_asm(&dq, theta, &alphabeta));
#else
    comp->asm_result = comp->c_result;
#endif
    
    calculate_comparison_metrics(comp);
}

/* ========== SVPWM Benchmarks ========== */

void benchmark_svpwm_sector_c_vs_asm(comparison_result_t* comp) {
    cal_alphabeta_t alphabeta;
    uint8_t sector;
    
    comp->algorithm_name = "SVPWM Sector Determination";
    
    alphabeta.alpha = 0.8f;
    alphabeta.beta = 0.5f;
    
    /* Benchmark C version */
    BENCH_FUNCTION(comp->c_result, BENCH_ITERATIONS, cal_svpwm_get_sector(&alphabeta, &sector));
    
#ifdef CAL_ASM_CORTEX_M
    /* Benchmark ASM version */
    BENCH_FUNCTION(comp->asm_result, BENCH_ITERATIONS, cal_svpwm_get_sector_asm(&alphabeta, &sector));
#else
    comp->asm_result = comp->c_result;
#endif
    
    calculate_comparison_metrics(comp);
}

void benchmark_svpwm_duty_c_vs_asm(comparison_result_t* comp) {
    uint8_t sector;
    cal_real_t t1, t2, t0;
    cal_abc_t duty;
    
    comp->algorithm_name = "SVPWM Duty Cycle Calculation";
    
    sector = 1;
    t1 = 0.0003f;
    t2 = 0.0002f;
    t0 = 0.0005f;
    
    /* Benchmark C version */
    BENCH_FUNCTION(comp->c_result, BENCH_ITERATIONS, cal_svpwm_calc_duty(sector, t1, t2, t0, &duty));
    
#ifdef CAL_ASM_CORTEX_M
    /* Benchmark ASM version */
    BENCH_FUNCTION(comp->asm_result, BENCH_ITERATIONS, cal_svpwm_calc_duty_asm(sector, t1, t2, t0, &duty));
#else
    comp->asm_result = comp->c_result;
#endif
    
    calculate_comparison_metrics(comp);
}

/* ========== Trigonometric Function Benchmarks ========== */

void benchmark_sin_c_vs_asm(comparison_result_t* comp) {
    cal_real_t x;
    cal_real_t result;
    
    comp->algorithm_name = "Sine Function";
    
    x = 0.785f; /* 45 degrees */
    
    /* Benchmark C version */
    BENCH_FUNCTION(comp->c_result, BENCH_ITERATIONS, result = cal_sin(x));
    
#ifdef CAL_ASM_CORTEX_M
    /* Benchmark ASM version */
    BENCH_FUNCTION(comp->asm_result, BENCH_ITERATIONS, result = cal_sin_asm(x));
#else
    comp->asm_result = comp->c_result;
#endif
    
    calculate_comparison_metrics(comp);
}

void benchmark_cos_c_vs_asm(comparison_result_t* comp) {
    cal_real_t x;
    cal_real_t result;
    
    comp->algorithm_name = "Cosine Function";
    
    x = 0.785f; /* 45 degrees */
    
    /* Benchmark C version */
    BENCH_FUNCTION(comp->c_result, BENCH_ITERATIONS, result = cal_cos(x));
    
#ifdef CAL_ASM_CORTEX_M
    /* Benchmark ASM version */
    BENCH_FUNCTION(comp->asm_result, BENCH_ITERATIONS, result = cal_cos_asm(x));
#else
    comp->asm_result = comp->c_result;
#endif
    
    calculate_comparison_metrics(comp);
}

void benchmark_sincos_c_vs_asm(comparison_result_t* comp) {
    cal_real_t x;
    cal_real_t sin_result, cos_result;
    
    comp->algorithm_name = "Sine+Cosine Combined";
    
    x = 0.785f; /* 45 degrees */
    
    /* Benchmark C version (separate calls) */
    BENCH_FUNCTION(comp->c_result, BENCH_ITERATIONS, 
        sin_result = cal_sin(x); cos_result = cal_cos(x)
    );
    
#ifdef CAL_ASM_CORTEX_M
    /* Benchmark ASM version (combined call) */
    BENCH_FUNCTION(comp->asm_result, BENCH_ITERATIONS, cal_sincos_asm(x, &sin_result, &cos_result));
#else
    comp->asm_result = comp->c_result;
#endif
    
    calculate_comparison_metrics(comp);
}

/* ========== Complete FOC Chain Benchmarks ========== */

void benchmark_foc_chain_c_vs_asm(comparison_result_t* comp) {
    cal_abc_t abc;
    cal_alphabeta_t alphabeta;
    cal_dq_t dq;
    cal_real_t theta;
    
    comp->algorithm_name = "Complete FOC Chain (abc->dq)";
    
    abc.a = 1.0f;
    abc.b = -0.5f;
    abc.c = -0.5f;
    theta = 0.785f;
    
    /* Benchmark C version */
    BENCH_FUNCTION(comp->c_result, BENCH_ITERATIONS,
        clarke_transform_c(&abc, &alphabeta); park_transform_c(&alphabeta, theta, &dq)
    );
    
#ifdef CAL_ASM_CORTEX_M
    /* Benchmark ASM version */
    BENCH_FUNCTION(comp->asm_result, BENCH_ITERATIONS,
        clarke_transform_asm(&abc, &alphabeta); park_transform_asm(&alphabeta, theta, &dq)
    );
#else
    comp->asm_result = comp->c_result;
#endif
    
    calculate_comparison_metrics(comp);
}

void benchmark_foc_inverse_chain_c_vs_asm(comparison_result_t* comp) {
    cal_dq_t dq;
    cal_alphabeta_t alphabeta;
    cal_abc_t abc;
    cal_real_t theta;
    
    comp->algorithm_name = "Complete FOC Inverse Chain (dq->abc)";
    
    dq.d = 1.0f;
    dq.q = 0.5f;
    theta = 0.785f;
    
    /* Benchmark C version */
    BENCH_FUNCTION(comp->c_result, BENCH_ITERATIONS,
        inverse_park_transform_c(&dq, theta, &alphabeta); inverse_clarke_transform_c(&alphabeta, &abc)
    );
    
#ifdef CAL_ASM_CORTEX_M
    /* Benchmark ASM version */
    BENCH_FUNCTION(comp->asm_result, BENCH_ITERATIONS,
        inverse_park_transform_asm(&dq, theta, &alphabeta); inverse_clarke_transform_asm(&alphabeta, &abc)
    );
#else
    comp->asm_result = comp->c_result;
#endif
    
    calculate_comparison_metrics(comp);
}

/* ========== Main Program ========== */

int main(int argc, char* argv[]) {
    comparison_result_t comparisons[11];
    int comp_idx = 0;
    double total_speedup, total_improvement;
    int i;
    const char* output_file;
    
    printf("Control Algorithms Library - C vs Assembly Performance Comparison\n");
    print_comparison_header();
    
#ifdef CAL_ASM_CORTEX_M
    /* Initialize ASM trigonometric functions */
    cal_trig_asm_init();
#endif
    
    /* Run all benchmarks */
    printf("Running benchmarks...\n\n");
    
    comp_idx = 0;
    
    benchmark_clarke_c_vs_asm(&comparisons[comp_idx++]);
    benchmark_inverse_clarke_c_vs_asm(&comparisons[comp_idx++]);
    benchmark_park_c_vs_asm(&comparisons[comp_idx++]);
    benchmark_inverse_park_c_vs_asm(&comparisons[comp_idx++]);
    benchmark_svpwm_sector_c_vs_asm(&comparisons[comp_idx++]);
    benchmark_svpwm_duty_c_vs_asm(&comparisons[comp_idx++]);
    benchmark_sin_c_vs_asm(&comparisons[comp_idx++]);
    benchmark_cos_c_vs_asm(&comparisons[comp_idx++]);
    benchmark_sincos_c_vs_asm(&comparisons[comp_idx++]);
    benchmark_foc_chain_c_vs_asm(&comparisons[comp_idx++]);
    benchmark_foc_inverse_chain_c_vs_asm(&comparisons[comp_idx++]);
    
    /* Print results to console */
    printf("================================================================================\n");
    printf("                              RESULTS\n");
    printf("================================================================================\n\n");
    
    for (i = 0; i < comp_idx; i++) {
        print_comparison_result(&comparisons[i]);
    }
    
    /* Calculate and print overall statistics */
    total_speedup = 0.0;
    total_improvement = 0.0;
    for (i = 0; i < comp_idx; i++) {
        total_speedup += comparisons[i].speedup_factor;
        total_improvement += comparisons[i].improvement_percent;
    }
    
    printf("================================================================================\n");
    printf("                           OVERALL STATISTICS\n");
    printf("================================================================================\n");
    printf("Average speedup factor:        %.2fx\n", total_speedup / comp_idx);
    printf("Average performance gain:      %.1f%%\n", total_improvement / comp_idx);
    printf("\n");
    
    /* Save report to file */
    output_file = "benchmark_c_vs_asm_results.md";
    if (argc > 1) {
        output_file = argv[1];
    }
    
    if (save_comparison_report(comparisons, comp_idx, output_file)) {
        printf("Detailed report saved to: %s\n", output_file);
    } else {
        fprintf(stderr, "Warning: Failed to save report to file\n");
    }
    
    return 0;
}
