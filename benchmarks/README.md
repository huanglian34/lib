# Benchmark Framework

This directory contains the performance benchmarking framework for the Control Algorithms Library.

## Overview

The benchmark framework provides tools for:
- **High-resolution timing**: Microsecond-precision time measurements
- **CPU cycle counting**: Platform-specific cycle counting (ARM Cortex-M, x86/x64, ARM64)
- **Statistical analysis**: Min, max, average, and standard deviation calculations
- **Report generation**: Console output and Markdown file export

## Building Benchmarks

To build the benchmarks, enable the `CAL_BUILD_BENCHMARKS` option:

```bash
mkdir build
cd build
cmake -DCAL_BUILD_BENCHMARKS=ON ..
make
```

## Framework Components

### Core Files

- **benchmark_framework.h**: Framework header with API definitions
- **benchmark_framework.c**: Framework implementation
- **benchmark_template.c**: Template for creating new benchmarks
- **CMakeLists.txt**: Build configuration

### Key Data Structures

#### `benchmark_result_t`
Stores timing and cycle count results:
- `total_cycles`: Total CPU cycles
- `total_time_us`: Total time in microseconds
- `iterations`: Number of iterations
- `avg_cycles`: Average cycles per iteration
- `avg_time_us`: Average time per iteration
- `min_cycles`, `max_cycles`: Min/max cycles
- `std_dev_cycles`: Standard deviation

#### `benchmark_report_t`
Manages multiple benchmark tests and generates reports.

## Usage

### Method 1: Using BENCHMARK_SIMPLE Macro

Quick benchmarking without detailed statistics:

```c
#include "benchmark_framework.h"
#include "cal_clarke.h"

benchmark_result_t result;
cal_abc_t input = {1.0, -0.5, -0.5};
cal_alphabeta_t output;

BENCHMARK_SIMPLE(result, 10000, {
    clarke_transform(&input, &output);
});

printf("Average time: %.3f us\n", result.avg_time_us);
```

### Method 2: Using BENCHMARK_RUN Macro

Detailed benchmarking with statistics:

```c
benchmark_result_t result;

BENCHMARK_RUN(result, "Clarke Transform", 10000, {
    clarke_transform(&input, &output);
});

printf("Avg cycles: %.2f (min: %llu, max: %llu, std: %.2f)\n",
       result.avg_cycles, result.min_cycles, result.max_cycles, result.std_dev_cycles);
```

### Method 3: Manual Timing

For maximum control:

```c
benchmark_result_t result;
benchmark_init_result(&result);
result.iterations = 10000;

uint64_t* cycle_samples = malloc(10000 * sizeof(uint64_t));

for (uint32_t i = 0; i < 10000; i++) {
    uint64_t start_time, start_cycles;
    benchmark_start(&start_time, &start_cycles);
    
    clarke_transform(&input, &output);
    
    uint64_t end_time = benchmark_get_time_us();
    uint64_t end_cycles = benchmark_get_cycles();
    
    result.total_time_us += (end_time - start_time);
    cycle_samples[i] = (end_cycles - start_cycles);
}

benchmark_calculate_stats(&result, cycle_samples, 10000);
free(cycle_samples);
```

### Creating Reports

```c
/* Create report */
benchmark_report_t* report = benchmark_create_report(10);

/* Add test results */
benchmark_add_test(report, "Clarke Transform", &result1);
benchmark_add_test(report, "Park Transform", &result2);

/* Print to console */
benchmark_print_report(report);

/* Save to file */
benchmark_save_report(report, "benchmark_results.md");

/* Cleanup */
benchmark_free_report(report);
```

## Creating New Benchmarks

1. **Copy the template**:
   ```bash
   cp benchmark_template.c benchmark_my_algorithm.c
   ```

2. **Modify the benchmark**:
   - Include your algorithm's header
   - Implement benchmark functions
   - Update the main function

3. **Add to CMakeLists.txt**:
   ```cmake
   add_benchmark(benchmark_my_algorithm benchmark_my_algorithm.c)
   ```

4. **Build and run**:
   ```bash
   make benchmark_my_algorithm
   ./benchmark_my_algorithm
   ```

## Platform Support

### CPU Cycle Counting

The framework supports cycle counting on:

- **ARM Cortex-M**: Uses DWT (Data Watchpoint and Trace) cycle counter
- **x86/x64**: Uses RDTSC instruction
- **ARM64**: Uses PMCCNTR_EL0 register
- **Other platforms**: Falls back to time-based measurements

Check availability:
```c
if (benchmark_cycles_available()) {
    printf("Cycle counting available\n");
}
```

### Time Measurements

- **Windows**: Uses `QueryPerformanceCounter`
- **POSIX**: Uses `clock_gettime(CLOCK_MONOTONIC, ...)`

## Example Output

### Console Output

```
================================================================================
                        BENCHMARK PERFORMANCE REPORT                           
================================================================================

Test Name                                  Avg Cycles   Min Cycles   Max Cycles     Std Dev
--------------------------------------------------------------------------------
Clarke Transform                               245.32          238          267        4.23
Park Transform                                 312.45          298          341        6.78
SVPWM                                          892.67          856          945       12.34
================================================================================
Total tests: 3
================================================================================
```

### Markdown Output

```markdown
# Benchmark Performance Report

| Test Name | Iterations | Avg Cycles | Min Cycles | Max Cycles | Std Dev | Avg Time (us) |
|-----------|------------|------------|------------|------------|---------|---------------|
| Clarke Transform | 10000 | 245.32 | 238 | 267 | 4.23 | 0.123 |
| Park Transform | 10000 | 312.45 | 298 | 341 | 6.78 | 0.156 |
| SVPWM | 10000 | 892.67 | 856 | 945 | 12.34 | 0.446 |

---
Total tests: 3
```

## Best Practices

1. **Warm-up**: Run the algorithm a few times before benchmarking to warm up caches
2. **Iterations**: Use enough iterations (typically 1000-10000) for stable results
3. **Input variation**: Test with different input sizes and values
4. **Compiler optimization**: Build with `-O2` or `-O3` for realistic performance
5. **Isolation**: Close other applications to minimize interference
6. **Multiple runs**: Run benchmarks multiple times and compare results

## Comparing Implementations

To compare C vs Assembly implementations:

```c
benchmark_result_t result_c, result_asm;

BENCHMARK_SIMPLE(result_c, 10000, {
    clarke_transform_c(&input, &output);
});

BENCHMARK_SIMPLE(result_asm, 10000, {
    clarke_transform_asm(&input, &output);
});

double speedup = result_c.avg_cycles / result_asm.avg_cycles;
printf("Assembly speedup: %.2fx\n", speedup);
```

## Troubleshooting

### Cycle counting returns 0

- On ARM Cortex-M, ensure DWT is enabled in your startup code
- On ARM64, ensure PMU is accessible from user space
- Fall back to time-based measurements if cycle counting is unavailable

### Inconsistent results

- Increase number of iterations
- Disable CPU frequency scaling
- Run with higher process priority
- Disable interrupts (embedded systems)

### Compilation errors

- Ensure platform-specific headers are available
- Check that the math library is linked (`-lm` on Unix)
- Verify CMake configuration

## License

This benchmark framework is part of the Control Algorithms Library.


## C vs Assembly Performance Comparison Benchmark

### Overview

The `benchmark_c_vs_asm` executable provides a comprehensive comparison of C language implementations versus assembly-optimized implementations for key algorithms in the library.

### Algorithms Tested

The benchmark compares the following algorithms:

1. **Clarke Transform** (forward and inverse)
2. **Park Transform** (forward and inverse)
3. **SVPWM**:
   - Sector determination
   - Duty cycle calculation
4. **Trigonometric Functions**:
   - Sine function
   - Cosine function
   - Combined sine+cosine
5. **Complete FOC Chains**:
   - Forward chain (abc → αβ → dq)
   - Inverse chain (dq → αβ → abc)

### Running the Benchmark

```bash
# Run with default output file
./build/benchmarks/Debug/benchmark_c_vs_asm.exe

# Specify custom output file
./build/benchmarks/Debug/benchmark_c_vs_asm.exe my_comparison.md
```

### Output

The benchmark generates:

1. **Console Output**: Real-time results with speedup factors and performance gains
2. **Markdown Report**: Detailed report saved to `benchmark_c_vs_asm_results.md` (or custom filename)

### Report Contents

The Markdown report includes:

- **Summary Table**: Quick overview of all algorithms with speedup factors
- **Detailed Results**: Per-algorithm breakdown with:
  - C implementation timing
  - Assembly implementation timing
  - Speedup factor (C_time / ASM_time)
  - Performance improvement percentage
  - Cycle counts (when available)
- **Overall Statistics**: Average speedup and improvement across all algorithms
- **Analysis**: Explanation of optimization techniques used

### Understanding Results

#### Speedup Factor

```
Speedup = C_execution_time / ASM_execution_time
```

- **1.00x**: No improvement (same performance)
- **1.50x**: Assembly is 50% faster than C
- **2.00x**: Assembly is 2x faster (half the execution time)

#### Performance Improvement

```
Improvement% = ((C_time - ASM_time) / C_time) × 100
```

- **0%**: No improvement
- **33%**: Assembly reduces execution time by one-third
- **50%**: Assembly is twice as fast

### Example Output

```
Algorithm: Clarke Transform
--------------------------------------------------------------------------------
C Implementation:
  Average time:   0.125 µs
  Average cycles: 150 cycles

Assembly Implementation:
  Average time:   0.075 µs
  Average cycles: 90 cycles

Performance Comparison:
  Speedup factor:        1.67x
  Performance gain:      40.0%
```

### Platform-Specific Behavior

#### ARM Cortex-M (with CAL_USE_ASM_OPTIMIZATION)

When compiled for ARM Cortex-M with assembly optimizations enabled, the benchmark compares actual C vs Assembly implementations and shows real performance differences.

Expected speedups:
- Clarke/Park transforms: 1.5x - 2.0x
- SVPWM: 1.3x - 1.8x
- Trigonometric functions: 2.0x - 3.0x (with lookup tables)

#### Generic Platforms (x86/x64, etc.)

On platforms without assembly optimizations, the benchmark only tests C implementations. The "Assembly" results will be identical to C results (1.00x speedup), which is expected behavior.

### Configuration

The benchmark can be configured by modifying constants in `benchmark_c_vs_asm.c`:

```c
/* Number of iterations for benchmarks */
#define BENCH_ITERATIONS 50000
```

Increase iterations for more stable results on very fast processors, or decrease for slower embedded targets.

### Adding New Algorithm Comparisons

To add a new algorithm to the comparison:

1. **Implement the benchmark function**:

```c
void benchmark_my_algorithm_c_vs_asm(comparison_result_t* comp) {
    /* Declare variables */
    my_input_t input;
    my_output_t output;
    
    comp->algorithm_name = "My Algorithm";
    
    /* Initialize test data */
    input.value = 1.0f;
    
    /* Benchmark C version */
    BENCH_FUNCTION(comp->c_result, BENCH_ITERATIONS, 
        my_algorithm_c(&input, &output)
    );
    
#ifdef CAL_ASM_CORTEX_M
    /* Benchmark ASM version */
    BENCH_FUNCTION(comp->asm_result, BENCH_ITERATIONS, 
        my_algorithm_asm(&input, &output)
    );
#else
    /* No ASM available, copy C results */
    comp->asm_result = comp->c_result;
#endif
    
    calculate_comparison_metrics(comp);
}
```

2. **Call it in main()**:

```c
/* Increase array size if needed */
comparison_result_t comparisons[12];  /* was 11 */

/* Add your benchmark call */
benchmark_my_algorithm_c_vs_asm(&comparisons[comp_idx++]);
```

3. **Rebuild and run**:

```bash
cmake --build build --target benchmark_c_vs_asm
./build/benchmarks/Debug/benchmark_c_vs_asm.exe
```

### Optimization Techniques

The assembly implementations leverage several optimization techniques:

1. **Direct FPU Register Usage**: Minimizes memory access by keeping data in FPU registers
2. **Instruction Pipelining**: Arranges instructions for optimal CPU pipeline utilization
3. **Reduced Function Call Overhead**: Inline assembly eliminates call/return overhead
4. **SIMD Instructions**: Uses ARM NEON or similar SIMD instructions when available
5. **Lookup Tables**: Trigonometric functions use pre-computed lookup tables with interpolation

### Validation

The benchmark assumes that C and Assembly implementations produce equivalent results. To validate correctness, run the property-based tests:

```bash
# Run equivalence tests (Task 19.6)
./build/tests/test_asm_equivalence
```

These tests verify that assembly implementations produce the same results as C implementations (within floating-point precision).

### Related Tasks

- **Task 28.1**: Benchmark framework creation
- **Task 28.2**: Individual algorithm benchmarks
- **Task 28.3**: C vs Assembly comparison (this benchmark)
- **Task 19.6**: Assembly optimization equivalence tests

### Requirements Validated

This benchmark validates the following requirements:

- **Requirement 16.4**: Performance comparison between C and assembly implementations
- **Requirement 16.6**: Performance benchmark report generation
- **Requirement 15.11**: Assembly implementation equivalence verification (via timing)

