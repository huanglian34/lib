# Benchmarks CMakeLists.txt
cmake_minimum_required(VERSION 3.10)

# Build benchmark framework library
add_library(benchmark_framework STATIC
    benchmark_framework.c
)

target_include_directories(benchmark_framework PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# Link math library on Unix-like systems
if(UNIX)
    target_link_libraries(benchmark_framework m)
endif()

# Benchmark executables
set(BENCHMARK_SOURCES
    # Add benchmark test files here as they are created
    # Example: benchmark_clarke.c
)

# Function to add a benchmark executable
function(add_benchmark name source)
    add_executable(${name} ${source})
    target_link_libraries(${name} 
        benchmark_framework
        cal
    )
    target_include_directories(${name} PRIVATE
        ${CMAKE_SOURCE_DIR}/include
    )
endfunction()

# Add benchmark executables here
# Example benchmark demonstrating framework usage
add_benchmark(benchmark_example benchmark_example.c)

# Key algorithm benchmarks (Task 28.2)
add_benchmark(benchmark_clarke_park benchmark_clarke_park.c)
add_benchmark(benchmark_svpwm benchmark_svpwm.c)
add_benchmark(benchmark_pid benchmark_pid.c)
add_benchmark(benchmark_matrix benchmark_matrix.c)
add_benchmark(benchmark_fft benchmark_fft.c)

# C vs Assembly comparison benchmark (Task 28.3)
add_benchmark(benchmark_c_vs_asm benchmark_c_vs_asm.c)

# Optional: Add a target to run all benchmarks
add_custom_target(run_benchmarks
    COMMENT "Running all benchmarks..."
)
