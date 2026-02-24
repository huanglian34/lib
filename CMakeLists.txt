cmake_minimum_required(VERSION 3.10)
project(control-algorithms-library VERSION 1.0.0 LANGUAGES C)

# Set C standard
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Build options
option(CAL_BUILD_TESTS "Build unit tests" ON)
option(CAL_USE_DOUBLE_PRECISION "Use double precision floating point" OFF)
option(CAL_USE_ASM_OPTIMIZATION "Enable assembly optimization" OFF)

# Configure header
if(CAL_USE_DOUBLE_PRECISION)
    add_compile_definitions(CAL_USE_DOUBLE_PRECISION)
endif()

if(CAL_USE_ASM_OPTIMIZATION)
    add_compile_definitions(CAL_USE_ASM_OPTIMIZATION)
endif()

# Include directories
include_directories(${CMAKE_SOURCE_DIR}/include)

# Source files
set(CAL_SOURCES
    src/cal_error.c
    src/cal_math.c
    src/math/cal_cordic.c
    src/math/cal_lookup_table.c
    src/math/cal_matrix.c
    src/math/cal_linear_interp.c
    src/math/cal_cubic_spline.c
    src/math/cal_gradient_descent.c
    src/math/cal_newton_method.c
    src/math/cal_particle_swarm.c
    src/math/cal_least_squares.c
    src/motor/cal_clarke.c
    src/motor/cal_park.c
    src/motor/cal_svpwm.c
    src/motor/cal_spwm.c
    src/motor/cal_dpwm.c
    src/motor/cal_deadtime_compensation.c
    src/motor/cal_current_loop.c
    src/motor/cal_speed_loop.c
    src/motor/cal_position_loop.c
    src/motor/cal_voltage_limit_weakening.c
    src/motor/cal_mtpa.c
    src/motor/cal_if_startup.c
    src/motor/cal_hfi.c
    src/motor/cal_hybrid_sensorless.c
    src/motor/cal_resistance_id.c
    src/motor/cal_inductance_id.c
    src/motor/cal_rls.c
    src/motor/cal_harmonic_injection.c
    src/motor/cal_repetitive_control.c
    src/control/pid_position.c
    src/control/pid_incremental.c
    src/control/pid_integral_separation.c
    src/control/pid_anti_windup.c
    src/control/fuzzy_pid.c
    src/control/neural_pid.c
    src/control/genetic_algorithm.c
    src/control/sliding_mode.c
    src/control/mpc.c
    src/filter/cal_first_order_lpf.c
    src/filter/cal_second_order_lpf.c
    src/filter/cal_butterworth.c
    src/filter/cal_moving_average.c
    src/filter/cal_median_filter.c
    src/filter/cal_kalman.c
    src/filter/cal_iir.c
    src/filter/cal_fir.c
    src/signal/cal_fft.c
    src/signal/cal_window_functions.c
    src/signal/cal_hilbert.c
    src/signal/cal_wavelet.c
    src/power/cal_buck.c
    src/power/cal_boost.c
    src/power/cal_buck_boost.c
    src/power/cal_full_bridge.c
    src/power/cal_half_bridge.c
    src/power/cal_llc_resonant.c
    src/power/cal_soft_start.c
    src/power/cal_overcurrent_protection.c
    src/observer/cal_sliding_mode_observer.c
    src/observer/cal_extended_kalman_filter.c
    src/observer/cal_luenberger_observer.c
    src/observer/cal_unscented_kalman_filter.c
    src/observer/cal_mras_observer.c
    src/observer/cal_pll_observer.c
)

# Create library
add_library(cal STATIC ${CAL_SOURCES})

# Set compiler warnings
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(cal PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Werror
    )
elseif(CMAKE_C_COMPILER_ID MATCHES "MSVC")
    target_compile_options(cal PRIVATE
        /W4
        /WX
        /utf-8
    )
endif()

# Link math library on Unix-like systems
if(UNIX)
    target_link_libraries(cal m)
endif()

# Testing
if(CAL_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# Benchmarks
option(CAL_BUILD_BENCHMARKS "Build performance benchmarks" OFF)
if(CAL_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()

# Installation
install(TARGETS cal
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
)

install(DIRECTORY include/
    DESTINATION include
    FILES_MATCHING PATTERN "*.h"
)
