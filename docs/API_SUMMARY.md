# Control Algorithms Library - API Summary

## Overview

This document provides a high-level summary of all APIs in the Control Algorithms Library. For detailed documentation, please generate and view the HTML documentation using Doxygen.

## Module Organization

### 1. Core Modules

#### Types and Configuration (`cal_types.h`, `cal_config.h`)
- **Data Types**: `cal_real_t`, `cal_abc_t`, `cal_alphabeta_t`, `cal_dq_t`, `cal_pid_t`, `cal_matrix_t`
- **Configuration**: Precision settings, assembly optimization, mathematical constants
- **Purpose**: Provides unified data types and configuration for all algorithms

#### Error Handling (`cal_error.h`)
- **Error Codes**: `CAL_OK`, `CAL_ERROR_NULL_POINTER`, `CAL_ERROR_INVALID_PARAM`, etc.
- **Functions**: `cal_error_string()` - Get error message string
- **Purpose**: Unified error handling across all modules

### 2. FOC (Field Oriented Control) Modules

#### Clarke Transform (`cal_clarke.h`)
- **Functions**:
  - `clarke_transform()` - Convert abc to αβ frame
  - `inverse_clarke_transform()` - Convert αβ to abc frame
- **Features**: C and assembly-optimized versions
- **Requirements**: 2.1, 2.2, 2.5

#### Park Transform (`cal_park.h`)
- **Functions**:
  - `park_transform()` - Convert αβ to dq frame
  - `inverse_park_transform()` - Convert dq to αβ frame
- **Features**: C and assembly-optimized versions
- **Requirements**: 2.3, 2.4, 2.6

#### SVPWM (`cal_svpwm.h`)
- **Functions**:
  - `cal_svpwm_get_sector()` - Determine voltage vector sector
  - `cal_svpwm_calc_times()` - Calculate action times
  - `cal_svpwm_calc_duty()` - Calculate duty cycles
  - `cal_svpwm_modulate()` - Complete SVPWM modulation
- **Requirements**: 3.1, 3.2, 3.3, 3.4, 3.5

### 3. Control Algorithm Modules

#### PID Controllers (`cal_pid.h`)
- **Variants**:
  - Position-based PID
  - Incremental PID
  - Integral separation PID
  - Anti-windup PID
- **Functions**: Init, execute, reset, parameter setters
- **Requirements**: 1.1-1.9

#### Current Loop (`cal_current_loop.h`)
- **Features**: dq-axis PI control, feedforward decoupling, anti-windup
- **Functions**: Init, execute, reset, parameter setters
- **Requirements**: 5.1-5.5

#### Speed Loop (`cal_speed_loop.h`)
- **Features**: PI control, acceleration limiting, current limiting
- **Functions**: Init, execute, reset, parameter setters
- **Requirements**: 6.1-6.5

#### Position Loop (`cal_position_loop.h`)
- **Features**: PID control, error limiting, speed limiting
- **Functions**: Init, execute, reset, parameter setters
- **Requirements**: 7.1-7.5

### 4. Advanced Control Modules

#### Fuzzy PID (`cal_fuzzy_pid.h`)
- **Features**: Fuzzy logic-based PID parameter tuning
- **Requirements**: 8.1.1

#### Sliding Mode Control (`cal_sliding_mode.h`)
- **Features**: Nonlinear control with chattering suppression
- **Requirements**: 8.2.1, 8.2.7

#### Model Predictive Control (`cal_mpc.h`)
- **Features**: Predictive control with constraints
- **Requirements**: 8.3.1, 8.3.4, 8.3.5

#### Neural PID (`cal_neural_pid.h`)
- **Features**: Neural network-based PID with online learning
- **Requirements**: 8.5.1, 8.5.5

#### Genetic Algorithm (`cal_genetic_algorithm.h`)
- **Features**: Parameter optimization using genetic algorithms
- **Requirements**: 8.5.2

#### Particle Swarm Optimization (`cal_particle_swarm.h`)
- **Features**: Swarm intelligence-based optimization
- **Requirements**: 8.5.3

### 5. Filter Modules

#### First Order Low-Pass Filter (`cal_first_order_lpf.h`)
- **Features**: Simple RC filter implementation
- **Requirements**: 4.1

#### Second Order Low-Pass Filter (`cal_second_order_lpf.h`)
- **Features**: Second-order filtering
- **Requirements**: 4.2

#### Butterworth Filter (`cal_butterworth.h`)
- **Features**: Butterworth filter design
- **Requirements**: 4.3

#### Moving Average Filter (`cal_moving_average.h`)
- **Features**: Sliding window averaging
- **Requirements**: 4.5

#### Median Filter (`cal_median_filter.h`)
- **Features**: Nonlinear median filtering
- **Requirements**: 4.7

#### Kalman Filter (`cal_kalman.h`)
- **Features**: Optimal state estimation
- **Functions**: Init, predict, update, get state, reset, free
- **Requirements**: 4.9

#### IIR Filter (`cal_iir.h`)
- **Features**: General-purpose IIR filter framework
- **Requirements**: 4.12

#### FIR Filter (`cal_fir.h`)
- **Features**: General-purpose FIR filter framework
- **Requirements**: 4.13

### 6. Observer Modules

#### Sliding Mode Observer (`cal_sliding_mode_observer.h`)
- **Features**: Robust state observation
- **Requirements**: 9.1

#### Extended Kalman Filter (`cal_extended_kalman_filter.h`)
- **Features**: Nonlinear state estimation
- **Requirements**: 9.2

#### Luenberger Observer (`cal_luenberger_observer.h`)
- **Features**: Linear state observer
- **Requirements**: 9.4

### 7. Motor Control Modules

#### Sensorless Control

**I/F Startup** (`cal_if_startup.h`)
- **Features**: Open-loop startup for sensorless control
- **Requirements**: 9.3.1

**High Frequency Injection** (`cal_hfi.h`)
- **Features**: Position estimation at low speeds
- **Requirements**: 9.3.2

**Hybrid Sensorless** (`cal_hybrid_sensorless.h`)
- **Features**: Combined HFI and back-EMF observation
- **Requirements**: 9.3.5, 9.3.7

#### Weakening Control

**Voltage Limit Weakening** (`cal_voltage_limit_weakening.h`)
- **Features**: Field weakening based on voltage limits
- **Requirements**: 9.2.1, 9.2.5

**MTPA** (`cal_mtpa.h`)
- **Features**: Maximum torque per ampere control
- **Requirements**: 9.2.3

#### Parameter Identification

**Resistance Identification** (`cal_resistance_id.h`)
- **Features**: Stator resistance identification
- **Requirements**: 9.4.1

**Inductance Identification** (`cal_inductance_id.h`)
- **Features**: Stator inductance identification
- **Requirements**: 9.4.2

**Recursive Least Squares** (`cal_rls.h`)
- **Features**: Online parameter identification
- **Requirements**: 9.4.6, 9.4.8

### 8. Power Control Modules

#### Buck Converter (`cal_buck.h`)
- **Features**: Voltage and current mode control
- **Requirements**: 8.1, 8.2

#### Boost Converter (`cal_boost.h`)
- **Features**: Voltage and current mode control
- **Requirements**: 8.3, 8.4

#### Buck-Boost Converter (`cal_buck_boost.h`)
- **Features**: Combined buck-boost control
- **Requirements**: 8.5

#### Full Bridge (`cal_full_bridge.h`)
- **Features**: Full bridge converter control
- **Requirements**: 8.8

#### Half Bridge (`cal_half_bridge.h`)
- **Features**: Half bridge converter control
- **Requirements**: 8.9

#### LLC Resonant (`cal_llc_resonant.h`)
- **Features**: LLC resonant converter control
- **Requirements**: 8.10

#### Soft Start (`cal_soft_start.h`)
- **Features**: Gradual voltage ramp-up
- **Requirements**: 8.13

#### Overcurrent Protection (`cal_overcurrent_protection.h`)
- **Features**: Current limiting and protection
- **Requirements**: 8.14

### 9. PWM Modulation Modules

#### SPWM (`cal_spwm.h`)
- **Features**: Sinusoidal PWM modulation
- **Requirements**: 9.1.1

#### DPWM (`cal_dpwm.h`)
- **Features**: Discontinuous PWM modulation
- **Requirements**: 9.1.3

#### Deadtime Compensation (`cal_deadtime_compensation.h`)
- **Features**: Compensate for deadtime effects
- **Requirements**: 9.1.7

### 10. Mathematical Modules

#### Basic Math (`cal_math.h`)
- **Functions**:
  - Saturation and limiting
  - Sign and absolute value
  - Trigonometric functions (sin, cos, tan, atan2)
  - Square root and inverse square root
  - Safe division
- **Requirements**: 10.1.1-10.1.11

#### CORDIC (`cal_cordic.h`)
- **Features**: CORDIC algorithm for trigonometric functions
- **Requirements**: 10.1.6

#### Lookup Table (`cal_lookup_table.h`)
- **Features**: Table-based trigonometric functions
- **Requirements**: 10.1.5

#### Matrix Operations (`cal_matrix.h`)
- **Functions**:
  - Add, subtract, multiply, transpose
  - Inverse (Gaussian elimination and LU decomposition)
  - LU decomposition
  - QR decomposition
  - Cholesky decomposition
- **Requirements**: 10.2.1-10.2.10

### 11. Signal Processing Modules

#### FFT (`cal_fft.h`)
- **Functions**:
  - Forward FFT
  - Inverse FFT
  - Bit-reversal permutation
- **Requirements**: 10.3.1, 10.3.2, 10.3.9

#### Window Functions (`cal_window_functions.h`)
- **Features**: Hanning, Hamming, Blackman windows
- **Requirements**: 10.3.6

### 12. Interpolation Modules

#### Linear Interpolation (`cal_linear_interp.h`)
- **Features**: 1D and 2D linear interpolation
- **Requirements**: 10.4.1, 10.4.2

#### Cubic Spline (`cal_cubic_spline.h`)
- **Features**: Cubic spline interpolation
- **Requirements**: 10.4.3

#### Least Squares (`cal_least_squares.h`)
- **Features**: Linear and polynomial fitting
- **Requirements**: 10.4.5, 10.4.6, 10.4.8

### 13. Optimization Modules

#### Gradient Descent (`cal_gradient_descent.h`)
- **Features**: First-order optimization
- **Requirements**: 10.5.1

#### Newton Method (`cal_newton_method.h`)
- **Features**: Second-order optimization
- **Requirements**: 10.5.2

## API Conventions

### Naming Conventions

- **Prefix**: All functions and types start with `cal_`
- **Module Name**: Followed by module name (e.g., `cal_pid_`, `cal_matrix_`)
- **Action**: Followed by action (e.g., `init`, `execute`, `reset`)

### Function Patterns

#### Initialization
```c
cal_error_t cal_<module>_init(<module>_t* instance, const <module>_config_t* config);
```

#### Execution
```c
cal_error_t cal_<module>_execute(<module>_t* instance, <inputs>, <outputs>);
```

#### Reset
```c
cal_error_t cal_<module>_reset(<module>_t* instance);
```

#### Parameter Setters
```c
cal_error_t cal_<module>_set_<param>(<module>_t* instance, <param_type> value);
```

### Error Handling

All functions return `cal_error_t`:
- `CAL_OK` (0) on success
- Error code on failure

Always check return values:
```c
cal_error_t err = cal_pid_init(&pid, &config);
if (err != CAL_OK) {
    // Handle error
}
```

### Memory Management

- **Stack Allocation**: Most structures can be stack-allocated
- **Dynamic Allocation**: Some modules (FFT, Kalman) require dynamic allocation
- **Cleanup**: Call `_free()` or `_deinit()` functions when done

## Assembly Optimization

Selected algorithms have assembly-optimized versions for:
- ARM Cortex-M (FPU-optimized)
- ARM Cortex-A (NEON SIMD)
- DSP processors
- RISC-V

Enable with `CAL_USE_ASM_OPTIMIZATION` in `cal_config.h`.

## Thread Safety

- **Not Thread-Safe**: Module instances are not thread-safe by default
- **Recommendation**: Use separate instances per thread or add external synchronization
- **Reentrant**: Pure functions (transforms, math) are reentrant

## Performance Considerations

- **Inline Functions**: Small functions may be inlined
- **Loop Unrolling**: Critical loops are unrolled
- **SIMD**: Assembly versions use SIMD instructions
- **Lookup Tables**: Trigonometric functions use tables when configured

## Requirements Traceability

Each module header file includes requirement references in the format:
```c
@note Requirements: X.Y
```

This links the API to the requirements document for traceability.

## Example Usage

### Basic PID Controller
```c
#include "cal_pid.h"

cal_pid_t pid;
cal_pid_config_t config = {
    .kp = 1.0,
    .ki = 0.1,
    .kd = 0.01,
    .integral_max = 100.0,
    .integral_min = -100.0,
    .output_max = 100.0,
    .output_min = -100.0
};

cal_pid_init(&pid, &config);

cal_real_t output;
cal_pid_execute(&pid, setpoint, feedback, &output);
```

### FOC Transform Chain
```c
#include "cal_clarke.h"
#include "cal_park.h"

cal_abc_t iabc = {1.0, -0.5, -0.5};
cal_alphabeta_t ialphabeta;
cal_dq_t idq;
cal_real_t theta = 0.5;

clarke_transform(&iabc, &ialphabeta);
park_transform(&ialphabeta, theta, &idq);
```

### Matrix Operations
```c
#include "cal_matrix.h"

cal_matrix_t A, B, C;
// ... allocate and initialize matrices ...

cal_matrix_multiply(&A, &B, &C);
```

## Further Reading

- **Full API Documentation**: Generate with `doxygen Doxyfile`
- **Design Document**: `.kiro/specs/control-algorithms-library/design.md`
- **Requirements**: `.kiro/specs/control-algorithms-library/requirements.md`
- **Examples**: `examples/` directory (when available)

## Support

For questions or issues:
1. Check the generated HTML documentation
2. Review the header file comments
3. Consult the design and requirements documents
4. Check the test files for usage examples
