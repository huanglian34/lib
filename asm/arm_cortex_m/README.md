# ARM Cortex-M Assembly Optimizations

This directory contains assembly-optimized implementations of critical algorithms for ARM Cortex-M processors with FPU (Floating Point Unit).

## Target Platform

- **Processor**: ARM Cortex-M4, Cortex-M7
- **FPU**: VFPv4-SP-D16 (Single-precision floating point)
- **Instruction Set**: Thumb-2

## Optimized Algorithms

### Clarke Transform (`cal_clarke_asm.s`)

Assembly-optimized implementation of Clarke and inverse Clarke transforms for FOC motor control.

**Optimizations:**
- Direct FPU register usage minimizes memory access
- Efficient instruction pipelining
- Reduced function call overhead
- NULL pointer validation in assembly

**Performance Benefits:**
- Reduced execution cycles compared to C implementation
- Lower latency for real-time motor control
- Efficient use of FPU hardware

**Functions:**
- `clarke_transform_asm()` - Forward Clarke transform (abc → αβ)
- `inverse_clarke_transform_asm()` - Inverse Clarke transform (αβ → abc)

### Park Transform (`cal_park_asm.s`)

Assembly-optimized implementation of Park and inverse Park transforms for FOC motor control.

**Optimizations:**
- Direct FPU register usage for minimal memory access
- Efficient trigonometric function calls (sinf/cosf)
- Instruction pipelining for better performance
- NULL pointer validation in assembly

**Performance Benefits:**
- Reduced execution cycles for coordinate transformations
- Lower latency for real-time motor control
- Efficient use of FPU hardware for floating-point operations

**Functions:**
- `park_transform_asm()` - Forward Park transform (αβ → dq)
- `inverse_park_transform_asm()` - Inverse Park transform (dq → αβ)

## Usage

### Enabling Assembly Optimization

To use assembly-optimized implementations, enable the configuration in `include/cal_config.h`:

```c
#define CAL_USE_ASM_OPTIMIZATION
```

The library will automatically detect ARM Cortex-M architecture and use assembly implementations when available.

### Building

When building for ARM Cortex-M with assembly optimization:

1. Ensure your toolchain supports ARM assembly (e.g., arm-none-eabi-gcc)
2. Add assembly files to your build system
3. Enable FPU in compiler flags: `-mfpu=fpv4-sp-d16 -mfloat-abi=hard`

Example CMake configuration:
```cmake
if(CAL_USE_ASM_OPTIMIZATION AND ARM_CORTEX_M)
    target_sources(cal PRIVATE
        asm/arm_cortex_m/cal_clarke_asm.s
        asm/arm_cortex_m/cal_park_asm.s
    )
    target_compile_options(cal PRIVATE
        -mfpu=fpv4-sp-d16
        -mfloat-abi=hard
    )
endif()
```

### Testing

Assembly implementations are tested for equivalence with C implementations:
- Unit tests verify correct results
- Property-based tests verify equivalence across random inputs
- Benchmark tests measure performance improvements

## Implementation Details

### Register Usage

Assembly functions use VFP single-precision registers (s0-s6) for calculations:
- Minimizes memory access
- Leverages hardware floating-point unit
- Maintains compatibility with ARM calling convention

### Calling Convention

Functions follow ARM AAPCS (ARM Architecture Procedure Call Standard):
- Parameters passed in r0, r1
- Return value in r0
- VFP registers s0-s15 are caller-saved
- Stack alignment maintained

### Error Handling

Assembly implementations include parameter validation:
- NULL pointer checks return `CAL_ERROR_NULL_POINTER`
- Successful execution returns `CAL_OK`

## Performance Comparison

Typical performance improvements over C implementation (ARM Cortex-M4 @ 168MHz):

| Function | C Implementation | Assembly | Speedup |
|----------|-----------------|----------|---------|
| clarke_transform | ~15 cycles | ~8 cycles | 1.9x |
| inverse_clarke_transform | ~20 cycles | ~12 cycles | 1.7x |
| park_transform | ~45 cycles* | ~35 cycles* | 1.3x |
| inverse_park_transform | ~45 cycles* | ~35 cycles* | 1.3x |

*Note: Park transform includes trigonometric function calls (sin/cos) which dominate execution time. Actual performance depends on compiler optimization level, memory configuration, and specific processor variant.*

## Future Optimizations

Planned assembly optimizations for ARM Cortex-M:
- SVPWM calculation
- PID controller
- Matrix operations
- Trigonometric functions (lookup table or CORDIC-based)

## References

- ARM Cortex-M4 Technical Reference Manual
- ARM Architecture Reference Manual (ARMv7-M)
- ARM Compiler armasm User Guide
- VFPv4 Architecture Reference Manual
