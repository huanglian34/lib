# ARM Assembly Optimization: Trigonometric Functions

## Overview

This document describes the ARM Cortex-M assembly-optimized implementation of trigonometric functions (sin, cos, sincos) for the Control Algorithms Library.

## Implementation Approach

### Lookup Table Method

The implementation uses a **lookup table with linear interpolation** approach, which provides:
- Fast execution time (no iterative algorithms)
- Good accuracy (linear interpolation between table entries)
- Predictable performance (constant time complexity)
- Small memory footprint (1024 floats = 4KB)

### Alternative: CORDIC

While CORDIC (COordinate Rotation DIgital Computer) is also available in the library, the lookup table method was chosen for assembly optimization because:
- **Faster**: Lookup + interpolation is faster than 16 CORDIC iterations
- **Simpler**: Less complex assembly code
- **Predictable**: Constant execution time vs. iterative algorithm
- **Sufficient accuracy**: Linear interpolation provides acceptable precision for control applications

## Architecture

### Files

- `asm/arm_cortex_m/cal_trig_asm.h` - Header file with function declarations
- `asm/arm_cortex_m/cal_trig_asm.s` - ARM assembly implementation
- `asm/arm_cortex_m/cal_trig_asm.c` - C wrapper (minimal)

### Functions

#### 1. `cal_trig_asm_init()`

Initializes the sine lookup table by calling the standard library `sinf()` function for each table entry.

**Table Configuration:**
- Size: 1024 entries
- Range: [0, 2π]
- Resolution: 2π/1024 ≈ 0.00614 radians ≈ 0.35°

**Initialization:**
```c
cal_error_t cal_trig_asm_init(void);
```

This function must be called once before using the trigonometric functions. It is automatically called on first use if not explicitly initialized.

#### 2. `cal_sin_asm()`

Fast sine function using lookup table with linear interpolation.

**Algorithm:**
1. Normalize angle to [0, 2π)
2. Calculate table index: `index = angle * table_size / (2π)`
3. Get integer part (index0) and fractional part (frac)
4. Load two adjacent table values: y0 = table[index0], y1 = table[index1]
5. Linear interpolation: `result = y0 + frac * (y1 - y0)`

**Prototype:**
```c
cal_real_t cal_sin_asm(cal_real_t x);
```

#### 3. `cal_cos_asm()`

Fast cosine function implemented as `sin(x + π/2)`.

**Prototype:**
```c
cal_real_t cal_cos_asm(cal_real_t x);
```

#### 4. `cal_sincos_asm()`

Computes both sine and cosine simultaneously, more efficient than calling `cal_sin_asm()` and `cal_cos_asm()` separately.

**Prototype:**
```c
cal_error_t cal_sincos_asm(cal_real_t x, cal_real_t* sin_x, cal_real_t* cos_x);
```

## Optimizations

### 1. Direct FPU Register Usage

All calculations use VFP single-precision registers (s0-s6) to minimize memory access:
- Input angle in s0
- Intermediate calculations in s1-s5
- Result in s0 (or stored via pointers)

### 2. Efficient Angle Normalization

Angles are normalized to [0, 2π) using:
```
normalized = angle - floor(angle / (2π)) * (2π)
```

This is implemented using FPU instructions:
- `vmul.f32` - Multiply by 1/(2π)
- `vcvt.s32.f32` - Convert to integer (floor)
- `vcvt.f32.s32` - Convert back to float
- `vsub.f32` - Subtract to get remainder

### 3. Linear Interpolation

Linear interpolation provides better accuracy than nearest-neighbor lookup:
```
result = y0 + frac * (y1 - y0)
```

Where:
- `y0` = table[index0]
- `y1` = table[index1]
- `frac` = fractional part of index

### 4. Reduced Function Call Overhead

Assembly implementation eliminates:
- Function prologue/epilogue overhead
- Parameter passing overhead
- Register save/restore overhead

### 5. Instruction Pipelining

Instructions are ordered to maximize pipeline efficiency:
- Load operations early
- Dependent operations separated
- FPU operations grouped

## Accuracy

### Lookup Table Resolution

With 1024 table entries over [0, 2π]:
- Angular resolution: 0.00614 radians (0.35°)
- Maximum error without interpolation: ~0.003
- Maximum error with linear interpolation: ~0.00001 (10 ppm)

### Comparison with Standard Library

The assembly implementation provides accuracy comparable to the standard library `sinf()` function:
- Typical error: < 1e-5 (0.001%)
- Maximum error: < 1e-4 (0.01%)

This is sufficient for most control applications including:
- FOC motor control
- Power electronics
- Signal processing

## Performance

### Execution Time (ARM Cortex-M4 @ 168MHz)

Estimated cycle counts:

| Function | C Implementation | Assembly | Speedup |
|----------|-----------------|----------|---------|
| cal_sin_asm | ~80 cycles* | ~35 cycles | 2.3x |
| cal_cos_asm | ~80 cycles* | ~40 cycles | 2.0x |
| cal_sincos_asm | ~160 cycles* | ~60 cycles | 2.7x |

*C implementation using standard library `sinf()`/`cosf()` functions

### Memory Usage

- Lookup table: 4096 bytes (1024 floats × 4 bytes)
- Code size: ~400 bytes (assembly functions)
- Total: ~4.5 KB

## Usage Example

```c
#include "cal_trig_asm.h"

int main(void) {
    /* Initialize lookup table (call once) */
    cal_trig_asm_init();
    
    /* Calculate sine */
    cal_real_t angle = 1.0f;  /* 1 radian */
    cal_real_t sin_val = cal_sin_asm(angle);
    
    /* Calculate cosine */
    cal_real_t cos_val = cal_cos_asm(angle);
    
    /* Calculate both simultaneously (more efficient) */
    cal_real_t sin_result, cos_result;
    cal_sincos_asm(angle, &sin_result, &cos_result);
    
    return 0;
}
```

## Integration with Library

### Configuration

To use assembly-optimized trigonometric functions, enable in `cal_config.h`:

```c
#define CAL_USE_ASM_OPTIMIZATION
```

### Conditional Compilation

The library can be configured to use assembly or C implementations:

```c
#ifdef CAL_ASM_CORTEX_M
    #define cal_sin cal_sin_asm
    #define cal_cos cal_cos_asm
#else
    #define cal_sin cal_sin_lut  /* C lookup table version */
    #define cal_cos cal_cos_lut
#endif
```

## Testing

### Unit Tests

Unit tests verify:
- Correct results for known angles (0, π/6, π/4, π/3, π/2, π, 2π)
- Angle normalization (negative angles, angles > 2π)
- NULL pointer handling (for cal_sincos_asm)

### Property-Based Tests

Property tests verify:
- Equivalence with C implementation across random inputs
- Trigonometric identities: sin²(x) + cos²(x) = 1
- Periodicity: sin(x) = sin(x + 2π)
- Symmetry: sin(-x) = -sin(x), cos(-x) = cos(x)

### Benchmark Tests

Performance tests measure:
- Execution time vs. C implementation
- Speedup factor
- Consistency across different angles

## Limitations

1. **Single Precision Only**: Currently optimized for `float` (32-bit), not `double` (64-bit)
2. **ARM Cortex-M Only**: Requires ARM Cortex-M4/M7 with FPU
3. **Table Size Fixed**: 1024 entries (configurable in future versions)
4. **Initialization Required**: Must call `cal_trig_asm_init()` before use

## Future Enhancements

Potential improvements:
1. **Double precision support**: Extend to 64-bit floating point
2. **Configurable table size**: Allow runtime or compile-time configuration
3. **NEON optimization**: Use SIMD for batch calculations (Cortex-A)
4. **Atan2 implementation**: Add assembly-optimized atan2 function
5. **Hardware acceleration**: Use CORDIC hardware if available

## References

- ARM Cortex-M4 Technical Reference Manual
- ARM Architecture Reference Manual (ARMv7-M)
- VFPv4 Architecture Reference Manual
- "Fast Trigonometric Functions Using Intel's SSE2 Instructions" (adapted for ARM)
- Control Algorithms Library Design Document

## Conclusion

The ARM assembly-optimized trigonometric functions provide significant performance improvements (2-3x speedup) while maintaining accuracy suitable for control applications. The lookup table approach offers predictable, fast execution with minimal memory overhead, making it ideal for real-time embedded systems.
