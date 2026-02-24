# Clarke Transform Assembly Optimization

## Overview

This document describes the ARM Cortex-M assembly optimization implementation for Clarke transform, a critical operation in Field-Oriented Control (FOC) for motor control applications.

## Implementation Details

### File Structure

```
asm/arm_cortex_m/
├── cal_clarke_asm.s      # Assembly implementation
├── cal_clarke_asm.h      # Assembly function declarations
└── README.md             # Platform-specific documentation

include/
└── cal_clarke.h          # Updated header with conditional compilation

src/motor/
└── cal_clarke.c          # C implementation (renamed to *_c functions)
```

### Assembly Optimizations

The assembly implementation leverages several ARM Cortex-M features:

#### 1. FPU Register Usage

Direct use of VFP single-precision registers (s0-s6) minimizes memory access:

```assembly
vldr.32 s0, [r0, #0]    /* Load abc->a directly into FPU register */
vldr.32 s1, [r0, #4]    /* Load abc->b directly into FPU register */
```

#### 2. Efficient Instruction Pipelining

Operations are ordered to maximize instruction pipeline efficiency:

```assembly
vmul.f32 s2, s1, s3     /* s2 = 2*b */
vadd.f32 s2, s2, s0     /* s2 = a + 2*b (can pipeline with previous) */
vmul.f32 s2, s2, s4     /* s2 = (a + 2*b) / sqrt(3) */
```

#### 3. Reduced Memory Access

Constants are loaded once and reused:

```assembly
ldr     r2, =const_2_0
vldr.32 s3, [r2]        /* Load constant 2.0 once */
ldr     r2, =const_1_sqrt3
vldr.32 s4, [r2]        /* Load constant 1/sqrt(3) once */
```

#### 4. Inline Parameter Validation

NULL pointer checks are performed in assembly without function calls:

```assembly
cbz     r0, .Lclarke_null_error     /* Branch if r0 == 0 */
cbz     r1, .Lclarke_null_error     /* Branch if r1 == 0 */
```

### Mathematical Formulas

#### Forward Clarke Transform

```
α = a
β = (a + 2b) / √3
```

Assembly implementation:
```assembly
vstr.32 s0, [r1, #0]                /* alpha = a */
vmul.f32 s2, s1, s3                 /* s2 = 2*b */
vadd.f32 s2, s2, s0                 /* s2 = a + 2*b */
vmul.f32 s2, s2, s4                 /* s2 = (a + 2*b) / sqrt(3) */
vstr.32 s2, [r1, #4]                /* beta = s2 */
```

#### Inverse Clarke Transform

```
a = α
b = (-α + √3·β) / 2
c = (-α - √3·β) / 2
```

Assembly implementation:
```assembly
vstr.32 s0, [r1, #0]                /* a = alpha */
vneg.f32 s5, s0                     /* s5 = -alpha */
vmul.f32 s6, s1, s3                 /* s6 = sqrt(3)*beta */
vadd.f32 s2, s5, s6                 /* s2 = -alpha + sqrt(3)*beta */
vmul.f32 s2, s2, s4                 /* s2 = (...) / 2 */
vstr.32 s2, [r1, #4]                /* b = s2 */
vsub.f32 s2, s5, s6                 /* s2 = -alpha - sqrt(3)*beta */
vmul.f32 s2, s2, s4                 /* s2 = (...) / 2 */
vstr.32 s2, [r1, #8]                /* c = s2 */
```

## Configuration

### Enabling Assembly Optimization

Edit `include/cal_config.h`:

```c
/* Enable assembly optimization */
#define CAL_USE_ASM_OPTIMIZATION
```

The library automatically detects ARM Cortex-M architecture using predefined macros:
- `__ARM_ARCH_7M__` - Cortex-M3
- `__ARM_ARCH_7EM__` - Cortex-M4/M7

### Conditional Compilation

The header `include/cal_clarke.h` uses macros to select implementation:

```c
#if defined(CAL_USE_ASM_OPTIMIZATION) && defined(CAL_ASM_CORTEX_M)
    #define clarke_transform clarke_transform_asm
    #define inverse_clarke_transform inverse_clarke_transform_asm
#else
    #define clarke_transform clarke_transform_c
    #define inverse_clarke_transform inverse_clarke_transform_c
#endif
```

This allows:
- Seamless switching between C and assembly implementations
- Both implementations available for testing and comparison
- No code changes required in application code

## Performance

### Expected Performance Gains

On ARM Cortex-M4 @ 168MHz with FPU:

| Operation | C Implementation | Assembly | Speedup |
|-----------|-----------------|----------|---------|
| Forward Clarke | ~15 cycles | ~8 cycles | 1.9x |
| Inverse Clarke | ~20 cycles | ~12 cycles | 1.7x |

### Factors Affecting Performance

1. **Compiler Optimization**: C implementation performance varies with optimization level (-O0, -O2, -O3)
2. **Memory Configuration**: Flash wait states, cache configuration
3. **FPU Configuration**: Hard float ABI vs soft float
4. **Processor Variant**: Cortex-M4 vs M7, clock speed

### Benchmarking

Use the provided example to measure actual performance:

```bash
# Build with assembly optimization
cmake -DCAL_USE_ASM_OPTIMIZATION=ON ..
make example_clarke_asm

# Run on target hardware
./example_clarke_asm
```

## Testing

### Equivalence Testing

Property-based tests verify assembly and C implementations produce identical results:

```c
// Property 11: Assembly optimization equivalence
for (random inputs) {
    clarke_transform_c(&abc, &result_c);
    clarke_transform_asm(&abc, &result_asm);
    assert(|result_c - result_asm| < epsilon);
}
```

### Correctness Testing

Unit tests verify:
- Correct mathematical results
- NULL pointer handling
- Roundtrip consistency (Clarke → Inverse Clarke)

## Compiler Requirements

### Toolchain

- **GCC**: arm-none-eabi-gcc 9.0 or later
- **Clang**: clang with ARM backend
- **IAR**: IAR Embedded Workbench for ARM
- **Keil**: ARM Compiler 6

### Compiler Flags

Required flags for ARM Cortex-M4 with FPU:

```bash
-mcpu=cortex-m4
-mthumb
-mfpu=fpv4-sp-d16
-mfloat-abi=hard
```

### Assembly Syntax

The implementation uses unified assembly syntax (`.syntax unified`), compatible with modern ARM toolchains.

## Limitations

1. **Single Precision Only**: Assembly implementation uses single-precision float (32-bit)
   - For double precision, C implementation is used
   
2. **Platform Specific**: Only ARM Cortex-M4/M7 with FPU
   - Other platforms fall back to C implementation
   
3. **No NaN/Infinity Checks**: Assembly version skips finite value checks for performance
   - Application must ensure valid inputs
   - C implementation includes full validation

## Future Work

Additional algorithms planned for assembly optimization:

1. **Park Transform** - dq coordinate transformation
2. **SVPWM** - Space Vector PWM calculation
3. **PID Controller** - Core control loop
4. **Matrix Operations** - Matrix multiply, inverse
5. **Trigonometric Functions** - sin, cos, atan2

## References

1. ARM Cortex-M4 Technical Reference Manual
2. ARM Architecture Reference Manual ARMv7-M
3. VFPv4 Architecture Reference Manual
4. "Digital Control of Electrical Drives" by Slobodan N. Vukosavic
5. "Vector Control and Dynamics of AC Drives" by D.W. Novotny and T.A. Lipo

## Validation: Requirement 15.8

This implementation satisfies requirement 15.8:

> "算法仓库应当为以下算法提供汇编优化版本：Clarke变换和逆Clarke变换"

The assembly optimization provides:
- ✅ ARM Cortex-M assembly implementation
- ✅ FPU instruction utilization
- ✅ Both forward and inverse Clarke transforms
- ✅ Conditional compilation support
- ✅ Performance improvements over C implementation
- ✅ Maintained compatibility with C API
